/*
 * BoardKbaseMem.cpp: the memory of the Mali's kbase-compatible device (board/zuma_kbase.c, /dev/mali0), in IOKit
 * terms, behind a small C interface (kbm_*): what Linux kbase does with its own page allocator and vm_insert_pfn.
 *
 * - kbm_alloc: pages of no task's (pageable IOBufferMemoryDescriptor, wired by prepare()), write-combined for every
 *   mapping of them (the Mali is not coherent with the CPU's caches: COHERENCY_ENABLE 31). Zeroed through a passing
 *   kernel mapping and pushed out of the caches, so no dirty line of the page's last owner lands on the GPU's work.
 * - kbm_import_user: a task's own pages (Mesa's host-memory import, an IOSurface's mapping), wired for as long as the
 *   import lives; these stay cacheable for the CPU, so MEM_SYNC (kbm_sync) cleans or invalidates them.
 * - kbm_phys_range: physical memory (the GPU's pool in lowdma=, Normal non-cacheable) as a descriptor, so that a
 *   group's user IO pages can be mapped into the task.
 * - kbm_alias: several (sub)ranges of others one after the other (Mesa's ring aliases).
 * - kbm_map_task / kbm_unmap_task: a mapping into a task, anywhere; kept by the object (one at a time).
 * - kbm_phys: the physical address of the 4 KB page at an offset.
 */
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOSubMemoryDescriptor.h>
#include <IOKit/IOMultiMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMapper.h>

extern "C" {
#include <kern/task.h>
extern void flush_dcache64(addr64_t addr, unsigned count, int phys);
extern void clean_dcache64(addr64_t addr, unsigned count, int phys);
extern unsigned long gPhysBase, gPhysSize;
extern uint64_t MiniIOSurfaceScanoutPhysForRange(task_t task, uint64_t userAddr, uint64_t length);
extern struct kbm *kbm_phys_range(uint64_t phys, uint64_t size);
}

struct kbm {
	IOMemoryDescriptor * md;
	IOMemoryMap * task_map;         /* the one mapping into a task, if any */
	uint64_t size;
	bool prepared;
	bool import;                    /* a task's own memory: MEM_SYNC sees to its cache lines */
	bool cached;                    /* the CPU's mappings are cacheable (imports; allocations with BASE_MEM_CACHED_CPU) */
};

static void
kbm_through_cache(void * start, uint64_t size, int op)
{
	while (size > 0) {
		unsigned n = (unsigned) (size < (1ull << 30) ? size : (1ull << 30));
		if (op == 1) {
			clean_dcache64((addr64_t)(uintptr_t) start, n, FALSE);
		} else {
			flush_dcache64((addr64_t)(uintptr_t) start, n, FALSE);     /* (clean and invalidate: there is no bare invalidate) */
		}
		start = (uint8_t *) start + n;
		size -= n;
	}
}

/* the same for an import, by its pages: a mapping of each in the kernel, only for this, took the addresses file I/O needs
 * (kmem_data_shared; 2026-12-22) */
static void
kbm_pages_through_cache(struct kbm * m, uint64_t offset, uint64_t length, int op)
{
	while (length > 0) {
		IOByteCount run = 0;
		addr64_t pa = m->md->getPhysicalSegment((IOByteCount) offset, &run, kIOMemoryMapperNone);
		uint64_t n = run < length ? run : length;

		if (pa == 0 || n == 0) {
			return;
		}
		n = n < (1ull << 30) ? n : (1ull << 30);
		if (pa < gPhysBase || pa + n > (uint64_t) gPhysBase + gPhysSize) {
			/* (a carve-out, the display's: never cached, and phystokv() panics on it) */
		} else if (op == 1) {
			clean_dcache64(pa, (unsigned) n, TRUE);
		} else {
			flush_dcache64(pa, (unsigned) n, TRUE);
		}
		offset += n;
		length -= n;
	}
}

static struct kbm *
kbm_new(IOMemoryDescriptor * md, uint64_t size, bool cached)
{
	struct kbm * m = (struct kbm *) IOMallocZero(sizeof(*m));

	if (m == NULL) {
		return NULL;
	}
	m->md = md;
	m->size = size;
	m->cached = cached;
	return m;
}

/*
 * CACHED: the CPU's mappings cacheable (kbase's BASE_MEM_CACHED_CPU; Mesa's WB_MMAP BOs, the Metal plug-in's
 * MTLBuffers): their owner cleans the CPU's caches before the GPU reads and invalidates them after the GPU wrote
 * (from userland: SCTLR_EL1.UCI). Otherwise write-combined.
 */
extern "C" struct kbm *
kbm_alloc_cached(uint64_t size, bool cached)
{
	IOBufferMemoryDescriptor * md;

	size = round_page_64(size);
	if (size == 0) {
		return NULL;
	}
	md = IOBufferMemoryDescriptor::inTaskWithOptions(NULL, kIODirectionInOut | kIOMemoryPageable |
	    (cached ? kIOMapDefaultCache : kIOMapWriteCombineCache), (vm_size_t) size, PAGE_SIZE);
	if (md == NULL) {
		return NULL;
	}
	if (md->prepare() != kIOReturnSuccess) {
		md->release();
		return NULL;
	}
	IOMemoryMap * passing = md->map(kIOMapAnywhere | kIOMapDefaultCache);
	if (passing == NULL) {
		md->complete();
		md->release();
		return NULL;
	}
	bzero((void *) passing->getVirtualAddress(), (size_t) size);
	kbm_through_cache((void *) passing->getVirtualAddress(), size, 0);
	passing->release();

	struct kbm * m = kbm_new(md, size, cached);
	if (m == NULL) {
		md->complete();
		md->release();
		return NULL;
	}
	m->prepared = true;
	return m;
}

extern "C" struct kbm *
kbm_alloc(uint64_t size)
{
	return kbm_alloc_cached(size, false);
}

extern "C" struct kbm *
kbm_import_user(task_t task, uint64_t address, uint64_t size)
{
	IOMemoryDescriptor * md;

	if ((address & 4095) != 0 || size == 0) {
		return NULL;
	}
	size = (size + 4095) & ~4095ull;
	/* lowdma scanout IOSurfaces are physically contiguous Normal-NC ranges outside XNU DRAM */
	{
		uint64_t scanPhys = MiniIOSurfaceScanoutPhysForRange(task, address, size);
		if (scanPhys != 0) {
			return kbm_phys_range(scanPhys, size);
		}
	}
	md = IOMemoryDescriptor::withAddressRange(address, size, kIODirectionInOut, task);
	if (md == NULL) {
		return NULL;
	}
	if (md->prepare() != kIOReturnSuccess) {
		md->release();
		return NULL;
	}
	struct kbm * m = kbm_new(md, size, true);
	if (m == NULL) {
		md->complete();
		md->release();
		return NULL;
	}
	m->prepared = true;
	m->import = true;
	kbm_pages_through_cache(m, 0, size, 1);         /* what the CPU wrote: to memory */
	return m;
}

extern "C" struct kbm *
kbm_phys_range(uint64_t phys, uint64_t size)
{
	IOMemoryDescriptor * md = IOMemoryDescriptor::withAddressRange(phys, size, kIODirectionInOut | kIOMemoryMapperNone, NULL);

	if (md == NULL) {
		return NULL;
	}
	struct kbm * m = kbm_new(md, size, false);
	if (m == NULL) {
		md->release();
	}
	return m;
}

/* n ranges (each a part of another kbm) one after the other */
extern "C" struct kbm *
kbm_alias(struct kbm ** parts, const uint64_t * offsets, const uint64_t * lengths, uint32_t n)
{
	IOMemoryDescriptor * subs[64];
	uint64_t total = 0;
	uint32_t made = 0;
	IOMultiMemoryDescriptor * md = NULL;

	if (n == 0 || n > 64) {
		return NULL;
	}
	for (; made < n; made++) {
		subs[made] = IOSubMemoryDescriptor::withSubRange(parts[made]->md, offsets[made], lengths[made], kIODirectionInOut);
		if (subs[made] == NULL) {
			break;
		}
		total += lengths[made];
	}
	if (made == n) {
		md = IOMultiMemoryDescriptor::withDescriptors(subs, n, kIODirectionInOut, false);
	}
	for (uint32_t i = 0; i < made; i++) {
		subs[i]->release();
	}
	if (md == NULL) {
		return NULL;
	}
	if (md->prepare() != kIOReturnSuccess) {
		md->release();
		return NULL;
	}
	struct kbm * m = kbm_new(md, total, false);
	if (m == NULL) {
		md->complete();
		md->release();
		return NULL;
	}
	m->prepared = true;
	return m;
}

extern "C" uint64_t
kbm_size(struct kbm * m)
{
	return m->size;
}

extern "C" uint64_t
kbm_phys(struct kbm * m, uint64_t offset)
{
	IOByteCount got = 0;
	addr64_t phys = m->md->getPhysicalSegment(offset & ~4095ull, &got, kIOMemoryMapperNone);

	return phys & ~4095ull;
}

extern "C" uint64_t
kbm_phys_seg(struct kbm * m, uint64_t offset, uint64_t * len_out)
{
	IOByteCount got = 0;
	addr64_t phys = m->md->getPhysicalSegment(offset & ~4095ull, &got, kIOMemoryMapperNone);

	if (len_out != NULL) {
		*len_out = (uint64_t) got;
	}
	return phys & ~4095ull;
}

/* into the task, anywhere, read-only or not; the address, or 0 */
extern "C" uint64_t
kbm_map_task(struct kbm * m, task_t task, bool read_only)
{
	IOOptionBits options = kIOMapAnywhere | (m->cached ? kIOMapDefaultCache : kIOMapWriteCombineCache) |
	    (read_only ? kIOMapReadOnly : 0);

	if (m->task_map != NULL) {
		return 0;
	}
	m->task_map = m->md->createMappingInTask(task, 0, options, 0, m->size);
	return m->task_map != NULL ? m->task_map->getAddress() : 0;
}

extern "C" void
kbm_unmap_task(struct kbm * m)
{
	if (m->task_map != NULL) {
		m->task_map->release();
		m->task_map = NULL;
	}
}

/* kernel writes into it (tiler heap chunk headers, heap contexts) */
extern "C" bool
kbm_write(struct kbm * m, uint64_t offset, const void * data, uint64_t length)
{
	IOMemoryMap * map;

	if (offset + length > m->size) {
		return false;
	}
	map = m->md->map(kIOMapAnywhere | (m->cached ? kIOMapDefaultCache : kIOMapWriteCombineCache));
	if (map == NULL) {
		return false;
	}
	bcopy(data, (uint8_t *) map->getVirtualAddress() + offset, (size_t) length);
	__asm__ volatile ("dsb sy" ::: "memory");
	if (m->cached) {
		kbm_through_cache((uint8_t *) map->getVirtualAddress() + offset, length, 1);
	}
	map->release();
	return true;
}

extern "C" bool
kbm_read(struct kbm * m, uint64_t offset, void * data, uint64_t length)
{
	IOMemoryMap * map;

	if (offset + length > m->size) {
		return false;
	}
	map = m->md->map(kIOMapAnywhere | (m->cached ? kIOMapDefaultCache : kIOMapWriteCombineCache));
	if (map == NULL) {
		return false;
	}
	if (m->cached) {
		kbm_through_cache((uint8_t *) map->getVirtualAddress() + offset, length, 2);
	}
	bcopy((uint8_t *) map->getVirtualAddress() + offset, data, (size_t) length);
	map->release();
	return true;
}

/* MEM_SYNC on an import: op 1 clean (CPU writes to memory, before the GPU reads), 2 invalidate (after the GPU wrote) */
extern "C" void
kbm_sync(struct kbm * m, uint64_t offset, uint64_t length, int op)
{
	if (!m->import || offset >= m->size) {
		return;
	}
	if (offset + length > m->size) {
		length = m->size - offset;
	}
	kbm_pages_through_cache(m, offset, length, op == 1 ? 1 : 0);
}

extern "C" bool
kbm_cached(struct kbm * m)
{
	return m->cached;
}

extern "C" void
kbm_free(struct kbm * m)
{
	if (m == NULL) {
		return;
	}
	kbm_unmap_task(m);
	if (m->prepared) {
		m->md->complete();
	}
	m->md->release();
	IOFree(m, sizeof(*m));
}

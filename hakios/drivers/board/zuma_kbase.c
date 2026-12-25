/*
 * zuma_kbase.c: /dev/mali0, a kbase-compatible device over the Mali-G715 of zuma (boot-arg zgpu_kbase=1), for Mesa's
 * kbase backend (Gallium panfrost and PanVK: src/panfrost/lib/kmod/kbase_kmod.c, CSF uAPI 1.38).
 *
 * Included at the end of zuma_gpu.c (not built on its own): the hardware state (g), the firmware's interfaces, the
 * page-table and address-space helpers are that file's. It is the port of WinOnP8's proven Windows stack: the
 * user-mode kbase emulation (win/umd/compat/p8kbase.c, what each ioctl means) and the kernel's queue groups
 * (win/gpu/kgroup.c, the firmware protocol: kbase r54p3 csf/mali_kbase_csf*.c, panthor_sched.c).
 *
 * - Each open is a context (a clone node: one minor per open), the task that opened it its owner: a GPU address space
 *   of its own (page tables in the low pool, Normal non-cacheable: the MMU reads them without cache maintenance), which
 *   gets one of the 7 hardware address spaces while one of its groups is in a CSG slot.
 * - Memory (BoardKbaseMem.cpp): SAME_VA allocations are mapped into the task by MMAP (Darwin cannot mmap a device) and
 *   into the GPU at the same address; executable ones get a GPU address in an EXEC zone at 2^47 (4 GB, kbase's), the
 *   kernel's own (tiler heaps) in a zone at 2^46. The CPU's mappings are write-combined, the GPU's cached in its L2
 *   (Mesa's command streams flush it), except UNCACHED_GPU/CSF_EVENT memory.
 * - Queue groups: made resident in one of the CSG slots when kicked, suspended (their suspend buffer kept) when another
 *   needs the slot or the address space, resumed by the scheduler when they have work: kgroup.c's scheduler.
 * - A group's user IO pages (doorbell, input, output: a page each, 16 KB here) are pool pages, the first 4 KB of the
 *   input and output pages mapped for the MCU while the group is resident. The doorbell page is memory: Mesa writes it
 *   when the stream is active, and the service thread rings the real doorbell for it.
 * - Events: the JOB and MMU interrupts (SPI 379, 380) wake a service thread, which also asks every millisecond while a
 *   group is busy (and if the interrupts never come). It acknowledges the groups' events, handles CS faults, fatal
 *   errors and tiler-heap OOM (a chunk from the heap's spare pool), and gives the context an EVENT notification (read()
 *   and poll() on its fd, as kbase's event queue).
 */
#include <miscfs/devfs/devfs.h>
#include <sys/sysctl.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/select.h>
#include <sys/uio.h>
#include <sys/mman.h>
#include <kern/task.h>
#include <kern/sched_prim.h>
#include <pexpert/pexpert.h>
#include <os/atomic_private.h>
#include <vm/vm_map.h>
#include "mali_kbase_ioctl.h"
#include "hakios_kbase.h"
#define PT_DRM_HAVE_TYPES
#include "pt_drm.h"

/* (BoardKbaseMem.cpp) */
struct kbm;
extern struct kbm *kbm_alloc(uint64_t size);
extern struct kbm *kbm_alloc_cached(uint64_t size, bool cached);
extern struct kbm *kbm_import_user(task_t task, uint64_t address, uint64_t size);
extern struct kbm *kbm_phys_range(uint64_t phys, uint64_t size);
extern struct kbm *kbm_alias(struct kbm **parts, const uint64_t *offsets, const uint64_t *lengths, uint32_t n);
extern uint64_t kbm_size(struct kbm *m);
extern uint64_t kbm_phys(struct kbm *m, uint64_t offset);
extern uint64_t kbm_phys_seg(struct kbm *m, uint64_t offset, uint64_t *len_out);
extern uint64_t kbm_map_task(struct kbm *m, task_t task, bool read_only);
extern void kbm_unmap_task(struct kbm *m);
extern bool kbm_write(struct kbm *m, uint64_t offset, const void *data, uint64_t length);
extern bool kbm_read(struct kbm *m, uint64_t offset, void *data, uint64_t length);
extern void kbm_sync(struct kbm *m, uint64_t offset, uint64_t length, int op);
extern void MiniIOSurfaceGPUBusy(uint32_t sid, int32_t delta);      /* (iokit/MiniIOSurface.cpp) */
extern void kbm_free(struct kbm *m);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
extern uint64_t gic_v3_spi_count(uint32_t intid);
extern uint64_t max_mem;
extern kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void *parameter, integer_t priority,
    thread_t *new_thread);

#define KB_MAX_CTX      128                     /* (opens of /dev/mali0: every process that draws with Metal) */
#define KB_CTX_GROUPS   16
#define KB_MAX_GROUPS   256
#define KB_MAX_CS       16
#define KB_CTX_QUEUES   64
#define KB_MAX_HEAPS    16
#define KB_NOTIF        64
#define KB_SLOTS        8
#define KB_UAPI_MAJOR   1
#define KB_UAPI_MINOR   38
#define KB_EXEC_VA      0x800000000000ull       /* 2^47: kbase's EXEC_VA zone, 4 GB */
#define KB_EXEC_SIZE    (4ull << 30)
#define KB_KZONE_VA     0x400000000000ull       /* 2^46: the kernel's allocations for the context (tiler heaps) */
#define KB_IO_HANDLE    0x30000000ull           /* + group handle * 0x10000: a group's user IO pages' handle */
#define KB_COOKIE_END   0x30000000ull           /* cookies from BASE_MEM_COOKIE_BASE up to here */
/*
 * Tiler heap: what one has from the start (a process has one per command queue, a wallpaper's extension several queues; 16 MB each,
 * wired, was much of the gigabyte the picker took, 2026-12-22). More comes on demand, chunk by chunk (heap_grow).
 */
#define KB_MAX_HEAP     (4ull << 20)
#define KB_HEAP_GROW    64                      /* chunks a heap may grow by past it, on demand, up to its max_chunks */
#define KB_IO_MCU_VA    (FW_SHARED_VA + 0x800000u)      /* per CSG slot: 64 KB for its group's input and output page */
#define KB_SUSP_MCU_VA  (FW_SHARED_VA + 0xA00000u)      /* per CSG slot: its suspend buffer, 256 KB apart */
#define KB_SUSP_STEP    0x40000u
#define KB_JOB_INTID    379
#define KB_MMU_INTID    380
#define KB_POOL_MAX     (48u << 20)             /* the low pool's pages for page tables, IO pages, heap contexts */

#define CSG_REQ_SYNC_UPDATE     (1u << 28)
#define CSG_REQ_IDLE            (1u << 29)
#define CSG_REQ_PROGRESS_TIMER  (1u << 31)
#define CSG_REQ_STATUS_UPDATE   (1u << 5)
#define CS_REQ_EXTRACT_EVENT    (1u << 4)
#define CS_REQ_IDLE_SYNC_WAIT   (1u << 8)
#define CS_REQ_IDLE_EMPTY       (1u << 10)
#define CS_REQ_TILER_OOM        (1u << 26)
#define CS_REQ_FATAL            (1u << 30)
#define CS_REQ_FAULT            (1u << 31)
#define CS_EXC                  (CS_REQ_FATAL | CS_REQ_FAULT | CS_REQ_TILER_OOM)
#define CSI_TILER_HEAP_START    (0x20 / 4)
#define CSI_TILER_HEAP_END      (0x28 / 4)
#define CSO_STATUS_WAIT         (0x48 / 4)
#define CSO_FAULT               (0x80 / 4)
#define CSO_FATAL               (0x84 / 4)
#define CSO_FAULT_INFO          (0x88 / 4)
#define CSO_FATAL_INFO          (0x90 / 4)
#define CSO_HEAP_VT_START       (0xC0 / 4)
#define CSO_HEAP_VT_END         (0xC4 / 4)
#define CSO_HEAP_FRAG_END       (0xCC / 4)
#define CSO_HEAP_ADDRESS        (0xD0 / 4)
#define CSGO_STATUS_STATE       (0x18 / 4)
#define CSG_STATE_START         1u
#define CSG_STATE_SUSPEND       2u
#define CSG_STATE_RESUME        3u

struct kb_alloc {
	struct kb_alloc *next;
	struct kbm *mem;
	uint64_t size;                  /* bytes */
	uint64_t gpu_va;                /* 0: a SAME_VA region not mmapped yet */
	uint64_t cpu_va;                /* its mapping in the task, 0 if none */
	uint64_t cookie;                /* SAME_VA: the handle that mmap takes, until it is mapped */
	uint64_t flags;                 /* as given back to the program */
	uint8_t exec, import, alias, kernel, gpu_mapped, uncached, mapping;
	struct kb_alloc *hnext;         /* imports: the next one of its slot in the context's table */
	uint32_t shares;                /* an import: how many more imports of the same range it stands for */
};

struct kb_ctx;
struct kb_group {
	struct kb_ctx *ctx;
	int slot, as;
	uint32_t id, handle;
	uint8_t started, saved, runnable, sync_blocked, busy, logged, su_asked;
	uint8_t *save;                  /* the slot's suspend buffer after a SUSPEND, for the RESUME */
	uint64_t last_kick, res_since, wait_since, idle_t;
	uint64_t stuck_since, stuck_ext, boost_since;   /* (group_fair) busy with its rings not advancing; at the top since */
	uint32_t kicks;
	uint32_t cs_count, priority, csi_handlers;
	uint64_t tiler_mask, fragment_mask, compute_mask;
	uint32_t tiler_max, fragment_max, compute_max;
	struct { uint64_t ring_va; uint32_t ring_size, priority, io_off; uint8_t bound; } q[KB_MAX_CS];
	uint64_t io_pa;                 /* the user IO pages: 3 CPU pages in the pool (0: none yet) */
	struct kbm *io_map;             /* their mapping into the task */
	uint64_t io_cpu;
	struct pt_group *pt;            /* a panthor context's group: its rings (zuma_panthor.c) */
	uint8_t fatal;                  /* a fatal error, an MMU fault or an OOM without a heap: no more work */
	uint32_t fatal_queues;
	uint8_t innocent;               /* (fatal) lost in a reset another group made necessary */
};

struct kb_ctx {
	int minor;
	task_t task;
	int pid;
	char name[24];
	uint8_t checked, flagged;
	uint64_t page;                  /* the task's page size */
	lck_mtx_t *pt_lock;             /* per-context GPU page tables (never nested with kb.lock) */
	uint64_t root_pa;
	uint32_t pt_pages;
	struct kb_alloc *allocs;
	struct kb_alloc *imports[64];  /* the imports by GPU address (import_slot): a flush names one, many times a frame */
	uint64_t next_cookie, exec_next, kzone_next;
	struct kb_group *grp[KB_CTX_GROUPS];
	struct { uint64_t ring_va; uint32_t ring_size, priority; int group, csi; } q[KB_CTX_QUEUES];
	struct {
		uint64_t heap_va, spare_va;
		uint32_t chunk_size, spare_count, next;
		struct kb_alloc *ctx, *chunks;
		uint32_t total, max_chunks, ngrow, grow_used; /* grown chunks: grow[0, ngrow), handed out up to grow_used */
		uint8_t want, grow_failed;
		struct kb_alloc *grow[KB_HEAP_GROW];
	} heap[KB_MAX_HEAPS];
	uint32_t grow_busy;             /* kb_thread growing a heap with kb.lock let go: kb_close waits */
	struct base_csf_notification notif[KB_NOTIF];
	uint32_t nhead, ntail;
	uint32_t uid;
	struct selinfo si;
	uint64_t mapped_bytes;
	uint8_t mode;                   /* 0 undecided, 1 kbase, 2 panthor (the first ioctl decides) */
	struct pt_ctx *pt;
};

extern void hakios_crumb(uint32_t place, uint32_t a, uint32_t b);

static struct {
	int up, major;
	lck_grp_t *lgrp;
	lck_mtx_t *lock;
	lck_mtx_t *pp_lock;             /* leaf lock for low-pool page-table bitmap (pp_alloc / pp_free) */
	struct kb_ctx *ctx[KB_MAX_CTX + 1];
	uint8_t minor_used[KB_MAX_CTX + 1];
	uint64_t minor_at[KB_MAX_CTX + 1];              /* when a lookup was given it */
	uint32_t minors_again;
	struct kb_group *all[KB_MAX_GROUPS];
	struct kb_group *slot[KB_SLOTS];
	uint32_t nslots;
	struct zmem susp[KB_SLOTS];
	uint64_t as_root[8];
	uint32_t as_ref[8];
	/* the low pool's pages for the contexts: a bitmap of 4 KB pages */
	uint8_t *pp_kva;
	uint64_t pp_pa;
	uint32_t pp_pages, pp_used;
	uint8_t *pp_bits;
	/* the interrupts' news */
	volatile uint32_t irq_job, irq_mmu;
	volatile uint32_t fault_st[8], fault_lo[8], fault_hi[8], fault_x[8];   /* read before MMU_IRQ_CLEAR */
	int irq_ok;
	uint64_t slice, ms;             /* 4 ms and 1 ms, in absolute time */
	uint32_t busy;                  /* groups kicked and not idle since */
	/* statistics */
	uint64_t n_kick, n_irq, n_poll, n_evict, n_resume, n_oom, n_fault, n_fatal, n_mmu, n_softdb;
	uint64_t n_boost;
	uint64_t last_report;
	uint8_t heap_grow;              /* a TILER_OOM waits for heap_grow */
	volatile uint8_t want_reset;    /* kb_reset_ask */
	uint32_t n_reset;
	uint64_t n_grow;
} kb;

/* zuma_panthor.c (included at the end) */
static uint32_t pt_enabled;
static void pt_service(void);
static void pt_report_locked(void);
static void pt_reap(void);
static int pt_ioctl(struct kb_ctx *c, u_long cmd, caddr_t data);
static int pt_open_locked(struct kb_ctx *c);
static void pt_close_locked(struct kb_ctx *c);

/* ---- the low pool's pages ---- */
static uint64_t
pp_alloc(uint32_t n)
{
	uint32_t run = 0;
	uint32_t first = 0;
	bool found = false;

	lck_mtx_lock(kb.pp_lock);
	for (uint32_t i = 0; i < kb.pp_pages; i++) {
		if (kb.pp_bits[i / 8] & (1u << (i % 8))) {
			run = 0;
			continue;
		}
		if (++run == n) {
			first = i + 1 - n;
			for (uint32_t k = first; k <= i; k++) {
				kb.pp_bits[k / 8] |= (uint8_t)(1u << (k % 8));
			}
			kb.pp_used += n;
			found = true;
			break;
		}
	}
	lck_mtx_unlock(kb.pp_lock);
	if (!found) {
		return 0;
	}
	for (uint32_t b = 0; b < n * 4096; b += 8) {
		*(volatile uint64_t *)(kb.pp_kva + (uint64_t)first * 4096 + b) = 0;
	}
	return kb.pp_pa + (uint64_t)first * 4096;
}

static void
pp_free(uint64_t pa, uint32_t n)
{
	uint32_t first = (uint32_t)((pa - kb.pp_pa) / 4096);

	if (pa < kb.pp_pa || first + n > kb.pp_pages) {
		return;
	}
	lck_mtx_lock(kb.pp_lock);
	for (uint32_t k = first; k < first + n; k++) {
		kb.pp_bits[k / 8] &= (uint8_t)~(1u << (k % 8));
	}
	kb.pp_used -= n;
	lck_mtx_unlock(kb.pp_lock);
}

/* the kernel's address of any page of the low pool */
static inline volatile uint64_t *pool_kva(uint64_t pa) { return (volatile uint64_t *)(g.pool + (pa - g.pool_pa)); }

/* ---- a context's page tables ---- */
static volatile uint64_t *
ctx_leaf(struct kb_ctx *c, uint64_t va, bool make)
{
	volatile uint64_t *t = pool_kva(c->root_pa);

	for (int lvl = 0; lvl < 3; lvl++) {
		uint32_t i = (uint32_t)(va >> (39 - 9 * lvl)) & 511;
		if (!(t[i] & 1)) {
			uint64_t pa;
			if (!make || (pa = pp_alloc(1)) == 0) {
				return NULL;
			}
			c->pt_pages++;
			t[i] = pte_table(pa);
		}
		t = pool_kva(t[i] & 0x0000FFFFFFFFF000ull);
	}
	return &t[(va >> 12) & 511];
}

static void
ctx_pt_free(uint64_t table_pa, int lvl)
{
	volatile uint64_t *t = pool_kva(table_pa);

	if (lvl < 3) {
		for (uint32_t i = 0; i < 512; i++) {
			if (t[i] & 1) {
				ctx_pt_free(t[i] & 0x0000FFFFFFFFF000ull, lvl + 1);
			}
		}
	}
	pp_free(table_pa, 1);
}

static int
ctx_as(struct kb_ctx *c)
{
	for (int a = 1; a < 8; a++) {
		if (kb.as_ref[a] && kb.as_root[a] == c->root_pa) {
			return a;
		}
	}
	return -1;
}

/* the GPU forgets what it knew of [lo, hi) in address space `as` (kbase's LOCK, FLUSH_MEM, UNLOCK) */
static void
kb_flush_as(int as, uint64_t lo, uint64_t hi)
{
	uint64_t size = hi > lo ? hi - lo : 4096, base;
	uint32_t lg = 15;

	if (as < 0) {
		return;
	}
	while (lg < 47 && (1ull << (lg + 1)) < size + (lo & ((1ull << (lg + 1)) - 1))) {
		lg++;
	}
	base = lo & ~((1ull << (lg + 1)) - 1);
	mb();
	wr(g.regs, MMU_AS(as) + AS_LOCKADDR, (uint32_t)base | lg);
	wr(g.regs, MMU_AS(as) + AS_LOCKADDR + 4, (uint32_t)(base >> 32));
	as_cmd((uint32_t)as, AS_CMD_LOCK);
	as_cmd((uint32_t)as, AS_CMD_FLUSH_MEM);
	as_cmd((uint32_t)as, AS_CMD_UNLOCK);
}

/* Populate GPU page tables for [gpu_va, gpu_va + size) with m from moff under c->pt_lock, OUTSIDE kb.lock (panthor's
 * VM_BIND: inside it; the page-table lock is never taken first) */
static int
ctx_map_pt_off(struct kb_ctx *c, struct kbm *m, uint64_t moff, uint64_t gpu_va, uint64_t size, int attr, bool ro)
{
	uint64_t off = 0;
	int err = 0;

	lck_mtx_lock(c->pt_lock);
	while (off < size) {
		uint64_t seg_len = 0;
		uint64_t pa = kbm_phys_seg(m, moff + off, &seg_len);
		if (pa == 0) {
			err = ENOMEM;
			break;
		}
		if (seg_len < 4096) {
			seg_len = 4096;
		}
		seg_len &= ~4095ull;
		if (off + seg_len > size) {
			seg_len = size - off;
		}
		while (seg_len > 0) {
			uint64_t va = gpu_va + off;
			uint32_t idx = (uint32_t)((va >> 12) & 511);
			uint32_t room = 512 - idx;
			uint32_t pages = (uint32_t)MIN((uint64_t)room, seg_len >> 12);
			volatile uint64_t *e = ctx_leaf(c, va, true);
			if (e == NULL) {
				err = ENOMEM;
				break;
			}
			for (uint32_t k = 0; k < pages; k++) {
				e[k] = pte_leaf(pa + ((uint64_t)k << 12), attr, ro, 0);
			}
			uint64_t step = (uint64_t)pages << 12;
			off += step;
			pa += step;
			seg_len -= step;
		}
		if (err != 0) {
			break;
		}
	}
	lck_mtx_unlock(c->pt_lock);
	return err;
}

static int
ctx_map_pt(struct kb_ctx *c, struct kbm *m, uint64_t gpu_va, uint64_t size, int attr, bool ro)
{
	return ctx_map_pt_off(c, m, 0, gpu_va, size, attr, ro);
}

/* Clear GPU page tables for [va, va + size) under c->pt_lock, OUTSIDE kb.lock */
static void
ctx_unmap_pt(struct kb_ctx *c, uint64_t va, uint64_t size)
{
	uint64_t off = 0;

	lck_mtx_lock(c->pt_lock);
	while (off < size) {
		uint64_t cur = va + off;
		uint32_t idx = (uint32_t)((cur >> 12) & 511);
		uint32_t room = 512 - idx;
		uint32_t pages = (uint32_t)MIN((uint64_t)room, (size - off) >> 12);
		volatile uint64_t *e = ctx_leaf(c, cur, false);
		if (e != NULL) {
			for (uint32_t k = 0; k < pages; k++) {
				e[k] = 0;
			}
		}
		off += (uint64_t)pages << 12;
	}
	lck_mtx_unlock(c->pt_lock);
}

static struct kb_alloc **
import_slot(struct kb_ctx *c, uint64_t gpu_va)
{
	return &c->imports[((gpu_va >> 14) * 0x9e3779b97f4a7c15ull) >> 58];
}

/* Detach `a` from c->allocs under kb.lock, then unmap GPU PTEs outside kb.lock and flush AS; returns m to kbm_free outside kb.lock */
static struct kbm *
alloc_detach_and_unmap(struct kb_ctx *c, struct kb_alloc *a)
{
	struct kb_alloc **pp;
	struct kbm *m;
	uint8_t was_mapped = a->gpu_mapped;
	uint64_t gpu_va = a->gpu_va, size = a->size;

	for (pp = &c->allocs; *pp != NULL; pp = &(*pp)->next) {
		if (*pp == a) {
			*pp = a->next;
			break;
		}
	}
	if (a->import) {
		for (pp = import_slot(c, gpu_va); *pp != NULL; pp = &(*pp)->hnext) {
			if (*pp == a) {
				*pp = a->hnext;
				break;
			}
		}
	}
	if (a->cpu_va != 0) {
		c->mapped_bytes -= a->size;
	}
	m = a->mem;
	kfree_type(struct kb_alloc, a);
	if (was_mapped) {
		lck_mtx_unlock(kb.lock);
		ctx_unmap_pt(c, gpu_va, size);
		lck_mtx_lock(kb.lock);
		mb();
		kb_flush_as(ctx_as(c), gpu_va, gpu_va + size);
	}
	return m;
}

static void
alloc_free(struct kb_ctx *c, struct kb_alloc *a)
{
	struct kbm *m = alloc_detach_and_unmap(c, a);
	lck_mtx_unlock(kb.lock);
	kbm_free(m);
	lck_mtx_lock(kb.lock);
}

static struct kb_alloc *
alloc_find(struct kb_ctx *c, uint64_t va)
{
	for (struct kb_alloc *a = c->allocs; a != NULL; a = a->next) {
		if ((a->gpu_va != 0 && a->gpu_va == va) || (a->cookie != 0 && a->cookie == va)) {
			return a;
		}
	}
	return NULL;
}

static struct kb_alloc *
alloc_find_cpu(struct kb_ctx *c, uint64_t va)
{
	for (struct kb_alloc *a = c->allocs; a != NULL; a = a->next) {
		if (a->cpu_va != 0 && va >= a->cpu_va && va < a->cpu_va + a->size) {
			return a;
		}
	}
	return NULL;
}

/* a GPU fault's address: the context's allocations around it, by GPU address */
static void
explain_gpu(struct kb_ctx *c, uint64_t address)
{
	struct kb_alloc *in = NULL, *below = NULL, *above = NULL;
	for (struct kb_alloc *a = c->allocs; a != NULL; a = a->next) {
		if (a->gpu_va == 0) {
			continue;
		}
		if (address >= a->gpu_va && address < a->gpu_va + a->size) {
			in = a;
		} else if (a->gpu_va + a->size <= address && (below == NULL || a->gpu_va > below->gpu_va)) {
			below = a;
		} else if (a->gpu_va > address && (above == NULL || a->gpu_va < above->gpu_va)) {
			above = a;
		}
	}
	struct kb_alloc *show[3] = { in, below, above };
	const char *what[3] = { "in", "below", "above" };
	for (int i = 0; i < 3; i++) {
		if (show[i] != NULL) {
			printf("zkbase:   %s: gpu %#llx+%#llx cpu %#llx flags %#llx%s%s%s%s\n", what[i], show[i]->gpu_va, show[i]->size,
			    show[i]->cpu_va, show[i]->flags, show[i]->exec ? " exec" : "", show[i]->import ? " import" : "",
			    show[i]->alias ? " alias" : "", show[i]->gpu_mapped ? "" : " (not GPU-mapped)");
		}
	}
}

static uint64_t
new_cookie(struct kb_ctx *c)
{
	uint64_t k;

	/* never the tracking or USER_REG handle at the task's page size (Mesa scales those two by it, and the shim maps
	 * them as anonymous pages: at 16 KB pages USER_REG is 47 * 16 KB = 0xbc000, the 125th cookie, whose BO then got
	 * a read-only page and backboardd crashed zeroing it) */
	do {
		k = c->next_cookie;
		c->next_cookie += 4096;
		if (c->next_cookie >= KB_COOKIE_END) {
			c->next_cookie = BASE_MEM_COOKIE_BASE;
		}
	} while (k == 3 * c->page || k == 47 * c->page);
	return k;
}

/* ---- notifications (kbase's event queue: read() and poll()) ---- */
static void
kb_notify(struct kb_ctx *c, const struct base_csf_notification *n)
{
	if (n->type == BASE_CSF_NOTIFICATION_EVENT && c->ntail != c->nhead &&
	    c->notif[(c->ntail - 1) % KB_NOTIF].type == BASE_CSF_NOTIFICATION_EVENT) {
		selwakeup(&c->si);              /* (one unread EVENT says it all) */
		return;
	}
	if (c->ntail - c->nhead >= KB_NOTIF) {
		c->nhead++;
	}
	c->notif[c->ntail++ % KB_NOTIF] = *n;
	selwakeup(&c->si);
}

static void
notify_event(struct kb_ctx *c)
{
	struct base_csf_notification n;

	bzero(&n, sizeof(n));
	n.type = BASE_CSF_NOTIFICATION_EVENT;
	kb_notify(c, &n);
}

/* kind: 1 group fatal, 2 queue fatal, 3 queue fault, 4 timeout, 5 tiler heap OOM */
static void
notify_error(struct kb_ctx *c, uint32_t handle, uint32_t csi, uint32_t kind, uint32_t status, uint64_t info)
{
	struct base_csf_notification n;
	struct base_gpu_queue_group_error *e = &n.payload.csg_error.error;

	bzero(&n, sizeof(n));
	n.type = BASE_CSF_NOTIFICATION_GPU_QUEUE_GROUP_ERROR;
	n.payload.csg_error.handle = (uint8_t)handle;
	switch (kind) {
	case 1:
		e->error_type = BASE_GPU_QUEUE_GROUP_ERROR_FATAL;
		e->payload.fatal_group.status = status;
		e->payload.fatal_group.sideband = info;
		break;
	case 2:
		e->error_type = BASE_GPU_QUEUE_GROUP_QUEUE_ERROR_FATAL;
		e->payload.fatal_queue.status = status;
		e->payload.fatal_queue.sideband = info;
		e->payload.fatal_queue.csi_index = (uint8_t)csi;
		break;
	case 3:
		e->error_type = BASE_GPU_QUEUE_GROUP_QUEUE_ERROR_FAULT;
		e->payload.fault_queue.status = status;
		e->payload.fault_queue.sideband = info;
		e->payload.fault_queue.csi_index = (uint8_t)csi;
		break;
	case 4:
		e->error_type = BASE_GPU_QUEUE_GROUP_ERROR_TIMEOUT;
		break;
	default:
		e->error_type = BASE_GPU_QUEUE_GROUP_ERROR_TILER_HEAP_OOM;
		break;
	}
	if (kind == 1 || kind == 2 || kind == 5) {
		struct kb_group *gr = handle < KB_CTX_GROUPS ? c->grp[handle] : NULL;
		if (gr != NULL) {
			gr->fatal = 1;
			gr->fatal_queues |= kind == 1 ? (1u << gr->cs_count) - 1 : 1u << csi;
		}
	}
	kb_notify(c, &n);
}

/* ---- the firmware's group and stream interfaces ---- */
static volatile uint32_t *csg_in(uint32_t s) { return shp(*(uint32_t *)(g.shared + FW_GROUP_CTRL + s * g.group_stride + 4)); }
static volatile uint32_t *csg_out(uint32_t s) { return shp(*(uint32_t *)(g.shared + FW_GROUP_CTRL + s * g.group_stride + 8)); }
static volatile uint32_t *
cs_in(uint32_t s, uint32_t i)
{
	return shp(*(uint32_t *)(g.shared + FW_GROUP_CTRL + s * g.group_stride + FW_STREAM_CTRL + i * g.stream_stride + 4));
}
static volatile uint32_t *
cs_out(uint32_t s, uint32_t i)
{
	return shp(*(uint32_t *)(g.shared + FW_GROUP_CTRL + s * g.group_stride + FW_STREAM_CTRL + i * g.stream_stride + 8));
}
static void
glb_doorbell_csg(uint32_t s)
{
	g.glb_in[2] = (g.glb_in[2] & ~(1u << s)) | ((g.glb_out[2] ^ (1u << s)) & (1u << s));
	mb();
	doorbell(0);
}
static uint32_t io_mcu(int slot) { return KB_IO_MCU_VA + (uint32_t)slot * 0x10000u; }

static void
mcu_flush(void)
{
	mb();
	wr(g.regs, MMU_AS(0) + AS_LOCKADDR, 47); wr(g.regs, MMU_AS(0) + AS_LOCKADDR + 4, 0);
	as_cmd(0, AS_CMD_LOCK); as_cmd(0, AS_CMD_FLUSH_MEM); as_cmd(0, AS_CMD_UNLOCK);
}

static void
mcu_unmap(uint32_t va)
{
	volatile uint64_t *root = (volatile uint64_t *)g.pt0.kva, *t = root;

	for (int lvl = 0; lvl < 3; lvl++) {
		uint32_t i = (uint32_t)(((uint64_t)va >> (39 - 9 * lvl)) & 511);
		if (!(t[i] & 1)) {
			return;
		}
		t = pool_kva(t[i] & 0x0000FFFFFFFFF000ull);
	}
	t[(va >> 12) & 511] = 0;
}

/* whether nothing is mapped at an MCU address (the firmware's sections are where its image says) */
static bool
mcu_free(uint32_t va)
{
	volatile uint64_t *t = (volatile uint64_t *)g.pt0.kva;

	for (int lvl = 0; lvl < 3; lvl++) {
		uint32_t i = (uint32_t)(((uint64_t)va >> (39 - 9 * lvl)) & 511);
		if (!(t[i] & 1)) {
			return true;
		}
		t = pool_kva(t[i] & 0x0000FFFFFFFFF000ull);
	}
	return !(t[(va >> 12) & 511] & 1);
}

/* ---- address spaces ---- */
static int
as_get(uint64_t root)
{
	for (int i = 1; i < 8; i++) {
		if (kb.as_ref[i] && kb.as_root[i] == root) {
			kb.as_ref[i]++;
			return i;
		}
	}
	for (int i = 1; i < 8; i++) {
		if (!kb.as_ref[i] && (g.as_present & (1u << i))) {
			if (as_set((uint32_t)i, root)) {
				return -1;
			}
			kb.as_root[i] = root;
			kb.as_ref[i] = 1;
			return i;
		}
	}
	return -1;
}

static void
as_put(int as)
{
	if (as > 0 && kb.as_ref[as] && --kb.as_ref[as] == 0) {
		if (!kb.want_reset) {           /* (a stuck GPU does not answer, half a second each; the reset disables it) */
			as_disable((uint32_t)as);
		}
		kb.as_root[as] = 0;
	}
}

/* ---- groups (kgroup.c) ---- */
/* how long any group had work since the last report (kb_report: the GPU's busy share) */
static uint64_t kb_busy_since, kb_busy_abs;
static uint64_t kb_busy_mono;                           /* (the same, never reset: the clock governor's windows) */
static void
group_busy(struct kb_group *gr)
{
	if (!gr->busy) {
		gr->busy = 1;
		gr->stuck_since = mach_absolute_time();
		if (kb.busy++ == 0) {
			kb_busy_since = mach_absolute_time();
		}
	}
}
static void
group_unbusy(struct kb_group *gr)
{
	if (gr->busy) {
		gr->busy = 0;
		if (--kb.busy == 0 && kb_busy_since != 0) {
			const uint64_t d = mach_absolute_time() - kb_busy_since;
			kb_busy_abs += d;
			kb_busy_mono += d;
			kb_busy_since = 0;
		}
	}
}

static void
cs_kernel_doorbell(struct kb_group *gr, uint32_t csi_mask)
{
	volatile uint32_t *sin = csg_in((uint32_t)gr->slot), *sout = csg_out((uint32_t)gr->slot);

	sin[2] = (sin[2] & ~csi_mask) | ((sout[2] ^ csi_mask) & csi_mask);   /* CSG_DB_REQ toggles: read the CS input */
	glb_doorbell_csg((uint32_t)gr->slot);
}

/* CS set-up, as kbase program_cs / panthor cs_slot_prog_locked */
static void
cs_prog(struct kb_group *gr, uint32_t csi)
{
	volatile uint32_t *cin = cs_in((uint32_t)gr->slot, csi);
	uint32_t m = 7 | CS_REQ_EXTRACT_EVENT | CS_REQ_IDLE_SYNC_WAIT | CS_REQ_IDLE_EMPTY;

	*(volatile uint64_t *)(cin + 4) = gr->q[csi].ring_va;
	cin[6] = gr->q[csi].ring_size;
	*(volatile uint64_t *)(cin + 12) = io_mcu(gr->slot) + 0x0000 + gr->q[csi].io_off;     /* input page */
	*(volatile uint64_t *)(cin + 14) = io_mcu(gr->slot) + 0x1000 + gr->q[csi].io_off;     /* output page */
	cin[1] = (gr->q[csi].priority & 0xF) | (((uint32_t)gr->slot + 1) << 8);               /* CS_CONFIG: priority, doorbell */
	cin[3] = CS_EXC;                                                                        /* CS_ACK_IRQ_MASK */
	cin[0] = (cin[0] & ~m) | 1 | CS_REQ_EXTRACT_EVENT | CS_REQ_IDLE_SYNC_WAIT | CS_REQ_IDLE_EMPTY;
}

static void
cs_stop(struct kb_group *gr, uint32_t csi)
{
	cs_in((uint32_t)gr->slot, csi)[0] &= ~7u;
}

static int
io_map_slot(struct kb_group *gr)
{
	uint64_t page = gr->ctx->page;

	if (gr->io_pa == 0) {
		return 0;
	}
	if (pt_map(&g.pt0, &g.pt0_used, io_mcu(gr->slot), gr->io_pa + page, PTE_ATTR_NC, 0, 1) ||
	    pt_map(&g.pt0, &g.pt0_used, io_mcu(gr->slot) + 0x1000, gr->io_pa + 2 * page, PTE_ATTR_NC, 0, 1)) {
		return ENOMEM;
	}
	mcu_flush();
	return 0;
}

static void
io_unmap_slot(struct kb_group *gr)
{
	if (gr->io_pa == 0 || gr->slot < 0) {
		return;
	}
	mcu_unmap(io_mcu(gr->slot));
	mcu_unmap(io_mcu(gr->slot) + 0x1000);
	mcu_flush();
}

/* a group's priority in slot S (15: group_fair's lift): the window server's 14, the others below by their slot */
static uint32_t gpu_ui_first = 1;

static uint32_t
group_prio(const struct kb_group *gr, uint32_t s)
{
	if (!gpu_ui_first) {
		return 14u - (s & 7u);
	}
	return strcmp(gr->ctx->name, "backboardd") == 0 ? 14u : 13u - (s & 7u);
}

/* program a group into its slot (gr->slot, gr->as set) and START it, or RESUME it from its saved suspend buffer */
static int
group_start(struct kb_group *gr)
{
	uint32_t s = (uint32_t)gr->slot, db = 0, st = gr->saved ? CSG_STATE_RESUME : CSG_STATE_START;
	volatile uint32_t *sin = csg_in(s), *sout = csg_out(s);

	if (io_map_slot(gr)) {
		return ENOMEM;
	}
	if (gr->saved && gr->save != NULL) {
		bcopy(gr->save, kb.susp[s].kva, g.suspend_size);
	}
	for (uint32_t i = 0; i < gr->cs_count; i++) {
		if (gr->q[i].bound) {
			cs_prog(gr, i);
			db |= 1u << i;
		}
	}
	*(volatile uint64_t *)(sin + 8) = gr->compute_mask;
	*(volatile uint64_t *)(sin + 10) = gr->fragment_mask;
	sin[12] = (uint32_t)gr->tiler_mask;
	{
		uint32_t cmax = MIN(gr->compute_max, g.ncores);
		uint32_t fmax = MIN(gr->fragment_max, g.ncores);
		uint32_t tmax = MIN(gr->tiler_max, 1u);
		uint32_t prio = group_prio(gr, s);
		gr->boost_since = 0;
		sin[13] = (cmax & 0xFF) | ((fmax & 0xFF) << 8) | ((tmax & 0xF) << 16) | (prio << 28);
		sin[14] = 0;
	}
	*(volatile uint64_t *)(sin + 16) = KB_SUSP_MCU_VA + s * KB_SUSP_STEP;
	*(volatile uint64_t *)(sin + 18) = 0;
	sin[20] = (uint32_t)gr->as;                                         /* CSG_CONFIG: address space */
	sin[1] = CSG_REQ_SYNC_UPDATE | CSG_REQ_IDLE | CSG_REQ_PROGRESS_TIMER | 7 | (1u << 4);
	sin[2] = (sin[2] & ~db) | ((sout[2] ^ db) & db);
	sin[0] = (sin[0] & ~(7u | (1u << 4))) | st | ((sout[0] ^ (1u << 4)) & (1u << 4));   /* START/RESUME + EP_CFG */
	glb_doorbell_csg(s);
	if (wait_ack(&sin[0], &sout[0], 7 | (1u << 4), 100000)) {
		printf("zkbase: group %u: %s timeout in slot %u (req %x ack %x)\n", gr->id, gr->saved ? "resume" : "start", s,
		    sin[0], sout[0]);
		return ETIMEDOUT;
	}
	gr->started = 1;
	gr->saved = 0;
	return 0;
}

/* the GPU must be reset: the service thread does it next (kb_gpu_reset) */
static void
kb_reset_ask(void)
{
	kb.want_reset = 1;
	os_atomic_or(&kb.irq_job, 0x40000000u, relaxed);
	thread_wakeup((event_t)&kb.irq_job);
}

static void
group_stop(struct kb_group *gr)
{
	volatile uint32_t *sin, *sout;

	if (!gr->started || gr->slot < 0) {
		return;
	}
	sin = csg_in((uint32_t)gr->slot);
	sout = csg_out((uint32_t)gr->slot);
	sin[0] &= ~7u;                                                      /* CSG_REQ.STATE = TERMINATE */
	glb_doorbell_csg((uint32_t)gr->slot);
	if (wait_ack(&sin[0], &sout[0], 7, 200000)) {
		printf("zkbase: group %u: terminate timeout in slot %d: the GPU will be reset\n", gr->id, gr->slot);
		kb_reset_ask();
	}
	gr->started = 0;
}

/* take a resident group out of its slot: SUSPEND and keep its state, or TERMINATE it */
static void
group_evict(struct kb_group *gr, int keep)
{
	uint32_t s;
	volatile uint32_t *sin, *sout;

	if (gr->slot < 0) {
		return;
	}
	s = (uint32_t)gr->slot;
	sin = csg_in(s);
	sout = csg_out(s);
	group_unbusy(gr);
	if (gr->started && keep) {
		if (gr->save == NULL) {
			gr->save = kalloc_data(g.suspend_size, Z_WAITOK);
		}
		sin[0] = (sin[0] & ~7u) | CSG_STATE_SUSPEND;
		glb_doorbell_csg(s);
		if (gr->save != NULL && !wait_ack(&sin[0], &sout[0], 7, 200000)) {
			uint32_t idle = sout[CSGO_STATUS_STATE] & 1, sync = 0;
			for (uint32_t i = 0; i < gr->cs_count; i++) {
				if (gr->q[i].bound && (cs_out(s, i)[CSO_STATUS_WAIT] & 0x80000000u)) {
					sync = 1;
				}
			}
			bcopy(kb.susp[s].kva, gr->save, g.suspend_size);
			gr->saved = 1;
			gr->started = 0;
			gr->runnable = !idle;
			gr->sync_blocked = idle && sync;
			if (gr->runnable && !gr->wait_since) {
				gr->wait_since = mach_absolute_time();
			}
			kb.n_evict++;
		} else {
			printf("zkbase: group %u: suspend failed in slot %u\n", gr->id, s);
			notify_error(gr->ctx, gr->handle, 0, 1, 0, 0);
			group_stop(gr);
			gr->saved = 0;
			gr->runnable = 0;
			gr->sync_blocked = 0;
		}
	} else {
		group_stop(gr);
		gr->saved = 0;
	}
	io_unmap_slot(gr);
	as_put(gr->as);
	gr->as = -1;
	kb.slot[s] = NULL;
	gr->slot = -1;
	gr->started = 0;
}

static int
slot_free(void)
{
	for (uint32_t i = 0; i < kb.nslots; i++) {
		if (kb.slot[i] == NULL) {
			return (int)i;
		}
	}
	return -1;
}

/* the resident group to suspend for gr: idle ones first, then the least recently kicked of those that had their slice;
 * as >= 0: only groups in that address space */
static struct kb_group *
group_victim(struct kb_group *gr, uint64_t now, int as)
{
	struct kb_group *best = NULL;
	int best_idle = 0;

	for (uint32_t s = 0; s < kb.nslots; s++) {
		struct kb_group *v = kb.slot[s];
		int idle;
		if (v == NULL || v == gr || !v->started || (as >= 0 && v->as != as)) {
			continue;
		}
		idle = !v->busy;
		if (!idle && now - v->res_since < kb.slice) {
			continue;
		}
		if (best == NULL || (idle && !best_idle) || (idle == best_idle && v->last_kick < best->last_kick)) {
			best = v;
			best_idle = idle;
		}
	}
	return best;
}

/* an address space for gr's context: its own if a resident group has it, a free one, or one freed by suspending the
 * groups of the least recently active other context */
static int
group_as(struct kb_group *gr, uint64_t now)
{
	int as = as_get(gr->ctx->root_pa);

	while (as < 0) {
		struct kb_group *v = NULL, *w;
		int vas;
		for (uint32_t s = 0; s < kb.nslots; s++) {
			w = kb.slot[s];
			if (w != NULL && w != gr && w->started && w->as > 0 && (v == NULL || w->last_kick < v->last_kick) &&
			    (now - w->res_since >= kb.slice || !w->busy)) {
				v = w;
			}
		}
		if (v == NULL) {
			return -1;
		}
		vas = v->as;
		while ((w = group_victim(gr, now + kb.slice, vas)) != NULL) {
			group_evict(w, 1);
		}
		if (v->slot >= 0) {
			group_evict(v, 1);
		}
		as = as_get(gr->ctx->root_pa);
	}
	return as;
}

/* make gr resident: a slot, an address space, START or RESUME */
static int
group_resident(struct kb_group *gr, uint64_t now)
{
	int s, r;

	if (gr->slot >= 0) {
		return 0;
	}
	s = slot_free();
	if (s < 0) {
		struct kb_group *v = group_victim(gr, now, -1);
		if (v == NULL) {
			return EBUSY;
		}
		s = v->slot;
		group_evict(v, 1);
	}
	gr->slot = s;
	gr->as = group_as(gr, now);
	if (gr->as < 0) {
		gr->slot = -1;
		return EBUSY;
	}
	kb.slot[s] = gr;
	r = group_start(gr);
	if (r) {
		io_unmap_slot(gr);
		as_put(gr->as);
		gr->as = -1;
		kb.slot[s] = NULL;
		gr->slot = -1;
		return r;
	}
	if (gr->wait_since) {
		kb.n_resume++;
	}
	gr->res_since = now;
	gr->wait_since = 0;
	return 0;
}

/* bring back suspended groups that have work, oldest first */
static void
group_sched(void)
{
	uint64_t now = mach_absolute_time();

	for (;;) {
		struct kb_group *w = NULL;
		for (uint32_t i = 0; i < KB_MAX_GROUPS; i++) {
			struct kb_group *gr = kb.all[i];
			if (gr != NULL && gr->slot < 0 && gr->runnable && gr->wait_since &&
			    (w == NULL || gr->wait_since < w->wait_since)) {
				w = gr;
			}
		}
		if (w == NULL || group_resident(w, now) != 0) {
			break;
		}
		group_busy(w);
		doorbell((uint32_t)w->slot + 1);
	}
}

static void
group_free(struct kb_group *gr)
{
	group_evict(gr, 0);
	group_unbusy(gr);
	if (gr->id) {
		kb.all[gr->id - 1] = NULL;
	}
	if (gr->handle < KB_CTX_GROUPS && gr->ctx->grp[gr->handle] == gr) {
		gr->ctx->grp[gr->handle] = NULL;
	}
	if (gr->io_map != NULL) {
		kbm_free(gr->io_map);
	}
	if (gr->io_pa != 0) {
		pp_free(gr->io_pa, (uint32_t)(3 * gr->ctx->page / 4096));
	}
	if (gr->save != NULL) {
		kfree_data(gr->save, g.suspend_size);
	}
	kfree_type(struct kb_group, gr);
}

/* ---- the service: interrupts' news, events, faults, the tiler heap's OOM, the scheduler ---- */
static uint64_t
heap_chunk(struct kb_ctx *c, uint64_t heap_va, int *found)
{
	*found = 0;
	for (uint32_t i = 0; i < KB_MAX_HEAPS; i++) {
		if (c->heap[i].heap_va != heap_va || heap_va == 0) {
			continue;
		}
		*found = 1;
		if (c->heap[i].next < c->heap[i].spare_count) {
			uint64_t va = c->heap[i].spare_va + (uint64_t)c->heap[i].next++ * c->heap[i].chunk_size;
			return (va & ~0xFFFull) | (c->heap[i].chunk_size >> 12);    /* kbase encode_chunk_ptr */
		}
		if (c->heap[i].grow_used < c->heap[i].ngrow) {
			uint64_t va = c->heap[i].grow[c->heap[i].grow_used++]->gpu_va;
			return (va & ~0xFFFull) | (c->heap[i].chunk_size >> 12);
		}
		if (!c->heap[i].grow_failed && c->heap[i].ngrow < KB_HEAP_GROW &&
		    c->heap[i].total + c->heap[i].ngrow < c->heap[i].max_chunks) {
			c->heap[i].want = 1;                                        /* kb_service grows it, then answers */
			*found = 2;
		}
		return 0;
	}
	return 0;
}

static void
slot_service(uint32_t s)
{
	struct kb_group *gr = kb.slot[s];
	volatile uint32_t *sin = csg_in(s), *sout = csg_out(s);
	uint32_t ev, irq, db = 0, wake = 0;

	if (gr == NULL) {
		return;
	}
	ev = (sin[0] ^ sout[0]) & (CSG_REQ_SYNC_UPDATE | CSG_REQ_IDLE | CSG_REQ_PROGRESS_TIMER);
	irq = sout[3] ^ sin[3];
	if (ev) {
		sin[0] ^= ev;                                                   /* acknowledge the group's events */
		wake = 1;
		if (ev & CSG_REQ_IDLE) {
			gr->idle_t = mach_absolute_time();
			group_unbusy(gr);
		}
		if (ev & CSG_REQ_PROGRESS_TIMER) {
			printf("zkbase: %s[%d] group %u slot %u: PROGRESS_TIMER timeout!\n",
			    gr->ctx->name, gr->ctx->pid, gr->id, s);
			/* some 3 s of the shader cores without progress: the group is stopped, as kbase's handle_progress_timer_event
			 * does; if it does not stop, group_stop asks for the reset */
			notify_error(gr->ctx, gr->handle, 0, 1, 0, 0);
			notify_event(gr->ctx);
			group_evict(gr, 0);
			gr->runnable = 0;
			gr->sync_blocked = 0;
			return;
		}
	}
	for (uint32_t i = 0; i < gr->cs_count; i++) {
		volatile uint32_t *cin, *cout;
		uint32_t x;
		if (!(irq & (1u << i))) {
			continue;
		}
		cin = cs_in(s, i);
		cout = cs_out(s, i);
		x = (cin[0] ^ cout[0]) & CS_EXC;
		if (x & CS_REQ_FATAL) {
			uint64_t info = *(volatile uint64_t *)(cout + CSO_FATAL_INFO);
			kb.n_fatal++;
			notify_error(gr->ctx, gr->handle, i, 2, cout[CSO_FATAL], info);
			printf("zkbase: %s[%d] group %u CS %u fatal %x info %llx\n", gr->ctx->name, gr->ctx->pid, gr->id, i,
			    cout[CSO_FATAL], info);
			cin[0] = (cin[0] & ~CS_REQ_FATAL) | (cout[0] & CS_REQ_FATAL);
		}
		if (x & CS_REQ_FAULT) {
			uint64_t info = *(volatile uint64_t *)(cout + CSO_FAULT_INFO);
			kb.n_fault++;
			notify_error(gr->ctx, gr->handle, i, 3, cout[CSO_FAULT], info);
			if (kb.n_fault <= 20) {
				printf("zkbase: %s[%d] group %u CS %u fault %x info %llx\n", gr->ctx->name, gr->ctx->pid, gr->id, i,
				    cout[CSO_FAULT], info);
			}
			cin[0] = (cin[0] & ~CS_REQ_FAULT) | (cout[0] & CS_REQ_FAULT);
			db |= 1u << i;
		}
		if (x & CS_REQ_TILER_OOM) {
			uint32_t vt_start = cout[CSO_HEAP_VT_START], vt_end = cout[CSO_HEAP_VT_END], frag_end = cout[CSO_HEAP_FRAG_END];
			uint64_t heap_va = *(volatile uint64_t *)(cout + CSO_HEAP_ADDRESS), ptr = 0;
			int found = 0;
			if (frag_end <= vt_end && vt_end < vt_start) {
				ptr = heap_chunk(gr->ctx, heap_va, &found);
				if (found == 2) {
					/* no chunk left: answered once heap_grow has made one (the CS's interrupt stays pending) */
					kb.heap_grow = 1;
					irq &= ~(1u << i);
					continue;
				}
				if (!ptr && !found) {
					notify_error(gr->ctx, gr->handle, i, 5, 0, heap_va);
				}
			}
			kb.n_oom++;
			*(volatile uint64_t *)(cin + CSI_TILER_HEAP_START) = ptr;
			*(volatile uint64_t *)(cin + CSI_TILER_HEAP_END) = ptr;
			cin[0] = (cin[0] & ~CS_REQ_TILER_OOM) | (cout[0] & CS_REQ_TILER_OOM);
			db |= 1u << i;
		}
		wake = 1;
	}
	sin[3] ^= irq;                                                      /* CSG_IRQ_ACK = CSG_IRQ_REQ */
	if (db) {
		cs_kernel_doorbell(gr, db);
	}
	/* the doorbell page Mesa writes while the stream is active: rung here */
	if (gr->io_pa != 0) {
		volatile uint32_t *bell = (volatile uint32_t *)pool_kva(gr->io_pa);
		if (*bell != 0) {
			*bell = 0;
			mb();
			gr->last_kick = mach_absolute_time();
			group_busy(gr);
			doorbell(s + 1);
			kb.n_softdb++;
		}
	}
	if (wake) {
		notify_event(gr->ctx);
		if (ev & CSG_REQ_SYNC_UPDATE) {
			/* a sync object changed: suspended groups waiting on one may go on */
			for (uint32_t i = 0; i < KB_MAX_GROUPS; i++) {
				struct kb_group *w = kb.all[i];
				if (w != NULL && w->slot < 0 && w->sync_blocked) {
					w->sync_blocked = 0;
					w->runnable = 1;
					if (!w->wait_since) {
						w->wait_since = mach_absolute_time();
					}
				}
			}
		}
	}
}

/* an address space's fault registers, read while its interrupt bit is still set (the clear may reset them) */
static void
kb_fault_capture(uint32_t mmu)
{
	for (int as = 0; as < 8; as++) {
		if (mmu & ((1u << as) | (1u << (as + 16)))) {
			uint32_t st = rd(g.regs, MMU_AS(as) + AS_FAULTSTAT);
			if (st != 0 || kb.fault_st[as] == 0) {
				kb.fault_st[as] = st;
				kb.fault_lo[as] = rd(g.regs, MMU_AS(as) + AS_FAULTADDR);
				kb.fault_hi[as] = rd(g.regs, MMU_AS(as) + AS_FAULTADDR + 4);
				kb.fault_x[as] = rd(g.regs, MMU_AS(as) + 0x38);     /* AS_FAULTEXTRA */
			}
		}
	}
}

static void
mmu_service(uint32_t mmu)
{
	for (int as = 0; as < 8; as++) {
		uint32_t st, lo, hi;
		if (!(mmu & ((1u << as) | (1u << (as + 16))))) {
			continue;
		}
		kb_fault_capture(mmu);
		st = kb.fault_st[as];
		lo = kb.fault_lo[as];
		hi = kb.fault_hi[as];
		if (kb.n_mmu < 20 && st != 0) {
			printf("zkbase: MMU interrupt %x: AS %d status %x address %x%08x extra %x, AS status %x\n", mmu, as, st, hi, lo,
			    kb.fault_x[as], rd(g.regs, MMU_AS(as) + AS_STATUS));
		}
		kb.fault_st[as] = 0;
		if (st == 0) {
			/* bits 16+ with no fault status: what the AS commands (LOCK/FLUSH/UPDATE) raise on this GPU, no fault
			 * (WinOnP8's driver ignores MMU interrupts altogether; real faults also come as CS FAULTs) */
			continue;
		}
		kb.n_mmu++;
		/* the groups in that address space are stopped (kbase kills the context's groups) */
		for (uint32_t s = 0; s < kb.nslots; s++) {
			struct kb_group *gr = kb.slot[s];
			if (gr != NULL && gr->as == as) {
				if (kb.n_mmu <= 20) {
					printf("zkbase: %s[%d] GPU page fault in AS %d: status %x at %x%08x (group %u)\n", gr->ctx->name,
					    gr->ctx->pid, as, st, hi, lo, gr->id);
					explain_gpu(gr->ctx, ((uint64_t)hi << 32) | lo);
				}
				notify_error(gr->ctx, gr->handle, 0, 1, st, ((uint64_t)hi << 32) | lo);
				notify_event(gr->ctx);
				group_evict(gr, 0);
				gr->runnable = 0;
			}
		}
		as_cmd((uint32_t)as, AS_CMD_UNLOCK);
	}
	wr(g.regs, MMU_IRQ_CLEAR, mmu);
}

/*
 * A group stays busy until the firmware says it went idle (CSG_REQ_IDLE). A group kicked with nothing new for it -- or
 * made resident with nothing to do -- never goes from active to idle, so that event never comes: it stayed "busy" for
 * good (2026-12-17: GradientPosterExtension and chronod, command pointer 0, rings empty), and with it the service woke
 * every millisecond and the GPU's clock was held fast: the phone ran hot doing nothing. So a group still busy 20 ms after
 * its last kick has its status asked for (CSG_REQ_STATUS_UPDATE, as the hang report does), and once the firmware has
 * answered, it is idle if the firmware says so (CSG_STATUS_STATE bit 0) and its rings hold nothing more (insert ==
 * extract in the user IO pages).
 */
static uint64_t kb_n_swept;
static void
kb_idle_sweep(void)
{
	uint64_t now = mach_absolute_time();

	for (uint32_t s = 0; s < kb.nslots; s++) {
		struct kb_group *gr = kb.slot[s];
		volatile uint32_t *sin, *sout;
		bool empty = true;

		if (gr == NULL || !gr->busy || now - gr->last_kick < 20 * kb.ms) {
			if (gr != NULL) {
				gr->su_asked = 0;
			}
			continue;
		}
		sin = csg_in(s);
		sout = csg_out(s);
		if (!gr->su_asked) {
			sin[0] = (sin[0] & ~CSG_REQ_STATUS_UPDATE) | ((sout[0] ^ CSG_REQ_STATUS_UPDATE) & CSG_REQ_STATUS_UPDATE);
			glb_doorbell_csg(s);
			gr->su_asked = 1;
			continue;
		}
		if ((sin[0] ^ sout[0]) & CSG_REQ_STATUS_UPDATE) {
			continue;                               /* not answered yet */
		}
		gr->su_asked = 0;
		if (!(sout[CSGO_STATUS_STATE] & 1)) {
			continue;                               /* working */
		}
		if (gr->io_pa != 0) {
			uint64_t page = gr->ctx->page;
			for (uint32_t i = 0; i < gr->cs_count && empty; i++) {
				if (!gr->q[i].bound) {
					continue;
				}
				uint64_t ins = *(volatile uint64_t *)((volatile uint8_t *)pool_kva(gr->io_pa + page) + gr->q[i].io_off);
				uint64_t ext = *(volatile uint64_t *)((volatile uint8_t *)pool_kva(gr->io_pa + 2 * page) + gr->q[i].io_off);
				empty = ins == ext;
			}
		}
		if (empty) {
			gr->idle_t = now;
			group_unbusy(gr);
			kb_n_swept++;
		}
	}
}

/*
 * A tiler heap out of chunks, its spare pool used up: one more chunk for each heap that asked (heap_chunk's want), up to
 * the max_chunks Mesa gave TILER_HEAP_INIT (64 x 2 MB). The 16 MB pool alone left a big scene's single render pass with
 * nothing to wait for: the CS sat in TILER_OOM for good, the GPU 100% busy at its top clock (82 C) and the command
 * buffer never done -- Unity2025Poster's editor killed by the 10 s scene-create watchdog, 2026-12-18. kernel_alloc lets
 * kb.lock go, so the context is pinned (grow_busy) against kb_close meanwhile.
 */
static struct kb_alloc *kernel_alloc(struct kb_ctx *c, uint64_t size);
static void alloc_free(struct kb_ctx *c, struct kb_alloc *a);

static void
heap_grow(void)
{
	for (int m = 1; m <= KB_MAX_CTX; m++) {
		struct kb_ctx *c = kb.ctx[m];
		if (c == NULL) {
			continue;
		}
		for (uint32_t i = 0; i < KB_MAX_HEAPS; i++) {
			if (!c->heap[i].want) {
				continue;
			}
			uint64_t heap_va = c->heap[i].heap_va;
			uint32_t size = c->heap[i].chunk_size;
			c->heap[i].want = 0;
			c->grow_busy++;                                 /* (kernel_alloc and alloc_free let kb.lock go) */
			struct kb_alloc *a = kernel_alloc(c, size);
			if (c->heap[i].heap_va != heap_va) {                /* terminated meanwhile */
				if (a != NULL) {
					alloc_free(c, a);
				}
			} else if (a == NULL || c->heap[i].ngrow >= KB_HEAP_GROW) {
				c->heap[i].grow_failed = 1;
				printf("zkbase: %s[%d]: tiler heap %#llx cannot grow past %u chunks\n", c->name, c->pid,
				    heap_va, c->heap[i].total + c->heap[i].ngrow);
				if (a != NULL) {
					alloc_free(c, a);
				}
			} else {
				c->heap[i].grow[c->heap[i].ngrow++] = a;
				kb.n_grow++;
				if (c->heap[i].ngrow == 1 || (c->heap[i].ngrow & 15) == 0) {
					printf("zkbase: %s[%d]: tiler heap %#llx grown to %u chunks of %u KB\n", c->name, c->pid,
					    heap_va, c->heap[i].total + c->heap[i].ngrow, size >> 10);
				}
			}
			if (--c->grow_busy == 0) {
				thread_wakeup(&c->grow_busy);
			}
		}
	}
}

/*
 * The slots' priorities are strict in the firmware: while the group of a higher one always has work, the lower ones get
 * nothing at all. The window server redrawing without a pause (the wallpaper picker, 2026-12-22) kept every other
 * program's jobs from running until the plug-in gave them up after 5 s, their results zeros: blank pictures. So a group
 * that has been busy for 8 ms with its rings not advancing goes to the top priority until it advances (4 ms at least) or
 * goes idle, 16 ms at most; one group at a time, the one stuck longest first. Since 2026-12-23 the window server's group
 * is above all others (group_prio), and the lift comes after 40 ms, for 6 at most: the lock screen's wallpaper, a 3D
 * scene of 8 ms a frame, had the higher slot and the notification sheet waited for it. The priority of a running group is
 * changed as kbase does (update_csg_slot_priority): CSG_EP_REQ and the EP_CFG toggle.
 */
static bool
group_set_prio(struct kb_group *gr, uint32_t prio)
{
	volatile uint32_t *sin = csg_in((uint32_t)gr->slot), *sout = csg_out((uint32_t)gr->slot);

	if ((sin[0] ^ sout[0]) & (1u << 4)) {
		return false;                                               /* the last change is not taken yet */
	}
	sin[13] = (sin[13] & 0x0FFFFFFFu) | (prio << 28);
	sin[0] ^= 1u << 4;
	glb_doorbell_csg((uint32_t)gr->slot);
	return true;
}

static void
group_fair(void)
{
	const uint64_t now = mach_absolute_time();
	struct kb_group *top = NULL, *worst = NULL;

	for (uint32_t s = 0; s < kb.nslots; s++) {
		struct kb_group *gr = kb.slot[s];
		uint64_t ext = 0;

		if (gr == NULL || !gr->started) {
			continue;
		}
		for (uint32_t i = 0; gr->io_pa != 0 && i < gr->cs_count; i++) {
			if (gr->q[i].bound) {
				ext += *(volatile uint64_t *)((volatile uint8_t *)pool_kva(gr->io_pa + 2 * gr->ctx->page) + gr->q[i].io_off);
			}
		}
		if (ext != gr->stuck_ext) {
			gr->stuck_ext = ext;
			gr->stuck_since = now;
		}
		if (gr->boost_since != 0) {
			const uint64_t up = now - gr->boost_since;

			if (gr->busy && kb.busy > 1 && up < (gpu_ui_first ? 6 : 16) * kb.ms && (up < 4 * kb.ms || gr->stuck_since < gr->boost_since)) {
				top = gr;
			} else if (group_set_prio(gr, group_prio(gr, s))) {
				gr->boost_since = 0;
				gr->stuck_since = now;
			} else {
				top = gr;
			}
		} else if (gr->busy && now - gr->stuck_since >= (gpu_ui_first ? 40 : 8) * kb.ms &&
		    (worst == NULL || gr->stuck_since < worst->stuck_since)) {
			worst = gr;
		}
	}
	if (top == NULL && worst != NULL && kb.busy > 1 && group_set_prio(worst, 15)) {
		worst->boost_since = now;
		kb.n_boost++;
	}
}

/*
 * The GPU reset (mali_kbase_csf_reset_gpu.c): a shader that never ends keeps its cores for good, and with them everybody's
 * frames (2026-12-22: the screen froze until a restart). The other groups are suspended, those that can be; the GPU is reset, its
 * firmware loaded and booted again; group_sched resumes the suspended ones from their buffers. A group that could not be
 * suspended is lost, though not to blame: a kick answers ECONNRESET (EIO: its own fault) and the plug-in makes its queue again
 * (mn_queue_recover). kb.lock held, on the service thread.
 */
static void
kb_gpu_reset(void)
{
	const uint64_t t0 = mach_absolute_time();
	const uint64_t end = zdeadline(150000);         /* for all of them together */
	uint32_t kept = 0, lost = 0;
	uint64_t ns;
	int r;

	for (uint32_t s = 0; s < kb.nslots; s++) {
		if (kb.slot[s] != NULL && kb.slot[s]->started) {
			csg_in(s)[0] = (csg_in(s)[0] & ~7u) | CSG_STATE_SUSPEND;
			glb_doorbell_csg(s);
		}
	}
	for (uint32_t s = 0; s < kb.nslots; s++) {
		struct kb_group *gr = kb.slot[s];

		if (gr == NULL) {
			continue;
		}
		while (kb.want_reset != 2 && gr->started && ((csg_in(s)[0] ^ csg_out(s)[0]) & 7u) && mach_absolute_time() < end) {
			delay(50);
		}
		if (kb.want_reset != 2 && gr->started && !((csg_in(s)[0] ^ csg_out(s)[0]) & 7u)) {
			group_evict(gr, 1);
			kept++;
			continue;
		}
		printf("zkbase: %s[%d] group %u: lost in the reset\n", gr->ctx->name, gr->ctx->pid, gr->id);
		gr->innocent = !gr->fatal;
		notify_error(gr->ctx, gr->handle, 0, 1, 0, 0);
		notify_event(gr->ctx);
		group_unbusy(gr);
		io_unmap_slot(gr);
		gr->started = gr->saved = gr->runnable = gr->sync_blocked = 0;
		gr->slot = gr->as = -1;
		kb.slot[s] = NULL;
		lost++;
	}
	for (int i = 1; i < 8; i++) {           /* (reset_init disables them all) */
		kb.as_ref[i] = 0;
		kb.as_root[i] = 0;
	}
	wr(g.regs, GPU_MCU_CONTROL, 0);
	(void)wait_bits(g.regs, GPU_MCU_STATUS, 0xFFFFFFFFu, 0, 20000);
	g.booted = 0;
	r = reset_init();
	if (r != 0) {
		printf("zkbase: soft reset failed (%d): a hard one\n", r);
		wr(g.regs, GPU_IRQ_CLEAR, 0x100);
		wr(g.regs, GPU_COMMAND, 0x201);
		(void)wait_bits(g.regs, GPU_IRQ_RAWSTAT, 0x100, 0x100, 100000);
		r = reset_init();
	}
	if (r == 0) {
		fw_reload();
		r = mcu_boot() != 0 ? -10 : glb_init() != 0 ? -11 : 0;
	}
	os_atomic_store(&kb.irq_job, 0, relaxed);
	os_atomic_store(&kb.irq_mmu, 0, relaxed);
	wr(g.regs, JOB_IRQ_CLEAR, 0xFFFFFFFFu);
	wr(g.regs, MMU_IRQ_CLEAR, 0xFFFFFFFFu);
	wr(g.regs, JOB_IRQ_MASK, 0x80000000u | ((1u << kb.nslots) - 1));
	wr(g.regs, MMU_IRQ_MASK, 0x0000FFFFu);
	kb.n_reset++;
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	printf("zkbase: GPU reset %u %s (%d) in %llu ms: %u groups kept, %u lost\n", kb.n_reset, r == 0 ? "done" : "FAILED", r,
	    ns / NSEC_PER_MSEC, kept, lost);
}

/* sysctl kern.hakios.gpu_resets: how many there were; =1: one now (a test); =2: one that loses every group resident */
static int
kb_resets_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int v = (int)kb.n_reset, error = sysctl_handle_int(oidp, &v, 0, req);

	if (error == 0 && req->newptr != USER_ADDR_NULL && (v == 1 || v == 2) && kb.up) {
		kb_reset_ask();
		kb.want_reset = (uint8_t)v;
	}
	return error;
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, gpu_resets, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, kb_resets_sysctl, "I",
    "resets of the GPU since the start; 1: one now; 2: one that loses the groups");

static void
kb_service(void)
{
	if (kb.want_reset) {
		kb_gpu_reset();
		kb.want_reset = 0;
	}
	uint32_t job = os_atomic_xchg(&kb.irq_job, 0, relaxed) | rd(g.regs, JOB_IRQ_RAWSTAT);
	uint32_t mmu = os_atomic_xchg(&kb.irq_mmu, 0, relaxed) | rd(g.regs, MMU_IRQ_RAWSTAT);

	if (job) {
		wr(g.regs, JOB_IRQ_CLEAR, job);
	}
	if (mmu) {
		mmu_service(mmu);
	}
	for (uint32_t s = 0; s < kb.nslots; s++) {
		slot_service(s);
	}
	if (kb.heap_grow) {
		kb.heap_grow = 0;
		heap_grow();
		for (uint32_t s = 0; s < kb.nslots; s++) {
			slot_service(s);
		}
	}
	kb_idle_sweep();
	group_sched();
	group_fair();
	pt_service();
}

static void
kb_irq(__unused void *context, uint32_t intid)
{
	if (intid == KB_JOB_INTID) {
		uint32_t r = rd(g.regs, JOB_IRQ_RAWSTAT);
		wr(g.regs, JOB_IRQ_CLEAR, r);
		os_atomic_or(&kb.irq_job, r | 0x40000000u, relaxed);
	} else {
		uint32_t r = rd(g.regs, MMU_IRQ_RAWSTAT);
		kb_fault_capture(r);
		wr(g.regs, MMU_IRQ_CLEAR, r);
		os_atomic_or(&kb.irq_mmu, r, relaxed);
	}
	kb.n_irq++;
	hakios_crumb(37, (uint32_t)kb.n_irq, 0);
	thread_wakeup((event_t)&kb.irq_job);
}

/* per ioctl number (cmd & 0xFF): calls and time inside, and time waiting for kb.lock, since the last report */
static uint32_t kb_ioc_n[256];
static uint64_t kb_ioc_abs[256], kb_ioc_lockwait;
static int gpu_level;                           /* (gpu_clock(), below): an index in gpu_levels, -1 unset, -2 none */
#define GPU_NLEVELS 7
static uint32_t gpu_levels[GPU_NLEVELS][2] = {   /* kHz, cores and L2 (Windows' table, win/gpu/gdvfs.c) */
	{ 150000, 160000 }, { 302000, 386000 }, { 419000, 531000 }, { 521000, 659000 }, { 649000, 749000 }, { 723000, 900000 },
	{ 890000, 900000 },
};
static uint64_t gpu_n_changes;
static int64_t gpu_temp;
static uint64_t gpu_clock_hvc(uint32_t domain, uint32_t khz);
extern uint64_t zacpm_gpu(uint32_t domain, uint32_t khz, int64_t *gpu_temp, uint64_t *cpu_temps, uint64_t *mhz);
static uint64_t gpu_cpu_temps, gpu_cpu_mhz;     /* (from the monitor's answer: CPU zones in C, cluster and MIF MHz) */
static bool zgpu_args;

struct kb_rep_snap {
	uint32_t ioc_n[256];
	uint64_t ioc_abs[256], ioc_lockwait;
	uint64_t n_kick, n_irq, n_poll, n_evict, n_resume, n_oom, n_fault, n_fatal, n_mmu, n_softdb;
	uint32_t pp_used, pp_pages;
	uint64_t ns, busy_abs;
};

static bool
kb_report_capture(struct kb_rep_snap *s)
{
	uint64_t now = mach_absolute_time(), ns;

	absolutetime_to_nanoseconds(now - kb.last_report, &ns);
	if (ns < 10ull * NSEC_PER_SEC || kb.n_kick == 0) {
		return false;
	}
	kb.last_report = now;
	bcopy(kb_ioc_n, s->ioc_n, sizeof(s->ioc_n));
	bcopy(kb_ioc_abs, s->ioc_abs, sizeof(s->ioc_abs));
	s->ioc_lockwait = kb_ioc_lockwait;
	bzero(kb_ioc_n, sizeof(kb_ioc_n));
	bzero(kb_ioc_abs, sizeof(kb_ioc_abs));
	kb_ioc_lockwait = 0;

	s->n_kick = kb.n_kick;
	s->n_irq = kb.n_irq;
	s->n_poll = kb.n_poll;
	s->n_evict = kb.n_evict;
	s->n_resume = kb.n_resume;
	s->n_oom = kb.n_oom;
	s->n_fault = kb.n_fault;
	s->n_fatal = kb.n_fatal;
	s->n_mmu = kb.n_mmu;
	s->n_softdb = kb.n_softdb;
	s->pp_used = kb.pp_used;
	s->pp_pages = kb.pp_pages;
	s->ns = ns;
	s->busy_abs = kb_busy_abs;
	if (kb_busy_since != 0) {
		s->busy_abs += now - kb_busy_since;
		kb_busy_mono += now - kb_busy_since;
		kb_busy_since = now;
	}
	kb_busy_abs = 0;

	{
		static uint64_t prev_irq = ~0ull;
		static uint32_t hung;
		hung = kb.busy != 0 && kb.n_irq == prev_irq ? hung + 1 : 0;
		if (hung >= 2) {                /* 20 s without an interrupt, work in hand */
			hung = 0;
			kb_reset_ask();
		}
		if (kb.busy != 0 && kb.n_irq == prev_irq) {
			printf("zkbase: HANG? GPU_STATUS %#x FLT %#x/%#llx GPU_RAW %#x JOB_RAW %#x MMU_RAW %#x MCU_ST %#x SHDR %#x/%#x TILER %#x/%#x L2 %#x/%#x\n",
			    rd(g.regs, 0x34), rd(g.regs, GPU_FAULTSTATUS),
			    ((uint64_t)rd(g.regs, 0x44) << 32) | rd(g.regs, 0x40),
			    rd(g.regs, GPU_IRQ_RAWSTAT), rd(g.regs, JOB_IRQ_RAWSTAT),
			    rd(g.regs, MMU_IRQ_RAWSTAT), rd(g.regs, GPU_MCU_STATUS),
			    rd(g.regs, 0x140), rd(g.regs, 0x180),
			    rd(g.regs, 0x150), rd(g.regs, 0x190),
			    rd(g.regs, 0x160), rd(g.regs, 0x1A0));
			for (uint32_t sl = 0; sl < kb.nslots; sl++) {
				struct kb_group *gr = kb.slot[sl];
				if (gr == NULL) {
					continue;
				}
				volatile uint32_t *sin = csg_in(sl), *sout = csg_out(sl);
				int su_to;
				sin[0] = (sin[0] & ~CSG_REQ_STATUS_UPDATE) | ((sout[0] ^ CSG_REQ_STATUS_UPDATE) & CSG_REQ_STATUS_UPDATE);
				glb_doorbell_csg(sl);
				su_to = wait_ack(&sin[0], &sout[0], CSG_REQ_STATUS_UPDATE, 50000);
				printf("zkbase:   slot %u %s[%d] AS %d (st %#x flt %#x) busy %u su %d csg req %#x ack %#x st %#x ep %#x/%#x irq %#x/%#x\n",
				    sl, gr->ctx->name, gr->ctx->pid, gr->as,
				    gr->as > 0 ? rd(g.regs, MMU_AS(gr->as) + AS_STATUS) : 0,
				    gr->as > 0 ? rd(g.regs, MMU_AS(gr->as) + AS_FAULTSTAT) : 0,
				    gr->busy, su_to, sin[0], sout[0],
				    sout[CSGO_STATUS_STATE], sout[0x10 / 4], sout[0x14 / 4], sin[3], sout[3]);
				for (uint32_t i = 0; i < gr->cs_count; i++) {
					if (!gr->q[i].bound) {
						continue;
					}
					volatile uint32_t *cin = cs_in(sl, i), *cout = cs_out(sl, i);
					uint64_t ins = 0, ext = 0;
					uint64_t cmd_ptr = *(volatile uint64_t *)(cout + 0x40 / 4);
					uint64_t sync_ptr = *(volatile uint64_t *)(cout + 0x50 / 4);
					if (gr->io_pa != 0) {
						uint64_t page = gr->ctx->page;
						ins = *(volatile uint64_t *)((volatile uint8_t *)pool_kva(gr->io_pa + page) + gr->q[i].io_off);
						ext = *(volatile uint64_t *)((volatile uint8_t *)pool_kva(gr->io_pa + 2 * page) + gr->q[i].io_off);
					}
					printf("zkbase:     CS %u req %#x ack %#x cmd %#llx wait %#x reqr %#x sb %#x blk %#x sync %#llx:%#x flt %#x ftl %#x ins %llu ext %llu\n",
					    i, cin[0], cout[0], cmd_ptr, cout[CSO_STATUS_WAIT], cout[0x4C / 4],
					    cout[0x5C / 4], cout[0x60 / 4], sync_ptr, cout[0x58 / 4],
					    cout[CSO_FAULT], cout[CSO_FATAL], ins, ext);
					if (cmd_ptr != 0) {
						uint64_t base = (cmd_ptr >= 32) ? (cmd_ptr - 32) : cmd_ptr;
						for (struct kb_alloc *a = gr->ctx->allocs; a != NULL; a = a->next) {
							if (a->gpu_va != 0 && base >= a->gpu_va && base + 64 <= a->gpu_va + a->size) {
								uint64_t w[8] = { 0 };
								if (kbm_read(a->mem, base - a->gpu_va, w, sizeof(w))) {
									printf("zkbase:       ring@%#llx: %016llx %016llx %016llx %016llx | %016llx %016llx %016llx %016llx\n",
									    base, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
								}
								break;
							}
						}
					}
					if (sync_ptr != 0) {
						for (struct kb_alloc *a = gr->ctx->allocs; a != NULL; a = a->next) {
							if (a->gpu_va != 0 && sync_ptr >= a->gpu_va && sync_ptr + 8 <= a->gpu_va + a->size) {
								uint64_t sv = 0;
								if (kbm_read(a->mem, sync_ptr - a->gpu_va, &sv, sizeof(sv))) {
									printf("zkbase:       sync@%#llx = %#llx\n", sync_ptr, sv);
								}
								break;
							}
						}
					}
				}
			}
		}
		prev_irq = kb.n_irq;
	}
	return true;
}

static void
kb_report_print(const struct kb_rep_snap *s)
{
	char line[256] = "";
	size_t used = 0;
	uint8_t done[256] = { 0 };

	for (int k = 0; k < 5; k++) {
		int best = -1;
		for (int i = 0; i < 256; i++) {
			if (!done[i] && s->ioc_n[i] && (best < 0 || s->ioc_abs[i] > s->ioc_abs[best])) {
				best = i;
			}
		}
		if (best < 0) {
			break;
		}
		done[best] = 1;
		uint64_t bns;
		absolutetime_to_nanoseconds(s->ioc_abs[best], &bns);
		used += (size_t)snprintf(line + used, sizeof(line) - used, " %#x:%u/%llums", best, s->ioc_n[best],
		    bns / NSEC_PER_MSEC);
		if (used >= sizeof(line)) {
			break;
		}
	}
	uint64_t wns, bns;
	absolutetime_to_nanoseconds(s->ioc_lockwait, &wns);
	printf("zkbase: ioctls (nr:calls/time):%s; lock waits %llu ms\n", line, wns / NSEC_PER_MSEC);
	printf("zkbase: %llu kicks, %llu interrupts (SPI %llu/%llu), %llu polls, %llu evictions, %llu resumes, %llu OOM, "
	    "%llu faults, %llu fatal, %llu MMU, %llu soft doorbells, %llu swept idle, %llu lifted; pool %u/%u pages\n", s->n_kick, s->n_irq,
	    gic_v3_spi_count(KB_JOB_INTID), gic_v3_spi_count(KB_MMU_INTID), s->n_poll, s->n_evict, s->n_resume, s->n_oom,
	    s->n_fault, s->n_fatal, s->n_mmu, s->n_softdb, kb_n_swept, kb.n_boost, s->pp_used, s->pp_pages);
	absolutetime_to_nanoseconds(s->busy_abs, &bns);
	if (zgpu_args && gpu_level >= 0) {
		(void)gpu_clock_hvc(7, 0);      /* (a read: the temperatures and clocks now -- outside kb.lock) */
	}
	printf("zkbase: GPU busy %llu%% of the last %llu ms; clock %u MHz, %llu changes, GPU at %lld C; CPU zones %llu/%llu/%llu C, "
	    "X3 %llu A715 %llu A510 %llu MIF %llu MHz\n",
	    bns * 100 / (s->ns ? s->ns : 1), s->ns / NSEC_PER_MSEC, !zgpu_args || gpu_level < 0 ? 0 : gpu_levels[gpu_level][0] / 1000,
	    gpu_n_changes, gpu_temp, gpu_cpu_temps & 0xFF, (gpu_cpu_temps >> 8) & 0xFF, (gpu_cpu_temps >> 16) & 0xFF,
	    gpu_cpu_mhz & 0xFFFF, (gpu_cpu_mhz >> 16) & 0xFFFF, (gpu_cpu_mhz >> 32) & 0xFFFF, gpu_cpu_mhz >> 48);
}

/*
 * The GPU's clocks (2026-12-11). Nothing set them: the Mali ran at the clock the boot left, and iOS' frames took 60-300 ms
 * of GPU time each. The monitor sets them through ACPM (HVC 0xC6000040, WinOnP8 win/monitor/dvfs.c, as p8pep.sys does for
 * Windows' p8gpu.sys) and holds them at 580 MHz or below while the GPU is over 94 C.
 *
 * Policy (2026-12-17), by how busy the GPU was, as Pixel's kbase governor does: every 50 ms window the level is the lowest
 * that would have kept it ~65% busy (up at once, down one step a window); over 85% busy -> the top (boot-arg zgpu_khz,
 * default 890 MHz). Animations (two swaps 25 ms apart or less, MiniIOMobileFramebuffer: hakios_gpu_boost) get the top for
 * 300 ms; nothing for 200 ms -> the lowest. Before, any work at all held 890 MHz for 2 s: the home screen's Clock icon,
 * redrawn ten times a second, kept the GPU at its top clock, ~10% busy, forever. zgpu_dvfs=0: left alone.
 */
static uint32_t zgpu_dvfs = 1, zgpu_khz = 890000;
static uint64_t gpu_idle_since, gpu_win_t0, gpu_win_busy0;
static volatile uint64_t gpu_boost_until;

static uint64_t
gpu_clock_hvc(uint32_t domain, uint32_t khz)
{
	/* zuma_acpm.c, XNU's own ACPM driver since 2026-12-18 (was the monitor's HVC 0xC6000040) */
	return zacpm_gpu(domain, khz, &gpu_temp, &gpu_cpu_temps, &gpu_cpu_mhz);
}

/* the top level now, for 300 ms: an animation runs (MiniIOMobileFramebuffer's swaps) */
void
hakios_gpu_boost(void)
{
	const uint64_t now = mach_absolute_time();
	static uint64_t span;

	if (span == 0) {
		nanoseconds_to_absolutetime(300 * NSEC_PER_MSEC, &span);
	}
	const bool was = now < gpu_boost_until;
	gpu_boost_until = now + span;
	if (!was && gpu_level >= 0 && gpu_level < GPU_NLEVELS - 1) {
		thread_wakeup((event_t)&kb.irq_job);
	}
}

/*
 * The memory's clock for the GPU's (Google's gpu_dvfs_table_v1, its MIF minimum): 890 MHz wants 3172 MHz. It followed the CPU
 * clusters alone, 1716 MHz in an animation, and the notifications' frames took the GPU 13.0 ms instead of 10.4 (2026-12-23).
 * At the top clock only while the GPU is really busy: an animation's boost holds that clock under a nearly idle GPU as well (a
 * film at 60 a second). kern.hakios.gpu_mif=0: not asked for.
 */
static uint32_t gpu_mif_on = 1, gpu_mif_now;
static uint64_t gpu_util;                       /* percent, of the last window */
extern void zacpm_gpu_mif(uint32_t mif_khz);
SYSCTL_DECL(_kern_hakios);
SYSCTL_UINT(_kern_hakios, OID_AUTO, gpu_ui_first, CTLFLAG_RW | CTLFLAG_LOCKED, &gpu_ui_first, 0, "GPU: the window server before the others");
SYSCTL_UINT(_kern_hakios, OID_AUTO, gpu_mif, CTLFLAG_RW | CTLFLAG_LOCKED, &gpu_mif_on, 0, "GPU: the memory's clock follows the GPU's");

static void
gpu_mif(void)
{
	static const uint32_t wants[GPU_NLEVELS] = { 0, 0, 0, 845000, 1352000, 1352000, 3172000 };
	uint32_t khz = gpu_mif_on == 0 || gpu_level < 0 ? 0 : wants[gpu_level];

	if (khz > 1352000 && gpu_util < (gpu_mif_now > 1352000 ? 25 : 45)) {
		khz = 1352000;
	}
	if (khz != gpu_mif_now) {
		gpu_mif_now = khz;
		zacpm_gpu_mif(khz);
	}
}

/* busy_mono: kb_busy_mono with the running stretch, taken under kb.lock */
static void
gpu_clock(bool busy, uint64_t busy_mono)
{
	uint64_t now = mach_absolute_time(), ns;
	int want;

	if (!zgpu_args) {
		zgpu_args = true;
		gpu_level = -1;
		(void)PE_parse_boot_argn("zgpu_dvfs", &zgpu_dvfs, sizeof(zgpu_dvfs));
		(void)PE_parse_boot_argn("zgpu_khz", &zgpu_khz, sizeof(zgpu_khz));
		if (zgpu_khz >= 150000 && zgpu_khz <= 940000) {
			gpu_levels[GPU_NLEVELS - 1][0] = zgpu_khz;
			gpu_levels[GPU_NLEVELS - 1][1] = zgpu_khz > 890000 ? 950000 : zgpu_khz > 649000 ? 900000 : 749000;
		}
	}
	if (!zgpu_dvfs || gpu_level == -2) {
		return;
	}
	want = gpu_level < 0 ? GPU_NLEVELS - 1 : gpu_level;
	if (busy) {
		gpu_idle_since = 0;
	} else if (gpu_idle_since == 0) {
		gpu_idle_since = now;
	}
	if (gpu_win_t0 == 0 || busy_mono < gpu_win_busy0) {
		gpu_win_t0 = now;
		gpu_win_busy0 = busy_mono;
	}
	absolutetime_to_nanoseconds(now - gpu_win_t0, &ns);
	if (ns >= 50 * NSEC_PER_MSEC) {
		uint64_t bns;
		absolutetime_to_nanoseconds(busy_mono - gpu_win_busy0, &bns);
		const uint64_t util = bns * 100 / ns;
		gpu_util = util;
		gpu_win_t0 = now;
		gpu_win_busy0 = busy_mono;
		if (util >= 85) {
			want = GPU_NLEVELS - 1;
		} else {
			const uint64_t need = (uint64_t)gpu_levels[want][0] * util / 65;
			int lv = 0;
			while (lv < GPU_NLEVELS - 1 && gpu_levels[lv][0] < need) {
				lv++;
			}
			want = lv >= want ? lv : want - 1;
		}
	}
	if (!busy && gpu_idle_since != 0) {
		absolutetime_to_nanoseconds(now - gpu_idle_since, &ns);
		if (ns >= 200 * NSEC_PER_MSEC) {
			want = 0;
		}
	}
	if (now < gpu_boost_until) {
		want = GPU_NLEVELS - 1;
	}
	if (want == gpu_level) {
		gpu_mif();
		return;
	}
	const uint32_t core = gpu_levels[want][0], l2 = gpu_levels[want][1];
	uint64_t got;
	if (gpu_level < 0 || want > gpu_level) {        /* faster: the L2 first; slower: the cores first */
		got = gpu_clock_hvc(8, l2);
		got = got ? gpu_clock_hvc(7, core) : 0;
	} else {
		got = gpu_clock_hvc(7, core);
		got = got ? gpu_clock_hvc(8, l2) : 0;
	}
	if (got == 0) {
		printf("zkbase: the monitor does not set the GPU's clocks (HVC 0xC6000040): left at the boot clock\n");
		gpu_level = -2;
		return;
	}
	if (gpu_n_changes++ < 4) {
		printf("zkbase: GPU clock %u MHz (L2 %u), GPU at %lld C\n", core / 1000, l2 / 1000, gpu_temp);
	}
	gpu_level = want;
	gpu_mif();
}

static void
kb_thread(__unused void *arg, __unused wait_result_t w)
{
	static struct kb_rep_snap snap;

	for (;;) {
		uint64_t deadline;
		bool busy, do_report;

		lck_mtx_lock(kb.lock);
		kb_service();
		if (kb.want_reset) {            /* before the lock goes: a group that would not stop still uses its memory */
			kb_service();
		}
		busy = kb.busy != 0;
		const uint64_t busy_mono = kb_busy_mono + (kb_busy_since != 0 ? mach_absolute_time() - kb_busy_since : 0);
		do_report = kb_report_capture(&snap);
		if (do_report) {
			pt_report_locked();
		}
		lck_mtx_unlock(kb.lock);

		/* ACPM clock HVCs and report printf run OUTSIDE kb.lock so ioctls never stall behind them */
		gpu_clock(busy, busy_mono);
		if (do_report) {
			kb_report_print(&snap);
		}
		pt_reap();

		lck_mtx_lock(kb.lock);
		if (kb.irq_job != 0 || kb.irq_mmu != 0) {
			lck_mtx_unlock(kb.lock);
			continue;
		}
		busy = kb.busy != 0;
		/*
		 * While a group is busy: every 4 ms (kb_idle_sweep's status updates; interrupts that never came). Otherwise on
		 * an interrupt or a kick, and every 50 ms while the clock is above the lowest (gpu_clock's windows). Before
		 * 2026-12-17 it was every millisecond whenever groups were resident and the clock warm, for the doorbell page
		 * Mesa wrote while its stream ran (polled and rung here): Mesa kicks now (mesa-hakios.py #14), and the
		 * home screen's 10 Hz Clock icon had kept this thread waking 1000 times a second for good.
		 */
		deadline = busy ? 4 * kb.ms : gpu_level > 0 ? 50 * kb.ms : 0;
		if (deadline != 0) {
			assert_wait_deadline((event_t)&kb.irq_job, THREAD_UNINT, mach_absolute_time() + deadline);
		} else {
			assert_wait((event_t)&kb.irq_job, THREAD_UNINT);
		}
		lck_mtx_unlock(kb.lock);
		if (thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT) {
			kb.n_poll++;
		}
	}
}

/* ---- the ioctls ---- */
static void
prop(uint8_t **p, uint32_t key, int code, uint64_t v)
{
	uint32_t hdr = key << 2 | (uint32_t)code;

	bcopy(&hdr, *p, 4);
	*p += 4;
	bcopy(&v, *p, (size_t)1 << code);
	*p += (size_t)1 << code;
}

static uint64_t
rd64(uint32_t off)
{
	uint32_t hi, lo, hi2;

	do {
		hi = rd(g.regs, off + 4);
		lo = rd(g.regs, off);
		hi2 = rd(g.regs, off + 4);
	} while (hi != hi2);
	return ((uint64_t)hi << 32) | lo;
}

static uint32_t
build_props(uint8_t *b)
{
	uint8_t *p = b;
	uint32_t tex[4], tmt = rd(g.regs, 0xA0), twg = rd(g.regs, 0xA4), tbar = rd(g.regs, 0xA8), tf = rd(g.regs, 0xAC);
	uint32_t l2f = rd(g.regs, 0x4), cf = rd(g.regs, 0x8), tlf = rd(g.regs, 0xC), mf = rd(g.regs, 0x10), mmuf = rd(g.regs, 0x14);
	uint32_t max_threads = tmt ? tmt : 256;

	for (int i = 0; i < 4; i++) {
		tex[i] = rd(g.regs, 0xB0 + 4 * i);
	}
	prop(&p, KBASE_GPUPROP_PRODUCT_ID, 2, g.gpu_id >> 16);
	prop(&p, KBASE_GPUPROP_VERSION_STATUS, 1, g.gpu_id & 0xF);
	prop(&p, KBASE_GPUPROP_MINOR_REVISION, 1, (g.gpu_id >> 4) & 0xFF);
	prop(&p, KBASE_GPUPROP_MAJOR_REVISION, 1, (g.gpu_id >> 12) & 0xF);
	prop(&p, KBASE_GPUPROP_GPU_FREQ_KHZ_MAX, 2, 890000);
	prop(&p, KBASE_GPUPROP_LOG2_PROGRAM_COUNTER_SIZE, 0, 32);
	prop(&p, KBASE_GPUPROP_TEXTURE_FEATURES_0, 2, tex[0]);
	prop(&p, KBASE_GPUPROP_TEXTURE_FEATURES_1, 2, tex[1]);
	prop(&p, KBASE_GPUPROP_TEXTURE_FEATURES_2, 2, tex[2]);
	prop(&p, KBASE_GPUPROP_TEXTURE_FEATURES_3, 2, tex[3]);
	prop(&p, KBASE_GPUPROP_GPU_AVAILABLE_MEMORY_SIZE, 3, max_mem);
	prop(&p, KBASE_GPUPROP_L2_LOG2_LINE_SIZE, 0, l2f & 0xFF);
	prop(&p, KBASE_GPUPROP_L2_LOG2_CACHE_SIZE, 0, (l2f >> 16) & 0xFF);
	prop(&p, KBASE_GPUPROP_L2_NUM_L2_SLICES, 0, ((mf >> 8) & 0xF) + 1);
	prop(&p, KBASE_GPUPROP_TILER_BIN_SIZE_BYTES, 2, 1u << (tlf & 0x3F));
	prop(&p, KBASE_GPUPROP_TILER_MAX_ACTIVE_LEVELS, 2, (tlf >> 8) & 0xF);
	prop(&p, KBASE_GPUPROP_MAX_THREADS, 2, max_threads);
	prop(&p, KBASE_GPUPROP_MAX_WORKGROUP_SIZE, 2, twg ? twg : 256);
	prop(&p, KBASE_GPUPROP_MAX_BARRIER_SIZE, 2, tbar ? tbar : 256);
	prop(&p, KBASE_GPUPROP_MAX_REGISTERS, 2, tf & 0x3FFFFF);
	prop(&p, KBASE_GPUPROP_MAX_TASK_QUEUE, 0, (tf >> 24) & 0xFF);
	prop(&p, KBASE_GPUPROP_MAX_THREAD_GROUP_SPLIT, 0, 0);
	prop(&p, KBASE_GPUPROP_IMPL_TECH, 0, 1);
	prop(&p, KBASE_GPUPROP_TLS_ALLOC, 2, max_threads);
	prop(&p, KBASE_GPUPROP_RAW_SHADER_PRESENT, 3, g.shader_present);
	prop(&p, KBASE_GPUPROP_RAW_TILER_PRESENT, 3, rd64(0x110));
	prop(&p, KBASE_GPUPROP_RAW_L2_PRESENT, 3, rd64(0x120));
	prop(&p, KBASE_GPUPROP_RAW_STACK_PRESENT, 3, rd64(0xE00));
	prop(&p, KBASE_GPUPROP_RAW_L2_FEATURES, 2, l2f);
	prop(&p, KBASE_GPUPROP_RAW_CORE_FEATURES, 2, cf);
	prop(&p, KBASE_GPUPROP_RAW_MEM_FEATURES, 2, mf);
	prop(&p, KBASE_GPUPROP_RAW_MMU_FEATURES, 2, mmuf);
	prop(&p, KBASE_GPUPROP_RAW_AS_PRESENT, 2, g.as_present);
	prop(&p, KBASE_GPUPROP_RAW_JS_PRESENT, 2, 0);
	prop(&p, KBASE_GPUPROP_RAW_TILER_FEATURES, 2, tlf);
	prop(&p, KBASE_GPUPROP_RAW_TEXTURE_FEATURES_0, 2, tex[0]);
	prop(&p, KBASE_GPUPROP_RAW_TEXTURE_FEATURES_1, 2, tex[1]);
	prop(&p, KBASE_GPUPROP_RAW_TEXTURE_FEATURES_2, 2, tex[2]);
	prop(&p, KBASE_GPUPROP_RAW_TEXTURE_FEATURES_3, 2, tex[3]);
	prop(&p, KBASE_GPUPROP_RAW_GPU_ID, 3, g.gpu_id);
	prop(&p, KBASE_GPUPROP_RAW_THREAD_MAX_THREADS, 2, tmt);
	prop(&p, KBASE_GPUPROP_RAW_THREAD_MAX_WORKGROUP_SIZE, 2, twg);
	prop(&p, KBASE_GPUPROP_RAW_THREAD_MAX_BARRIER_SIZE, 2, tbar);
	prop(&p, KBASE_GPUPROP_RAW_THREAD_FEATURES, 2, tf);
	prop(&p, KBASE_GPUPROP_RAW_THREAD_TLS_ALLOC, 2, 0);
	prop(&p, KBASE_GPUPROP_RAW_GPU_FEATURES, 3, rd64(0x60));
	prop(&p, KBASE_GPUPROP_RAW_COHERENCY_MODE, 2, rd(g.regs, GPU_COHERENCY_EN));
	prop(&p, KBASE_GPUPROP_COHERENCY_NUM_GROUPS, 2, 1);
	prop(&p, KBASE_GPUPROP_COHERENCY_NUM_CORE_GROUPS, 2, 1);
	prop(&p, KBASE_GPUPROP_COHERENCY_COHERENCY, 2, mf);
	prop(&p, KBASE_GPUPROP_COHERENCY_GROUP_0, 3, g.shader_present);
	prop(&p, KBASE_GPUPROP_NUM_EXEC_ENGINES, 0, 0);
	return (uint32_t)(p - b);
}

static int
get_props(uint64_t buffer, uint32_t size, uint32_t *out_size)
{
	uint8_t *b = kalloc_data(4096, Z_WAITOK | Z_ZERO);
	uint32_t n;
	int r = 0;

	if (b == NULL) {
		return ENOMEM;
	}
	n = build_props(b);
	*out_size = n;
	if (buffer != 0 && size != 0) {
		r = copyout(b, (user_addr_t)buffer, MIN(size, n));
	}
	kfree_data(b, 4096);
	return r;
}

static int
mem_alloc(struct kb_ctx *c, uint64_t va_pages, uint64_t flags, uint64_t *out_flags, uint64_t *out_va)
{
	uint64_t size = va_pages * c->page;
	struct kb_alloc *a;
	struct kbm *m;
	int exec = (flags & BASE_MEM_PROT_GPU_EX) != 0, r = 0;

	if (va_pages == 0 || size > (8ull << 30)) {
		return EINVAL;
	}
	lck_mtx_unlock(kb.lock);
	/* BASE_MEM_CACHED_CPU (Mesa's WB_MMAP: the Metal plug-in's MTLBuffers) cacheable for the CPU, its owner keeping the
	 * caches right (the Mali is not coherent); everything else write-combined. Not for GPU-uncached or event memory. */
	const bool cached = (flags & BASE_MEM_CACHED_CPU) != 0 && !(flags & (BASE_MEM_UNCACHED_GPU | BASE_MEM_CSF_EVENT)) &&
	    !exec;
	m = kbm_alloc_cached(size, cached);                     /* (zeroing it takes a while: not under the lock) */
	lck_mtx_lock(kb.lock);
	if (m == NULL) {
		printf("zkbase: %s[%d]: no memory for %llu KB (%llu MB mapped)\n", c->name, c->pid, size >> 10, c->mapped_bytes >> 20);
		return ENOMEM;
	}
	a = kalloc_type(struct kb_alloc, Z_WAITOK | Z_ZERO);
	a->mem = m;
	a->size = size;
	a->exec = (uint8_t)exec;
	a->uncached = (flags & (BASE_MEM_UNCACHED_GPU | BASE_MEM_CSF_EVENT)) != 0;
	a->flags = flags & ~(BASE_MEM_COHERENT_SYSTEM | BASE_MEM_CACHED_CPU | BASE_MEM_COHERENT_SYSTEM_REQUIRED);
	if (cached) {
		a->flags |= BASE_MEM_CACHED_CPU;
	}
	if (exec) {
		if (c->exec_next + size > KB_EXEC_VA + KB_EXEC_SIZE) {
			kfree_type(struct kb_alloc, a);
			lck_mtx_unlock(kb.lock);
			kbm_free(m);
			lck_mtx_lock(kb.lock);
			return ENOMEM;
		}
		uint64_t eva = c->exec_next;
		c->exec_next += (size + 0xFFFF) & ~0xFFFFull;
		a->gpu_va = eva;
		a->flags &= ~BASE_MEM_SAME_VA;
		int attr = a->uncached ? PTE_ATTR_NC : PTE_ATTR_CACHED;
		bool ro = !(a->flags & BASE_MEM_PROT_GPU_WR);
		a->mapping = 1;
		a->next = c->allocs;
		c->allocs = a;
		lck_mtx_unlock(kb.lock);
		r = ctx_map_pt(c, m, eva, size, attr, ro);
		lck_mtx_lock(kb.lock);
		a->mapping = 0;
		if (r != 0) {
			a->gpu_mapped = 1;
			alloc_free(c, a);
			return r;
		}
		a->gpu_mapped = 1;
		mb();
		kb_flush_as(ctx_as(c), eva, eva + size);
		*out_va = a->gpu_va;
	} else {
		a->flags |= BASE_MEM_SAME_VA;
		a->cookie = new_cookie(c);
		a->next = c->allocs;
		c->allocs = a;
		*out_va = a->cookie;
	}
	*out_flags = a->flags;
	return 0;
}

/* a region only the kernel makes (tiler heaps): GPU-mapped in the kernel's zone of the context */
static struct kb_alloc *
kernel_alloc(struct kb_ctx *c, uint64_t size)
{
	struct kb_alloc *a;
	struct kbm *m;

	size = (size + 4095) & ~4095ull;
	lck_mtx_unlock(kb.lock);
	m = kbm_alloc(size);
	lck_mtx_lock(kb.lock);
	if (m == NULL) {
		return NULL;
	}
	a = kalloc_type(struct kb_alloc, Z_WAITOK | Z_ZERO);
	a->mem = m;
	a->size = kbm_size(m);
	a->kernel = 1;
	a->uncached = 1;
	a->flags = BASE_MEM_PROT_GPU_RD | BASE_MEM_PROT_GPU_WR;
	uint64_t kva = c->kzone_next;
	uint64_t ksz = kbm_size(m);
	a->gpu_va = kva;
	c->kzone_next += (ksz + 0xFFFF) & ~0xFFFFull;
	a->mapping = 1;
	a->next = c->allocs;
	c->allocs = a;
	lck_mtx_unlock(kb.lock);
	int r = ctx_map_pt(c, m, kva, ksz, PTE_ATTR_NC, false);
	lck_mtx_lock(kb.lock);
	a->mapping = 0;
	if (r != 0) {
		a->gpu_mapped = 1;
		alloc_free(c, a);
		return NULL;
	}
	a->gpu_mapped = 1;
	mb();
	kb_flush_as(ctx_as(c), kva, kva + ksz);
	return a;
}

static int
mem_alias(struct kb_ctx *c, union kbase_ioctl_mem_alias *r)
{
	struct base_mem_aliasing_info ai[64];
	struct kbm *parts[64];
	uint64_t offs[64], lens[64];
	uint64_t stride = r->in.stride * c->page, n = r->in.nents;
	struct kb_alloc *x;
	struct kbm *m;

	if (n == 0 || n > 64 || stride == 0 || copyin((user_addr_t)r->in.aliasing_info, ai, n * sizeof(ai[0]))) {
		return EINVAL;
	}
	for (uint64_t i = 0; i < n; i++) {
		struct kb_alloc *a = alloc_find(c, ai[i].handle);
		if (a == NULL || a->alias || (ai[i].offset + ai[i].length) * c->page > a->size || ai[i].length * c->page != stride) {
			return EINVAL;
		}
		parts[i] = a->mem;
		offs[i] = ai[i].offset * c->page;
		lens[i] = stride;
	}
	if ((m = kbm_alias(parts, offs, lens, (uint32_t)n)) == NULL) {
		return ENOMEM;
	}
	x = kalloc_type(struct kb_alloc, Z_WAITOK | Z_ZERO);
	x->mem = m;
	x->size = stride * n;
	x->alias = 1;
	x->flags = (r->in.flags & ~BASE_MEM_PROT_CPU_WR) | BASE_MEM_SAME_VA;
	x->cookie = new_cookie(c);
	x->next = c->allocs;
	c->allocs = x;
	r->out.flags = x->flags;
	r->out.gpu_va = x->cookie;
	r->out.va_pages = n * r->in.stride;
	return 0;
}

static int
mem_import(struct kb_ctx *c, union kbase_ioctl_mem_import *r)
{
	struct { uint64_t ptr, length, gpu_va; } ub = { 0, 0, 0 };
	const bool placed = r->in.padding == 1;                 /* (ours: the GPU address comes with it) */
	struct kb_alloc *a;
	struct kbm *m;
	uint64_t start, end;

	if (r->in.type != BASE_MEM_IMPORT_TYPE_USER_BUFFER || copyin((user_addr_t)r->in.phandle, &ub, placed ? 24 : 16) ||
	    ub.length == 0) {
		return EINVAL;
	}
	start = ub.ptr & ~4095ull;
	end = (ub.ptr + ub.length + 4095) & ~4095ull;
	uint64_t at = start;
	if (placed) {
		/* a program's own pages (Metal's no-copy buffers). The program may unmap them while the GPU still reads them, and
		 * have the same addresses back for something else; so they do not sit at their CPU address but at one the plug-in
		 * keeps reserved for them, and one range can be mapped any number of times. */
		at = ub.gpu_va;
		if ((at & (c->page - 1)) != 0 || (start & (c->page - 1)) != 0 || at == 0 || at + (end - start) < at) {
			return EINVAL;
		}
		for (a = c->allocs; a != NULL; a = a->next) {
			if (a->gpu_va < at + (end - start) && a->gpu_va + a->size > at) {
				return EEXIST;
			}
		}
	}
	/* imports sit at GPU address = their address in the task, so two of one range (an IOSurface imported again
	 * while the first import is alive) share the GPU's pages: freeing either would unmap the other's. The same
	 * range is one allocation, counted. */
	for (a = placed ? NULL : c->allocs; a != NULL; a = a->next) {
		if (!a->import || a->gpu_va >= end || a->gpu_va + a->size <= start) {
			continue;
		}
		if (a->gpu_va == start && a->size == end - start) {
			struct kbm *sm = a->mem;
			uint64_t ssize = a->size;
			a->shares++;
			r->out.flags = a->flags;
			r->out.gpu_va = a->gpu_va;
			r->out.va_pages = a->size / c->page + ((a->size % c->page) != 0);
			lck_mtx_unlock(kb.lock);
			kbm_sync(sm, 0, ssize, 1);
			lck_mtx_lock(kb.lock);
			return 0;
		}
		printf("zkbase: %s[%d]: import of %#llx+%#llx overlaps the import %#llx+%#llx\n", c->name, c->pid, start,
		    end - start, a->gpu_va, a->size);
	}
	lck_mtx_unlock(kb.lock);
	m = kbm_import_user(c->task, start, end - start);
	if (m == NULL) {
		lck_mtx_lock(kb.lock);
		printf("zkbase: %s[%d]: import of %#llx+%#llx refused: its pages could not be wired\n", c->name, c->pid, start,
		    end - start);
		return EFAULT;
	}
	uint64_t imp_flags = r->in.flags & ~(BASE_MEM_SAME_VA | BASE_MEM_NEED_MMAP | BASE_MEM_COHERENT_SYSTEM | BASE_MEM_CACHED_CPU);
	int map_err = ctx_map_pt(c, m, at, end - start, PTE_ATTR_CACHED, !(imp_flags & BASE_MEM_PROT_GPU_WR));
	lck_mtx_lock(kb.lock);
	if (map_err != 0) {
		lck_mtx_unlock(kb.lock);
		ctx_unmap_pt(c, at, end - start);
		kbm_free(m);
		lck_mtx_lock(kb.lock);
		printf("zkbase: %s[%d]: import of %#llx+%#llx refused: the GPU's page tables would not take it\n", c->name,
		    c->pid, start, end - start);
		return ENOMEM;
	}
	/* Re-check for a racing concurrent import of the exact same range */
	for (a = placed ? NULL : c->allocs; a != NULL; a = a->next) {
		if (a->import && a->gpu_va == start && a->size == end - start) {
			a->shares++;
			r->out.flags = a->flags;
			r->out.gpu_va = a->gpu_va;
			r->out.va_pages = a->size / c->page + ((a->size % c->page) != 0);
			lck_mtx_unlock(kb.lock);
			kbm_free(m);
			lck_mtx_lock(kb.lock);
			return 0;
		}
	}
	a = kalloc_type(struct kb_alloc, Z_WAITOK | Z_ZERO);
	a->mem = m;
	a->size = end - start;
	a->import = 1;
	a->gpu_va = at;                                         /* a surface: the GPU sees it where the program does */
	a->gpu_mapped = 1;
	a->flags = imp_flags;
	a->next = c->allocs;
	c->allocs = a;
	a->hnext = *import_slot(c, at);
	*import_slot(c, at) = a;
	mb();
	kb_flush_as(ctx_as(c), a->gpu_va, a->gpu_va + a->size);
	r->out.flags = a->flags;
	r->out.gpu_va = a->gpu_va;
	r->out.va_pages = a->size / c->page + ((a->size % c->page) != 0);
	return 0;
}

static struct kb_group *
group_of(struct kb_ctx *c, uint32_t handle)
{
	return handle < KB_CTX_GROUPS ? c->grp[handle] : NULL;
}

static int
group_create(struct kb_ctx *c, uint64_t tiler, uint64_t frag, uint64_t comp, uint32_t cs_min, uint32_t prio, uint32_t tmax,
    uint32_t fmax, uint32_t cmax, uint32_t handlers, uint8_t *out_handle, uint32_t *out_uid)
{
	struct kb_group *gr;
	uint32_t h = KB_CTX_GROUPS;

	if (cs_min == 0 || cs_min > KB_MAX_CS || cs_min > g.nstreams) {
		return EINVAL;
	}
	for (uint32_t i = 0; i < KB_CTX_GROUPS; i++) {
		if (c->grp[i] == NULL) {
			h = i;
			break;
		}
	}
	if (h == KB_CTX_GROUPS) {
		return ENOSPC;
	}
	gr = kalloc_type(struct kb_group, Z_WAITOK | Z_ZERO);
	gr->ctx = c;
	gr->slot = gr->as = -1;
	gr->cs_count = cs_min;
	gr->priority = prio;
	gr->csi_handlers = handlers;
	gr->tiler_mask = tiler & rd64(0x110);
	gr->fragment_mask = frag & g.shader_present;
	gr->compute_mask = comp & g.shader_present;
	gr->tiler_max = tmax;
	gr->fragment_max = fmax;
	gr->compute_max = cmax;
	gr->handle = h;
	for (uint32_t i = 0; i < KB_MAX_GROUPS; i++) {
		if (kb.all[i] == NULL) {
			kb.all[i] = gr;
			gr->id = i + 1;
			break;
		}
	}
	if (gr->id == 0) {
		kfree_type(struct kb_group, gr);
		return ENOSPC;
	}
	c->grp[h] = gr;
	*out_handle = (uint8_t)h;
	*out_uid = ++c->uid;
	return 0;
}

static int
kq_find(struct kb_ctx *c, uint64_t ring)
{
	for (int i = 0; i < KB_CTX_QUEUES; i++) {
		if (c->q[i].ring_size != 0 && c->q[i].ring_va == ring) {
			return i;
		}
	}
	return -1;
}

static int
kq_bind(struct kb_ctx *c, union kbase_ioctl_cs_queue_bind *r)
{
	int qi = kq_find(c, r->in.buffer_gpu_addr);
	struct kb_group *gr = group_of(c, r->in.group_handle);
	uint32_t csi = r->in.csi_index;

	if (qi < 0 || gr == NULL || csi >= gr->cs_count || c->q[qi].ring_size < 4096 || (c->q[qi].ring_size & (c->q[qi].ring_size - 1)) ||
	    (c->q[qi].ring_va & 4095)) {
		return EINVAL;
	}
	if (gr->io_pa == 0) {
		gr->io_pa = pp_alloc((uint32_t)(3 * c->page / 4096));
		if (gr->io_pa == 0) {
			return ENOMEM;
		}
		if (gr->slot >= 0 && io_map_slot(gr)) {
			return ENOMEM;
		}
	}
	gr->q[csi].ring_va = c->q[qi].ring_va;
	gr->q[csi].ring_size = c->q[qi].ring_size;
	gr->q[csi].priority = 1;
	gr->q[csi].io_off = csi * 0x10;                         /* kbase_kmod_csf_user_io_offset (uAPI >= 1.35) */
	gr->q[csi].bound = 1;
	c->q[qi].group = (int)gr->handle;
	c->q[qi].csi = (int)csi;
	if (gr->started) {
		cs_prog(gr, csi);
		cs_kernel_doorbell(gr, 1u << csi);
	}
	r->out.mmap_handle = KB_IO_HANDLE + (uint64_t)gr->handle * 0x10000;
	return 0;
}

static int
kq_kick(struct kb_ctx *c, uint64_t ring)
{
	int qi = kq_find(c, ring), r;
	struct kb_group *gr;
	uint64_t now = mach_absolute_time();

	if (qi < 0 || c->q[qi].group < 0 || (gr = group_of(c, (uint32_t)c->q[qi].group)) == NULL) {
		return EINVAL;
	}
	if (gr->fatal) {
		return gr->innocent ? ECONNRESET : EIO;         /* (kb_gpu_reset) */
	}
	gr->last_kick = now;
	gr->runnable = 1;
	gr->sync_blocked = 0;
	gr->kicks++;
	kb.n_kick++;
	hakios_crumb(36, (uint32_t)kb.n_kick, 0);
	group_busy(gr);
	if (gr->slot < 0) {
		if (!gr->wait_since) {
			gr->wait_since = now;
		}
		r = group_resident(gr, now);
	} else {
		r = 0;
	}
	if (r == 0) {
		doorbell((uint32_t)gr->slot + 1);
		if (!gr->logged) {
			gr->logged = 1;
			printf("zkbase: %s[%d]: group %u started in slot %d, AS %d\n", c->name, c->pid, gr->id, gr->slot, gr->as);
		}
	}
	thread_wakeup((event_t)&kb.irq_job);                    /* (the service polls while a group is busy) */
	return 0;
}

static void
kq_terminate(struct kb_ctx *c, uint64_t ring)
{
	int qi = kq_find(c, ring);

	if (qi < 0) {
		return;
	}
	if (c->q[qi].group >= 0) {
		struct kb_group *gr = group_of(c, (uint32_t)c->q[qi].group);
		uint32_t csi = (uint32_t)c->q[qi].csi;
		if (gr != NULL && csi < KB_MAX_CS && gr->q[csi].bound && gr->q[csi].ring_va == ring) {
			if (gr->started) {
				cs_stop(gr, csi);
				cs_kernel_doorbell(gr, 1u << csi);
			}
			gr->q[csi].bound = 0;
		}
	}
	bzero(&c->q[qi], sizeof(c->q[qi]));
	c->q[qi].group = -1;
}

static int
heap_init(struct kb_ctx *c, uint32_t chunk_size, uint32_t initial, uint32_t max_chunks, uint64_t *heap_va, uint64_t *first_chunk)
{
	uint32_t i, total, spare;
	int k = -1;
	struct kb_alloc *actx, *chunks;

	if (chunk_size == 0 || (chunk_size & 4095) || initial == 0 || initial > max_chunks) {
		return EINVAL;
	}
	for (i = 0; i < KB_MAX_HEAPS; i++) {
		if (c->heap[i].heap_va == 0) {
			k = (int)i;
			break;
		}
	}
	if (k < 0) {
		return ENOMEM;
	}
	total = (uint32_t)(KB_MAX_HEAP / chunk_size);
	total = MAX(total, initial);
	total = MIN(total, max_chunks);
	spare = total - initial;
	c->heap[k].heap_va = 1;                                 /* (taken while the lock is let go) */
	actx = kernel_alloc(c, 4096);
	chunks = actx != NULL ? kernel_alloc(c, (uint64_t)total * chunk_size) : NULL;
	if (chunks == NULL) {
		if (actx != NULL) {
			alloc_free(c, actx);
		}
		c->heap[k].heap_va = 0;
		return ENOMEM;
	}
	for (i = 0; i + 1 < initial; i++) {                     /* kbase link_chunk */
		uint64_t next = chunks->gpu_va + (uint64_t)(i + 1) * chunk_size, w = (next & ~0xFFFull) | (chunk_size >> 12);
		kbm_write(chunks->mem, (uint64_t)i * chunk_size, &w, sizeof(w));
	}
	c->heap[k].ctx = actx;
	c->heap[k].chunks = chunks;
	c->heap[k].heap_va = actx->gpu_va;
	c->heap[k].spare_va = chunks->gpu_va + (uint64_t)initial * chunk_size;
	c->heap[k].chunk_size = chunk_size;
	c->heap[k].spare_count = spare;
	c->heap[k].next = 0;
	c->heap[k].total = total;
	c->heap[k].max_chunks = max_chunks;
	*heap_va = actx->gpu_va;
	*first_chunk = chunks->gpu_va;
	return 0;
}

static int
heap_term(struct kb_ctx *c, uint64_t heap_va)
{
	for (uint32_t i = 0; i < KB_MAX_HEAPS; i++) {
		if (heap_va != 0 && c->heap[i].heap_va == heap_va) {
			alloc_free(c, c->heap[i].chunks);
			alloc_free(c, c->heap[i].ctx);
			for (uint32_t j = 0; j < c->heap[i].ngrow; j++) {
				alloc_free(c, c->heap[i].grow[j]);
			}
			bzero(&c->heap[i], sizeof(c->heap[i]));
			return 0;
		}
	}
	return EINVAL;
}

/* MMAP: the region of a handle into the caller */
static int
kb_mmap(struct kb_ctx *c, struct kb_hakios_mmap *r)
{
	uint64_t h = r->handle;
	bool ro = !(r->prot & PROT_WRITE);

	if (h >= KB_IO_HANDLE && h < KB_IO_HANDLE + KB_CTX_GROUPS * 0x10000ull) {
		struct kb_group *gr = group_of(c, (uint32_t)((h - KB_IO_HANDLE) / 0x10000));
		if (gr == NULL || gr->io_pa == 0 || gr->io_map != NULL) {
			return EINVAL;
		}
		if ((gr->io_map = kbm_phys_range(gr->io_pa, 3 * c->page)) == NULL ||
		    (gr->io_cpu = kbm_map_task(gr->io_map, c->task, false)) == 0) {
			if (gr->io_map != NULL) {
				kbm_free(gr->io_map);
				gr->io_map = NULL;
			}
			return ENOMEM;
		}
		r->out_address = gr->io_cpu;
		return 0;
	}
	struct kb_alloc *a = alloc_find(c, h);
	if (a == NULL || a->kernel || a->import || a->cpu_va != 0 || a->mapping || r->length > a->size) {
		return EINVAL;
	}
	bool map_ro = ro && !a->exec && (a->flags & BASE_MEM_PROT_CPU_WR) == 0;
	bool is_same_va = (a->cookie != 0 && a->cookie == h);
	int attr = a->uncached ? PTE_ATTR_NC : PTE_ATTR_CACHED;
	bool gpu_ro = !(a->flags & BASE_MEM_PROT_GPU_WR);
	uint64_t sz = a->size;
	struct kbm *m = a->mem;
	task_t task = c->task;
	a->mapping = 1;
	lck_mtx_unlock(kb.lock);
	uint64_t va = kbm_map_task(m, task, map_ro);
	int map_err = 0;
	if (va != 0 && is_same_va) {
		map_err = ctx_map_pt(c, m, va, sz, attr, gpu_ro);
	}
	lck_mtx_lock(kb.lock);
	a->mapping = 0;
	if (va == 0) {
		return ENOMEM;
	}
	a->cpu_va = va;
	c->mapped_bytes += a->size;
	if (a->size >= (4ull << 20)) {
		printf("zkbase: %s[%d]: %#llx bytes mapped at %#llx%s (%llu MB mapped)\n", c->name, c->pid, a->size, a->cpu_va,
		    map_ro ? " read-only" : "", c->mapped_bytes >> 20);
	}
	if (is_same_va) {                                       /* SAME_VA: the GPU sees it there too */
		a->cookie = 0;
		a->gpu_va = a->cpu_va;
		a->gpu_mapped = 1;
		if (map_err != 0) {
			alloc_free(c, a);
			return ENOMEM;
		}
		mb();
		kb_flush_as(ctx_as(c), a->gpu_va, a->gpu_va + a->size);
	}
	r->out_address = a->cpu_va;
	return 0;
}

static int
kb_munmap(struct kb_ctx *c, uint64_t address)
{
	for (uint32_t i = 0; i < KB_CTX_GROUPS; i++) {
		struct kb_group *gr = c->grp[i];
		if (gr != NULL && gr->io_map != NULL && gr->io_cpu == address) {
			kbm_free(gr->io_map);
			gr->io_map = NULL;
			gr->io_cpu = 0;
			return 0;
		}
	}
	struct kb_alloc *a = alloc_find_cpu(c, address);
	if (a == NULL || a->cpu_va != address || a->mapping) {
		return ENOENT;
	}
	if (a->exec) {                                          /* not SAME_VA: only the CPU's mapping goes */
		struct kbm *m = a->mem;
		a->mapping = 1;
		a->cpu_va = 0;
		c->mapped_bytes -= a->size;
		lck_mtx_unlock(kb.lock);
		kbm_unmap_task(m);
		lck_mtx_lock(kb.lock);
		a->mapping = 0;
	} else {
		struct kbm *m = alloc_detach_and_unmap(c, a);   /* a SAME_VA region goes with its mapping (kbase) */
		lck_mtx_unlock(kb.lock);
		kbm_free(m);
		lck_mtx_lock(kb.lock);
	}
	return 0;
}

static int
kb_ioctl_locked(struct kb_ctx *c, u_long cmd, caddr_t data)
{
	if (!c->checked && cmd != KBASE_IOCTL_VERSION_CHECK_CSF && cmd != KBASE_IOCTL_VERSION_CHECK_JM) {
		return EPERM;
	}
	switch (cmd) {
	case KBASE_IOCTL_VERSION_CHECK_CSF: {
		struct kbase_ioctl_version_check *v = (void *)data;
		v->major = KB_UAPI_MAJOR;
		v->minor = KB_UAPI_MINOR;
		c->checked = 1;
		return 0;
	}
	case KBASE_IOCTL_VERSION_CHECK_JM:
		return EPERM;
	case KBASE_IOCTL_SET_FLAGS:
		c->flagged = 1;
		return 0;
	case KBASE_IOCTL_GET_GPUPROPS: {
		struct kbase_ioctl_get_gpuprops *p = (void *)data;
		uint32_t n;
		return get_props(p->buffer, p->size, &n);
	}
	case KB_HAKIOS_GET_GPUPROPS: {
		struct kb_hakios_props *p = (void *)data;
		return get_props(p->buffer, p->size, &p->out_size);
	}
	case KB_HAKIOS_MMAP:
		return kb_mmap(c, (void *)data);
	case KB_HAKIOS_MUNMAP:
		return kb_munmap(c, ((struct kb_hakios_munmap *)(void *)data)->address);
	case KB_HAKIOS_SURFACE_BUSY: {
		struct kb_hakios_surface_busy *b = (void *)data;
		if (b->delta != 1 && b->delta != -1) {
			return EINVAL;
		}
		MiniIOSurfaceGPUBusy(b->surface, b->delta);
		return 0;
	}
	case KBASE_IOCTL_MEM_ALLOC: {
		union kbase_ioctl_mem_alloc *m = (void *)data;
		uint64_t f, va;
		int r = mem_alloc(c, m->in.va_pages, m->in.flags, &f, &va);
		if (r == 0) {
			m->out.flags = f;
			m->out.gpu_va = va;
		}
		return r;
	}
	case KBASE_IOCTL_MEM_ALLOC_EX: {
		union kbase_ioctl_mem_alloc_ex *m = (void *)data;
		uint64_t f, va;
		int r;
		if (m->in.fixed_address != 0) {
			return EINVAL;
		}
		r = mem_alloc(c, m->in.va_pages, m->in.flags, &f, &va);
		if (r == 0) {
			m->out.flags = f;
			m->out.gpu_va = va;
		}
		return r;
	}
	case KBASE_IOCTL_MEM_ALIAS:
		return mem_alias(c, (void *)data);
	case KBASE_IOCTL_MEM_IMPORT:
		return mem_import(c, (void *)data);
	case KBASE_IOCTL_MEM_FREE: {
		uint64_t va = ((struct kbase_ioctl_mem_free *)(void *)data)->gpu_addr;
		struct kb_alloc *a = *import_slot(c, va);

		/* (an import first: a program's pages can have gone, and their address be a new buffer's: that is not meant) */
		while (a != NULL && a->gpu_va != va) {
			a = a->hnext;
		}
		if (a == NULL) {
			a = alloc_find(c, va);
		}
		if (a == NULL || a->kernel || a->mapping) {
			return EINVAL;
		}
		if (a->import && a->shares > 0) {
			a->shares--;
			return 0;
		}
		{
			struct kbm *m = alloc_detach_and_unmap(c, a);
			lck_mtx_unlock(kb.lock);
			kbm_free(m);
			lck_mtx_lock(kb.lock);
		}
		return 0;
	}
	case KBASE_IOCTL_MEM_QUERY: {
		union kbase_ioctl_mem_query *q = (void *)data;
		struct kb_alloc *a = alloc_find(c, q->in.gpu_addr);
		if (a == NULL) {
			return EINVAL;
		}
		q->out.value = q->in.query == KBASE_MEM_QUERY_FLAGS ? a->flags : a->size / c->page;
		return 0;
	}
	case KBASE_IOCTL_MEM_SYNC: {
		struct kbase_ioctl_mem_sync *s = (void *)data;
		struct kb_alloc *a = *import_slot(c, s->handle);        /* (the two walks below took 30 us in the window server) */
		while (a != NULL && (a->gpu_va != s->handle || s->user_addr < a->gpu_va || s->user_addr >= a->gpu_va + a->size)) {
			a = a->hnext;
		}
		if (a == NULL) {
			a = alloc_find_cpu(c, s->user_addr);
		}
		if (a == NULL) {
			for (a = c->allocs; a != NULL; a = a->next) {
				if (a->import && s->user_addr >= a->gpu_va && s->user_addr < a->gpu_va + a->size) {
					break;
				}
			}
		}
		if (a != NULL && a->import && !a->mapping) {
			struct kbm *sm = a->mem;
			uint64_t off = s->user_addr - a->gpu_va;
			uint64_t sz = s->size;
			int op = s->type == BASE_SYNCSET_OP_MSYNC ? 1 : 2;
			a->mapping = 1;
			lck_mtx_unlock(kb.lock);
			kbm_sync(sm, off, sz, op);
			lck_mtx_lock(kb.lock);
			a->mapping = 0;
		}
		return 0;
	}
	case KBASE_IOCTL_MEM_COMMIT:
	case KBASE_IOCTL_MEM_FLAGS_CHANGE:
	case KBASE_IOCTL_MEM_EXEC_INIT:
	case KBASE_IOCTL_MEM_JIT_INIT:
		return 0;
	case KBASE_IOCTL_GET_CPU_GPU_TIMEINFO: {
		union kbase_ioctl_get_cpu_gpu_timeinfo *t = (void *)data;
		uint64_t ns, ts, cyc;
		ts = rd64(0x98);
		absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
		cyc = rd64(0x90);
		bzero(&t->out, sizeof(t->out));
		t->out.sec = ns / NSEC_PER_SEC;
		t->out.nsec = (uint32_t)(ns % NSEC_PER_SEC);
		t->out.timestamp = ts;
		t->out.cycle_counter = cyc;
		return 0;
	}
	case KBASE_IOCTL_CS_GET_GLB_IFACE: {
		union kbase_ioctl_cs_get_glb_iface *r = (void *)data;
		const uint32_t *glb = (const uint32_t *)g.shared, *grp = (const uint32_t *)(g.shared + FW_GROUP_CTRL);
		uint32_t total = g.ngroups * g.nstreams, i;
		int e = 0;
		for (i = 0; r->in.groups_ptr != 0 && i < g.ngroups && i < r->in.max_group_num && e == 0; i++) {
			struct basep_cs_group_control gc = { .features = grp[0], .stream_num = grp[5], .suspend_size = grp[3] };
			e = copyout(&gc, (user_addr_t)(r->in.groups_ptr + i * sizeof(gc)), sizeof(gc));
		}
		for (i = 0; r->in.streams_ptr != 0 && i < total && i < r->in.max_total_stream_num && e == 0; i++) {
			struct basep_cs_stream_control sc = {
				.features = *(const uint32_t *)(g.shared + FW_GROUP_CTRL + FW_STREAM_CTRL + (i % g.nstreams) * g.stream_stride)
			};
			e = copyout(&sc, (user_addr_t)(r->in.streams_ptr + i * sizeof(sc)), sizeof(sc));
		}
		if (e) {
			return e;
		}
		bzero(&r->out, sizeof(r->out));
		r->out.glb_version = glb[0];
		r->out.features = glb[1];
		r->out.group_num = glb[4];
		r->out.prfcnt_size = glb[6];
		r->out.total_stream_num = total;
		r->out.instr_features = glb[7];
		return 0;
	}
	case KBASE_IOCTL_CS_QUEUE_REGISTER: {
		struct kbase_ioctl_cs_queue_register *q = (void *)data;
		int i = kq_find(c, q->buffer_gpu_addr);
		for (int k = 0; i < 0 && k < KB_CTX_QUEUES; k++) {
			if (c->q[k].ring_size == 0) {
				i = k;
			}
		}
		if (i < 0 || q->buffer_size == 0) {
			return i < 0 ? ENOSPC : EINVAL;
		}
		c->q[i].ring_va = q->buffer_gpu_addr;
		c->q[i].ring_size = q->buffer_size;
		c->q[i].priority = q->priority;
		c->q[i].group = -1;
		return 0;
	}
	case KBASE_IOCTL_CS_QUEUE_BIND:
		return kq_bind(c, (void *)data);
	case KBASE_IOCTL_CS_QUEUE_KICK:
		return kq_kick(c, ((struct kbase_ioctl_cs_queue_kick *)(void *)data)->buffer_gpu_addr);
	case KBASE_IOCTL_CS_QUEUE_TERMINATE:
		kq_terminate(c, ((struct kbase_ioctl_cs_queue_terminate *)(void *)data)->buffer_gpu_addr);
		return 0;
	case KBASE_IOCTL_CS_QUEUE_GROUP_CREATE_1_6: {
		union kbase_ioctl_cs_queue_group_create_1_6 *q = (void *)data;
		uint8_t h;
		uint32_t uid;
		int r = group_create(c, q->in.tiler_mask, q->in.fragment_mask, q->in.compute_mask, q->in.cs_min, q->in.priority,
		    q->in.tiler_max, q->in.fragment_max, q->in.compute_max, 0, &h, &uid);
		if (r == 0) {
			bzero(&q->out, sizeof(q->out));
			q->out.group_handle = h;
			q->out.group_uid = uid;
		}
		return r;
	}
	case KBASE_IOCTL_CS_QUEUE_GROUP_CREATE_1_18: {
		union kbase_ioctl_cs_queue_group_create_1_18 *q = (void *)data;
		uint8_t h;
		uint32_t uid;
		int r = group_create(c, q->in.tiler_mask, q->in.fragment_mask, q->in.compute_mask, q->in.cs_min, q->in.priority,
		    q->in.tiler_max, q->in.fragment_max, q->in.compute_max, q->in.csi_handlers, &h, &uid);
		if (r == 0) {
			bzero(&q->out, sizeof(q->out));
			q->out.group_handle = h;
			q->out.group_uid = uid;
		}
		return r;
	}
	case KBASE_IOCTL_CS_QUEUE_GROUP_CREATE: {
		union kbase_ioctl_cs_queue_group_create *q = (void *)data;
		uint8_t h;
		uint32_t uid;
		int r = group_create(c, q->in.tiler_mask, q->in.fragment_mask, q->in.compute_mask, q->in.cs_min, q->in.priority,
		    q->in.tiler_max, q->in.fragment_max, q->in.compute_max, q->in.csi_handlers, &h, &uid);
		if (r == 0) {
			bzero(&q->out, sizeof(q->out));
			q->out.group_handle = h;
			q->out.group_uid = uid;
		}
		return r;
	}
	case KBASE_IOCTL_CS_QUEUE_GROUP_TERMINATE: {
		struct kb_group *gr = group_of(c, ((struct kbase_ioctl_cs_queue_group_term *)(void *)data)->group_handle);
		if (gr == NULL) {
			return EINVAL;
		}
		for (int i = 0; i < KB_CTX_QUEUES; i++) {
			if (c->q[i].ring_size != 0 && c->q[i].group == (int)gr->handle) {
				c->q[i].group = -1;
			}
		}
		group_free(gr);
		return 0;
	}
	case KBASE_IOCTL_CS_EVENT_SIGNAL:
		notify_event(c);
		return 0;
	case KBASE_IOCTL_CS_TILER_HEAP_INIT: {
		union kbase_ioctl_cs_tiler_heap_init *h = (void *)data;
		uint64_t va, first;
		int r = heap_init(c, h->in.chunk_size, h->in.initial_chunks, h->in.max_chunks, &va, &first);
		if (r == 0) {
			h->out.gpu_heap_va = va;
			h->out.first_chunk_va = first;
		}
		return r;
	}
	case KBASE_IOCTL_CS_TILER_HEAP_INIT_1_13: {
		union kbase_ioctl_cs_tiler_heap_init_1_13 *h = (void *)data;
		uint64_t va, first;
		int r = heap_init(c, h->in.chunk_size, h->in.initial_chunks, h->in.max_chunks, &va, &first);
		if (r == 0) {
			h->out.gpu_heap_va = va;
			h->out.first_chunk_va = first;
		}
		return r;
	}
	case KBASE_IOCTL_CS_TILER_HEAP_TERM:
		return heap_term(c, ((struct kbase_ioctl_cs_tiler_heap_term *)(void *)data)->gpu_heap_va);
	default:
		return ENOTTY;                                  /* (KCPU queues, JM's JOB_SUBMIT: Mesa does without them) */
	}
}

/* user_exception_trace.c, on a bad access in a task with GPU contexts: which of its allocations the address is in */
void zkbase_explain(task_t task, uint64_t address);
void
zkbase_explain(task_t task, uint64_t address)
{
	if (!kb.up || kb.lock == NULL) {
		return;
	}
	lck_mtx_lock(kb.lock);
	for (int m = 1; m <= KB_MAX_CTX; m++) {
		struct kb_ctx *c = kb.ctx[m];
		if (c == NULL || c->task != task) {
			continue;
		}
		struct kb_alloc *in = NULL, *below = NULL, *above = NULL;
		unsigned n = 0;
		for (struct kb_alloc *a = c->allocs; a != NULL; a = a->next, n++) {
			if (a->cpu_va == 0) {
				continue;
			}
			if (address >= a->cpu_va && address < a->cpu_va + a->size) {
				in = a;
			} else if (a->cpu_va + a->size <= address && (below == NULL || a->cpu_va > below->cpu_va)) {
				below = a;
			} else if (a->cpu_va > address && (above == NULL || a->cpu_va < above->cpu_va)) {
				above = a;
			}
		}
		printf("zkbase: %s[%d]: %#llx is %s (%u allocations, %llu MB mapped)\n", c->name, c->pid, address,
		    in ? "in a GPU allocation" : "in none of its GPU allocations", n, c->mapped_bytes >> 20);
		struct kb_alloc *show[3] = { in, below, above };
		const char *what[3] = { "in", "below", "above" };
		for (int i = 0; i < 3; i++) {
			if (show[i] != NULL) {
				printf("zkbase:   %s: cpu %#llx+%#llx gpu %#llx flags %#llx%s%s%s\n", what[i], show[i]->cpu_va,
				    show[i]->size, show[i]->gpu_va, show[i]->flags, show[i]->exec ? " exec" : "",
				    show[i]->import ? " import" : "", show[i]->alias ? " alias" : "");
			}
		}
	}
	lck_mtx_unlock(kb.lock);
}

/* ---- the device ---- */
static struct kb_ctx *
ctx_of(dev_t dev)
{
	int m = minor(dev);

	return m > 0 && m <= KB_MAX_CTX ? kb.ctx[m] : NULL;
}

static int
kb_clone(__unused dev_t dev, int action)
{
	if (action == DEVFS_CLONE_ALLOC) {
		int r = -1, again = 0;

		lck_mtx_lock(kb.lock);
		for (int m = 1; m <= KB_MAX_CTX; m++) {
			if (!kb.minor_used[m]) {
				r = m;
				break;
			}
		}
		/*
		 * devfs asks at every lookup, a stat or a refused open too, and says nothing when no open follows: those minors
		 * were never had back, and after some 20 minutes no program begun then had a GPU (Weather without its clouds,
		 * wallpapers without theirs, 2026-12-25). With none left, the one longest given and not open.
		 */
		for (int m = 1; r < 0 && m <= KB_MAX_CTX; m++) {
			if (kb.ctx[m] == NULL && (again == 0 || kb.minor_at[m] < kb.minor_at[again])) {
				again = m;
			}
		}
		if (r < 0 && again != 0) {
			r = again;
			kb.minors_again++;
		}
		if (r > 0) {
			kb.minor_used[r] = 1;
			kb.minor_at[r] = mach_absolute_time();
		}
		lck_mtx_unlock(kb.lock);
		if (r < 0) {
			printf("zkbase: all %d contexts open: an open of /dev/mali0 fails (ENOMEM)\n", KB_MAX_CTX);
		}
		return r;
	}
	return 0;
}

static int
kb_open(dev_t dev, __unused int flags, __unused int devtype, struct proc *p)
{
	int m = minor(dev);
	struct kb_ctx *c;
	uint64_t root;

	if (m <= 0 || m > KB_MAX_CTX) {
		return ENXIO;
	}
	c = kalloc_type(struct kb_ctx, Z_WAITOK | Z_ZERO);
	c->pt_lock = lck_mtx_alloc_init(kb.lgrp, LCK_ATTR_NULL);
	lck_mtx_lock(kb.lock);
	if (kb.ctx[m] != NULL || (root = pp_alloc(1)) == 0) {
		lck_mtx_unlock(kb.lock);
		lck_mtx_free(c->pt_lock, kb.lgrp);
		kfree_type(struct kb_ctx, c);
		return kb.ctx[m] != NULL ? EBUSY : ENOMEM;
	}
	c->minor = m;
	c->root_pa = root;
	c->pt_pages = 1;
	c->task = current_task();
	task_reference(c->task);
	c->pid = proc_pid(p);
	proc_name(c->pid, c->name, sizeof(c->name));
	printf("zkbase: /dev/mali0 opened by %s[%d] (context %d)\n", c->name, c->pid, m);
	c->page = vm_map_page_size(get_task_map(c->task));
	c->next_cookie = BASE_MEM_COOKIE_BASE;
	c->exec_next = KB_EXEC_VA;
	c->kzone_next = KB_KZONE_VA;
	for (int i = 0; i < KB_CTX_QUEUES; i++) {
		c->q[i].group = -1;
	}
	kb.ctx[m] = c;
	kb.minor_used[m] = 1;
	lck_mtx_unlock(kb.lock);
	printf("zkbase: %s[%d] opened context %d (%llu KB pages)\n", c->name, c->pid, m, c->page >> 10);
	return 0;
}

static int
kb_close(dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	int m = minor(dev);
	struct kb_ctx *c;
	uint64_t mapped;

	lck_mtx_lock(kb.lock);
	c = ctx_of(dev);
	if (c == NULL) {
		if (m > 0 && m <= KB_MAX_CTX) {
			kb.minor_used[m] = 0;
		}
		lck_mtx_unlock(kb.lock);
		return 0;
	}
	while (c->grow_busy != 0) {                     /* heap_grow has kb.lock let go with this context */
		lck_mtx_sleep(kb.lock, LCK_SLEEP_DEFAULT, (event_t)&c->grow_busy, THREAD_UNINT);
	}
	pt_close_locked(c);
	for (uint32_t i = 0; i < KB_CTX_GROUPS; i++) {
		if (c->grp[i] != NULL) {
			group_free(c->grp[i]);
		}
	}
	mapped = c->mapped_bytes;
	struct kb_alloc *allocs = c->allocs;
	c->allocs = NULL;
	selthreadclear(&c->si);
	kb.ctx[m] = NULL;
	kb.minor_used[m] = 0;
	lck_mtx_unlock(kb.lock);
	while (allocs != NULL) {
		struct kb_alloc *next = allocs->next;
		kbm_free(allocs->mem);
		kfree_type(struct kb_alloc, allocs);
		allocs = next;
	}
	ctx_pt_free(c->root_pa, 0);
	lck_mtx_free(c->pt_lock, kb.lgrp);
	pt_reap();
	printf("zkbase: %s[%d] closed context %d (%u page-table pages, %llu MB mapped)\n", c->name, c->pid, m, c->pt_pages,
	    mapped >> 20);
	task_deallocate(c->task);
	kfree_type(struct kb_ctx, c);
	return 0;
}

static int
kb_read(dev_t dev, struct uio *uio, __unused int ioflag)
{
	struct base_csf_notification n;
	struct kb_ctx *c;
	int r = EAGAIN;

	if (uio_resid(uio) < (user_ssize_t)sizeof(n)) {
		return EINVAL;
	}
	lck_mtx_lock(kb.lock);
	c = ctx_of(dev);
	if (c != NULL && c->nhead != c->ntail) {
		n = c->notif[c->nhead++ % KB_NOTIF];
		r = 0;
	}
	lck_mtx_unlock(kb.lock);
	return r == 0 ? uiomove((caddr_t)&n, sizeof(n), uio) : r;
}

static int
kb_select(dev_t dev, int which, void *wql, struct proc *p)
{
	struct kb_ctx *c;
	int r = 0;

	if (which != FREAD) {
		return 0;
	}
	lck_mtx_lock(kb.lock);
	c = ctx_of(dev);
	if (c != NULL) {
		if (c->nhead != c->ntail) {
			r = 1;
		} else {
			selrecord(p, &c->si, wql);
		}
	}
	lck_mtx_unlock(kb.lock);
	return r;
}

static int
kb_ioctl(dev_t dev, u_long cmd, caddr_t data, __unused int fflag, __unused struct proc *p)
{
	struct kb_ctx *c;
	int r;

	if (cmd == KB_HAKIOS_SURFACE_BUSY) {
		struct kb_hakios_surface_busy *b = (void *)data;
		if (b->delta != 1 && b->delta != -1) {
			return EINVAL;
		}
		const uint64_t t0 = mach_absolute_time();
		MiniIOSurfaceGPUBusy(b->surface, b->delta);
		const uint32_t n = (uint32_t)(cmd & 0xFF);
		kb_ioc_n[n]++;
		kb_ioc_abs[n] += mach_absolute_time() - t0;
		return 0;
	}
	const uint64_t t0 = mach_absolute_time();
	lck_mtx_lock(kb.lock);
	const uint64_t t1 = mach_absolute_time();
	c = ctx_of(dev);
	if (c != NULL && current_task() == c->task && c->mode == 0) {
		/* the first ioctl: DRM's VERSION (Mesa's drmGetVersion) makes the context panthor's, if it may be */
		c->mode = 1;
		if (cmd == DRM_IOCTL_VERSION && pt_enabled && pt_open_locked(c) == 0) {
			c->mode = 2;
		}
	}
	if (c != NULL && current_task() == c->task && c->mode == 2) {
		lck_mtx_unlock(kb.lock);
		r = pt_ioctl(c, cmd, data);
		const uint32_t n = (uint32_t)(cmd & 0xFF);
		kb_ioc_n[n]++;
		kb_ioc_abs[n] += mach_absolute_time() - t1;
		kb_ioc_lockwait += t1 - t0;
		return r;
	}
	r = c != NULL && current_task() == c->task ? kb_ioctl_locked(c, cmd, data) : EBADF;
	lck_mtx_unlock(kb.lock);
	{
		const uint32_t n = (uint32_t)(cmd & 0xFF);
		kb_ioc_n[n]++;
		kb_ioc_abs[n] += mach_absolute_time() - t1;
		kb_ioc_lockwait += t1 - t0;
	}
	return r;
}

static const struct cdevsw kb_cdevsw = {
	.d_open = kb_open, .d_close = kb_close, .d_read = kb_read, .d_write = eno_rdwrt,
	.d_ioctl = kb_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = kb_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/* after the firmware is up (zgpu_start): the slots' suspend buffers, the pool's pages, the interrupts, the device */
static int
kb_start(void)
{
	thread_t thread;
	uint64_t pool_bytes;

	(void)PE_parse_boot_argn("zgpu_panthor", &pt_enabled, sizeof(pt_enabled));
	kb.lgrp = lck_grp_alloc_init("zkbase", LCK_GRP_ATTR_NULL);
	kb.lock = lck_mtx_alloc_init(kb.lgrp, LCK_ATTR_NULL);
	kb.pp_lock = lck_mtx_alloc_init(kb.lgrp, LCK_ATTR_NULL);
	kb.nslots = MIN(g.ngroups, KB_SLOTS);
	if (g.suspend_size == 0 || g.suspend_size > KB_SUSP_STEP) {
		printf("zkbase: suspend buffers of %u bytes: not provided for\n", g.suspend_size);
		return -1;
	}
	for (uint32_t s = 0; s < kb.nslots; s++) {
		for (uint32_t p = 0; p < KB_SUSP_STEP; p += 4096) {
			if (!mcu_free(KB_SUSP_MCU_VA + s * KB_SUSP_STEP + p) || (p < 0x10000 && !mcu_free(io_mcu((int)s) + p))) {
				printf("zkbase: the firmware has MCU address %x: no room for the slots' pages\n", KB_SUSP_MCU_VA + s * KB_SUSP_STEP + p);
				return -1;
			}
		}
	}
	for (uint32_t s = 0; s < kb.nslots; s++) {
		if (zalloc_nc(&kb.susp[s], g.suspend_size)) {
			return -1;
		}
		for (uint32_t p = 0; p < kb.susp[s].size; p += 4096) {
			if (pt_map(&g.pt0, &g.pt0_used, KB_SUSP_MCU_VA + s * KB_SUSP_STEP + p, kb.susp[s].pa + p, PTE_ATTR_NC, 0, 1)) {
				printf("zkbase: no MCU page tables left for the suspend buffers\n");
				return -1;
			}
		}
	}
	mcu_flush();
	pool_bytes = MIN((uint64_t)KB_POOL_MAX, (g.pool_size - g.pool_used) & ~0xFFFFull);
	pool_bytes = pool_bytes > (2u << 20) ? pool_bytes - (1u << 20) : 0;     /* (a little left for the others) */
	kb.pp_pages = (uint32_t)(pool_bytes / 4096);
	kb.pp_bits = kalloc_data((kb.pp_pages + 7) / 8, Z_WAITOK | Z_ZERO);
	{
		struct zmem pm;
		if (kb.pp_pages < 1024 || kb.pp_bits == NULL || zalloc_nc(&pm, kb.pp_pages * 4096)) {
			printf("zkbase: not enough of the low pool left (%llu KB)\n", (g.pool_size - g.pool_used) >> 10);
			return -1;
		}
		kb.pp_kva = pm.kva;
		kb.pp_pa = pm.pa;
	}
	nanoseconds_to_absolutetime(4 * NSEC_PER_MSEC, &kb.slice);
	nanoseconds_to_absolutetime(NSEC_PER_MSEC, &kb.ms);
	kb.last_report = mach_absolute_time();

	wr(g.regs, JOB_IRQ_CLEAR, 0xFFFFFFFFu);
	wr(g.regs, MMU_IRQ_CLEAR, 0xFFFFFFFFu);
	wr(g.regs, JOB_IRQ_MASK, 0x80000000u | ((1u << kb.nslots) - 1));
	wr(g.regs, MMU_IRQ_MASK, 0x0000FFFFu);   /* page faults; bits 16+ come with every AS command here */
	kb.irq_ok = gic_v3_spi_attach(KB_JOB_INTID, false, kb_irq, NULL) == KERN_SUCCESS;
	if (gic_v3_spi_attach(KB_MMU_INTID, false, kb_irq, NULL) != KERN_SUCCESS) {
		kb.irq_ok = 0;
	}
	if (kernel_thread_start_priority(kb_thread, NULL, 92, &thread) != KERN_SUCCESS) {
		return -1;
	}
	thread_set_thread_name(thread, "zkbase");
	thread_deallocate(thread);

	kb.major = cdevsw_add(-1, &kb_cdevsw);
	if (kb.major < 0) {
		printf("zkbase: no device major\n");
		return -1;
	}
	(void)cdevsw_setkqueueok(kb.major, &kb_cdevsw, CDEVSW_SELECT_KQUEUE);
	if (devfs_make_node_clone(makedev(kb.major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, kb_clone, "mali0") == NULL) {
		printf("zkbase: /dev/mali0 not made\n");
		return -1;
	}
	kb.up = 1;
	printf("zkbase: /dev/mali0 up: %u CSG slots, %u streams each, suspend buffers of %u KB, %u pool pages, interrupts %s%s\n",
	    kb.nslots, g.nstreams, g.suspend_size >> 10, kb.pp_pages, kb.irq_ok ? "on (SPI 379, 380)" : "off: polled",
	    pt_enabled ? ", panthor uAPI 1.5 too" : "");
	return 0;
}

#include "zuma_panthor.c"

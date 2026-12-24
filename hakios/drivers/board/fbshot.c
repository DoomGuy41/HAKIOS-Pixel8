/*
 * /dev/fbshot: what the panel shows, for a screenshot over the network (tools/p.sh 'cat /dev/fbshot' > s.raw).
 *
 * The frame is the one the display driver last said it shows (loader_screen_now(): flipping and scanout tell its
 * address and geometry), else the firmware's framebuffer, copied whole when a read starts at offset 0. A read gives a 16-byte header -- "FBSH", width, height, bytes
 * per pixel (4) -- then the rows, width x 4 bytes each (BGRA), packed. The frame is read with aligned 32-bit loads
 * through a mapping of its own (it may be memory outside the kernel's, mapped as a device), and copied out from a
 * buffer of ours. Root only (0400).
 */
#include <console/video_console.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <sys/uio.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t io_map(vm_map_offset_t phys_addr, vm_size_t size, unsigned int flags, vm_prot_t prot, bool unmappable);
extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
#define FB_CACHED       0x2             /* VM_WIMG_DEFAULT */
extern void loader_screen_now(uint64_t *phys, uint32_t *width, uint32_t *height, uint32_t *stride);
extern struct vc_info vinfo;    /* the boot framebuffer, as the text console knows it */
void hakios_fbshot_init(void);

#define MAPS    8
static struct { uint64_t phys, size; volatile uint8_t *kva; } maps[MAPS];
static unsigned nmaps;

static volatile uint8_t *
map_of(uint64_t phys, uint64_t size)
{
	for (unsigned i = 0; i < nmaps; i++) {
		if (maps[i].phys == phys && maps[i].size >= size) {
			return maps[i].kva;
		}
	}
	if (nmaps == MAPS) {
		return NULL;            /* (more frames than a display driver flips between: no more mappings) */
	}
	maps[nmaps].kva = (volatile uint8_t *)io_map(phys, (vm_size_t)size, FB_CACHED, VM_PROT_READ, false);
	if (maps[nmaps].kva == NULL) {
		return NULL;
	}
	maps[nmaps].phys = phys;
	maps[nmaps].size = size;
	return maps[nmaps++].kva;
}

static int
fbshot_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static int
fbshot_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

/*
 * One frame for a whole read: the snapshot is taken when a read starts at offset 0 and later reads are served from it.
 * Reading the panel's frame chunk by chunk (cat reads 64-128 KiB at a time) mixed frames, as the display flips
 * between buffers at 120 Hz: torn bands. The copy is ~13 MB at 1242x2688, kept until the next snapshot.
 */
/* /dev/fbthumb (minor 1): every FBTHUMB_STEP-th pixel of every FBTHUMB_STEP-th row, same header -- ~1 ms a frame where the
 * whole frame takes ~160 ms from the uncached scanout (tools that watch the screen change, darwin/userland/applaunch.c) */
#define FBTHUMB_STEP 8
struct fbsnap {
	uint8_t *buf;
	uint64_t size, total;
	uint32_t header[4];
};
static struct fbsnap snaps[2];          /* [0] /dev/fbshot, [1] /dev/fbthumb: one reader's frame never mixes into the other's */
static LCK_GRP_DECLARE(fbshot_grp, "fbshot");
static LCK_MTX_DECLARE(fbshot_lock, &fbshot_grp);

static int
fbshot_take1(struct fbsnap *sn, uint32_t step, bool *moved)
{
	uint64_t phys = 0;
	uint32_t w = 0, h = 0, stride = 0;
	volatile uint8_t *fb;

	loader_screen_now(&phys, &w, &h, &stride);
	if (phys == 0 || w == 0 || h == 0 || stride < w * 4) {
		phys = vinfo.v_physaddr;
		w = vinfo.v_width;
		h = vinfo.v_height;
		stride = vinfo.v_rowbytes;
	}
	if (w == 0 || h == 0 || stride < w * 4 || (phys & 3) || (stride & 3)) {
		return ENXIO;
	}
	fb = map_of(phys & ~0xfffULL, (phys & 0xfff) + (uint64_t)stride * h);
	if (fb == NULL) {
		return ENOMEM;
	}
	fb += phys & 0xfff;
	const uint32_t sw = (w + step - 1) / step, sh = (h + step - 1) / step;
	uint64_t need = (uint64_t)sw * sh * 4;
	if (sn->size < need) {
		if (sn->buf != NULL) {
			kfree_data(sn->buf, sn->size);
		}
		sn->buf = kalloc_data(need, Z_WAITOK);
		sn->size = sn->buf != NULL ? need : 0;
		if (sn->buf == NULL) {
			return ENOMEM;
		}
	}
	const uint64_t began = mach_absolute_time();
	FlushPoC_DcacheRegion((vm_offset_t)(uintptr_t)fb, (size_t)stride * h);
	for (uint32_t row = 0; row < sh; row++) {
		volatile uint32_t *src = (volatile uint32_t *)(fb + (uint64_t)row * step * stride);
		uint32_t *dst = (uint32_t *)(sn->buf + (uint64_t)row * sw * 4);
		if (step == 1) {
			/* whole lines, through the caches, emptied first of what they held of an older frame: uncached a frame took
			 * 90-380 ms, in which the GPU drew the same buffer again several times -- bands of half-drawn frames
			 * (2026-12-22) */
			memcpy(dst, (const void *)(uintptr_t)src, (size_t)sw * 4);
			continue;
		}
		for (uint32_t i = 0; i < sw; i++) {
			dst[i] = src[(uint64_t)i * step];
		}
	}
	if (step == 1) {
		uint64_t ns;
		static unsigned said;
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
		if (said++ < 3) {
			printf("fbshot: %ux%u copied in %llu us\n", sw, sh, ns / 1000);
		}
	}
	sn->header[0] = 0x48534246;     /* "FBSH" */
	sn->header[1] = sw;
	sn->header[2] = sh;
	sn->header[3] = 4;
	sn->total = 16 + need;
	uint64_t phys2 = 0;
	uint32_t w2, h2, stride2;
	loader_screen_now(&phys2, &w2, &h2, &stride2);
	*moved = phys2 != 0 && phys2 != phys;
	return 0;
}

/* Another frame went up during the copy: the buffer may have been drawn in again already, half a new frame over the old one
 * (the Moon's editor at 28 frames/s, 2026-12-22). Then it is copied again, some times at most. */
static int
fbshot_take(struct fbsnap *sn, uint32_t step)
{
	int error = 0;
	bool moved = true;

	for (int i = 0; i < 12 && moved && error == 0; i++) {
		error = fbshot_take1(sn, step, &moved);
	}
	return error;
}

static int
fbshot_read(dev_t dev, struct uio *uio, __unused int flag)
{
	const int thumb = minor(dev) == 1;
	struct fbsnap *sn = &snaps[thumb];
	uint64_t off;
	int error = 0;

	lck_mtx_lock(&fbshot_lock);
	if (uio_offset(uio) == 0 || sn->buf == NULL) {
		error = fbshot_take(sn, thumb ? FBTHUMB_STEP : 1);
	}
	while (error == 0 && uio_resid(uio) > 0 && (off = (uint64_t)uio_offset(uio)) < sn->total) {
		const uint8_t *from = off < 16 ? (const uint8_t *)sn->header + off : sn->buf + (off - 16);
		uint64_t left = off < 16 ? 16 - off : sn->total - off;
		uint32_t n = (uint32_t)MIN(left, (uint64_t)MIN(uio_resid(uio), 1 << 20));

		error = uiomove((caddr_t)(uintptr_t)from, (int)n, uio);
	}
	lck_mtx_unlock(&fbshot_lock);
	return error;
}

static const struct cdevsw fbshot_cdevsw = {
	.d_open       = fbshot_open,
	.d_close      = fbshot_close,
	.d_read       = fbshot_read,
	.d_write      = eno_rdwrt,
	.d_ioctl      = eno_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = 0,
};

void
hakios_fbshot_init(void)
{
	int major = cdevsw_add(-1, &fbshot_cdevsw);

	if (major < 0) {
		printf("fbshot: no character device\n");
		return;
	}
	(void)devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0400, "fbshot");
	(void)devfs_make_node(makedev(major, 1), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0400, "fbthumb");
}

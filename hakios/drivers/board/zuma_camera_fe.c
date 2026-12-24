/*
 * zuma_camera_fe.c: the Pixel 8's cameras, the second half: the MIPI receivers, the ISP's front end (ISPFE) and
 * /dev/hakios-camera (sys/hakios.camera.h), which hands out the sensors' raw frames.
 *
 * Ported from the Pixel 8a's driver (hackios-devices-shiba, drivers/camera/hakios.akita_camera.c: the same chip). Every register
 * table -- the sensors' start-up and modes, the receivers' settings, the front end's per-frame command list -- is in a
 * file, not here: /private/var/root/cam.bin if there is one (tests), else fw/cam.bin of the small image. tools/cam/mkcam.py
 * makes it from this phone's own files; never commit it.
 *
 * Unlike there, the front end's power domain is off while no camera runs (zuma_pd.c switches it off at boot) and every
 * session powers it up: it always starts from its reset state, and any camera can follow any other.
 *
 * Memory: the front end's DMA reaches only what is below 4 GB: CAM_LOW, 52 MB of RAM outside the kernel's window that the
 * firmware left free. +1 MB the SysMMU's table, +2 the command queue, lists and tables, +4 scratch (every output not
 * wanted), +8 a small side output, +10 and +30 the two frames.
 * A program that hands over surfaces (HAKIOS_CAMERA_SURFACES) has the frames drawn into those instead, wherever they are:
 * the SysMMU's second-level tables (+1.25 MB) name their pages. Nothing is copied then (it cost 8 ms of processor a frame).
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/kern_types.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <vm/memory_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/hakios.camera.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <vm/vm_kern_xnu.h>

#include "zuma_camera.h"
#include "hakios_surface.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern addr64_t kvtophys(vm_offset_t va);
extern vm_map_address_t pmap_map(vm_map_address_t virt, vm_offset_t start, vm_offset_t end, vm_prot_t prot, unsigned int flags);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern uint64_t hakios_normal_nc2_lo, hakios_normal_nc2_hi;
extern struct vnode *rootvnode;
extern void zacpm_camera(uint32_t khz, uint32_t mif_khz);
extern void hakios_crumb(uint32_t place, uint32_t a, uint32_t b);
#define printf zcam_printf

/* ---- registers ----------------------------------------------------------------------------------------------------- */

#define PMU_PA                  0x15460000ULL
#define PMU_ISPFE_CONF          0x2480          /* <PD>_CONFIGURATION, STATUS at +4 */
#define PMU_CSI_ISO             0x3ebc          /* the receivers' isolation: bit 0 = 1 released */
#define SMC_PRIV_REG            0x82000504ULL
#define SMC_PREPARE_PD_ONOFF    0x82000410ULL
#define ISPFE_SMC_ID            0x1c010204ULL
#define CMU_ISPFE_PA            0x1c000000ULL
#define SYSREG_ISPFE_PA         0x1c020000ULL
#define CSIS_PA                 0x1c040000ULL   /* 12 links of 64 KB, then the PHYs at 0x1c101000 */
#define CSIS_SIZE               0xd0000
#define FE_PA                   0x1c300000ULL
#define FE_SIZE                 0x100000
#define CMU_TOP_PA              0x26040000ULL
#define CMU_TOP_ISPFE_MUX       0x10bc
#define CMU_TOP_ISPFE_DIV       0x18b4
#define MMU_CTRL_VM             0x8000
#define MMU_ALL_INV_VM          0x8010
#define MMU_FLPT_BASE_VM        0x8404
#define MMU_ATTRIBUTE_VM        0x8408
#define MMU_PMMU_INDICATOR      0x2ffc
#define MMU_STREAM_CFG(n)       (0x2000 + (n) * 0x10)

#define CAM_LOW                 0xa0000000ULL
#define CAM_LOW_SPAN            0x3400000ULL
#define OFF_TABLE               0x100000
#define OFF_LISTS               0x200000        /* +0x1000 list A, +0x4000 list B, +0x8000 the queue, +0x10000 the tables */
#define OFF_SCRATCH             0x400000
#define OFF_SIDE                0x800000
#define OFF_FRAME_A             0xa00000
#define OFF_FRAME_B             0x1e00000
#define FRAME_MAX               0x1400000
#define LIST_IOVA               0x0c000000u
#define FRAME_B_IOVA            0xea000000u
#define SURFACE_IOVA            0xd0000000u     /* surface N's frame at + N * SURFACE_SPAN */
#define SURFACE_SPAN            0x02000000u
#define OFF_L2                  0x140000        /* 1 KB for each MB of the surfaces' */
#define FD_SURFACES             4
#define FD_BUFS                 (2 + FD_SURFACES)
#define SCRATCH_IOVA            0xa2800000u     /* (where the lists' maker put every other output) */
#define QUEUE_OFF               0x8000u
#define QUEUE_BYTES             1000u
#define MARK                    0x5a5aa5a5u

static vm_offset_t pmu, cmu_fe, sysreg, csis, fe, cmu_top, mmu[3], s2mpu[3], low;
static vm_offset_t frames;                              /* the two frames once more, cacheable: what a read copies from */
static const uint64_t mmu_pa[3] = { 0x1c110000ULL, 0x1c150000ULL, 0x1c190000ULL };
static const uint64_t s2mpu_pa[3] = { 0x1c140000ULL, 0x1c180000ULL, 0x1c1c0000ULL };

static inline uint32_t
rd(vm_offset_t a)
{
	return *(volatile uint32_t *)a;
}

static inline void
wr(vm_offset_t a, uint32_t v)
{
	*(volatile uint32_t *)a = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint64_t
smc(uint64_t f, uint64_t a1, uint64_t a2, uint64_t a3)
{
	register uint64_t x0 __asm__("x0") = f, x1 __asm__("x1") = a1, x2 __asm__("x2") = a2, x3 __asm__("x3") = a3;

	__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3) : : "x4", "x5", "x6", "x7", "x8", "x9", "x10",
	    "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return x0;
}

static void
pause_us(uint32_t us)
{
	if (us >= 200) {
		delay_for_interval(us, NSEC_PER_USEC);
	} else if (us != 0) {
		delay(us);
	}
}

static uint64_t
ms_since(uint64_t t)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time() - t, &ns);
	return ns / NSEC_PER_MSEC;
}

/* ---- the file ------------------------------------------------------------------------------------------------------ */

struct ev { uint32_t kind, addr, val, us; };            /* us: the wait before it */
enum { CE_REG, CE_I2C8, CE_I2C16, CE_SET, CE_CLEAR, CE_SAY, CE_I2C_SAY, CE_BURST, CE_COMMIT, CE_NOTE };
struct tab { uint32_t word, off, len; };                /* a list's indirect load: its word, the table in the file's blob */

struct prog {
	uint32_t camera;                                /* zuma_camera.c's: 0 main, 1 front, 2 ultra-wide */
	uint32_t width, height, stride;
	uint32_t blocks, phy_reset, blk, pch, lmp, unit, two;   /* (two: the main camera's second block, 7) */
	uint32_t ev, n_ev, list, list_bytes, tab, n_tab, blob, blob_bytes;
	uint32_t bayer, black, line_ns, fll_min, fll_max, margin, gain_unity, gain_max, lines, gain, fll;
	uint32_t exposure;                              /* 0 Sony's registers, 1 Samsung's */
	uint32_t bus_khz, mif_khz;
	uint32_t post, n_post;                          /* events after a session, the camera still up (diagnosis) */
	uint32_t flags;                                 /* 1: the buffers filled first, and what was written counted */
	uint32_t close, n_close;                        /* the front end's closing, the sensor stopped */
	uint32_t turned;                                /* 1: the sensor's pictures are upside down for Darwin */
	uint32_t reserved[2];
};
struct file { uint32_t magic, n, at[16]; };
#define FILE_MAGIC 0x314d435au                          /* "ZCM1" */

static uint8_t *file_data;
static size_t file_size;

static bool
file_load(void)
{
	vfs_context_t ctx = vfs_context_current();
	vnode_t vn = NULLVP;
	struct vnode_attr va;
	const uint8_t *in;
	uint64_t n = 0;
	int left = 0;

	if (file_data != NULL) {
		kfree_data(file_data, file_size);
		file_data = NULL;
	}
	if (rootvnode != NULLVP && vnode_lookup("/private/var/root/cam.bin", 0, &vn, ctx) == 0) {
		VATTR_INIT(&va);
		VATTR_WANTED(&va, va_data_size);
		if (vnode_getattr(vn, &va, ctx) == 0 && va.va_data_size > sizeof(struct file) && va.va_data_size < 0x400000 &&
		    (file_data = kalloc_data(va.va_data_size, Z_WAITOK)) != NULL) {
			file_size = va.va_data_size;
			if (vn_rdwr(UIO_READ, vn, (caddr_t)file_data, (int)file_size, 0, UIO_SYSSPACE, 0, vfs_context_ucred(ctx), &left,
			    vfs_context_proc(ctx)) != 0 || left != 0) {
				kfree_data(file_data, file_size);
				file_data = NULL;
			}
		}
		vnode_put(vn);
	}
	if (file_data == NULL && (in = hakios_image_file("fw", "cam.bin", &n, NULL)) != NULL && n > sizeof(struct file) &&
	    (file_data = kalloc_data(n, Z_WAITOK)) != NULL) {
		file_size = n;
		memcpy(file_data, in, n);
	}
	if (file_data == NULL || ((const struct file *)file_data)->magic != FILE_MAGIC || ((const struct file *)file_data)->n > 16) {
		printf("zuma camera: no cam.bin (tools/cam/mkcam.py), or not one of ours\n");
		return false;
	}
	return true;
}

static bool
in_file(uint32_t off, uint64_t bytes)
{
	return (off & 3) == 0 && off <= file_size && bytes <= file_size - off;
}

static bool
file_has(unsigned i)
{
	const struct file *f = (const struct file *)file_data;

	return f != NULL && i < f->n && f->at[i] != 0;
}

static const struct prog *
file_prog(unsigned i)
{
	const struct file *f = (const struct file *)file_data;
	const struct prog *g;
	const struct tab *t;

	if (f == NULL || i >= f->n || f->at[i] == 0 || !in_file(f->at[i], sizeof(*g))) {
		return NULL;
	}
	g = (const struct prog *)(file_data + f->at[i]);
	if (g->camera > 2 || g->stride > 0x4000 || (uint64_t)g->stride * g->height > FRAME_MAX || g->n_ev > 65536 || g->n_tab > 32 ||
	    g->list_bytes > 0x3000 || g->blob_bytes > 0x20000 || g->blk > 0x4000 || g->pch > 0x4000 || g->lmp >= FE_SIZE || g->unit >= FE_SIZE ||
	    !in_file(g->ev, (uint64_t)g->n_ev * sizeof(struct ev)) || g->n_post > 4096 ||
	    !in_file(g->post, (uint64_t)g->n_post * sizeof(struct ev)) || g->n_close > 4096 ||
	    !in_file(g->close, (uint64_t)g->n_close * sizeof(struct ev)) || !in_file(g->list, g->list_bytes) ||
	    !in_file(g->tab, (uint64_t)g->n_tab * sizeof(struct tab)) || !in_file(g->blob, g->blob_bytes)) {
		printf("zuma camera: cam.bin: program %u is not sane\n", i);
		return NULL;
	}
	t = (const struct tab *)(file_data + g->tab);
	for (unsigned k = 0; k < g->n_tab; k++) {
		if ((t[k].word + 3) * 4ull > g->list_bytes || (t[k].off & 3) || (uint64_t)t[k].off + t[k].len > g->blob_bytes) {
			printf("zuma camera: cam.bin: program %u: table %u is not sane\n", i, k);
			return NULL;
		}
	}
	return g;
}

/* ---- power, clocks, memory ----------------------------------------------------------------------------------------- */

/* CMU_ISPFE's registers that power-off loses (pmucal's ispfe_save), kept before zuma_pd.c switches the domain off */
#define N_SAVED ((0x604 - 0x600) / 4 + 1 + 1 + 2 + (0x2154 - 0x2000) / 4 + 1 + (0x30d0 - 0x301c) / 4 + 1)
static uint32_t cmu_saved[N_SAVED];
static bool cmu_is_saved;

static uint32_t
cmu_off(unsigned i)
{
	static const uint16_t first[] = { 0x600, 0x604, 0x800, 0x1800, 0x1804 };

	if (i < 5) {
		return first[i];
	}
	i -= 5;
	if (i <= (0x2154 - 0x2000) / 4) {
		return 0x2000 + i * 4;
	}
	return 0x301c + (i - (0x2154 - 0x2000) / 4 - 1) * 4;
}

void
hakios_camera_cmu_save(vm_offset_t cmu)
{
	for (unsigned i = 0; i < N_SAVED; i++) {
		if (cmu_off(i) != 0x30c8) {             /* (not in Linux's list) */
			cmu_saved[i] = rd(cmu + cmu_off(i));
		}
	}
	cmu_is_saved = true;
}

static bool
fe_map(void)
{
	if (low != 0) {
		return true;
	}
	pmu = ml_io_map(PMU_PA, 0x4000);
	cmu_fe = ml_io_map(CMU_ISPFE_PA, 0x4000);
	sysreg = ml_io_map(SYSREG_ISPFE_PA, 0x1000);
	csis = ml_io_map(CSIS_PA, CSIS_SIZE);
	fe = ml_io_map(FE_PA, FE_SIZE);
	cmu_top = ml_io_map(CMU_TOP_PA, 0x8000);
	for (int i = 0; i < 3; i++) {
		mmu[i] = ml_io_map(mmu_pa[i], 0x10000);
		s2mpu[i] = ml_io_map(s2mpu_pa[i], 0x3000);
		if (!mmu[i] || !s2mpu[i]) {
			return false;
		}
	}
	if (!pmu || !cmu_fe || !sysreg || !csis || !fe || !cmu_top) {
		return false;
	}
	/* (normal non-cacheable, as the GPU's pool above it: pmap.c) */
	if (hakios_normal_nc2_lo == 0 || hakios_normal_nc2_lo < CAM_LOW + CAM_LOW_SPAN) {
		printf("zuma camera: the low memory pool is at %#llx: over the camera's\n", hakios_normal_nc2_lo);
		return false;
	}
	hakios_normal_nc2_lo = CAM_LOW;
	{
		vm_offset_t v = 0;

		if (kmem_alloc(kernel_map, &v, CAM_LOW_SPAN, KMA_VAONLY | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			return false;
		}
		pmap_map(v, (vm_offset_t)CAM_LOW, (vm_offset_t)(CAM_LOW + CAM_LOW_SPAN), VM_PROT_READ | VM_PROT_WRITE, VM_WIMG_WCOMB);
		if (kmem_alloc(kernel_map, &frames, CAM_LOW_SPAN - OFF_FRAME_A, KMA_VAONLY | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			return false;
		}
		pmap_map(frames, (vm_offset_t)(CAM_LOW + OFF_FRAME_A), (vm_offset_t)(CAM_LOW + CAM_LOW_SPAN), VM_PROT_READ, VM_WIMG_DEFAULT);
		low = v;
	}
	return true;
}

static bool
pd_set(bool on)
{
	for (int i = 0; on ? i < 1 : false; i++) {
		if (rd(pmu + PMU_ISPFE_CONF + 4) & 1u) {
			return true;
		}
	}
	if (!on) {
		if (!(rd(pmu + PMU_ISPFE_CONF + 4) & 1u)) {
			return true;
		}
		wr(cmu_fe + 0x800, rd(cmu_fe + 0x800) & ~(1u << 24));
		smc(SMC_PREPARE_PD_ONOFF, 0, ISPFE_SMC_ID, 2);
	}
	smc(SMC_PRIV_REG, PMU_PA + PMU_ISPFE_CONF, 1, (rd(pmu + PMU_ISPFE_CONF) & ~1u) | on);
	for (int i = 0; i < 1000 && (rd(pmu + PMU_ISPFE_CONF + 4) & 1u) != on; i++) {
		delay(10);
	}
	if ((rd(pmu + PMU_ISPFE_CONF + 4) & 1u) != on) {
		printf("zuma camera: the front end's power domain does not go %s\n", on ? "on" : "off");
		return false;
	}
	if (on) {
		smc(SMC_PREPARE_PD_ONOFF, 1, ISPFE_SMC_ID, 2);
		for (unsigned i = 0; cmu_is_saved && i < N_SAVED; i++) {
			if (cmu_off(i) != 0x30c8 && rd(cmu_fe + cmu_off(i)) != cmu_saved[i]) {
				wr(cmu_fe + cmu_off(i), cmu_saved[i]);
			}
		}
	}
	return true;
}

static void
fe_clock(bool fast)
{
	static uint32_t mux, div;

	if (fast) {
		mux = rd(cmu_top + CMU_TOP_ISPFE_MUX);
		div = rd(cmu_top + CMU_TOP_ISPFE_DIV);
		wr(cmu_top + CMU_TOP_ISPFE_DIV, (div & ~0x1fu) | 1u);
	} else {
		wr(cmu_top + CMU_TOP_ISPFE_MUX, (rd(cmu_top + CMU_TOP_ISPFE_MUX) & ~7u) | (mux & 7u));
	}
	for (int i = 0; i < 1000 && ((rd(cmu_top + CMU_TOP_ISPFE_DIV) | rd(cmu_top + CMU_TOP_ISPFE_MUX)) & (1u << 16)); i++) {
		delay(1);
	}
	if (fast) {
		wr(cmu_top + CMU_TOP_ISPFE_MUX, (mux & ~7u) | 4u);
	} else {
		wr(cmu_top + CMU_TOP_ISPFE_DIV, (rd(cmu_top + CMU_TOP_ISPFE_DIV) & ~0x1fu) | (div & 0x1fu));
	}
	for (int i = 0; i < 1000 && ((rd(cmu_top + CMU_TOP_ISPFE_DIV) | rd(cmu_top + CMU_TOP_ISPFE_MUX)) & (1u << 16)); i++) {
		delay(1);
	}
}

static void
fill(vm_offset_t va, uint32_t v, size_t len)
{
	for (size_t i = 0; i < len / 4; i++) {
		((volatile uint32_t *)va)[i] = v;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
copy(vm_offset_t dst, const void *src, size_t len)
{
	for (size_t i = 0; i < len / 4; i++) {
		((volatile uint32_t *)dst)[i] = ((const uint32_t *)src)[i];
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* the front end's SysMMUs (samsung,sysmmu-v9; the device tree's stream tables), one table of 1 MB sections for all three */
struct stream { uint32_t index, cfg, match, value, mask; };
static const struct stream s110_0[] = {
	{ 1, 0x106, 0x201, 0x20, 0x78 }, { 2, 0x1010106, 0x201, 0x28, 0x78 }, { 3, 0x2020106, 0x201, 0x30, 0x78 },
	{ 4, 0x3040106, 0x201, 0x40, 0x78 }, { 5, 0x4050106, 0x201, 0x48, 0x78 }, { 6, 0x5060106, 0x201, 0x50, 0x78 },
	{ 7, 0x9080106, 0x101, 0x40, 0x60 }, { 8, 0x8070106, 0x101, 0x20, 0x60 },
};
static const struct stream s110_1[] = {
	{ 1, 0x106, 0x201, 0x28, 0x78 }, { 2, 0x1010106, 0x201, 0x30, 0x78 }, { 3, 0x2020106, 0x201, 0x38, 0x78 },
	{ 4, 0x3040106, 0x201, 0x40, 0x78 }, { 5, 0x4050106, 0x201, 0x48, 0x78 }, { 6, 0x5060106, 0x201, 0x50, 0x78 },
};
static const struct stream s190_0[] = {
	{ 1, 0x106, 0x201, 0x60, 0x60 }, { 2, 0x106, 0x201, 0x60, 0x60 }, { 3, 0x3030106, 0x201, 0x0, 0x60 },
	{ 4, 0x1010106, 0x201, 0x20, 0x60 }, { 5, 0x2020106, 0x201, 0x60, 0x60 },
};
static const struct { uint8_t mmu, pmmu, n; uint32_t dflt; const struct stream *s; } pmmus[] = {
	{ 0, 0, 8, 0x6030106, s110_0 }, { 0, 1, 6, 0x7030106, s110_1 }, { 1, 0, 0, 0x106, NULL }, { 2, 0, 5, 0x106, s190_0 },
};

static void
sections(uint32_t iova, uint32_t off, unsigned mb, unsigned wrap)
{
	volatile uint32_t *t = (volatile uint32_t *)(low + OFF_TABLE);

	for (unsigned i = 0; i < mb; i++) {
		t[(iova >> 20) + i] = (uint32_t)((CAM_LOW + off + ((uint64_t)(wrap ? i % wrap : i) << 20)) >> 4) | 2u;
	}
}

static void
mmu_on(void)
{
	fill(low + OFF_TABLE, 0, 0x40000);
	sections(SCRATCH_IOVA, OFF_SCRATCH, 64, 4);
	sections((uint32_t)CAM_LOW + OFF_FRAME_A, OFF_FRAME_A, FRAME_MAX >> 20, 0);
	sections((uint32_t)CAM_LOW + OFF_SIDE, OFF_SIDE, 1, 0);
	sections(FRAME_B_IOVA, OFF_FRAME_B, FRAME_MAX >> 20, 0);
	sections(LIST_IOVA, OFF_LISTS, 1, 0);
	__asm__ volatile ("dsb sy" ::: "memory");
	for (unsigned k = 0; k < sizeof(pmmus) / sizeof(pmmus[0]); k++) {
		vm_offset_t r = mmu[pmmus[k].mmu];

		wr(r + MMU_PMMU_INDICATOR, pmmus[k].pmmu);
		(void)rd(r + MMU_PMMU_INDICATOR);
		wr(r + MMU_STREAM_CFG(0), pmmus[k].dflt & 0xffff017fu);
		for (unsigned e = 0; e < pmmus[k].n; e++) {
			const struct stream *s = &pmmus[k].s[e];

			wr(r + MMU_STREAM_CFG(s->index), s->cfg & 0xffff017fu);
			wr(r + MMU_STREAM_CFG(s->index) + 4, s->match & 0x301u);
			wr(r + MMU_STREAM_CFG(s->index) + 8, s->value);
			wr(r + MMU_STREAM_CFG(s->index) + 0xc, s->mask);
		}
	}
	for (unsigned m = 0; m < 3; m++) {
		wr(mmu[m] + MMU_FLPT_BASE_VM, (uint32_t)((CAM_LOW + OFF_TABLE) >> 12));
		wr(mmu[m] + MMU_ATTRIBUTE_VM, (rd(mmu[m] + MMU_ATTRIBUTE_VM) & ~0xf0000u & ~(0xfu << 7)) | 0x20000u | (1u << 11) | (0xfu << 7));
		wr(mmu[m] + MMU_CTRL_VM, rd(mmu[m] + MMU_CTRL_VM) | 1u);
		wr(mmu[m] + MMU_ALL_INV_VM, 1);
		wr(s2mpu[m] + 0x54, 0xff);              /* (the stage-2 units: their protection off, as Android's without pKVM) */
		wr(s2mpu[m] + 0x1000, 1);
	}
}

/* everything a camera needs up, but for the sensor's own registers */
static bool
session_up(const struct prog *g)
{
	if (!fe_map() || !pd_set(true)) {
		return false;
	}
	hakios_crumb(32, 10, 0);
	zacpm_camera(g->bus_khz ? g->bus_khz : 233000, g->mif_khz);
	fe_clock(true);
	mmu_on();
	if (!zcam_sensor_up(g->camera)) {
		fe_clock(false);
		zacpm_camera(0, 0);
		(void)pd_set(false);
		return false;
	}
	smc(SMC_PRIV_REG, PMU_PA + PMU_CSI_ISO, 1, rd(pmu + PMU_CSI_ISO) | 1u);
	return true;
}

static void
session_down(const struct prog *g)
{
	zcam_sensor_down(g->camera);
	wr(fe + 0x90000 + g->pch, 0);
	wr(sysreg + 0x500, 0);
	smc(SMC_PRIV_REG, PMU_PA + PMU_CSI_ISO, 1, rd(pmu + PMU_CSI_ISO) & ~1u);
	for (unsigned m = 0; m < 3; m++) {
		wr(mmu[m] + MMU_CTRL_VM, rd(mmu[m] + MMU_CTRL_VM) & ~1u);
	}
	hakios_crumb(32, 8, 0);
	fe_clock(false);
	(void)pd_set(false);
	zacpm_camera(0, 0);
	hakios_crumb(32, 9, 0);
}

static vm_offset_t
reg_va(uint32_t pa)
{
	if (pa & 3) {
		return 0;
	}
	if (pa >= FE_PA && pa < FE_PA + FE_SIZE) {
		return fe + (pa - FE_PA);
	}
	if (pa >= CSIS_PA && pa < CSIS_PA + CSIS_SIZE) {
		return csis + (pa - CSIS_PA);
	}
	if (pa >= SYSREG_ISPFE_PA && pa < SYSREG_ISPFE_PA + 0x1000) {
		return sysreg + (pa - SYSREG_ISPFE_PA);
	}
	return 0;
}

/* N events; false: a write the sensor did not take, or a commit that never came */
static bool
events(const struct prog *g, uint32_t at, uint32_t n)
{
	const struct ev *e = (const struct ev *)(file_data + at);

	for (unsigned i = 0; i < n; i++, e++) {
		vm_offset_t va = reg_va(e->addr);
		uint8_t b[2] = { (uint8_t)(e->val >> 8), (uint8_t)e->val };
		bool ok = true;

		pause_us(e->us);
		switch (e->kind) {
		case CE_REG:
			if ((ok = va != 0)) {
				wr(va, e->val);
			}
			break;
		case CE_SET:
		case CE_CLEAR:
			if ((ok = va != 0)) {
				wr(va, e->kind == CE_SET ? rd(va) | e->val : rd(va) & ~e->val);
			}
			break;
		case CE_SAY:
			if ((ok = va != 0)) {
				printf("%x=%x ", e->addr, rd(va));
			}
			break;
		case CE_NOTE:
			printf("\n#%x ", e->val);
			break;
		case CE_I2C8:
			ok = zcam_i2c_write(g->camera, (uint16_t)e->addr, &b[1], 1);
			break;
		case CE_I2C16:
			ok = zcam_i2c_write(g->camera, (uint16_t)e->addr, b, 2);
			break;
		case CE_BURST:                          /* val: offset in the file, the upper 12 bits of addr: bytes */
			ok = in_file(e->val & ~3u, (e->addr >> 16) + 4) &&
			     zcam_i2c_write(g->camera, (uint16_t)e->addr, file_data + e->val, e->addr >> 16);
			break;
		case CE_I2C_SAY:
			ok = zcam_i2c_read(g->camera, (uint16_t)e->addr, b, 2);
			printf("[%x]=%02x%02x ", e->addr, b[0], b[1]);
			break;
		case CE_COMMIT:
			ok = false;
			for (int w = 0; w < 200 && !ok; w++) {
				ok = (rd(fe + 0x20424 + g->blk) & 8u) && (!g->two || (rd(fe + 0x22024) & 8u));
				if (!ok) {
					pause_us(1000);
				}
			}
			break;
		default:
			ok = false;
		}
		if (!ok) {
			printf("zuma camera: event %u of %u (kind %u, %#x, %#x) failed\n", i, n, e->kind, e->addr, e->val);
			return false;
		}
	}
	return true;
}

/* kern.hakios.cam=0x100+N: program N's events alone, nothing served (what they say: kern.hakios.cam_say) */
int
zcam_fe_test(unsigned n)
{
	const struct prog *g;
	bool ok;

	if (!file_load() || (g = file_prog(n)) == NULL) {
		return ENOENT;
	}
	if (!session_up(g)) {
		return EIO;
	}
	ok = events(g, g->ev, g->n_ev);
	printf("\nzuma camera: program %u: %s\n", n, ok ? "done" : "FAILED");
	session_down(g);
	return ok ? 0 : EIO;
}

/* ---- a session ----------------------------------------------------------------------------------------------------- */

static LCK_GRP_DECLARE(fd_grp, "zuma-camera-fe");
static LCK_MTX_DECLARE(fd_lock, &fd_grp);
static bool fd_is_open, fd_wanted, fd_streaming, fd_fault;
static unsigned fd_readers;
static uint64_t fd_seq, fd_given, fd_last_read;
static struct { vm_offset_t va; uint64_t seq, time; uint32_t lines, gain, fll; } fd_buf[FD_BUFS];         /* 0, 1: the low memory's; 2-: the surfaces */
static struct { bool pending; uint32_t lines, gain, fll; } fd_ask;
/*
 * The lens motor (AK7377 kind): register 2 0 = driving, 0x40 = standby; registers 0 and 1 the place, 12 bits from the top.
 * To the Darwin side 0 to 1023 (HAKIOS_CAMERA_FOCUS). The session's thread alone talks to it.
 */
#define LENS_START 200
static uint32_t fd_lens = HAKIOS_CAMERA_NO_FOCUS, fd_lens_ask;  /* where it is; where it is wanted */
static uint32_t fd_lines, fd_gain, fd_fll, fd_sensor = 1, fd_now;       /* fd_sensor: asked for; fd_now: streaming */
static struct prog fd_g;                                /* the streaming one's (a copy: the file may be read anew) */

static bool
lens_to(const struct prog *g, uint32_t at)
{
	const uint8_t b[2] = { (uint8_t)(at >> 2), (uint8_t)(at << 6) };

	return zcam_lens_write(g->camera, 0, b, 2);
}

static void
lens_up(const struct prog *g)
{
	uint8_t drive = 0, r[4] = { 0 }, now[2] = { 0 };
	bool ok;

	fd_lens = HAKIOS_CAMERA_NO_FOCUS;
	if (g->camera == 1) {
		return;
	}
	ok = zcam_lens_read(g->camera, 0, r, 4) && zcam_lens_write(g->camera, 2, &drive, 1);
	pause_us(3000);
	ok = ok && lens_to(g, LENS_START);
	pause_us(10000);
	(void)zcam_lens_read(g->camera, 0x84, now, 2);
	printf("zuma camera: lens motor %s (%02x %02x %02x %02x; at %02x%02x)\n", ok ? "drives" : "does not answer", r[0], r[1], r[2], r[3],
	    now[0], now[1]);
	if (ok) {
		fd_lens = fd_lens_ask = LENS_START;
	}
}

static void
lens_down(const struct prog *g)
{
	uint8_t standby = 0x40;

	if (fd_lens != HAKIOS_CAMERA_NO_FOCUS) {
		(void)zcam_lens_write(g->camera, 2, &standby, 1);
		fd_lens = HAKIOS_CAMERA_NO_FOCUS;
	}
}

/* lines, gain (in gain_unity's) and frame length to the sensor, from its next frame */
static void
exposure(const struct prog *g, uint32_t lines, uint32_t gain, uint32_t fll)
{
	uint8_t b[2], one = 1, zero = 0;
	uint32_t reg;

	gain = MIN(MAX(gain, g->gain_unity), g->gain_max);
	lines = MIN(MAX(lines, 8), g->fll_max - g->margin);
	fll = MIN(MAX(MAX(fll, g->fll_min), lines + g->margin), g->fll_max);
	reg = g->exposure == 0 ? 1024 - 1024 * g->gain_unity / gain : gain * 32 / g->gain_unity;
	if (g->exposure == 0) {
		zcam_i2c_write(g->camera, 0x0104, &one, 1);
	}
	b[0] = (uint8_t)(fll >> 8); b[1] = (uint8_t)fll;
	zcam_i2c_write(g->camera, 0x0340, b, 2);
	b[0] = (uint8_t)(lines >> 8); b[1] = (uint8_t)lines;
	zcam_i2c_write(g->camera, 0x0202, b, 2);
	b[0] = (uint8_t)(reg >> 8); b[1] = (uint8_t)reg;
	zcam_i2c_write(g->camera, 0x0204, b, 2);
	if (g->exposure == 0) {
		zcam_i2c_write(g->camera, 0x0104, &zero, 1);
	}
	fd_lines = lines;
	fd_gain = gain;
	fd_fll = fll;
}

/* list number N of the ring (A and B by turns), its frame to surface buffer TO (below 2: the low memory's), and the pointer past it */
static void
queue(const struct prog *g, unsigned n, int to)
{
	uint32_t entry[4] = { 0xc003, LIST_IOVA + ((n & 1) ? 0x4000 : 0x1000), 0, g->list_bytes }, at = (n * 16u) % QUEUE_BYTES;
	volatile uint32_t *ring = (volatile uint32_t *)(low + OFF_LISTS + QUEUE_OFF);
	volatile uint32_t *list = (volatile uint32_t *)(low + OFF_LISTS + ((n & 1) ? 0x4000 : 0x1000));

	list[12] = to >= 2 ? SURFACE_IOVA + (uint32_t)(to - 2) * SURFACE_SPAN : (n & 1) ? FRAME_B_IOVA : (uint32_t)CAM_LOW + OFF_FRAME_A;
	for (unsigned i = 0; i < 4; i++) {
		ring[((at + i * 4) % QUEUE_BYTES) / 4] = entry[i];
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	wr(fe + 0x90010 + g->pch, ((n + 1) * 16u) % QUEUE_BYTES);
}

static bool
lists(const struct prog *g)
{
	const struct tab *t = (const struct tab *)(file_data + g->tab);
	volatile uint32_t *a = (volatile uint32_t *)(low + OFF_LISTS + 0x1000), *b = (volatile uint32_t *)(low + OFF_LISTS + 0x4000);
	volatile uint32_t *q = (volatile uint32_t *)(low + OFF_LISTS + QUEUE_OFF);

	fill(low + OFF_LISTS, 0, 0x100000);
	fill(low + OFF_SCRATCH, 0, 0x400000);
	fill(low + OFF_SIDE, 0, 0x100000);
	copy((vm_offset_t)a, file_data + g->list, g->list_bytes);
	copy(low + OFF_LISTS + 0x10000, file_data + g->blob, g->blob_bytes);
	for (unsigned i = 0; i < g->n_tab; i++) {
		a[t[i].word + 1] = LIST_IOVA + 0x10000 + t[i].off;
		a[t[i].word + 2] = 0;
	}
	if (a[11] != 0x205c0 + g->blk) {
		printf("zuma camera: the list's frame address is not where it was (%#x)\n", a[11]);
		return false;
	}
	a[12] = (uint32_t)CAM_LOW + OFF_FRAME_A;
	for (unsigned i = 0; i < g->list_bytes / 4; i++) {
		b[i] = a[i];
	}
	b[12] = FRAME_B_IOVA;
	for (unsigned e = 0; e < 2; e++) {
		q[e * 4] = 0xc003;
		q[e * 4 + 1] = LIST_IOVA + ((e & 1) ? 0x4000 : 0x1000);
		q[e * 4 + 2] = 0;
		q[e * 4 + 3] = g->list_bytes;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	return true;
}

/* ---- the frames in a program's surfaces ---------------------------------------------------------------------------- */

static struct hakios_surface fd_surface[FD_SURFACES];
static uint32_t fd_surface_ask[FD_SURFACES];
static bool fd_surfaces_asked, fd_surfaces_on;
static uint32_t fd_opens;                               /* a session is one opener's: its surfaces are */
static int fd_held = -1;                                /* the buffer the program reads now: until its next read */

/* a line of a buffer's, for the processor to see what the DMA wrote, or the DMA's memory to have what this wrote */
static void
line_out(int x, size_t at)
{
	if (x >= 2) {
		__asm__ volatile ("dc civac, %0; dsb sy" :: "r" ((fd_buf[x].va + at) & ~63ul) : "memory");
	}
}

static void
surfaces_drop(void)
{
	fd_surfaces_on = false;
	for (int i = 0; i < FD_SURFACES; i++) {
		MiniIOSurfaceMemoryDrop(&fd_surface[i]);
	}
}

/* the surfaces asked for, held and in the SysMMU's table (while no frame goes to any of them) */
static void
surfaces_up(const struct prog *g)
{
	const uint32_t bytes = g->stride * g->height;
	volatile uint32_t *l1 = (volatile uint32_t *)(low + OFF_TABLE), *l2 = (volatile uint32_t *)(low + OFF_L2);

	fd_surfaces_asked = false;
	surfaces_drop();
	for (int i = 0; i < FD_SURFACES; i++) {
		struct hakios_surface *f = &fd_surface[i];

		if (!MiniIOSurfaceMemoryCopy(fd_surface_ask[i], f) || f->read_only || (f->address & PAGE_MASK) != 0 ||
		    f->size < HAKIOS_CAMERA_SURFACE_HEADER + bytes) {
			printf("zuma camera: surface %u is not one for a frame\n", fd_surface_ask[i]);
			surfaces_drop();
			return;
		}
		fd_buf[2 + i].va = f->address + HAKIOS_CAMERA_SURFACE_HEADER;
		fd_buf[2 + i].seq = 0;
		for (uint32_t at = 0; at < round_page_32(bytes); at += 0x1000) {
			const uint64_t pa = kvtophys(fd_buf[2 + i].va + (at & ~(uint32_t)PAGE_MASK)) + (at & PAGE_MASK);
			const uint32_t mb = (uint32_t)i * (SURFACE_SPAN >> 20) + (at >> 20);

			l2[mb * 256 + ((at >> 12) & 0xff)] = (uint32_t)(pa >> 4) | 0xeu;
			l1[(SURFACE_IOVA >> 20) + mb] = (uint32_t)((CAM_LOW + OFF_L2 + mb * 1024) >> 4) | 1u;
		}
		for (vm_offset_t l = fd_buf[2 + i].va; l < fd_buf[2 + i].va + bytes; l += 64) {
			__asm__ volatile ("dc civac, %0" :: "r" (l));
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	for (unsigned m = 0; m < 3; m++) {
		wr(mmu[m] + MMU_ALL_INV_VM, 1);
	}
	fd_surfaces_on = true;
}

static uint32_t st_copies, st_copy_us, st_clean_us;
static uint32_t st_starts, st_ends, st_errors, st_first_error;

static bool
session(void)
{
	const struct prog *from;
	struct prog *g = &fd_g;
	unsigned queued = 1;
	int newest = -1;
	bool marked[FD_BUFS] = { false }, ok = false;
	const uint32_t opens = fd_opens;
	int next = -1;                          /* the surface the queued list goes to */
	uint64_t last_end, t0;
	size_t mark;
	static struct { uint32_t us, st, er, q; } trace[24];
	uint64_t began = 0, longest_wait = 0;   /* the last frame's start; the shortest time seen from a start to its end */
	unsigned n_trace = 0;

	if (!file_load()) {
		fd_now = fd_sensor;
		return false;
	}
	if (!file_has(fd_sensor - 1)) {
		fd_sensor = 3;                  /* (no program for the main camera yet) */
	}
	fd_now = fd_sensor;
	if ((from = file_prog(fd_now - 1)) == NULL || from->list_bytes == 0) {
		return false;
	}
	*g = *from;
	mark = (size_t)g->stride * (g->height - 1);
	if (!session_up(g)) {
		return false;
	}
	fd_buf[0].va = low + OFF_FRAME_A;
	fd_buf[1].va = low + OFF_FRAME_B;
	st_copies = st_copy_us = st_clean_us = 0;
	st_starts = st_ends = st_errors = st_first_error = 0;
	if (g->flags & 1) {
		fill(fd_buf[0].va, MARK, FRAME_MAX);
		fill(fd_buf[1].va, MARK, FRAME_MAX);
	}
	t0 = mach_absolute_time();
	if (!lists(g) || !events(g, g->ev, g->n_ev)) {
		goto out;
	}
	printf("zuma camera: sensor %u set up in %u ms\n", fd_now, (unsigned)ms_since(t0));
	zcam_i2c_say();
	lens_up(g);
	fd_lines = g->lines;
	fd_gain = g->gain;
	fd_fll = g->fll;
	lck_mtx_lock(&fd_lock);
	fd_streaming = true;
	fd_wanted = false;
	for (int x = 0; x < FD_BUFS; x++) {
		fd_buf[x].seq = 0;
	}
	fd_held = -1;
	fd_last_read = last_end = mach_absolute_time();
	lck_mtx_unlock(&fd_lock);
	ok = true;
	t0 = last_end;
	while (fd_is_open && opens == fd_opens && fd_now == fd_sensor && ms_since(fd_last_read) < 3000) {
		hakios_crumb(32, 1, st_ends);
		uint32_t st = rd(fe + 0x20424 + g->blk), er = rd(fe + 0x20438 + g->blk);

		hakios_crumb(32, 2, st);
		if (st == 0) {
			if (ms_since(last_end) > 2000) {
				printf("zuma camera: no frame has ended for 2 s\n");
				ok = st_ends != 0;
				break;
			}
			/*
			 * Between a frame's start and its end nothing comes: asleep until 3 ms before the end as measured.
			 * Then every 250 us (the next list must be queued before the frame's first lines are through). Asking
			 * every 60 us all along cost a third of a core.
			 */
			uint64_t ran = 0;

			if (began != 0 && longest_wait != 0) {
				absolutetime_to_nanoseconds(mach_absolute_time() - began, &ran);
			}
			if (ran != 0 && ran + 3000000 < longest_wait) {
				delay((int)((longest_wait - 3000000 - ran) / 1000));
			} else {
				delay(st_starts < 4 ? 60 : 250);
			}
			continue;
		}
		if (n_trace < 24) {
			uint64_t ns;

			absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
			trace[n_trace].us = (uint32_t)(ns / 1000);
			trace[n_trace].st = st;
			trace[n_trace].er = er;
			trace[n_trace++].q = rd(fe + 0x90010 + g->pch) << 16 | rd(fe + 0x90014 + g->pch);
		}
		if ((st & 0x12u) == 0x12u) {            /* a frame's end: the buffer whose mark is gone */
			int done = -1;

			for (int x = 0; x < FD_BUFS; x++) {
				if (marked[x]) {
					line_out(x, mark);
					if (*(const volatile uint32_t *)(fd_buf[x].va + mark) != MARK) {
						done = x;
						marked[x] = false;
					}
				}
			}
			if (!fd_surfaces_on) {
				done = done < 0 ? newest : done;
				marked[0] = marked[1] = false;
			}
			if (fd_surfaces_asked) {
				lck_mtx_lock(&fd_lock);
				fd_held = -1;
				for (int x = 2; x < FD_BUFS; x++) {
					marked[x] = false;
				}
				next = -1;
				if (!fd_surfaces_on) {          /* (never while lists may still go to the old ones: once a session) */
					surfaces_up(g);
				}
				fd_surfaces_asked = false;
				lck_mtx_unlock(&fd_lock);
			}
			st_ends++;
			last_end = mach_absolute_time();
			if (began != 0) {
				uint64_t took;

				absolutetime_to_nanoseconds(last_end - began, &took);
				longest_wait = longest_wait == 0 || took < longest_wait ? took : longest_wait;
				began = 0;
			}
			if (g->two) {
				wr(fe + 0x500e8, 0x13);
				wr(fe + 0x50148, 0x1a);
			} else {
				wr(fe + g->lmp, 3);
			}
			wr(fe + g->unit, 4);
			hakios_crumb(32, 3, st_ends);
			if (done >= 0) {
				lck_mtx_lock(&fd_lock);
				fd_buf[done].seq = ++fd_seq;
				fd_buf[done].time = last_end;
				fd_buf[done].lines = fd_lines;
				fd_buf[done].gain = fd_gain;
				fd_buf[done].fll = fd_fll;
				newest = done;
				lck_mtx_unlock(&fd_lock);
				wakeup(&fd_seq);
			}
			if (fd_lens != HAKIOS_CAMERA_NO_FOCUS && fd_lens_ask != fd_lens) {
				const uint32_t to = fd_lens_ask;

				if (lens_to(g, to)) {
					fd_lens = to;
				}
			}
			if (fd_ask.pending) {
				fd_ask.pending = false;
				hakios_crumb(32, 4, fd_ask.lines);
				exposure(g, fd_ask.lines, fd_ask.gain, fd_ask.fll);
			}
			hakios_crumb(32, 5, st_ends);
		}
		if (st & 1u) {                          /* a frame's start: the buffer it may go to marked, the next list queued */
			st_starts++;
			began = mach_absolute_time();
			for (int x = 0; x < 2 && (!fd_surfaces_on || next < 0); x++) {
				if (x != newest) {
					*(volatile uint32_t *)(fd_buf[x].va + mark) = MARK;
					marked[x] = true;
				}
			}
			if (fd_surfaces_on) {
				const int now = next;

				/* the next frame's: not the one that starts now, the last one whole, or the one being read */
				lck_mtx_lock(&fd_lock);
				next = -1;
				for (int x = 2; x < FD_BUFS; x++) {
					if (x != now && x != newest && x != fd_held && (next < 0 || !marked[x])) {
						next = x;
					}
				}
				fd_buf[next].seq = 0;
				lck_mtx_unlock(&fd_lock);
				*(volatile uint32_t *)(fd_buf[next].va + mark) = MARK;
				line_out(next, mark);
				marked[next] = true;
			}
			queue(g, queued++, next);
			if (er & 0x10u) {               /* (it started without a list: one more. Never two for a frame: error 0x200a) */
				queue(g, queued++, next);
			}
		}
		if (er != 0) {
			st_errors++;
			st_first_error = st_first_error ? st_first_error : er;
		}
		wr(fe + 0x2008c, g->blocks);
		wr(fe + 0x20404 + g->blk, 0);
		wr(fe + 0x20424 + g->blk, st);
		wr(fe + 0x20438 + g->blk, er);
		wr(fe + 0x2044c + g->blk, 0);
		if (g->two) {
			uint32_t st7 = rd(fe + 0x22024), er7 = rd(fe + 0x22038);

			if ((er | er7) & 0x10u) {
				wr(fe + 0x37300, 0x40);
				wr(fe + 0x3b300, 0x1);
			}
			wr(fe + 0x22004, 0);
			wr(fe + 0x22024, st7);
			wr(fe + 0x22038, er7);
			wr(fe + 0x2204c, 0);
		}
		wr(fe + 0x20110, 0);
		hakios_crumb(32, 6, st);
	}
	hakios_crumb(32, 7, st_ends);
	lck_mtx_lock(&fd_lock);
	fd_streaming = false;
	while (fd_readers != 0) {
		(void)msleep(&fd_readers, &fd_lock, PZERO, "zuma-camera-drain", NULL);
	}
	for (int x = 0; x < FD_BUFS; x++) {
		fd_buf[x].seq = 0;
	}
	lck_mtx_unlock(&fd_lock);
out:
	printf("zuma camera: sensor %u: %u frames started, %u ended, %u errors (the first %#x)%s\n", fd_now, st_starts, st_ends, st_errors,
	    st_first_error, ok ? "" : ": FAILED");
	if (st_copies != 0) {
		printf("zuma camera: %u frames read: %u us each to clean, %u to copy\n", st_copies, st_clean_us / st_copies, st_copy_us / st_copies);
	}
	for (unsigned m = 0; m < 3 && !ok; m++) {
		printf("zuma camera: SysMMU %u: fault %#x at %#x; S2MPU fault %#x\n", m, rd(mmu[m] + 0x8060), rd(mmu[m] + 0x8070),
		    rd(s2mpu[m] + 0x2000));
	}
	for (unsigned i = 0; i < n_trace; i++) {
		printf("%s%u:%x/%x/%x", i ? " " : "trace: ", trace[i].us, trace[i].st, trace[i].er, trace[i].q);
	}
	printf("\n");
	(void)events(g, g->post, g->n_post);
	for (int x = 0; x < 2 && (g->flags & 1); x++) {
		uint32_t n = 0, last = 0;

		for (uint32_t i = 0; i < g->stride * g->height / 4; i++) {
			if (((const volatile uint32_t *)fd_buf[x].va)[i] != MARK) {
				n++;
				last = i;
			}
		}
		printf("\nzuma camera: buffer %d: %u of %u words written, the last in line %u\n", x, n, g->stride * g->height / 4, last * 4 / g->stride);
	}
	{
		const uint8_t stop[2] = { 0, 0 };

		zcam_i2c_write(g->camera, 0x0100, stop, g->exposure ? 2 : 1);
	}
	lens_down(g);
	pause_us(40000);
	(void)events(g, g->close, g->n_close);
	session_down(g);
	lck_mtx_lock(&fd_lock);
	surfaces_drop();                        /* (the DMA is off) */
	lck_mtx_unlock(&fd_lock);
	return ok;
}

static void
fd_thread(__unused void *arg, __unused wait_result_t w)
{
	unsigned failed = 0;

	for (;;) {
		bool ok;

		lck_mtx_lock(&fd_lock);
		while (!fd_wanted) {
			(void)msleep(&fd_wanted, &fd_lock, PZERO, "zuma-camera-idle", NULL);
		}
		lck_mtx_unlock(&fd_lock);
		zcam_lock();
		ok = session();
		zcam_unlock();
		failed = ok ? 0 : failed + 1;
		if (failed != 0) {
			lck_mtx_lock(&fd_lock);
			fd_fault = true;                /* (until the device is opened again) */
			fd_wanted = false;
			lck_mtx_unlock(&fd_lock);
			wakeup(&fd_seq);
		}
	}
}

/* ---- /dev/hakios-camera --------------------------------------------------------------------------------------------- */

static int
fd_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(&fd_lock);
	fd_is_open = true;
	fd_opens++;
	fd_surfaces_asked = false;
	fd_fault = false;
	fd_last_read = mach_absolute_time();
	lck_mtx_unlock(&fd_lock);
	return 0;
}

static int
fd_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	fd_is_open = false;
	fd_wanted = false;
	return 0;
}

static int
fd_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	struct hakios_camera_frame f;
	uint64_t since = mach_absolute_time(), bytes;
	vm_offset_t at;
	int b, error = 0;

	lck_mtx_lock(&fd_lock);
	for (;;) {
		struct timespec ts = { 0, 100 * NSEC_PER_MSEC };

		fd_last_read = mach_absolute_time();
		fd_held = -1;
		if (fd_fault) {
			lck_mtx_unlock(&fd_lock);
			return EIO;
		}
		if (!fd_streaming && !fd_wanted) {
			fd_wanted = true;
			wakeup(&fd_wanted);
		}
		b = -1;
		for (int i = 0; i < FD_BUFS && fd_streaming; i++) {
			if (fd_buf[i].seq > fd_given && (b < 0 || fd_buf[i].seq > fd_buf[b].seq)) {
				b = i;
			}
		}
		if (b >= 0) {
			break;
		}
		if (ms_since(since) > 8000) {
			lck_mtx_unlock(&fd_lock);
			return EAGAIN;
		}
		error = msleep(&fd_seq, &fd_lock, PZERO | PCATCH, "zuma-camera", &ts);
		if (error != 0 && error != EWOULDBLOCK) {
			lck_mtx_unlock(&fd_lock);
			return error;
		}
	}
	fd_readers++;
	fd_given = fd_buf[b].seq;
	fd_held = b;
	at = fd_buf[b].va;
	bytes = (uint64_t)fd_g.stride * fd_g.height;
	bzero(&f, sizeof(f));
	memcpy(f.magic, HAKIOS_CAMERA_MAGIC, 8);
	f.header_bytes = sizeof(f);
	f.width = fd_g.width;
	f.height = fd_g.height;
	f.stride = fd_g.stride;
	f.format = 1;
	f.bayer = fd_g.bayer;
	f.black = fd_g.black;
	f.sequence = fd_buf[b].seq;
	f.time = fd_buf[b].time;
	f.exposure_lines = fd_buf[b].lines;
	f.line_ns = fd_g.line_ns;
	f.gain = fd_buf[b].gain;
	f.gain_unity = fd_g.gain_unity;
	f.gain_max = fd_g.gain_max;
	f.frame_lines = fd_buf[b].fll;
	f.frame_lines_min = fd_g.fll_min;
	f.frame_lines_max = fd_g.fll_max;
	f.margin = fd_g.margin;
	f.sensor = fd_now;
	f.surface = b >= 2 ? (uint32_t)b - 1 : 0;
	f.focus = fd_lens;
	strlcpy(f.chip, fd_now == 1 ? "BOITATA" : fd_now == 2 ? "DOKKAEBI" : "SANDWORM", sizeof(f.chip));
	f.upside_down = (fd_g.turned & 1) != 0;
	f.darwin_back = file_has(0) ? 1 : 3;            /* (the ultra-wide until there is a program for the main camera) */
	f.darwin_front = file_has(1) ? 2 : HAKIOS_CAMERA_NONE;
	lck_mtx_unlock(&fd_lock);
	error = uiomove((caddr_t)&f, (int)MIN(sizeof(f), (size_t)uio_resid(uio)), uio);
	if (error == 0 && b >= 2) {
		const uint64_t t = mach_absolute_time();
		uint64_t ns;

		for (vm_offset_t l = at; l < at + bytes; l += 64) {     /* (the DMA went past the caches) */
			__asm__ volatile ("dc civac, %0" :: "r" (l));
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		absolutetime_to_nanoseconds(mach_absolute_time() - t, &ns);
		st_clean_us += (uint32_t)(ns / 1000);
		st_copies++;
	} else if (error == 0 && uio_resid(uio) > 0) {
		const uint64_t t = mach_absolute_time();
		uint64_t ns, t1;

		bytes = MIN(bytes, (uint64_t)uio_resid(uio));
		at = frames + (at - (low + OFF_FRAME_A));
		for (vm_offset_t l = at & ~63ul; l < at + bytes; l += 64) {     /* (the DMA went past the caches; no line of these is ever dirty) */
			__asm__ volatile ("dc civac, %0" :: "r" (l));
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		t1 = mach_absolute_time();
		error = uiomove((caddr_t)at, (int)bytes, uio);
		absolutetime_to_nanoseconds(t1 - t, &ns);
		st_clean_us += (uint32_t)(ns / 1000);
		absolutetime_to_nanoseconds(mach_absolute_time() - t1, &ns);
		st_copy_us += (uint32_t)(ns / 1000);
		st_copies++;
	}
	lck_mtx_lock(&fd_lock);
	fd_last_read = mach_absolute_time();
	fd_readers--;
	lck_mtx_unlock(&fd_lock);
	wakeup(&fd_readers);
	return error;
}

static int
fd_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	struct hakios_camera_command c;

	if (uio_resid(uio) < (user_ssize_t)sizeof(c) || uiomove((caddr_t)&c, sizeof(c), uio) != 0) {
		return EINVAL;
	}
	switch (c.command) {
	case HAKIOS_CAMERA_EXPOSURE:
		lck_mtx_lock(&fd_lock);
		fd_ask.lines = c.a;
		fd_ask.gain = c.b;
		fd_ask.fll = c.c;
		fd_ask.pending = true;
		lck_mtx_unlock(&fd_lock);
		return 0;
	case HAKIOS_CAMERA_SENSOR:
		if (c.a < 1 || c.a > 3) {
			return EINVAL;
		}
		fd_sensor = c.a;
		return 0;
	case HAKIOS_CAMERA_SURFACES:
		lck_mtx_lock(&fd_lock);
		if (!fd_surfaces_on) {
			fd_surface_ask[0] = c.a;
			fd_surface_ask[1] = c.b;
			fd_surface_ask[2] = c.c;
			fd_surface_ask[3] = c.d;
			fd_surfaces_asked = true;
		}
		lck_mtx_unlock(&fd_lock);
		return 0;
	case HAKIOS_CAMERA_FOCUS:
		fd_lens_ask = MIN(c.a, 1023);
		return 0;
	}
	return c.command == HAKIOS_CAMERA_KEEP ? ENOSPC : EINVAL;
}

static const struct cdevsw fd_cdevsw = {
	.d_open = fd_open, .d_close = fd_close, .d_read = fd_read, .d_write = fd_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/* boot-arg zcam=1: the node, there before the capture daemon looks for a camera */
void
zcam_fe_init(void)
{
	uint32_t on = 0;
	thread_t th;
	int major;

	if (!PE_parse_boot_argn("zcam", &on, sizeof(on)) || on == 0) {
		return;
	}
	major = cdevsw_add(-1, &fd_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-camera") == NULL) {
		(printf)("zuma camera: no /dev/hakios-camera\n");
		return;
	}
	if (kernel_thread_start(fd_thread, NULL, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "zuma-camera");
		thread_deallocate(th);
	}
}

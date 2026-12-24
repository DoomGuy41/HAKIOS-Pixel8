/*
 * zuma_gpu.c: the Pixel 8's GPU (Mali-G715, arch 11, CSF; board shiba), step 1: bring-up and one command stream.
 *
 * Every step is the one proven on this phone by WinOnP8's Windows driver (win/gpu/gpu_hw.c, the probe p8gpup.c phase 8):
 *   - PLL_G3D / PLL_G3D_L2 CON1 = 0x38000003 (embedded_g3d_on; ABL leaves 0x10000001 and the PLL never locks);
 *   - the GPU's S2MPU (0x1EE70000, v9) opened read/write for every writable GB, as pKVM does;
 *   - kbase's GPU init (soft reset, coherency, AS hash, L2 config, L2 power-on), from its register history here;
 *   - the CSF firmware (mali_csffw.bin, panthor_fw.c format) in AS 0, MCU boot, global interface;
 *   - one command stream (CSG 0 / CS 0 in AS 1) that stores two words: "zgpu: command stream ran".
 *
 * Memory: the loader's lowdma= region (128 MB below 4 GB, kept by UEFI for 32-bit devices; on shiba nothing else
 * takes it: the sound and the Qualcomm Wi-Fi are off). Mapped Normal non-cacheable (pmap's second hakios range), as
 * the Windows driver maps its memory, so the GPU and this processor need no cache maintenance between them.
 *
 * Firmware: fw/mali_csffw.bin of the small image (the phone's /vendor/firmware/mali_csffw-r54p3.bin; never in git).
 *
 * Boot-args: zgpu=1 runs it (default off), zgpu_keep=1 leaves the MCU running after the test (else halted).
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <machine/machine_routines.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern uint64_t hakios_normal_nc2_lo, hakios_normal_nc2_hi;
extern void IOSleep(unsigned milliseconds);
void hakios_zuma_gpu_init(void);

#define GPU_PA          0x1F000000u
#define GPU_SZ          0x480000u
#define PMU_PA          0x15460000u
#define CMU_PA          0x1EE00000u
#define S2M_PA          0x1EE70000u

#define GPU_ID            0x000
#define GPU_IRQ_RAWSTAT   0x020
#define GPU_IRQ_CLEAR     0x024
#define GPU_IRQ_MASK      0x028
#define GPU_COMMAND       0x030
#define GPU_FAULTSTATUS   0x03C
#define GPU_L2_CONFIG     0x048
#define GPU_SHADER_PRESENT 0x100
#define GPU_TILER_PRESENT 0x110
#define GPU_L2_PRESENT    0x120
#define GPU_L2_READY      0x160
#define GPU_L2_PWRON      0x1A0
#define GPU_ASN_HASH0     0x2C0
#define GPU_COHERENCY_EN  0x304
#define GPU_SYSC_ALLOC0   0x340
#define GPU_MCU_CONTROL   0x700
#define GPU_MCU_STATUS    0x704
#define GPU_CSF_CONFIG    0xF00
#define JOB_IRQ_RAWSTAT   0x1000
#define JOB_IRQ_CLEAR     0x1004
#define JOB_IRQ_MASK      0x1008
#define MMU_IRQ_RAWSTAT   0x2000
#define MMU_IRQ_CLEAR     0x2004
#define MMU_IRQ_MASK      0x2008
#define MMU_AS(n)         (0x2400 + 0x40 * (n))
#define AS_TRANSTAB   0x00
#define AS_MEMATTR    0x08
#define AS_LOCKADDR   0x10
#define AS_COMMAND    0x18
#define AS_FAULTSTAT  0x1C
#define AS_FAULTADDR  0x20
#define AS_STATUS     0x28
#define AS_TRANSCFG   0x30
#define AS_CMD_UPDATE   1
#define AS_CMD_LOCK     2
#define AS_CMD_UNLOCK   3
#define AS_CMD_FLUSH_MEM 5
#define KBASE_MEMATTR     0x00084c8d888d8f88ull
#define KBASE_TRANSCFG    0x42000006u
#define PTE_ATTR_CACHED   0
#define PTE_ATTR_NC       5

#define FW_SHARED_VA      0x04000000u
#define FW_GROUP_CTRL     0x1000
#define FW_STREAM_CTRL    0x40
#define PT_PAGES          64

/* self-test addresses */
#define QIF_VA   0x04100000u                    /* MCU VA: ring input (insert, extract) at +0, output at +0x100 */
#define SUSP_VA  0x04200000u                    /* MCU VA: CSG suspend buffer */
#define SUSP_SZ  (512u * 1024)
#define RING_VA  0x01000000u                    /* AS1 VA: ring (4 KB) */
#define TGT_VA   0x01001000u                    /* AS1 VA: the page the stream writes */

struct zmem { uint8_t *kva; uint64_t pa; uint32_t size; };
struct zsect { uint32_t va, size, flags, len; const uint8_t *src; struct zmem m; };    /* src, len: its part of the file (fw_reload) */

static struct {
	volatile uint8_t *regs, *pmu, *cmu, *s2m;
	uint8_t *pool;                          /* lowdma, Normal non-cacheable */
	uint64_t pool_pa, pool_size, pool_used;
	uint64_t shader_present;
	uint32_t gpu_id, tiler_present, l2_present, ncores, as_present;
	struct zmem pt0, pt1;
	uint32_t pt0_used, pt1_used;
	struct zsect sect[16];
	uint32_t nsect;
	uint8_t *shared;
	volatile uint32_t *glb_in, *glb_out;
	uint32_t glb_version, ngroups, group_stride, nstreams, stream_stride, suspend_size;
	int booted;
} g;

static inline uint32_t rd(volatile uint8_t *b, uint32_t o) { return *(volatile uint32_t *)(b + o); }
static inline void wr(volatile uint8_t *b, uint32_t o, uint32_t v) { *(volatile uint32_t *)(b + o) = v; }
static inline void mb(void) { __asm__ volatile ("dsb sy" ::: "memory"); }
static void
cpy(uint8_t *d, const uint8_t *s, uint32_t n)          /* aligned 32-bit stores, whatever the mapping is */
{
	uint32_t i;
	for (i = 0; i + 4 <= n; i += 4) {
		uint32_t v;
		memcpy(&v, s + i, 4);
		*(volatile uint32_t *)(d + i) = v;
	}
	for (; i < n; i++) {
		((volatile uint8_t *)d)[i] = s[i];
	}
}

/* The memory type of a kernel address as the MMU sees it (AT S1E1W, PAR_EL1.ATTR: 0x44 Normal NC, 0x00/0x04 Device) */
static uint64_t
par_of(const void *va)
{
	uint64_t par;
	__asm__ volatile ("at s1e1w, %1\n isb\n mrs %0, par_el1" : "=r"(par) : "r"(va) : "memory");
	return par;
}

/* US from now. (Waits counted in delay()s lasted some ten times what they said: delay() sleeps.) */
static uint64_t
zdeadline(uint32_t us)
{
	uint64_t t;

	clock_interval_to_deadline(us, NSEC_PER_USEC, &t);
	return t;
}

static int
wait_bits(volatile uint8_t *b, uint32_t o, uint32_t mask, uint32_t val, uint32_t us)
{
	const uint64_t end = zdeadline(us);

	for (;;) {
		const bool late = mach_absolute_time() >= end;
		if ((rd(b, o) & mask) == val) {
			return 0;
		}
		if (late) {
			return -1;
		}
		delay(10);
	}
}

/* ---- memory: a bump allocator over lowdma (page-aligned, zeroed) ---- */
static int
zalloc_nc(struct zmem *m, uint32_t size)
{
	size = (size + 4095) & ~4095u;
	if (g.pool_used + size > g.pool_size) {
		return -1;
	}
	m->kva = g.pool + g.pool_used;
	m->pa = g.pool_pa + g.pool_used;
	m->size = size;
	g.pool_used += size;
	for (uint32_t i = 0; i < size; i += 8) {        /* (no DC ZVA: see par_attr) */
		*(volatile uint64_t *)(m->kva + i) = 0;
	}
	return 0;
}

/* kbase entry_set_ate / entry_set_pte (mmu_mode_aarch64.c) */
static uint64_t
pte_leaf(uint64_t pa, int attr, int ro, int nx)
{
	return (pa & 0x0000FFFFFFFFF000ull) | ((uint64_t)attr << 2) | ((uint64_t)(ro ? 3 : 1) << 6) |
	       (attr == PTE_ATTR_CACHED ? (3ull << 8) : 0) | (1ull << 10) | (nx ? (1ull << 54) : 0) | 3;
}
static uint64_t pte_table(uint64_t pa) { return (pa & 0x0000FFFFFFFFF000ull) | (1ull << 10) | 3; }

static int
pt_map(struct zmem *pool, uint32_t *used, uint64_t va, uint64_t pa, int attr, int ro, int nx)
{
	volatile uint64_t *root = (volatile uint64_t *)pool->kva, *t = root;
	for (int lvl = 0; lvl < 3; lvl++) {
		uint32_t i = (uint32_t)(va >> (39 - 9 * lvl)) & 511;
		if (!(t[i] & 1)) {
			if (*used >= pool->size / 4096) {
				return -1;
			}
			t[i] = pte_table(pool->pa + 4096ull * *used);
			(*used)++;
		}
		t = root + 512 * (((t[i] & 0x0000FFFFFFFFF000ull) - pool->pa) / 4096);
	}
	t[(va >> 12) & 511] = pte_leaf(pa, attr, ro, nx);
	return 0;
}

/* ---- address spaces ---- */
static int as_wait(uint32_t as) { return wait_bits(g.regs, MMU_AS(as) + AS_STATUS, 1, 0, 100000); }
static int
as_cmd(uint32_t as, uint32_t cmd)
{
	if (as_wait(as)) {
		printf("zgpu: AS %u pre-cmd %u wait timeout (st %#x)\n", as, cmd, rd(g.regs, MMU_AS(as) + AS_STATUS));
		return -1;
	}
	wr(g.regs, MMU_AS(as) + AS_COMMAND, cmd);
	if (as_wait(as)) {
		printf("zgpu: AS %u cmd %u wait timeout (st %#x)\n", as, cmd, rd(g.regs, MMU_AS(as) + AS_STATUS));
		return -1;
	}
	return 0;
}
static int
as_set(uint32_t as, uint64_t root_pa)
{
	uint32_t b = MMU_AS(as);
	if (as_cmd(as, AS_CMD_FLUSH_MEM)) {
		return -1;
	}
	wr(g.regs, b + AS_TRANSCFG, KBASE_TRANSCFG); wr(g.regs, b + AS_TRANSCFG + 4, 0);
	wr(g.regs, b + AS_TRANSTAB, (uint32_t)root_pa); wr(g.regs, b + AS_TRANSTAB + 4, (uint32_t)(root_pa >> 32));
	wr(g.regs, b + AS_MEMATTR, (uint32_t)KBASE_MEMATTR); wr(g.regs, b + AS_MEMATTR + 4, (uint32_t)(KBASE_MEMATTR >> 32));
	return as_cmd(as, AS_CMD_UPDATE);
}
static int
as_disable(uint32_t as)
{
	uint32_t b = MMU_AS(as);
	as_cmd(as, AS_CMD_FLUSH_MEM);
	wr(g.regs, b + AS_TRANSCFG, 0x42000001u); wr(g.regs, b + AS_TRANSCFG + 4, 0);
	wr(g.regs, b + AS_TRANSTAB, 0); wr(g.regs, b + AS_TRANSTAB + 4, 0);
	wr(g.regs, b + AS_MEMATTR, 0); wr(g.regs, b + AS_MEMATTR + 4, 0);
	return as_cmd(as, AS_CMD_UPDATE);
}
static void doorbell(uint32_t n) { wr(g.regs, 0x80000 + 0x10000 * n, 1); }

/* ---- clocks and memory path ---- */
static void
pll_fix(void)
{
	wr(g.cmu, 0x104, 0x38000003);
	wr(g.cmu, 0x184, 0x38000003);
	if (wait_bits(g.cmu, 0x10c, 1u << 29, 1u << 29, 10000) || wait_bits(g.cmu, 0x18c, 1u << 29, 1u << 29, 10000)) {
		printf("zgpu: PLL lock timeout con3 %x l2 %x\n", rd(g.cmu, 0x10c), rd(g.cmu, 0x18c));
	}
}

static void
s2mpu_open(void)
{
	if ((rd(g.s2m, 0x100) & 0xF) >= 8) {
		wr(g.s2m, 0x104, 0xFEDCBA98u);
	}
	for (uint32_t vid = 0; vid < 8; vid++) {
		for (uint32_t gb = 0; gb < 64; gb = (gb + 1 == 4) ? 34 : gb + 1) {
			wr(g.s2m, 0x4004 + vid * 0x200 + gb * 8, 3u << 1);
		}
	}
	wr(g.s2m, 0x1000, 1);
	wr(g.s2m, 0x102C, 1);
	for (uint32_t t = 0; t < 10000 && !(rd(g.s2m, 0x1030) & 1); t += 10) {
		delay(10);
	}
	wr(g.s2m, 0x70, 0xFF);
	wr(g.s2m, 0x0, 0);
	wr(g.s2m, 0x50, 0xFF);
	wr(g.s2m, 0x10, 0);
}

static int
reset_init(void)
{
	volatile uint8_t *r = g.regs;
	wr(r, GPU_IRQ_MASK, 0); wr(r, GPU_IRQ_CLEAR, 0x80503);
	wr(r, JOB_IRQ_MASK, 0); wr(r, JOB_IRQ_CLEAR, 0xFFFFFFFFu);
	wr(r, MMU_IRQ_MASK, 0); wr(r, MMU_IRQ_CLEAR, 0xFFFFFFFFu);
	wr(r, GPU_COMMAND, 0x101);
	if (wait_bits(r, GPU_IRQ_RAWSTAT, 0x100, 0x100, 100000)) {
		return -1;
	}
	wr(r, GPU_IRQ_CLEAR, 0x100);
	wr(r, 0xF04, 0); wr(r, 0xF08, 0); wr(r, 0xF0C, 0); wr(r, GPU_CSF_CONFIG, 0);
	wr(r, GPU_COHERENCY_EN, 31);
	for (uint32_t a = 1; a < 8; a++) {
		as_disable(a);
	}
	wr(r, GPU_ASN_HASH0, 0x0036DB6Du); wr(r, GPU_ASN_HASH0 + 4, 0x005B6DB6u); wr(r, GPU_ASN_HASH0 + 8, 0);
	wr(r, GPU_L2_CONFIG, 0x01140000u);
	for (uint32_t a = 0; a < 8; a++) {
		wr(r, GPU_SYSC_ALLOC0 + 4 * a, 0);
	}
	wr(r, GPU_L2_PWRON, 1); wr(r, GPU_L2_PWRON + 4, 0);
	if (wait_bits(r, GPU_L2_READY, 1, 1, 20000)) {
		return -2;
	}
	wr(r, GPU_IRQ_CLEAR, 0x400);
	return 0;
}

/* ---- firmware (panthor_fw.c format) ---- */
static int
fw_load(void)
{
	uint64_t size = 0;
	const uint8_t *fw = hakios_image_file("fw", "mali_csffw.bin", &size, NULL);
	uint32_t off, end;

	if (fw == NULL) {
		printf("zgpu: no fw/mali_csffw.bin in the small image (the phone's /vendor/firmware/mali_csffw-r54p3.bin)\n");
		return -1;
	}
	if (size < 0x14 || *(const uint32_t *)fw != 0xc3f13a6e || fw[5] != 0) {
		printf("zgpu: fw/mali_csffw.bin: not a CSF firmware (%llu bytes)\n", size);
		return -1;
	}
	end = *(const uint32_t *)(fw + 0x10);
	for (off = 0x14; off + 4 <= end && off + 4 <= size;) {
		uint32_t hd = *(const uint32_t *)(fw + off), type = hd & 0xff, esz = (hd >> 8) & 0xff;
		if (esz < 4 || off + esz > size) {
			return -1;
		}
		if (type == 0 && esz >= 24) {
			uint32_t fl = *(const uint32_t *)(fw + off + 4), vs = *(const uint32_t *)(fw + off + 8);
			uint32_t ve = *(const uint32_t *)(fw + off + 12), ds = *(const uint32_t *)(fw + off + 16);
			uint32_t de = *(const uint32_t *)(fw + off + 20);
			if (!(fl & (1u << 5)) && ve > vs && g.nsect < 16 && de >= ds && de <= size && !(vs & 0xfff) && !(ve & 0xfff)) {
				struct zsect *s = &g.sect[g.nsect];
				uint32_t cm = (fl >> 3) & 3;
				s->va = vs; s->size = ve - vs; s->flags = fl;
				if (zalloc_nc(&s->m, s->size)) {
					return -1;
				}
				g.nsect++;
				s->src = fw + ds;
				s->len = de > ds ? MIN(de - ds, s->size) : 0;
				if (s->len) {
					cpy(s->m.kva, s->src, s->len);
				}
				for (uint32_t p = 0; p < s->size; p += 4096) {
					if (pt_map(&g.pt0, &g.pt0_used, vs + p, s->m.pa + p,
					    cm == 1 ? PTE_ATTR_CACHED : PTE_ATTR_NC, !(fl & 2), !(fl & 4))) {
						return -1;
					}
				}
				if (vs == FW_SHARED_VA) {
					g.shared = s->m.kva;
				}
			}
		}
		off += esz;
	}
	return g.shared ? 0 : -1;
}

/* the firmware's memory as it was before its first boot, for the boot after a reset (zuma_kbase.c, kb_gpu_reset) */
static void
fw_reload(void)
{
	for (uint32_t i = 0; i < g.nsect; i++) {
		struct zsect *s = &g.sect[i];

		for (uint32_t b = 0; b < s->size; b += 8) {
			*(volatile uint64_t *)(s->m.kva + b) = 0;
		}
		if (s->len) {
			cpy(s->m.kva, s->src, s->len);
		}
	}
	mb();
}

static volatile uint32_t *shp(uint32_t mcu_va) { return (volatile uint32_t *)(g.shared + (mcu_va - FW_SHARED_VA)); }

static int
wait_ack(volatile uint32_t *req, volatile uint32_t *ack, uint32_t mask, uint32_t us)
{
	const uint64_t end = zdeadline(us);

	for (;;) {
		const bool late = mach_absolute_time() >= end;
		if (((*req ^ *ack) & mask) == 0) {
			return 0;
		}
		if (late) {
			return -1;
		}
		delay(10);
	}
}

static int
mcu_boot(void)
{
	uint32_t t;
	uint8_t *S = g.shared;
	if (as_set(0, g.pt0.pa)) {
		return -1;
	}
	wr(g.regs, JOB_IRQ_CLEAR, 0xFFFFFFFFu); wr(g.regs, MMU_IRQ_CLEAR, 0xFFFFFFFFu);
	wr(g.regs, GPU_MCU_CONTROL, 2);
	for (t = 0; t < 1000000; t += 50) {
		if (rd(g.regs, JOB_IRQ_RAWSTAT) & (1u << 31)) {
			break;
		}
		if (rd(g.regs, MMU_IRQ_RAWSTAT)) {
			printf("zgpu: MCU boot: MMU fault %x gpu %x\n", rd(g.regs, MMU_AS(0) + AS_FAULTSTAT), rd(g.regs, GPU_FAULTSTATUS));
			return -2;
		}
		delay(50);
	}
	if (t >= 1000000) {
		printf("zgpu: MCU boot: no sign from the firmware in 1 s (status %x)\n", rd(g.regs, GPU_MCU_STATUS));
		return -3;
	}
	wr(g.regs, JOB_IRQ_CLEAR, 1u << 31);
	g.glb_version = *(uint32_t *)(S + 0);
	g.glb_in = shp(*(uint32_t *)(S + 8)); g.glb_out = shp(*(uint32_t *)(S + 12));
	g.ngroups = *(uint32_t *)(S + 16); g.group_stride = *(uint32_t *)(S + 20);
	g.suspend_size = *(uint32_t *)(S + FW_GROUP_CTRL + 12);
	g.nstreams = *(uint32_t *)(S + FW_GROUP_CTRL + 20); g.stream_stride = *(uint32_t *)(S + FW_GROUP_CTRL + 24);
	g.booted = 1;
	printf("zgpu: firmware booted in %u us: interface %x, %u groups of %u streams\n", t, g.glb_version, g.ngroups, g.nstreams);
	return 0;
}

static int
glb_init(void)
{
	volatile uint32_t *gi = g.glb_in, *go = g.glb_out;
	uint32_t m = (1u << 2) | (1u << 3) | (1u << 1);
	gi[0x18 / 4] = (uint32_t)g.shader_present; gi[0x1c / 4] = (uint32_t)(g.shader_present >> 32);
	gi[0x14 / 4] = 240; gi[0x10 / 4] = 2560000; gi[0x80 / 4] = 20;
	gi[0x04 / 4] = (1u << 2) | (1u << 8) | (1u << 1) | (1u << 3) | (1u << 10) | (1u << 26);
	gi[0] = (gi[0] & ~(m | (1u << 10))) | ((go[0] ^ m) & m) | (1u << 10);
	mb();
	doorbell(0);
	return wait_ack(&gi[0], &go[0], m, 100000);
}

/* CSF instructions (Mesa genxml v11.xml) */
static inline uint64_t cs_move48(uint32_t d, uint64_t imm) { return (1ull << 56) | ((uint64_t)d << 48) | (imm & 0xFFFFFFFFFFFFull); }
static inline uint64_t cs_move32(uint32_t d, uint32_t imm) { return (2ull << 56) | ((uint64_t)d << 48) | imm; }
static inline uint64_t cs_wait(uint32_t mask) { return (3ull << 56) | ((uint64_t)mask << 16); }
static inline uint64_t cs_store(uint32_t src, uint32_t addr, uint32_t mask) { return (21ull << 56) | ((uint64_t)src << 48) | ((uint64_t)addr << 40) | ((uint64_t)mask << 16); }
static inline uint64_t cs_flush(uint32_t l2, uint32_t lsc, uint32_t oth, uint32_t fid, uint32_t slot) { return (36ull << 56) | ((uint64_t)slot << 48) | ((uint64_t)fid << 40) | ((uint64_t)oth << 8) | ((uint64_t)lsc << 4) | l2; }

/* One command stream on CSG 0 / CS 0 in AS 1 (panthor_sched order, the probe's phase 8). */
static int
self_test(void)
{
	struct zmem qif, susp, ring, tgt;
	uint8_t *csgc = g.shared + FW_GROUP_CTRL, *csc = csgc + FW_STREAM_CTRL;
	volatile uint32_t *gin = g.glb_in, *gout = g.glb_out, *sin, *sout, *cin, *cout;
	volatile uint64_t *rg, *rin;
	uint32_t m, t, n = 0, cores = g.ncores, ok;
	uint64_t t0;

	if (zalloc_nc(&qif, 4096) || zalloc_nc(&susp, SUSP_SZ) || zalloc_nc(&ring, 4096) || zalloc_nc(&tgt, 4096) ||
	    zalloc_nc(&g.pt1, PT_PAGES * 4096)) {
		printf("zgpu: test: out of memory\n");
		return -1;
	}
	g.pt1_used = 1;
	if (pt_map(&g.pt0, &g.pt0_used, QIF_VA, qif.pa, PTE_ATTR_NC, 0, 1)) {
		return -1;
	}
	for (uint32_t p = 0; p < SUSP_SZ; p += 4096) {
		if (pt_map(&g.pt0, &g.pt0_used, SUSP_VA + p, susp.pa + p, PTE_ATTR_NC, 0, 1)) {
			return -1;
		}
	}
	if (pt_map(&g.pt1, &g.pt1_used, RING_VA, ring.pa, PTE_ATTR_NC, 1, 0) ||
	    pt_map(&g.pt1, &g.pt1_used, TGT_VA, tgt.pa, PTE_ATTR_NC, 0, 1)) {
		return -1;
	}
	mb();
	/* AS 0 changed (queue interface, suspend buffer): lock, flush, unlock; AS 1: the stream's */
	wr(g.regs, MMU_AS(0) + AS_LOCKADDR, 47); wr(g.regs, MMU_AS(0) + AS_LOCKADDR + 4, 0);
	as_cmd(0, AS_CMD_LOCK); as_cmd(0, AS_CMD_FLUSH_MEM); as_cmd(0, AS_CMD_UNLOCK);
	if (as_set(1, g.pt1.pa)) {
		printf("zgpu: test: AS 1 update timeout\n");
		return -1;
	}
	sin = shp(*(uint32_t *)(csgc + 4)); sout = shp(*(uint32_t *)(csgc + 8));
	cin = shp(*(uint32_t *)(csc + 4)); cout = shp(*(uint32_t *)(csc + 8));
	if (*(uint32_t *)(csgc + 12) > SUSP_SZ) {
		printf("zgpu: test: suspend buffer %u too small\n", *(uint32_t *)(csgc + 12));
		return -1;
	}
	rg = (volatile uint64_t *)ring.kva;
	rin = (volatile uint64_t *)qif.kva;
	rg[n++] = cs_move48(0, TGT_VA);
	rg[n++] = cs_move32(2, 0xC0FFEE11u);
	rg[n++] = cs_move32(3, 0x0D15EA5Eu);
	rg[n++] = cs_store(2, 0, 0x3);
	rg[n++] = cs_move32(4, 0);
	rg[n++] = cs_flush(1, 1, 0, 4, 0);
	rg[n++] = cs_wait(1);
	mb();
	*(volatile uint64_t *)((volatile uint8_t *)cin + 0x10) = RING_VA; cin[0x18 / 4] = 4096;
	*(volatile uint64_t *)((volatile uint8_t *)cin + 0x30) = QIF_VA;
	*(volatile uint64_t *)((volatile uint8_t *)cin + 0x38) = QIF_VA + 0x100;
	cin[0x04 / 4] = 1 | (1u << 8);
	cin[0x0c / 4] = 0xFFFFFFFFu;
	m = 7 | (1u << 4) | (1u << 8) | (1u << 10);
	cin[0] = (cin[0] & ~m) | 1 | (1u << 4) | (1u << 8) | (1u << 10);
	rin[0] = 0; rin[1] = 0;
	*(volatile uint64_t *)((volatile uint8_t *)sin + 0x20) = g.shader_present;
	*(volatile uint64_t *)((volatile uint8_t *)sin + 0x28) = g.shader_present;
	sin[0x30 / 4] = g.tiler_present;
	sin[0x34 / 4] = (cores & 0xFF) | ((cores & 0xFF) << 8) | (1u << 16) | (8u << 28);
	*(volatile uint64_t *)((volatile uint8_t *)sin + 0x40) = SUSP_VA;
	*(volatile uint64_t *)((volatile uint8_t *)sin + 0x48) = 0;
	sin[0x50 / 4] = 1;
	sin[0x04 / 4] = 0xFFFFFFFFu;
	sin[0x08 / 4] = (sin[0x08 / 4] & ~1u) | ((sout[0x08 / 4] ^ 1u) & 1u);
	m = 7 | (1u << 4);
	sin[0] = (sin[0] & ~7u & ~(1u << 4)) | 1 | ((sout[0] ^ (1u << 4)) & (1u << 4));
	gin[0x08 / 4] = (gin[0x08 / 4] & ~1u) | ((gout[0x08 / 4] ^ 1u) & 1u);
	mb();
	doorbell(0);
	if (wait_ack(&sin[0], &sout[0], m, 200000)) {
		printf("zgpu: test: group start timeout req %x ack %x\n", sin[0], sout[0]);
	}
	t0 = mach_absolute_time();
	rin[0] = n * 8;
	mb();
	doorbell(1);
	for (t = 0; t < 200000; t += 10) {
		if (*(volatile uint32_t *)tgt.kva == 0xC0FFEE11u) {
			break;
		}
		delay(10);
	}
	{
		uint64_t ns;
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
		ok = ((volatile uint32_t *)tgt.kva)[0] == 0xC0FFEE11u && ((volatile uint32_t *)tgt.kva)[1] == 0x0D15EA5Eu;
		printf("zgpu: %s: words %08x %08x after %llu us, extract %llu\n",
		    ok ? "command stream ran (the GPU wrote what it was told)" : "command stream did NOT run",
		    ((volatile uint32_t *)tgt.kva)[0], ((volatile uint32_t *)tgt.kva)[1], ns / 1000,
		    *(volatile uint64_t *)(qif.kva + 0x100));
	}
	if (!ok) {
		printf("zgpu: cs ack %x blocked %x fault %x fatal %x job_raw %x mmu_raw %x as1 fault %x at %x\n",
		    cout[0], cout[0x60 / 4], cout[0x80 / 4], cout[0x84 / 4], rd(g.regs, JOB_IRQ_RAWSTAT),
		    rd(g.regs, MMU_IRQ_RAWSTAT), rd(g.regs, MMU_AS(1) + AS_FAULTSTAT), rd(g.regs, MMU_AS(1) + AS_FAULTADDR));
	}
	/* stop the group */
	sin[0] = sin[0] & ~7u;
	gin[0x08 / 4] = (gin[0x08 / 4] & ~1u) | ((gout[0x08 / 4] ^ 1u) & 1u);
	mb();
	doorbell(0);
	wait_ack(&sin[0], &sout[0], 7, 200000);
	return ok ? 0 : -1;
}

static void
mcu_halt(void)
{
	if (!g.booted) {
		return;
	}
	wr(g.regs, GPU_MCU_CONTROL, 0);
	wait_bits(g.regs, GPU_MCU_STATUS, 0xFFFFFFFFu, 0, 100000);
	as_disable(1);
	as_disable(0);
	g.booted = 0;
	printf("zgpu: MCU halted (zgpu_keep=1 leaves it running)\n");
}

/* ==== the GPU service's backend (gpu_backend.h): boot-arg zgpu_service=1 ====
 *
 * The kernel's GPU service (iokit/Kernel/BoardGPU.cpp, "HakiosGPU") over the Mali, as it is over the Adreno:
 * - one address space for every program (AS 1, as the Adreno's one SMMU context): GPU addresses from
 *   SVC_VA_START, given out by a first-fit list; page tables in the low pool (non-cacheable: the MMU reads what
 *   was written without cache maintenance), up to SVC_PT_PAGES of them;
 * - submission: one command stream of the kernel's (CSG 0 / CS 0, the self-test's set-up) with a 64 KB ring; each
 *   submission puts in it a CALL per command buffer (address, length in bytes), then waits for every scoreboard
 *   slot, cleans and invalidates the L2 and load/store caches, and stores the submission's number into the fence
 *   page; `done` reads that word. No interrupts yet: the service asks again, as it does the Adreno's.
 * What a Mali program needs that msm has no word for (GPU_ID, core masks, feature registers) is GET_PARAM
 * HAKIOS_GPU_PARAM_MALI_* (gpu_backend.h). */
#include "gpu_backend.h"
extern void HakiosGPUStart(void);
extern void flush_dcache64(addr64_t addr, unsigned count, int phys);

#define SVC_VA_START    0x100000000ull                  /* AS 1: programs' buffers from 4 GB ... */
#define SVC_VA_SIZE     0x1000000000ull                 /* ... 64 GB of them */
#define SVC_RING_VA     0x00800000ull                   /* AS 1: the kernel's ring */
#define SVC_RING_SZ     65536u
#define SVC_FENCE_VA    0x00810000ull                   /* AS 1: the fence page */
#define SVC_QIF_VA      0x04110000u                     /* MCU: the ring's input (+0) and output (+0x100) */
#define SVC_SUSP_VA     0x04400000u                     /* MCU: CSG 0's suspend buffer */
#define SVC_PT_PAGES    2048u                           /* 8 MB of page tables: 1 GB mapped at the least */
#define SVC_HOLES       1024u

static struct {
	int up;
	lck_mtx_t *lock;
	struct zmem ring, fence, qif, susp;
	volatile uint32_t *cin, *cout, *sin, *sout;
	uint64_t insert;                                /* bytes ever written to the ring */
	uint32_t fence_no;
	struct { uint64_t start, size; } free[SVC_HOLES];
	unsigned nfree, most_holes;
	uint64_t used, lost;
	uint32_t live, refused, submissions;
	uint64_t lock_lo, lock_hi;                      /* the range mapped since the last `mapped` */
} svc;

static lck_grp_t *svc_lck_grp;

static void
svc_flush_as1(uint64_t lo, uint64_t hi)
{
	/* lock the region that changed (kbase's AS_LOCKADDR: base | log2(size) - 1, at least 15 = 32 KB), flush, unlock */
	uint64_t size = hi > lo ? hi - lo : 4096, base;
	uint32_t lg = 15;

	while (lg < 48 && (1ull << (lg + 1)) < size + (lo & ((1ull << (lg + 1)) - 1))) {
		lg++;
	}
	base = lo & ~((1ull << (lg + 1)) - 1);
	mb();
	wr(g.regs, MMU_AS(1) + AS_LOCKADDR, (uint32_t)base | lg);
	wr(g.regs, MMU_AS(1) + AS_LOCKADDR + 4, (uint32_t)(base >> 32));
	as_cmd(1, AS_CMD_LOCK);
	as_cmd(1, AS_CMD_FLUSH_MEM);
	as_cmd(1, AS_CMD_UNLOCK);
}

/* the leaf entry of `va`, or NULL when no table reaches it */
static volatile uint64_t *
svc_leaf(uint64_t va)
{
	volatile uint64_t *root = (volatile uint64_t *)g.pt1.kva, *t = root;

	for (int lvl = 0; lvl < 3; lvl++) {
		uint32_t i = (uint32_t)(va >> (39 - 9 * lvl)) & 511;
		if (!(t[i] & 1)) {
			return NULL;
		}
		t = root + 512 * (((t[i] & 0x0000FFFFFFFFF000ull) - g.pt1.pa) / 4096);
	}
	return &t[(va >> 12) & 511];
}

static bool svc_ready(void) { return svc.up; }

static bool
svc_parameter(uint32_t which, uint64_t *value)
{
	switch (which) {
	case 0x01: case 0x03: case HAKIOS_GPU_PARAM_MALI_GPU_ID: *value = g.gpu_id; return true;   /* (msm GPU_ID, CHIP_ID) */
	case 0x02: *value = 0; return true;                                                         /* GMEM_SIZE: none */
	case 0x04: *value = 890000000ull; return true;                                              /* MAX_FREQ */
	case 0x05: *value = mach_absolute_time(); return true;                                      /* TIMESTAMP */
	case 0x07: *value = 1; return true;                                                         /* PRIORITIES */
	case 0x0e: *value = SVC_VA_START; return true;                                              /* VA_START */
	case 0x0f: *value = SVC_VA_SIZE; return true;                                               /* VA_SIZE */
	case HAKIOS_GPU_PARAM_MALI_SHADER_PRESENT: *value = g.shader_present; return true;
	case HAKIOS_GPU_PARAM_MALI_TILER_PRESENT: *value = g.tiler_present; return true;
	case HAKIOS_GPU_PARAM_MALI_L2_PRESENT: *value = g.l2_present; return true;
	case HAKIOS_GPU_PARAM_MALI_CSF_VERSION: *value = g.glb_version; return true;
	case HAKIOS_GPU_PARAM_MALI_TILER_FEATURES: *value = rd(g.regs, 0x00C); return true;
	case HAKIOS_GPU_PARAM_MALI_MEM_FEATURES: *value = rd(g.regs, 0x010); return true;
	case HAKIOS_GPU_PARAM_MALI_MMU_FEATURES: *value = rd(g.regs, 0x014); return true;
	case HAKIOS_GPU_PARAM_MALI_THREAD_FEATURES: *value = rd(g.regs, 0x0AC); return true;
	case HAKIOS_GPU_PARAM_MALI_TEXTURE_FEATURES0: case HAKIOS_GPU_PARAM_MALI_TEXTURE_FEATURES0 + 1:
	case HAKIOS_GPU_PARAM_MALI_TEXTURE_FEATURES0 + 2: case HAKIOS_GPU_PARAM_MALI_TEXTURE_FEATURES0 + 3:
		*value = rd(g.regs, 0x0B0 + 4 * (which - HAKIOS_GPU_PARAM_MALI_TEXTURE_FEATURES0));
		return true;
	default:
		return false;
	}
}

/* a buffer's span: its pages and one more, never mapped, between it and the next (an overrun faults) */
static uint64_t svc_span(uint64_t size) { return ((size + 4095) & ~4095ull) + 4096; }

static uint64_t
svc_address(uint64_t size)
{
	uint64_t address = 0;

	if (size == 0 || size > SVC_VA_SIZE) {
		svc.refused++;
		return 0;
	}
	size = svc_span(size);
	lck_mtx_lock(svc.lock);
	for (unsigned i = 0; i < svc.nfree; i++) {
		if (svc.free[i].size >= size) {
			address = svc.free[i].start;
			svc.free[i].start += size;
			svc.free[i].size -= size;
			if (svc.free[i].size == 0) {
				memmove(&svc.free[i], &svc.free[i + 1], (--svc.nfree - i) * sizeof(svc.free[0]));
			}
			svc.used += size;
			svc.live++;
			break;
		}
	}
	if (address == 0) {
		svc.refused++;
	}
	lck_mtx_unlock(svc.lock);
	return address;
}

static void
svc_address_free(uint64_t address, uint64_t size)
{
	unsigned at;

	size = svc_span(size);
	lck_mtx_lock(svc.lock);
	for (at = 0; at < svc.nfree && svc.free[at].start < address; at++) {
	}
	if (at > 0 && svc.free[at - 1].start + svc.free[at - 1].size == address) {
		svc.free[at - 1].size += size;                  /* joins the hole before it ... */
		if (at < svc.nfree && address + size == svc.free[at].start) {
			svc.free[at - 1].size += svc.free[at].size;     /* ... and the one after */
			memmove(&svc.free[at], &svc.free[at + 1], (--svc.nfree - at) * sizeof(svc.free[0]));
		}
	} else if (at < svc.nfree && address + size == svc.free[at].start) {
		svc.free[at].start = address;
		svc.free[at].size += size;
	} else if (svc.nfree < SVC_HOLES) {
		memmove(&svc.free[at + 1], &svc.free[at], (svc.nfree++ - at) * sizeof(svc.free[0]));
		svc.free[at].start = address;
		svc.free[at].size = size;
		svc.most_holes = MAX(svc.most_holes, svc.nfree);
	} else {
		svc.lost += size;                               /* (no room for one more hole: these addresses are lost) */
	}
	svc.used -= size;
	svc.live--;
	lck_mtx_unlock(svc.lock);
}

static void
svc_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most, uint64_t *lost, uint32_t *refused)
{
	lck_mtx_lock(svc.lock);
	*largest = 0;
	for (unsigned i = 0; i < svc.nfree; i++) {
		*largest = MAX(*largest, svc.free[i].size);
	}
	*used = svc.used; *live = svc.live; *holes = svc.nfree; *most = svc.most_holes; *lost = svc.lost;
	*refused = svc.refused;
	lck_mtx_unlock(svc.lock);
}

static bool
svc_map(uint64_t address, uint64_t phys, bool read_only)
{
	int r;

	lck_mtx_lock(svc.lock);
	/* (programs' memory: non-cacheable for the GPU, as the Adreno's; executable, since shaders are in it) */
	r = pt_map(&g.pt1, &g.pt1_used, address, phys, PTE_ATTR_NC, read_only, 0);
	if (svc.lock_hi == 0 || address < svc.lock_lo) {
		svc.lock_lo = address;
	}
	svc.lock_hi = MAX(svc.lock_hi, address + 4096);
	lck_mtx_unlock(svc.lock);
	return r == 0;
}

static void
svc_mapped(void)
{
	lck_mtx_lock(svc.lock);
	if (svc.lock_hi != 0) {
		svc_flush_as1(svc.lock_lo, svc.lock_hi);
		svc.lock_lo = svc.lock_hi = 0;
	}
	lck_mtx_unlock(svc.lock);
}

static bool
svc_unmap(uint64_t address, uint64_t size)
{
	lck_mtx_lock(svc.lock);
	for (uint64_t off = 0; off < size; off += 4096) {
		volatile uint64_t *e = svc_leaf(address + off);
		if (e != NULL) {
			*e = 0;
		}
	}
	svc_flush_as1(address, address + size);         /* (the pages go back to the system after this: the GPU forgets them first) */
	lck_mtx_unlock(svc.lock);
	return true;
}

static void
svc_to_memory(void *start, uint64_t size)
{
	while (size > 0) {
		unsigned n = (unsigned)MIN(size, 1ull << 30);
		flush_dcache64((addr64_t)(uintptr_t)start, n, FALSE);
		start = (uint8_t *)start + n;
		size -= n;
	}
}

static bool
svc_done(uint32_t fence)
{
	return (int32_t)(*(volatile uint32_t *)svc.fence.kva - fence) >= 0;
}

static uint32_t svc_last(void) { return svc.fence_no; }

static void
svc_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	*microseconds = 0;                              /* (no GPU timestamps yet) */
	*submissions = svc.submissions;
	bzero(by, 7 * sizeof(uint32_t));
	svc.submissions = 0;
}

static void svc_ib(uint64_t ib[2]) { ib[0] = ib[1] = 0; }

static void
svc_report(const char *why)
{
	printf("zgpu: service: %s: fence %u done %u, ring insert %llu extract %llu; cs ack %x blocked %x fault %x fatal %x "
	    "fault info %llx; job_raw %x mmu_raw %x; AS 1 fault %x at %x%08x\n", why, svc.fence_no,
	    *(volatile uint32_t *)svc.fence.kva, svc.insert, *(volatile uint64_t *)(svc.qif.kva + 0x100), svc.cout[0],
	    svc.cout[0x60 / 4], svc.cout[0x80 / 4], svc.cout[0x84 / 4], *(volatile uint64_t *)((volatile uint8_t *)svc.cout + 0x88),
	    rd(g.regs, JOB_IRQ_RAWSTAT), rd(g.regs, MMU_IRQ_RAWSTAT), rd(g.regs, MMU_AS(1) + AS_FAULTSTAT),
	    rd(g.regs, MMU_AS(1) + AS_FAULTADDR + 4), rd(g.regs, MMU_AS(1) + AS_FAULTADDR));
}

static bool svc_recover(void) { return false; }        /* (not yet: a stopped stream stays stopped) */

static void
svc_stop(void)
{
	svc.up = 0;
}

static void
ring_put(uint64_t instr)
{
	*(volatile uint64_t *)(svc.ring.kva + (svc.insert % SVC_RING_SZ)) = instr;
	svc.insert += 8;
}

/* Command buffers, in order (an address and a count of 32-bit words each): the submission's number; 0: no room. */
static uint32_t
svc_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	uint64_t wanted = 8ull * (3 * count + 14), extract;
	uint32_t t;

	if (!svc.up || wanted > SVC_RING_SZ / 2) {
		return 0;
	}
	for (t = 0; t < 20000; t++) {
		extract = *(volatile uint64_t *)(svc.qif.kva + 0x100);
		if (svc.insert - extract + wanted <= SVC_RING_SZ) {
			break;
		}
		delay(100);
	}
	if (t == 20000) {
		svc_report("the ring stays full");
		return 0;
	}
	if (++svc.fence_no == 0) {
		svc.fence_no = 1;
	}
	/* what the CPU wrote is in memory (write-combined, or pushed out by the service); the GPU's caches forget theirs */
	ring_put(cs_move32(4, 0));                                       /* (latest flush ID 0: flush unconditionally) */
	ring_put(cs_flush(3, 3, 2, 4, 0));
	ring_put(cs_wait(1));
	for (uint32_t i = 0; i < count; i++) {
		ring_put(cs_move48(0, addresses[i]));
		ring_put(cs_move32(2, words[i] * 4));
		ring_put((32ull << 56) | (0ull << 40) | (2ull << 32));         /* CALL r0:r1, length r2 */
	}
	ring_put(cs_wait(0xFF));                                         /* every scoreboard slot: the work is finished */
	ring_put(cs_move32(4, 0));
	ring_put(cs_flush(3, 3, 0, 4, 0));                               /* its results in memory */
	ring_put(cs_wait(1));
	ring_put(cs_move48(0, SVC_FENCE_VA));
	ring_put(cs_move32(2, svc.fence_no));
	ring_put(cs_store(2, 0, 0x1));
	ring_put(cs_flush(1, 1, 0, 4, 0));                               /* the fence word in memory */
	ring_put(cs_wait(1));
	mb();
	*(volatile uint64_t *)svc.qif.kva = svc.insert;
	mb();
	doorbell(1);
	svc.submissions++;
	return svc.fence_no;
}

static const struct hakios_gpu_backend mali_backend = {
	.name = "mali-g715", .ready = svc_ready, .parameter = svc_parameter, .address = svc_address,
	.address_free = svc_address_free, .space = svc_space, .map = svc_map, .mapped = svc_mapped, .unmap = svc_unmap,
	.to_memory = svc_to_memory, .submit = svc_submit, .done = svc_done, .last = svc_last, .worked = svc_worked,
	.ib = svc_ib, .report = svc_report, .recover = svc_recover, .stop = svc_stop,
};

/* The kernel's stream: CSG 0 / CS 0 in AS 1, its ring at SVC_RING_VA; left running. */
static int
svc_start(void)
{
	uint8_t *csgc = g.shared + FW_GROUP_CTRL, *csc = csgc + FW_STREAM_CTRL;
	volatile uint32_t *gin = g.glb_in, *gout = g.glb_out;
	uint32_t m, cores = g.ncores;

	svc_lck_grp = lck_grp_alloc_init("zgpu", LCK_GRP_ATTR_NULL);
	svc.lock = lck_mtx_alloc_init(svc_lck_grp, LCK_ATTR_NULL);
	if (zalloc_nc(&g.pt1, SVC_PT_PAGES * 4096) || zalloc_nc(&svc.ring, SVC_RING_SZ) || zalloc_nc(&svc.fence, 4096) ||
	    zalloc_nc(&svc.qif, 4096) || zalloc_nc(&svc.susp, SUSP_SZ)) {
		printf("zgpu: service: out of low memory\n");
		return -1;
	}
	g.pt1_used = 1;
	for (uint32_t p = 0; p < SVC_RING_SZ; p += 4096) {
		if (pt_map(&g.pt1, &g.pt1_used, SVC_RING_VA + p, svc.ring.pa + p, PTE_ATTR_NC, 1, 0)) {
			return -1;
		}
	}
	if (pt_map(&g.pt1, &g.pt1_used, SVC_FENCE_VA, svc.fence.pa, PTE_ATTR_NC, 0, 1) ||
	    pt_map(&g.pt0, &g.pt0_used, SVC_QIF_VA, svc.qif.pa, PTE_ATTR_NC, 0, 1)) {
		return -1;
	}
	for (uint32_t p = 0; p < SUSP_SZ; p += 4096) {
		if (pt_map(&g.pt0, &g.pt0_used, SVC_SUSP_VA + p, svc.susp.pa + p, PTE_ATTR_NC, 0, 1)) {
			return -1;
		}
	}
	mb();
	wr(g.regs, MMU_AS(0) + AS_LOCKADDR, 47); wr(g.regs, MMU_AS(0) + AS_LOCKADDR + 4, 0);
	as_cmd(0, AS_CMD_LOCK); as_cmd(0, AS_CMD_FLUSH_MEM); as_cmd(0, AS_CMD_UNLOCK);
	if (as_set(1, g.pt1.pa)) {
		printf("zgpu: service: AS 1 update timeout\n");
		return -1;
	}
	svc.free[0].start = SVC_VA_START;
	svc.free[0].size = SVC_VA_SIZE;
	svc.nfree = svc.most_holes = 1;

	svc.sin = shp(*(uint32_t *)(csgc + 4)); svc.sout = shp(*(uint32_t *)(csgc + 8));
	svc.cin = shp(*(uint32_t *)(csc + 4)); svc.cout = shp(*(uint32_t *)(csc + 8));
	*(volatile uint64_t *)((volatile uint8_t *)svc.cin + 0x10) = SVC_RING_VA; svc.cin[0x18 / 4] = SVC_RING_SZ;
	*(volatile uint64_t *)((volatile uint8_t *)svc.cin + 0x30) = SVC_QIF_VA;
	*(volatile uint64_t *)((volatile uint8_t *)svc.cin + 0x38) = SVC_QIF_VA + 0x100;
	svc.cin[0x04 / 4] = 1 | (1u << 8);
	svc.cin[0x0c / 4] = 0xFFFFFFFFu;
	m = 7 | (1u << 4) | (1u << 8) | (1u << 10);
	svc.cin[0] = (svc.cin[0] & ~m) | 1 | (1u << 4) | (1u << 8) | (1u << 10);
	*(volatile uint64_t *)svc.qif.kva = 0;
	*(volatile uint64_t *)(svc.qif.kva + 8) = 0;
	*(volatile uint64_t *)((volatile uint8_t *)svc.sin + 0x20) = g.shader_present;
	*(volatile uint64_t *)((volatile uint8_t *)svc.sin + 0x28) = g.shader_present;
	svc.sin[0x30 / 4] = g.tiler_present;
	svc.sin[0x34 / 4] = (cores & 0xFF) | ((cores & 0xFF) << 8) | (1u << 16) | (8u << 28);
	*(volatile uint64_t *)((volatile uint8_t *)svc.sin + 0x40) = SVC_SUSP_VA;
	*(volatile uint64_t *)((volatile uint8_t *)svc.sin + 0x48) = 0;
	svc.sin[0x50 / 4] = 1;
	svc.sin[0x04 / 4] = 0xFFFFFFFFu;
	svc.sin[0x08 / 4] = (svc.sin[0x08 / 4] & ~1u) | ((svc.sout[0x08 / 4] ^ 1u) & 1u);
	m = 7 | (1u << 4);
	svc.sin[0] = (svc.sin[0] & ~7u & ~(1u << 4)) | 1 | ((svc.sout[0] ^ (1u << 4)) & (1u << 4));
	gin[0x08 / 4] = (gin[0x08 / 4] & ~1u) | ((gout[0x08 / 4] ^ 1u) & 1u);
	mb();
	doorbell(0);
	if (wait_ack(&svc.sin[0], &svc.sout[0], m, 200000)) {
		printf("zgpu: service: group start timeout req %x ack %x\n", svc.sin[0], svc.sout[0]);
		return -1;
	}
	svc.up = 1;
	return 0;
}

/* The service's own test, before any program: a command buffer in a program-like buffer, through svc_submit. */
static int
svc_test(void)
{
	struct zmem cmd, tgt;
	uint64_t a_cmd, a_tgt;
	volatile uint64_t *c;
	uint32_t n = 0, f, t;
	uint32_t words;

	if (zalloc_nc(&cmd, 4096) || zalloc_nc(&tgt, 4096) || (a_cmd = svc_address(4096)) == 0 || (a_tgt = svc_address(4096)) == 0 ||
	    !svc_map(a_cmd, cmd.pa, true) || !svc_map(a_tgt, tgt.pa, false)) {
		printf("zgpu: service test: no memory or addresses\n");
		return -1;
	}
	svc_mapped();
	c = (volatile uint64_t *)cmd.kva;
	c[n++] = cs_move48(10, a_tgt);
	c[n++] = cs_move32(12, 0x5E4F1CE5u);
	c[n++] = cs_move32(13, 0xA11600D5u);
	c[n++] = cs_store(12, 10, 0x3);
	c[n++] = cs_move32(14, 0);
	c[n++] = cs_flush(1, 1, 0, 14, 0);
	c[n++] = cs_wait(1);
	mb();
	words = n * 2;
	f = svc_submit(&a_cmd, &words, 1);
	for (t = 0; t < 200000 && f != 0 && !svc_done(f); t += 10) {
		delay(10);
	}
	if (f != 0 && svc_done(f) && ((volatile uint32_t *)tgt.kva)[0] == 0x5E4F1CE5u && ((volatile uint32_t *)tgt.kva)[1] == 0xA11600D5u) {
		printf("zgpu: service: a submission ran (fence %u after %u us, the called buffer wrote its words)\n", f, t);
		svc_unmap(a_cmd, 4096); svc_unmap(a_tgt, 4096);
		svc_address_free(a_cmd, 4096); svc_address_free(a_tgt, 4096);
		return 0;
	}
	svc_report(f == 0 ? "the test was not submitted" : "the test did not finish");
	printf("zgpu: service test: words %08x %08x\n", ((volatile uint32_t *)tgt.kva)[0], ((volatile uint32_t *)tgt.kva)[1]);
	return -1;
}

static int kb_start(void);

static void
zgpu_start(__unused void *arg, __unused wait_result_t w)
{
	uint32_t keep = 0, service = 0, kbase = 0;
	int r;

	(void)PE_parse_boot_argn("zgpu_keep", &keep, sizeof(keep));
	(void)PE_parse_boot_argn("zgpu_service", &service, sizeof(service));
	(void)PE_parse_boot_argn("zgpu_kbase", &kbase, sizeof(kbase));
	IOSleep(2000);      /* after the small image's disks are published */
	if (!(rd(g.pmu, 0x1A84) & 1) || !(rd(g.pmu, 0x1C84) & 1)) {
		printf("zgpu: GPU power domains are off (%x %x): ABL did not power it\n", rd(g.pmu, 0x1A84), rd(g.pmu, 0x1C84));
		return;
	}
	g.gpu_id = rd(g.regs, GPU_ID);
	g.shader_present = rd(g.regs, GPU_SHADER_PRESENT) | ((uint64_t)rd(g.regs, GPU_SHADER_PRESENT + 4) << 32);
	g.tiler_present = rd(g.regs, GPU_TILER_PRESENT);
	g.l2_present = rd(g.regs, GPU_L2_PRESENT);
	g.as_present = rd(g.regs, 0x18);
	for (uint32_t i = 0; i < 64; i++) {
		g.ncores += (g.shader_present >> i) & 1;
	}
	printf("zgpu: GPU_ID %08x, %u shader cores (%llx), tiler %x, L2 %x, address spaces %x\n",
	    g.gpu_id, g.ncores, g.shader_present, g.tiler_present, g.l2_present, g.as_present);
	pll_fix();
	s2mpu_open();
	if ((r = reset_init()) != 0) {
		printf("zgpu: reset/L2 power-on failed (%d), raw %x\n", r, rd(g.regs, GPU_IRQ_RAWSTAT));
		return;
	}
	if (zalloc_nc(&g.pt0, PT_PAGES * 4096)) {
		return;
	}
	g.pt0_used = 1;
	if (fw_load()) {
		printf("zgpu: firmware not loaded (%u sections)\n", g.nsect);
		return;
	}
	mb();
	if (mcu_boot()) {
		return;
	}
	if (glb_init()) {
		printf("zgpu: global interface timeout req %x ack %x\n", g.glb_in[0], g.glb_out[0]);
		mcu_halt();
		return;
	}
	printf("zgpu: global interface configured, %llu KB of GPU memory used\n", g.pool_used >> 10);
	(void)self_test();
	if (kbase) {
		/* /dev/mali0 for Mesa (zuma_kbase.c): every CSG slot and address space 1-7 are its */
		if (kb_start() == 0) {
			return;
		}
		printf("zkbase: not started\n");
	} else if (service) {
		/* the GPU service over the Mali (gpu_backend.h): the kernel's stream, its own test, then HakiosGPU */
		if (svc_start() == 0 && svc_test() == 0) {
			hakios_gpu_backend_set(&mali_backend);
			HakiosGPUStart();
			printf("zgpu: service: HakiosGPU published over the Mali (%u page-table pages of %u used)\n", g.pt1_used,
			    SVC_PT_PAGES);
			return;
		}
		printf("zgpu: service: not started\n");
	}
	if (!keep) {
		mcu_halt();
	}
}

void
hakios_zuma_gpu_init(void)
{
	uint32_t on = 0, mb_ = 0;
	uint64_t low = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("zgpu", &on, sizeof(on)) || on == 0) {
		return;
	}
	if (!PE_parse_boot_argn("lowdma", &low, sizeof(low)) || low == 0 ||
	    !PE_parse_boot_argn("lowdma_mb", &mb_, sizeof(mb_)) || mb_ < 16) {
		printf("zgpu: no lowdma= from the loader: no memory for the GPU\n");
		return;
	}
	g.pool_pa = low;
	/* keep the top 64 MB of a >=128 MB lowdma region for MiniIOSurface zero-copy display scanout below 4 GB */
	g.pool_size = (mb_ >= 128 ? 64ull : (uint64_t)mb_) << 20;
	hakios_normal_nc2_lo = low;
	hakios_normal_nc2_hi = low + ((uint64_t)mb_ << 20);
	g.pool = (uint8_t *)ml_io_map_unmappable(low, g.pool_size, VM_WIMG_WCOMB);
	g.regs = (volatile uint8_t *)ml_io_map(GPU_PA, GPU_SZ);
	g.pmu = (volatile uint8_t *)ml_io_map(PMU_PA, 0x10000);
	g.cmu = (volatile uint8_t *)ml_io_map(CMU_PA, 0x4000);
	g.s2m = (volatile uint8_t *)ml_io_map(S2M_PA, 0x5000);
	if (!g.pool || !g.regs || !g.pmu || !g.cmu || !g.s2m) {
		printf("zgpu: no mapping\n");
		return;
	}
	{
		uint64_t par = par_of(g.pool);
		printf("zgpu: memory %llx + %llu MB at %p: PAR %llx (attr %02llx, pa %llx; 0x44 = Normal non-cacheable)\n",
		    low, g.pool_size >> 20, g.pool, par, par >> 56, par & 0xFFFFFFFFF000ull);
	}
	if (kernel_thread_start(zgpu_start, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "zgpu-start");
		thread_deallocate(thread);
	}
}

/* /dev/mali0: the kbase-compatible device (its own file, built as part of this one) */
#include "zuma_kbase.c"

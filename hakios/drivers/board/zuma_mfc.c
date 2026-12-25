/*
 * The Pixel 8's video codec, Samsung's MFC v16.6 (zuma-mfc.dtsi): decoding of H.264, HEVC (8 and 10 bit), VP9, VP8 and
 * MPEG-4/2 into IOSurfaces, without a copy. Registers and order of commands: Google's driver
 * (drivers/media/platform/exynos/mfc) and what WinOnP8's win/gpu/mfcprobe.c proved on this phone.
 *
 * The firmware (fw/mfc_fw.bin, the phone's own, tools/shibafw.sh) runs on the block's own processor and takes one command
 * at a time from any of its instances: HOST2RISC_CMD and the interrupt back (SPI 515). All it touches is seen through
 * the block's SysMMU (v9: two levels, 1 MB and 4 KB, 32-bit addresses), whose table holds the firmware, each
 * instance's context and work memory, and the surfaces given: any page of memory will do, and it can reach nothing else.
 * Behind that is the S2MPU, opened as for the GPU (zuma_gpu.c).
 *
 * The block is not coherent with the processors: what it reads is cleaned from the caches, and a surface it wrote is
 * marked as drawn by the GPU is (MiniIOSurfaceGPUBusy), so a processor's lock of it drops the stale lines.
 *
 * The firmware's memory lies below every other buffer (a context below it: SYS_INIT error 0x33). Its power domain stays on
 * (zuma_pd.c): with no stream the clock is at its slowest.
 *
 * Boot-arg mfc=1. sysctl kern.hakios.mfc.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/sched_prim.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_statistics.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <vm/vm_kern_xnu.h>

#include "kernel.h"
#include "board.h"
#define HAKIOS_MMIO_SYNC
#include "mmio.h"
#include "time.h"
#include "log.h"
#include "hakios_mfc.h"
#include "hakios_surface.h"
#define printf hakios_say

extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
extern void zacpm_codec(uint32_t khz, uint32_t mif_khz);
extern bool hakios_zuma_pd_is_on(const char *name);

#define MFC_PHYS        0x1A4D0000ULL
#define SYSMMU_PHYS     0x1A470000ULL
#define S2MPU_PHYS      0x1A4A0000ULL
#define INTID           (32 + 515)

/* registers of the MFC */
#define RISC_ON                 0x0000
#define RISC2HOST_INT           0x003C
#define HOST2RISC_INT           0x0044
#define RISC_BASE_ADDR          0x0068
#define MFC_RESET               0x1070
#define HOST2RISC_CMD           0x1100
#define RISC2HOST_CMD           0x1104
#define MFC_OFF                 0x7120
#define FW_VERSION              0xF000
#define INSTANCE_ID             0xF008
#define CODEC_TYPE              0xF00C
#define CONTEXT_MEM_ADDR        0xF014
#define CONTEXT_MEM_SIZE        0xF018
#define PIXEL_FORMAT            0xF020
#define METADATA_ENABLE         0xF024
#define MFC_VERSION             0xF028
#define CODEC_CONTROL           0xF038
#define TIMEOUT_VALUE           0xF03C
#define RET_INSTANCE_ID         0xF070
#define ERROR_CODE              0xF074
#define FIRMWARE_STATUS         0xF0A4
#define D_CRC_CTRL              0xF0B0
#define D_DEC_OPTIONS           0xF0B4
#define D_DISPLAY_DELAY         0xF0B8
#define D_SEI_ENABLE            0xF0C4
#define D_FORCE_PIXEL_VAL       0xF0C8
#define D_MIN_NUM_DPB           0xF0F0
#define D_MIN_FIRST_DPB_SIZE    0xF0F4
#define D_MIN_SECOND_DPB_SIZE   0xF0F8
#define D_MIN_NUM_MV            0xF100
#define D_MIN_SCRATCH_SIZE      0xF108
#define D_NUM_DPB               0xF130
#define D_NUM_MV                0xF134
#define D_FIRST_STRIDE          0xF138
#define D_SECOND_STRIDE         0xF13C
#define D_FIRST_DPB_SIZE        0xF144
#define D_SECOND_DPB_SIZE       0xF148
#define D_MV_BUFFER_SIZE        0xF150
#define D_INIT_BUFFER_OPTIONS   0xF154
#define D_FIRST_DPB(n)          (0xF160 + 4 * (n))
#define D_SECOND_DPB(n)         (0xF260 + 4 * (n))
#define D_MV_BUFFER(n)          (0xF460 + 4 * (n))
#define D_SCRATCH_ADDR          0xF560
#define D_SCRATCH_SIZE          0xF564
#define D_STATIC_ADDR           0xF570
#define D_STATIC_SIZE           0xF574
#define D_NAL_START_OPTIONS     0xF5AC
#define D_CPB_ADDR              0xF5B0
#define D_CPB_SIZE              0xF5B4
#define D_AVAILABLE_DPB_UPPER   0xF5B8
#define D_AVAILABLE_DPB_LOWER   0xF5BC
#define D_CPB_OFFSET            0xF5C0
#define D_SLICE_IF_ENABLE       0xF5C4
#define D_PICTURE_TAG           0xF5C8
#define D_STREAM_DATA_SIZE      0xF5D0
#define D_DYNAMIC_DPB_UPPER     0xF5D4
#define D_DYNAMIC_DPB_LOWER     0xF5D8
#define D_DISPLAY_WIDTH         0xF600
#define D_DISPLAY_HEIGHT        0xF604
#define D_DISPLAY_STATUS        0xF608
#define D_DISPLAY_FIRST_ADDR    0xF60C
#define D_DISPLAY_FRAME_TYPE    0xF618
#define D_CROP_INFO1            0xF61C
#define D_CROP_INFO2            0xF620
#define D_DECODED_STATUS        0xF644
#define D_PICTURE_PROFILE       0xF660
#define D_DECODED_NAL_SIZE      0xF664
#define D_RET_PICTURE_TAG       0xF674
#define D_USED_DPB_LOWER        0xF724

/* commands and answers */
enum { SYS_INIT = 1, OPEN_INSTANCE, SEQ_HEADER, INIT_BUFFERS, NAL_START, CLOSE_INSTANCE };
#define FW_STATUS_RET           12
#define FRAME_DONE_RET          13
#define FIELD_DONE_RET          14
#define ERR_RET                 32

/* the block's own view of memory */
#define FW_DVA          0x10000000u             /* where the device tree puts it */
#define FW_SIZE         0x00100000u
#define DVA_LOW         0x11000000u
#define DVA_HIGH        0x90000000u
#define GRANULE         0x10000u
#define GRANULES        ((DVA_HIGH - DVA_LOW) / GRANULE)
#define L1_ENTRIES      65536u
#define L2_SIZE         1024u                   /* 256 pages of 4 KB: 1 MB */

#define SESSIONS        32      /* a paused video keeps its own: a few tabs of Safari held all 8 there were, and nothing played */
#define STREAM_MAX      (16u << 20)
#define SOURCES         6                       /* pictures to encode that stay mapped */

struct memory {
	vm_offset_t va;
	uint32_t dva;
	uint32_t size;
};

struct slot {
	struct hakios_surface surface;          /* held while it is mapped here */
	uint32_t id;
	uint32_t dva, size;
	uint32_t luma, chroma;                  /* the planes' addresses */
};

struct mfc_session {
	bool open, dead, instance, ready, encoder;
	int pid;
	uint32_t codec, id;
	uint32_t width, height;                 /* coded */
	uint32_t luma_stride, chroma_stride, luma_size, chroma_size;
	uint32_t min_pictures, slots, depth;
	uint32_t mv_count, scratch_size, given, used;
	uint32_t pixels, bitrate, source_next;  /* encoding */
	struct memory context, stream, scratch, mv;
	struct slot slot[HAKIOS_MFC_SLOTS];
	uint64_t pictures, errors, nanoseconds;
};

static vm_offset_t mfc, sysmmu, s2mpu;
static LCK_GRP_DECLARE(mfc_group, "hakios-mfc");
static LCK_MTX_DECLARE(mfc_lock, &mfc_group);
static struct mfc_session *sessions[SESSIONS + 1];  /* by minor */
static bool minor_taken[SESSIONS + 1];
static uint32_t *l1;
static vm_offset_t *l2;                         /* by MB */
static uint8_t granule_used[GRANULES / 8];
static struct memory firmware, device_context, zeros;
static bool running;                            /* the firmware answers */
static bool pages_changed;
static volatile bool answered;
static volatile uint32_t answer;
static uint32_t boots, timeouts, interrupts, last_error, khz, mif_khz, firmware_version, opened;
static bool busy;                               /* pictures were decoded in the last 0.7 s */
static uint32_t level;
static uint64_t load_since, load_ns;
static thread_call_t slow_down;

/* ---- memory as the block sees it ---- */

static int
page_set(uint32_t dva, uint64_t pa, bool write)
{
	const uint32_t mb = dva >> 20;
	uint32_t *table;

	if (l2[mb] == 0) {
		/* a page of tables at a time */
		const uint32_t per = (uint32_t)(PAGE_SIZE / L2_SIZE), first = mb - mb % per;
		vm_offset_t page = 0;

		if (kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO, VM_KERN_MEMORY_BSD) != KERN_SUCCESS) {
			return ENOMEM;
		}
		FlushPoC_DcacheRegion(page, PAGE_SIZE);
		for (uint32_t i = 0; i < per; i++) {
			l2[first + i] = page + i * L2_SIZE;
			l1[first + i] = (uint32_t)(kvtophys(l2[first + i]) >> 4) | 1;
		}
		FlushPoC_DcacheRegion((vm_offset_t)&l1[first], per * sizeof(l1[0]));
	}
	table = (uint32_t *)l2[mb];
	table[(dva >> 12) & 0xff] = pa != 0 ? (uint32_t)(pa >> 4) | (1u << 2) | (write ? 1u << 3 : 0) | 2 : 0;
	return 0;
}

static void
pages_written(uint32_t dva, uint32_t size)
{
	for (uint32_t at = dva & ~0xfffffu; at < dva + size; at += 1u << 20) {
		if (l2[at >> 20] != 0) {
			FlushPoC_DcacheRegion(l2[at >> 20], L2_SIZE);
		}
	}
	pages_changed = true;
}

static void
range_clear(uint32_t dva, uint32_t size)
{
	for (uint32_t at = 0; at < size; at += 0x1000) {
		(void)page_set(dva + at, 0, false);
	}
	pages_written(dva, size);
}

static int
range_set(uint32_t dva, vm_offset_t va, uint32_t size, bool write)
{
	for (uint32_t at = 0; at < size; at += 0x1000) {
		const uint64_t pa = kvtophys(va + at);

		if (pa == 0 || pa >> 36 || page_set(dva + at, pa, write) != 0) {
			range_clear(dva, at);
			return pa == 0 ? EFAULT : ENOMEM;
		}
	}
	pages_written(dva, size);
	return 0;
}

/* SIZE bytes of the block's addresses and a hole behind them; 0 none */
static uint32_t
dva_take(uint32_t size)
{
	const uint32_t want = (size + GRANULE - 1) / GRANULE + 1;
	uint32_t run = 0;

	for (uint32_t i = 0; i < GRANULES; i++) {
		run = granule_used[i / 8] & (1u << (i % 8)) ? 0 : run + 1;
		if (run == want) {
			for (uint32_t j = i + 1 - want; j <= i; j++) {
				granule_used[j / 8] |= 1u << (j % 8);
			}
			return DVA_LOW + (i + 1 - want) * GRANULE;
		}
	}
	return 0;
}

static void
dva_give(uint32_t dva, uint32_t size)
{
	const uint32_t first = (dva - DVA_LOW) / GRANULE, count = (size + GRANULE - 1) / GRANULE + 1;

	for (uint32_t j = first; j < first + count; j++) {
		granule_used[j / 8] &= ~(1u << (j % 8));
	}
}

static void
memory_free(struct memory *m)
{
	if (m->dva >= DVA_LOW) {
		range_clear(m->dva, m->size);
		dva_give(m->dva, m->size);
	}
	if (m->va != 0) {
		kmem_free(kernel_map, m->va, m->size);
	}
	*m = (struct memory){ 0 };
}

static int
memory_make(struct memory *m, uint32_t size)
{
	int error;

	*m = (struct memory){ .size = (uint32_t)round_page(size) };
	if (kmem_alloc(kernel_map, &m->va, m->size, KMA_KOBJECT | KMA_ZERO, VM_KERN_MEMORY_BSD) != KERN_SUCCESS) {
		*m = (struct memory){ 0 };
		return ENOMEM;
	}
	FlushPoC_DcacheRegion(m->va, m->size);
	if ((m->dva = dva_take(m->size)) == 0) {
		memory_free(m);
		return ENOMEM;
	}
	if ((error = range_set(m->dva, m->va, m->size, true)) != 0) {
		memory_free(m);
	}
	return error;
}

static void
tables_flush(void)
{
	if (pages_changed) {
		pages_changed = false;
		wr(sysmmu + 0x8010, 1);         /* MMU_ALL_INV_VM */
	}
}

/* ---- the block ---- */

static void
speed_set(uint32_t clock, uint32_t memory)
{
	if (khz != clock || mif_khz != memory) {
		khz = clock;
		mif_khz = memory;
		zacpm_codec(clock, memory);
	}
}

static void
guards_open(void)
{
	/* the S2MPU: every gigabyte, read and write (zuma_gpu.c s2mpu_open) */
	if ((rd(s2mpu + 0x100) & 0xF) >= 8) {
		wr(s2mpu + 0x104, 0xFEDCBA98u);
	}
	for (uint32_t vid = 0; vid < 8; vid++) {
		for (uint32_t gb = 0; gb < 64; gb = gb + 1 == 4 ? 34 : gb + 1) {
			wr(s2mpu + 0x4004 + vid * 0x200 + gb * 8, 3u << 1);
		}
	}
	wr(s2mpu + 0x1000, 1);
	wr(s2mpu + 0x102C, 1);
	for (uint32_t t = 0; t < 1000 && !(rd(s2mpu + 0x1030) & 1); t++) {
		delay(10);
	}
	wr(s2mpu + 0x70, 0xFF);
	wr(s2mpu, 0);
	wr(s2mpu + 0x50, 0xFF);
	wr(s2mpu + 0x10, 0);

	/* the SysMMU (samsung-iommu-v9.c __sysmmu_enable, one VM): table, its attributes, the streams' default, on */
	wr(sysmmu + 0x8404, (uint32_t)(kvtophys((vm_offset_t)l1) >> 12));
	wr(sysmmu + 0x8408, (rd(sysmmu + 0x8408) & ~(0xfu << 16 | 0xfu << 7)) | 2u << 16 | 1u << 2 | 1u << 11 | 0xfu << 7);
	for (uint32_t i = 0; i < MIN(rd(sysmmu + 0x3004) & 0xffff, 8u); i++) {
		wr(sysmmu + 0x2FFC, i);
		(void)rd(sysmmu + 0x2FFC);
		wr(sysmmu + 0x2000, 0x138);
	}
	wr(sysmmu + 0x8000, rd(sysmmu + 0x8000) | 1);
	wr(sysmmu + 0x8010, 1);
	pages_changed = false;
}

static void
interrupt(__unused void *context, __unused uint32_t intid)
{
	if (rd(mfc + RISC2HOST_INT) == 0) {
		return;
	}
	answer = rd(mfc + RISC2HOST_CMD) & 0x1FFFF;
	wr(mfc + RISC2HOST_CMD, 0);
	wr(mfc + RISC2HOST_INT, 0);
	interrupts++;
	answered = true;
	thread_wakeup((event_t)&answered);
}

static int
answer_wait(uint32_t ms)
{
	uint64_t deadline;

	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	while (!answered) {
		assert_wait_deadline((event_t)&answered, THREAD_UNINT, deadline);
		if (answered) {
			clear_wait(current_thread(), THREAD_AWAKENED);
			break;
		}
		if (thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT) {
			break;
		}
	}
	return answered ? 0 : ETIMEDOUT;
}

static void
lost(const char *what)
{
	timeouts++;
	running = false;
	printf("zuma-mfc: %s: no answer; int %#x cmd %#x error %#x fw %#x; SysMMU fault %#x at %#x (%#x %#x %#x)\n", what,
	    rd(mfc + RISC2HOST_INT), rd(mfc + RISC2HOST_CMD), rd(mfc + ERROR_CODE), rd(mfc + FIRMWARE_STATUS), rd(sysmmu + 0x8060),
	    rd(sysmmu + 0x8070), rd(sysmmu + 0x8074), rd(sysmmu + 0x8078), rd(sysmmu + 0x807C));
	wr(sysmmu + 0x8064, rd(sysmmu + 0x8060));
	for (int i = 1; i <= SESSIONS; i++) {
		if (sessions[i] != NULL) {
			sessions[i]->dead = true;
			sessions[i]->instance = false;
		}
	}
}

/* COMMAND, and the answer it should have (0: the picture's). The firmware's error word goes to *ERROR. */
static int
command(uint32_t what, uint32_t want, uint32_t *error)
{
	uint32_t got;

	tables_flush();
	for (uint32_t t = 0; !(rd(mfc + FIRMWARE_STATUS) & 1); t++) {
		if (t == 10000) {
			lost("the firmware is busy");
			return EIO;
		}
		delay(10);
	}
	answered = false;
	wr(mfc + RISC2HOST_CMD, 0);
	wr(mfc + HOST2RISC_CMD, what);
	wr(mfc + HOST2RISC_INT, 1);
	if (answer_wait(1500) != 0) {
		lost("a command");
		return EIO;
	}
	got = answer;
	*error = last_error = rd(mfc + ERROR_CODE);
	if (want != 0 ? got == want : got == FRAME_DONE_RET || got == FIELD_DONE_RET) {
		return 0;
	}
	return EIO;
}

static int
firmware_boot(void)
{
	uint64_t size = 0;
	const uint8_t *file;
	uint32_t error = 0;

	if (running) {
		return 0;
	}
	if (!hakios_zuma_pd_is_on("MFC")) {
		return ENXIO;
	}
	if ((file = hakios_image_file("fw", "mfc_fw.bin", &size, NULL)) == NULL || size > FW_SIZE) {
		printf("zuma-mfc: no fw/mfc_fw.bin in the small image\n");
		return ENOENT;
	}
	if (firmware.va == 0) {
		firmware.size = FW_SIZE;
		if (kmem_alloc(kernel_map, &firmware.va, FW_SIZE, KMA_KOBJECT | KMA_ZERO, VM_KERN_MEMORY_BSD) != KERN_SUCCESS ||
		    range_set(FW_DVA, firmware.va, FW_SIZE, true) != 0) {
			return ENOMEM;
		}
		firmware.dva = FW_DVA;
	}
	if ((device_context.va == 0 && memory_make(&device_context, 0x8000) != 0) || (zeros.va == 0 && memory_make(&zeros, PAGE_SIZE) != 0)) {
		return ENOMEM;
	}
	speed_set(310000, 0);
	wr(mfc + RISC_ON, 0);
	bzero((void *)firmware.va, FW_SIZE);
	memcpy((void *)firmware.va, file, size);
	FlushPoC_DcacheRegion(firmware.va, FW_SIZE);
	bzero((void *)device_context.va, device_context.size);
	FlushPoC_DcacheRegion(device_context.va, device_context.size);
	guards_open();
	for (uint32_t i = 0; i < 1024; i++) {
		wr(mfc + 0xF000 + 4 * i, 0);
	}
	wr(mfc + MFC_RESET, 0x1FFF);
	wr(mfc + MFC_RESET, 0);
	wr(mfc + RISC_BASE_ADDR, FW_DVA);
	wr(mfc + RISC2HOST_CMD, 0);
	wr(mfc + RISC2HOST_INT, 0);
	answered = false;
	wr(mfc + MFC_OFF, 0);
	wr(mfc + RISC_ON, 1);
	if (answer_wait(1000) != 0 || answer != FW_STATUS_RET) {
		lost("the firmware's start");
		return EIO;
	}
	wr(mfc + CONTEXT_MEM_ADDR, device_context.dva);
	wr(mfc + CONTEXT_MEM_SIZE, 0x8000);
	if (command(SYS_INIT, SYS_INIT, &error) != 0) {
		printf("zuma-mfc: SYS_INIT: answer %u error %#x\n", answer, error);
		return EIO;
	}
	running = true;
	firmware_version = rd(mfc + FW_VERSION);
	if (boots++ == 0) {
		printf("zuma-mfc: MFC %#x, firmware %#x up\n", rd(mfc + MFC_VERSION), firmware_version);
	}
	return 0;
}

/*
 * ---- the clock ----
 * A stream begins at what 60 of its pictures a second need (zuma-mfc.dtsi mfc_default_qos_table, macroblocks per second);
 * then every quarter second at what keeps the block busy for 60 % of the time.
 */

static const struct { uint32_t blocks, mfc, mif; } speeds[] = {
	{ 0, 310000, 421000 }, { 551811, 310000, 676000 }, { 1202239, 400000, 1014000 }, { 1887335, 465000, 1014000 },
	{ 2088750, 664000, 1539000 }, { 4385292, 711000, 1539000 }, { 5356906, 711000, 2288000 },
};
#define SPEEDS  (sizeof(speeds) / sizeof(speeds[0]))

static void
speed_level(uint32_t i)
{
	level = i;
	speed_set(speeds[i].mfc, speeds[i].mif);
}

/* before a picture */
static void
speed_begin(const struct mfc_session *s)
{
	const uint64_t now = mach_absolute_time();
	uint64_t ns, later;

	absolutetime_to_nanoseconds(now - load_since, &ns);
	if (!busy) {
		const uint32_t blocks = s->width * s->height / 256 * 60;
		uint32_t i = 0;

		while (i + 1 < SPEEDS && blocks > speeds[i + 1].blocks) {
			i++;
		}
		busy = true;
		speed_level(i);
		load_since = now;
		load_ns = 0;
	} else if (ns > 250 * NSEC_PER_MSEC) {
		const uint64_t percent = load_ns * 100 / ns;

		if (percent > 85) {
			speed_level(MIN(level + 2, (uint32_t)SPEEDS - 1));
		} else if (percent > 60) {
			speed_level(MIN(level + 1, (uint32_t)SPEEDS - 1));
		} else if (percent < 35 && level > 0) {
			speed_level(level - 1);
		}
		load_since = now;
		load_ns = 0;
	}
	clock_interval_to_deadline(700, NSEC_PER_MSEC, &later);
	thread_call_enter_delayed(slow_down, later);
}

static void
speed_idle(__unused thread_call_param_t a, __unused thread_call_param_t b)
{
	lck_mtx_lock(&mfc_lock);
	busy = false;
	speed_set(100000, 0);
	lck_mtx_unlock(&mfc_lock);
}

/* ---- a stream ---- */

static void
slot_drop(struct slot *t)
{
	if (t->dva != 0) {
		range_clear(t->dva, t->size);
		dva_give(t->dva, t->size);
	}
	if (t->id != 0) {
		MiniIOSurfaceMemoryDrop(&t->surface);
	}
	*t = (struct slot){ 0 };
}

static int
slot_fill(struct mfc_session *s, struct slot *t, uint32_t id)
{
	const struct hakios_surface *f = &t->surface;
	uint32_t before;
	int error;

	if (t->id == id && MiniIOSurfaceMemorySame(&t->surface, id)) {
		return 0;
	}
	slot_drop(t);
	if (!MiniIOSurfaceMemoryCopy(id, &t->surface)) {
		return ENOENT;
	}
	t->id = id;
	if (f->read_only || f->planes != 2 || f->stride[0] != s->luma_stride || f->stride[1] != s->chroma_stride ||
	    f->offset[0] > f->size || s->luma_size > f->size - f->offset[0] || f->offset[1] > f->size ||
	    s->chroma_size > f->size - f->offset[1] || f->offset[1] < f->offset[0] + s->luma_size ||
	    ((f->address + f->offset[0]) | (f->address + f->offset[1])) & 63) {
		slot_drop(t);
		return EINVAL;
	}
	before = (uint32_t)(f->address & 0xfff);
	t->size = (uint32_t)((before + f->size + 0xfff) & ~0xfffu);
	if ((t->dva = dva_take(t->size)) == 0) {
		slot_drop(t);
		return ENOMEM;
	}
	if ((error = range_set(t->dva, f->address - before, t->size, true)) != 0) {
		slot_drop(t);
		return error;
	}
	/* nothing the processors wrote may come out of their caches later, over the picture */
	FlushPoC_DcacheRegion(f->address, f->size);
	t->luma = t->dva + before + f->offset[0];
	t->chroma = t->dva + before + f->offset[1];
	return 0;
}

static int
stream_in(struct mfc_session *s, user_addr_t data, uint32_t length)
{
	int error;

	if (length == 0 || length > STREAM_MAX) {
		return EINVAL;
	}
	if (s->stream.size < length + 4096) {
		uint32_t size = 256u << 10;

		while (size < length + 4096) {
			size *= 2;
		}
		memory_free(&s->stream);
		if ((error = memory_make(&s->stream, size)) != 0) {
			return error;
		}
	}
	if ((error = copyin(data, (void *)s->stream.va, length)) != 0) {
		return error;
	}
	bzero((void *)(s->stream.va + length), 1024);
	FlushPoC_DcacheRegion(s->stream.va, length + 1024);
	return 0;
}

static void
stream_set(const struct mfc_session *s, uint32_t length)
{
	wr(mfc + D_STREAM_DATA_SIZE, length);
	wr(mfc + D_CPB_ADDR, s->stream.dva);
	wr(mfc + D_CPB_SIZE, (length + 511 + 511) & ~511u);
	wr(mfc + D_CPB_OFFSET, 0);
}

static void
session_end(struct mfc_session *s)
{
	uint32_t error;

	if (s->instance && running) {
		wr(mfc + INSTANCE_ID, s->id);
		if (command(CLOSE_INSTANCE, CLOSE_INSTANCE, &error) != 0 && running) {
			printf("zuma-mfc: closing instance %u: answer %u error %#x\n", s->id, answer, error);
		}
	}
	s->instance = s->ready = false;
	for (uint32_t i = 0; i < HAKIOS_MFC_SLOTS; i++) {
		slot_drop(&s->slot[i]);
	}
	memory_free(&s->context);
	memory_free(&s->stream);
	memory_free(&s->scratch);
	memory_free(&s->mv);
}

static int
header(struct mfc_session *s, struct hakios_mfc_header *h)
{
	uint32_t c1, c2;
	int error;

	if (s->instance || s->dead) {
		return EBUSY;
	}
	switch (h->codec) {
	case HAKIOS_MFC_H264: case HAKIOS_MFC_HEVC:
		c1 = 0x200000;
		break;
	case HAKIOS_MFC_VP9: case HAKIOS_MFC_VP8: case HAKIOS_MFC_MPEG4: case HAKIOS_MFC_MPEG2:
		c1 = 0x10000;
		break;
	default:
		return ENOTSUP;
	}
	memory_free(&s->context);
	if ((error = firmware_boot()) != 0 || (error = stream_in(s, h->data, h->length)) != 0 ||
	    (error = memory_make(&s->context, c1)) != 0) {
		return error;
	}
	s->codec = h->codec;
	wr(mfc + CODEC_CONTROL, rd(mfc + CODEC_CONTROL) & ~0x1Eu);
	wr(mfc + CODEC_TYPE, h->codec | 1u << 16);
	wr(mfc + CONTEXT_MEM_ADDR, s->context.dva);
	wr(mfc + CONTEXT_MEM_SIZE, c1);
	wr(mfc + D_CRC_CTRL, 0);
	if ((error = command(OPEN_INSTANCE, OPEN_INSTANCE, &h->error)) != 0) {
		return error;
	}
	s->id = rd(mfc + RET_INSTANCE_ID);
	s->instance = true;

	stream_set(s, h->length);
	wr(mfc + D_DISPLAY_DELAY, 0);
	wr(mfc + D_DEC_OPTIONS, 1u << 3 | 4u << 8 | 1u << 13 | 1u << 15);       /* pictures in the order they are decoded */
	wr(mfc + D_FORCE_PIXEL_VAL, 0x8020000);
	wr(mfc + PIXEL_FORMAT, 0x10);                                            /* NV12, or P010 */
	wr(mfc + D_SEI_ENABLE, 1u << 2);
	wr(mfc + METADATA_ENABLE, 0);
	wr(mfc + INSTANCE_ID, s->id);
	if ((error = command(SEQ_HEADER, SEQ_HEADER, &h->error)) != 0) {
		return error;
	}
	s->width = h->coded_width = rd(mfc + D_DISPLAY_WIDTH);
	s->height = h->coded_height = rd(mfc + D_DISPLAY_HEIGHT);
	c1 = rd(mfc + D_CROP_INFO1);
	c2 = rd(mfc + D_CROP_INFO2);
	h->crop_left = c1 & 0xffff;
	h->crop_right = c1 >> 16;
	h->crop_top = c2 & 0xffff;
	h->crop_bottom = c2 >> 16;
	s->depth = h->depth = ((rd(mfc + D_PICTURE_PROFILE) >> 16) & 7) + 8;
	s->min_pictures = h->pictures = rd(mfc + D_MIN_NUM_DPB);
	s->mv_count = rd(mfc + D_MIN_NUM_MV);
	s->scratch_size = (rd(mfc + D_MIN_SCRATCH_SIZE) + 255) & ~255u;
	s->luma_size = h->luma_size = rd(mfc + D_MIN_FIRST_DPB_SIZE);
	s->chroma_size = h->chroma_size = rd(mfc + D_MIN_SECOND_DPB_SIZE);
	if (s->width < 16 || s->height < 16 || s->width > 8192 || s->height > 8192 || (s->depth != 8 && s->depth != 10) ||
	    s->min_pictures == 0 || s->min_pictures > HAKIOS_MFC_SLOTS - 2 || s->mv_count > 64 || s->scratch_size > (64u << 20)) {
		return ENOTSUP;
	}
	return 0;
}

static int
buffers(struct mfc_session *s, struct hakios_mfc_buffers *b)
{
	const uint32_t rows = (s->height + 15) & ~15u, bytes = s->width * (s->depth > 8 ? 2 : 1);
	uint32_t mv = 0;
	int error;

	if (!s->instance || s->ready || s->encoder) {
		return EBUSY;
	}
	if ((b->luma_stride | b->chroma_stride) & 63 || b->luma_stride < bytes || b->chroma_stride < bytes ||
	    b->luma_stride > 65536 || b->chroma_stride > 65536 || b->slots < s->min_pictures || b->slots > HAKIOS_MFC_SLOTS) {
		return EINVAL;
	}
	s->luma_stride = b->luma_stride;
	s->chroma_stride = b->chroma_stride;
	s->slots = b->slots;
	s->luma_size = MAX(s->luma_size, s->luma_stride * rows + 256);
	s->chroma_size = MAX(s->chroma_size, s->chroma_stride * rows / 2 + 256);
	/* (mfc_utils.c DEC_MV_SIZE_MB, DEC_HEVC_MV_SIZE) */
	if (s->codec == HAKIOS_MFC_HEVC) {
		mv = (((s->width + 63) / 64) * ((s->height + 63) / 64) * 256 + 512 + 31) & ~31u;
	} else if (s->codec == HAKIOS_MFC_H264) {
		mv = (((s->width + 15) / 16) * (((s->height + 15) / 16 + 1) / 2 * 2) * 64 + 1024 + 31) & ~31u;
	} else {
		s->mv_count = 0;
	}
	if ((error = memory_make(&s->scratch, s->scratch_size + 20480 + 4096)) != 0 ||
	    (s->mv_count != 0 && (error = memory_make(&s->mv, s->mv_count * (mv + 64))) != 0)) {
		return error;
	}
	wr(mfc + D_NUM_DPB, s->slots);
	wr(mfc + D_FIRST_DPB_SIZE, s->luma_size);
	wr(mfc + D_SECOND_DPB_SIZE, s->chroma_size);
	wr(mfc + D_FIRST_STRIDE, s->luma_stride);
	wr(mfc + D_SECOND_STRIDE, s->chroma_stride);
	wr(mfc + D_SCRATCH_ADDR, s->scratch.dva);
	wr(mfc + D_SCRATCH_SIZE, s->scratch_size);
	if (mv != 0) {
		wr(mfc + D_MV_BUFFER_SIZE, mv);
	}
	if (s->codec == HAKIOS_MFC_VP9) {
		wr(mfc + D_STATIC_ADDR, s->scratch.dva + s->scratch_size);
		wr(mfc + D_STATIC_SIZE, 20480);
	}
	wr(mfc + D_INIT_BUFFER_OPTIONS, 1u << 3 | (s->codec == HAKIOS_MFC_VP9 ? 2u << 7 : 0));
	wr(mfc + D_NUM_MV, s->mv_count);
	for (uint32_t i = 0; i < s->mv_count; i++) {
		wr(mfc + D_MV_BUFFER(i), s->mv.dva + i * (mv + 64));
	}
	wr(mfc + INSTANCE_ID, s->id);
	if ((error = command(INIT_BUFFERS, INIT_BUFFERS, &b->error)) != 0) {
		return error;
	}
	s->ready = true;
	return 0;
}

static int
decode(struct mfc_session *s, struct hakios_mfc_decode *d)
{
	struct slot *t;
	uint64_t began, ns;
	uint32_t status, shown;
	int error;

	if (!s->ready || s->dead || s->encoder) {
		return s->dead ? EIO : EBUSY;
	}
	if (d->slot >= s->slots || s->used & (1u << d->slot)) {
		return EINVAL;
	}
	t = &s->slot[d->slot];
	if ((error = stream_in(s, d->data, d->length)) != 0 || (error = slot_fill(s, t, d->surface)) != 0) {
		return error;
	}
	speed_begin(s);
	stream_set(s, d->length);
	wr(mfc + D_FIRST_DPB_SIZE, s->luma_size);
	wr(mfc + D_SECOND_DPB_SIZE, s->chroma_size);
	wr(mfc + D_FIRST_DPB(d->slot), t->luma);
	wr(mfc + D_SECOND_DPB(d->slot), t->chroma);
	wr(mfc + D_NAL_START_OPTIONS, rd(mfc + D_NAL_START_OPTIONS) & ~0x1Fu);
	wr(mfc + D_DYNAMIC_DPB_LOWER, 1u << d->slot);
	wr(mfc + D_DYNAMIC_DPB_UPPER, 0);
	wr(mfc + D_AVAILABLE_DPB_LOWER, 1u << d->slot);
	wr(mfc + D_AVAILABLE_DPB_UPPER, 0);
	wr(mfc + D_SLICE_IF_ENABLE, 0);
	wr(mfc + D_PICTURE_TAG, d->tag);
	wr(mfc + TIMEOUT_VALUE, 200000000);
	wr(mfc + INSTANCE_ID, s->id);

	MiniIOSurfaceGPUBusy(d->surface, 1);
	began = mach_absolute_time();
	error = command(NAL_START, 0, &d->error);
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
	MiniIOSurfaceWritten(&t->surface);
	MiniIOSurfaceGPUBusy(d->surface, -1);
	load_ns += ns;
	d->microseconds = (uint32_t)(ns / 1000);
	d->shown_slot = ~0u;
	d->status = answer;
	if (!running) {
		return error;
	}
	d->used = s->used = rd(mfc + D_USED_DPB_LOWER);
	d->consumed = rd(mfc + D_DECODED_NAL_SIZE);
	if (error != 0) {
		s->errors++;
		d->status = HAKIOS_MFC_REFUSED;
		return 0;
	}
	s->pictures++;
	s->nanoseconds += ns;
	s->errors += (d->error & 0xffff) != 0;
	status = rd(mfc + D_DISPLAY_STATUS);
	d->status |= (status & 0xff) << 8 | (rd(mfc + D_DECODED_STATUS) & 0xff) << 16;
	d->type = rd(mfc + D_DISPLAY_FRAME_TYPE) & 7;
	d->shown_tag = rd(mfc + D_RET_PICTURE_TAG);
	shown = rd(mfc + D_DISPLAY_FIRST_ADDR);
	if ((status & 7) == 1 || (status & 7) == 2) {
		for (uint32_t i = 0; i < s->slots; i++) {
			if (s->slot[i].luma == shown && shown != 0) {
				d->shown_slot = i;
			}
		}
	}
	return 0;
}

/*
 * ---- encoding ----
 * Google's mfc_core_enc_param.c and mfc_core_run.c, and WinOnP8's win/gpu/mfcprobe.c: SEQ_HEADER writes the parameter sets,
 * INIT_BUFFERS gives it its reference pictures, NAL_START takes a picture and returns it coded (no B pictures). Pictures are
 * read where they are; the rows and columns that fill up the last macroblocks may come from beyond a surface's end, where a
 * page of zeros is mapped again and again.
 */

/* zuma-mfc.dtsi enc_param_addr, enc_param_val */
static const struct { uint32_t reg, value; } encoder_defaults[] = {
	{ 0xF7B4, 0x100 }, { 0xF7B8, 0x100 }, { 0xF7B0, 0 }, { 0xF798, 0x4000 }, { 0xFA2C, 0x3FD00 }, { 0xF790, 0 }, { 0xFA34, 0 },
	{ 0xFA38, 0x2710 }, { 0xFA3C, 0x3E8 }, { 0xF7C0, 0 }, { 0xF7C8, 0 }, { 0xF7CC, 0 }, { 0xFA60, 0 }, { 0xFDD4, 0x8050F215 },
	{ 0xFDDC, 0 }, { 0xFB54, 0x3011 }, { 0xFB58, 0 }, { 0xFBA8, 0 }, { 0xFD90, 0x2D }, { 0xFD94, 0xA00 }, { 0xFD40, 0x1D },
	{ 0xFD48, 0xF4240 }, { 0xFD4C, 0x33003300 }, { 0xFD50, 2 }, { 0xFD80, 1 },
};

static void
bits(uint32_t reg, uint32_t clear, uint32_t set)
{
	wr(mfc + reg, (rd(mfc + reg) & ~clear) | set);
}

/* where surface ID is mapped for this stream, to be read */
static int
source_fill(struct mfc_session *s, uint32_t id, struct slot **out)
{
	const uint32_t bytes = s->pixels >= HAKIOS_MFC_RGB_FIRST ? 4 : 1;
	const struct hakios_surface *f;
	struct slot *t = NULL;
	uint32_t before, behind, size;
	int error;

	for (uint32_t i = 0; i < SOURCES && t == NULL; i++) {
		if (s->slot[i].id == id && MiniIOSurfaceMemorySame(&s->slot[i].surface, id)) {
			*out = &s->slot[i];
			return 0;
		}
	}
	t = &s->slot[s->source_next++ % SOURCES];
	slot_drop(t);
	if (!MiniIOSurfaceMemoryCopy(id, &t->surface)) {
		return ENOENT;
	}
	t->id = id;
	f = &t->surface;
	if ((bytes == 1 ? f->planes != 2 : f->planes > 1) || f->stride[0] != s->luma_stride ||
	    f->offset[0] > f->size || (uint64_t)f->stride[0] * s->height > f->size - f->offset[0] || (f->address + f->offset[0]) & 15 ||
	    (bytes == 1 && (f->stride[1] != s->chroma_stride || f->offset[1] > f->size ||
	    (uint64_t)f->stride[1] * (s->height / 2) > f->size - f->offset[1] || (f->address + f->offset[1]) & 15))) {
		slot_drop(t);
		return EINVAL;
	}
	before = (uint32_t)(f->address & 0xfff);
	size = (uint32_t)((before + f->size + 0xfff) & ~0xfffu);
	behind = (f->stride[0] * 64 + 0xfff) & ~0xfffu;
	t->size = size + behind;
	if ((t->dva = dva_take(t->size)) == 0) {
		slot_drop(t);
		return ENOMEM;
	}
	if ((error = range_set(t->dva, f->address - before, size, false)) != 0) {
		slot_drop(t);
		return error;
	}
	for (uint32_t at = 0; at < behind; at += 0x1000) {
		if ((error = page_set(t->dva + size + at, kvtophys(zeros.va), false)) != 0) {
			slot_drop(t);
			return error;
		}
	}
	pages_written(t->dva, t->size);
	t->luma = t->dva + before + f->offset[0];
	t->chroma = bytes == 1 ? t->dva + before + f->offset[1] : 0;
	*out = t;
	return 0;
}

static void
encoder_registers(const struct mfc_session *s, const struct hakios_mfc_encoder *e)
{
	const bool cabac = e->profile != 0 && e->profile != 3, high = e->profile == 2 || e->profile == 5;

	for (uint32_t i = 0; i < 6; i++) {
		static const uint32_t none[] = { 0xFA1C, 0xFA00, 0xFA04, 0xFA30, 0xFA40, 0xFA44 };

		wr(mfc + none[i], 0);
	}
	for (uint32_t i = 0; i < sizeof(encoder_defaults) / sizeof(encoder_defaults[0]); i++) {
		wr(mfc + encoder_defaults[i].reg, encoder_defaults[i].value);
	}
	wr(mfc + 0xF778, s->width);
	wr(mfc + 0xF77C, s->height);
	wr(mfc + 0xF780, 0);                                    /* nothing cut off */
	wr(mfc + 0xFA10, 0);                                    /* one slice */
	wr(mfc + 0xFA14, 0);
	wr(mfc + 0xFA18, 0);
	wr(mfc + 0xFA08, 0);                                    /* no intra refresh */
	/* RGB: the firmware picks its conversion from the colours said in the stream (enc_rgb_csc_by_fw) */
	wr(mfc + PIXEL_FORMAT, s->pixels | (s->pixels < HAKIOS_MFC_RGB_FIRST ? 0x10 : (e->conversion & 3) << 6 | (e->full_range ? 1u << 8 : 0)));
	bits(0xF784, 3u | 1u << 2 | 1u << 4 | 1u << 6 | 3u << 7 | 1u << 9 | 1u << 18 | 3u << 22 | 3u << 24 | 1u << 26, 0);
	wr(mfc + 0xF7AC, 0);                                    /* no padding */
	bits(0xF798, 0xFFu | 1u << 8 | 1u << 9 | 1u << 10 | 1u << 11, (e->rate == HAKIOS_MFC_FIXED_QP ? 0 : 1u << 9) | 1u << 20 | e->qp);
	wr(mfc + 0xFA20, 10000u << 16 | 10000 / e->frame_rate);
	wr(mfc + 0xFA24, e->bitrate);
	bits(0xF7A4, 3u | 3u << 4 | 1u << 7 | 0xFFu << 8, e->rate == HAKIOS_MFC_CBR ? 3 : 2);
	bits(0xF78C, 0xFF, 0);
	bits(0xF7C0, 1u << 6, 0);
	wr(mfc + 0xF7C4, 1u << 31 | (e->full_range ? 1u << 25 : 0) | (e->colour != 0 ? 1u << 24 | (e->colour & 0xFFFFFF) : 0));
	bits(0xFA0C, 0xFFFFu | 1u << 19 | 3u << 16, (e->key_interval & 0xFFFF) | 1u << 19);
	bits(0xFA5C, 0x3FFF, (e->key_interval >> 16) & 0x3FFF);
	wr(mfc + 0xF79C, e->qp_most << 8 | e->qp_least);
	wr(mfc + 0xF7A0, e->qp_most << 24 | e->qp_least << 16 | e->qp_most << 8 | e->qp_least);
	wr(mfc + 0xF794, MIN(e->qp + 2, 51u) << 16 | MIN(e->qp + 2, 51u) << 8 | e->qp);
	wr(mfc + 0xFBAC, 0);                                    /* no temporal layers */
	for (uint32_t i = 0; i < 7; i++) {
		wr(mfc + 0xFBB0 + 4 * i, 0);
		wr(mfc + 0xFD18 + 4 * i, 0);
	}
	if (s->codec == HAKIOS_MFC_HEVC_ENC) {
		wr(mfc + 0xF788, (e->level & 0xFF) << 8);       /* Main */
		bits(0xFDD4, 1u << 2 | 1u << 10 | 1u << 11 | 1u << 23 | 1u << 28 | 1u << 30, 1u << 26);
		wr(mfc + 0xFDD8, 0);
		wr(mfc + 0xFDE0, 0);
		wr(mfc + 0xFDE4, 0);
		wr(mfc + 0xFDDC, 0);
		bits(0xFA2C, 1, 0);
		bits(0xFDC4, 1u | 1u << 7, 0);
	} else {
		wr(mfc + 0xF788, (e->level & 0xFF) << 8 | (e->profile & 0x3F));
		bits(0xFB54, 1u | 3u << 1 | 1u << 3 | 1u << 4 | 1u << 5 | 1u << 6 | 1u << 7 | 1u << 8 | 3u << 9 | 3u << 12 | 1u << 14,
		    (cabac ? 1 : 0) | (high ? 3u << 12 : 0) | 1u << 29 | 1u << 30);
		wr(mfc + 0xFB5C, 0);
		wr(mfc + 0xFB60, 0);
		wr(mfc + 0xFBA8, 0);
		wr(mfc + 0xFB4C, 0);
		wr(mfc + 0xFB50, 0);
		wr(mfc + 0xFB64, 0);
		bits(0xFB58, 3u | 1u << 2 | 3u << 7 | 1u << 9, 0);
	}
}

static void
encoder_out(const struct mfc_session *s)
{
	wr(mfc + 0xF9F8, s->stream.dva);
	wr(mfc + 0xF9FC, s->stream.size);
	wr(mfc + 0xFA58, 0);
}

static int
encoder(struct mfc_session *s, struct hakios_mfc_encoder *e)
{
	const uint32_t mbw = (e->width + 15) / 16, mbh = (e->height + 15) / 16, lw = (e->width + 31) / 32, lh = (e->height + 31) / 32;
	const bool hevc = e->codec == HAKIOS_MFC_HEVC_ENC, rgb = e->pixels >= HAKIOS_MFC_RGB_FIRST;
	uint32_t pictures, luma, chroma, motion, at;
	int error;

	if (s->instance || s->dead) {
		return EBUSY;
	}
	if ((!hevc && e->codec != HAKIOS_MFC_H264_ENC) || (e->width | e->height) & 1 || e->width < 32 || e->height < 32 ||
	    e->width > 8192 || e->height > 8192 || e->width * e->height > 8192u * 4320 ||
	    (e->pixels != HAKIOS_MFC_NV12 && (e->pixels < HAKIOS_MFC_RGB_FIRST || e->pixels > 13)) ||
	    e->luma_stride < e->width * (rgb ? 4 : 1) || e->luma_stride > 65536 || (!rgb && e->chroma_stride < e->width) ||
	    e->chroma_stride > 65536 || (e->luma_stride | e->chroma_stride) & 15 || e->profile > 5 || e->rate > HAKIOS_MFC_FIXED_QP || e->frame_rate == 0 || e->frame_rate > 1000 || e->bitrate == 0 ||
	    e->qp > 51 || e->qp_most > 51 || e->qp_least > e->qp_most || e->key_interval >> 30) {
		return EINVAL;
	}
	memory_free(&s->context);
	memory_free(&s->stream);
	if ((error = firmware_boot()) != 0 || (error = memory_make(&s->context, hevc ? 0xD000 : 0x19000)) != 0 ||
	    (error = memory_make(&s->stream, e->width * e->height * 3 / 2 + (256u << 10))) != 0) {
		return error;
	}
	s->encoder = true;
	s->codec = e->codec;
	s->width = e->width;
	s->height = e->height;
	s->pixels = e->pixels;
	s->luma_stride = e->luma_stride;
	s->chroma_stride = rgb ? 0 : e->chroma_stride;
	s->depth = 8;
	s->bitrate = e->bitrate;
	bits(CODEC_CONTROL, 0x1E, 0);
	wr(mfc + CODEC_TYPE, e->codec | 1u << 16);
	wr(mfc + CONTEXT_MEM_ADDR, s->context.dva);
	wr(mfc + CONTEXT_MEM_SIZE, s->context.size);
	wr(mfc + D_CRC_CTRL, 0);
	if ((error = command(OPEN_INSTANCE, OPEN_INSTANCE, &e->error)) != 0) {
		return error;
	}
	s->id = rd(mfc + RET_INSTANCE_ID);
	s->instance = true;

	encoder_registers(s, e);
	wr(mfc + 0xF9EC, s->luma_stride);                       /* kept for the whole stream: later changes do nothing */
	wr(mfc + 0xF9F0, s->chroma_stride);
	encoder_out(s);
	wr(mfc + INSTANCE_ID, s->id);
	if ((error = command(SEQ_HEADER, SEQ_HEADER, &e->error)) != 0) {
		return error;
	}

	pictures = rd(mfc + 0xF890);
	s->scratch_size = (rd(mfc + 0xF894) + 255) & ~255u;
	luma = ((e->width + 63) & ~63u) * ((e->height + 31) & ~31u) + 128;
	chroma = ((e->width + 63) & ~63u) * ((e->height + 31) & ~31u) / 2 + 128;
	luma = (MAX(luma, rd(mfc + 0xF898)) + 63) & ~63u;
	chroma = (MAX(chroma, rd(mfc + 0xF89C)) + 63) & ~63u;
	/* (mfc_utils.h ENC_V100_HEVC_ME_SIZE, ENC_V100_H264_ME_SIZE) */
	motion = hevc ? (lw + 3) * (lh + 3) * 32 + (lh * 128 + 2304) * (lw + 3) / 4 :
	    (mbw + 3) * (mbh + 3) * 8 + (mbw * mbh + 63) / 64 * 32 + (mbh * 64 + 2304) * (mbw + 7) / 8;
	motion = (motion + 255) & ~255u;
	if (pictures == 0 || pictures > 16 || s->scratch_size > (64u << 20) || luma > (64u << 20) || chroma > (64u << 20)) {
		return ENOTSUP;
	}
	if ((error = memory_make(&s->scratch, s->scratch_size)) != 0 ||
	    (error = memory_make(&s->mv, pictures * (luma + chroma + motion))) != 0) {
		return error;
	}
	wr(mfc + 0xF98C, s->scratch.dva);
	wr(mfc + 0xF990, s->scratch_size);
	at = s->mv.dva;
	for (uint32_t i = 0; i < pictures; i++) {
		wr(mfc + 0xF8C0 + 4 * i, at);
		wr(mfc + 0xF904 + 4 * i, at + luma);
		wr(mfc + 0xF948 + 4 * i, at + luma + chroma);
		at += luma + chroma + motion;
	}
	wr(mfc + 0xF994, s->scratch.dva);
	wr(mfc + 0xF998, s->scratch.dva);
	wr(mfc + INSTANCE_ID, s->id);
	if ((error = command(INIT_BUFFERS, INIT_BUFFERS, &e->error)) != 0) {
		return error;
	}
	s->ready = true;
	return 0;
}

static int
encode(struct mfc_session *s, struct hakios_mfc_encode *e)
{
	struct slot *t = NULL;
	uint64_t began, ns;
	int error;

	if (!s->ready || s->dead || !s->encoder) {
		return s->dead ? EIO : EBUSY;
	}
	if ((error = source_fill(s, e->surface, &t)) != 0) {
		return error;
	}
	speed_begin(s);
	FlushPoC_DcacheRegion(t->surface.address, t->surface.size);
	wr(mfc + 0xF9E0, t->luma);
	wr(mfc + 0xF9E4, t->chroma);
	wr(mfc + 0xF9E8, 0);
	wr(mfc + 0xF9EC, s->luma_stride);
	wr(mfc + 0xF9F0, s->chroma_stride);
	encoder_out(s);
	wr(mfc + 0xFA10, 0);
	wr(mfc + 0xFA14, 0);
	wr(mfc + 0xFA18, 0);
	bits(0xFA68, 0xFFFF, MIN(MAX(e->delta, 1u), 10000u));
	wr(mfc + 0xFA1C, e->key ? 1 : 0);
	if (e->bitrate != 0 && e->bitrate != s->bitrate) {
		s->bitrate = e->bitrate;
		wr(mfc + 0xFA24, e->bitrate);
		wr(mfc + 0xFA04, 1u << 2);
	} else {
		wr(mfc + 0xFA04, 0);
	}
	wr(mfc + 0xFA30, e->tag);
	wr(mfc + TIMEOUT_VALUE, 200000000);
	wr(mfc + INSTANCE_ID, s->id);

	began = mach_absolute_time();
	error = command(NAL_START, 0, &e->error);
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
	load_ns += ns;
	e->microseconds = (uint32_t)(ns / 1000);
	e->length = e->type = 0;
	e->status = answer;
	if (!running) {
		return error;
	}
	if (error != 0) {
		s->errors++;
		e->status = HAKIOS_MFC_REFUSED;
		return 0;
	}
	s->pictures++;
	s->nanoseconds += ns;
	e->length = rd(mfc + 0xFA80);
	e->type = rd(mfc + 0xFA84) & 0xF;
	if (e->length > s->stream.size) {
		return EIO;
	}
	if (e->length > e->out_size) {
		return ENOSPC;
	}
	FlushPoC_DcacheRegion(s->stream.va, e->length);
	return copyout((void *)s->stream.va, e->out, e->length);
}

/* ---- the device ---- */

static int
mfc_clone(__unused dev_t dev, int action)
{
	static uint64_t given_at[SESSIONS + 1];
	int got = -1, again = 0;

	if (action != DEVFS_CLONE_ALLOC) {
		return 0;
	}
	lck_mtx_lock(&mfc_lock);
	for (int i = 1; i <= SESSIONS && got < 0; i++) {
		if (!minor_taken[i]) {
			got = i;
		}
	}
	/* (a lookup no open followed keeps its minor: with none left, the one longest given and not open; see kb_clone) */
	for (int i = 1; i <= SESSIONS && got < 0; i++) {
		if (sessions[i] == NULL && (again == 0 || given_at[i] < given_at[again])) {
			again = i;
		}
	}
	if (got < 0 && again != 0) {
		got = again;
	}
	if (got > 0) {
		minor_taken[got] = true;
		given_at[got] = mach_absolute_time();
	}
	lck_mtx_unlock(&mfc_lock);
	return got;
}

static int
mfc_open(dev_t dev, __unused int flags, __unused int type, struct proc *p)
{
	const int m = minor(dev);
	struct mfc_session *s;

	if (m <= 0 || m > SESSIONS) {
		return ENXIO;
	}
	s = kalloc_type(struct mfc_session, Z_WAITOK | Z_ZERO);
	s->open = true;
	s->pid = proc_pid(p);
	lck_mtx_lock(&mfc_lock);
	if (sessions[m] != NULL) {
		lck_mtx_unlock(&mfc_lock);
		kfree_type(struct mfc_session, s);
		return EBUSY;
	}
	sessions[m] = s;
	minor_taken[m] = true;
	opened++;
	lck_mtx_unlock(&mfc_lock);
	return 0;
}

static int
mfc_close(dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	const int m = minor(dev);
	struct mfc_session *s;

	if (m <= 0 || m > SESSIONS) {
		return ENXIO;
	}
	lck_mtx_lock(&mfc_lock);
	if ((s = sessions[m]) != NULL) {
		session_end(s);
		sessions[m] = NULL;
	}
	minor_taken[m] = false;
	lck_mtx_unlock(&mfc_lock);
	if (s != NULL) {
		kfree_type(struct mfc_session, s);
	}
	return 0;
}

static int
mfc_ioctl(dev_t dev, u_long cmd, caddr_t data, __unused int flags, __unused struct proc *p)
{
	const int m = minor(dev);
	struct mfc_session *s;
	int error;

	if (m <= 0 || m > SESSIONS) {
		return ENXIO;
	}
	lck_mtx_lock(&mfc_lock);
	if ((s = sessions[m]) == NULL) {
		error = ENXIO;
	} else if (cmd == HAKIOS_MFC_HEADER) {
		error = header(s, (void *)data);
	} else if (cmd == HAKIOS_MFC_BUFFERS) {
		error = buffers(s, (void *)data);
	} else if (cmd == HAKIOS_MFC_DECODE) {
		error = decode(s, (void *)data);
	} else if (cmd == HAKIOS_MFC_ENCODER) {
		error = encoder(s, (void *)data);
	} else if (cmd == HAKIOS_MFC_ENCODE) {
		error = encode(s, (void *)data);
	} else {
		error = ENOTTY;
	}
	lck_mtx_unlock(&mfc_lock);
	return error;
}

static const struct cdevsw mfc_cdevsw = {
	.d_open = mfc_open, .d_close = mfc_close, .d_read = eno_rdwrt, .d_write = eno_rdwrt, .d_ioctl = mfc_ioctl,
	.d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static int
mfc_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char line[900];
	size_t n;

	if (mfc == 0) {
		return ENXIO;
	}
	lck_mtx_lock(&mfc_lock);
	n = (size_t)scnprintf(line, sizeof(line), "%s fw %#x boots %u opened %u interrupts %u timeouts %u last error %#x clock %u MIF %u",
	    running ? "up" : "not started", firmware_version, boots, opened, interrupts, timeouts, last_error, khz / 1000, mif_khz / 1000);
	for (int i = 1; i <= SESSIONS && n < sizeof(line) - 120; i++) {
		const struct mfc_session *s = sessions[i];

		if (s != NULL) {
			n += (size_t)scnprintf(line + n, sizeof(line) - n, "; pid %d codec %u %ux%u %u bit: %llu pictures, %llu us each, %llu with errors%s",
			    s->pid, s->codec, s->width, s->height, s->depth, s->pictures,
			    s->pictures ? s->nanoseconds / s->pictures / 1000 : 0, s->errors, s->dead ? " (dead)" : "");
		}
	}
	lck_mtx_unlock(&mfc_lock);
	return sysctl_io_string(req, line, sizeof(line), 0, NULL);
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, mfc, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, mfc_sysctl, "A", "the video decoder and encoder");

void hakios_zuma_mfc_init(void);

void
hakios_zuma_mfc_init(void)
{
	int32_t enabled = 0;
	vm_offset_t table = 0;
	int major;

	if (!PE_parse_boot_argn("mfc", &enabled, sizeof(enabled)) || enabled <= 0) {
		return;
	}
	if (!hakios_zuma_pd_is_on("MFC")) {
		printf("zuma-mfc: its power domain is off\n");
		return;
	}
	if (kmem_alloc_contig(kernel_map, &table, L1_ENTRIES * sizeof(l1[0]), L1_ENTRIES * sizeof(l1[0]) - 1, 0,
	    (ppnum_t)((L1_ENTRIES * sizeof(l1[0]) - 1) >> PAGE_SHIFT), KMA_KOBJECT | KMA_ZERO, VM_KERN_MEMORY_BSD) != KERN_SUCCESS) {
		printf("zuma-mfc: no memory for its page table\n");
		return;
	}
	l1 = (uint32_t *)table;
	FlushPoC_DcacheRegion(table, L1_ENTRIES * sizeof(l1[0]));
	l2 = kalloc_data((DVA_HIGH >> 20) * sizeof(l2[0]), Z_WAITOK | Z_ZERO);
	slow_down = thread_call_allocate(speed_idle, NULL);
	sysmmu = ml_io_map(SYSMMU_PHYS, 0x10000);
	s2mpu = ml_io_map(S2MPU_PHYS, 0x10000);
	mfc = ml_io_map(MFC_PHYS, 0x10000);
	if (l2 == NULL || slow_down == NULL || !sysmmu || !s2mpu || !mfc) {
		mfc = 0;
		return;
	}
	if (gic_v3_spi_attach(INTID, false, interrupt, NULL) != KERN_SUCCESS) {
		printf("zuma-mfc: interrupt %u is taken\n", INTID);
		mfc = 0;
		return;
	}
	if ((major = cdevsw_add(-1, &mfc_cdevsw)) < 0 ||
	    devfs_make_node_clone(makedev(major, 0), DEVFS_CHAR, 501 /* mobile */, GID_WHEEL, 0600, mfc_clone, "hakios-mfc") == NULL) {
		printf("zuma-mfc: no /dev/hakios-mfc\n");
		return;
	}
	speed_set(100000, 0);
	printf("zuma-mfc: /dev/hakios-mfc: SysMMU %#x, %u translators\n", rd(sysmmu + 0x34), rd(sysmmu + 0x3004) & 0xffff);
}

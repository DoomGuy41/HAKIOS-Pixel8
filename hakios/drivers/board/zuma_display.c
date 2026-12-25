/*
 * zuma_display.c: the Pixel 8's panel at 120 Hz.
 *
 * ABL leaves the display running: DECON0 (0x19470000) sends the boot framebuffer to the panel (google-bigsurf, a
 * command-mode DSI panel) at every TE pulse of the panel's, which WinOnP8's UEFI (ShibaDisplayDxe) switched to the
 * hardware TE trigger. So the panel's own rate is the screen's rate, and it is a DCS setting of the panel's
 * (panel-google-bigsurf.c bigsurf_change_frequency): two short writes to DSIM0 (0x19440000) give 120 Hz, four give
 * 60 again. The DCS path is exynos_drm_dsim.c's single-command one, as WinOnP8's Windows driver does it
 * (win/gpu/disp.c, verified there at 120 Hz on real VSync): payload words, the header, then wait for the header FIFO
 * to drain.
 *
 *   boot-arg panel_hz=120         at boot (60: leave it, the default)
 *   sysctl kern.hakios.panel_hz   the rate asked for; write 60 or 120 to change it
 *   sysctl kern.hakios.panel_te_hz the rate measured from DECON0's TE counter over 250 ms
 *
 * The brightness: Darwin's slider (hw.backlight.*, bsd/dev/board/backlight.c, boot-arg backlight=2) comes here
 * (hakios_backlight_set_external) as a level of 0 to 1000 and goes to the panel as DCS set_display_brightness (0x51,
 * two bytes, most significant first) of the value Android's slider gives at that position: brt_dbv below, made by
 * WinOnP8's win/disp/mkbrt.py from the panel's calibration (SettingsLib's slider curve, the display's manual maximum,
 * google-bigsurf's brightness-to-DBV table; 1 to 3407, high brightness mode left out). Dark (the display off) is 0.
 *
 * The rate the window server is told is the framebuffer service's (boot-arg fb_hz, MiniIOMobileFramebuffer.cpp):
 * tools/features.sh sets both.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <mach/vm_param.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern void IOSleep(unsigned int milliseconds);
void hakios_zuma_display_init(void);
bool hakios_zuma_scanout_available(void);
bool hakios_zuma_scanout_start(uint64_t fb_phys, uint32_t panel_w, uint32_t panel_h);
void hakios_zuma_scanout_flip(uint32_t pa, uint32_t w, uint32_t h, uint32_t stride, uint32_t swap, uint64_t wanted);
extern void hakios_fb_swap_shown(uint32_t swap, uint64_t at, uint64_t refresh, uint64_t asked);   /* iokit/Kernel/MiniIOMobileFramebuffer.cpp */
bool hakios_zuma_scanout_settle(uint32_t *err_out);
void hakios_zuma_scanout_quiesce(void);
bool hakios_zuma_vblank_info(uint64_t *last, uint64_t *period);
void hakios_zuma_display_power(bool on);
bool hakios_zuma_display_dark(void);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void *parameter, integer_t priority,
    thread_t *new_thread);
#include "board.h"

#define DECON0_PA               0x19470000u
#define DSIM0_PA                0x19440000u
#define DMA_L0_PA               0x19900000u
#define DPP0_PA                 0x19930000u
#define SCL_COEF_PA             0x19940000u
#define SRAMC_L0_PA             0x19950000u
#define HDR_COMM_L0_PA          0x19960000u

#define DECON_FRAME_COUNT       0x0004
#define DECON_TRIG_CON          0x0030
#define HW_TRIG_EN              (1u << 0)
#define HW_TRIG_MASK_DECON      (1u << 4)
#define DECON_HW_TE_CNT         0x0038
#define DECON_SHD_REG_UP_REQ    0x0050
#define SHD_UP_WIN5             (1u << 5)
#define SHD_UP_GLOBAL           (1u << 31)

#define RDMA_ENABLE             0x0000
#define RDMA_IRQ                0x0004
#define RDMA_FRAME_DONE         (1u << 16)
#define RDMA_OP_STATUS          (1u << 2)
#define RDMA_IN_CTRL_0          0x0008
#define RDMA_SRC_WIDTH          0x0010
#define RDMA_SRC_HEIGHT         0x0014
#define RDMA_SRC_OFFSET         0x0018
#define RDMA_IMG_SIZE           0x001C
#define RDMA_BASEADDR_P0        0x0040
#define RDMA_SHD_BASEADDR_P0    0x0440
#define RDMA_CONFIG_ERR_STATUS  0x0740
#define IDMA_ERR_IRQ_MASK       ((1u << 27) | (1u << 26) | (1u << 24) | (1u << 23) | (1u << 21) | (1u << 19) | (1u << 17))

#define DPP_COM_VERSION         0x0000
#define DPP_VERSION_ZUMA        0x07020000u
#define DPP_COM_IRQ_STATUS      0x0018
#define DPP_COM_CFG_ERR_STATUS  0x001C
#define DPP_CFG_ERROR_IRQ       (1u << 1)
#define DPP_COM_IMG_SIZE        0x003C
#define DPP_COM_SCL_CTRL        0x0080
#define DPP_COM_SCL_SCALED_SIZE 0x0084
#define DPP_COM_SCL_H_RATIO     0x0088
#define DPP_COM_SCL_V_RATIO     0x008C
#define DPP_COM_SCL_HPOSITION   0x0090
#define DPP_COM_SCL_VPOSITION   0x0094

#define SRAMC_L_COM_MODE_REG    0x0010
#define SRAMC_L_COM_DST_POS_REG 0x0014
#define SRAMC_SCL_ENABLE        (1u << 12)
#define SRAMC_SCL_ALPHA_ENABLE  (1u << 13)

#define LSI_COMM_SIZE           0x0020

#define DSIM_INTSRC             0x0050
#define DSIM_PKTHDR             0x0058
#define DSIM_PAYLOAD            0x005C
#define DSIM_FIFOCTRL           0x0068
#define FIFOCTRL_FULL_PH        (1u << 11)
#define FIFOCTRL_EMPTY_PH       (1u << 10)
#define FIFOCTRL_FULL_PL        (1u << 9)
#define INTSRC_PH_EMPTY         (1u << 28)
#define INTSRC_PL_EMPTY         (1u << 29)

static volatile uint8_t *decon, *dsim;
static volatile uint8_t *dma_l0, *dpp0, *scl_coef, *sramc_l0, *hdr_comm_l0;
static lck_grp_t *zd_grp;
static lck_mtx_t *zd_lock;
static uint32_t zd_hz = 60;             /* the rate last set (60: ABL's) */
static uint32_t zd_dbv;                 /* the brightness last asked for (0: none yet, or dark) */
/*
 * The brightness asked for goes to the panel from the refresh thread, right after a readout. Sent by whoever asked, under
 * zd_lock, it waited for the link to be free between two readouts, and the next frame waited for the lock: 84 changes held
 * frames for 100 ms in all, up to 7.2 ms one (2026-12-25); now none.
 */
static bool zd_dbv_new;
static uint32_t zd_dbv_aside = 1, zd_dbv_asked, zd_dbv_sent;
static uint32_t zd_lock_waited, zd_lock_most;   /* us frames waited for zd_lock (hakios_zuma_scanout_flip()): all, the longest */

/* Exynos DPP0 8-tap horizontal and 4-tap vertical polyphase filter coefficients (cal_common/exynos_dpp_coef.h,
 * first 9 phases; hardware mirrors phases 9..15). Covers upscaling (sel 0) and downscaling up to 1.6x (sel 1..3). */
static const int16_t dpp_h_coef_8t[4][9][8] = {
	{ /* Ratio <= 1.0 (8:8, upscaling) */
		{  0,  0,   0, 512,   0,   0,  0,  0 },
		{ -2,  8, -25, 509,  30,  -9,  2, -1 },
		{ -4, 14, -46, 499,  64, -19,  5, -1 },
		{ -5, 20, -62, 482, 101, -30,  8, -2 },
		{ -6, 23, -73, 458, 142, -41, 12, -3 },
		{ -6, 25, -80, 429, 185, -53, 15, -3 },
		{ -6, 26, -83, 395, 228, -63, 19, -4 },
		{ -6, 25, -82, 357, 273, -71, 21, -5 },
		{ -5, 23, -78, 316, 316, -78, 23, -5 },
	},
	{ /* 1.0 < Ratio <= 8:7 */
		{ 12, -32,  56, 444,  52, -32, 12,  0 },
		{  9, -24,  29, 445,  82, -39, 13, -3 },
		{  7, -16,   6, 438, 112, -46, 14, -3 },
		{  5,  -9, -14, 426, 144, -52, 15, -3 },
		{  3,  -3, -30, 410, 177, -58, 16, -3 },
		{  2,   2, -43, 390, 211, -63, 16, -3 },
		{  1,   7, -53, 365, 244, -66, 16, -2 },
		{  0,  10, -60, 338, 277, -66, 15, -2 },
		{ -1,  13, -65, 309, 309, -65, 13, -1 },
	},
	{ /* 8:7 < Ratio <= 8:6 */
		{  8, -44, 100, 384, 100, -44,  8,  0 },
		{  9, -40,  77, 382, 123, -47,  8,  0 },
		{  8, -36,  57, 377, 147, -49,  7,  1 },
		{  8, -32,  38, 369, 171, -49,  5,  2 },
		{  8, -27,  20, 358, 196, -48,  3,  2 },
		{  7, -22,   5, 344, 221, -47,  1,  3 },
		{  7, -18,  -9, 329, 245, -43, -2,  3 },
		{  5, -13, -20, 310, 268, -37, -5,  4 },
		{  5,  -9, -30, 290, 290, -30, -9,  5 },
	},
	{ /* 8:6 < Ratio <= 8:5 */
		{ -3, -31, 130, 320, 130, -31,  -3,  0 },
		{ -3, -32, 113, 319, 147, -29,  -6,  3 },
		{ -1, -33,  97, 315, 165, -26,  -8,  3 },
		{  0, -32,  81, 311, 182, -22, -11,  3 },
		{  1, -31,  66, 304, 199, -17, -13,  3 },
		{  2, -30,  52, 296, 216, -11, -16,  3 },
		{  2, -28,  38, 286, 232,  -3, -18,  3 },
		{  3, -25,  26, 274, 247,   5, -21,  3 },
		{  3, -23,  15, 261, 261,  15, -23,  3 },
	},
};

static const int16_t dpp_v_coef_4t[4][9][4] = {
	{ /* Ratio <= 1.0 (8:8, upscaling) */
		{   0, 512,   0,   0 },
		{ -15, 508,  20,  -1 },
		{ -25, 495,  45,  -3 },
		{ -31, 473,  75,  -5 },
		{ -33, 443, 110,  -8 },
		{ -33, 408, 148, -11 },
		{ -31, 367, 190, -14 },
		{ -27, 324, 234, -19 },
		{ -23, 279, 279, -23 },
	},
	{ /* 1.0 < Ratio <= 8:7 */
		{  32, 448,  32,   0 },
		{  17, 446,  55,  -6 },
		{   3, 437,  79,  -7 },
		{  -7, 421, 107,  -9 },
		{ -14, 399, 138, -11 },
		{ -18, 373, 170, -13 },
		{ -20, 343, 204, -15 },
		{ -20, 310, 240, -18 },
		{ -19, 275, 275, -19 },
	},
	{ /* 8:7 < Ratio <= 8:6 */
		{  61, 390,  61,   0 },
		{  46, 390,  83,  -7 },
		{  31, 383, 106,  -8 },
		{  19, 371, 130,  -8 },
		{   9, 356, 156,  -9 },
		{   2, 337, 183, -10 },
		{  -3, 315, 210, -10 },
		{  -7, 291, 238, -10 },
		{  -9, 265, 265,  -9 },
	},
	{ /* 8:6 < Ratio <= 8:5 */
		{  85, 341,  86,   0 },
		{  71, 341, 105,  -5 },
		{  56, 336, 124,  -4 },
		{  43, 328, 145,  -4 },
		{  32, 317, 166,  -3 },
		{  23, 304, 187,  -2 },
		{  16, 288, 209,  -1 },
		{   9, 271, 231,   1 },
		{   5, 251, 251,   5 },
	},
};

static bool zd_scanout_ok;
static uint32_t zd_panel_w, zd_panel_h, zd_fb_pa;
static uint32_t zd_cur_w, zd_cur_h, zd_cur_stride, zd_pending_pa;
static uint32_t zd_saved_dma[5];        /* SRC_WIDTH, SRC_HEIGHT, SRC_OFFSET, IMG_SIZE, BASEADDR_P0 */
static uint32_t zd_saved_dpp[7];        /* IMG_SIZE, SCL_CTRL, SCALED_SIZE, H_RATIO, V_RATIO, HPOS, VPOS */
static uint32_t zd_saved_sramc[2];      /* MODE_REG, DST_POS_REG */
static uint32_t zd_saved_hdr_size;

static bool zd_vblank_started, zd_vblank_stop, zd_vblank_ready;
static uint64_t zd_vblank_at, zd_vblank_period, zd_vblank_count;
/*
 * The time the frame was made for (0: none given). It is not shown a refresh before that (kern.hakios.fb_hold): with three buffers a
 * frame is ready one or two refreshes ahead, and shown as soon as it was, the picture ran ahead and fell back with every frame that
 * took the GPU longer.
 */
static uint64_t zd_flip_wanted;
static uint32_t zd_hold = 1, zd_held;
static uint64_t zd_vblank_phase;        /* zd_vblank_at without the jitter of this thread's wakeups */
static uint32_t zd_vblank_rate;
static uint64_t zd_last_apply, zd_flip_frame = ~0ull;
static uint32_t zd_flips, zd_flips_replaced, zd_forced_flips;
static bool zd_flip_valid, zd_shot_hold;
static uint32_t zd_flip_pa, zd_flip_w, zd_flip_h, zd_flip_stride, zd_flip_swap;
static uint64_t zd_flip_asked;
static uint32_t zd_want_on = 1, zd_sent_on = 1;
static bool zd_panel_asleep;
static uint32_t zd_sleep_mode, zd_sleeps, zd_wakes;

/*
 * Always-on display (boot-arg aod): the panel's low power mode, as Linux's exynos_panel_set_lp_mode(). 0 off, 1 at 10 nits,
 * 2 at 50. The panel then refreshes itself at 30 Hz from its own memory and DECON's trigger is masked: a frame goes out only
 * when there is a new one.
 */
#define ZD_AOD_HZ       30
static uint32_t zd_aod_arg, zd_aod_want, zd_aod;
static bool zd_aod_auto;                /* asked for by the window server: the brightness goes by hw.backlight's */
static uint32_t zd_lit_hz = 60;         /* the rate to go back to */
/*
 * The always-on picture's light goes by the light around the phone (hakios_zuma_aod_light(), each reading of the sensor), not by
 * the brightness the screen had: at under 1 lux it took the panel's 50 nits. The panel's number in this mode is proportional to
 * the light (Linux's two: 0x333 at 10 nits, 0xFFE at 50). In a pocket or face down (hakios_zuma_aod_cover(), the proximity
 * sensor) the panel is off, its memory kept. Both are sent by the refresh thread. kern.hakios.aod_light: percent.
 */
static const struct { uint32_t mlx, nits10, like; } zd_aod_curve[] = {        /* like: the DBV of the same light in the lit mode */
	{ 0, 15, 177 }, { 2000, 20, 202 }, { 10000, 40, 277 }, { 50000, 80, 380 }, { 200000, 150, 506 },
	{ 1000000, 300, 693 }, { 5000000, 500, 873 },
};
static uint32_t zd_aod_goal = 400, zd_aod_light, zd_aod_light_sent, zd_aod_like = 380;
static uint32_t zd_aod_percent = 100;
static bool zd_aod_cover, zd_aod_covered;
static bool zd_aod_sending;             /* the trigger is open for a frame */
static uint64_t zd_aod_opened;
static uint32_t zd_aod_frames, zd_aod_late;

/* Android's slider, 0 to 100, as the panel's numbers (WinOnP8 win/disp/brt_table.h) */
static const uint16_t brt_dbv[101] = {
	1, 2, 7, 16, 27, 42, 58, 77, 97, 119, 142, 166,
	190, 216, 242, 269, 296, 323, 351, 379, 407, 436, 464, 493,
	523, 552, 581, 611, 640, 670, 700, 729, 759, 789, 819, 849,
	879, 910, 940, 970, 1000, 1031, 1061, 1091, 1122, 1152, 1182, 1213,
	1243, 1274, 1305, 1336, 1368, 1401, 1436, 1472, 1509, 1547, 1587, 1628,
	1671, 1715, 1760, 1807, 1854, 1900, 1946, 1991, 2037, 2082, 2126, 2171,
	2216, 2260, 2304, 2347, 2391, 2434, 2478, 2521, 2564, 2607, 2650, 2693,
	2735, 2778, 2820, 2862, 2905, 2947, 2989, 3031, 3073, 3115, 3157, 3199,
	3241, 3282, 3324, 3366, 3407,
};


static uint32_t rd(volatile uint8_t *b, uint32_t o) { return *(volatile uint32_t *)(b + o); }
static void wr(volatile uint8_t *b, uint32_t o, uint32_t v) { *(volatile uint32_t *)(b + o) = v; }

static int
wait_fifo(uint32_t mask, uint32_t val, uint32_t us)
{
	for (uint32_t t = 0; t < us; t += 5) {
		if ((rd(dsim, DSIM_FIFOCTRL) & mask) == val) {
			return 0;
		}
		delay(5);
	}
	return ETIMEDOUT;
}

/* One DCS write: 1 byte a short write without a parameter (0x05), 2 with one (0x15), more a long write (0x39). */
static int
dcs(const uint8_t *b, uint32_t n)
{
	if (n == 0 || n > 64) {
		return EINVAL;
	}
	if (wait_fifo(FIFOCTRL_FULL_PH | FIFOCTRL_FULL_PL, 0, 20000)) {
		return EBUSY;
	}
	wr(dsim, DSIM_INTSRC, INTSRC_PH_EMPTY | INTSRC_PL_EMPTY);
	if (n <= 2) {
		wr(dsim, DSIM_PKTHDR, (n == 1 ? 0x05u : 0x15u) | ((uint32_t)b[0] << 8) | ((n == 2 ? (uint32_t)b[1] : 0) << 16));
	} else {
		for (uint32_t i = 0; i < n; i += 4) {
			uint32_t w = b[i] | (i + 1 < n ? (uint32_t)b[i + 1] << 8 : 0) | (i + 2 < n ? (uint32_t)b[i + 2] << 16 : 0) |
			    (i + 3 < n ? (uint32_t)b[i + 3] << 24 : 0);
			wr(dsim, DSIM_PAYLOAD, w);
		}
		wr(dsim, DSIM_PKTHDR, 0x39u | ((n & 0xFF) << 8) | ((n >> 8) << 16));
	}
	return wait_fifo(FIFOCTRL_EMPTY_PH, FIFOCTRL_EMPTY_PH, 50000);
}

/* bigsurf_change_frequency (not in high brightness mode, which nothing here sets) */
static int
panel_rate(uint32_t hz)
{
	static const uint8_t a120[] = { 0x2F, 0x00 }, b120[] = { 0x26, 0x00 };
	static const uint8_t a60[] = { 0x2F, 0x30 }, b60[] = { 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x00 }, c60[] = { 0x6F, 0xB0 },
	    d60[] = { 0xBA, 0x41 };
	int r;

	if (hz == 120) {
		r = dcs(a120, 2);
		r = r ? r : dcs(b120, 2);
	} else if (hz == 60) {
		r = dcs(a60, 2);
		r = r ? r : dcs(b60, sizeof(b60));
		r = r ? r : dcs(c60, 2);
		r = r ? r : dcs(d60, 2);
	} else {
		return EINVAL;
	}
	if (r == 0) {
		zd_hz = hz;
	}
	return r;
}

static void
zd_trigger(bool open)
{
	uint32_t v = rd(decon, DECON_TRIG_CON) & ~(HW_TRIG_EN | HW_TRIG_MASK_DECON);

	wr(decon, DECON_TRIG_CON, v | (open ? HW_TRIG_EN : HW_TRIG_MASK_DECON));
}

static int
dcs_list(const uint8_t (*list)[8], uint32_t n)          /* each: its length, then its bytes */
{
	int r = 0;

	for (uint32_t i = 0; i < n && r == 0; i++) {
		r = dcs(&list[i][1], list[i][0]);
	}
	return r;
}

/* The trigger opened for one frame; the refresh thread closes it when that has gone out. Lock held. */
static void
zd_aod_open(uint64_t now)
{
	if (!zd_aod_sending) {
		wr(dma_l0, RDMA_IRQ, RDMA_FRAME_DONE);
		zd_aod_opened = now;
		zd_aod_sending = true;
		zd_trigger(true);
	}
}

/* bigsurf_lp_cmds and its two brightnesses; bigsurf_set_nolp_mode. Lock held, no frame on the link. */
static int
zd_aod_send_light(void)
{
	const uint8_t page[2] = { 0x6F, 0x04 }, dbv[3] = { 0x51, (uint8_t)(zd_aod_light >> 8), (uint8_t)zd_aod_light };
	int r = dcs(page, 2);

	r = r ? r : dcs(dbv, 3);
	if (r == 0) {
		zd_aod_light_sent = zd_aod_light;
	}
	return r;
}

/* a reading of the light sensor: the first of an always-on picture counts at once, the others move it a quarter of the way */
void hakios_zuma_aod_light(uint32_t mlx);
void
hakios_zuma_aod_light(uint32_t mlx)
{
	const uint32_t n = sizeof(zd_aod_curve) / sizeof(zd_aod_curve[0]);
	uint32_t i = 0, nits10 = zd_aod_curve[n - 1].nits10, like = zd_aod_curve[n - 1].like;

	while (i + 1 < n && mlx >= zd_aod_curve[i + 1].mlx) {
		i++;
	}
	if (i + 1 < n) {
		const uint64_t part = mlx - zd_aod_curve[i].mlx, whole = zd_aod_curve[i + 1].mlx - zd_aod_curve[i].mlx;

		nits10 = zd_aod_curve[i].nits10 + (uint32_t)((zd_aod_curve[i + 1].nits10 - zd_aod_curve[i].nits10) * part / whole);
		like = zd_aod_curve[i].like + (uint32_t)((zd_aod_curve[i + 1].like - zd_aod_curve[i].like) * part / whole);
	}
	zd_aod_goal = MIN(MAX(nits10 * 0x333 / 100 * MIN(zd_aod_percent, 400) / 100, 8), 0xFFE);
	zd_aod_like = like;
	if (zd_aod == 0) {
		zd_aod_light = zd_aod_goal;
	} else {
		const int32_t to = (int32_t)zd_aod_goal - (int32_t)zd_aod_light;

		zd_aod_light += to / 4 != 0 ? to / 4 : to;
	}
}

/* something over the screen */
void hakios_zuma_aod_cover(bool covered);
void
hakios_zuma_aod_cover(bool covered)
{
	zd_aod_cover = covered;
}

static int
zd_aod_enter(uint32_t level)
{
	static const uint8_t in[][8] = { { 6, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x00 }, { 2, 0xC0, 0x54 }, { 2, 0x53, 0x20 },
		{ 1, 0x39 }, { 2, 0x5A, 0x04 } };
	static const uint8_t low[][8] = { { 2, 0x6F, 0x04 }, { 3, 0x51, 0x03, 0x33 } };
	static const uint8_t high[][8] = { { 2, 0x6F, 0x04 }, { 3, 0x51, 0x0F, 0xFE } };
	int r = zd_aod == 0 ? dcs_list(in, 5) : 0;

	r = r ? r : zd_aod_auto ? zd_aod_send_light() : dcs_list(level >= 2 ? high : low, 2);
	if (r == 0) {
		if (zd_aod == 0) {
			zd_lit_hz = zd_hz;
			zd_hz = ZD_AOD_HZ;
		}
		zd_aod = level;
	}
	return r;
}

static int
zd_aod_leave(void)
{
	static const uint8_t out[][8] = { { 6, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x00 }, { 2, 0xC0, 0x54 }, { 1, 0x38 }, { 2, 0x5A, 0x04 } };
	const uint8_t dbv[3] = { 0x51, (uint8_t)(zd_dbv >> 8), (uint8_t)zd_dbv };
	int r = dcs_list(out, 4);

	if (zd_aod_covered) {
		const uint8_t light = 0x29;

		r = r || !zd_sent_on ? r : dcs(&light, 1);
		zd_aod_covered = zd_aod_cover = false;
	}
	r = r ? r : panel_rate(zd_lit_hz);
	r = r ? r : dcs(dbv, 3);
	if (r == 0) {
		zd_aod = 0;
		zd_aod_sending = false;
		zd_trigger(true);
	}
	return r;
}

/*
 * The panel's second TE output (TE2) goes to the light and proximity sensor under the screen (TMD3719), which measures between the
 * panel's emission pulses: Linux's bigsurf_update_te2(), lines 0 to 32. For zuma_usf.c, with the state it tells the sensor hub.
 */
bool hakios_display_te2(void);
bool
hakios_display_te2(void)
{
	static const uint8_t line[] = { 0x44, 0x00, 0x00 }, on[] = { 0x35, 0x00, 0x20 };
	int r;

	if (dsim == NULL || zd_lock == NULL) {
		return false;
	}
	lck_mtx_lock(zd_lock);
	r = dcs(line, sizeof(line));
	r = r ? r : dcs(on, sizeof(on));
	lck_mtx_unlock(zd_lock);
	return r == 0;
}

/* hw.backlight's level (0 to 1000; 0xffffffff: dark) to the panel */
void hakios_backlight_set_external(bool (*set)(uint32_t level), const char *name);
static bool
zd_brightness(uint32_t level)
{
	uint32_t dbv;
	uint8_t c[3];
	int r;

	if (level == 0xffffffffu) {
		dbv = 0;
	} else {
		uint32_t at = MIN(level, 1000u), i = at / 10, part = at % 10;

		dbv = i >= 100 ? brt_dbv[100] : brt_dbv[i] + ((uint32_t)(brt_dbv[i + 1] - brt_dbv[i]) * part + 5) / 10;
	}
	c[0] = 0x51;
	c[1] = (uint8_t)(dbv >> 8);
	c[2] = (uint8_t)dbv;
	lck_mtx_lock(zd_lock);
	zd_dbv_asked++;
	if (zd_dbv_aside && zd_scanout_ok && zd_vblank_ready) {
		zd_dbv = dbv;
		zd_dbv_new = true;
		r = 0;
	} else {
		r = zd_aod ? 0 : dcs(c, 3);     /* (always-on: sent when the panel leaves that mode) */
		if (r == 0) {
			zd_dbv = dbv;
			zd_dbv_new = false;
			zd_dbv_sent++;
		}
	}
	lck_mtx_unlock(zd_lock);
	{
		static uint32_t told;

		if (told++ < 8) {
			printf("zdisp: brightness level %u -> DBV %u: %s\n", level, dbv, r == 0 ? "sent" : "NOT sent");
		}
	}
	return r == 0;
}

/* the panel's TE pulses a second, over 250 ms, and DECON0's frames sent in that time */
static uint32_t
te_hz(uint32_t *frames_hz)
{
	uint32_t te0 = rd(decon, DECON_HW_TE_CNT), f0 = rd(decon, DECON_FRAME_COUNT), te1, f1;
	uint64_t t0 = mach_absolute_time(), ns;

	IOSleep(250);
	te1 = rd(decon, DECON_HW_TE_CNT);
	f1 = rd(decon, DECON_FRAME_COUNT);
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	if (ns == 0) {
		return 0;
	}
	if (frames_hz != NULL) {
		*frames_hz = (uint32_t)(((uint64_t)(f1 - f0) * NSEC_PER_SEC + ns / 2) / ns);
	}
	/* HW_TE_CNT holds two 16-bit counters (CNT_B[31:16], CNT_A[15:0]); use CNT_A modulo 65536 */
	return (uint32_t)(((uint64_t)((te1 - te0) & 0xffffu) * NSEC_PER_SEC + ns / 2) / ns);
}

static uint32_t
dpp_ratio_sel(uint32_t ratio)
{
	if (ratio <= (1u << 20)) {
		return 0;
	}
	if (ratio <= ((1u << 20) * 8u / 7u)) {
		return 1;
	}
	if (ratio <= ((1u << 20) * 8u / 6u)) {
		return 2;
	}
	return 3;
}

static void
zdisp_program_geom(uint32_t w, uint32_t h, uint32_t stride)
{
	uint32_t src_fw = stride / 4;
	bool scaled = (w != zd_panel_w || h != zd_panel_h);

	if (w == zd_cur_w && h == zd_cur_h && stride == zd_cur_stride) {
		return;
	}
	wr(dma_l0, RDMA_SRC_OFFSET, 0);
	wr(dma_l0, RDMA_SRC_WIDTH, src_fw);
	wr(dma_l0, RDMA_SRC_HEIGHT, h);
	wr(dma_l0, RDMA_IMG_SIZE, (h << 16) | w);

	wr(sramc_l0, SRAMC_L_COM_DST_POS_REG, ((zd_panel_h - 1u) << 16) | 0u);
	wr(sramc_l0, SRAMC_L_COM_MODE_REG, scaled ? (SRAMC_SCL_ENABLE | SRAMC_SCL_ALPHA_ENABLE) : 0u);

	wr(dpp0, DPP_COM_IMG_SIZE, (h << 16) | w);
	wr(dpp0, DPP_COM_SCL_SCALED_SIZE, (zd_panel_h << 16) | zd_panel_w);
	wr(dpp0, DPP_COM_SCL_HPOSITION, 0);
	wr(dpp0, DPP_COM_SCL_VPOSITION, 0);
	if (scaled) {
		uint32_t h_ratio = (uint32_t)(((uint64_t)w << 20) / zd_panel_w);
		uint32_t v_ratio = (uint32_t)(((uint64_t)h << 20) / zd_panel_h);
		uint32_t hs = dpp_ratio_sel(h_ratio), vs = dpp_ratio_sel(v_ratio);

		wr(dpp0, DPP_COM_SCL_H_RATIO, h_ratio & 0x7FFFFFu);
		wr(dpp0, DPP_COM_SCL_V_RATIO, v_ratio & 0x7FFFFFu);
		for (uint32_t i = 0; i < 9; i++) {
			for (uint32_t j = 0; j < 8; j++) {
				wr(scl_coef, 0x0090u + i * 4u + j * 0x24u, (uint32_t)(int32_t)dpp_h_coef_8t[hs][i][j] & 0x7FFu);
			}
			for (uint32_t j = 0; j < 4; j++) {
				wr(scl_coef, 0x0000u + i * 4u + j * 0x24u, (uint32_t)(int32_t)dpp_v_coef_4t[vs][i][j] & 0x7FFu);
			}
		}
		wr(dpp0, DPP_COM_SCL_CTRL, 1u); /* enable, coef_sel 0 */
	} else {
		wr(dpp0, DPP_COM_SCL_CTRL, 0u);
	}
	wr(hdr_comm_l0, LSI_COMM_SIZE, (zd_panel_h << 16) | zd_panel_w);

	zd_cur_w = w;
	zd_cur_h = h;
	zd_cur_stride = stride;
}

static uint64_t
zd_abs_us(uint64_t ticks)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(ticks, &ns);
	return ns / NSEC_PER_USEC;
}

void hakios_display_state(uint32_t *dbv, uint32_t *hz);
void
hakios_display_state(uint32_t *dbv, uint32_t *hz)
{
	*dbv = !zd_sent_on ? 0 : zd_aod && zd_aod_auto ? zd_aod_like : MAX(zd_dbv, 1);  /* 0: the panel is off */
	*hz = zd_hz;
}

/* the brightness asked for since the last one sent. Lock held, no frame on the link. */
static void
zd_send_dbv(void)
{
	const uint8_t dbv[3] = { 0x51, (uint8_t)(zd_dbv >> 8), (uint8_t)zd_dbv };

	if (zd_dbv_new && !zd_aod && dcs(dbv, 3) == 0) {
		zd_dbv_new = false;
		zd_dbv_sent++;
	}
}

static void
zd_power_commands(void)
{
	uint8_t command;
	int error = 0;

	if (zd_want_on == zd_sent_on) {
		return;
	}
	if (!zd_panel_asleep) {
		zd_send_dbv();
	}
	if (!zd_want_on) {
		command = 0x28;
		error = dcs(&command, 1);
		if (error != 0) {
			printf("zdisp: display off NOT sent (%d)\n", error);
			return;
		}
		zd_sent_on = 0;
		if (zd_aod) {
			(void)zd_aod_leave();
		}
		zd_aod_want = 0;
		printf("zdisp: panel dark (display off)\n");
		if (zd_sleep_mode) {
			delay_for_interval(17, NSEC_PER_MSEC);
			command = 0x10;
			error = dcs(&command, 1);
			if (error == 0) {
				zd_panel_asleep = true;
				zd_sleeps++;
				delay_for_interval(120, NSEC_PER_MSEC);
				printf("zdisp: panel asleep (%u times)\n", zd_sleeps);
			} else {
				printf("zdisp: sleep in NOT sent (%d)\n", error);
			}
		}
		return;
	}
	if (zd_panel_asleep) {
		command = 0x11;
		error = dcs(&command, 1);
		if (error != 0) {
			printf("zdisp: sleep out NOT sent (%d)\n", error);
			return;
		}
		delay_for_interval(120, NSEC_PER_MSEC);
		zd_panel_asleep = false;
		zd_wakes++;
		printf("zdisp: panel awake (%u times)\n", zd_wakes);
		zd_send_dbv();
	}
	command = 0x29;
	error = dcs(&command, 1);
	if (error != 0) {
		printf("zdisp: display on NOT sent (%d)\n", error);
		return;
	}
	zd_sent_on = 1;
	printf("zdisp: panel lit (display on)\n");
}

/*
 * The refresh seen at NOW put on the panel's beat: the beat moves by an eighth of what the sighting is off (this thread sees a
 * frame done up to a fraction of a millisecond after it was), or starts again where they are more than a quarter apart.
 */
static void
zd_vblank_beat(uint64_t now)
{
	int64_t off;

	if (zd_vblank_phase == 0 || now <= zd_vblank_phase) {
		zd_vblank_phase = now;
		return;
	}
	zd_vblank_phase += (now - zd_vblank_phase + zd_vblank_period / 2) / zd_vblank_period * zd_vblank_period;
	off = (int64_t)(now - zd_vblank_phase);
	if (off > (int64_t)(zd_vblank_period / 4) || off < -(int64_t)(zd_vblank_period / 4)) {
		zd_vblank_phase = now;
	} else {
		zd_vblank_phase += off / 8;
	}
}

static void
zd_vblank_main(__unused void *argument, __unused wait_result_t result)
{
	uint64_t after_abs, force_abs, idle_abs;

	nanoseconds_to_absolutetime(200 * NSEC_PER_USEC, &after_abs);
	nanoseconds_to_absolutetime(50 * NSEC_PER_MSEC, &force_abs);
	nanoseconds_to_absolutetime(NSEC_PER_SEC / zd_hz, &zd_vblank_period);
	zd_vblank_rate = zd_hz;
	zd_vblank_at = zd_last_apply = mach_absolute_time();
	zd_vblank_ready = true;
	wr(dma_l0, RDMA_IRQ, RDMA_FRAME_DONE);
	printf("zdisp: frame-done clock and deferred scanout started (%llu us a refresh)\n", zd_abs_us(zd_vblank_period));

	while (!zd_vblank_stop) {
		uint64_t now = mach_absolute_time(), previous = zd_vblank_at, delta, next;
		bool done = (rd(dma_l0, RDMA_IRQ) & RDMA_FRAME_DONE) != 0;
		bool busy = (rd(dma_l0, RDMA_ENABLE) & RDMA_OP_STATUS) != 0;
		bool pending, force = false, recent, hold;
		uint32_t shown = 0;
		uint64_t asked = 0;

		if (zd_vblank_rate != zd_hz) {
			zd_vblank_rate = zd_hz;
			nanoseconds_to_absolutetime(NSEC_PER_SEC / zd_hz, &zd_vblank_period);
			previous = zd_vblank_at = now;
			zd_vblank_phase = 0;
		}
		if (done) {
			wr(dma_l0, RDMA_IRQ, RDMA_FRAME_DONE);
			zd_vblank_at = now;
			zd_vblank_count++;
			delta = now - previous;
			if (delta > zd_vblank_period / 2 && delta < zd_vblank_period + zd_vblank_period / 2) {
				zd_vblank_period = (zd_vblank_period * 7 + delta) / 8;
			}
			zd_vblank_beat(now);
		} else if (now - zd_vblank_at > 4 * zd_vblank_period) {
			zd_vblank_at += (now - zd_vblank_at) / zd_vblank_period * zd_vblank_period;
		}

		idle_abs = zd_vblank_period / 4;
		recent = now - zd_vblank_at < idle_abs;

		lck_mtx_lock(zd_lock);
		if (zd_aod_sending) {
			const bool out = done && !zd_flip_valid && rd(dma_l0, RDMA_SHD_BASEADDR_P0) == zd_pending_pa;

			if (out || now - zd_aod_opened > 4 * force_abs) {
				zd_trigger(false);
				zd_aod_sending = false;
				zd_aod_frames += out;
				zd_aod_late += !out;
			}
		}
		hold = zd_flip_valid && !zd_aod && now + zd_vblank_period / 2 < zd_flip_wanted;

		zd_held += hold && done;
		pending = (zd_flip_valid && !hold) || zd_want_on != zd_sent_on || (zd_sent_on && zd_aod_want != zd_aod);
		if (pending && now - zd_last_apply > force_abs) {
			force = true;
		}
		/*
		 * (at any time between two readouts, not only right after one: the registers are shadows until the next readout, and a
		 * frame ready 3 ms after the last one waited a whole refresh more. The panel's commands keep to right after one: they
		 * share the link with the readout)
		 */
		if (!busy || force) {
			bool applied = false;

			if (zd_want_on != zd_sent_on && (done || recent || force)) {
				zd_power_commands();
				applied = true;
			}
			if (zd_sent_on && zd_want_on && zd_aod_want != zd_aod && (done || recent || force)) {
				const uint32_t to = zd_aod_want;
				const int e = to ? zd_aod_enter(to) : zd_aod_leave();

				if (e != 0) {
					zd_aod_want = zd_aod;
				} else if (to != 0) {
					zd_aod_open(now);       /* (the panel wants a frame after the change: refresh_on_lp) */
				}
				printf("zdisp: always-on %u: %s\n", to, e ? "NOT sent" : "set");
				applied = true;
			}
			if (zd_aod && zd_aod_auto && zd_sent_on && zd_aod_want == zd_aod && !zd_aod_sending) {
				if (zd_aod_cover != zd_aod_covered) {
					const uint8_t c = zd_aod_cover ? 0x28 : 0x29;

					if (dcs(&c, 1) == 0) {
						zd_aod_covered = c == 0x28;
						printf("zdisp: always-on %s\n", zd_aod_covered ? "covered: dark" : "uncovered: lit");
					}
				} else if (zd_aod_light != zd_aod_light_sent) {
					(void)zd_aod_send_light();
				}
			}
			if (zd_flip_valid && !hold && !zd_shot_hold && (done || zd_flip_frame != zd_vblank_count || force)) {
				zdisp_program_geom(zd_flip_w, zd_flip_h, zd_flip_stride);
				__asm__ volatile ("dsb sy" ::: "memory");
				wr(dma_l0, RDMA_BASEADDR_P0, zd_flip_pa);
				__asm__ volatile ("dsb sy" ::: "memory");
				wr(decon, DECON_SHD_REG_UP_REQ, rd(decon, DECON_SHD_REG_UP_REQ) | SHD_UP_WIN5 | SHD_UP_GLOBAL);
				__asm__ volatile ("dsb sy" ::: "memory");
				zd_flip_valid = false;
				if (zd_aod) {
					zd_aod_open(now);
				}
				zd_flip_frame = zd_vblank_count;
				zd_flips++;
				zd_forced_flips += force;
				shown = zd_flip_swap;
				asked = zd_flip_asked;
				applied = true;
			}
			if (applied) {
				zd_last_apply = now;
			}
			if (zd_dbv_new && zd_sent_on && done) {
				zd_send_dbv();
			}
		}
		pending = (zd_flip_valid && !hold) || zd_want_on != zd_sent_on || (zd_sent_on && zd_aod_want != zd_aod);
		lck_mtx_unlock(zd_lock);
		if (shown != 0) {
			/* (never a time still to come: CoreAnimation takes none) */
			extern void hakios_fb_swap_written(uint32_t swap, uint64_t at);

			hakios_fb_swap_written(shown, zd_last_apply);
			hakios_fb_swap_shown(shown, zd_vblank_phase != 0 ? MIN(zd_vblank_phase, now) : now, zd_vblank_count, asked);
		}

		if (pending && busy) {
			assert_wait_timeout((event_t)&zd_vblank_at, THREAD_UNINT, 100, NSEC_PER_USEC);
		} else if (zd_aod && (zd_aod_sending || pending)) {
			assert_wait_timeout((event_t)&zd_vblank_at, THREAD_UNINT, 1, NSEC_PER_MSEC);
		} else if (zd_aod || (zd_want_on == 0 && zd_sent_on == 0 && !pending)) {
			assert_wait_timeout((event_t)&zd_vblank_at, THREAD_UNINT, 100, NSEC_PER_MSEC);
		} else {
			now = mach_absolute_time();
			next = zd_vblank_at + zd_vblank_period + after_abs;
			/* (a held frame's turn begins during a readout: awake by then, to catch its end) */
			if (hold && zd_flip_wanted - zd_vblank_period / 2 < next) {
				next = zd_flip_wanted - zd_vblank_period / 2;
			}
			if (next <= now) {
				next = now + after_abs;
			}
			/* (critical: an ordinary timer may be put off by an eighth of its interval, a millisecond here) */
			assert_wait_deadline_with_leeway((event_t)&zd_vblank_at, THREAD_UNINT, TIMEOUT_URGENCY_SYS_CRITICAL, next, 0);
		}
		(void)thread_block(THREAD_CONTINUE_NULL);
	}
	zd_vblank_started = false;
	thread_wakeup((event_t)&zd_vblank_started);
}

static bool
zd_vblank_begin(void)
{
	thread_t thread;

	if (zd_vblank_started) {
		return true;
	}
	zd_vblank_stop = false;
	zd_vblank_ready = false;
	zd_vblank_started = true;
	if (kernel_thread_start_priority(zd_vblank_main, NULL, 93, &thread) != KERN_SUCCESS) {
		zd_vblank_started = false;
		printf("zdisp: could not start the frame-done thread\n");
		return false;
	}
	thread_set_thread_name(thread, "zdisp-vblank");
	thread_deallocate(thread);
	return true;
}

bool
hakios_zuma_vblank_info(uint64_t *last, uint64_t *period)
{
	if (!zd_vblank_started || !zd_vblank_ready || zd_vblank_stop || zd_vblank_period == 0) {
		return false;
	}
	if (last != NULL) {
		*last = zd_vblank_at;
	}
	if (period != NULL) {
		*period = zd_vblank_period;
	}
	return true;
}

extern void hakios_display_wake(int on);        /* iokit/Kernel/GenericARMPE.cpp */

void
hakios_zuma_display_power(bool on)
{
	if (zd_lock == NULL) {
		return;
	}
	lck_mtx_lock(zd_lock);
	zd_want_on = on ? 1u : 0u;
	lck_mtx_unlock(zd_lock);
	printf("zdisp: panel requested %s\n", on ? "lit" : "dark");
	thread_wakeup((event_t)&zd_vblank_at);
	hakios_display_wake(on);
}

bool
hakios_zuma_display_dark(void)
{
	return zd_want_on == 0 && zd_sent_on == 0;
}

uint32_t
zuma_display_flip_count(void)
{
	return zd_flips;
}

void
zuma_display_hold(int on)
{
	zd_shot_hold = on != 0;
}

int
zuma_display_settled(void)
{
	return !zd_flip_valid && rd(dma_l0, RDMA_SHD_BASEADDR_P0) == zd_pending_pa;
}

/*
 * One of the panel's buffers for the processor to READ. They lie below XNU's RAM (0xfac00000...; phystokv() panics on
 * them), so they are mapped here, cached, and what the cache holds of one is thrown away at each call: through the
 * uncached mapping a frame took 0.06 to 0.8 s to read, and the frames drawn into it meanwhile showed as black lines.
 */
const uint8_t *zuma_display_cached(uint64_t base, size_t size);
const uint8_t *
zuma_display_cached(uint64_t base, size_t size)
{
	extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
	extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
	static struct { uint64_t base; vm_offset_t va; vm_size_t size; } maps[16];
	unsigned i;

	for (i = 0; i < 16 && maps[i].va != 0 && (maps[i].base != base || maps[i].size < size); i++) {
		;
	}
	if (i == 16 || size == 0) {
		return NULL;
	}
	if (maps[i].va == 0) {
		maps[i].base = base;
		maps[i].size = size;
		maps[i].va = ml_io_map_unmappable((vm_offset_t)base, size, 0x2 /* VM_WIMG_DEFAULT */);
	}
	FlushPoC_DcacheRegion(maps[i].va, size);
	return (const uint8_t *)maps[i].va;
}

int
zuma_display_snapshot(const uint8_t **pixels, uint64_t *phys, uint32_t *width, uint32_t *height, uint32_t *row_bytes)
{
	extern vm_offset_t phystokv(uint64_t pa);
	extern unsigned long gPhysBase, gPhysSize;
	uint64_t base = rd(dma_l0, RDMA_SHD_BASEADDR_P0);

	if (!zd_scanout_ok || base == 0) {
		*phys = base;
		*width = *height = *row_bytes = 0;
		return ENXIO;
	}
	if (base >= gPhysBase && base < gPhysBase + gPhysSize) {
		*pixels = (const uint8_t *)phystokv(base);
	} else {
		*pixels = zuma_display_cached(base, (vm_size_t)zd_cur_stride * zd_cur_h);
		if (*pixels == NULL) {
			return ENXIO;
		}
	}
	*phys = base;
	*width = zd_cur_w;
	*height = zd_cur_h;
	*row_bytes = zd_cur_stride;
	return 0;
}

bool
hakios_zuma_scanout_available(void)
{
	uint32_t en = 1;
	const struct hakios_board *board = hakios_board();

	if (board == NULL || strcmp(board->name, "shiba") != 0) {
		return false;
	}
	(void)PE_parse_boot_argn("zdisp_scanout", &en, sizeof(en));
	return en != 0;
}

bool
hakios_zuma_scanout_start(uint64_t fb_phys, uint32_t panel_w, uint32_t panel_h)
{
	uint32_t base, ver;

	if (zd_lock == NULL) {
		zd_grp = lck_grp_alloc_init("zdisp", LCK_GRP_ATTR_NULL);
		zd_lock = lck_mtx_alloc_init(zd_grp, LCK_ATTR_NULL);
	}
	if (!hakios_zuma_scanout_available() || fb_phys == 0 || fb_phys >= 0x100000000ULL || panel_w == 0 || panel_h == 0) {
		return false;
	}
	if (decon == NULL) {
		decon = (volatile uint8_t *)ml_io_map(DECON0_PA, 0x1000);
	}
	if (dma_l0 == NULL) {
		dma_l0 = (volatile uint8_t *)ml_io_map(DMA_L0_PA, 0x1000);
		dpp0 = (volatile uint8_t *)ml_io_map(DPP0_PA, 0x1000);
		scl_coef = (volatile uint8_t *)ml_io_map(SCL_COEF_PA, 0x1000);
		sramc_l0 = (volatile uint8_t *)ml_io_map(SRAMC_L0_PA, 0x1000);
		hdr_comm_l0 = (volatile uint8_t *)ml_io_map(HDR_COMM_L0_PA, 0x1000);
	}
	if (!decon || !dma_l0 || !dpp0 || !scl_coef || !sramc_l0 || !hdr_comm_l0) {
		printf("zdisp: scanout: MMIO map failed\n");
		return false;
	}
	base = rd(dma_l0, RDMA_BASEADDR_P0);
	if (base != (uint32_t)fb_phys) {
		printf("zdisp: scanout: DMA_L0 fetches %#x, expected %#llx: off\n", base, (unsigned long long)fb_phys);
		return false;
	}
	ver = rd(dpp0, DPP_COM_VERSION);
	if (ver != DPP_VERSION_ZUMA) {
		printf("zdisp: scanout: DPP0 version %#x != %#x: off\n", ver, DPP_VERSION_ZUMA);
		return false;
	}
	zd_saved_dma[0] = rd(dma_l0, RDMA_SRC_WIDTH);
	zd_saved_dma[1] = rd(dma_l0, RDMA_SRC_HEIGHT);
	zd_saved_dma[2] = rd(dma_l0, RDMA_SRC_OFFSET);
	zd_saved_dma[3] = rd(dma_l0, RDMA_IMG_SIZE);
	zd_saved_dma[4] = base;
	zd_saved_dpp[0] = rd(dpp0, DPP_COM_IMG_SIZE);
	zd_saved_dpp[1] = rd(dpp0, DPP_COM_SCL_CTRL);
	zd_saved_dpp[2] = rd(dpp0, DPP_COM_SCL_SCALED_SIZE);
	zd_saved_dpp[3] = rd(dpp0, DPP_COM_SCL_H_RATIO);
	zd_saved_dpp[4] = rd(dpp0, DPP_COM_SCL_V_RATIO);
	zd_saved_dpp[5] = rd(dpp0, DPP_COM_SCL_HPOSITION);
	zd_saved_dpp[6] = rd(dpp0, DPP_COM_SCL_VPOSITION);
	zd_saved_sramc[0] = rd(sramc_l0, SRAMC_L_COM_MODE_REG);
	zd_saved_sramc[1] = rd(sramc_l0, SRAMC_L_COM_DST_POS_REG);
	zd_saved_hdr_size = rd(hdr_comm_l0, LSI_COMM_SIZE);

	zd_fb_pa = (uint32_t)fb_phys;
	zd_panel_w = panel_w;
	zd_panel_h = panel_h;
	zd_cur_w = panel_w;
	zd_cur_h = panel_h;
	zd_cur_stride = panel_w * 4;
	zd_pending_pa = base;
	zd_scanout_ok = true;
	if (!zd_vblank_begin()) {
		zd_scanout_ok = false;
		return false;
	}
	printf("zdisp: scanout ready: DMA_L0=%#x ctrl=%#x img=%#x, DPP0 v%#x img=%#x scl=%#x, SRAMC mode=%#x dst=%#x, HDR=%#x\n",
	    base, rd(dma_l0, RDMA_IN_CTRL_0), zd_saved_dma[3], ver, zd_saved_dpp[0], zd_saved_dpp[1],
	    zd_saved_sramc[0], zd_saved_sramc[1], zd_saved_hdr_size);
	return true;
}

void
hakios_zuma_scanout_flip(uint32_t pa, uint32_t w, uint32_t h, uint32_t stride, uint32_t swap, uint64_t wanted)
{
	extern void hakios_crumb(uint32_t place, uint32_t a, uint32_t b);
	uint64_t asked;
	uint32_t waited;

	hakios_crumb(38, pa, swap);
	if (!zd_scanout_ok) {
		return;
	}
	asked = mach_absolute_time();
	lck_mtx_lock(zd_lock);
	waited = (uint32_t)zd_abs_us(mach_absolute_time() - asked);
	zd_lock_waited += waited;
	zd_lock_most = MAX(zd_lock_most, waited);
	wr(dma_l0, RDMA_IRQ, (rd(dma_l0, RDMA_IRQ) & 0xFFFFu) | IDMA_ERR_IRQ_MASK);
	wr(dpp0, DPP_COM_IRQ_STATUS, DPP_CFG_ERROR_IRQ);
	zd_flips_replaced += zd_flip_valid;
	zd_flip_pa = pa;
	zd_flip_w = w;
	zd_flip_h = h;
	zd_flip_stride = stride;
	zd_flip_swap = swap;
	zd_flip_asked = mach_absolute_time();
	/* (a time further off than four refreshes is none to wait for) */
	zd_flip_wanted = zd_hold && wanted < zd_flip_asked + 4 * zd_vblank_period ? wanted : 0;
	zd_flip_valid = true;
	zd_pending_pa = pa;
	lck_mtx_unlock(zd_lock);
	thread_wakeup((event_t)&zd_vblank_at);
}

bool
hakios_zuma_scanout_taken(void)
{
	return !zd_scanout_ok || rd(dma_l0, RDMA_SHD_BASEADDR_P0) == zd_pending_pa;
}

bool
hakios_zuma_scanout_settle(uint32_t *err_out)
{
	bool taken = false;
	uint32_t dma_err, dpp_err;

	if (err_out != NULL) {
		*err_out = 0;
	}
	if (!zd_scanout_ok) {
		return true;
	}
	for (uint32_t waited = 0; waited < 170 && !taken; waited++) {   /* some 50 ms: a frame may be held three refreshes */
		taken = rd(dma_l0, RDMA_SHD_BASEADDR_P0) == zd_pending_pa;
		if (!taken) {
			assert_wait_deadline_with_leeway((event_t)&zd_flip_wanted, THREAD_UNINT, TIMEOUT_URGENCY_SYS_CRITICAL,
			    mach_absolute_time() + zd_vblank_period / 28, 0);
			(void)thread_block(THREAD_CONTINUE_NULL);
		}
	}
	dma_err = rd(dma_l0, RDMA_IRQ) & IDMA_ERR_IRQ_MASK;
	dpp_err = rd(dpp0, DPP_COM_IRQ_STATUS) & DPP_CFG_ERROR_IRQ;
	if (dma_err != 0 || dpp_err != 0) {
		printf("zdisp: scanout ERROR: dma_irq=%#x dma_cfg=%#x dpp_irq=%#x dpp_cfg=%#x (want %#x shd %#x)\n",
		    dma_err, rd(dma_l0, RDMA_CONFIG_ERR_STATUS), dpp_err, rd(dpp0, DPP_COM_CFG_ERR_STATUS),
		    zd_pending_pa, rd(dma_l0, RDMA_SHD_BASEADDR_P0));
		if (err_out != NULL) {
			*err_out = dma_err | (dpp_err ? 1u : 0u);
		}
	}
	return taken;
}

void
hakios_zuma_scanout_quiesce(void)
{
	if (!zd_scanout_ok) {
		return;
	}
	zd_vblank_stop = true;
	thread_wakeup((event_t)&zd_vblank_at);
	for (uint32_t waited = 0; zd_vblank_started && waited < 500; waited++) {
		IOSleep(1);
	}
	zd_vblank_ready = false;
	zd_flip_valid = false;
	if (zd_aod) {
		(void)zd_aod_leave();
	}
	wr(dma_l0, RDMA_SRC_WIDTH, zd_saved_dma[0]);
	wr(dma_l0, RDMA_SRC_HEIGHT, zd_saved_dma[1]);
	wr(dma_l0, RDMA_SRC_OFFSET, zd_saved_dma[2]);
	wr(dma_l0, RDMA_IMG_SIZE, zd_saved_dma[3]);
	wr(dma_l0, RDMA_BASEADDR_P0, zd_saved_dma[4]);
	wr(dpp0, DPP_COM_IMG_SIZE, zd_saved_dpp[0]);
	wr(dpp0, DPP_COM_SCL_CTRL, zd_saved_dpp[1]);
	wr(dpp0, DPP_COM_SCL_SCALED_SIZE, zd_saved_dpp[2]);
	wr(dpp0, DPP_COM_SCL_H_RATIO, zd_saved_dpp[3]);
	wr(dpp0, DPP_COM_SCL_V_RATIO, zd_saved_dpp[4]);
	wr(dpp0, DPP_COM_SCL_HPOSITION, zd_saved_dpp[5]);
	wr(dpp0, DPP_COM_SCL_VPOSITION, zd_saved_dpp[6]);
	wr(sramc_l0, SRAMC_L_COM_MODE_REG, zd_saved_sramc[0]);
	wr(sramc_l0, SRAMC_L_COM_DST_POS_REG, zd_saved_sramc[1]);
	wr(hdr_comm_l0, LSI_COMM_SIZE, zd_saved_hdr_size);
	__asm__ volatile ("dsb sy" ::: "memory");
	wr(decon, DECON_SHD_REG_UP_REQ, rd(decon, DECON_SHD_REG_UP_REQ) | SHD_UP_WIN5 | SHD_UP_GLOBAL);
	__asm__ volatile ("dsb sy" ::: "memory");
	for (uint32_t waited = 0; waited < 200; waited++) {
		if (rd(dma_l0, RDMA_SHD_BASEADDR_P0) == zd_saved_dma[4]) {
			break;
		}
		delay(100);
	}
	zd_cur_w = zd_panel_w;
	zd_cur_h = zd_panel_h;
	zd_cur_stride = zd_panel_w * 4;
	zd_pending_pa = zd_saved_dma[4];
	zd_scanout_ok = false;
}

SYSCTL_DECL(_kern_hakios);

static int
sysctl_panel_hz SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	uint32_t hz = zd_hz;
	int error = sysctl_handle_int(oidp, &hz, 0, req);

	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (dsim == NULL) {
		return ENODEV;
	}
	lck_mtx_lock(zd_lock);
	error = zd_aod ? EBUSY : panel_rate(hz);
	lck_mtx_unlock(zd_lock);
	printf("zdisp: panel asked for %u Hz: %s\n", hz, error ? "refused" : "done");
	return error;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, panel_hz, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_panel_hz, "I",
    "the panel's refresh rate: 60 or 120");

static int
sysctl_panel_te_hz SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int hz;

	if (decon == NULL) {
		return ENODEV;
	}
	hz = (int)te_hz(NULL);
	return SYSCTL_OUT(req, &hz, sizeof(hz));
}
SYSCTL_UINT(_kern_hakios, OID_AUTO, fb_hold, CTLFLAG_RW | CTLFLAG_LOCKED, &zd_hold, 0, "no frame is shown before the time it was made for");
SYSCTL_UINT(_kern_hakios, OID_AUTO, fb_held, CTLFLAG_RD | CTLFLAG_LOCKED, &zd_held, 0, "refreshes frames waited for it");
SYSCTL_PROC(_kern_hakios, OID_AUTO, panel_te_hz, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_panel_te_hz, "I",
    "the panel's TE pulses a second, measured over 250 ms");

SYSCTL_UINT(_kern_hakios, OID_AUTO, dbv_aside, CTLFLAG_RW | CTLFLAG_LOCKED, &zd_dbv_aside, 0, "brightness is sent by the refresh thread");
SYSCTL_UINT(_kern_hakios, OID_AUTO, dbv_asked, CTLFLAG_RD | CTLFLAG_LOCKED, &zd_dbv_asked, 0, "brightnesses asked for");
SYSCTL_UINT(_kern_hakios, OID_AUTO, dbv_sent, CTLFLAG_RD | CTLFLAG_LOCKED, &zd_dbv_sent, 0, "brightnesses sent to the panel");
SYSCTL_UINT(_kern_hakios, OID_AUTO, disp_waited, CTLFLAG_RD | CTLFLAG_LOCKED, &zd_lock_waited, 0, "us frames waited for the display's lock");
SYSCTL_UINT(_kern_hakios, OID_AUTO, disp_waited_most, CTLFLAG_RW | CTLFLAG_LOCKED, &zd_lock_most, 0, "the longest of them");

bool hakios_zuma_display_aod(uint32_t level);
bool
hakios_zuma_display_aod(uint32_t level)
{
	if (zd_aod_arg == 0 || dsim == NULL || !zd_scanout_ok || level > 2) {
		return false;
	}
	lck_mtx_lock(zd_lock);
	zd_aod_want = zd_want_on ? level : 0;
	lck_mtx_unlock(zd_lock);
	thread_wakeup((event_t)&zd_vblank_at);
	return true;
}

/* The window server's flipbook (MiniIOMobileFramebuffer.cpp, AOTEnable) */
void hakios_zuma_display_always_on(bool on);
void
hakios_zuma_display_always_on(bool on)
{
	zd_aod_auto = on;
	(void)hakios_zuma_display_aod(on ? 1 : 0);
}

/*
 * In the system's sleep, on the last processor with interrupts off (psci_smp_sleep_boot_cpu(), ten times a second): the frame at
 * PA to the panel, which refreshes itself; PA 0: the trigger closed behind the one before. Nobody else runs: no lock.
 */
bool hakios_zuma_sleep_flip(uint32_t pa, uint32_t w, uint32_t h, uint32_t stride);
bool
hakios_zuma_sleep_flip(uint32_t pa, uint32_t w, uint32_t h, uint32_t stride)
{
	if (zd_aod == 0 || !zd_scanout_ok || zd_flip_valid || (rd(dma_l0, RDMA_ENABLE) & RDMA_OP_STATUS) != 0) {
		return false;
	}
	if (pa == 0) {
		if (zd_aod_sending) {
			zd_trigger(false);
			zd_aod_sending = false;
			zd_aod_frames++;
		}
		return true;
	}
	zdisp_program_geom(w, h, stride);
	__asm__ volatile ("dsb sy" ::: "memory");
	wr(dma_l0, RDMA_BASEADDR_P0, pa);
	__asm__ volatile ("dsb sy" ::: "memory");
	wr(decon, DECON_SHD_REG_UP_REQ, rd(decon, DECON_SHD_REG_UP_REQ) | SHD_UP_WIN5 | SHD_UP_GLOBAL);
	zd_pending_pa = pa;
	zd_aod_open(mach_absolute_time());
	return true;
}

static int
sysctl_aod SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	uint32_t level = zd_aod;
	int error = sysctl_handle_int(oidp, &level, 0, req);

	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	return hakios_zuma_display_aod(level) ? 0 : ENODEV;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, aod, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_aod, "I",
    "the panel's always-on mode: 0 off, 1 at 10 nits, 2 at 50 (boot-arg aod=1)");

static int
sysctl_aodstat SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char line[260];
	uint32_t fps = 0, te;

	if (decon == NULL) {
		return ENODEV;
	}
	te = te_hz(&fps);
	snprintf(line, sizeof(line), "aod %u, %u Hz, TE %u/s, frames sent %u/s, trigger %#x, %u single frames, %u not seen out; "
	    "light %u of 4094 (goal %u)%s", zd_aod, zd_hz, te, fps, rd(decon, DECON_TRIG_CON), zd_aod_frames, zd_aod_late,
	    zd_aod_light_sent, zd_aod_goal, zd_aod_covered ? ", covered" : "");
	return SYSCTL_OUT(req, line, strlen(line) + 1);
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, aodstat, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_aodstat, "A",
    "the always-on mode's state and what goes over the link");

SYSCTL_UINT(_kern_hakios, OID_AUTO, aod_light, CTLFLAG_RW | CTLFLAG_LOCKED, &zd_aod_percent, 0, "the always-on display's light, percent");

static void
zd_start(void *arg, __unused wait_result_t w)
{
	uint32_t want = (uint32_t)(uintptr_t)arg, before, after, fb, fa;
	int r;

	before = te_hz(&fb);
	lck_mtx_lock(zd_lock);
	r = panel_rate(want);
	lck_mtx_unlock(zd_lock);
	IOSleep(100);
	after = te_hz(&fa);
	printf("zdisp: panel %u Hz: %s; TE %u/s -> %u/s, frames sent %u/s -> %u/s\n", want, r ? "DCS refused" : "set",
	    before, after, fb, fa);
}

void
hakios_zuma_display_init(void)
{
	uint32_t hz = 60;
	thread_t thread;

	(void)PE_parse_boot_argn("panel_hz", &hz, sizeof(hz));
	(void)PE_parse_boot_argn("aod", &zd_aod_arg, sizeof(zd_aod_arg));
	(void)PE_parse_boot_argn("zdisp_sleep", &zd_sleep_mode, sizeof(zd_sleep_mode));
	if (zd_lock == NULL) {
		zd_grp = lck_grp_alloc_init("zdisp", LCK_GRP_ATTR_NULL);
		zd_lock = lck_mtx_alloc_init(zd_grp, LCK_ATTR_NULL);
	}
	if (decon == NULL) {
		decon = (volatile uint8_t *)ml_io_map(DECON0_PA, 0x1000);
	}
	dsim = (volatile uint8_t *)ml_io_map(DSIM0_PA, 0x1000);
	if (decon == NULL || dsim == NULL) {
		printf("zdisp: no mapping\n");
		decon = dsim = NULL;
		return;
	}
	hakios_backlight_set_external(zd_brightness, "the Pixel 8's DSIM (zuma_display.c)");
	if (hz != 120) {
		return;                 /* (60: as ABL left it; the sysctls can still change and measure it) */
	}
	if (kernel_thread_start(zd_start, (void *)(uintptr_t)hz, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "zdisp-rate");
		thread_deallocate(thread);
	}
}

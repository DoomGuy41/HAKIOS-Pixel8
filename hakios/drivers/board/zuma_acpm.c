/*
 * zuma_acpm.c: the Pixel 8's power manager (ACPM, firmware on the APM core) from XNU: clocks of every DVFS domain,
 * temperatures, and the policy that ties the memory and bus clocks to the CPU clusters' -- what the EL2 monitor did
 * (WinOnP8 win/monitor/dvfs.c, HVC 0xC6000040/41) until 2026-12-18, ported so the monitor can go (monitor.md M1).
 *
 * IPC (Google's acpm_ipc.c): the ACPM init data at SRAM + 0xA000 lists the channels (struct ipc_channel, 72 bytes:
 * id at +0, the AP->APM queue's rear/front/base at +16/+20/+24, the APM->AP queue's at +40/+44/+48, length +52, entry
 * size +56). A request is 4 words; word 0 bits 21:16 a sequence number the reply carries back. The AP rings the APM
 * through the mailbox's APM_INTGR (+0x40) and clears its own interrupt in AP_INTCR (+0x24). Replies are polled.
 *
 * DVFS (cal-if/acpm_dvfs.c, channel 0): cmd = { domain, kHz, 0 = FREQ_REQ / 1 = FREQ_GET, 0 }; rate requests of the
 * CPU, MIF and INT domains get no reply. Domains (cal-if/zuma/acpm_dvfs_zuma.h): MIF 0, INT 1, CPUCL0 2 (A510),
 * CPUCL1 3 (A715), CPUCL2 4 (X3), DSU 5, BCI 6, G3D 7, G3DL2 8. Levels: the fvmap in ACPM's SRAM (fvmap.c): a 24-byte
 * header per domain (levels at byte 1, the table's offset at +20), then { kHz, uV } pairs.
 *
 * TMU (thermal/samsung/exynos_acpm_tmu.c, channel 9): cmd[1] = 2 (READ_TEMP) | zone << 16; the reply's byte 7 is
 * the temperature (C), byte 5 an error. Zones: 0 BIG (X3), 1 MID (A715), 2 LITTLE (A510), 3 GPU.
 *
 * Policy (as the monitor's, which followed Google's): each cluster runs at the slowest level at or above the CPU
 * governor's request (cpufreq.c), never above its thermal level; MIF and DSU follow the clusters through Google's
 * latency-governor tables (zuma-b0.dtsi gs_governor_memlat / dsulat), BCI the DSU, INT the MIF; MIF never under
 * 421 MHz. Thermal, every 250 ms: a cluster's level drops one step at 95 C (three at 100 C) and climbs back under
 * 85 C; two readings at 103 C or more put everything at its lowest until all zones are under 85 C. The GPU is held
 * at 580 MHz or below while its zone is over 94 C (back under 90 C).
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <os/atomic_private.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void IOSleep(unsigned int milliseconds);

uint64_t zacpm_cpu(uint32_t op, uint32_t arg);
uint64_t zacpm_gpu(uint32_t domain, uint32_t khz, int64_t *gpu_temp, uint64_t *cpu_temps, uint64_t *mhz);
int zacpm_channel(uint32_t chan);
int zacpm_xfer(int ch, uint32_t cmd[4], uint32_t wait_us);
extern void hakios_crumb(uint32_t place, uint32_t a, uint32_t b);

#define ACPM_MBOX_PA            0x15110000ULL
#define ACPM_SRAM_PA            0x15700000ULL
#define ACPM_SRAM_SIZE          0x58000
#define ACPM_INIT               0xA000          /* struct acpm_framework (framework.h) */
#define MBOX_AP_INTCR           0x24
#define MBOX_APM_INTGR          0x40

static vm_offset_t a_mbox, a_sram;
static lck_grp_t *a_grp;
static lck_mtx_t *a_init_lock, *a_gov_lock;

static inline uint32_t
rd(uint32_t off)
{
	return *(volatile uint32_t *)(a_sram + off);
}
static inline void
wr(uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(a_sram + off) = v;
}

/* ---- IPC channels --------------------------------------------------------------------------------------------------- */

#define ACPM_CHANNELS           16
static struct acpm_ch {
	bool ok;
	uint32_t id, len, size, txr, txf, txb, rxf, rxr, rxb, seq;
	lck_mtx_t *lock;
	uint64_t n, n_timeout, n_full, n_drained;
} a_ch[ACPM_CHANNELS];

static bool
acpm_map(void)
{
	lck_mtx_lock(a_init_lock);
	if (a_sram == 0) {
		a_mbox = ml_io_map(ACPM_MBOX_PA, 0x1000);
		a_sram = ml_io_map(ACPM_SRAM_PA, ACPM_SRAM_SIZE);
	}
	lck_mtx_unlock(a_init_lock);
	return a_sram != 0 && a_mbox != 0;
}

/* Channel CHAN of the ACPM framework, ready to use: its index for zacpm_xfer, or -1. */
int
zacpm_channel(uint32_t chan)
{
	if (chan >= ACPM_CHANNELS || a_init_lock == NULL || !acpm_map()) {
		return -1;
	}
	struct acpm_ch *c = &a_ch[chan];
	lck_mtx_lock(a_init_lock);
	if (!c->ok) {
		const uint32_t chans = rd(ACPM_INIT + 8), nap = rd(ACPM_INIT + 24);
		const uint32_t p = chans + 72 * chan;
		if (chan < nap && p + 72 <= ACPM_SRAM_SIZE) {
			c->id = rd(p);
			c->txr = rd(p + 16); c->txf = rd(p + 20); c->txb = rd(p + 24);
			c->rxr = rd(p + 40); c->rxf = rd(p + 44); c->rxb = rd(p + 48);
			c->len = rd(p + 52); c->size = rd(p + 56);
			c->ok = c->len >= 3 && c->size >= 16 && c->id < 32 && c->txb < ACPM_SRAM_SIZE && c->rxb < ACPM_SRAM_SIZE;
			if (c->ok && c->lock == NULL) {
				c->lock = lck_mtx_alloc_init(a_grp, LCK_ATTR_NULL);
			}
		}
	}
	lck_mtx_unlock(a_init_lock);
	return c->ok ? (int)chan : -1;
}

/* replies nobody waits for (the DSU's and BCI's rate requests are answered): consumed, so the APM's queue to us never
 * fills (a full one stopped the APM and the SoC was reset ~46 s after boot, 2026-12-18). Channel lock held. */
static uint32_t
acpm_drain_locked(struct acpm_ch *c)
{
	uint32_t n = 0, rf = rd(c->rxf), rr = rd(c->rxr);
	while (rr != rf && n < c->len) {
		rr = (rr + 1) % c->len;
		n++;
	}
	if (n != 0) {
		wr(c->rxr, rr);
		*(volatile uint32_t *)(a_mbox + MBOX_AP_INTCR) = 1u << c->id;
	}
	return n;
}

/* the same, from the thermal thread every 250 ms */
static void
acpm_drain(int ch)
{
	if (ch < 0 || ch >= ACPM_CHANNELS || !a_ch[ch].ok) {
		return;
	}
	lck_mtx_lock(a_ch[ch].lock);
	a_ch[ch].n_drained += acpm_drain_locked(&a_ch[ch]);
	lck_mtx_unlock(a_ch[ch].lock);
}

/*
 * Sends cmd[0..3] on channel CH; waits up to WAIT_US for the reply with the same sequence number (copied into cmd).
 * Replies to earlier requests are consumed on the way. 0 = reply received (or sent, WAIT_US 0); -1 = none. A full
 * queue is waited out up to 2 ms. Threads only (sleeps between polls).
 */
int
zacpm_xfer(int ch, uint32_t cmd[4], uint32_t wait_us)
{
	if (ch < 0 || ch >= ACPM_CHANNELS || !a_ch[ch].ok) {
		return -1;
	}
	struct acpm_ch *c = &a_ch[ch];
	int r = -1;

	lck_mtx_lock(c->lock);
	hakios_crumb(35, (uint32_t)ch, cmd[0]);
	c->n++;
	c->n_drained += acpm_drain_locked(c);
	uint32_t txf = rd(c->txf);
	for (uint32_t t = 0; (txf + 1) % c->len == rd(c->txr); t += 10) {
		if (t >= 2000) {
			c->n_full++;
			goto out;
		}
		delay(10);
	}
	if (++c->seq >= 64) {
		c->seq = 1;
	}
	const uint32_t seq = c->seq;
	cmd[0] = (cmd[0] & ~(0x3Fu << 16)) | (seq << 16);
	for (uint32_t i = 0; i < 4; i++) {
		wr(c->txb + c->size * txf + 4 * i, cmd[i]);
	}
	wr(c->txf, (txf + 1) % c->len);
	*(volatile uint32_t *)(a_mbox + MBOX_APM_INTGR) = 1u << c->id;
	if (wait_us == 0) {
		r = 0;
		goto out;
	}
	for (uint32_t t = 0;; t += 10) {
		uint32_t rf = rd(c->rxf), rr = rd(c->rxr);
		while (rr != rf) {
			const uint32_t e = c->rxb + c->size * rr, got = (rd(e) >> 16) & 0x3F;
			if (got == seq) {
				for (uint32_t i = 0; i < 4; i++) {
					cmd[i] = rd(e + 4 * i);
				}
			}
			rr = (rr + 1) % c->len;
			wr(c->rxr, rr);
			*(volatile uint32_t *)(a_mbox + MBOX_AP_INTCR) = 1u << c->id;
			if (got == seq) {
				r = 0;
				goto out;
			}
		}
		if (t >= wait_us) {
			c->n_timeout++;
			break;
		}
		delay(10);
	}
out:
	lck_mtx_unlock(c->lock);
	return r;
}

/* ---- DVFS: levels, rates -------------------------------------------------------------------------------------------- */

#define DV_N            7               /* MIF, INT, CL0, CL1, CL2, DSU, BCI (the GPU's two: 7, 8, levels in zuma_kbase.c) */
#define DV_LV           32
#define D_MIF           0
#define D_INT           1
#define D_DSU           5
#define D_BCI           6
static int dv_ch = -1, tm_ch = -1;
static bool dv_ok;
static uint32_t dv_mv[DV_N][DV_LV];       /* the levels' voltages, mV */
static uint32_t dv_nlv[DV_N], dv_rate[DV_N][DV_LV], dv_lv0[DV_N], dv_cur[DV_N], dv_boot[DV_N];
static uint32_t dv_lv[3];               /* thermal level of zone z (0 BIG = cl2 = domain 4, 1 MID, 2 LITTLE) */
static uint32_t dv_req[3];
static uint32_t dv_int_idle = 356000;  /* INT while the clusters keep the MIF under 1352 MHz (kern.hakios.acpm_int_idle) */
static uint64_t dv_req_n[3];              /* the governor's request per cluster (0 A510, 1 A715, 2 X3), kHz; 0 none */
static int dv_temp[4] = { -1, -1, -1, -1 };
static bool dv_emerg, dv_gpu_hot, dv_guest;
static uint64_t dv_n_set, dv_n_emerg, dv_steps_down, dv_steps_up;
static const char *const dv_name[DV_N] = { "MIF", "INT", "A510", "A715", "X3", "DSU", "BCI" };
/* the tops: the fvmap's (the user's "small overclock", 2026-11-25) or Google's maxima (DT exynos-acme / devfreq) */
static const uint32_t dv_cap_oc[DV_N] = { 3744000, 1066000, ~0u, ~0u, ~0u, ~0u, ~0u };
static const uint32_t dv_cap_google[DV_N] = { 3744000, 1066000, 1704000, 2367000, 2914000, 1800000, 1401000 };
/* while no temperature has been read (TMU not answering): nothing above these, so nothing can overheat unseen */
static const uint32_t dv_cap_blind[DV_N] = { 2028000, 664000, 1401000, 1795000, 2147000, 1197000, 1050000 };
static bool dv_blind = true;
static int tm_last_rc;
static uint32_t tm_last[2];

static uint32_t
dv_get(uint32_t d)
{
	uint32_t c[4] = { d, 0, 1, 0 };
	if (zacpm_xfer(dv_ch, c, 20000) != 0) {
		return 0;
	}
	return c[3] ? c[3] : c[1];
}

static void
dv_set(uint32_t d, uint32_t khz)
{
	uint32_t c[4] = { d, khz, 0, 0 };

	hakios_crumb(33, d, khz);
	(void)zacpm_xfer(dv_ch, c, 0);
	hakios_crumb(34, d, khz);
	if (d < DV_N) {
		dv_cur[d] = khz;
	}
	dv_n_set++;
}

static void
dv_caps(const uint32_t *cap)
{
	for (uint32_t d = 0; d < DV_N; d++) {
		uint32_t i;
		for (i = 0; i < dv_nlv[d] && dv_rate[d][i] > cap[d]; i++) {
		}
		dv_lv0[d] = i < dv_nlv[d] ? i : dv_nlv[d] - 1;
	}
	for (uint32_t z = 0; z < 3; z++) {
		if (dv_lv[z] < dv_lv0[4 - z]) {
			dv_lv[z] = dv_lv0[4 - z];
		}
	}
}

static bool
dv_tables(void)
{
	const uint32_t fo = rd(ACPM_INIT + 184);
	const uint32_t fv = fo && fo < 0x58000 ? fo : 0x31000;
	for (uint32_t d = 0; d < DV_N; d++) {
		const uint32_t h = fv + 24 * d;
		uint32_t lv = (rd(h) >> 8) & 0xFF;
		const uint32_t orv = rd(h + 20) & 0xFFFF;
		if (lv > DV_LV) {
			lv = DV_LV;
		}
		dv_nlv[d] = lv;
		for (uint32_t i = 0; i < lv; i++) {
			dv_rate[d][i] = rd(fv + orv + 8 * i);
			dv_mv[d][i] = rd(fv + orv + 8 * i + 4) / 1000;
		}
		for (uint32_t i = 0; i < lv; i++) {         /* high to low */
			for (uint32_t j = i + 1; j < lv; j++) {
				if (dv_rate[d][j] > dv_rate[d][i]) {
					const uint32_t x = dv_rate[d][i]; dv_rate[d][i] = dv_rate[d][j]; dv_rate[d][j] = x;
					const uint32_t y = dv_mv[d][i]; dv_mv[d][i] = dv_mv[d][j]; dv_mv[d][j] = y;
				}
			}
		}
		if (lv == 0 || dv_rate[d][0] < 100000 || dv_rate[d][0] > 5000000) {
			return false;
		}
	}
	return true;
}

static uint32_t
dv_lv_at_least(uint32_t d, uint32_t khz)        /* the slowest level at or above khz, not above the cap */
{
	uint32_t i = dv_nlv[d] - 1;
	while (i > dv_lv0[d] && dv_rate[d][i] < khz) {
		i--;
	}
	return i;
}

static void
dv_set_lv(uint32_t d, uint32_t lv)
{
	if (dv_rate[d][lv] != dv_cur[d]) {
		dv_set(d, dv_rate[d][lv]);
	}
}

struct cd_map { uint32_t core, dev; };          /* kHz; rows ascending, ended by a zero row */
static const struct cd_map mif_lat[3][11] = {
	{ { 250000, 546000 }, { 610000, 676000 }, { 820000, 845000 }, { 955000, 1014000 }, { 1098000, 1352000 } },
	{ { 320000, 546000 }, { 578000, 676000 }, { 697000, 845000 }, { 712000, 1014000 }, { 1065000, 1352000 },
	  { 1328000, 1539000 }, { 1572000, 1716000 }, { 1836000, 3172000 }, { 1945000, 3172000 }, { 2130000, 3744000 } },
	{ { 400000, 546000 }, { 880000, 676000 }, { 1164000, 845000 }, { 1298000, 1014000 }, { 1557000, 1352000 },
	  { 1745000, 1716000 }, { 2049000, 2028000 }, { 2147000, 3172000 }, { 2556000, 3172000 }, { 2687000, 3744000 } },
};
static const struct cd_map dsu_lat[3][9] = {
	{ { 324000, 324000 }, { 610000, 610000 }, { 820000, 820000 }, { 955000, 970000 }, { 1098000, 1098000 },
	  { 1197000, 1197000 } },
	{ { 402000, 324000 }, { 578000, 610000 }, { 910000, 820000 }, { 1065000, 970000 }, { 1836000, 1098000 },
	  { 1945000, 1197000 }, { 2130000, 1444000 } },
	{ { 500000, 324000 }, { 880000, 610000 }, { 1164000, 820000 }, { 1298000, 970000 }, { 1885000, 1098000 },
	  { 2147000, 1197000 }, { 2363000, 1444000 }, { 2850000, 1704000 } },
};
static const struct cd_map bci_lat[7] = {        /* DSU -> BCI */
	{ 324000, 315000 }, { 610000, 575000 }, { 820000, 840000 }, { 970000, 1050000 }, { 1197000, 1205000 },
	{ 1548000, 1401000 },
};

static uint32_t
cd_lookup(const struct cd_map *m, uint32_t khz)
{
	uint32_t v = 0;
	for (; m->core && m->core <= khz; m++) {
		v = m->dev;
	}
	return v;
}

static bool dv_sleeping;
static uint32_t dv_codec_mif;           /* the MIF rate the video codec needs, kHz (zacpm_codec) */
static uint32_t dv_camera_mif;          /* and the camera (zacpm_camera) */
static uint32_t dv_gpu_mif;             /* and the GPU, by its clock (zacpm_gpu_mif) */

/* every domain from the requests and the thermal levels (a_gov_lock held) */
static void
dv_apply(void)
{
	uint32_t mif = 0, dsu = 0;
	bool any = false;

	if (!dv_ok || dv_emerg || dv_sleeping) {
		return;
	}
	for (uint32_t z = 0; z < 3; z++) {
		const uint32_t cl = 2 - z, d = 4 - z;
		uint32_t lv = dv_lv[z], v;
		if (dv_req[cl]) {
			any = true;
			v = dv_lv_at_least(d, dv_req[cl]);
			if (v > lv) {
				lv = v;
			}
		}
		while (dv_blind && lv + 1 < dv_nlv[d] && dv_rate[d][lv] > dv_cap_blind[d]) {
			lv++;
		}
		dv_set_lv(d, lv);
		v = cd_lookup(mif_lat[cl], dv_rate[d][lv]);
		mif = MAX(mif, v);
		v = cd_lookup(dsu_lat[cl], dv_rate[d][lv]);
		dsu = MAX(dsu, v);
	}
	if (!any) {
		dv_set_lv(D_INT, dv_lv0[D_INT]); dv_set_lv(D_MIF, dv_lv0[D_MIF]);
		dv_set_lv(D_DSU, dv_lv0[D_DSU]); dv_set_lv(D_BCI, dv_lv0[D_BCI]);
		return;
	}
	mif = MAX(MAX(mif, dv_gpu_mif), MAX(MAX(dv_codec_mif, dv_camera_mif), 421000u));
	if (dv_blind) {
		mif = MIN(mif, dv_cap_blind[D_MIF]);
		dsu = MIN(dsu, dv_cap_blind[D_DSU]);
	}
	dv_set_lv(D_MIF, dv_lv_at_least(D_MIF, mif));
	/* INT: its top only while the clusters push the MIF to 1352 MHz or more, else dv_int_idle, 356 MHz (2026-12-18, the
	 * PMIC meter at idle: INT 247 mW at 664 MHz, 190 at 356, 177 at 178); first 664 MHz (at its top all along it drew
	 * 334 mW with the phone idle and the screen off: the PMIC's meter, 2026-12-17) */
	dv_set_lv(D_INT, mif >= 1352000 ? dv_lv0[D_INT] : dv_lv_at_least(D_INT, dv_int_idle));
	const uint32_t lv = dv_lv_at_least(D_DSU, dsu);
	dv_set_lv(D_DSU, lv);
	dv_set_lv(D_BCI, dv_lv_at_least(D_BCI, cd_lookup(bci_lat, dv_rate[D_DSU][lv])));
}

static int
tmu_read(uint32_t zone)
{
	uint32_t c[4] = { 0, 2u | (zone << 16), 0, 0 };
	tm_last_rc = zacpm_xfer(tm_ch, c, 20000);
	tm_last[0] = c[0];
	tm_last[1] = c[1];
	if (tm_last_rc != 0) {
		return -1;
	}
	if ((c[1] >> 8) & 0xFF) {
		return -2;
	}
	const int t = (int)(c[1] >> 24);
	return t > 125 ? -3 : t;
}

/* the thermal levels, every 250 ms (a_gov_lock taken here) */
/*
 * Where our own steps down begin, C. The hardware divides a cluster's clock by 8 by itself from 87-90 C on (2026-12-22: the X3 at
 * 364 MHz of 2914, seen with all current warnings off), so ours have to come before it: kern.hakios.acpm_trip.
 */
static int dv_trip = 84;
SYSCTL_DECL(_kern_hakios);
static int
acpm_trip_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int v = dv_trip, error = sysctl_handle_int(oidp, &v, 0, req);

	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (v < 70 || v > 95) {                 /* never later than it was */
		return EINVAL;
	}
	dv_trip = v;
	return 0;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, acpm_trip, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, acpm_trip_sysctl, "I",
    "ACPM: temperature from which a cluster's clock is stepped down, C");

/*
 * Google's gradual way (thermal/samsung/gs_tmu_v3.c, gs_pi_thermal; the numbers are zuma.dtsi's BIG, MID and LITTLE): from 75 C a
 * cluster gets a power budget, worked out again every 25 ms, that shrinks as it nears its control temperature:
 *   budget = sustainable + k_p * error + the sum of k_i * error   (mW; error = control - now, C)
 * and runs at the fastest level whose power, C * f * V^2 for each core (dynamic-power-coefficient), fits it.
 * kern.hakios.acpm_pi: the control temperature of the X3 and the A715 (the A510: 5 C more), 0 the steps from acpm_trip on.
 */
#define PI_ON   75
static const struct { int k_po, k_pu, k_i, i_max, cut, sustain, cores, coef; } pi[3] = {
	{ 30, 30, 50, 5, 10, 2000, 1, 757 }, { 60, 60, 20, 5, 20, 1000, 4, 513 }, { 68, 68, 22, 5, 20, 200, 4, 70 },
};
static int dv_pi = 95;                        /* (2026-12-22: picker 97-101 fps against 76-100 with the steps, no 1/8 cuts under full load) */
static int pi_sum[3], pi_budget[3];             /* the integral term, mW */
static bool pi_on[3];
static uint32_t dv_poll_ms = 250;

static uint32_t
pi_level(uint32_t z, int t)
{
	const uint32_t d = 4 - z;
	uint32_t i = dv_lv0[d];

	if (t < PI_ON - (pi_on[z] ? 5 : 0)) {
		pi_on[z] = false;
		pi_sum[z] = pi_budget[z] = 0;
		return i;
	}
	pi_on[z] = true;
	const int err = dv_pi + (z == 2 ? 5 : 0) - t;

	if (err < pi[z].cut) {
		pi_sum[z] = MAX(-pi[z].sustain, MIN(pi[z].i_max, pi_sum[z] + pi[z].k_i * err));
	}
	pi_budget[z] = MAX(0, pi[z].sustain + (err < 0 ? pi[z].k_po : pi[z].k_pu) * err + pi_sum[z]);
	for (; i + 1 < dv_nlv[d]; i++) {
		const uint64_t mw = (uint64_t)pi[z].coef * (dv_rate[d][i] / 1000) * dv_mv[d][i] * dv_mv[d][i] / 1000000000ull;

		if ((int)(mw * (uint64_t)pi[z].cores) <= pi_budget[z]) {
			break;
		}
	}
	return i;
}

static int
acpm_pi_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int v = dv_pi, error = sysctl_handle_int(oidp, &v, 0, req);

	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (v != 0 && (v < 80 || v > 95)) {
		return EINVAL;
	}
	lck_mtx_lock(a_gov_lock);
	dv_pi = v;
	pi_sum[0] = pi_sum[1] = pi_sum[2] = 0;
	lck_mtx_unlock(a_gov_lock);
	return 0;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, acpm_pi, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, acpm_pi_sysctl, "I",
    "ACPM: control temperature of the gradual power budgets, C; 0: steps");

/* what the temperature unit was left with, read only: each probe's rising thresholds (sensor codes) and its trim */
static int
acpm_tmuregs_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char text[900];
	int n = 0;

	text[0] = 0;
	for (uint32_t p = 0; tm_ch >= 0 && p < 9; p++) {
		n += scnprintf(text + n, sizeof(text) - (size_t)n, " | p%u", p);
		for (uint32_t k = 0; k < 5; k++) {
			const uint32_t off = k == 4 ? 0x10 + 4 * p : 0x100 + 0x40 * p + 4 * k;
			uint32_t c[4] = { 0, 0xFE, off, 0 };

			if (zacpm_xfer(tm_ch, c, 20000) != 0) {
				return EIO;
			}
			n += scnprintf(text + n, sizeof(text) - (size_t)n, " %x", (c[2] >> 8) | (c[3] << 24));
		}
	}
	return SYSCTL_OUT(req, text, (size_t)n + 1);
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, acpm_tmuregs, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, acpm_tmuregs_sysctl, "A",
    "the temperature unit's thresholds");

static int
acpm_levels_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char text[1200];
	int n = 0;

	for (uint32_t z = 0; z < 3; z++) {
		const uint32_t d = 4 - z;

		n += scnprintf(text + n, sizeof(text) - (size_t)n, "%s budget %d sum %d level %u:", dv_name[d], pi_budget[z], pi_sum[z], dv_lv[z]);
		for (uint32_t i = 0; i < dv_nlv[d]; i++) {
			n += scnprintf(text + n, sizeof(text) - (size_t)n, " %u/%u", dv_rate[d][i] / 1000, dv_mv[d][i]);
		}
		n += scnprintf(text + n, sizeof(text) - (size_t)n, "\n");
	}
	return SYSCTL_OUT(req, text, (size_t)n + 1);
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, acpm_levels, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, acpm_levels_sysctl, "A",
    "the clusters' power budgets, mW, and levels, MHz/mV");

static void
dv_thermal(void)
{
	int t[4], tmax = -1;
	bool moved = false;
	static uint32_t hot;

	for (uint32_t z = 0; z < 4; z++) {
		t[z] = tm_ch >= 0 ? tmu_read(z) : -1;
	}
	lck_mtx_lock(a_gov_lock);
	for (uint32_t z = 0; z < 4; z++) {
		dv_temp[z] = t[z];
	}
	if (t[3] >= 0) {
		if (t[3] > 94) {
			dv_gpu_hot = true;
		} else if (t[3] < 90) {
			dv_gpu_hot = false;
		}
	}
	for (uint32_t z = 0; z < 3; z++) {
		tmax = MAX(tmax, t[z]);
	}
	if (tmax >= 0 && dv_blind) {
		dv_blind = false;
		printf("zacpm: temperatures read (X3 %d, A715 %d, A510 %d, GPU %d C): the clusters' full range allowed\n", t[0], t[1],
		    t[2], t[3]);
		moved = true;
	}
	if (tmax < 0 || !dv_ok) {
		goto out;
	}
	hot = tmax >= 103 ? hot + 1 : 0;              /* two readings in a row (one at start-up was seen) */
	if (hot < 2 && tmax >= 103) {
		tmax = 102;
	}
	if (tmax >= 103 && !dv_emerg) {
		dv_emerg = true;
		dv_n_emerg++;
		for (uint32_t z = 0; z < 3; z++) {
			const uint32_t d = 4 - z;
			dv_lv[z] = dv_nlv[d] - 1;
			dv_set(d, dv_rate[d][dv_lv[z]]);
		}
		dv_set(D_MIF, dv_boot[D_MIF]); dv_set(D_INT, dv_boot[D_INT]);
		dv_set(D_DSU, dv_boot[D_DSU]); dv_set(D_BCI, dv_boot[D_BCI]);
		printf("zacpm: a CPU zone at %d C: every cluster at its lowest level until all are under 85 C\n", tmax);
		goto out;
	}
	if (dv_emerg) {
		if (tmax >= 85) {
			goto out;
		}
		dv_emerg = false;
		moved = true;
	}
	for (uint32_t z = 0; z < 3; z++) {
		const uint32_t d = 4 - z;
		uint32_t lv = dv_lv[z];
		if (t[z] < 0) {
			continue;
		}
		if (dv_pi != 0) {
			lv = pi_level(z, t[z]);
		} else if (t[z] >= dv_trip + 5) {
			lv = lv + 3 < dv_nlv[d] ? lv + 3 : dv_nlv[d] - 1;
		} else if (t[z] >= dv_trip && lv + 1 < dv_nlv[d]) {
			lv++;
		} else if (t[z] < dv_trip - (dv_trip < 95 ? 4 : 10) && lv > dv_lv0[d]) {
			lv--;
		}
		if (lv != dv_lv[z]) {
			if (lv > dv_lv[z]) {
				dv_steps_down++;
			} else {
				dv_steps_up++;
			}
			dv_lv[z] = lv;
			moved = true;
		}
	}
	if (moved) {
		dv_apply();
	}
out:
	dv_poll_ms = dv_pi != 0 && tmax >= PI_ON - 5 ? 25 : 250;
	lck_mtx_unlock(a_gov_lock);
}

static void
acpm_thread(void *arg __unused, wait_result_t wr __unused)
{
	for (unsigned tick = 1;; tick++) {
		acpm_drain(dv_ch);
		dv_thermal();
		if (tick % (30000 / dv_poll_ms) == 0) { /* every 30 s, without anyone asking (a sysctl's reader moves the clocks) */
			lck_mtx_lock(a_gov_lock);
			printf("zacpm: now MIF %u INT %u A510 %u A715 %u X3 %u DSU %u BCI %u MHz; requests %u/%u/%u kHz (%llu/%llu/%llu "
			    "so far); levels %u/%u/%u; %d/%d/%d/%d C\n", dv_cur[0] / 1000, dv_cur[1] / 1000, dv_cur[2] / 1000,
			    dv_cur[3] / 1000, dv_cur[4] / 1000, dv_cur[5] / 1000, dv_cur[6] / 1000, dv_req[0], dv_req[1], dv_req[2],
			    dv_req_n[0], dv_req_n[1], dv_req_n[2], dv_lv[0], dv_lv[1], dv_lv[2], dv_temp[0], dv_temp[1], dv_temp[2],
			    dv_temp[3]);
			lck_mtx_unlock(a_gov_lock);
		}
		IOSleep(dv_poll_ms);
	}
}

static bool
dv_start(void)
{
	static bool tried;
	bool start = false;

	lck_mtx_lock(a_init_lock);
	if (!tried) {
		tried = true;
		start = true;
	}
	lck_mtx_unlock(a_init_lock);
	if (!start) {
		return dv_ok;
	}
	dv_ch = zacpm_channel(0);
	/*
	 * The temperatures: ACPM's TMU channel (9). It answered nothing only while the DVFS replies were left unread (the
	 * APM stalled on its full queue to us; fixed by acpm_drain): boot-arg zacpm_tmu=0 turns it off (clocks then keep
	 * the blind caps, dv_cap_blind).
	 */
	uint32_t tmu = 1;
	(void)PE_parse_boot_argn("zacpm_tmu", &tmu, sizeof(tmu));
	tm_ch = tmu ? zacpm_channel(9) : -1;
	if (dv_ch < 0 || !dv_tables()) {
		printf("zacpm: no DVFS channel or no level table: clocks left as the boot set them\n");
		return false;
	}
	for (uint32_t d = 0; d < DV_N; d++) {
		dv_boot[d] = dv_cur[d] = dv_get(d);
	}
	lck_mtx_lock(a_gov_lock);
	dv_caps(dv_cap_oc);
	for (uint32_t z = 0; z < 3; z++) {
		dv_lv[z] = dv_lv0[4 - z];
	}
	dv_ok = true;
	lck_mtx_unlock(a_gov_lock);
	for (uint32_t d = 0; d < DV_N; d++) {
		printf("zacpm: %s: %u levels, %u to %u MHz, top %u, at %u MHz from the boot\n", dv_name[d], dv_nlv[d],
		    dv_rate[d][dv_nlv[d] - 1] / 1000, dv_rate[d][0] / 1000, dv_rate[d][dv_lv0[d]] / 1000, dv_boot[d] / 1000);
	}
	thread_t th;
	if (kernel_thread_start(acpm_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
	return true;
}

/*
 * The CPU governor's requests (cpufreq.c), with the monitor's HVC 0xC6000041 meanings:
 *   op 0x200, arg flags (bit 0: Google's maxima, no overclock): the governor is there; returns 0
 *   op 0x100 + cl, arg i: the rate of cluster cl's i-th level from its top (kHz), 0 past the last
 *   op cl (0 A510, 1 A715, 2 X3), arg kHz (0: no request): returns the rate set
 * ~0 = not served.
 */
uint64_t
zacpm_cpu(uint32_t op, uint32_t arg)
{
	uint64_t r = ~0ull;

	if (a_gov_lock == NULL || !dv_start()) {
		return ~0ull;
	}
	lck_mtx_lock(a_gov_lock);
	if (op == 0x200) {
		if ((arg & 1) && !dv_guest) {
			dv_caps(dv_cap_google);
		}
		dv_guest = true;
		printf("zacpm: XNU governs the CPU clusters (%s)\n", (arg & 1) ? "Google's maxima" : "the fvmap's tops");
		dv_apply();
		r = 0;
	} else if (op >= 0x100 && op < 0x103) {
		const uint32_t d = 2 + (op - 0x100), i = dv_lv0[d] + arg;
		r = arg < DV_LV && i < dv_nlv[d] ? dv_rate[d][i] : 0;
	} else if (op <= 2) {
		dv_req_n[op]++;
		dv_req[op] = arg;
		dv_apply();
		r = dv_cur[2 + op];
	}
	lck_mtx_unlock(a_gov_lock);
	return r;
}

/*
 * The GPU's clocks (zuma_kbase.c), with HVC 0xC6000040's meanings: DOMAIN 7 (G3D) or 8 (G3DL2), KHZ (0: read).
 * Returns the rate asked or read, 0 = not served; also the GPU's temperature, the CPU zones' (BIG | MID << 8 |
 * LITTLE << 16, 0xFF unknown) and the X3, A715, A510 and MIF rates in MHz (16 bits each, in that order).
 */
uint64_t
zacpm_gpu(uint32_t domain, uint32_t khz, int64_t *gpu_temp, uint64_t *cpu_temps, uint64_t *mhz)
{
	uint64_t r;

	if (a_gov_lock == NULL || !dv_start() || (domain != 7 && domain != 8)) {
		return 0;
	}
	if (khz != 0) {
		lck_mtx_lock(a_gov_lock);
		if ((dv_gpu_hot || dv_blind) && khz > 580000) {
			khz = 580000;
		}
		lck_mtx_unlock(a_gov_lock);
		dv_set(domain, khz);
		r = khz;
	} else {
		r = dv_get(domain);
	}
	lck_mtx_lock(a_gov_lock);
	if (gpu_temp) {
		*gpu_temp = dv_temp[3];
	}
	if (cpu_temps) {
		*cpu_temps = (uint64_t)(dv_temp[0] < 0 ? 0xFF : dv_temp[0]) | (uint64_t)(dv_temp[1] < 0 ? 0xFF : dv_temp[1]) << 8 |
		    (uint64_t)(dv_temp[2] < 0 ? 0xFF : dv_temp[2]) << 16;
	}
	if (mhz) {
		*mhz = (uint64_t)(dv_cur[4] / 1000) | (uint64_t)(dv_cur[3] / 1000) << 16 | (uint64_t)(dv_cur[2] / 1000) << 32 |
		    (uint64_t)(dv_cur[0] / 1000) << 48;
	}
	lck_mtx_unlock(a_gov_lock);
	return r;
}

/* the memory rate the GPU needs at its clock (zuma_kbase.c gpu_mif()), 0 none */
void zacpm_gpu_mif(uint32_t mif_khz);
void
zacpm_gpu_mif(uint32_t mif_khz)
{
	if (a_gov_lock == NULL || !dv_start()) {
		return;
	}
	lck_mtx_lock(a_gov_lock);
	if (dv_gpu_mif != mif_khz) {
		dv_gpu_mif = mif_khz;
		dv_apply();
	}
	lck_mtx_unlock(a_gov_lock);
}

/* the video codec's clock (zuma_mfc.c; ACPM's domain 13) and the MIF rate it needs, 0 none */
void zacpm_codec(uint32_t khz, uint32_t mif_khz);
void
zacpm_codec(uint32_t khz, uint32_t mif_khz)
{
	if (a_gov_lock == NULL || !dv_start()) {
		return;
	}
	lck_mtx_lock(a_gov_lock);
	const bool faster = mif_khz > dv_codec_mif;
	dv_codec_mif = mif_khz;
	if (faster) {
		dv_apply();
	}
	dv_set(13, khz);
	if (!faster) {
		dv_apply();
	}
	lck_mtx_unlock(a_gov_lock);
}

/* the camera's front end (zuma_camera_fe.c): INTCAM, TNR and CAM (ACPM's domains 10 to 12) and the MIF rate; 0, 0: as booted */
void zacpm_camera(uint32_t khz, uint32_t mif_khz);
void
zacpm_camera(uint32_t khz, uint32_t mif_khz)
{
	if (a_gov_lock == NULL || !dv_start()) {
		return;
	}
	lck_mtx_lock(a_gov_lock);
	dv_camera_mif = mif_khz;
	for (uint32_t d = 10; d <= 12; d++) {
		dv_set(d, khz ? khz : 111000);
	}
	dv_apply();
	lck_mtx_unlock(a_gov_lock);
}

/* kern.hakios.acpm: the domains' rates, levels, temperatures and counters */
static int
acpm_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[1024];
	size_t n = 0;

	if (a_gov_lock == NULL) {
		return ENODEV;
	}
	lck_mtx_lock(a_gov_lock);
	n += snprintf(buf + n, sizeof(buf) - n, "ok %d emergency %d gpu_hot %d; temps X3 %d A715 %d A510 %d GPU %d C; ",
	    dv_ok, dv_emerg, dv_gpu_hot, dv_temp[0], dv_temp[1], dv_temp[2], dv_temp[3]);
	for (uint32_t d = 0; d < DV_N && n < sizeof(buf) - 64; d++) {
		n += snprintf(buf + n, sizeof(buf) - n, "%s %u ", dv_name[d], dv_cur[d] / 1000);
	}
	if (tm_ch >= 0) {
		const struct acpm_ch *c = &a_ch[tm_ch];
		n += snprintf(buf + n, sizeof(buf) - n, "MHz; TMU id %u len %u size %u tx %u/%u rx %u/%u full %llu, last rc %d %#x %#x; "
		    "blind %d", c->id, c->len, c->size, rd(c->txf), rd(c->txr), rd(c->rxf), rd(c->rxr), c->n_full, tm_last_rc,
		    tm_last[0], tm_last[1], dv_blind);
	}
	n += snprintf(buf + n, sizeof(buf) - n, "; requests %u/%u/%u kHz; %llu sets, steps down %llu up %llu, %llu emergencies; "
	    "DVFS channel %llu calls %llu timeouts %llu replies drained, TMU %llu/%llu\n", dv_req[0], dv_req[1], dv_req[2], dv_n_set, dv_steps_down,
	    dv_steps_up, dv_n_emerg, dv_ch >= 0 ? a_ch[dv_ch].n : 0, dv_ch >= 0 ? a_ch[dv_ch].n_timeout : 0, dv_ch >= 0 ? a_ch[dv_ch].n_drained : 0,
	    tm_ch >= 0 ? a_ch[tm_ch].n : 0, tm_ch >= 0 ? a_ch[tm_ch].n_timeout : 0);
	lck_mtx_unlock(a_gov_lock);
	return SYSCTL_OUT(req, buf, MIN(n, sizeof(buf)));
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, acpm, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, acpm_sysctl, "A",
    "ACPM: clocks, levels, temperatures");

/* kern.hakios.acpm_tmu: 1 turns the TMU channel's temperatures on (as boot-arg zacpm_tmu=1), 0 off */
static int
acpm_tmu_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int v = tm_ch >= 0, err = sysctl_handle_int(oidp, &v, 0, req);
	if (err != 0 || req->newptr == USER_ADDR_NULL) {
		return err;
	}
	if (a_gov_lock == NULL) {
		return ENODEV;
	}
	const int ch = v ? zacpm_channel(9) : -1;
	lck_mtx_lock(a_gov_lock);
	tm_ch = ch;
	lck_mtx_unlock(a_gov_lock);
	printf("zacpm: TMU channel %s by sysctl\n", ch >= 0 ? "on" : "off");
	return 0;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, acpm_tmu, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, acpm_tmu_sysctl, "I",
    "ACPM: temperatures through the TMU channel");

/* kern.hakios.acpm_int_idle: INT's rate (kHz) while the MIF is under 1352 MHz */
static int
acpm_int_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int v = (int)dv_int_idle, err = sysctl_handle_int(oidp, &v, 0, req);
	if (err != 0 || req->newptr == USER_ADDR_NULL) {
		return err;
	}
	if (v < 100000 || v > 1066000 || a_gov_lock == NULL) {
		return EINVAL;
	}
	lck_mtx_lock(a_gov_lock);
	dv_int_idle = (uint32_t)v;
	dv_apply();
	lck_mtx_unlock(a_gov_lock);
	return 0;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, acpm_int_idle, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, acpm_int_sysctl, "I",
    "ACPM: INT's rate while the MIF is low, kHz");

/* kern.hakios.c2: the cores' power-down idle (osfmk/arm64/psci_smp.c): write 1/0; reads the counters */
extern uint32_t psci_smp_c2;
extern uint64_t psci_smp_c2_tries, psci_smp_c2_returned, psci_smp_c2_resumed, psci_smp_c2_short;
/*
 * How deep the SoC has slept: the APM's own counts (its FLEXPMU_DBG buffer: acpm_get_buffer(), fw_header/framework.h, and
 * acpm_flexpmu_dbg.c), the PMU's wake-up registers (exynos-pm.c) and which PSCI sleeps BL31 has. Reads only.
 */
static uint32_t
acpm_buffer(const char *name, uint32_t bytes)
{
	const uint32_t plugins = rd(ACPM_INIT), n = MIN(rd(ACPM_INIT + 4), 32);

	for (uint32_t i = 0; i < n; i++) {
		if (plugins + 48 * (i + 1) > ACPM_SRAM_SIZE) {
			break;
		}
		const uint32_t ops = rd(plugins + 48 * i + 12);         /* struct plugin's plugin_ops */

		/* struct plugin_ops: build_version[48] at 16, its last byte 0; major at 64; buffers at 68 */
		if (ops == 0 || (ops & 3) != 0 || ops + 72 > ACPM_SRAM_SIZE || (rd(ops + 60) >> 24) != 0 || (rd(ops + 64) & 0xff) < 1) {
			continue;
		}
		uint32_t b = rd(ops + 68);

		for (uint32_t k = 0; k < 16 && b != 0 && (b & 3) == 0 && b + 24 <= ACPM_SRAM_SIZE; k++, b = rd(b + 8)) {
			uint32_t at[4] = { rd(b + 12), rd(b + 16), rd(b + 20), 0 };
			const uint32_t size = rd(b), address = rd(b + 4);

			if (strncmp((const char *)at, name, 12) == 0) {
				return size >= bytes && (address & 3) == 0 && address < ACPM_SRAM_SIZE - bytes ? address : 0;
			}
		}
	}
	return 0;
}

/*
 * Has the APM taken every message? (acpm_ipc.c is_acpm_ipc_flushed().) For the boot processor in the system's sleep, no lock:
 * the slowest rates asked for on the way there were still being set when SICD took the A510 cluster's power; the APM
 * waited 10 ms for that cluster's PLL, gave up on itself, and its watchdog restarted the phone (2026-12-23).
 */
bool zacpm_flushed(void);
bool
zacpm_flushed(void)
{
	for (uint32_t i = 0; i < ACPM_CHANNELS; i++) {
		if (a_ch[i].ok && rd(a_ch[i].txr) != rd(a_ch[i].txf)) {
			return false;
		}
	}
	return true;
}

extern int psci_smp_feature(uint32_t function);
extern void psci_sleep_deep_init(void);
extern uint32_t hakios_sicd, hakios_sicd_tick;

/* the system's sleep: 0 the boot processor waits in WFI, 1 it powers down, 3 the SoC may too (osfmk/arm64/psci_smp.c) */
static int
acpm_sicd_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int v = (int)hakios_sicd;
	const int err = sysctl_handle_int(oidp, &v, 0, req);

	if (err != 0 || req->newptr == USER_ADDR_NULL) {
		return err;
	}
	if (v < 0 || v > 3) {
		return EINVAL;
	}
	psci_sleep_deep_init();
	hakios_sicd = (uint32_t)v;
	return 0;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, sicd, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, acpm_sicd_sysctl, "I",
    "how deep the system sleeps: 0 WFI, 1 the boot processor off, 3 SICD");
SYSCTL_UINT(_kern_hakios, OID_AUTO, sicd_tick, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_sicd_tick, 0, "ms between looks in it");

static int
acpm_lpm_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	static vm_offset_t pmu;
	char line[640];
	size_t n = 0;

	if (!acpm_map()) {
		return ENODEV;
	}
	if (pmu == 0) {
		pmu = ml_io_map(0x15460000ULL, 0x4000);
	}
	const uint32_t f = acpm_buffer("FLEXPMU_DBG", 16 * 43);

	/* written 0 or 1: "MIF always on", the APM's debug switch (acpm_flexpmu_dbg.c) */
	if (req->newptr != USER_ADDR_NULL) {
		char in[4] = { 0 };
		const int err = SYSCTL_IN(req, in, MIN(req->newlen, sizeof(in) - 1));

		if (err != 0 || f == 0 || (in[0] != '0' && in[0] != '1')) {
			return err != 0 ? err : EINVAL;
		}
		*(volatile uint32_t *)(a_sram + f + 16 * 21 + 12) = in[0] - '0';
		return 0;
	}
	if (f != 0) {
#define LINE(d, i)      rd(f + 16 * (d) + 8 + 4 * (i))
		n += scnprintf(line + n, sizeof(line) - n, "SLEEP: soc down %u, mif down %u, early wake %u; SICD: soc down %u, mif down %u, "
		    "early wake %u; mif always on %u, mif asked for by %#x (%u); ", LINE(22, 1), LINE(23, 1), LINE(22, 0), LINE(24, 1),
		    LINE(25, 1), LINE(24, 0), LINE(21, 1), (LINE(10, 1) >> 16) & 0xff, LINE(10, 1) >> 24);
#undef LINE
	} else {
		n += scnprintf(line + n, sizeof(line) - n, "no FLEXPMU_DBG buffer; ");
	}
	if (pmu != 0) {
#define PMU(o)          (*(volatile uint32_t *)(pmu + (o)))
		n += scnprintf(line + n, sizeof(line) - n, "wake stat %#x %#x, enabled %#x %#x, eint masks %#x %#x %#x, SYSTEM_CTRL %#x, "
		    "INFORM0 %u, cpu0 %u; ", PMU(0x3950), PMU(0x3970), PMU(0x3944), PMU(0x3964), PMU(0x3a80), PMU(0x3a84), PMU(0x3a88),
		    PMU(0x3a10), PMU(0x800), PMU(0x860));
#undef PMU
	}
	n += scnprintf(line + n, sizeof(line) - n, "PSCI: CPU_SUSPEND %#x, SYSTEM_SUSPEND %#x", psci_smp_feature(0xC4000001u),
	    psci_smp_feature(0xC400000Eu));
	return SYSCTL_OUT(req, line, n + 1);
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, lpm, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, acpm_lpm_sysctl, "A",
    "how deep the SoC has slept: the APM's counts, the PMU's wake-up registers, PSCI's sleeps");

static int
acpm_c2_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[200];
	int n;

	if (req->newptr != USER_ADDR_NULL) {
		char in[8] = { 0 };
		int err = SYSCTL_IN(req, in, MIN(req->newlen, sizeof(in) - 1));
		if (err != 0) {
			return err;
		}
		const int v = in[0] == '1' || in[0] == 1;
		os_atomic_store(&psci_smp_c2, v ? 1 : 0, relaxed);
		printf("zacpm: cores' power-down idle %s by sysctl\n", v ? "on" : "off");
		return 0;
	}
	n = snprintf(buf, sizeof(buf), "on %u: %llu power-downs asked, %llu came back at once, %llu resumed from the reset "
	    "vector; %llu idles too short\n", psci_smp_c2, psci_smp_c2_tries, psci_smp_c2_returned, psci_smp_c2_resumed,
	    psci_smp_c2_short);
	return SYSCTL_OUT(req, buf, MIN((size_t)n, sizeof(buf)));
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, c2, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, acpm_c2_sysctl, "A",
    "the cores' power-down idle: write 1 or 0");

/* early, from hakios_drivers_init: the locks (the rest on first use) */
/*
 * The system's sleep (iokit/Kernel/IOCPU.cpp IOCPUSleepKernel(), on its way down and back): every domain at its slowest
 * level for the time asleep, then the governor's again. The rates stay as they were set while the processors are off,
 * and the A510 cluster kept what the sleep's own work had asked last (1.7 GHz seen on waking): 98 mW on its rail
 * through a sleep, against 60 awake and idle (the PMIC's meter, 2026-12-18).
 */
extern void (*hakios_cpu_sleep_hook)(bool asleep);
static void
zacpm_sleep(bool asleep)
{
	if (a_gov_lock == NULL || !dv_ok) {
		return;
	}
	lck_mtx_lock(a_gov_lock);
	dv_sleeping = asleep;
	if (asleep) {
		for (uint32_t d = 0; d < DV_N; d++) {
			if (dv_nlv[d] != 0) {
				dv_set_lv(d, dv_nlv[d] - 1);
			}
		}
	} else {
		dv_apply();
	}
	lck_mtx_unlock(a_gov_lock);
}

void hakios_zuma_acpm_init(void);
void
hakios_zuma_acpm_init(void)
{
	if (a_grp != NULL) {
		return;
	}
	a_grp = lck_grp_alloc_init("zuma_acpm", LCK_GRP_ATTR_NULL);
	a_init_lock = lck_mtx_alloc_init(a_grp, LCK_ATTR_NULL);
	a_gov_lock = lck_mtx_alloc_init(a_grp, LCK_ATTR_NULL);
	hakios_cpu_sleep_hook = zacpm_sleep;
}

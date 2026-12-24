/*
 * zuma_pps.h: direct charging (part of zuma_battery.c, which includes it: it shares that driver's bus, PD sink and thread).
 *
 * A USB-PD source with a programmable supply (PPS) is asked for about twice the battery's voltage, and NXP's PCA9468
 * (I2C 0x57 on hsi2c_11, "dc-mains" of the device tree) halves it at twice the current, straight into the cell: up to
 * 2.7 A in, 5.4 A out, where the main charger ends at 4.0 A. As google_cpm.c (choice, hand-over), pca9468_charger.c (the
 * chip, the steps) and google_dc_pps.c (the requests) do, with narrower limits. The pump has no charging loop of its own
 * worth the name: the current is what the source's voltage makes it, so this loop is the charger.
 *
 * Boot-arg zpps=  0 (default) nothing of this; 2 look only: the chip's registers and the source's offers in the log, nothing
 *                 written to the chip and nothing asked of the source; 1 charge with it.
 * sysctl kern.hakios.pps     the state in a line and the chip's registers
 *        kern.hakios.pps_ma  most into the cell, mA; 0: stop, and do not start
 *
 * Hand-over (google_cpm.c gcpm_pps_wlc_dc_work): main charger off (CHG_CNFG_00 mode 0 with CP_EN), PPS contract, pump on; back:
 * pump in standby, a fixed contract, main charger on. One of the two at a time, never both.
 *
 * What stops it:
 *  - the pump's own watchdog, 8 s (Samsung's public pca9468 driver: 1/2/4/8 s; any access feeds it): a stopped kernel;
 *  - the source: with no Request for 12-15 s it resets the port (USB PD, tPPSTimeout);
 *  - the pump's limits: input current 150-250 mA over the target, cell at 4.40 V, input 20 % over twice the output;
 *  - this loop, every 0.5-1 s, at anything out of its place (zp_faulty()): the pump off, the main charger on, and no other try
 *    before the cable has been out;
 *  - any change of the contract that is not this loop's (zpps_cut()): capabilities, resets, the cable out.
 */

#define PCA                     0x57
#define PC_ID                   0x18            /* DEVICE_INFO: PCA9468_DEVICE_ID */
#define PC_STS                  0x01            /* INT1 MSK STS, STS_A B C D, then the ADC from 0x08 to 0x10 */
#define PC_IIN_CTRL             0x21
#define PC_START_CTRL           0x22            /* STANDBY_EN bit 5, REV_IIN_DET bit 4, FSW 3:0, EN_CFG bit 6 */
#define PC_STANDBY              0x20
#define PC_ADC_CFG              0x24
#define PC_TEMP_CTRL            0x25
#define PC_V_FLOAT              0x27
#define PC_SAFETY               0x28            /* WATCHDOG_EN bit 7, its time 6:5, OV_DELTA 1:0 */
#define PC_NTC_TH_1             0x29
#define PC_ADC_ACCESS           0x30
#define PC_ADC_ADJUST           0x31
#define PC_ADC_IMPROVE          0x3D
#define PC_ADC_MODE             0x3F

#define ZP_IIN_MAX              2700            /* pca9468,input-current-limit (zuma-shiba-charging.dtsi) */
#define ZP_MA_MIN               1000            /* a PPS source goes no lower */
#define ZP_MV_MAX               10500           /* pca9468,ta-max-vol (zuma-shusky-charging.dtsi) */
#define ZP_FV                   4300            /* the cell's voltage held here; Google goes on to 4350 (dc_limit-vbatt) */
#define ZP_CELL_MAX             4350            /* over it: off at once */
#define ZP_CHIP_FV              4400            /* the pump's own ceiling */
#define ZP_START_MV_LO          3500
#define ZP_START_MV_HI          4150
#define ZP_T_START_LO           200             /* 0.1 C: under 20 C the table gives no more than the main charger does */
#define ZP_T_START_HI           380
#define ZP_T_LO                 180
#define ZP_T_HI                 420

enum { ZP_IDLE, ZP_ASK, ZP_SETTLE, ZP_START, ZP_RUN, ZP_BACK };
static const char *const zp_names[] = { "idle", "asking", "settling", "starting", "charging", "going back" };

static uint32_t zp_mode;                        /* boot-arg zpps */
static uint32_t zp_cap_ma = 5400;               /* kern.hakios.pps_ma */

struct zp_adc { int32_t iin, vin, vout, vbat, die; uint8_t s[7]; };     /* mA, mV, C; INT1 .. STS_D */

static struct {
	uint32_t state;
	bool chip, blocked;                     /* the chip is there; no more until the cable has been out */
	uint64_t next, t, req_t, begun;         /* when to look again; the state's, the last request's and the session's start */
	char why[64];
	uint32_t pos, src_ma, src_mv, src_mw;   /* the source's programmable supply and its power */
	uint32_t mv, ma;                        /* the last request */
	uint32_t want, cc, tier;                /* input current wanted; into the cell at most */
	uint32_t refused, errors, tries, sessions, calm;
	uint32_t bad, apart, high, done, wrong;  /* looks in a row */
	uint32_t noprog, raised;
	uint64_t hold;                          /* the voltage is left where it is until then */
	int32_t last_iin, last_t, soc_t;
	uint64_t soc_at;
	int32_t gain;                           /* the input current's correction, % */
	uint8_t iin_code;
	uint32_t seen, runs, stops, asked;
	struct zp_adc a;
	int32_t ibat, vcell, t_dc;
} zp;

static bool
zp_after(uint64_t now, uint64_t since, uint32_t ms)
{
	return now > since && now - since > ms_abs(ms);
}

static bool
pc_up(uint8_t reg, uint8_t mask, uint8_t val)
{
	uint8_t v = 0;

	if (!rd8(PCA, reg, &v, 1)) {
		return false;
	}
	return w8(PCA, reg, (uint8_t)((v & ~mask) | (val & mask)));
}

/* the pump off, read back; the watchdog after it */
static bool
pc_standby(void)
{
	uint8_t v = 0;

	for (unsigned i = 0; i < 3; i++) {
		if (pc_up(PC_START_CTRL, PC_STANDBY, PC_STANDBY) && rd8(PCA, PC_START_CTRL, &v, 1) && (v & PC_STANDBY)) {
			delay(5000);
			(void)pc_up(PC_SAFETY, 0x80, 0);
			return true;
		}
	}
	return false;
}

static bool
pc_iin_limit(uint32_t ma)
{
	uint32_t code = (ma + 50) / 100 + 1;    /* 100 mA steps, one above, as pca9468_set_input_current() */

	code = code > 0x1D ? 0x1D : code;
	if (zp.iin_code == code) {
		return true;
	}
	if (!pc_up(PC_IIN_CTRL, 0xBF, (uint8_t)code)) {         /* LIMIT_INCREMENT_EN (bit 7) off */
		return false;
	}
	zp.iin_code = (uint8_t)code;
	return true;
}

/* the chip set up, still in standby (pca9468_hw_init(), pca9468_start_direct_charging()) */
static bool
pc_setup(uint32_t ma)
{
	static const int8_t gain[16] = { 0, 1, 2, 3, 4, 5, 6, 7, -8, -7, -6, -5, -4, -3, -2, -1 };
	uint8_t id = 0, v = 0, back[2] = { 0, 0 };

	zp.iin_code = 0;
	if (!rd8(PCA, 0x00, &id, 1) || id != PC_ID) {
		return false;
	}
	if (!pc_up(PC_START_CTRL, 0x7F, PC_STANDBY | 0x10 | 3) ||       /* standby, reverse current detected, 980 kHz */
	    !w8(PCA, 0x02, 0xFF) ||                                     /* no interrupts: it is looked at */
	    !w8(PCA, PC_ADC_CFG, 0x6E) ||                               /* die, input current, VBAT, VIN, VOUT */
	    !w8(PCA, PC_ADC_ACCESS, 0x5B) || !w8(PCA, PC_ADC_MODE, 0x10) || !w8(PCA, PC_ADC_ACCESS, 0x00) ||
	    !rd8(PCA, PC_ADC_ADJUST, &v, 1) ||
	    !pc_iin_limit(ma) ||
	    !w8(PCA, PC_V_FLOAT, (ZP_CHIP_FV - 3725) / 5) ||
	    !pc_up(PC_TEMP_CTRL, 0x05, 0) ||                            /* no NTC on it, no dither: as Google's */
	    !w8(PCA, PC_NTC_TH_1, 0) || !pc_up(PC_NTC_TH_1 + 1, 0x03, 0) ||
	    !pc_up(PC_SAFETY, 0xE3, 0x60 | 2)) {                        /* input at most 20 % over 2 x output; watchdog 8 s, not yet on */
		return false;
	}
	zp.gain = gain[v >> 4];
	return rd8(PCA, PC_V_FLOAT, back, 2) && back[0] == (ZP_CHIP_FV - 3725) / 5 && (back[1] & 0xE3) == (0x60 | 2) &&
	       rd8(PCA, PC_START_CTRL, &v, 1) && (v & PC_STANDBY);
}

/* pca9468_set_charging(true), its first half; the second 200 ms later */
static bool
pc_on(void)
{
	uint8_t v = 0;

	return w8(PCA, PC_ADC_ACCESS, 0x5B) && pc_up(PC_ADC_IMPROVE, 0x08, 0) && w8(PCA, 0x41, 0x00) && w8(PCA, 0x43, 0x01) &&
	       w8(PCA, 0x4B, 0x00) && pc_up(PC_SAFETY, 0x80, 0x80) && rd8(PCA, PC_SAFETY, &v, 1) && (v & 0xE0) == 0xE0 &&
	       pc_up(PC_START_CTRL, PC_STANDBY, 0);
}

static bool
pc_on_after(void)
{
	return pc_up(PC_ADC_IMPROVE, 0x08, 0x08) && w8(PCA, PC_ADC_ACCESS, 0x00);
}

static bool
pc_look(struct zp_adc *a)
{
	uint8_t b[16];
	const uint8_t *r = b + 7;               /* 0x08 .. */
	int32_t ua;

	if (!rd8(PCA, PC_STS, b, sizeof(b))) {
		return false;
	}
	memcpy(a->s, b, 7);
	ua = (r[0] | (r[1] & 3) << 8) * 4890;
	ua += (ua - 900000) / 100 * zp.gain;
	ua -= 11520;                            /* what it uses itself at 980 kHz (iin_fsw_cfg) */
	a->iin = ua > 0 ? ua / 1000 : 0;
	a->vin = ((r[2] >> 4) | (r[3] & 0x3F) << 4) * 16;
	a->vout = ((r[3] >> 6) | r[4] << 2) * 5;
	a->vbat = (r[5] | (r[6] & 3) << 8) * 5;
	a->die = (935 - ((r[6] >> 2) | (r[7] & 0xF) << 6)) * 435 / 1000;
	return true;
}

/*
 * The pump's enable pin, GPIO1 of the main PMIC (google,dc-en, on by default there): its register (output enabled bit 6, level
 * bit 5), -1 not read; SET: made an output, high.
 */
static int
zp_enable_pin(bool set)
{
	uint32_t c[4] = { 0x06 | (0x0Cu << 8), 0, 0, 0 }, u[4] = { 0x06 | (0x0Cu << 8), 2u | (0x60u << 8) | (0x60u << 16), 0, 0 };

	if (!od_open() || (set && od_xfer(u) != 0) || od_xfer(c) != 0) {
		return -1;
	}
	return (int)((c[1] >> 8) & 0xFF);
}

/* the main charger: on is its buck (the tick's chg_policy() then starts the charge); off is mode 0 with CP_EN, all else as it is */
static bool
zp_main(bool on)
{
	uint8_t v = 0, want, back = 0;

	if (!rd8(CHG, 0xB9, &v, 1)) {
		return false;
	}
	want = (uint8_t)((v & 0x10) | (on ? 0x04 : 0x20));
	if (!w8(CHG, 0xB9, want) || !rd8(CHG, 0xB9, &back, 1) || (back & 0x3F) != want) {
		return false;
	}
	chg_regs[9] = back;
	chg_writes++;
	return true;
}

/* does the direct charger hold the charge? (chg_policy() stays away then) */
static bool zpps_owns(void) { return zp.state != ZP_IDLE; }
static bool zpps_charging(void) { return zp.state == ZP_RUN; }
static bool zpps_wants(void) { return zp_mode == 1 && zp.chip; }        /* (the PPS supply is in our Sink_Capabilities) */

/* the pump off now. LATCH: not again before the cable has been out */
static void
zp_off(const char *why, bool latch)
{
	const bool off = pc_standby();

	strlcpy(zp.why, why, sizeof(zp.why));
	zp.blocked = zp.blocked || latch;
	zp.stops++;
	zp.state = ZP_BACK;
	zp.t = zp.req_t = mach_absolute_time();
	zp.next = 0;
	zp.errors = 0;
	if (!off) {
		pd_low_only = true;             /* 5 V cannot drive it: no other contract while it does not answer */
		zp.blocked = true;
	}
	printf("zpps: %s: pump %s%s (cell %d mV %d mA %d.%d C; pump %d mA in, %d mV in, %d mV cell, %d C, status %02x %02x %02x %02x %02x; "
	    "asked %u mV %u mA)\n", why, off ? "off" : "DOES NOT ANSWER, 5 V only", latch ? ", not again before the cable is out" : "",
	    zp.vcell, zp.ibat, zp.t_dc / 10, zp.t_dc % 10, zp.a.iin, zp.a.vin, zp.a.vbat, zp.a.die, zp.a.s[0], zp.a.s[2], zp.a.s[3],
	    zp.a.s[4], zp.a.s[5], zp.mv, zp.ma);
}

/* from the PD sink, before it does anything else: the contract is not ours any more */
static void
zpps_cut(const char *why)
{
	if (zp.state != ZP_IDLE && zp.state != ZP_BACK) {
		zp_off(why, false);
		zp.sessions++;                  /* (a source that does this every time is left alone soon) */
	}
	zp.next = 0;
}

/* the cable is out: what it did wrong is forgotten, unless it is the pump that does not answer */
static void
zpps_unplugged(void)
{
	zpps_cut("the cable is out");
	if (!pd_low_only) {
		zp.blocked = false;
		zp.sessions = 0;
	}
}

static uint64_t
zp_stop(uint64_t now, const char *why, bool latch)
{
	zp_off(why, latch);
	if (pd_state == PD_READY && pd_pps) {
		pd_request(now);                /* the best fixed supply, as before */
	}
	return now + ms_abs(20);
}

/* google,chg-cc-limits for this cell: what may go in, mA, at T (0.1 C) in tier TIER, less when warm */
static uint32_t
zp_limit(int32_t t_dc, uint32_t mv)
{
	uint32_t pct = 0, ma;

	while (zp.tier < 3 && mv >= chg_cv_mv[zp.tier]) {
		zp.tier++;
	}
	for (int i = 0; i < 6; i++) {
		if (t_dc >= chg_temp_dc[i] && t_dc < chg_temp_dc[i + 1]) {
			pct = chg_cc_pct[i][zp.tier];
		}
	}
	/* google,aact-cc-limits: 110 % from 300 cycles, 100 % from 1000 */
	pct = MIN(pct, zc_cycles >= 1000 ? 100u : zc_cycles >= 300 ? 110u : 120u);
	ma = pct * BAT_CAP_MAH / 100;
	ma = t_dc >= 405 ? MIN(ma, 3000u) : t_dc >= 390 ? MIN(ma, 4000u) : t_dc >= 370 ? MIN(ma, 4500u) : ma;
	/* the processors hot, or the pump itself: less heat from here */
	if (zp.soc_t >= 80 || zp.a.die >= 85) {
		ma = MIN(ma, 3000u);
	}
	return ma;
}

static void
zp_soc_temp(uint64_t now)
{
	uint64_t cpu = 0xFFFFFF;
	int64_t gpu = -1;

	if (zp.soc_at != 0 && !zp_after(now, zp.soc_at, 5000)) {
		return;
	}
	zp.soc_at = now;
	(void)zacpm_gpu(7, 0, &gpu, &cpu, NULL);
	zp.soc_t = gpu > 0 && gpu < 200 ? (int32_t)gpu : 0;
	for (int i = 0; i < 3; i++) {
		const int32_t c = (int32_t)((cpu >> (8 * i)) & 0xFF);
		zp.soc_t = c != 0xFF && c > zp.soc_t ? c : zp.soc_t;
	}
	zp.soc_t = zp.soc_t ? zp.soc_t : 80;    /* not known: as if hot */
}

/* the programmable supply to use: reaches 10.5 V, starts under 7 V, 2.25 A at least; the most current, then the least voltage */
static bool
zp_pick(void)
{
	uint32_t best = 0, best_ma = 0, best_mv = 0;

	zp.src_mw = 0;
	for (uint32_t i = 0; i < pd_nsrc && i < 7; i++) {
		const uint32_t p = pd_src[i];
		if (p >> 30 == 0) {
			zp.src_mw = MAX(zp.src_mw, ((p >> 10) & 0x3FF) * 50 * ((p & 0x3FF) * 10) / 1000);
		} else if (p >> 28 == 0xC) {
			const uint32_t max = ((p >> 17) & 0xFF) * 100, min = ((p >> 8) & 0xFF) * 100, ma = (p & 0x7F) * 50;
			if (max >= ZP_MV_MAX && min <= 7000 && ma >= 2250 && (ma > best_ma || (ma == best_ma && max < best_mv))) {
				best = i + 1;
				best_ma = ma;
				best_mv = max;
			}
		}
	}
	zp.pos = best;
	zp.src_ma = best_ma;
	zp.src_mv = best_mv;
	return best != 0 && zp.src_mw >= 18000;
}

static bool
zp_gauge(void)
{
	uint16_t st = 0, vc = 0, cur = 0, tmp = 0;

	if (!fg_rd(FG_STATUS, &st) || !fg_rd(FG_VCELL, &vc) || !fg_rd(0x0A, &cur) || !fg_rd(FG_TEMP, &tmp) || (st & FG_STATUS_POR)) {
		return false;
	}
	zp.vcell = (int32_t)((uint32_t)vc * 5 / 64);        /* 78.125 uV */
	zp.ibat = (int32_t)(int16_t)cur * 5 / 16;       /* 1.5625 uV over 5 mOhm */
	zp.t_dc = (int32_t)(int16_t)tmp * 10 / 256;
	return true;
}

/* the request: 0 sent, 1 not now, -1 not sent */
static int
zp_ask(uint64_t now, uint32_t mv, uint32_t ma)
{
	uint8_t cc = 0;
	int r;

	mv -= mv % 20;
	ma -= ma % 50;
	if (pd_state != PD_READY) {
		return 1;
	}
	/* PD 3.0: a sink speaks first only while the source shows Rp 3.0 A (SinkTxOK); but a contract about to lapse goes first */
	if (rd8(TCPC, 0x1D, &cc, 1) && (cc & 3) != 3 && ((cc >> 2) & 3) != 3 && !zp_after(now, zp.req_t, 7000)) {
		return 1;
	}
	r = pd_request_pps(zp.pos, mv, ma);
	if (r != 0) {
		return r == -2 ? 1 : -1;
	}
	zp.mv = mv;
	zp.ma = ma;
	zp.req_t = now;
	zp.asked++;
	return 0;
}

/* may it start? the reason why not, NULL yes */
static const char *
zp_ready(uint64_t now)
{
	const int32_t mv = zc_last.voltage_uv / 1000, t = zc_last.temperature_hundredths / 10;

	if (!zc_last.external || pd_state != PD_READY || pd_pps || pd_mv == 0) {
		return "no PD contract";
	}
	if (pd_rev < 2 || !zp_pick()) {
		return "the source has no fitting programmable supply (PPS to 11 V, 2.25 A)";
	}
	if (zp_mode != 1) {
		return "zpps=2: look only";
	}
	if (zp.blocked) {
		return NULL;                    /* (why says it already) */
	}
	if (zp.sessions >= 3) {
		return "three starts with this cable: enough";
	}
	if ((chg_regs[9] & 0xF) != 5 || zc_last.status != 1) {
		return "the main charger does not charge";
	}
	if (t < ZP_T_START_LO || t > ZP_T_START_HI) {
		return "the cell is too cold or too warm";
	}
	if (mv < ZP_START_MV_LO || mv > ZP_START_MV_HI) {
		return "the cell's voltage is outside 3.50-4.15 V";
	}
	if (zp_cap_ma < 2 * ZP_MA_MIN) {
		return "kern.hakios.pps_ma does not let it";
	}
	zp.tier = 0;
	zp.a.die = 0;
	zp_soc_temp(now);
	if (zp_limit(t, (uint32_t)mv) < 4200) {
		return "the main charger gives as much";
	}
	return "";
}

static uint64_t
zp_begin(uint64_t now)
{
	if (!zp_gauge() || zp.vcell < ZP_START_MV_LO || zp.vcell > ZP_START_MV_HI + 50 || zp.t_dc < ZP_T_START_LO || zp.t_dc > ZP_T_START_HI) {
		zp.calm = 0;
		return now + ms_abs(5000);
	}
	zp.sessions++;
	zp.bad = zp.apart = zp.high = zp.done = zp.wrong = zp.noprog = zp.raised = zp.errors = zp.calm = zp.tries = 0;
	zp.hold = zp.soc_at = 0;
	zp.last_iin = 0;
	zp.last_t = zp.t_dc;
	zp.cc = 0;
	bzero(&zp.a, sizeof(zp.a));
	zp.why[0] = 0;
	if (!pc_setup(ZP_MA_MIN + 400)) {
		strlcpy(zp.why, "the pump does not take its settings", sizeof(zp.why));
		zp.blocked = true;
		printf("zpps: %s\n", zp.why);
		return now + ms_abs(5000);
	}
	zp.begun = zp.t = zp.req_t = now;
	zp.refused = pd_n_refused;
	zp.mv = zp.ma = 0;
	zp.state = ZP_ASK;
	if (!zp_main(false)) {
		return zp_stop(now, "the main charger does not go off", true);
	}
	printf("zpps: start: cell %d mV %d.%d C, supply %u (%u mV %u mA, %u mW)\n", zp.vcell, zp.t_dc / 10, zp.t_dc % 10, zp.pos,
	    zp.src_mv, zp.src_ma, zp.src_mw);
	return now;
}

/* anything out of its place: the reason, NULL if nothing */
static const char *
zp_faulty(const struct zp_adc *a)
{
	const uint8_t sts = a->s[2], sa = a->s[3], sb = a->s[4];

	if (!(sb & 0x10)) {
		return (sb & 0x01) ? "the pump's watchdog ran out" : "the pump stopped by itself";
	}
	if (!(sts & 0x80) || (sts & 0x45) || ((sts & 0x08) && (sb & 0x60)) || (sa & 0x1E)) {
		return "the pump reports a fault";              /* V_OK, NTC, temperature, timer, over-current, short, over-voltage */
	}
	if (zp.vcell >= ZP_CELL_MAX || a->vbat >= ZP_CELL_MAX + 100) {
		return "the cell's voltage is too high";
	}
	if (zp.t_dc < ZP_T_LO || zp.t_dc >= ZP_T_HI) {
		return "the cell is too cold or too warm";
	}
	if (zp.t_dc - zp.last_t > 30 || zp.last_t - zp.t_dc > 30) {
		return "the cell's temperature jumps";
	}
	if (a->die >= 100) {
		return "the pump is too hot";
	}
	if (a->iin > ZP_IIN_MAX + 400 || zp.ibat > 5800 || a->vin > ZP_MV_MAX + 500) {
		return "current or voltage over the limit";
	}
	zp.apart = a->vbat - zp.vcell > 200 || zp.vcell - a->vbat > 200 ? zp.apart + 1 : 0;
	if (zp.apart >= 3) {
		return "the pump and the gauge disagree on the cell's voltage";
	}
	zp.high = a->iin > (int32_t)MAX(zp.want, (uint32_t)ZP_MA_MIN) + 400 || zp.ibat > (int32_t)zp.cc + 400 ? zp.high + 1 : 0;
	if (zp.high >= 4) {
		return "the current does not come down";
	}
	zp.wrong = a->iin > 700 && zp.ibat <= 0 ? zp.wrong + 1 : 0;
	if (zp.wrong >= 20) {
		return "current goes in and none reaches the cell";
	}
	return NULL;
}

/* one look and one step: constant current by the source's current limit and voltage, then constant voltage */
static uint64_t
zp_run(uint64_t now)
{
	struct zp_adc a;
	const char *why;
	uint32_t mv = zp.mv, ma = zp.ma, was = zp.want, top;
	int32_t iin, want;
	bool over, under;

	if (!pc_look(&a) || !zp_gauge()) {
		if (++zp.bad >= 2) {
			return zp_stop(now, "the pump or the gauge does not answer", true);
		}
		return now + ms_abs(200);
	}
	zp.bad = 0;
	zp.a = a;
	if ((why = zp_faulty(&a)) != NULL) {
		return zp_stop(now, why, true);
	}
	zp.last_t = zp.t_dc;
	if (pd_n_refused != zp.refused) {
		return zp_stop(now, "the source refuses", true);
	}
	if (!pd_pps && pd_state == PD_READY) {
		return zp_stop(now, "the programmable contract is gone", true);
	}
	if (zp_after(now, zp.req_t, 9500)) {
		return zp_stop(now, "the source was not asked in time", true);
	}
	if (zp_after(now, zp.begun, 90 * 60 * 1000)) {
		return zp_stop(now, "90 minutes", true);
	}
	zp_soc_temp(now);
	zp.cc = MIN(zp_limit(zp.t_dc, (uint32_t)MAX(zp.vcell, 0)), zp_cap_ma);
	zp.want = MIN(MIN(zp.cc / 2, (uint32_t)ZP_IIN_MAX), zp.src_ma);
	zp.want -= zp.want % 50;
	if (zp.want < ZP_MA_MIN) {
		return zp_stop(now, "so little is left to the main charger", false);
	}
	if (zp.want != was && !pc_iin_limit(zp.want + 150)) {
		return zp_stop(now, "the pump's current limit is not taken", true);
	}
	iin = a.iin;
	want = (int32_t)zp.want;

	/* the end: at the voltage, and no more current than the main charger gives */
	zp.done = (zp.vcell >= ZP_FV - 15 && iin + 100 < MIN(want, 2000)) || zp.vcell >= ZP_FV + 25 ? zp.done + 1 : 0;
	if (zp.done >= 5) {
		return zp_stop(now, "done: the main charger ends it", true);
	}

	over = iin > want + 50 || (a.s[3] & 0x80) || zp.vcell >= ZP_FV || zp.ibat > (int32_t)zp.cc;
	under = !over && iin + 50 < want && zp.vcell < ZP_FV - 15 && zp.ibat + 100 < (int32_t)zp.cc;
	top = MIN(MIN((uint32_t)ZP_MV_MAX, zp.src_mv), 2 * (uint32_t)zp.vcell + 1000);
	top -= top % 20;
	if (zp.want != was) {
		zp.hold = 0;
		zp.noprog = zp.raised = 0;
	}
	if (ma > zp.want) {
		ma = zp.want;
	} else if (over) {
		mv -= iin > want + 200 ? 60 : 20;
		zp.noprog = zp.raised = 0;
	} else if (under && ma < zp.want) {
		ma = MIN(ma + 100, zp.want);
	} else if (under && now >= zp.hold && mv < top) {
		/* four steps that brought nothing: the source is at its current limit; back, and the voltage left alone for 10 s */
		zp.noprog = iin < zp.last_iin + 10 ? zp.noprog + 1 : 0;
		zp.raised = zp.noprog ? zp.raised : 0;
		if (zp.noprog >= 4) {
			mv -= zp.raised;
			zp.noprog = zp.raised = 0;
			zp.hold = now + ms_abs(10000);
		} else {
			const uint32_t step = want - iin > 200 ? 40 : 20;
			if ((mv + step) * ma / 1000 <= zp.src_mw) {
				mv += step;
				zp.raised += step;
			}
		}
	}
	zp.last_iin = iin;
	mv = MIN(mv, top);
	mv = MAX(mv, 2 * (uint32_t)zp.vcell);
	mv -= mv % 20;
	if (mv != zp.mv || ma != zp.ma || zp_after(now, zp.req_t, 5000)) {
		const bool changed = mv != zp.mv || ma != zp.ma;
		const int r = zp_ask(now, mv, ma);
		if (r < 0 && ++zp.errors >= 3) {
			return zp_stop(now, "the source does not hear", true);
		}
		if (r != 0) {
			return now + ms_abs(100);
		}
		zp.errors = 0;
		return now + ms_abs(changed ? 500 : 1000);
	}
	return now + ms_abs(1000);
}

/* one turn of the state machine, on the battery thread: when the next is due */
static uint64_t
zpps_step(uint64_t now)
{
	const char *why;
	uint8_t vb[2] = { 0, 0 };
	uint32_t vbus;
	int r;

	switch (zp.state) {
	case ZP_IDLE:
		if (pd_state == PD_DETACHED) {
			/* (the 5 V rule ends with the cable, and only if the pump is off) */
			pd_low_only = pd_low_only && !pc_standby();
		}
		why = zp_ready(now);
		if (why == NULL || why[0] != 0) {
			if (why != NULL && strncmp(zp.why, why, sizeof(zp.why) - 1) != 0) {
				strlcpy(zp.why, why, sizeof(zp.why));
				if (zc_last.external) {
					printf("zpps: not now: %s\n", why);
				}
			}
			zp.calm = 0;
			return now + ms_abs(5000);
		}
		if (++zp.calm < 3) {                    /* three looks in a row, 5 s apart */
			return now + ms_abs(5000);
		}
		return zp_begin(now);

	case ZP_ASK:
		if (pd_n_refused != zp.refused) {
			return zp_stop(now, "the source refuses", true);
		}
		if (zp.mv != 0 && pd_state == PD_READY && pd_pps && pd_mv == zp.mv) {
			zp.state = ZP_SETTLE;
			zp.t = now;
			return now + ms_abs(100);
		}
		if (zp_after(now, zp.t, 2000)) {
			return zp_stop(now, "no programmable contract", true);
		}
		if (zp.mv == 0) {                       /* twice the cell and 0.4 V; at every new try 0.1 V more */
			r = zp_ask(now, 2 * (uint32_t)zp.vcell + 400 + 100 * zp.tries, ZP_MA_MIN);
			if (r < 0 && ++zp.errors >= 3) {
				return zp_stop(now, "the source does not hear", true);
			}
		}
		return now + ms_abs(20);

	case ZP_SETTLE:
		if (pd_state != PD_READY || !pd_pps || !rd8(TCPC, 0x70, vb, 2)) {
			return zp_stop(now, "the contract did not hold", true);
		}
		vbus = vb[0] | (uint32_t)vb[1] << 8;
		vbus = ((vbus & 0x3FF) * 25) << ((vbus >> 10) & 3);
		if (vbus + 400 < zp.mv || vbus > zp.mv + 400) {
			if (zp_after(now, zp.t, 1500)) {
				printf("zpps: %u mV asked, %u mV on the cable\n", zp.mv, vbus);
				return zp_stop(now, "the voltage is not the one asked for", true);
			}
			return now + ms_abs(100);
		}
		if (!pc_on()) {
			return zp_stop(now, "the pump does not start", true);
		}
		zp.state = ZP_START;
		zp.t = now;
		return now + ms_abs(200);

	case ZP_START:
		if (!zp_gauge() || !pc_look(&zp.a)) {
			return zp_stop(now, "the pump or the gauge does not answer", true);
		}
		if (zp.a.s[4] & 0x10) {                 /* ACTIVE */
			if (!pc_on_after()) {
				return zp_stop(now, "the pump does not take its settings", true);
			}
			zp.state = ZP_RUN;
			zp.runs++;
			zp.want = 0;
			printf("zpps: the pump runs: %d mA in at %d mV, cell %d mV (gauge %d)\n", zp.a.iin, zp.a.vin, zp.a.vbat, zp.vcell);
			zc_kick = 1;
			return now;
		}
		if (!zp_after(now, zp.t, 500)) {
			return now + ms_abs(100);
		}
		/* in standby for want of voltage (reverse current seen): again a little higher, three times as Google's; else a fault */
		if (++zp.tries > 3 || !(zp.a.s[4] & 0x04) || (zp.a.s[3] & 0x1E) || !pc_standby()) {
			return zp_stop(now, "the pump does not become active", true);
		}
		zp.state = ZP_ASK;
		zp.t = now;
		zp.mv = 0;
		return now + ms_abs(100);

	case ZP_RUN:
		return zp_run(now);

	case ZP_BACK:
		if (pd_low_only && pc_standby()) {
			printf("zpps: the pump answers again: off\n");
			pd_low_only = false;
		}
		if (pd_state == PD_READY && pd_pps) {
			if (zp_after(now, zp.req_t, 1000)) {
				zp.req_t = now;
				if (++zp.errors > 3) {
					pd_hard_reset(now);
				} else {
					pd_request(now);
				}
			}
			return now + ms_abs(50);
		}
		if (pd_state != PD_READY && pd_state != PD_DETACHED && pd_state != PD_GAVE_UP && !zp_after(now, zp.t, 10000)) {
			return now + ms_abs(50);
		}
		if (!zp_main(true)) {
			printf("zpps: the main charger does not come back: again\n");
			return now + ms_abs(1000);
		}
		zp.state = ZP_IDLE;
		zp.calm = 0;
		zc_kick = 1;                            /* the tick: chg_policy() starts the charge, iOS is told */
		printf("zpps: back to the main charger\n");
		return now + ms_abs(5000);
	}
	return now + ms_abs(5000);
}

/* a restart: not left to the watchdog, and the charger as the bootloader knows it. (Any thread; the loop sees the pump off.) */
static void
zpps_restart(void)
{
	if (zp.state != ZP_IDLE) {
		zp_mode = 0;
		(void)pc_standby();
		(void)zp_main(true);
	}
}

static size_t
zp_registers(char *s, size_t n)
{
	static const struct { uint8_t from, n; } part[] = { { 0x00, 17 }, { 0x21, 10 }, { 0x30, 2 }, { 0x3D, 3 }, { 0x40, 16 } };
	size_t at = 0;

	for (unsigned i = 0; i < sizeof(part) / sizeof(part[0]); i++) {
		uint8_t v[17];
		const bool ok = rd8(PCA, part[i].from, v, part[i].n);
		at += (size_t)scnprintf(s + at, n - at, "%s%02x:%s", i ? " | " : "", part[i].from, ok ? "" : " no answer");
		for (unsigned k = 0; ok && k < part[i].n; k++) {
			at += (size_t)scnprintf(s + at, n - at, " %02x", v[k]);
		}
	}
	return at;
}

/* on the battery thread, before anything else. Whatever the boot-arg: a charge a crash cut short leaves the main charger off */
static void
zpps_init(void)
{
	uint8_t v = 0;
	char s[400];

	if (rd8(CHG, 0xB9, &v, 1) && (v & 0x2F) == 0x20) {
		const bool off = pc_standby();
		printf("zpps: the direct charge of the last run was cut short: pump %s, main charger %s\n", off ? "off" : "does not answer",
		    zp_main(true) ? "on" : "does NOT come on");
	}
	if (zp_mode == 0) {
		return;
	}
	const int pin = zp_enable_pin(false);
	v = 0;
	zp.chip = rd8(PCA, 0x00, &v, 1) && v == PC_ID;
	(void)zp_registers(s, sizeof(s));
	printf("zpps: mode %u: PCA9468 %s (id %#x, wanted %#x); enable pin %#x (0x60: driven high)\nzpps: %s\n", zp_mode,
	    zp.chip ? "found" : "NOT found", v, PC_ID, pin, s);
	if (zp_mode != 1) {
		return;
	}
	if (pin >= 0 && (pin & 0x60) != 0x60) {
		printf("zpps: enable pin set: %#x\n", zp_enable_pin(true));
		IOSleep(10);
		zp.chip = rd8(PCA, 0x00, &v, 1) && v == PC_ID;
	}
	if (!zp.chip || !pc_standby()) {
		printf("zpps: the pump does not answer: main charger only\n");
		zp_mode = 2;
	}
}

static int
zp_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char s[1024];
	size_t n;
	const uint64_t now = mach_absolute_time();
	uint64_t ago = 0;

	if (zp.req_t != 0 && now > zp.req_t) {
		absolutetime_to_nanoseconds(now - zp.req_t, &ago);
	}
	n = (size_t)scnprintf(s, sizeof(s), "mode %u chip %d state %s%s (%s); supply %u: %u mV %u mA, source %u mW; asked %u mV %u mA %llu ms ago "
	    "(%u times, contract %u mV %u mA%s); in %d mA of %u, %d mV; cell %d mV (gauge %d) %d mA of %u, %d.%d C; pump %d C, processors %d C; "
	    "runs %u stops %u starts %u tries %u refused %u; 5 V only %d\n", zp_mode, zp.chip, zp_names[zp.state],
	    zp.blocked ? " (blocked)" : "", zp.why, zp.pos, zp.src_mv, zp.src_ma, zp.src_mw, zp.mv, zp.ma, ago / 1000000, zp.asked, pd_mv,
	    pd_ma, pd_pps ? ", programmable" : "", zp.a.iin, zp.want, zp.a.vin, zp.a.vbat, zp.vcell, zp.ibat, zp.cc, zp.t_dc / 10,
	    zp.t_dc % 10, zp.a.die, zp.soc_t, zp.runs, zp.stops, zp.sessions, zp.tries, pd_n_refused, pd_low_only);
	if (zp_mode != 0) {
		n += zp_registers(s + n, sizeof(s) - n);
	}
	return SYSCTL_OUT(req, s, n + 1);
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, pps, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, zp_sysctl, "A",
    "direct charging through the PCA9468: state and registers");
SYSCTL_UINT(_kern_hakios, OID_AUTO, pps_ma, CTLFLAG_RW | CTLFLAG_LOCKED, &zp_cap_ma, 0,
    "direct charging: most into the cell, mA; 0: stop");

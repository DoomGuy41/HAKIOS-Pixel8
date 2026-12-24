/*
 * zuma_battery.c: the Pixel 8's battery, charger and USB power delivery, driven by XNU (no monitor: MON_BAT=0).
 *
 * As Google's stack does it on Android (google-modules/bms: max1720x_battery.c + max_m5.c, max77759_charger.c,
 * google_battery.c step charging, usb_psy.c input limits; tcpm.c + tcpci_max77759.c for PD), for the parts iOS needs:
 *
 *  - The buses. hsi2c@10CB0000 (USI11 of PERIC1, set up by ABL): the MAX77759's fuel gauge (0x36), charger (0x69), TCPC
 *    (0x25) and MAXQ (0x66). hsi2c@10C90000 (USI9 of PERIC1, brought up here as the tree's hsi2c_9: clocks held on,
 *    USI an I2C, gpp19-4/5 function 2, timing copied from USI11 whose clock is the same): the battery pack's EEPROM
 *    (m24c08 at 0x50). Transfers are polled (a register is ~100 us at 400 kHz); one lock per bus.
 *  - The fuel gauge (ModelGauge m5). Its model is volatile: a POR (Status bit 1: the cell went under ~2.8 V, or a new
 *    battery) leaves the chip's defaults (DesignCap 3000, Cycles 0). Then, as max_m5_load_gauge_model(): the model of the
 *    cell fitted (the EEPROM's BRID: 1 ATL, 2 COS, 3 LSN; generic otherwise), its parameters (zuma-shiba-battery-data.dtsi,
 *    zuma_battery_models.h) with the learnt state the pack saved (GMSR: RComp0, TempCo, FullCapRep/Nom, QResidual*, CRC8)
 *    in place of the defaults, the model version in TAlrtTh, then POR cleared and the cycle count put back from the EEPROM
 *    (CNHS, saved as cycles / 2). The EEPROM is only read. Capacity LSB: 2 mAh with the model's 351 ms TaskPeriod.
 *  - The charger. Input current limit (CHG_CNFG_09) from what the source offers, as usb_psy.c: PD contract, else Type-C
 *    Rp 3.0 A / 1.5 A, BC1.2 CDP/DCP 1.5 A, a computer's port (SDP) 500 mA. Charge current (CHG_CNFG_02) by temperature
 *    and voltage tier (google,chg-cc-limits / chg-temp-limits / chg-cv-limits of zuma-shiba-battery.dtsi; the tier only
 *    rises while plugged in, as step charging), at most 4.0 A; outside 0-55 C charging off (CHG_CNFG_00 mode 4).
 *  - USB PD sink on the TCPC (TCPCI), sink PDOs of the tree (5 V 3 A, 9 V 2.2 A): Request for the fixed PDO of most power,
 *    pSnkStdby (500 mA) while the voltage moves, then the contract's current; Get_Sink_Cap, Soft_Reset, refusals. A Hard
 *    Reset after 2.5 s attached without capabilities (a Soft_Reset after 0.6 s first), 3 per attachment. The TCPC's ALERT_L (gpa8-3, XEINT 37: GIC SPI 47,
 *    level low through the alive block's wakeup EINT) wakes the thread; an ALERT read every 1 s besides.
 *  - iOS: hakios_battery_report() every 5 s (board/battery.c makes the IOPMPowerSource powerd reads), and at once when
 *    the plug or the contract changes.
 *  - Reboot mode: hakios_zuma_battery_reboot_mode() writes MAXQ RSBM (survives PSCI SYSTEM_RESET's cold PMIC reset).
 *
 * PPS direct charging through the PCA9468 charge pump (27 W): zuma_pps.h, boot-arg zpps=1, off by default.
 * Not yet: saving the gauge's learnt state to the EEPROM.
 * Boot-args: zbattery=0 not at all; zbattery_model=0 never load the gauge's model; zbattery_pd=0 no PD (Type-C only).
 * sysctl kern.hakios.battery: one line of state.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
extern void IOSleep(unsigned int milliseconds);
void hakios_zuma_battery_init(void);
extern bool (*hakios_cable_wake_hook)(void);    /* osfmk/arm64/psci_smp.c */
bool hakios_zuma_battery_reboot_mode(uint32_t mode);

/* ---- addresses ------------------------------------------------------------------------------------------------------ */

#define CMU_PERIC1_PA           0x10C00000ULL
#define CMU_MUX_USI11           0x0640          /* PLL_CON0_MUX_CLKCMU_PERIC1_USI11_USI_USER */
#define CMU_DIV_USI11           0x1810
#define CMU_MUX_USI9            0x0690
#define CMU_DIV_USI9            0x1824
#define CMU_GATE_IPCLK_USI9     0x2070
#define CMU_GATE_PCLK_USI9      0x2074
#define CMU_GATE_RSTNSYNC_USI9  0x20a0
#define CMU_GATE_ON             0x00300000      /* MANUAL + CG_VAL: held on */
#define SYSREG_PERIC1_PA        0x10C21000ULL   /* USI mode: USI9 at +0x4, USI11 at +0xc */
#define GPIO_PERIC1_PA          0x10C40000ULL   /* gpp19 at +0x0: CON +0, DAT +4, PUD +8 */
#define GPIO_ALIVE_PA           0x154D0000ULL
#define GPA8                    0xE0            /* gpa8: CON +0, DAT +4, PUD +8 */
#define GPA8_EINT_OFF           0x1C            /* its wakeup EINT registers' offset */
#define WKUP_ECON               0x700           /* (pinctrl-exynos.h; until 2026-12-22 0xE00/0xF00/0xF40: no interrupt ever came) */
#define WKUP_EMASK              0x900
#define WKUP_EPEND              0xA00
#define TCPC_ALERT_PIN          3u
#define TCPC_ALERT_INTID        (32u + 47u)     /* IRQ_ALIVE_EINT37 (zuma.h) */
#define HSI2C9_PA               0x10C90000ULL
#define HSI2C11_PA              0x10CB0000ULL

/* HSI2C registers */
#define I_CTL                   0x00
#define I_FIFO_CTL              0x04
#define I_TRAILING              0x08
#define I_INT_EN                0x20
#define I_INT_STAT              0x24
#define I_FIFO_STAT             0x30
#define I_TX                    0x34
#define I_RX                    0x38
#define I_CONF                  0x40
#define I_AUTO_CONF             0x44
#define I_TIMEOUT               0x48
#define I_TRANS_STATUS          0x50
#define I_TIMING                0x54            /* 7 registers: HS1..FS3, SLA */
#define I_ADDR                  0x70
#define I_USI_CON               0xC4
#define I_USI_OPTION            0xC8

/* devices */
#define FG                      0x36
#define CHG                     0x69
#define TCPC                    0x25
#define MAXQ                    0x66
#define EEPROM                  0x50

/* fuel gauge (max_m5_reg.h) */
#define FG_STATUS               0x00
#define FG_STATUS_POR           0x0002
#define FG_TALRTTH              0x02            /* the model's version in bits 15:8 */
#define FG_ATRATE               0x04
#define FG_REPCAP               0x05
#define FG_REPSOC               0x06
#define FG_TEMP                 0x08
#define FG_VCELL                0x09
#define FG_AVGCURRENT           0x0B
#define FG_QRTABLE00            0x12
#define FG_FULLSOCTHR           0x13
#define FG_CYCLES               0x17
#define FG_DESIGNCAP            0x18
#define FG_CONFIG               0x1D
#define FG_ICHGTERM             0x1E
#define FG_QRTABLE10            0x22
#define FG_FULLCAPNOM           0x23
#define FG_LEARNCFG             0x28
#define FG_FILTERCFG            0x29
#define FG_RELAXCFG             0x2A
#define FG_MISCCFG              0x2B
#define FG_TGAIN                0x2C
#define FG_TOFF                 0x2D
#define FG_CGAIN                0x2E
#define FG_QRTABLE20            0x32
#define FG_FULLCAPREP           0x35
#define FG_RCOMP0               0x38
#define FG_TEMPCO               0x39
#define FG_VEMPTY               0x3A
#define FG_TASKPERIOD           0x3C
#define FG_FSTAT                0x3D
#define FG_FSTAT_DNR            0x0001
#define FG_QRTABLE30            0x42
#define FG_DQACC                0x45
#define FG_DPACC                0x46
#define FG_VFSOC0               0x48
#define FG_CONVGCFG             0x49
#define FG_UNLOCK_EXTRA         0x60
#define FG_UNLOCK_MODEL         0x62
#define FG_MODEL                0x80            /* 48 words */
#define FG_CV_MIXCAP            0xB6
#define FG_CV_HALFTIME          0xB7
#define FG_TCURVE               0xB9
#define FG_CONFIG2              0xBB
#define FG_CONFIG2_LDMDL        0x0020
#define FG_VFSOC                0xFF
#define TASKPERIOD_351MS        0x2D00

/* battery EEPROM (google_eeprom.c) */
#define EE_MYMD                 0x0F            /* the day the pack was made (google_eeprom.c) */
#define EE_BRID                 0x17
#define EE_ACIM                 0x2C            /* the resistance when the pack was new, in 100 uOhm */
#define EE_GMSR                 0x42
#define EE_CNHS                 0x5A
#define EE_AYMD                 0x3E5           /* the day the phone was first used */
#define EE_RAVG                 0x3EA           /* the resistance's running mean, in 100 uOhm, and how many samples it has */

#define POLL_MS                 5000
#define BAT_CAP_MAH             4485u           /* google,chg-battery-capacity */

/* ---- the models (Google's DT) --------------------------------------------------------------------------------------- */

struct zc_model {
	const char *name;
	int batt_id, version, force_reset;
	uint16_t model[48];
	/* fg-params order (struct max_m5_custom_parameters): iavg_empty relaxcfg learncfg config config2 fullsocthr
	 * fullcaprep designcap dpacc dqacc fullcapnom v_empty qr00 qr10 qr20 qr30 rcomp0 tempco ichgterm tgain toff tcurve
	 * misccfg atrate convgcfg filtercfg taskperiod cgain */
	uint16_t p[28];
};
enum { P_IAVGEMPTY, P_RELAXCFG, P_LEARNCFG, P_CONFIG, P_CONFIG2, P_FULLSOCTHR, P_FULLCAPREP, P_DESIGNCAP, P_DPACC, P_DQACC,
       P_FULLCAPNOM, P_VEMPTY, P_QR00, P_QR10, P_QR20, P_QR30, P_RCOMP0, P_TEMPCO, P_ICHGTERM, P_TGAIN, P_TOFF, P_TCURVE,
       P_MISCCFG, P_ATRATE, P_CONVGCFG, P_FILTERCFG, P_TASKPERIOD, P_CGAIN };
#include "zuma_battery_models.h"

/* ---- buses ---------------------------------------------------------------------------------------------------------- */

struct zc_bus {
	const char *name;
	vm_offset_t b;
	uint32_t timing[7];
	uint32_t ok, failed;
	lck_mtx_t lock;
	bool up;
};

static LCK_GRP_DECLARE(zc_lck_grp, "zuma-battery");
static struct zc_bus bus11 = { .name = "hsi2c11" }, bus9 = { .name = "hsi2c9" };
static vm_offset_t cmu, sysreg, gpio1, alive;

static inline uint32_t rd(vm_offset_t a) { return *(volatile uint32_t *)a; }
static inline void wr(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; }

static void
bus_reinit(struct zc_bus *s)
{
	wr(s->b + I_CTL, rd(s->b + I_CTL) | (1u << 31));
	wr(s->b + I_CTL, rd(s->b + I_CTL) & ~(1u << 31));
	for (unsigned i = 0; i < 7; i++) {
		wr(s->b + I_TIMING + 4 * i, s->timing[i]);
	}
	wr(s->b + I_CTL, 1u << 3);                              /* MASTER */
	wr(s->b + I_CONF, rd(s->b + I_CONF) | (1u << 31));      /* AUTO_MODE */
}

/* one message (exynos5_i2c_xfer_msg, polled): true when done */
static bool
bus_msg(struct zc_bus *s, uint8_t addr, uint8_t *buf, uint32_t len, bool read, bool stop)
{
	vm_offset_t b = s->b;
	uint32_t ctl = rd(b + I_CTL), ac = rd(b + I_AUTO_CONF), ad, n = 0, st, trig = len > 0x3f ? 0x3f : len;
	uint64_t start = mach_absolute_time(), limit;
	bool done = false;

	nanoseconds_to_absolutetime(20 * NSEC_PER_MSEC, &limit);
	wr(b + I_TIMEOUT, rd(b + I_TIMEOUT) & ~(1u << 31));
	wr(b + I_TRAILING, 0xFFFFFF);
	wr(b + I_FIFO_CTL, 3u | (trig << 4) | (trig << 16));
	if (read) {
		ctl = (ctl & ~(1u << 7)) | (1u << 6);
		ac |= 1u << 16;
	} else {
		ctl = (ctl & ~(1u << 6)) | (1u << 7);
		ac &= ~(1u << 16);
	}
	wr(b + I_INT_STAT, rd(b + I_INT_STAT));
	ac = stop ? ac | (1u << 17) : ac & ~(1u << 17);
	ad = rd(b + I_ADDR) & ~(0x3FFu << 10) & ~0x3FFu & ~(0xFFu << 24);
	wr(b + I_ADDR, ad | (7u << 24) | ((uint32_t)(addr & 0x7F) << 10));
	wr(b + I_CTL, ctl);
	wr(b + I_INT_EN, (read ? 0x42u : 0x01u) | 0xF00u | 0x80u);
	wr(b + I_AUTO_CONF, (ac & ~0xFFFFu) | len);
	wr(b + I_AUTO_CONF, rd(b + I_AUTO_CONF) | (1u << 31));
	for (;;) {
		if (read) {
			while (n < len && !(rd(b + I_FIFO_STAT) & (1u << 24))) {
				buf[n++] = (uint8_t)rd(b + I_RX);
			}
		} else {
			while (n < len && !(rd(b + I_FIFO_STAT) & (1u << 7))) {
				wr(b + I_TX, buf[n++]);
			}
		}
		st = rd(b + I_INT_STAT);
		if (st) {
			wr(b + I_INT_STAT, st);
		}
		if (st & 0xF00u) {
			break;
		}
		done = done || (st & 0x80u);
		if (done && n >= len) {
			break;
		}
		if (mach_absolute_time() - start > limit) {
			break;
		}
		delay(2);
	}
	wr(b + I_INT_EN, 0);
	if (!(done && n >= len)) {
		bus_reinit(s);
		return false;
	}
	if (stop) {
		for (unsigned t = 0; t < 1000 && (rd(b + I_TRANS_STATUS) & 0xF) != 1; t++) {
			delay(1);
		}
	}
	return true;
}

/* write w (wlen), then read r (rlen) with a repeated start; true when done */
static bool
xfer(struct zc_bus *s, uint8_t addr, uint8_t *w, uint32_t wlen, uint8_t *r, uint32_t rlen)
{
	bool ok = s->up;

	lck_mtx_lock(&s->lock);
	if (ok && wlen) {
		ok = bus_msg(s, addr, w, wlen, false, rlen == 0);
	}
	if (ok && rlen) {
		ok = bus_msg(s, addr, r, rlen, true, true);
	}
	lck_mtx_unlock(&s->lock);
	if (ok) {
		s->ok++;
	} else {
		s->failed++;
	}
	return ok;
}

static bool rd8(uint8_t dev, uint8_t reg, uint8_t *v, uint32_t n) { return xfer(&bus11, dev, &reg, 1, v, n); }
static bool
wr8(uint8_t dev, uint8_t reg, const uint8_t *v, uint32_t n)
{
	uint8_t b[1 + 32];

	if (n > 32) {
		return false;
	}
	b[0] = reg;
	memcpy(b + 1, v, n);
	return xfer(&bus11, dev, b, n + 1, NULL, 0);
}
static bool w8(uint8_t dev, uint8_t reg, uint8_t v) { return wr8(dev, reg, &v, 1); }

/* gauge words: little endian */
static bool
fg_rd(uint8_t reg, uint16_t *v)
{
	uint8_t b[2];

	if (!rd8(FG, reg, b, 2)) {
		return false;
	}
	*v = (uint16_t)(b[0] | b[1] << 8);
	return true;
}
static bool fg_wr(uint8_t reg, uint16_t v) { uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) }; return wr8(FG, reg, b, 2); }
static bool
fg_wrv(uint8_t reg, uint16_t v)                     /* REGMAP_WRITE_VERIFY */
{
	uint16_t back = 0;

	for (unsigned i = 0; i < 3; i++) {
		if (fg_wr(reg, v) && fg_rd(reg, &back) && back == v) {
			return true;
		}
	}
	printf("zbattery: gauge register %#x written %#x, reads %#x\n", reg, v, back);
	return false;
}

static bool
bus9_up(void)
{
	vm_offset_t b = bus9.b;

	/* clocks: USI9's mux and divider as USI11's (so USI11's timing fits), gates held on */
	wr(cmu + CMU_MUX_USI9, rd(cmu + CMU_MUX_USI11));
	wr(cmu + CMU_DIV_USI9, rd(cmu + CMU_DIV_USI11));
	wr(cmu + CMU_GATE_PCLK_USI9, CMU_GATE_ON);
	wr(cmu + CMU_GATE_RSTNSYNC_USI9, CMU_GATE_ON);
	wr(cmu + CMU_GATE_IPCLK_USI9, CMU_GATE_ON);
	delay(10);
	wr(sysreg + 0x4, 0x4);                                  /* USI9: I2C */
	wr(b + I_USI_CON, rd(b + I_USI_CON) & ~1u);
	delay(10);
	wr(b + I_USI_OPTION, (rd(b + I_USI_OPTION) & ~(1u << 2)) | (1u << 1));
	/* gpp19-4/5: function 2 (hsi2c9-bus), no pulls */
	wr(gpio1 + 0x8, rd(gpio1 + 0x8) & ~(0xFFu << 16));
	wr(gpio1 + 0x0, (rd(gpio1 + 0x0) & ~(0xFFu << 16)) | (0x22u << 16));
	memcpy(bus9.timing, bus11.timing, sizeof(bus9.timing));
	bus_reinit(&bus9);
	wr(b + I_FIFO_CTL, 3u);
	bus9.up = true;
	return true;
}

/* the pack's EEPROM (24c08: the block in the address's low bits) */
static bool
ee_read(uint32_t off, uint8_t *v, uint32_t n)
{
	uint8_t a = (uint8_t)off;

	return xfer(&bus9, (uint8_t)(EEPROM | ((off >> 8) & 3)), &a, 1, v, n);
}

/*
 * A date of the pack's memory (google_battery.c, "Format of XYMD"): the year's last digit from 2020 on, the month and the day,
 * each one character, 1-9, A-H (10-17), J-N (18-22), P-X (23-31). In days since 1970, 0 if there is none.
 */
static int32_t
ee_day(uint32_t off)
{
	uint8_t v[3];
	int n[3];

	if (!ee_read(off, v, 3)) {
		return 0;
	}
	for (int i = 0; i < 3; i++) {
		n[i] = v[i] >= 'P' && v[i] <= 'X' ? v[i] - 'P' + 23 : v[i] >= 'J' && v[i] <= 'N' ? v[i] - 'J' + 18 :
		    v[i] >= 'A' && v[i] <= 'H' ? v[i] - 'A' + 10 : v[i] >= '0' && v[i] <= '9' ? v[i] - '0' : -1;
	}
	if (n[0] < 0 || n[1] < 1 || n[1] > 12 || n[2] < 1 || n[2] > 31) {
		return 0;
	}
	/* (days from the civil date, the year beginning in March) */
	int y = 2020 + n[0] - (n[1] <= 2), m = (n[1] + 9) % 12;
	return 365 * y + y / 4 - y / 100 + y / 400 + (153 * m + 2) / 5 + n[2] - 1 - 719468;
}

/* A resistance of the pack's memory (google_battery.c: batt_ravg_value), in tenths of a milliohm; 0 if there is none. */
static int32_t
ee_resistance(uint32_t off)
{
	uint8_t v[2];
	int32_t r;

	if (!ee_read(off, v, 2)) {
		return 0;
	}
	r = v[0] | v[1] << 8;
	return r == 0xffff ? 0 : r;
}

static int zc_resistance, zc_resistance_new;

/* ---- the gauge's model (max_m5.c) ---------------------------------------------------------------------------------- */

struct gmsr {
	uint16_t rcomp0, tempco, fullcaprep, cycles, fullcapnom, qr00, qr10, qr20, qr30, cv_mixcap, halftime;
	uint8_t crc;
} __attribute__((packed));

static int zc_batt_id = -1, zc_model_state;     /* state: 0 not looked at, 1 loaded, 2 found loaded, -1 failed */
static uint32_t zc_model_loads, zc_model_fails;
static const struct zc_model *zc_model;
static bool zc_gmsr_used;

static uint8_t
crc8(const uint8_t *p, size_t n)
{
	uint8_t c = 0xFF;                                       /* CRC8_INIT_VALUE, polynomial 0x07, MSB first */

	while (n--) {
		c ^= *p++;
		for (int i = 0; i < 8; i++) {
			c = (uint8_t)((c & 0x80) ? (c << 1) ^ 0x07 : c << 1);
		}
	}
	return c;
}

static const struct zc_model *
zc_pick_model(void)
{
	uint8_t id = 0xFF;

	if (zc_batt_id < 0 && ee_read(EE_BRID, &id, 1)) {
		zc_batt_id = id;
	}
	for (unsigned i = 0; i < sizeof(zc_models) / sizeof(zc_models[0]); i++) {
		if (zc_models[i].batt_id == zc_batt_id) {
			return &zc_models[i];
		}
	}
	return &zc_models[0];                                   /* the generic model */
}

/* max_m5_load_state_data + max_m5_check_state_data: the learnt state the pack saved, into p */
static bool
zc_state_from_eeprom(uint16_t *p)
{
	struct gmsr g;
	const uint8_t *raw = (const uint8_t *)&g;
	bool all_ff = true;
	uint32_t max_cap = (uint32_t)p[P_DESIGNCAP] * 110 / 100;

	if (!ee_read(EE_GMSR, (uint8_t *)&g, sizeof(g))) {
		printf("zbattery: the pack's EEPROM: no answer (GMSR)\n");
		return false;
	}
	for (size_t i = 0; i < sizeof(g); i++) {
		all_ff = all_ff && raw[i] == 0xFF;
	}
	if (all_ff || g.rcomp0 == 0xFF || g.tempco == 0xFFFF ||
	    (g.qr00 == 0xFFFF && g.qr10 == 0xFFFF && g.qr20 == 0xFFFF && g.qr30 == 0xFFFF) ||
	    g.fullcaprep > max_cap || g.fullcapnom > max_cap) {
		printf("zbattery: saved gauge state (GMSR) empty or out of range: the model's defaults\n");
		return false;
	}
	if (crc8(raw, sizeof(g) - 1) != g.crc) {
		printf("zbattery: saved gauge state (GMSR): bad CRC: the model's defaults\n");
		return false;
	}
	p[P_RCOMP0] = g.rcomp0;
	p[P_TEMPCO] = g.tempco;
	p[P_FULLCAPREP] = g.fullcaprep;
	p[P_FULLCAPNOM] = g.fullcapnom;
	p[P_QR00] = g.qr00;
	p[P_QR10] = g.qr10;
	p[P_QR20] = g.qr20;
	p[P_QR30] = g.qr30;
	if (p[P_TASKPERIOD] == TASKPERIOD_351MS && p[P_DPACC] == 0x3200) {
		p[P_DQACC] = (uint16_t)(g.fullcapnom >> 2);
	} else if (p[P_TASKPERIOD] == TASKPERIOD_351MS && p[P_DPACC] == 0x0c80) {
		p[P_DQACC] = (uint16_t)(g.fullcapnom >> 4);
	}
	printf("zbattery: saved gauge state: rcomp0 %#x tempco %#x fullcap rep %u nom %u (x2 mAh), cycles %u\n", g.rcomp0,
	    g.tempco, g.fullcaprep, g.fullcapnom, g.cycles);
	return true;
}

static bool
zc_model_write(const uint16_t *m)
{
	uint16_t back[48];
	bool same = false;

	for (unsigned tries = 0; tries < 3 && !same; tries++) {
		uint8_t unlock[4] = { 0x59, 0x00, 0xC4, 0x00 };

		if (!wr8(FG, FG_UNLOCK_MODEL, unlock, 4)) {
			continue;
		}
		bool ok = true;
		for (unsigned c = 0; c < 3 && ok; c++) {        /* 16 words at a time */
			uint8_t b[32];
			for (unsigned i = 0; i < 16; i++) {
				b[2 * i] = (uint8_t)m[16 * c + i];
				b[2 * i + 1] = (uint8_t)(m[16 * c + i] >> 8);
			}
			ok = wr8(FG, (uint8_t)(FG_MODEL + 16 * c), b, 32);
		}
		for (unsigned i = 0; i < 48 && ok; i++) {
			ok = fg_rd((uint8_t)(FG_MODEL + i), &back[i]);
		}
		same = ok && memcmp(back, m, sizeof(back)) == 0;
	}
	if (!same) {
		printf("zbattery: the gauge's model does not read back as written\n");
		return false;
	}
	for (unsigned tries = 0; tries < 3; tries++) {
		uint8_t lock[4] = { 0, 0, 0, 0 };
		bool locked = wr8(FG, FG_UNLOCK_MODEL, lock, 4);

		for (unsigned i = 0; i < 48 && locked; i++) {
			uint16_t v = 0;
			locked = fg_rd((uint8_t)(FG_MODEL + i), &v) && v == 0xFFFF;
		}
		if (locked) {
			return true;
		}
	}
	printf("zbattery: the gauge's model does not lock\n");
	return false;
}

/* max_m5_update_custom_parameters + max_m5_update_gauge_custom_parameters */
static bool
zc_params_write(const uint16_t *p, int version)
{
	uint16_t v = 0;
	bool ok;

	ok = fg_wrv(FG_REPCAP, 0) && fg_wrv(FG_RELAXCFG, p[P_RELAXCFG]) && fg_wrv(FG_UNLOCK_EXTRA, 0x80);
	if (!ok) {
		return false;
	}
	ok = fg_rd(FG_VFSOC, &v) && fg_wrv(FG_VFSOC0, v) &&
	    fg_wrv(FG_LEARNCFG, p[P_LEARNCFG]) && fg_wr(FG_CONFIG, p[P_CONFIG]) && fg_wr(FG_CONFIG2, p[P_CONFIG2]) &&
	    fg_wr(FG_FULLSOCTHR, p[P_FULLSOCTHR]) && fg_wrv(FG_FULLCAPREP, p[P_FULLCAPREP]) &&
	    fg_wrv(FG_DESIGNCAP, p[P_DESIGNCAP]) && fg_wrv(FG_DPACC, p[P_DPACC]) && fg_wrv(FG_DQACC, p[P_DQACC]) &&
	    fg_wrv(FG_FULLCAPNOM, p[P_FULLCAPNOM]) && fg_wr(FG_VEMPTY, p[P_VEMPTY]) &&
	    fg_wrv(FG_QRTABLE00, p[P_QR00]) && fg_wrv(FG_QRTABLE10, p[P_QR10]) && fg_wrv(FG_QRTABLE20, p[P_QR20]) &&
	    fg_wrv(FG_QRTABLE30, p[P_QR30]) && fg_wrv(FG_RCOMP0, p[P_RCOMP0]) && fg_wrv(FG_TEMPCO, p[P_TEMPCO]) &&
	    fg_wr(FG_TASKPERIOD, p[P_TASKPERIOD]) && fg_wr(FG_ICHGTERM, p[P_ICHGTERM]) && fg_wr(FG_TGAIN, p[P_TGAIN]) &&
	    fg_wr(FG_TOFF, p[P_TOFF]) && fg_wr(FG_MISCCFG, p[P_MISCCFG]) &&
	    fg_wrv(FG_UNLOCK_EXTRA, 0x80) && fg_wr(FG_ATRATE, p[P_ATRATE]) &&
	    fg_wrv(FG_CV_MIXCAP, (uint16_t)((uint32_t)p[P_FULLCAPNOM] * 75 / 100)) && fg_wrv(FG_CV_HALFTIME, 0x600) &&
	    fg_wr(FG_CONVGCFG, p[P_CONVGCFG]);
	if (!fg_wrv(FG_UNLOCK_EXTRA, 0) || !ok) {
		return false;
	}
	if (!fg_wr(FG_TCURVE, p[P_TCURVE]) || !fg_wr(FG_FILTERCFG, p[P_FILTERCFG]) || !fg_wr(FG_CGAIN, p[P_CGAIN])) {
		return false;
	}
	/* load it: ~400 ms */
	if (!fg_rd(FG_CONFIG2, &v) || !fg_wr(FG_CONFIG2, v | FG_CONFIG2_LDMDL)) {
		return false;
	}
	unsigned t;
	for (t = 0; t < 20; t++) {
		uint16_t rc = 0;
		IOSleep(50);
		if (fg_rd(FG_CONFIG2, &v) && !(v & FG_CONFIG2_LDMDL) && fg_rd(FG_REPCAP, &rc) && rc != 0) {
			break;
		}
	}
	if (t == 20) {
		printf("zbattery: the gauge did not take its model (Config2 %#x)\n", v);
		return false;
	}
	if (!fg_rd(FG_TALRTTH, &v) || !fg_wr(FG_TALRTTH, (uint16_t)((v & 0x00FF) | (version & 0xFF) << 8))) {
		return false;
	}
	return true;
}

static void
zc_model_load(void)
{
	uint16_t p[28], v = 0, rep = 0, nom = 0, cyc = 0;
	uint8_t cnhs[2] = { 0xFF, 0xFF };
	unsigned t;

	zc_model = zc_pick_model();
	memcpy(p, zc_model->p, sizeof(p));
	zc_gmsr_used = zc_state_from_eeprom(p);
	printf("zbattery: gauge reset (POR): loading model %s (battery id %d, version %d)%s\n", zc_model->name, zc_batt_id,
	    zc_model->version, zc_gmsr_used ? " with the pack's saved state" : "");
	zc_model_loads++;
	for (t = 0; t < 20 && fg_rd(FG_FSTAT, &v) && (v & FG_FSTAT_DNR); t++) {
		IOSleep(50);
	}
	if (fg_rd(FG_CONFIG2, &v) && (v & FG_CONFIG2_LDMDL)) {
		printf("zbattery: a model load already in progress (Config2 %#x)\n", v);
		goto fail;
	}
	if (!zc_model_write(zc_model->model)) {
		goto fail;
	}
	for (unsigned retry = 0;; retry++) {
		IOSleep(500);
		if (!zc_params_write(p, zc_model->version)) {
			printf("zbattery: the gauge's parameters were not taken\n");
			goto fail;
		}
		int threshold = (int)p[P_FULLCAPNOM] - (int)p[P_FULLCAPREP];
		threshold = (threshold < 0 ? -threshold : threshold) + p[P_DESIGNCAP] / 100;
		if (!fg_rd(FG_FULLCAPREP, &rep) || !fg_rd(FG_FULLCAPNOM, &nom)) {
			goto fail;
		}
		int delta = (int)nom - (int)rep;
		delta = delta < 0 ? -delta : delta;
		if (delta <= threshold || retry >= 2) {
			break;
		}
		printf("zbattery: model check: nom %#x rep %#x (delta %d > %d): again\n", nom, rep, delta, threshold);
	}
	/* POR cleared; the cycle count back from the pack (saved halved) */
	if (fg_rd(FG_STATUS, &v)) {
		fg_wr(FG_STATUS, v & ~FG_STATUS_POR);
	}
	if (ee_read(EE_CNHS, cnhs, 2) && fg_rd(FG_CYCLES, &cyc)) {
		uint16_t saved = (uint16_t)(cnhs[0] | cnhs[1] << 8);
		if (saved != 0xFFFF) {
			uint32_t want = (uint32_t)(saved & 0x7FFF) << 1;
			if (want > cyc && want <= 0xFFFF) {
				fg_wrv(FG_CYCLES, (uint16_t)want);
			}
			printf("zbattery: cycle count from the pack: %u (gauge had %u)\n", want / 100, cyc / 100u);
		}
	}
	zc_model_state = 1;
	printf("zbattery: gauge model %s loaded: FullCapRep %u FullCapNom %u (x2 mAh)\n", zc_model->name, rep, nom);
	return;
fail:
	zc_model_state = -1;
	zc_model_fails++;
}

/* ---- charger (max77759_charger.c) ---------------------------------------------------------------------------------- */

static uint8_t chg_regs[24];                    /* 0xB0..0xC7 */
static uint8_t tc_cc, tc_power, tc_bc;          /* TCPCI CC_STATUS, POWER_STATUS; BC1.2 VENDOR_BC_STATUS1 */
static uint32_t chg_ilim_ma, chg_cc_ma, chg_tier, chg_writes;
static bool chg_off;

static void
chg_ilim_set(uint32_t ma)
{
	uint8_t v;

	ma = ma < 125 ? 125 : ma > 3200 ? 3200 : ma;
	v = (uint8_t)(0x80 | (4 + (ma * 1000 - 125000) / 25000));     /* NO_AUTOIBUS | code */
	chg_ilim_ma = ma;
	if (chg_regs[0x12] != v && w8(CHG, 0xC2, v)) {
		chg_regs[0x12] = v;
		chg_writes++;
	}
}

/* ---- USB PD sink (tcpm.c's sink states, TCPCI on the MAX77759) ----------------------------------------------------- */

enum { PD_DETACHED, PD_WAIT_CAPS, PD_WAIT_ACCEPT, PD_WAIT_PSRDY, PD_READY, PD_GAVE_UP };
static uint32_t pd_state = PD_DETACHED, pd_txid, pd_rev = 2, pd_rxid = ~0u, pd_hr;
static uint64_t pd_t;                           /* mach time the state began */
static uint32_t pd_src[7], pd_nsrc, pd_req_mv, pd_req_ma, pd_mv, pd_ma, pd_icl_ma;
static uint32_t pd_n_rx, pd_n_tx, pd_n_txerr, pd_n_hr_rx, pd_n_hr_tx, pd_n_contract, pd_n_alert, pd_n_irq;
static bool pd_on = true, pd_irq_ok;
static bool pd_soft;                            /* this attachment has had its Soft_Reset */
static uint32_t pd_vbus_mv, pd_n_irq_stuck;
#define PD_ALERTS               0x0E7Fu         /* CC, power, RX, hard reset, TX, fault, RX overflow */
static volatile uint32_t zc_kick;               /* the interrupt (or a state change) asks the thread to look */
static uint8_t zc_ev;
static uint32_t zc_replug;

static uint64_t
ms_abs(uint32_t ms)
{
	uint64_t a;

	nanoseconds_to_absolutetime((uint64_t)ms * NSEC_PER_MSEC, &a);
	return a;
}

static bool tc_wr16(uint8_t reg, uint16_t v) { uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) }; return wr8(TCPC, reg, b, 2); }
static bool
tc_alert(uint16_t *a)
{
	uint8_t b[2];

	if (!rd8(TCPC, 0x10, b, 2)) {
		return false;
	}
	*a = (uint16_t)(b[0] | b[1] << 8);
	return true;
}

/* one message: SOP (type 0) or a Hard Reset (type 5): 0 sent, -1 failed, -2 discarded (a message came in first) */
static int
pd_tx(uint32_t type, uint32_t msg, const uint32_t *pl, uint32_t n)
{
	uint16_t a = 0;

	if (type == 0) {
		uint8_t b[3 + 4 * 7];
		uint16_t h = (uint16_t)(msg | (pd_rev << 6) | (pd_txid << 9) | (n << 12));      /* UFP, sink */
		b[0] = (uint8_t)(2 + 4 * n);
		b[1] = (uint8_t)h;
		b[2] = (uint8_t)(h >> 8);
		for (uint32_t i = 0; i < n; i++) {
			for (uint32_t k = 0; k < 4; k++) {
				b[3 + 4 * i + k] = (uint8_t)(pl[i] >> (8 * k));
			}
		}
		if (!wr8(TCPC, 0x51, b, 3 + 4 * n)) {          /* TX_BUF_BYTE_x, hidden: from 0x51 */
			pd_n_txerr++;
			return -1;
		}
	}
	if (!w8(TCPC, 0x50, (uint8_t)((type == 0 ? (pd_rev >= 2 ? 2u : 3u) << 4 : 0) | type))) {
		pd_n_txerr++;
		return -1;
	}
	for (unsigned t = 0; t < 100; t++) {                    /* up to ~20 ms */
		if (!tc_alert(&a) || (a & 0x70)) {
			break;
		}
		delay(200);
	}
	tc_wr16(0x10, a & 0x70);
	if (a & 0x40) {
		pd_n_tx++;
		if (type == 0) {
			pd_txid = (pd_txid + 1) & 7;
		}
		return 0;
	}
	pd_n_txerr++;
	return (a & 0x20) ? -2 : -1;
}

/* zuma_pps.h, direct charging: a programmable (PPS) contract is in force; the last request was for one; how many refused */
static bool pd_pps, pd_req_pps, pd_low_only;    /* (pd_low_only: 5 V only, the charge pump does not answer) */
static uint32_t pd_n_pps, pd_n_refused;
static bool zpps_owns(void), zpps_charging(void), zpps_wants(void);
static void zpps_cut(const char *why), zpps_unplugged(void);
/* zuma_host.h, the port as a source and a host */
static bool zh_cc(uint8_t cc, uint64_t now), zh_sourcing(void);
static void zh_toggle_in(uint32_t ms);

static void pd_ctrl(uint32_t msg) { pd_tx(0, msg, NULL, 0); }
static void pd_refuse(void) { pd_ctrl(pd_rev >= 2 ? 16 : 4); }  /* Not_Supported (3.0) / Reject (2.0) */

/*
 * Receiving on, for the plug as it lies in the port. The TCPC switches receiving off by itself at every unplugging and every
 * Hard Reset, sent or received (TCPCI: RECEIVE_DETECT), and it talks on the CC line TCPC_CONTROL names: set once at boot
 * until 2026-12-22, so a charger plugged in later was never heard, nor one plugged in the other way round.
 */
static void
pd_listen(uint8_t cc)
{
	uint8_t c = 0, p = 0;

	if ((cc & 3) || (cc & 0xC)) {
		const uint8_t way = ((cc >> 2) & 3) > (cc & 3) ? 1 : 0;         /* 1: the source is on CC2 */
		if (rd8(TCPC, 0x19, &c, 1) && (c & 1) != way) {
			w8(TCPC, 0x19, (uint8_t)((c & ~1u) | way));
		}
	}
	if (rd8(TCPC, 0x1C, &p, 1) && (p & 0x50)) {
		w8(TCPC, 0x1C, (uint8_t)(p & ~0x50u));   /* VBUS measured; no discharge by itself (a Hard Reset is no unplugging) */
	}
	w8(TCPC, 0x2E, (uint8_t)(pd_rev << 1));         /* MSG_HEADER_INFO: revision, UFP, sink */
	w8(TCPC, 0x2F, 0x21);                           /* RX_DETECT: SOP and Hard Reset */
}

static void
pd_contract_lost(void)
{
	zpps_cut("the contract is gone");
	pd_pps = pd_req_pps = false;
	if (pd_icl_ma) {
		printf("zbattery: pd: contract gone: Type-C current again\n");
	}
	pd_icl_ma = pd_mv = pd_ma = 0;
}

static void
pd_hard_reset(uint64_t now)
{
	if (pd_hr >= 3) {
		if (pd_state != PD_GAVE_UP) {
			pd_state = PD_GAVE_UP;
			printf("zbattery: pd: no capabilities from the source: Type-C current\n");
		}
		pd_contract_lost();
		return;
	}
	pd_hr++;
	pd_n_hr_tx++;
	pd_contract_lost();
	chg_ilim_set(500);                                      /* the voltage goes and comes back */
	pd_tx(5, 0, NULL, 0);
	pd_txid = 0;
	pd_rxid = ~0u;
	pd_rev = 2;
	pd_listen(tc_cc);
	pd_state = PD_WAIT_CAPS;
	pd_t = now;
	pd_contract_lost();
}

/* Source_Capabilities: the fixed PDO of most power within the sink PDOs (5 V 3 A, 9 V 2.2 A) */
static void
pd_request(uint64_t now)
{
	uint32_t best = 0, mw_best = 0, op = 0, mv_b = 0;

	for (uint32_t i = 0; i < pd_nsrc; i++) {
		uint32_t p = pd_src[i], mv, ma, lim, o, mw;
		if (p >> 30) {
			continue;                               /* fixed supplies only */
		}
		mv = ((p >> 10) & 0x3FF) * 50;
		ma = (p & 0x3FF) * 10;
		if (mv == 5000) {
			lim = 3000;
		} else if (mv == 9000 && !pd_low_only) {
			lim = 2200;
		} else {
			continue;
		}
		o = ma < lim ? ma : lim;
		mw = mv * o / 1000;
		if (mw > mw_best) {
			mw_best = mw;
			best = i + 1;
			op = o;
			mv_b = mv;
		}
	}
	if (!best) {
		best = 1;
		op = (pd_src[0] & 0x3FF) * 10;
		op = op > 3000 ? 3000 : op;
		mv_b = 5000;
	}
	uint32_t rdo = best << 28 | 1u << 24 | (op / 10) << 10 | (op / 10);     /* no USB suspend */
	pd_req_mv = mv_b;
	pd_req_ma = op;
	pd_req_pps = false;
	int r = pd_tx(0, 2, &rdo, 1);
	pd_state = r == 0 ? PD_WAIT_ACCEPT : PD_WAIT_CAPS;       /* not taken: the source gives its capabilities again */
	pd_t = r == 0 ? mach_absolute_time() : now;
	for (uint32_t i = 0; i < pd_nsrc; i++) {
		uint32_t o = pd_src[i];
		if (o >> 30 == 0) {
			printf("zbattery: pd:   %u: %u mV %u mA\n", i + 1, ((o >> 10) & 0x3FF) * 50, (o & 0x3FF) * 10);
		} else if (o >> 28 == 0xC) {
			printf("zbattery: pd:   %u: PPS %u-%u mV %u mA\n", i + 1, ((o >> 8) & 0xFF) * 100, ((o >> 17) & 0xFF) * 100, (o & 0x7F) * 50);
		} else {
			printf("zbattery: pd:   %u: %#x\n", i + 1, o);
		}
	}
	printf("zbattery: pd: %u capabilities, request pdo %u: %u mV %u mA (tx %d)\n", pd_nsrc, best, mv_b, op, r);
}

/* a programmable supply's Request (tcpm.c RDO_PROG: 20 mV, 50 mA): 0 sent; else as before, the contract stands */
static int
pd_request_pps(uint32_t pos, uint32_t mv, uint32_t ma)
{
	uint32_t rdo = pos << 28 | 1u << 25 | 1u << 24 | (mv / 20) << 9 | (ma / 50);    /* USB communication, no USB suspend */
	int r = pd_tx(0, 2, &rdo, 1);

	if (r == 0) {
		pd_req_mv = mv;
		pd_req_ma = ma;
		pd_req_pps = true;
		pd_state = PD_WAIT_ACCEPT;
		pd_t = mach_absolute_time();
	}
	return r;
}

static void
pd_sink_caps(void)
{
	uint32_t p[3] = { 1u << 29 | (5000 / 50) << 10 | (3000 / 10),   /* higher capability, 5 V 3 A */
		          (9000 / 50) << 10 | (2200 / 10),                /* 9 V 2.2 A */
		          3u << 30 | 110u << 17 | 50u << 8 | 3000 / 50 }; /* programmable, 5-11 V 3 A */
	pd_tx(0, 4, p, zpps_wants() && pd_rev >= 2 ? 3 : 2);
}

static void
pd_message(uint64_t now)
{
	uint8_t b[32];
	uint32_t cnt, h, n, type, id, pl[7] = { 0 };

	if (!rd8(TCPC, 0x30, b, 2)) {
		return;
	}
	cnt = b[0];
	if (cnt < 3 || cnt > 30 || !rd8(TCPC, 0x30, b, cnt + 1)) {
		tc_wr16(0x10, 0x0404);
		return;
	}
	tc_wr16(0x10, 0x0404);                                  /* RX_STATUS, RX_BUF_OVF */
	if (b[1] != 0) {
		return;                                         /* SOP only */
	}
	h = b[2] | b[3] << 8;
	n = (h >> 12) & 7;
	type = h & 0x1F;
	id = (h >> 9) & 7;
	for (uint32_t i = 0; i < n && 4 + 4 * i + 3 <= cnt; i++) {
		pl[i] = b[4 + 4 * i] | b[5 + 4 * i] << 8 | b[6 + 4 * i] << 16 | (uint32_t)b[7 + 4 * i] << 24;
	}
	pd_n_rx++;
	if (!(n == 0 && type == 13) && id == pd_rxid) {
		return;                                         /* a repeat (our GoodCRC was lost) */
	}
	pd_rxid = id;
	if (h & 0x8000) {                                       /* extended (PD 3.0): nothing here needs one */
		pd_refuse();
		return;
	}
	if (n) {
		if (type == 1) {                                /* Source_Capabilities */
			zpps_cut("the source offers anew");
			uint32_t r = (h >> 6) & 3;
			pd_rev = r >= 2 ? 2 : 1;
			pd_nsrc = n;
			memcpy(pd_src, pl, sizeof(pl[0]) * n);
			pd_request(now);
			w8(TCPC, 0x2E, (uint8_t)(pd_rev << 1));        /* MSG_HEADER_INFO: revision, UFP, sink */
			return;
		}
		if (type == 15 || type == 6 || type == 3) {
			return;                                 /* VDM, Alert, BIST */
		}
		pd_refuse();
		return;
	}
	switch (type) {
	case 3:                                                 /* Accept */
		if (pd_state == PD_WAIT_ACCEPT) {
			if (!pd_req_pps && (pd_req_mv != pd_mv || !pd_mv)) {
				chg_ilim_set(500);              /* pSnkStdby while the voltage moves */
			}
			pd_state = PD_WAIT_PSRDY;
			pd_t = now;
		}
		break;
	case 4: case 12:                                        /* Reject, Wait */
		if (pd_state == PD_WAIT_ACCEPT) {
			pd_state = pd_mv ? PD_READY : PD_WAIT_CAPS;
			pd_t = now;
			pd_req_pps = pd_pps;
			pd_n_refused++;
			printf("zbattery: pd: request refused (message %u)\n", type);
		}
		break;
	case 6:                                                 /* PS_RDY */
		if (pd_state == PD_WAIT_PSRDY) {
			pd_mv = pd_req_mv;
			pd_ma = pd_req_ma;
			pd_icl_ma = pd_ma;
			pd_pps = pd_req_pps;
			pd_state = PD_READY;
			pd_hr = 0;                      /* (only here: a source that never keeps its word is given up) */
			if (pd_pps) {                   /* (direct charging's: one or two a second; the main charger is off) */
				pd_n_pps++;
				break;
			}
			chg_ilim_set(pd_icl_ma);
			pd_n_contract++;
			zc_kick = 1;                            /* iOS told at once */
			printf("zbattery: pd: contract %u mV %u mA (PD %u.0)\n", pd_mv, pd_ma, pd_rev + 1);
		}
		break;
	case 8:                                                 /* Get_Sink_Cap */
		pd_sink_caps();
		break;
	case 13:                                                /* Soft_Reset */
		zpps_cut("the source starts over");
		pd_txid = 0;
		pd_rxid = ~0u;
		pd_ctrl(3);
		pd_state = PD_WAIT_CAPS;
		pd_t = now;
		break;
	case 1: case 5: case 16:                                /* GoodCRC, Ping, Not_Supported */
		break;
	case 9: case 10: case 11:                               /* DR/PR/VCONN swap: Reject */
		pd_ctrl(4);
		break;
	default:
		pd_refuse();
		break;
	}
}

static void
pd_init(void)
{
	uint8_t cc[2] = { 0, 0 };

	tc_wr16(0x12, PD_ALERTS);                               /* ALERT_MASK */
	w8(TCPC, 0x1F, 0xFF);
	tc_wr16(0x10, 0x7FFF);
	rd8(TCPC, 0x1D, cc, 2);
	tc_cc = cc[0];
	if (!(cc[0] & 0xF)) {
		w8(TCPC, 0x1A, 0x0A);                           /* ROLE_CONTROL: a sink, Rd on both lines */
	}
	pd_listen(cc[0]);
	pd_state = ((cc[0] & 0x10) && (cc[0] & 0xF)) ? PD_WAIT_CAPS : PD_DETACHED;
	pd_t = mach_absolute_time();
	printf("zbattery: pd: sink on, cc %#x power %#x: %s\n", cc[0], cc[1], pd_state == PD_WAIT_CAPS ? "attached" : "detached");
}

/* the TCPC's alerts, then the state's timers */
static void
pd_service(void)
{
	uint64_t now = mach_absolute_time();
	uint16_t a = 0;

	for (unsigned round = 0; round < 8 && tc_alert(&a) && (a & PD_ALERTS); round++) {
		pd_n_alert++;
		now = mach_absolute_time();
		if (a & 0x0001) {                               /* CC status */
			uint8_t cc = 0;
			rd8(TCPC, 0x1D, &cc, 1);
			tc_cc = cc;
			bool att = (cc & 0x10) && (cc & 0xF);
			if (zh_cc(cc, now)) {
				/* (no source: something that wants 5 V, or nothing found yet) */
			} else if (!att && pd_state != PD_DETACHED) {
				pd_state = PD_DETACHED;
				pd_hr = 0;
				pd_txid = 0;
				pd_rxid = ~0u;
				pd_rev = 2;
				zpps_unplugged();
				pd_contract_lost();
				chg_ilim_set(500);              /* the next source's own word first */
				w8(TCPC, 0x1A, 0x0A);           /* Rd on both lines: the next plug may lie the other way round */
				pd_listen(0);
				zh_toggle_in(100);
				zc_kick = 1;
				printf("zbattery: pd: detached\n");
			} else if (att && pd_state == PD_DETACHED) {
				pd_state = PD_WAIT_CAPS;
				pd_t = now;
				pd_hr = 0;
				pd_soft = false;
				pd_listen(cc);
				zc_kick = 1;
				printf("zbattery: pd: attached (cc %#x)\n", cc);
			}
		}
		if (a & 0x0008) {                               /* Hard Reset from the source */
			pd_n_hr_rx++;
			pd_txid = 0;
			pd_rxid = ~0u;
			pd_rev = 2;
			pd_contract_lost();
			chg_ilim_set(500);
			pd_listen(tc_cc);
			pd_state = PD_WAIT_CAPS;
			pd_t = now;
		}
		if (a & 0x0200) {
			w8(TCPC, 0x1F, 0xFF);                   /* FAULT_STATUS first, or ALERT.Fault stays */
		}
		if (a & ~0x0004u) {
			tc_wr16(0x10, a & ~0x0004u);
		}
		if (a & 0x0004) {
			pd_message(now);
		}
	}
	now = mach_absolute_time();
	switch (pd_state) {
	case PD_WAIT_CAPS:
		/*
		 * A source that already has a contract with the bootloader says nothing by itself: a Soft_Reset makes it give its
		 * capabilities again without cutting the power (tcpm's SNK_SOFT_RESET); the Hard Reset only after that.
		 */
		if (!pd_soft && now - pd_t > ms_abs(600)) {
			pd_soft = true;
			pd_txid = 0;
			pd_rxid = ~0u;
			int r = pd_tx(0, 13, NULL, 0);
			printf("zbattery: pd: no capabilities yet: Soft_Reset (tx %d)\n", r);
		} else if (now - pd_t > ms_abs(2500)) {
			pd_hard_reset(now);
		}
		break;
	case PD_WAIT_ACCEPT:
		if (now - pd_t > ms_abs(50)) {
			pd_hard_reset(now);                     /* SenderResponseTimer */
		}
		break;
	case PD_WAIT_PSRDY:
		if (now - pd_t > ms_abs(600)) {
			pd_hard_reset(now);                     /* PSTransitionTimer */
		}
		break;
	}
}

/* the next time pd_service must run without an alert */
static uint64_t
pd_deadline(void)
{
	switch (pd_state) {
	case PD_WAIT_CAPS: return pd_t + ms_abs(pd_soft ? 2500 : 601);
	case PD_WAIT_ACCEPT: return pd_t + ms_abs(50);
	case PD_WAIT_PSRDY: return pd_t + ms_abs(600);
	}
	return UINT64_MAX;
}

static void
tcpc_interrupt(__unused void *context, __unused uint32_t intid)
{
	/* level low while the TCPC has an alert: masked until the thread has read it */
	wr(alive + WKUP_EMASK + GPA8_EINT_OFF, rd(alive + WKUP_EMASK + GPA8_EINT_OFF) | (1u << TCPC_ALERT_PIN));
	wr(alive + WKUP_EPEND + GPA8_EINT_OFF, 1u << TCPC_ALERT_PIN);
	pd_n_irq++;
	zc_kick = 1;
	thread_wakeup((event_t)&zc_ev);
}

static void
tcpc_irq_rearm(void)
{
	wr(alive + WKUP_EPEND + GPA8_EINT_OFF, 1u << TCPC_ALERT_PIN);
	wr(alive + WKUP_EMASK + GPA8_EINT_OFF, rd(alive + WKUP_EMASK + GPA8_EINT_OFF) & ~(1u << TCPC_ALERT_PIN));
}

/* The system's sleep asks (psci_smp_sleep_boot_cpu(), ten times a second, interrupts off): has the port something to say? */
static bool
tcpc_wakes(void)
{
	if (alive != 0 && !(rd(alive + GPA8 + 0x4) & (1u << TCPC_ALERT_PIN))) {
		zc_kick = 1;
		return true;
	}
	return false;
}

static bool
tcpc_irq_setup(void)
{
	vm_offset_t g = alive + GPA8;
	uint32_t sh = TCPC_ALERT_PIN * 4;

	/* gpa8-3 as zuma-typec.dtsi's usb_pd_irq: EINT function, pull-up; the wakeup EINT level low, masked for now */
	wr(alive + WKUP_EMASK + GPA8_EINT_OFF, rd(alive + WKUP_EMASK + GPA8_EINT_OFF) | (1u << TCPC_ALERT_PIN));
	wr(g + 0x8, (rd(g + 0x8) & ~(0xFu << sh)) | (3u << sh));
	wr(g + 0x0, (rd(g + 0x0) & ~(0xFu << sh)) | (0xFu << sh));
	wr(alive + WKUP_ECON + GPA8_EINT_OFF, (rd(alive + WKUP_ECON + GPA8_EINT_OFF) & ~(0x7u << sh)) | (0u << sh));
	if (gic_v3_spi_attach(TCPC_ALERT_INTID, false, tcpc_interrupt, NULL) != KERN_SUCCESS) {
		printf("zbattery: pd: the TCPC's interrupt (%u) not attached: its alerts polled every 5 ms\n", TCPC_ALERT_INTID);
		return false;
	}
	tcpc_irq_rearm();
	hakios_cable_wake_hook = tcpc_wakes;
	return true;
}

/* ---- every 5 s ------------------------------------------------------------------------------------------------------ */

static struct hakios_battery_state zc_last;
static uint32_t zc_dtls, zc_reads, zc_fails;
static int32_t zc_ma;
static uint32_t zc_cycles;

/* google,chg-temp-limits, chg-cv-limits and chg-cc-limits (% of the capacity an hour) */
static const uint16_t chg_temp_dc[7] = { 0, 100, 200, 420, 460, 480, 550 };
static const uint16_t chg_cv_mv[3] = { 4200, 4300, 4350 };
static const uint8_t chg_cc_pct[6][4] = {
	{ 50, 30, 0, 0 }, { 70, 30, 30, 30 }, { 120, 120, 120, 50 },
	{ 100, 100, 100, 50 }, { 50, 50, 0, 0 }, { 30, 0, 0, 0 },
};

/* input current limit as usb_psy.c; the charge current as google_battery's step charging */
static void
chg_policy(int32_t t_dc, uint32_t mv, bool online)
{
	uint32_t cc1 = tc_cc & 3, cc2 = (tc_cc >> 2) & 3, rp = cc1 > cc2 ? cc1 : cc2, typ = tc_bc & 3, ma, pct = 0, mode, code;
	int row = -1;

	if ((chg_regs[7] & (1u << 5)) && (tc_cc & (1u << 4)) && pd_state != PD_WAIT_PSRDY) {
		ma = rp == 3 ? 3000 : (rp == 2 || typ == 2 || typ == 3) ? 1500 : 500;
		if (pd_icl_ma) {
			ma = pd_icl_ma;
		}
		chg_ilim_set(ma);
	}
	if (t_dc < -300 || t_dc > 900) {
		return;                                         /* no cell has that temperature: not believed */
	}
	if (!online) {
		chg_tier = 0;
		return;
	}
	for (int i = 0; i < 6; i++) {
		if (t_dc >= chg_temp_dc[i] && t_dc < chg_temp_dc[i + 1]) {
			row = i;
		}
	}
	while (chg_tier < 3 && mv >= chg_cv_mv[chg_tier]) {
		chg_tier++;
	}
	if (row >= 0) {
		pct = chg_cc_pct[row][chg_tier];
	}
	ma = pct * BAT_CAP_MAH / 100;
	ma = ma > 4000 ? 4000 : ma;
	mode = ma ? 5 : 4;
	if ((chg_regs[9] & 0xF) != 4 && (chg_regs[9] & 0xF) != 5) {
		return;                                         /* another mode (OTG...): left alone */
	}
	if ((chg_regs[9] & 0xF) != mode) {
		uint8_t v = (uint8_t)((chg_regs[9] & ~0xFu) | mode);
		if (w8(CHG, 0xB9, v)) {
			chg_regs[9] = v;
			chg_writes++;
		}
		chg_off = !ma;
		printf("zbattery: charging %s (%d.%d C, %u mV)\n", ma ? "on" : "off", t_dc / 10, (t_dc < 0 ? -t_dc : t_dc) % 10, mv);
	}
	if (!ma) {
		return;
	}
	/*
	 * The charge's last voltage: google,chg-cv-limits' 4.45 V, less for a cell that has aged (google,aafv-ref-*: 20 mV from 400
	 * cycles, 40 from 600 ...). The bootloader leaves 4.35 V, at which the cell is never full. And its 4-hour safety timer off,
	 * as max77759_charger_probe(): a slow source takes longer, and the charge stopped there (until 2026-12-22).
	 */
	uint32_t aged = zc_cycles >= 1000 ? 80 : zc_cycles >= 800 ? 60 : zc_cycles >= 600 ? 40 : zc_cycles >= 400 ? 20 : 0;
	uint8_t cv = (uint8_t)((4450 - aged - 4000) / 10);
	if ((chg_regs[0xD] & 0x3F) != cv) {                    /* CHG_CNFG_04, CHG_CV_PRM */
		uint8_t v = (uint8_t)((chg_regs[0xD] & ~0x3Fu) | cv);
		if (w8(CHG, 0xBD, v)) {
			chg_regs[0xD] = v;
			chg_writes++;
			printf("zbattery: charges to %u mV (%u cycles)\n", 4000 + cv * 10, zc_cycles);
		}
	}
	if (chg_regs[10] & 7) {                                 /* CHG_CNFG_01, FCHGTIME */
		uint8_t v = (uint8_t)(chg_regs[10] & ~7u);
		if (w8(CHG, 0xBA, v)) {
			chg_regs[10] = v;
			chg_writes++;
		}
	}
	code = ma <= 200 ? 3 : 3 + (ma * 1000 - 200000) / 66670;
	code = code > 0x3C ? 0x3C : code;
	if ((chg_regs[11] & 0x3F) != code) {
		uint8_t v = (uint8_t)((chg_regs[11] & ~0x3Fu) | code);
		if (w8(CHG, 0xBB, v)) {
			chg_regs[11] = v;
			chg_writes++;
		}
	}
	chg_cc_ma = ma;
}

/* power comes in over the cable (0 too before the first look): for zuma_usbmux.c */
volatile bool zuma_cable_power;

static bool
zc_tick(struct hakios_battery_state *b)
{
	uint16_t soc, vc, cur, rep, full, des, cyc, tmp, st, tp = 0;
	uint8_t d1 = 0, d2 = 0, cc[2] = { 0, 0 };
	bool online;

	if (!fg_rd(FG_STATUS, &st) || !fg_rd(FG_REPSOC, &soc) || !fg_rd(FG_VCELL, &vc) || !fg_rd(FG_AVGCURRENT, &cur) ||
	    !fg_rd(FG_REPCAP, &rep) || !fg_rd(FG_FULLCAPREP, &full) || !fg_rd(FG_DESIGNCAP, &des) ||
	    !fg_rd(FG_CYCLES, &cyc) || !fg_rd(FG_TEMP, &tmp) || !rd8(CHG, 0xB7, &d2, 1) || !rd8(CHG, 0xB6, &d1, 1)) {
		zc_fails++;
		return false;
	}
	zc_reads++;
	fg_rd(FG_TASKPERIOD, &tp);
	if (rd8(TCPC, 0x1D, cc, 2)) {
		tc_cc = cc[0];
		tc_power = cc[1];
	}
	rd8(TCPC, 0x87, &tc_bc, 1);
	uint8_t vb[2] = { 0, 0 };
	if (rd8(TCPC, 0x70, vb, 2)) {                           /* VBUS_VOLTAGE: 25 mV, scale in bits 11:10 */
		uint32_t v = vb[0] | (uint32_t)vb[1] << 8;
		pd_vbus_mv = ((v & 0x3FF) * 25) << ((v >> 10) & 3);
	}
	rd8(CHG, 0xB0, chg_regs, 24);

	uint32_t lsb = tp == TASKPERIOD_351MS ? 2 : 1;          /* capacity LSB (mAh at 5 mOhm) */
	int32_t ma = (int32_t)(int16_t)cur * 156250 / 500 / 1000;     /* + into the battery */
	int32_t t_dc = (int32_t)(int16_t)tmp * 10 / 256;
	uint32_t mv = (uint32_t)vc * 5 / 64;                    /* 78.125 uV (times 78125 it ran over 32 bits from 4295 mV on) */

	online = !zh_sourcing() && (((d2 >> 5) & 1) || ((d2 >> 4) & 1) || zpps_charging());    /* (our own 5 V is no source) */
	zuma_cable_power = online;
	zc_dtls = d1 & 0xF;
	zc_ma = ma;
	zc_cycles = ((uint32_t)cyc + 50) / 100;
	if (!zpps_owns()) {                                     /* (the main charger is off while the charge pump charges) */
		chg_policy(t_dc, mv, online);
	}

	bzero(b, sizeof(*b));
	b->size = sizeof(*b);
	b->percent_hundredths = (int32_t)((uint32_t)soc * 100 / 256);
	b->percent_hundredths = b->percent_hundredths > 10000 ? 10000 : b->percent_hundredths;
	b->voltage_uv = (int32_t)mv * 1000;
	b->current_ua = ma * 1000;
	b->temperature_hundredths = t_dc * 10;
	b->present = 1;
	b->external = online;
	if (!online) {
		b->status = 2;
	} else if (zc_dtls == 4 || (b->percent_hundredths >= 9950 && ma <= 20)) {
		b->status = 4;
	} else if (ma > 20) {
		b->status = 1;
	} else {
		b->status = 3;
	}
	b->charge_uah = (int32_t)(rep * lsb) * 1000;
	b->full_uah = (int32_t)(full * lsb) * 1000;
	b->design_uah = (int32_t)(des * lsb) * 1000;
	b->cycles = (cyc + 50) / 100;
	static int32_t made, first_use;
	static bool dated;
	if (!dated) {
		dated = true;
		made = ee_day(EE_MYMD);
		first_use = ee_day(EE_AYMD);
		printf("zbattery: the pack was made on day %d and first used on day %d since 1970 (0: not in its memory)\n", made,
		    first_use);
		zc_resistance = ee_resistance(EE_RAVG);
		zc_resistance_new = ee_resistance(EE_ACIM);
		printf("zbattery: the pack's resistance is %d (%d samples), %d when new, in tenths of a milliohm\n", zc_resistance,
		    ee_resistance(EE_RAVG + 2), zc_resistance_new);
	}
	b->resistance = zc_resistance;
	b->resistance_new = zc_resistance_new;
	b->made_day = made;
	b->first_use_day = first_use;
	if (b->full_uah > b->design_uah * 11 / 10 || b->full_uah < 1000000) {
		b->full_uah = b->design_uah;
	}
	/* BC1.2 CHGTYP 1 SDP, 2 CDP, 3 DCP -> Linux's POWER_SUPPLY_USB_TYPE_*: 1 SDP, 2 DCP, 3 CDP; 6 PD, 5 Type-C */
	uint32_t typ = tc_bc & 3;
	b->usb_type = !online ? 0 : typ == 1 ? 1 : typ == 2 ? 3 : typ == 3 ? 2 : 0;
	b->minutes_to_empty = b->minutes_to_full = -1;
	if (zpps_charging()) {                                  /* (its requests change every second: iOS is told one thing) */
		b->usb_type = 6;
		b->usb_voltage_uv = 9000000;
		b->usb_current_ua = 3000000;
	} else if (online && pd_state == PD_READY && pd_mv) {
		b->usb_type = 6;
		b->usb_voltage_uv = (int32_t)pd_mv * 1000;
		b->usb_current_ua = (int32_t)pd_ma * 1000;
	} else if (online && chg_ilim_ma) {
		b->usb_voltage_uv = 5000000;
		b->usb_current_ua = (int32_t)chg_ilim_ma * 1000;
		if (chg_ilim_ma > 500 && b->usb_type != 2 && b->usb_type != 3) {
			b->usb_type = 5;
		}
	}
	/* a gauge reset: the model back (once a minute at most while it fails, 5 times) */
	if ((st & FG_STATUS_POR) && zc_model_state != 1 && zc_model_fails < 5) {
		uint32_t on = 1;
		(void)PE_parse_boot_argn("zbattery_model", &on, sizeof(on));
		if (on) {
			zc_model_load();
		}
	} else if (zc_model_state == 0 && !(st & FG_STATUS_POR)) {
		uint16_t ver = 0;
		zc_model_state = 2;
		fg_rd(FG_TALRTTH, &ver);
		printf("zbattery: gauge model in place (version %u, TaskPeriod %#x)\n", ver >> 8, tp);
	}
	return true;
}

static void
zc_say(const struct hakios_battery_state *b)
{
	printf("zbattery: %d.%02d %%, %d mV, %d mA, %d.%d C, %u/%u/%u mAh, %d cycles, %s (dtls %u); input %u mA, charge %u mA "
	    "(tier %u%s); cable %u mV, cc %#x bc %u; pd %s %u mV %u mA (contracts %u, hard resets %u/%u, irqs %u); i2c %u/%u failed\n",
	    b->percent_hundredths / 100, b->percent_hundredths % 100, b->voltage_uv / 1000, b->current_ua / 1000,
	    b->temperature_hundredths / 100, (b->temperature_hundredths < 0 ? -b->temperature_hundredths : b->temperature_hundredths) % 100 / 10,
	    b->charge_uah / 1000, b->full_uah / 1000, b->design_uah / 1000, b->cycles,
	    b->status == 1 ? "charging" : b->status == 4 ? "full" : b->status == 3 ? "not charging" : "discharging", zc_dtls,
	    chg_ilim_ma, chg_cc_ma, chg_tier, chg_off ? ", off" : "", pd_vbus_mv, tc_cc, tc_bc & 3,
	    pd_state == PD_READY ? "contract" : pd_state == PD_DETACHED ? "detached" : pd_state == PD_GAVE_UP ? "none" : "negotiating",
	    pd_mv, pd_ma, pd_n_contract, pd_n_hr_tx, pd_n_hr_rx, pd_n_irq, bus11.failed, bus9.failed);
}

SYSCTL_DECL(_kern_hakios);
/* ---- ODPM: the PMICs' power meters, rail by rail (Google's odpm.c, s2mpg1415-meter.h; rails from the live device tree's
 * s2mpg14/s2mpg15 odpm { } nodes). Both PMICs are on the APM's bus: ACPM IPC channel 2 (as zuma_touch.c), speedy
 * channel 0 the main PMIC (S2MPG14), 1 the sub (S2MPG15), block 0x0A the meter. Each meter: 12 channels, accumulating
 * power at 125 Hz (bucks/LDOs) and 31.25 Hz (the external shunts); the average over a span is
 * (acc - acc') / (count - count') x the rail's resolution in mW per unit. Boot-arg odpm=0: not. ---- */

#define ODPM_MBOX_PA            0x15110000ULL
#define ODPM_SRAM_PA            0x15700000ULL
#define ODPM_SRAM_SIZE          0x58000
#define M_CTRL1                 0x08            /* METER_EN bit 0, EXT_METER_EN bit 1, INT_SAMP_RATE bits 4:2 */
#define M_CTRL2                 0x09            /* EXT_SAMP_RATE bits 2:0, EXT channels bits 5:3, ASYNC_RD bit 7 */
#define M_CTRL4                 0x0B            /* accumulator mode: 0 power, 0xFF current (+ CTRL5 bits 3:0) */
#define M_BUCKEN1               0x0F
#define M_MUXSEL0               0x11
#define M_ACC_DATA              0x63            /* 12 x 6 bytes, 41 bits */
#define M_ACC_COUNT             0xAB            /* 3 bytes, 20 bits */

static vm_offset_t od_mbox, od_sram;
static bool od_on = true;
static struct { uint32_t id, len, size, txf, txb, rxr, rxf, rxb, seq; } od_a;
static bool od_up;
static uint32_t od_errors;

/* resolutions in nW per unit (s2mpg1415-register.h: CMS 0.006868, CMD 0.013736, CMT 0.020604 mW; the shunts:
 * 2.1978 x 0.7935698 x 8 x 10 / shunt in uOhm, mW) */
#define R_CMS   6868
#define R_CMD   13736
#define R_CMT   20604
#define R_VM    6868    /* (S2MPG15 BUCK7/D/A: VM_POWER; not metered here) */
#define R_NL450 1374
#define R_NL1200 1832
#define R_NL800 2442
#define R_SH5   27906   /* 5 mOhm shunt */
#define R_SH10  13953   /* 10 mOhm shunt */
static const struct od_rail { uint8_t mux; uint32_t nw; const char *name; } od_rails[2][12] = {
	{       /* S2MPG14 (main) */
		{ 0x01, R_CMS, "MIF" }, { 0x02, R_CMD, "X3" }, { 0x03, R_CMT, "A715" }, { 0x04, R_CMD, "A510" },
		{ 0x05, R_CMT, "INT" }, { 0x06, R_CMS, "LLDO1" }, { 0x07, R_CMT, "TPU" }, { 0x08, R_CMS, "LLDO2" },
		{ 0x36, R_NL450, "DISP-L22M" }, { 0x09, R_CMS, "A510-M" }, { 0x5d, R_SH5, "MODEM" }, { 0x5e, R_SH5, "RFFE" },
	},
	{       /* S2MPG15 (sub) */
		{ 0x01, R_CMD, "CAM" }, { 0x02, R_CMD, "GPU" }, { 0x04, R_CMS, "DDR-VDD2H" }, { 0x05, R_CMS, "DDR-VDDQ" },
		{ 0x08, R_CMS, "GPU-L2" }, { 0x09, R_CMS, "AOC" }, { 0x22, R_NL1200, "PLL-MIPI-UFS" }, { 0x06, R_CMS, "LLDO-S6" },
		{ 0x35, R_NL800, "DDR-VDD2L" }, { 0x5c, R_SH10, "DISPLAY" }, { 0x5d, R_SH10, "WLAN-BT" }, { 0x5e, R_SH10, "MMWAVE" },
	},
};
static uint64_t od_acc[2][12], od_cnt[2];
/*
 * The sub PMIC (S2MPG15) clears its accumulators and count at each ASYNC_RD, as Linux's odpm.c takes them; the main one
 * (S2MPG14) here does not: its count went on growing (7559, 15104, 27664 ... at 125 Hz) and what was shown for its
 * rails was the average since the meter started (2026-12-18). So each PMIC's way is told from its 2nd and 3rd reads and
 * a growing one is taken by differences (count 20 bits, accumulators 41: both wrap).
 */
static uint64_t od_prev_acc[2][12], od_prev_cnt[2];
static uint8_t od_reads[2], od_growing[2];
static uint32_t od_mw[2][12];   /* the last span's average, mW */
static uint64_t od_at;

static LCK_MTX_DECLARE(od_mtx, &zc_lck_grp);     /* one request at a time: this driver's thread and hakios_pmic_sub_ldo()'s callers */
static uint32_t od_ready;

static int od_xfer_locked(uint32_t *cmd);
static int
od_xfer(uint32_t *cmd)
{
	lck_mtx_lock(&od_mtx);
	int r = od_xfer_locked(cmd);
	lck_mtx_unlock(&od_mtx);
	return r;
}

static int
od_xfer_locked(uint32_t *cmd)
{
	uint32_t txf = rd(od_sram + od_a.txf), seq;

	if (++od_a.seq >= 64) {
		od_a.seq = 1;
	}
	seq = od_a.seq;
	cmd[0] = (cmd[0] & ~(0x3Fu << 16)) | (seq << 16);
	for (uint32_t i = 0; i < 4; i++) {
		wr(od_sram + od_a.txb + od_a.size * txf + 4 * i, cmd[i]);
	}
	wr(od_sram + od_a.txf, (txf + 1) % od_a.len);
	wr(od_mbox + 0x40, 1u << od_a.id);              /* APM_INTGR */
	for (uint32_t t = 0; t < 20000; t++) {
		uint32_t rf = rd(od_sram + od_a.rxf), rp = rd(od_sram + od_a.rxr);

		while (rp != rf) {
			uint32_t e = od_a.rxb + od_a.size * rp, got = (rd(od_sram + e) >> 16) & 0x3F;

			if (got == seq) {
				for (uint32_t i = 0; i < 4; i++) {
					cmd[i] = rd(od_sram + e + 4 * i);
				}
			}
			rp = (rp + 1) % od_a.len;
			wr(od_sram + od_a.rxr, rp);
			wr(od_mbox + 0x24, 1u << od_a.id);      /* AP_INTCR */
			if (got == seq) {
				return (int)(cmd[1] >> 24);
			}
		}
		delay(5);
	}
	od_errors++;
	return -1;
}

/* the meter of PMIC P (0 main, 1 sub): FUNC 0 read, 1 write, 2 update, 3 bulk read, 4 bulk write */
static int
od_rd(uint32_t p, uint8_t reg, uint8_t *v)
{
	uint32_t c[4] = { reg | (0x0Au << 8) | (p << 12), 0, 0, 0 };
	int r = od_xfer(c);

	*v = (uint8_t)(c[1] >> 8);
	return r;
}
static int
od_wr(uint32_t p, uint8_t reg, uint8_t v)
{
	uint32_t c[4] = { reg | (0x0Au << 8) | (p << 12), 1u | ((uint32_t)v << 8), 0, 0 };

	return od_xfer(c);
}
static int
od_upd(uint32_t p, uint8_t reg, uint8_t v, uint8_t mask)
{
	uint32_t c[4] = { reg | (0x0Au << 8) | (p << 12), 2u | ((uint32_t)v << 8) | ((uint32_t)mask << 16), 0, 0 };

	return od_xfer(c);
}
static int
od_bulk(uint32_t p, uint8_t reg, uint8_t *buf, uint32_t n)
{
	while (n > 0) {
		uint32_t k = MIN(n, 8u), c[4] = { reg | (0x0Au << 8) | (p << 12), 3u | (k << 8), 0, 0 };

		if (od_xfer(c) != 0) {
			return -1;
		}
		for (uint32_t i = 0; i < k; i++) {
			buf[i] = (uint8_t)((i < 4 ? c[2] : c[3]) >> (8 * (i & 3)));
		}
		reg += k; buf += k; n -= k;
	}
	return 0;
}

static bool od_open_locked(void);
/* the PMICs' channel, opened by whoever needs it first */
static bool
od_open(void)
{
	lck_mtx_lock(&od_mtx);
	const bool ok = od_ready || od_open_locked();
	lck_mtx_unlock(&od_mtx);
	return ok;
}

/*
 * A supply of the sub PMIC (S2MPG15) on: its control register REG in block 1 (voltage in bits 5:0, on in bit 7), if the voltage
 * it is set to (MIN + n * 25 mV) lies between LO and HI (uV), its limits in the device tree. 0: on.
 */
int hakios_pmic_sub_ldo(uint8_t reg, uint32_t min, uint32_t lo, uint32_t hi, uint8_t *was);
int
hakios_pmic_sub_ldo(uint8_t reg, uint32_t min, uint32_t lo, uint32_t hi, uint8_t *was)
{
	uint32_t c[4] = { reg | (1u << 8) | (1u << 12), 0, 0, 0 }, uv;

	if (!od_open()) {
		return -1;
	}
	if (od_xfer(c) != 0) {
		return -2;
	}
	*was = (uint8_t)(c[1] >> 8);
	uv = min + (*was & 0x3Fu) * 25000;
	if (uv < lo || uv > hi) {
		return -3;
	}
	if (*was & 0x80) {
		return 0;
	}
	uint32_t u[4] = { reg | (1u << 8) | (1u << 12), 2u | (0x80u << 8) | (0x80u << 16), 0, 0 };
	return od_xfer(u) != 0 ? -4 : 0;
}

/*
 * The sub PMIC's registers for the cameras (zuma_camera.c): type 0xc its GPIOs (GPIO0_SET 0x8 + n: 0..3 only), type 1 its supplies
 * (written: LDO12's on bits, LDO26's on bits, never a voltage). 0: done.
 */
int hakios_pmic_camera(unsigned type, unsigned reg, bool write, uint8_t *v);
int
hakios_pmic_camera(unsigned type, unsigned reg, bool write, uint8_t *v)
{
	const bool gpio = type == 0xc && reg >= 0x8 && reg <= 0xb, ldo = type == 1 && (reg == 0x3a || reg == 0x48);
	uint32_t c[4] = { reg | (type << 8) | (1u << 12), 0, 0, 0 };

	if (!gpio && !ldo) {
		return -3;
	}
	if (write) {
		c[1] = 2u | ((uint32_t)*v << 8) | ((gpio ? 0x60u : 0xC0u) << 16);       /* update: only those bits */
	}
	if (!od_open()) {
		return -1;
	}
	if (od_xfer(c) != 0) {
		return -2;
	}
	if (!write) {
		*v = (uint8_t)(c[1] >> 8);
	}
	return 0;
}

/* a register of the main PMIC's block 1: read any; written only the CPU supplies' current warnings (zuma_bcl.c). 0: done */
int hakios_pmic_main(uint8_t reg, bool write, uint8_t *v);
int
hakios_pmic_main(uint8_t reg, bool write, uint8_t *v)
{
	uint32_t c[4] = { reg | (1u << 8), write ? 1u | ((uint32_t)*v << 8) : 0, 0, 0 };

	if (write && reg != 0xBB && reg != 0xBC && reg != 0xBE && reg != 0xBF && reg != 0xC1 && reg != 0xC2) {
		return -3;
	}
	if (!od_open()) {
		return -1;
	}
	if (od_xfer(c) != 0) {
		return -2;
	}
	if (!write) {
		*v = (uint8_t)(c[1] >> 8);
	}
	return 0;
}

/* ---- the main PMIC's real-time clock (S2MPG14; Google's rtc-s2mpg14.c, as our UEFI's ShibaRealTimeClockLib reads it at
 * boot): block 2 on the same bus. Set to UTC when Darwin's calendar is set (the network's time), so that the next boot
 * starts from it. Written on this driver's thread only; nothing written when it is right to 2 s. ---- */
#define RTC_CTRL        0x00            /* 24-hour mode bit 1, BCD bit 0 */
#define RTC_UPDATE      0x01            /* RUDR bit 0, WUDR bit 1, FREEZE bit 2, AUDR bit 4 */
#define RTC_SEC         0x06            /* SEC MIN HOUR WEEK DAY MON YEAR */
#define RTC_NONCE0      0x1C

static long rtc_want;                   /* seconds since 1970 asked for (0: nothing asked) */
static uint64_t rtc_want_at;            /* ... mach_continuous_time() then */

void hakios_zuma_rtc_set(long secs);
void
hakios_zuma_rtc_set(long secs)          /* any thread: it is only noted */
{
	os_atomic_store(&rtc_want_at, mach_continuous_time(), relaxed);
	os_atomic_store(&rtc_want, secs, release);
}

static int
rtc_xfer(uint8_t reg, uint32_t func, uint8_t *buf, uint32_t n)  /* FUNC 0 read, 1 write, 3 bulk read, 4 bulk write */
{
	uint32_t c[4] = { reg | (0x02u << 8), func | ((func < 2 ? buf[0] : n) << 8), 0, 0 };

	for (uint32_t i = 0; func == 4 && i < n; i++) {
		c[2 + i / 4] |= (uint32_t)buf[i] << (8 * (i % 4));
	}
	if (od_xfer(c) != 0) {
		return -1;
	}
	if (func == 0) {
		buf[0] = (uint8_t)(c[1] >> 8);
	}
	for (uint32_t i = 0; func == 3 && i < n; i++) {
		buf[i] = (uint8_t)(c[2 + i / 4] >> (8 * (i % 4)));
	}
	return 0;
}

static int
rtc_update(uint8_t bit)
{
	uint8_t u = 0;

	if (rtc_xfer(RTC_UPDATE, 0, &u, 1) != 0) {
		return -1;
	}
	u &= (uint8_t)~(0x04 | 0x01 | bit);
	if (rtc_xfer(RTC_UPDATE, 1, &u, 1) != 0) {
		return -1;
	}
	delay(50);
	u |= bit;
	if (rtc_xfer(RTC_UPDATE, 1, &u, 1) != 0) {
		return -1;
	}
	delay(1000);
	return 0;
}

static long
rtc_days(long y, long m, long d)                /* days from 1970-01-01 (days_from_civil) */
{
	y -= m <= 2;
	long era = y / 400, yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;

	return era * 146097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468;
}

static void
rtc_follow(void)
{
	long want = os_atomic_xchg(&rtc_want, 0, acquire), had = 0, days, secs, y, m, d;
	uint8_t ctrl = 0, t[7] = { 0 };
	uint64_t ns;
	bool ok;

	if (want == 0) {
		return;
	}
	absolutetime_to_nanoseconds(mach_continuous_time() - os_atomic_load(&rtc_want_at, relaxed), &ns);
	want += (long)(ns / NSEC_PER_SEC);
	if (want < 1704067200 || rtc_update(0x01) != 0 || rtc_xfer(RTC_CTRL, 0, &ctrl, 1) != 0 ||
	    rtc_xfer(RTC_SEC, 3, t, 7) != 0) {
		printf("zbattery: rtc: not read (asked for %ld)\n", want);
		return;
	}
	if ((ctrl & 3) == 2) {
		had = rtc_days(2000 + (t[6] & 0x7F), t[5] & 0x0F, t[4] & 0x1F) * 86400 + (t[2] & 0x1F) * 3600 + (t[1] & 0x7F) * 60 +
		    (t[0] & 0x7F);
		if (had >= want - 2 && had <= want + 2) {
			return;
		}
	} else {                                /* (reset: 24-hour binary mode first, as Linux's s2m_rtc_init_reg) */
		uint8_t mode = 2, nonce = 222;

		if (rtc_xfer(RTC_CTRL, 1, &mode, 1) != 0 || rtc_update(0x10) != 0 || rtc_xfer(RTC_NONCE0, 1, &nonce, 1) != 0) {
			printf("zbattery: rtc: was reset (control %#x) and cannot be set up\n", ctrl);
			return;
		}
	}
	days = want / 86400;
	secs = want % 86400;
	y = 1970 + days / 366;
	while (rtc_days(y + 1, 1, 1) <= days) {
		y++;
	}
	for (m = 12; rtc_days(y, m, 1) > days; m--) {
		;
	}
	d = days - rtc_days(y, m, 1) + 1;
	t[0] = (uint8_t)(secs % 60);
	t[1] = (uint8_t)(secs / 60 % 60);
	t[2] = (uint8_t)(secs / 3600) | (secs >= 43200 ? 0x40 : 0);
	t[3] = (uint8_t)(1u << ((days + 4) % 7));
	t[4] = (uint8_t)d;
	t[5] = (uint8_t)m;
	t[6] = (uint8_t)(y - 2000);
	ok = rtc_xfer(RTC_SEC, 4, t, 7) == 0 && rtc_update(0x02) == 0;
	printf("zbattery: rtc: the PMIC's clock (control %#x) said %ld, set to %ld (%ld-%02ld-%02ld): %s\n", ctrl, had, want, y, m, d,
	    ok ? "done" : "FAILED");
}

static bool
od_open_locked(void)
{
	uint32_t chans, nap, ch;

	od_mbox = ml_io_map(ODPM_MBOX_PA, 0x1000);
	od_sram = ml_io_map(ODPM_SRAM_PA, ODPM_SRAM_SIZE);
	if (!od_mbox || !od_sram) {
		return false;
	}
	chans = rd(od_sram + 0xA000 + 8);
	nap = rd(od_sram + 0xA000 + 24);
	if (nap <= 2) {
		return false;
	}
	ch = chans + 72 * 2;
	od_a.id = rd(od_sram + ch); od_a.len = rd(od_sram + ch + 52); od_a.size = rd(od_sram + ch + 56);
	od_a.txf = rd(od_sram + ch + 20); od_a.txb = rd(od_sram + ch + 24);
	od_a.rxr = rd(od_sram + ch + 40); od_a.rxf = rd(od_sram + ch + 44); od_a.rxb = rd(od_sram + ch + 48);
	if (od_a.len < 3 || od_a.size < 16 || od_a.id >= 32 || od_a.txb >= ODPM_SRAM_SIZE || od_a.rxb >= ODPM_SRAM_SIZE) {
		return false;
	}
	od_ready = 1;
	return true;
}

static bool
od_setup(void)
{
	if (!od_open()) {
		return false;
	}
	for (uint32_t p = 0; p < 2; p++) {
		uint8_t c1 = 0, c2 = 0, bucken[2] = { 0xFF, 0x01 };

		if (od_rd(p, M_CTRL1, &c1) != 0 || od_rd(p, M_CTRL2, &c2) != 0) {
			printf("zbattery: odpm: PMIC %u's meter does not answer\n", p);
			return false;
		}
		printf("zbattery: odpm: PMIC %u's meter as found: CTRL1 %#x CTRL2 %#x\n", p, c1, c2);
		(void)od_upd(p, M_CTRL1, 0, 3);                         /* meters off while configured */
		(void)od_upd(p, M_CTRL1, 4u << 2, 7u << 2);             /* INT_125HZ */
		(void)od_upd(p, M_CTRL2, 2u, 7u);                       /* EXT_31P_25HZ */
		for (uint32_t i = 0; i < 12; i++) {
			(void)od_upd(p, (uint8_t)(M_MUXSEL0 + i), od_rails[p][i].mux, 0x7F);
		}
		(void)od_wr(p, M_BUCKEN1, bucken[0]);
		(void)od_wr(p, M_BUCKEN1 + 1, bucken[1]);
		(void)od_upd(p, M_CTRL2, 7u << 3, 7u << 3);             /* the three external channels */
		(void)od_wr(p, M_CTRL4, 0x00);                          /* accumulate power */
		(void)od_upd(p, M_CTRL4 + 1, 0x00, 0x0F);
		(void)od_upd(p, M_CTRL1, 3, 3);                         /* METER_EN, EXT_METER_EN */
	}
	return true;
}

/* a span: the accumulators read (ASYNC_RD), each rail's average since the last one */
static void
od_sample(void)
{
	for (uint32_t p = 0; p < 2; p++) {
		uint8_t b[12 * 6], cb[3], v = 0x80;
		uint64_t cnt;

		if (od_upd(p, M_CTRL2, 0x80, 0x80) != 0) {
			return;
		}
		for (uint32_t t = 0; t < 20 && (v & 0x80); t++) {
			delay(1000);
			if (od_rd(p, M_CTRL2, &v) != 0) {
				return;
			}
		}
		if (od_bulk(p, M_ACC_DATA, b, sizeof(b)) != 0 || od_bulk(p, M_ACC_COUNT, cb, 3) != 0) {
			return;
		}
		uint64_t raw = ((uint64_t)cb[0] | ((uint64_t)cb[1] << 8) | ((uint64_t)cb[2] << 16)) & 0xFFFFF;

		/* (the first read's span is from the meter's start, partial: the 2nd and 3rd say) */
		if (od_reads[p] < 3 && ++od_reads[p] == 3) {
			od_growing[p] = raw > od_prev_cnt[p] + od_prev_cnt[p] / 4;
			printf("zbattery: odpm: PMIC %u's count %s at each read (%llu, then %llu)\n", p,
			    od_growing[p] ? "goes on" : "starts again", od_prev_cnt[p], raw);
		}
		cnt = od_growing[p] ? ((raw - od_prev_cnt[p]) & 0xFFFFF) : raw;
		for (uint32_t i = 0; i < 12; i++) {
			const uint8_t *d = b + 6 * i;
			uint64_t acc = (uint64_t)d[0] | ((uint64_t)d[1] << 8) | ((uint64_t)d[2] << 16) | ((uint64_t)d[3] << 24) |
			    ((uint64_t)d[4] << 32) | ((uint64_t)(d[5] & 1) << 40);
			uint64_t span = od_growing[p] ? ((acc - od_prev_acc[p][i]) & ((1ull << 41) - 1)) : acc;

			/* what was read is the span since the last read, cnt samples */
			if (cnt != 0 && od_reads[p] >= 3) {
				od_mw[p][i] = (uint32_t)(span * od_rails[p][i].nw / cnt / 1000000);
			}
			od_prev_acc[p][i] = acc;
			od_acc[p][i] = span;
		}
		od_prev_cnt[p] = raw;
		od_cnt[p] = cnt;
	}
	od_at = mach_absolute_time();
}

static int
od_format(char *s, size_t n)
{
	size_t at = 0;
	uint32_t total = 0;

	for (uint32_t p = 0; p < 2; p++) {
		for (uint32_t i = 0; i < 12; i++) {
			total += od_mw[p][i];
			at += (size_t)snprintf(s + at, n - at, "%s %u ", od_rails[p][i].name, od_mw[p][i]);
			if (at >= n) {
				return (int)n;
			}
		}
	}
	at += (size_t)snprintf(s + at, n - at, "| metered %u mW over %llu/%llu samples (errors %u)", total, od_cnt[0], od_cnt[1],
	    od_errors);
	return (int)MIN(at, n);
}

static int
od_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2, oidp)
	char s[768];

	if (!od_up) {
		strlcpy(s, "no meter", sizeof(s));
	} else {
		od_format(s, sizeof(s));
	}
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, power, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, od_sysctl, "A",
    "the PMICs' power meters: each rail's average over the last 10 s, mW");

extern uint64_t zacpm_gpu(uint32_t domain, uint32_t khz, int64_t *gpu_temp, uint64_t *cpu_temps, uint64_t *mhz);
#include "zuma_pps.h"
#include "zuma_host.h"

static void
zc_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint64_t next_tick = 0, next_alert = 0;
	unsigned ticks = 0;

	if (pd_on) {
		zpps_init();
		pd_init();
		zh_init();
		pd_irq_ok = tcpc_irq_setup();
	}
	for (;;) {
		uint64_t now = mach_absolute_time(), deadline;
		bool kicked = os_atomic_xchg(&zc_kick, 0, acquire) != 0;

		if (pd_on && zc_replug) {
			/* a test: as if the cable were pulled for that many seconds and put back (both CC lines let go) */
			uint32_t secs = os_atomic_xchg(&zc_replug, 0, relaxed);
			secs = MIN(secs, 60u);
			printf("zbattery: test: the port lets go of the cable for %u s\n", secs);
			w8(TCPC, 0x1A, 0x0F);
			IOSleep(100);
			pd_service();
			IOSleep(secs * 1000);
			w8(TCPC, 0x1A, 0x0A);
			kicked = true;
			next_tick = 0;
		}
		if (pd_on && (kicked || now >= next_alert || now >= pd_deadline())) {
			pd_service();
			/* (a source waits ~30 ms for an answer: looked at often while it is spoken with, whatever the interrupt does) */
			const bool talking = pd_state == PD_WAIT_CAPS || pd_state == PD_WAIT_ACCEPT || pd_state == PD_WAIT_PSRDY;
			uint16_t left = 0;
			next_alert = mach_absolute_time() + ms_abs(pd_irq_ok && !talking ? 1000 : 5);
			if (pd_irq_ok && tc_alert(&left) && !(left & PD_ALERTS)) {
				tcpc_irq_rearm();
			} else if (pd_irq_ok) {
				pd_n_irq_stuck++;               /* an alert that does not clear: at the next look, not in a storm */
			}
		}
		if (pd_on && zp_mode != 0 && mach_absolute_time() >= zp.next) {
			zp.next = zpps_step(mach_absolute_time());
			if (pd_state == PD_WAIT_ACCEPT || pd_state == PD_WAIT_PSRDY || pd_state == PD_WAIT_CAPS) {
				next_alert = mach_absolute_time() + ms_abs(5);          /* it asked something: the answer looked for */
			}
		}
		if (pd_on && zh_mode != 0 && (kicked || mach_absolute_time() >= zh_next)) {
			const uint64_t next = zh_step(mach_absolute_time());    /* (it may set zh_next itself: a new state) */
			zh_next = next;
		}
		if (now >= next_tick || os_atomic_xchg(&zc_kick, 0, relaxed)) {
			struct hakios_battery_state b;
			if (zc_tick(&b)) {
				bool change = b.external != zc_last.external || b.status != zc_last.status ||
				    b.usb_type != zc_last.usb_type || b.usb_current_ua != zc_last.usb_current_ua;
				zc_last = b;
				hakios_battery_report(&b);
				if (ticks % 60 == 0 || change || (b.external && chg_ilim_ma > 500 && ticks % 12 == 0)) {
					zc_say(&b);
				}
			} else if (ticks % 12 == 0) {
				printf("zbattery: the fuel gauge does not answer (%u failed reads)\n", zc_fails);
			}
			if (od_on && ticks == 12) {
				od_up = od_setup();
				printf("zbattery: odpm: %s\n", od_up ? "the power meters run" : "no power meters");
			}
			if (od_up) {
				rtc_follow();
			}
			if (od_up && ticks % 2 == 0) {
				od_sample();
				/* a span far longer than the 10 s between reads: the system slept meanwhile (its average, mostly asleep) */
				bool slept = od_cnt[1] > 3 * 125 * 2 * POLL_MS / 1000;
				if (ticks % 12 == 0 || slept) {
					char line[768];
					od_format(line, sizeof(line));
					printf("zbattery: power, mW%s: %s\n", slept ? " (across a system sleep)" : "", line);
				}
			}
			ticks++;
			next_tick = mach_absolute_time() + ms_abs(POLL_MS);
		}
		deadline = next_tick;
		if (pd_on) {
			deadline = MIN(deadline, MIN(next_alert, pd_deadline()));
			if (zp_mode != 0) {
				deadline = MIN(deadline, zp.next);
			}
			if (zh_mode != 0) {
				deadline = MIN(deadline, zh_next);
			}
		}
		assert_wait_deadline((event_t)&zc_ev, THREAD_UNINT, deadline);
		if (zc_kick) {
			clear_wait(current_thread(), THREAD_AWAKENED);
			continue;
		}
		thread_block(THREAD_CONTINUE_NULL);
	}
}

/* ---- reboot mode (max77759_maxq.c: OPCODE_USER_SPACE_WRITE of RSBM) ------------------------------------------------ */

bool
hakios_zuma_battery_reboot_mode(uint32_t val)
{
	uint32_t mode = val | (1u << 31);
	uint8_t w1[17] = { 0x81, 0x82, 0x00, 0x04, (uint8_t)mode, (uint8_t)(mode >> 8), (uint8_t)(mode >> 16), (uint8_t)(mode >> 24) };
	uint8_t w2[17] = { 0x91 };
	uint8_t trig[2] = { 0xA1, 0x00 }, resp = 0;
	unsigned t;

	zpps_restart();

	if (!bus11.up || !xfer(&bus11, MAXQ, w1, sizeof(w1), NULL, 0) || !xfer(&bus11, MAXQ, w2, sizeof(w2), NULL, 0) ||
	    !xfer(&bus11, MAXQ, trig, sizeof(trig), NULL, 0)) {
		printf("zbattery: MAXQ reboot mode %#x: not written\n", val);
		return false;
	}
	for (t = 0; t < 200; t++) {
		uint8_t reg = 0xB1;
		delay(1000);
		if (xfer(&bus11, MAXQ, &reg, 1, &resp, 1) && resp == 0x82) {
			break;
		}
	}
	printf("zbattery: MAXQ reboot mode %#x: response %#x after %u ms\n", val, resp, t);
	return resp == 0x82;
}

/* ---- sysctl kern.hakios.battery ------------------------------------------------------------------------------------- */

static int
zc_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char s[512];
	const struct hakios_battery_state *b = &zc_last;

	snprintf(s, sizeof(s), "%d.%02d%% %dmV %dmA %d.%dC %u/%u/%umAh cycles %d status %d dtls %u input %umA charge %umA "
	    "tier %u cc %#x bc %u pd %u %umV %umA contracts %u hr %u/%u irqs %u alerts %u model %s state %d loads %u gmsr %d "
	    "id %d i2c %u/%u %u/%u vbus %umV stuck %u\n",
	    b->percent_hundredths / 100, b->percent_hundredths % 100, b->voltage_uv / 1000, b->current_ua / 1000,
	    b->temperature_hundredths / 100, (b->temperature_hundredths < 0 ? -b->temperature_hundredths : b->temperature_hundredths) % 100 / 10,
	    b->charge_uah / 1000, b->full_uah / 1000, b->design_uah / 1000, b->cycles, b->status, zc_dtls, chg_ilim_ma,
	    chg_cc_ma, chg_tier, tc_cc, tc_bc & 3, pd_state, pd_mv, pd_ma, pd_n_contract, pd_n_hr_tx, pd_n_hr_rx, pd_n_irq,
	    pd_n_alert, zc_model ? zc_model->name : "-", zc_model_state, zc_model_loads, zc_gmsr_used, zc_batt_id,
	    bus11.ok, bus11.failed, bus9.ok, bus9.failed, pd_vbus_mv, pd_n_irq_stuck);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, battery, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, zc_sysctl, "A",
    "battery, charger and USB PD state");
/* kern.hakios.charger: the charger's and the port's registers, for looking; written "ADDR": nothing is */
static int
zc_regs_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	static const struct { uint8_t dev, from, n; } part[] = {
		{ CHG, 0xB0, 32 }, { TCPC, 0x10, 32 }, { TCPC, 0x70, 8 }, { TCPC, 0x80, 24 },
	};
	char s[640];
	size_t at = 0;

	for (unsigned i = 0; i < sizeof(part) / sizeof(part[0]); i++) {
		uint8_t v[32];
		const bool ok = rd8(part[i].dev, part[i].from, v, part[i].n);
		at += scnprintf(s + at, sizeof(s) - at, "%s%02x:", i ? "\n" : "", part[i].from);
		for (unsigned k = 0; ok && k < part[i].n; k++) {
			at += scnprintf(s + at, sizeof(s) - at, " %02x", v[k]);
		}
	}
	at += scnprintf(s + at, sizeof(s) - at, "\nalert pin %u con %#x mask %#x pend %#x\n", (rd(alive + GPA8 + 4) >> TCPC_ALERT_PIN) & 1,
	    rd(alive + WKUP_ECON + GPA8_EINT_OFF), rd(alive + WKUP_EMASK + GPA8_EINT_OFF), rd(alive + WKUP_EPEND + GPA8_EINT_OFF));
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_UINT(_kern_hakios, OID_AUTO, usb_replug, CTLFLAG_RW | CTLFLAG_LOCKED, &zc_replug, 0,
    "a test: let go of the USB-C cable for that many seconds");
SYSCTL_PROC(_kern_hakios, OID_AUTO, charger, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, zc_regs_sysctl, "A",
    "the charger's and the USB-C port's registers");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_resistance, CTLFLAG_RD | CTLFLAG_LOCKED, &zc_resistance, 0,
    "the battery's resistance in tenths of a milliohm, 0 not known");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_resistance_new, CTLFLAG_RD | CTLFLAG_LOCKED, &zc_resistance_new, 0,
    "the same when the battery was new");

void
hakios_zuma_battery_init(void)
{
	uint32_t on = 1, sw;
	thread_t thread;

	(void)PE_parse_boot_argn("zbattery", &on, sizeof(on));
	if (!on) {
		return;
	}
	(void)PE_parse_boot_argn("odpm", &on, sizeof(on));
	od_on = on != 0;
	on = 1;
	(void)PE_parse_boot_argn("zbattery_pd", &on, sizeof(on));
	pd_on = on != 0;
	(void)PE_parse_boot_argn("zpps", &zp_mode, sizeof(zp_mode));
	(void)PE_parse_boot_argn("zhost", &zh_mode, sizeof(zh_mode));
	cmu = ml_io_map(CMU_PERIC1_PA, 0x4000);
	sysreg = ml_io_map(SYSREG_PERIC1_PA, 0x1000);
	gpio1 = ml_io_map(GPIO_PERIC1_PA, 0x1000);
	alive = ml_io_map(GPIO_ALIVE_PA, 0x1000);
	bus11.b = ml_io_map(HSI2C11_PA, 0x1000);
	bus9.b = ml_io_map(HSI2C9_PA, 0x1000);
	lck_mtx_init(&bus11.lock, &zc_lck_grp, LCK_ATTR_NULL);
	lck_mtx_init(&bus9.lock, &zc_lck_grp, LCK_ATTR_NULL);
	/* USI11 as ABL left it (its timing kept for resets): an I2C, out of reset, master, auto mode */
	for (unsigned i = 0; i < 7; i++) {
		bus11.timing[i] = rd(bus11.b + I_TIMING + 4 * i);
	}
	sw = rd(sysreg + 0xC);
	if ((sw & 7) != 4) {
		wr(sysreg + 0xC, (sw & ~7u) | 4u);
	}
	if (rd(bus11.b + I_USI_CON) & 1) {
		wr(bus11.b + I_USI_CON, 0);
	}
	if (!(rd(bus11.b + I_CONF) & (1u << 31)) || !(rd(bus11.b + I_CTL) & (1u << 3))) {
		wr(bus11.b + I_CTL, 1u << 3);
		wr(bus11.b + I_CONF, rd(bus11.b + I_CONF) | (1u << 31));
	}
	bus11.up = true;
	bus9_up();
	if (kernel_thread_start(zc_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "zbattery");
		thread_deallocate(thread);
		printf("zbattery: battery, charger and USB PD in XNU (timing fs %#x/%#x/%#x)\n", bus11.timing[3],
		    bus11.timing[4], bus11.timing[5]);
	}
}

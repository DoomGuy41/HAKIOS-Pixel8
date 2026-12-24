/*
 * zuma_camera.c: the Pixel 8's three cameras from XNU. Written over the Pixel 8a's driver (hackios-devices-shiba,
 * drivers/camera/hakios.akita_camera.c: the same chip, other sensors), whose power, bus and clock helpers are taken over here.
 *
 *   boitata    main: Samsung, 0x3D on hsi2c_1, 16-bit registers and values, reset gpp2-2, CIS_CLK3 on gpp9-0
 *   dokkaebi   front: Samsung, 0x10 on hsi2c_2, 16-bit registers and values, reset gpp4-2, CIS_CLK1
 *   sandworm   ultra-wide: Sony, 0x1A on hsi2c_3, 16-bit registers, 8-bit values, reset gpp6-3, CIS_CLK0
 * Rails: the SLG51002 camera PMIC (0x75 on the flashlight's bus, hsi2c_14), S2MPG15 LDO12 (1.8 V I/O), LDO26 (3.3 V, main) and its
 * GPIOs 0 (the camera PMIC's chip select), 1 (buck-boost), 2 (main's enable), 3 (buck). The orders and delays are the phone's own
 * device tree's (WinOnP8/hwinfo/live/fdt.dts, sensor@0..2 and module_power_seq@0).
 *
 * sysctl kern.hakios.cam=N (root), nothing before that:  1 a look, nothing written;  2 the camera PMIC woken and read;
 *   3 + bits 4/5/6 (0x13, 0x23, 0x43; 0x73 all): each camera powered, its identity read, powered down again.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <pexpert/pexpert.h>

#include "zuma_camera.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern int akita_i2c14_xfer(uint8_t addr, const uint8_t *w, unsigned wl, uint8_t *r, unsigned rl);
extern int hakios_pmic_camera(unsigned type, unsigned reg, bool write, uint8_t *v);
extern int hakios_pmic_sub_ldo(uint8_t reg, uint32_t min, uint32_t lo, uint32_t hi, uint8_t *was);

/* what this driver says: in the kernel's log, and the last test's kept for sysctl kern.hakios.cam_say */
static char cam_text[49152];
static unsigned cam_text_n;

void
zcam_printf(const char *f, ...)
{
	char l[512];
	va_list ap;
	int n;

	va_start(ap, f);
	n = vsnprintf(l, sizeof(l), f, ap);
	va_end(ap);
	n = MIN(n, (int)sizeof(l) - 1);
	(printf)("%s", l);
	if (n > 0 && cam_text_n + (unsigned)n < sizeof(cam_text)) {
		memcpy(cam_text + cam_text_n, l, (size_t)n + 1);
		cam_text_n += (unsigned)n;
	}
}
#define printf zcam_printf

#define CMU_TOP_PHYS            0x26040000ULL
#define CMU_TOP_CIS_MUX(n)      (0x1010 + 4 * (n))
#define CMU_TOP_CIS_DIV(n)      (0x1810 + 4 * (n))
#define CMU_TOP_CIS_GATE(n)     (0x2038 + 4 * (n))
#define CMU_PERIC0_PHYS         0x10800000ULL
#define SYSREG_PERIC0_PHYS      0x10821000ULL
#define GPIO_PERIC0_PHYS        0x10840000ULL
#define GPP(n)                  ((n) * 0x20)    /* gpp0..gpp15: CON +0, DAT +4, PUD +8, DRV +0xc */

#define S2MPG15_PM              0x1
#define S2MPG15_GPIO            0xc
#define S2MPG15_L12S_CTRL       0x3a
#define S2MPG15_L26S_CTRL       0x48
#define S2MPG15_GPIO_STATUS1    0x06
#define S2MPG15_GPIO0_SET       0x08
#define S2MPG15_GPIO_OEN        0x40
#define S2MPG15_GPIO_OUT        0x20
#define S2MPG15_L12S_ON         0xc0            /* L12S_CTRL bits 7:6 */

/* the camera PMIC */
#define SLG51002                0x75
#define SLG_PATN_ID_B0          0x1105
#define SLG_MATRIX_CONF_A       0x110d          /* LDOn on: bit n-1 */
#define SLG_FAULT_LOG1          0x1115
#define SLG_STATUS              0x1117
#define SLG_LDO_VSEL(n)         ((const uint16_t[]){ 0x2000, 0x2200, 0x2300, 0x2500, 0x2700, 0x2900, 0x3100, 0x3200 }[(n) - 1])
#define SLG_LDO_MINV(n)         (SLG_LDO_VSEL(n) + 0x60)
#define SLG_LDO_STATUS(n)       (SLG_LDO_VSEL(n) + 0xc1)
#define SLG_STA_VOUT_OK         0x02
#define SLG_STA_ILIM            0x01

/* the HSI2C (as zuma_torch.c's; U-Boot's struct exynos5_hsi2c) */
#define CTL                     0x00
#define FIFO_CTL                0x04
#define TRAILING_CTL            0x08
#define INT_EN                  0x20
#define INT_STAT                0x24
#define ERROR_STAT              0x2c
#define FIFO_STAT               0x30
#define TX_DATA                 0x34
#define RX_DATA                 0x38
#define CONF                    0x40
#define AUTO_CONF               0x44
#define TIMEOUT                 0x48
#define TRANS_STATUS            0x50
#define TIMING_FS1              0x60
#define TIMING_FS2              0x64
#define TIMING_FS3              0x68
#define TIMING_SLA              0x6c
#define ADDR                    0x70
#define USI_CON                 0xc4
#define USI_OPTION              0xc8
#define HSI2C_BATTERY_PHYS      0x10cb0000ULL   /* U-Boot's bus: its timing copied */
#define CMU_GATE_ON             0x00300000
#define USI_MODE_I2C            0x4

/* the three camera buses: USI n of PERIC0 */
static const struct {
	const char *name;
	uint32_t usi, mux, div, ipclk, pclk, rstn, mode, qch;
	unsigned bank;
} buses[3] = {
	{ "hsi2c_1 (main)", 1, 0x650, 0x1810, 0x2070, 0x2074, 0x20d0, 0x00, 0x3074, 2 },
	{ "hsi2c_2 (front)", 2, 0x660, 0x1814, 0x2078, 0x207c, 0x20d4, 0x04, 0x3078, 4 },
	{ "hsi2c_3 (ultra-wide)", 3, 0x670, 0x1818, 0x2080, 0x2084, 0x20d8, 0x08, 0x307c, 6 },
};

static vm_offset_t cmu_top, cmu_peric0, sysreg, gpio0, hsi2c[3], hsi2c_battery;
static const uint64_t hsi2c_phys[3] = { 0x10880000ULL, 0x10890000ULL, 0x108a0000ULL };

static inline uint32_t
rd(vm_offset_t a)
{
	return *(volatile uint32_t *)a;
}

/* one register of the S2MPG15 the cameras need (its GPIOs 0-2, LDO12, LDO26: zuma_battery.c lets no other through) */
static bool
spmic(bool write, unsigned type, unsigned reg, uint8_t *value)
{
	return hakios_pmic_camera(type, reg, write, value) == 0;
}

static inline void
wr(vm_offset_t a, uint32_t v)
{
	*(volatile uint32_t *)a = v;
}

/* ---- the camera PMIC, through the flashlight's bus ----------------------------------------------------------------- */

static bool
slg_read(uint16_t reg, uint8_t *buf, unsigned n)
{
	uint8_t a[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };

	return akita_i2c14_xfer(SLG51002, a, 2, buf, n) == 0;
}

static bool
slg_write(uint16_t reg, uint8_t value)
{
	uint8_t a[3] = { (uint8_t)(reg >> 8), (uint8_t)reg, value }, back = 0;

	return akita_i2c14_xfer(SLG51002, a, 3, NULL, 0) == 0 && slg_read(reg, &back, 1) &&
	       back == value;
}

/* an S2MPG15 GPIO an output at LEVEL */
static bool
spmic_gpio(unsigned n, bool level)
{
	uint8_t v = S2MPG15_GPIO_OEN | (level ? S2MPG15_GPIO_OUT : 0);

	return spmic(true, S2MPG15_GPIO, S2MPG15_GPIO0_SET + n, &v);
}

/* the PMIC's buck-boost (GPIO1), 2 ms, its chip select (GPIO0), ~10 ms to be ready (slg51002-core.c's probe) */
static bool
slg_wake(void)
{
	uint8_t id[3] = { 0 };

	if (!spmic_gpio(1, true)) {
		return false;
	}
	delay(2000);
	if (!spmic_gpio(3, true)) {             /* dlg,buck-gpios: S2MPG15 GPIO3 */
		return false;
	}
	delay(2000);
	if (!spmic_gpio(0, true)) {
		return false;
	}
	delay(12000);
	if (!slg_read(SLG_PATN_ID_B0, id, 3)) {
		printf("zuma camera: SLG51002: no answer at %#x after its wake-up\n", SLG51002);
		return false;
	}
	printf("zuma camera: SLG51002 answers: id %#x%s\n", id[2] << 16 | id[1] << 8 | id[0],
	    (id[2] << 16 | id[1] << 8 | id[0]) == 0xafda01 ? " (revision AA)" : "");
	return true;
}

static void
slg_look(const char *when)
{
	uint8_t en = 0, st = 0, flt = 0;

	slg_read(SLG_MATRIX_CONF_A, &en, 1);
	slg_read(SLG_STATUS, &st, 1);
	slg_read(SLG_FAULT_LOG1, &flt, 1);
	printf("zuma camera: SLG51002 %s: enables %#x status %#x fault log %#x\n", when, en, st, flt);
	for (unsigned n = 1; n <= 8; n++) {
		uint8_t vsel = 0, mm[2] = { 0 }, ls = 0;
		bool ok = slg_read(SLG_LDO_VSEL(n), &vsel, 1) && slg_read(SLG_LDO_MINV(n), mm, 2) &&
		    slg_read(SLG_LDO_STATUS(n), &ls, 1);
		unsigned base = n <= 5 ? 1200 : 400, step = n <= 5 ? 10 : 5;

		printf("zuma camera:   ldo%u: vsel %u (%u mV) range %u..%u (%u..%u mV) status %#x%s%s\n", n, vsel,
		    base + vsel * step, mm[0], mm[1], base + mm[0] * step, base + mm[1] * step, ls,
		    ok ? "" : " (NOT ALL READ)", (en >> (n - 1)) & 1 ? " ON" : "");
	}
}

/* LDOn at MV, then on; false (and left off) if MV is outside its range or it does not say it is up within 5 ms */
static bool
slg_ldo_on(unsigned n, unsigned mv)
{
	unsigned base = n <= 5 ? 1200 : 400, step = n <= 5 ? 10 : 5, code = (mv - base) / step;
	uint8_t mm[2] = { 0 }, en = 0, ls = 0;

	if (mv < base || !slg_read(SLG_LDO_MINV(n), mm, 2) || code < mm[0] || code > mm[1]) {
		printf("zuma camera: ldo%u: %u mV is outside its range (%u..%u): not turned on\n", n, mv, mm[0], mm[1]);
		return false;
	}
	if (!slg_write(SLG_LDO_VSEL(n), (uint8_t)code) || !slg_read(SLG_MATRIX_CONF_A, &en, 1) ||
	    !slg_write(SLG_MATRIX_CONF_A, en | (uint8_t)(1u << (n - 1)))) {
		printf("zuma camera: ldo%u: the PMIC did not take it\n", n);
		return false;
	}
	for (int i = 0; i < 5; i++) {
		delay(1000);
		if (slg_read(SLG_LDO_STATUS(n), &ls, 1) && (ls & (SLG_STA_VOUT_OK | SLG_STA_ILIM)) == SLG_STA_VOUT_OK) {
			printf("zuma camera: ldo%u on at %u mV (code %u)\n", n, mv, code);
			return true;
		}
	}
	printf("zuma camera: ldo%u: status %#x after 5 ms (no VOUT_OK, or the current limit): off again\n", n, ls);
	slg_read(SLG_MATRIX_CONF_A, &en, 1);
	slg_write(SLG_MATRIX_CONF_A, en & (uint8_t)~(1u << (n - 1)));
	return false;
}

static void
slg_ldo_off(unsigned n)
{
	uint8_t en = 0;

	if (slg_read(SLG_MATRIX_CONF_A, &en, 1)) {
		slg_write(SLG_MATRIX_CONF_A, en & (uint8_t)~(1u << (n - 1)));
	}
}

/* the camera I/O rail, S2MPG15 LDO12 (1.8 V as found: its voltage bits are left as they are) */
static bool
l12_set(bool on)
{
	uint8_t v = 0;

	if (!spmic(false, S2MPG15_PM, S2MPG15_L12S_CTRL, &v)) {
		return false;
	}
	v = on ? (v | S2MPG15_L12S_ON) : (v & (uint8_t)~S2MPG15_L12S_ON);
	if (!spmic(true, S2MPG15_PM, S2MPG15_L12S_CTRL, &v)) {
		return false;
	}
	printf("zuma camera: S2MPG15 LDO12 (L12S_CTRL %#x) %s\n", v, on ? "on" : "off");
	return true;
}

/* ---- the camera buses: USI1-3 of PERIC0 as I2C (as the flashlight's bus is brought up) ----------------------------- */

static unsigned i2c_errors;

static bool
i2c_wait(vm_offset_t b, uint32_t off, uint32_t mask, uint32_t want)
{
	for (unsigned i = 0; i < 10000; i++) {
		if ((rd(b + off) & mask) == want) {
			return true;
		}
		delay(1);
	}
	return false;
}

static bool
i2c_transfer(int bus, uint8_t addr, bool read, uint8_t *buf, unsigned len, bool stop)
{
	vm_offset_t b = hsi2c[bus];
	uint32_t s = 0;
	bool ok = true, ended = false;

	wr(b + TIMEOUT, rd(b + TIMEOUT) & ~(1u << 31));
	wr(b + ADDR, (uint32_t)(addr & 0x3ff) << 10);
	wr(b + CTL, (read ? (1u << 6) : (1u << 7)) | (1u << 0) | (1u << 3));
	wr(b + INT_STAT, 0xf80);
	wr(b + AUTO_CONF, len | (1u << 31) | (stop ? (1u << 17) : 0) | (read ? (1u << 16) : 0));
	for (unsigned i = 0; i < len && ok; i++) {
		if (read) {
			ok = i2c_wait(b, FIFO_STAT, 1u << 24, 0);
			if (ok) {
				buf[i] = (uint8_t)rd(b + RX_DATA);
			}
		} else {
			ok = i2c_wait(b, FIFO_STAT, 1u << 7, 0);
			if (ok) {
				wr(b + TX_DATA, buf[i]);
			}
		}
	}
	for (unsigned t = 0; t < 25000 && !ended; t++) {
		s = rd(b + INT_STAT);
		if (s & 0xf80) {
			wr(b + INT_STAT, s);
			ended = true;
		} else {
			delay(2);
		}
	}
	if (stop) {
		i2c_wait(b, TRANS_STATUS, 1u << 17, 0);
	}
	wr(b + CTL, 1u << 0);
	if (!ok || !ended || (s & 0xf00)) {
		if (i2c_errors++ < 12) {
			printf("zuma camera: %s: I2C %s of %u bytes at %#x failed (%s, INT_STAT %#x): FIFO_STAT %#x TRANS_STATUS %#x "
			    "ERROR_STAT %#x CTL %#x CONF %#x AUTO_CONF %#x INT_EN %#x TIMING %#x/%#x/%#x USI_CON %#x USI_OPTION %#x\n",
			    buses[bus].name, read ? "read" : "write", len, addr, !ok ? "the FIFO" : !ended ? "no end" : "an error", s,
			    rd(b + FIFO_STAT), rd(b + TRANS_STATUS), rd(b + ERROR_STAT), rd(b + CTL), rd(b + CONF), rd(b + AUTO_CONF),
			    rd(b + INT_EN), rd(b + TIMING_FS1), rd(b + TIMING_FS2), rd(b + TIMING_FS3), rd(b + USI_CON),
			    rd(b + USI_OPTION));
		}
		return false;
	}
	return true;
}

/* N bytes from 16-bit register REG of the device at ADDR on bus BUS */
static bool
i2c_read16(int bus, uint8_t addr, uint16_t reg, uint8_t *buf, unsigned n)
{
	uint8_t a[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };

	return i2c_transfer(bus, addr, false, a, 2, false) && i2c_transfer(bus, addr, true, buf, n, true);
}

static uint32_t i2c_was, i2c_now;

static bool
i2c_bus_up(int bus)
{
	vm_offset_t p = gpio0 + GPP(buses[bus].bank), b;

	if (hsi2c[bus] != 0) {
		return true;                    /* (up already) */
	}
	hsi2c[bus] = b = ml_io_map(hsi2c_phys[bus], 0x1000);
	if (!b || !hsi2c_battery) {
		return false;
	}
	/*
	 * The USI's Q-channel as USI14's is (the flashlight's bus, which works): 0x2 -- CLOCK_REQ held, the handshake off
	 * (cmucal-sfr.c QCH_CON_USIn_USI_QCH: bit 0 ENABLE, 1 CLOCK_REQ, 2 IGNORE_FORCE_PM_EN). With it as found the
	 * controller took the bytes and never ended a transfer (11-17, run-cam2: "no end, INT_STAT 0").
	 */
	printf("zuma camera: %s: Q-channel %#x as found\n", buses[bus].name, rd(cmu_peric0 + buses[bus].qch));
	wr(cmu_peric0 + buses[bus].qch, 0x2);
	wr(cmu_peric0 + buses[bus].pclk, CMU_GATE_ON);
	wr(cmu_peric0 + buses[bus].rstn, CMU_GATE_ON);
	wr(cmu_peric0 + buses[bus].ipclk, CMU_GATE_ON);
	delay(10);
	wr(sysreg + buses[bus].mode, USI_MODE_I2C);
	wr(b + USI_CON, rd(b + USI_CON) & ~1u);
	delay(10);
	wr(b + USI_OPTION, (rd(b + USI_OPTION) & ~(1u << 2)) | (1u << 1));
	/* SDA and SCL (pins 0 and 1 of the bank) the I2C's, function 3, pulled up (as found: pull-downs) -- their levels
	 * first, as inputs without pulls: both high if the bus's pull-ups have power (the camera I/O rail) */
	wr(p, rd(p) & ~0xffu);
	wr(p + 8, rd(p + 8) & ~0xffu);
	delay(100);
	printf("zuma camera: %s: idle lines as inputs: SDA %u SCL %u (dat %#x)\n", buses[bus].name, rd(p + 4) & 1,
	    (rd(p + 4) >> 1) & 1, rd(p + 4));
	/* (function 3, pulled up, as the tree's hsi2cN-bus states have it: the flashlight's bus is function 2, and function
	 * 2 here left the controller stuck in its address phase, TRANS_STATUS 0xa0006 -- 11-17, run-cam4) */
	wr(p + 8, (rd(p + 8) & ~0xffu) | 0x33);
	wr(p, (rd(p) & ~0xffu) | 0x33);
	wr(b + CTL, rd(b + CTL) | (1u << 31));
	wr(b + CTL, rd(b + CTL) & ~(1u << 31));
	wr(b + TRAILING_CTL, rd(hsi2c_battery + TRAILING_CTL));
	wr(b + TIMEOUT, rd(b + TIMEOUT) & ~(1u << 31));
	wr(b + CONF, rd(hsi2c_battery + CONF) | (1u << 31));
	wr(b + INT_EN, 0xf80);                  /* (not the battery's, 0 there: INT_STAT then never says a transfer is done) */
	wr(b + FIFO_CTL, 0x3);
	wr(b + TIMING_FS1, rd(hsi2c_battery + TIMING_FS1));
	wr(b + TIMING_FS2, rd(hsi2c_battery + TIMING_FS2));
	wr(b + TIMING_FS3, rd(hsi2c_battery + TIMING_FS3));
	wr(b + TIMING_SLA, rd(hsi2c_battery + TIMING_SLA));
	/*
	 * Fast mode plus: the tree has these buses at 950 kHz, the battery's is at 400. The clock's divider (FS3 23:16, +1) by
	 * that ratio, rounded up, and SCL's high time and the start's hold as i2c-exynos5.c counts them at that speed.
	 */
	const uint32_t div = (((rd(b + TIMING_FS3) >> 16 & 0xff) + 1) * 400 + 949) / 950;

	if (div > 1) {
		wr(b + TIMING_FS3, (rd(b + TIMING_FS3) & ~0xff0000u) | (div - 1) << 16);
		wr(b + TIMING_FS2, (rd(b + TIMING_FS2) & ~0xffu) | 0xe0);
		wr(b + TIMING_FS1, (rd(b + TIMING_FS1) & ~0xff0000u) | 0xe0u << 16);
	}
	i2c_was = rd(hsi2c_battery + TIMING_FS3);
	i2c_now = rd(b + TIMING_FS3);
	printf("zuma camera: %s up: sysreg mode %#x, pins gpp%u con %#x pud %#x; clock mux %#x div %#x, timing %#x/%#x/%#x\n", buses[bus].name,
	    rd(sysreg + buses[bus].mode), buses[bus].bank, rd(p), rd(p + 8), rd(cmu_peric0 + buses[bus].mux), rd(cmu_peric0 + buses[bus].div),
	    rd(b + TIMING_FS1), rd(b + TIMING_FS2), rd(b + TIMING_FS3));
	return true;
}

/* a pin of PERIC0 an output at LEVEL (bank, pin) */
static void
pin_out(unsigned bank, unsigned pin, bool level)
{
	vm_offset_t p = gpio0 + GPP(bank);

	wr(p + 4, (rd(p + 4) & ~(1u << pin)) | (level ? 1u << pin : 0));
	wr(p, (rd(p) & ~(0xfu << (4 * pin))) | (1u << (4 * pin)));
}

/* CIS_CLKn from the crystal (mux 0, divider 1: ~24.6 MHz) held on, and its pin (bank, pin) given to it (function 2); or
 * the pin back to an input and the gate to as found */
static void
mclk(unsigned n, unsigned bank, unsigned pin, bool on)
{
	vm_offset_t p = gpio0 + GPP(bank);

	if (on) {
		{
			unsigned m = 0; /* camera_mclkmux=N: CIS_CLKn's source (0 OSCCLK, 1 PLL_SHARED0_D3 711 MHz, ...): a test */

			PE_parse_boot_argn("camera_mclkmux", &m, sizeof(m));
			wr(cmu_top + CMU_TOP_CIS_MUX(n), m & 7);
		}
		{
			unsigned d = 0; /* camera_mclkdiv=N: CIS_CLKn's divider (a test: does the sensor's frame period follow it?) */

			PE_parse_boot_argn("camera_mclkdiv", &d, sizeof(d));
			wr(cmu_top + CMU_TOP_CIS_DIV(n), d & 0x1f);
		}
		wr(cmu_top + CMU_TOP_CIS_GATE(n), CMU_GATE_ON);
		wr(p, (rd(p) & ~(0xfu << (4 * pin))) | (2u << (4 * pin)));
		wr(p + 0xc, (rd(p + 0xc) & ~(0xfu << (4 * pin))) | (1u << (4 * pin)));        /* drive strength 1 (the tree's) */
	} else {
		wr(p, rd(p) & ~(0xfu << (4 * pin)));
		wr(cmu_top + CMU_TOP_CIS_GATE(n), 0x200000);
	}
	printf("zuma camera: CIS_CLK%u %s (mux %#x div %#x gate %#x; gpp%u con %#x)\n", n, on ? "on" : "off",
	    rd(cmu_top + CMU_TOP_CIS_MUX(n)), rd(cmu_top + CMU_TOP_CIS_DIV(n)), rd(cmu_top + CMU_TOP_CIS_GATE(n)), bank, rd(p));
}


/* ---- the cameras --------------------------------------------------------------------------------------------------- */

struct rail { uint8_t kind, n; uint16_t mv; uint32_t us; };     /* us: the wait after it */
enum { R_END, R_SLG, R_SLG_UNFED, R_SLGPIO, R_ENABLE, R_L12, R_L26, R_MCLK, R_RESET };

static const struct camera {
	const char *name;
	uint8_t bus, addr, wide;                /* wide: 16-bit values */
	uint8_t clk, clk_bank, clk_pin, reset_bank, reset_pin;
	uint16_t id_reg;
	struct rail up[12];
} cameras[3] = {
	{ "boitata (main)", 0, 0x3d, 1, 3, 9, 0, 2, 2, 0x0000,
	  { { R_SLG, 1, 2250, 500 }, { R_ENABLE, 2, 0, 10 }, { R_SLG, 8, 970, 750 }, { R_L26, 0, 0, 0 }, { R_L12, 0, 0, 0 },
	    { R_SLG, 4, 2950, 2000 }, { R_SLG, 5, 2900, 1000 }, { R_SLGPIO, 4, 0, 6000 }, { R_RESET, 0, 0, 1000 }, { R_MCLK, 0, 0, 9000 } } },
	{ "dokkaebi (front)", 1, 0x10, 1, 1, 5, 0, 4, 2, 0x0000,
	  { { R_SLG, 1, 2250, 500 }, { R_SLG_UNFED, 8, 970, 750 }, { R_L12, 0, 0, 0 }, { R_SLG, 3, 3000, 0 }, { R_SLG, 7, 1100, 1000 },
	    { R_MCLK, 0, 0, 1000 }, { R_RESET, 0, 0, 8000 } } },
	{ "sandworm (ultra-wide)", 2, 0x1a, 0, 0, 3, 0, 6, 3, 0x0016,
	  { { R_SLG, 1, 2250, 500 }, { R_SLG_UNFED, 8, 970, 750 }, { R_L12, 0, 0, 0 }, { R_SLG, 6, 1100, 0 }, { R_SLG, 4, 2950, 0 },
	    { R_SLG, 2, 2800, 100 }, { R_MCLK, 0, 0, 1000 }, { R_RESET, 0, 0, 10000 } } },
};

/* the camera PMIC's GPIOn (MUXARRAY_INPUT_SEL, bit 0), written in its test mode as slg51002-regulator.c does but on revision AB */
static bool
slg_gpio(unsigned n, bool on)
{
	static const uint16_t ctrl[4] = { 0x1710, 0x1711, 0x1712, 0x1713 };
	uint8_t enter[6] = { 0x11, 0x1a, 0x45, 0x53, 0x54, 0x4d }, leave[3] = { 0x11, 0x19, 0 }, v = 0;
	bool ok;

	if (n != 4) {                           /* (only GPIO4's register is known from the driver: GPIO4_CTRL, SEL_19) */
		return false;
	}
	ok = akita_i2c14_xfer(SLG51002, enter, 6, NULL, 0) == 0 && slg_read(ctrl[n - 1], &v, 1);
	printf("zuma camera: SLG51002 GPIO%u control %#x as found\n", n, v);
	ok = ok && slg_write(ctrl[n - 1], on ? v | 1 : v & (uint8_t)~1u);
	return akita_i2c14_xfer(SLG51002, leave, 3, NULL, 0) == 0 && ok;
}

static bool
rail_set(const struct camera *c, const struct rail *r, bool on)
{
	uint8_t was = 0;
	int e;

	switch (r->kind) {
	case R_SLG_UNFED:
		/*
		 * ldo8 for the front and the ultra-wide camera: Android sets it and switches it on without the buck that feeds it (the
		 * main camera's "enable", S2MPG15 GPIO2) and never looks whether it came up. The same here: no look.
		 */
		if (on) {
			uint8_t en = 0;

			return r->n == 8 && r->mv == 970 && slg_write(SLG_LDO_VSEL(8), (970 - 400) / 5) && slg_read(SLG_MATRIX_CONF_A, &en, 1) &&
			       slg_write(SLG_MATRIX_CONF_A, en | 0x80);
		}
		slg_ldo_off(r->n);
		return true;
	case R_SLG:
		if (on) {
			return slg_ldo_on(r->n, r->mv);
		}
		slg_ldo_off(r->n);
		return true;
	case R_SLGPIO:
		return slg_gpio(r->n, on);
	case R_ENABLE:
		return spmic_gpio(2, on);
	case R_L12:
		return on ? l12_set(true) : true;       /* (kept: the EEPROMs' and the buses' pull-ups) */
	case R_L26:
		if (!on) {
			return spmic(false, S2MPG15_PM, S2MPG15_L26S_CTRL, &was) &&
			       (was &= 0x3f, spmic(true, S2MPG15_PM, S2MPG15_L26S_CTRL, &was));
		}
		e = hakios_pmic_sub_ldo(S2MPG15_L26S_CTRL, 1800000, 3250000, 3300000, &was);
		printf("zuma camera: S2MPG15 LDO26 (L26S_CTRL %#x as found) on: %d\n", was, e);
		return e == 0;
	case R_MCLK:
		mclk(c->clk, c->clk_bank, c->clk_pin, on);
		return true;
	case R_RESET:
		pin_out(c->reset_bank, c->reset_pin, on);
		return true;
	}
	return false;
}

/* off again, in the reverse order: the first N steps */
static void
camera_down(const struct camera *c, unsigned n)
{
	while (n-- > 0) {
		(void)rail_set(c, &c->up[n], false);
		delay(c->up[n].kind == R_L12 || c->up[n].kind == R_L26 ? 0 : 1000);
	}
}

static bool
camera_up(const struct camera *c)
{
	unsigned n;

	pin_out(c->reset_bank, c->reset_pin, false);
	for (n = 0; c->up[n].kind != R_END; n++) {
		if (!rail_set(c, &c->up[n], true)) {
			printf("zuma camera: %s: step %u of its power-up failed: off again\n", c->name, n);
			camera_down(c, n + 1);
			return false;
		}
		delay(c->up[n].us);
	}
	return true;
}

static void
camera_identity(const struct camera *c)
{
	uint8_t id[4] = { 0 }, x[2] = { 0 };
	unsigned n = 0;
	bool a, b;

	if (!l12_set(true) || (delay(2000), !i2c_bus_up(c->bus)) || !camera_up(c)) {
		return;
	}
	while (c->up[n].kind != R_END) {
		n++;
	}
	a = i2c_read16(c->bus, c->addr, 0x0000, id, 4);
	b = i2c_read16(c->bus, c->addr, c->wide ? 0x0002 : 0x0016, x, 2);
	printf("zuma camera: %s at %#x: %s: 0x0000: %02x %02x %02x %02x, %#x: %02x %02x\n", c->name, c->addr,
	    a || b ? "ANSWERS" : "no answer", id[0], id[1], id[2], id[3], c->wide ? 2 : 0x16, x[0], x[1]);
	camera_down(c, n);
}

/* ---- for zuma_camera_fe.c ------------------------------------------------------------------------------------------ */

static LCK_GRP_DECLARE(cam_grp, "zuma-camera");
static LCK_MTX_DECLARE(cam_lock, &cam_grp);

void
zcam_lock(void)
{
	lck_mtx_lock(&cam_lock);
	cam_text_n = 0;
	cam_text[0] = 0;
}

void
zcam_unlock(void)
{
	lck_mtx_unlock(&cam_lock);
}

bool
zcam_i2c_write(unsigned camera, uint16_t reg, const uint8_t *data, unsigned n)
{
	uint8_t b[258];

	if (n > sizeof(b) - 2) {
		return false;
	}
	b[0] = (uint8_t)(reg >> 8);
	b[1] = (uint8_t)reg;
	memcpy(b + 2, data, n);
	return i2c_transfer(cameras[camera].bus, cameras[camera].addr, false, b, n + 2, true);
}

void
zcam_i2c_say(void)
{
	printf("zuma camera: the buses' timing 3 %#x, the battery's %#x; %u errors\n", i2c_now, i2c_was, i2c_errors);
}

bool
zcam_i2c_read(unsigned camera, uint16_t reg, uint8_t *data, unsigned n)
{
	return i2c_read16(cameras[camera].bus, cameras[camera].addr, reg, data, n);
}

/* the lens motors (AK7377 kind, 8-bit registers): the main camera's at 0x0c, the ultra-wide's at 0x0f, the front one has none */
bool
zcam_lens_write(unsigned camera, uint8_t reg, const uint8_t *data, unsigned n)
{
	uint8_t b[8] = { reg };

	if (camera == 1 || n > sizeof(b) - 1) {
		return false;
	}
	memcpy(b + 1, data, n);
	return i2c_transfer(cameras[camera].bus, camera == 0 ? 0x0c : 0x0f, false, b, n + 1, true);
}

bool
zcam_lens_read(unsigned camera, uint8_t reg, uint8_t *data, unsigned n)
{
	const uint8_t addr = camera == 0 ? 0x0c : 0x0f;

	return camera != 1 && i2c_transfer(cameras[camera].bus, addr, false, &reg, 1, false) &&
	       i2c_transfer(cameras[camera].bus, addr, true, data, n, true);
}

static bool cam_map(void);

static void
chip_down(void)
{
	(void)spmic_gpio(0, false);
	(void)spmic_gpio(3, false);
	(void)spmic_gpio(1, false);
}

bool
zcam_sensor_up(unsigned camera)
{
	const struct camera *c = &cameras[camera];

	if (!cam_map() || !slg_wake()) {
		return false;
	}
	if (!l12_set(true) || (delay(2000), !i2c_bus_up(c->bus)) || !camera_up(c)) {
		chip_down();
		return false;
	}
	return true;
}

void
zcam_sensor_down(unsigned camera)
{
	unsigned n = 0;

	while (cameras[camera].up[n].kind != R_END) {
		n++;
	}
	camera_down(&cameras[camera], n);
	chip_down();
}

static void
look(void)
{
	uint8_t l12 = 0, l26 = 0, g[4] = { 0 };
	bool ok;

	for (int n = 0; n < 4; n++) {
		printf("zuma camera: CIS_CLK%d: mux %#x div %#x gate %#x\n", n, rd(cmu_top + CMU_TOP_CIS_MUX(n)),
		    rd(cmu_top + CMU_TOP_CIS_DIV(n)), rd(cmu_top + CMU_TOP_CIS_GATE(n)));
	}
	for (int i = 0; i < 3; i++) {
		vm_offset_t p = gpio0 + GPP(buses[i].bank);

		printf("zuma camera: %s: mux %#x div %#x gates %#x/%#x/%#x mode %#x; gpp%u con %#x dat %#x pud %#x\n", buses[i].name,
		    rd(cmu_peric0 + buses[i].mux), rd(cmu_peric0 + buses[i].div), rd(cmu_peric0 + buses[i].ipclk),
		    rd(cmu_peric0 + buses[i].pclk), rd(cmu_peric0 + buses[i].rstn), rd(sysreg + buses[i].mode), buses[i].bank, rd(p),
		    rd(p + 4), rd(p + 8));
	}
	ok = spmic(false, S2MPG15_PM, S2MPG15_L12S_CTRL, &l12);
	ok = spmic(false, S2MPG15_PM, S2MPG15_L26S_CTRL, &l26) && ok;
	for (int i = 0; i < 4; i++) {
		ok = spmic(false, S2MPG15_GPIO, S2MPG15_GPIO0_SET + i, &g[i]) && ok;
	}
	printf("zuma camera: S2MPG15 (%s): L12S %#x L26S %#x GPIO0-3 %#x %#x %#x %#x\n", ok ? "answered" : "SOME READS FAILED", l12, l26,
	    g[0], g[1], g[2], g[3]);
}

static bool
cam_map(void)
{
	if (!cmu_top) {
		cmu_top = ml_io_map(CMU_TOP_PHYS, 0x8000);
		cmu_peric0 = ml_io_map(CMU_PERIC0_PHYS, 0x4000);
		sysreg = ml_io_map(SYSREG_PERIC0_PHYS, 0x1000);
		gpio0 = ml_io_map(GPIO_PERIC0_PHYS, 0x1000);
		hsi2c_battery = ml_io_map(HSI2C_BATTERY_PHYS, 0x1000);
	}
	if (!cmu_top || !cmu_peric0 || !sysreg || !gpio0 || !hsi2c_battery) {
		return false;
	}
	return true;
}

static int
cam_do(int mode)
{
	if (!cam_map()) {
		return ENXIO;
	}
	if (mode >= 0x100) {
		return zcam_fe_test((unsigned)mode - 0x100);
	}
	look();
	if ((mode & 0xf) < 2) {
		return 0;
	}
	if (!slg_wake()) {
		return EIO;
	}
	slg_look("as found");
	for (int i = 0; i < 3 && (mode & 0xf) == 3; i++) {
		if (mode & (0x10 << i)) {
			camera_identity(&cameras[i]);
		}
	}
	/* the camera PMIC asleep again: nothing is left on */
	chip_down();
	return 0;
}

static int
cam_sysctl SYSCTL_HANDLER_ARGS
{
	int v = 0, e = sysctl_handle_int(oidp, &v, 0, req);

#pragma unused(arg1, arg2)
	if (e || !req->newptr) {
		return e;
	}
	zcam_lock();
	e = cam_do(v);
	zcam_unlock();
	return e;
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, cam, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, cam_sysctl, "I", "the cameras: 1 look, 2 PMIC, 0x73 identities");
SYSCTL_STRING(_kern_hakios, OID_AUTO, cam_say, CTLFLAG_RD | CTLFLAG_LOCKED, cam_text, sizeof(cam_text), "what the last camera test said");

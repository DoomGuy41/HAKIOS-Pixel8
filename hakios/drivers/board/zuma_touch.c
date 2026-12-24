/*
 * The Google Pixel 8's touch screen (board "shiba", Tensor G3 / zuma): a Goodix GT9916 (Berlin-D) on HSI0's USI2 as
 * SPI (spi-s3c64xx registers), powered through the S2MPG14 PMIC behind ACPM, as a source of touches for
 * /dev/hakios-touch. Only on board "shiba" and with boot-arg touchscreen=1.
 *
 * A port of WinOnP8's p8touch.sys (win/touch/p8touch.c), which the phone's Windows uses; its sources were Google's
 * goodix_brl_*.c, spi-s3c64xx.c, acpm_ipc.c and the phone's live device tree. Here the interrupt line is not used:
 * a thread reads the frame header every touch_poll_us (8000) microseconds, faster while a finger is down.
 *
 * Fixed SoC addresses (all inside platform { } io window of zuma's soc.dtsi):
 *   SPI USI2 0x111D0000, CMU_HSI0 0x11000000, SYSREG_HSI0 0x11020000, the reset pin gpp21-2 (pinctrl 0x10C40000
 *   +0x40), PMU 0x15460000 (HSI0 power domain +0x2A80/+0x2A84), ACPM mailbox 0x15110000 and APM SRAM 0x15700000.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#define HAKIOS_MMIO_SYNC
#include "mmio.h"
#include "time.h"
#include "log.h"
#define printf hakios_say

#define SPI_PHYS        0x111D0000ULL
#define CMU_PHYS        0x11000000ULL
#define SYSREG_PHYS     0x11020000ULL
#define GPP_PHYS        0x10C40000ULL
#define PMU_PHYS        0x15460000ULL
#define MBOX_PHYS       0x15110000ULL
#define SRAM_PHYS       0x15700000ULL
#define SRAM_SIZE       0x58000

#define CONTACTS        10
#define MAX_X           1079
#define MAX_Y           2399

static vm_offset_t spi, cmu, sysreg, gpp, pmu, mbox, sram;
static uint8_t tx[1100], rx[1100];
static uint32_t data_addr, point_len, spi_errors;

static uint32_t sr(uint32_t o) { return rd(spi + o); }
static void sw(uint32_t o, uint32_t v) { wr(spi + o, v); }
static uint32_t rr(vm_offset_t b, uint32_t o) { return rd(b + o); }
static void rw(vm_offset_t b, uint32_t o, uint32_t v) { wr(b + o, v); }

/* ---- SPI ---- */
static void
spi_flush(void)
{
	uint32_t v = sr(0) & ~3u, i;
	sw(0, v);
	sw(0x20, 0);
	sw(0, (v | (1u << 5)) & ~(1u << 6));
	for (i = 0; i < 1000 && ((sr(0x14) >> 6) & 0x7F); i++) {
		spin_us(1);
	}
	for (i = 0; i < 1000 && ((sr(0x14) >> 15) & 0x7F); i++) {
		(void)sr(0x1C);
	}
	sw(0, sr(0) & ~(1u << 5));
	sw(0x8, sr(0x8) & ~6u);
}

static int
spi_chunk(const uint8_t *t, uint8_t *r, uint32_t n)
{
	uint32_t ch = sr(0) & ~((1u << 0) | (1u << 1) | (1u << 6)), i, w;
	sw(0x20, 0);
	sw(0x20, n | (1u << 16));
	for (i = 0; i < n; i++) {
		sw(0x18, t[i]);
	}
	sw(0, ch | 3);
	for (w = 0; w < 5000 && ((sr(0x14) >> 15) & 0x7F) < n; w++) {
		spin_us(1);
	}
	for (i = 0; i < n; i++) {
		r[i] = (uint8_t)sr(0x1C);
	}
	spi_flush();
	return w < 5000 ? 0 : -1;
}

static int
spi_xfer(uint32_t len)
{
	int r = 0;
	sw(0xC, 0);                             /* chip select low */
	spin_us(1);
	for (uint32_t o = 0; o < len && !r; o += 64) {
		r = spi_chunk(tx + o, rx + o, len - o > 64 ? 64 : len - o);
	}
	sw(0xC, 1);
	if (r) {
		spi_errors++;
	}
	return r;
}

static int
gdx_read(uint32_t addr, uint8_t *out, uint32_t len)
{
	if (len + 8 > sizeof(tx)) {
		return -1;
	}
	bzero(tx, len + 8);
	tx[0] = 0xF1; tx[1] = (uint8_t)(addr >> 24); tx[2] = (uint8_t)(addr >> 16); tx[3] = (uint8_t)(addr >> 8);
	tx[4] = (uint8_t)addr; tx[5] = tx[6] = tx[7] = 0xFF;
	int r = spi_xfer(len + 8);
	for (uint32_t i = 0; i < len; i++) {
		out[i] = rx[8 + i];
	}
	return r;
}

static int
gdx_write(uint32_t addr, const uint8_t *in, uint32_t len)
{
	if (len + 5 > sizeof(tx)) {
		return -1;
	}
	tx[0] = 0xF0; tx[1] = (uint8_t)(addr >> 24); tx[2] = (uint8_t)(addr >> 16); tx[3] = (uint8_t)(addr >> 8);
	tx[4] = (uint8_t)addr;
	for (uint32_t i = 0; i < len; i++) {
		tx[5 + i] = in[i];
	}
	return spi_xfer(len + 5);
}

static void
spi_setup(void)
{
	sw(0xC4, 0);
	sw(0xC8, (sr(0xC8) & ~4u) | 2u);        /* CLKREQ_ON; bit 0 must stay */
	sw(0xC, 1); sw(0x10, 0); sw(0x8, 0); sw(0x20, 0);
	sw(0x24, 0x1E); sw(0x24, 0); sw(0x28, 0);
	sw(0x8, 0x3FFu << 19);
	spi_flush();
	sw(0, sr(0) & ~((1u << 4) | (1u << 3) | (1u << 2)));
}

/* IC info (brl convert_ic_info): where the touch report is, and how long a point is. 0, or the failing step. */
static uint32_t
ic_info(void)
{
	static uint8_t info[1024];
	uint8_t b[2];
	uint32_t len = 0, i, n, hlen;
	const uint8_t *p;
	for (i = 0; i < 5; i++) {
		if (gdx_read(0x10070, b, 2)) {
			return 1;
		}
		len = b[0] | (b[1] << 8);
		if (len >= 80 && len < sizeof(info)) {
			break;
		}
		sleep_ms(1);
	}
	if (len < 80 || len >= sizeof(info)) {
		return 2;
	}
	if (gdx_read(0x10070, info, len)) {
		return 3;
	}
	p = info + 2 + 16 + 10 + 4;
	for (i = 0; i < 5; i++) {
		n = *p++;
		p += n * 2;
	}
	if (p + 52 > info + len) {
		return 4;
	}
	data_addr = p[44] | (p[45] << 8) | (p[46] << 16) | ((uint32_t)p[47] << 24);
	hlen = p[48] | (p[49] << 8);
	point_len = p[50] | (p[51] << 8);
	if (hlen != 8 || point_len < 8 || point_len > 16 || !data_addr) {
		return 5;
	}
	return 0;
}

/* ---- power: HSI0 domain, USI2 clock and mode, PMIC LDOs through ACPM (p8touch.c power_up) ---- */
struct acpm { uint32_t id, len, size, txf, txb, rxr, rxf, rxb, seq; };

static int
acpm_open(struct acpm *a, uint32_t chan)
{
	uint32_t chans = rr(sram, 0xA000 + 8), nap = rr(sram, 0xA000 + 24), ch;
	if (chan >= nap) {
		return -1;
	}
	ch = chans + 72 * chan;
	if (ch + 60 > SRAM_SIZE) {
		return -1;
	}
	a->id = rr(sram, ch); a->len = rr(sram, ch + 52); a->size = rr(sram, ch + 56);
	a->txf = rr(sram, ch + 20); a->txb = rr(sram, ch + 24);
	a->rxr = rr(sram, ch + 40); a->rxf = rr(sram, ch + 44); a->rxb = rr(sram, ch + 48);
	a->seq = 0;
	return a->len >= 3 && a->size >= 16 && a->id < 32 && a->txb < SRAM_SIZE && a->rxb < SRAM_SIZE ? 0 : -1;
}

static int
acpm_xfer(struct acpm *a, uint32_t *cmd)
{
	uint32_t txf = rr(sram, a->txf), i, t, rf, rp, seq;
	if (++a->seq >= 64) {
		a->seq = 1;
	}
	seq = a->seq;
	cmd[0] = (cmd[0] & ~(0x3Fu << 16)) | (seq << 16);
	for (i = 0; i < 4; i++) {
		rw(sram, a->txb + a->size * txf + 4 * i, cmd[i]);
	}
	rw(sram, a->txf, (txf + 1) % a->len);
	rw(mbox, 0x40, 1u << a->id);            /* APM_INTGR */
	for (t = 0; t < 10000; t++) {
		rf = rr(sram, a->rxf);
		rp = rr(sram, a->rxr);
		while (rp != rf) {
			uint32_t e = a->rxb + a->size * rp, got = (rr(sram, e) >> 16) & 0x3F;
			if (got == seq) {
				for (i = 0; i < 4; i++) {
					cmd[i] = rr(sram, e + 4 * i);
				}
			}
			rp = (rp + 1) % a->len;
			rw(sram, a->rxr, rp);
			rw(mbox, 0x24, 1u << a->id);    /* AP_INTCR */
			if (got == seq) {
				return 0;
			}
		}
		spin_us(10);
	}
	return -1;
}

static int
pmic_rd(struct acpm *a, uint32_t reg, uint8_t *v)
{
	uint32_t cmd[4] = { (1u << 8) | reg, 0, 0, 0 };
	if (acpm_xfer(a, cmd)) {
		return -1;
	}
	*v = (uint8_t)(cmd[1] >> 8);
	return (int)(cmd[1] >> 24);
}

static int
pmic_on(struct acpm *a, uint32_t reg)
{
	uint32_t cmd[4] = { (1u << 8) | reg, 2u | (0x80u << 8) | (0x80u << 16), 0, 0 };
	if (acpm_xfer(a, cmd)) {
		return -1;
	}
	return (int)(cmd[1] >> 24);
}

static uint32_t
power_up(void)
{
	struct acpm a;
	uint8_t v4 = 0, v25 = 0, b[8];
	uint32_t i, k, ok;
	if (!(rr(pmu, 0x2A84) & 1)) {
		rw(pmu, 0x2A80, rr(pmu, 0x2A80) | 1);
		for (i = 0; i < 1000 && !(rr(pmu, 0x2A84) & 1); i++) {
			spin_us(10);
		}
		if (!(rr(pmu, 0x2A84) & 1)) {
			return 10;
		}
	}
	rw(cmu, 0x101C, (rr(cmu, 0x101C) & ~1u) | 1u);
	rw(cmu, 0x181C, rr(cmu, 0x181C) & ~0xFu);
	rw(cmu, 0x20BC, rr(cmu, 0x20BC) | (3u << 20));
	rw(cmu, 0x20FC, rr(cmu, 0x20FC) | (3u << 20));
	rw(cmu, 0x2100, rr(cmu, 0x2100) | (3u << 20));
	rw(cmu, 0x2120, rr(cmu, 0x2120) | (3u << 20));
	rw(sysreg, 0x101C, (rr(sysreg, 0x101C) & ~7u) | 2u);
	spi_setup();
	rw(gpp, 0x40, (rr(gpp, 0x40) & ~(0xFu << 8)) | (1u << 8));     /* gpp21-2 output, low */
	rw(gpp, 0x44, rr(gpp, 0x44) & ~(1u << 2));
	if (acpm_open(&a, 2)) {
		return 11;
	}
	if (pmic_rd(&a, 0x43, &v25) || pmic_rd(&a, 0x2E, &v4)) {
		return 12;
	}
	if ((v25 & 0x3F) != 0x2C || (v4 & 0x3F) != 0x3C) {
		printf("zuma-touch: LDO25M %x, LDO4M %x: not the expected 1.8 V and 3.3 V, left off\n", v25, v4);
		return 13;
	}
	pmic_on(&a, 0x43);
	sleep_ms(3);
	pmic_on(&a, 0x2E);
	sleep_ms(35);
	rw(gpp, 0x44, rr(gpp, 0x44) | (1u << 2));                      /* reset high */
	sleep_ms(4);
	for (i = 0; i < 3; i++) {               /* brl_dev_confirm: 8 x 0xAA to BOOTOPTION 0x10000 */
		for (k = 0; k < 8; k++) {
			b[k] = 0xAA;
		}
		gdx_write(0x10000, b, 8);
		bzero(b, sizeof(b));
		gdx_read(0x10000, b, 8);
		for (ok = 1, k = 0; k < 8; k++) {
			ok &= b[k] == 0xAA;
		}
		if (ok) {
			break;
		}
		sleep_ms(5);
	}
	if (i == 3) {
		return 14;
	}
	sleep_ms(150);
	return 0;
}

/* ---- frames -> /dev/hakios-touch ---- */
static uint32_t down_mask, frames, posted;
static uint16_t fx[CONTACTS], fy[CONTACTS];

static uint32_t sx(uint32_t x) { return x * 65535u / MAX_X; }
static uint32_t sy(uint32_t y) { return y * 65535u / MAX_Y; }

/* One frame if the chip has one: 1 when something was consumed. */
static int
frame(void)
{
	uint8_t d[8 + CONTACTS * 16 + 2], zero = 0;
	uint32_t i, num, sum, now = 0;
	if (!data_addr || gdx_read(data_addr, d, 8) || !d[0]) {
		return 0;
	}
	if (!(d[0] & 0x80)) {
		gdx_write(data_addr, &zero, 1);
		return 1;
	}
	for (sum = 0, i = 0; i < 6; i++) {
		sum += d[i];
	}
	if ((sum & 0xFFFF) != (uint32_t)(d[6] | (d[7] << 8))) {
		gdx_write(data_addr, &zero, 1);
		return 1;
	}
	num = d[2] & 0xF;
	if (num > CONTACTS) {
		num = CONTACTS;
	}
	if (num) {
		if (gdx_read(data_addr + 8, d + 8, num * point_len + 2)) {
			return 0;
		}
		for (sum = 0, i = 0; i < num * point_len; i++) {
			sum += d[8 + i];
		}
		if ((sum & 0xFFFF) != (uint32_t)(d[8 + num * point_len] | (d[9 + num * point_len] << 8))) {
			gdx_write(data_addr, &zero, 1);
			return 1;
		}
	}
	gdx_write(data_addr, &zero, 1);         /* sync clean */
	frames++;
	for (i = 0; i < num; i++) {
		const uint8_t *pt = d + 8 + i * point_len;
		uint32_t id = pt[0] >> 4;
		if (id >= CONTACTS) {
			continue;
		}
		now |= 1u << id;
		fx[id] = pt[2] | (pt[3] << 8);
		fy[id] = pt[4] | (pt[5] << 8);
		if (fx[id] > MAX_X) {
			fx[id] = MAX_X;
		}
		if (fy[id] > MAX_Y) {
			fy[id] = MAX_Y;
		}
	}
	for (i = 0; i < CONTACTS; i++) {
		uint32_t bit = 1u << i;
		if (now & bit) {
			hakios_touch_post((down_mask & bit) ? HAKIOS_TOUCH_MOVE : HAKIOS_TOUCH_DOWN, i, sx(fx[i]), sy(fy[i]));
			posted++;
		} else if (down_mask & bit) {
			hakios_touch_post(HAKIOS_TOUCH_UP, i, sx(fx[i]), sy(fy[i]));
			posted++;
		}
	}
	down_mask = now;
	return 1;
}

static uint32_t poll_us = 8000;

static void
zuma_touch_thread(void *arg __unused, wait_result_t wr __unused)
{
	uint32_t step = power_up(), tick = 0;

	if (step == 0) {
		step = ic_info();
		if (step) {
			step += 20;
		}
	}
	if (step) {
		printf("zuma-touch: the GT9916 did not come up (step %u, %u SPI errors): no touch\n", step, spi_errors);
		thread_terminate(current_thread());
		return;
	}
	printf("zuma-touch: GT9916 up: report at %x, %u bytes a point; polled every %u us\n", data_addr, point_len, poll_us);
	for (;;) {
		int n = 0;
		while (n < 4 && frame()) {
			n++;
		}
		if (++tick % (60 * (1000000 / poll_us)) == 0) {
			printf("zuma-touch: %u frames, %u samples posted, %u SPI errors\n", frames, posted, spi_errors);
		}
		sleep_us(down_mask ? poll_us / 2 : poll_us);
	}
}

void hakios_zuma_touch_init(void);

void
hakios_zuma_touch_init(void)
{
	int32_t enabled = 0;
	thread_t thread;
	const char *name = hakios_board()->name;

	if (name == NULL || strcmp(name, "shiba") != 0) {
		return;
	}
	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || enabled <= 0) {
		return;
	}
	PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	if (poll_us < 1000) {
		poll_us = 1000;
	}
	spi = ml_io_map(SPI_PHYS, 0x1000);
	cmu = ml_io_map(CMU_PHYS, 0x4000);
	sysreg = ml_io_map(SYSREG_PHYS, 0x2000);
	gpp = ml_io_map(GPP_PHYS, 0x1000);
	pmu = ml_io_map(PMU_PHYS, 0x4000);
	mbox = ml_io_map(MBOX_PHYS, 0x1000);
	sram = ml_io_map(SRAM_PHYS, SRAM_SIZE);    /* device memory: the mailbox protocol needs its order */
	if (!spi || !cmu || !sysreg || !gpp || !pmu || !mbox || !sram) {
		printf("zuma-touch: could not map its registers\n");
		return;
	}
	if (kernel_thread_start(zuma_touch_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "zuma_touch_thread");
		thread_deallocate(thread);
	}
}

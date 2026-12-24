/*
 * The Google Pixel 8's satellite receiver (board "shiba"): a Broadcom BCM4776 on HSI0's USI3 as SPI (spi-s3c64xx
 * registers), as a byte stream. Only on board "shiba" and with boot-arg gnss=1.
 *
 * /dev/hakios-gnss is Android's /dev/ttyBCM: what is written goes to the chip, what the chip sends is read, and select()
 * works. Broadcom's own programs (lhd loads the chip's RAM, gpsd turns the measurements into positions) are the ones that
 * talk through it (darwin/userland/gnss/). kern.hakios.gnss_nstandby is Android's sysfs file "nstandby": the chip runs at
 * 1. kern.hakios.gnss_chip says how things are.
 *
 * The transport is Google's bcm_gps_spi.c. A frame is a command byte, a 16 bit length and data, full duplex: 0x50 sends
 * (and receives as much as is sent), 0x70 receives; the first byte that comes back says how much the chip can still take.
 * MCU_REQ (gpp4-3) wakes the chip and MCU_RESP (gph3-2) answers; HOST_REQ (gpa5-3) is up while the chip has something to
 * say. That line is polled every gnss_poll_us (2000) microseconds, only while the device is open.
 *
 * Fixed SoC addresses (all inside platform { } io window of zuma's soc.dtsi): SPI USI3 0x111E0000, CMU_HSI0 0x11000000,
 * SYSREG_HSI0 0x11020000, PMU 0x15460000 (HSI0 power domain +0x2A84: the touch screen's driver keeps it on), pinctrl
 * 0x154E0000 (gpa5), 0x10840000 (gpp4 at +0x80), 0x13040000 (gph3). The clock is the crystal, as the touch screen's: a
 * quarter of 24.576 MHz.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/proc.h>
#include <sys/select.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>

#include "kernel.h"
#include "board.h"
#define HAKIOS_MMIO_SYNC
#include "mmio.h"
#include "time.h"
#include "log.h"
#define printf hakios_say

#define SPI_PHYS        0x111E0000ULL
#define CMU_PHYS        0x11000000ULL
#define SYSREG_PHYS     0x11020000ULL
#define PMU_PHYS        0x15460000ULL
#define GPA5_PHYS       0x154E0000ULL
#define GPP4_PHYS       0x10840000ULL
#define GPP4            0x80
#define GPH3_PHYS       0x13040000ULL

#define HOST_REQ        3       /* gpa5 */
#define MCU_REQ         3       /* gpp4 */
#define MCU_RESP        2       /* gph3 */
#define NSTANDBY        3       /* gph3 */

#define FRAME           8192u   /* MAX_SPI_FRAME_LEN */
#define HEAD            3u      /* command or status, length */
#define RING            65536u  /* a power of two */
#define CMD_SEND        0x50
#define CMD_RECEIVE     0x70
#define ROOM_AT_START   6144u   /* HSI_PZC_MAX_RX_BUFFER */

static vm_offset_t spi, cmu, sysreg, pmu, gpa5, gpp4, gph3;
static uint8_t tx[FRAME], rx[FRAME];
static uint8_t in_ring[RING], out_ring[RING];
static uint32_t in_head, in_tail, out_head, out_tail;   /* free-running */
static uint32_t room, poll_us = 2000;
static bool opened, clocked, kicked;
static struct selinfo in_select;
static LCK_GRP_DECLARE(gnss_group, "hakios-gnss");
static LCK_MTX_DECLARE(gnss_lock, &gnss_group);
static uint32_t frames_out, frames_in, bytes_out, bytes_in, spi_errors, hello_failures, hellos, dropped, bad_lengths;

/* ---- pins ---- */
static uint32_t
pin_get(vm_offset_t bank, unsigned pin)
{
	return (rd(bank + 4) >> pin) & 1;
}

static void
pin_put(vm_offset_t bank, unsigned pin, uint32_t level)
{
	wr(bank + 4, (rd(bank + 4) & ~(1u << pin)) | (level << pin));
}

static void
pin_mode(vm_offset_t bank, unsigned pin, uint32_t function, uint32_t pull)
{
	wr(bank + 8, (rd(bank + 8) & ~(0xfu << (4 * pin))) | (pull << (4 * pin)));
	wr(bank, (rd(bank) & ~(0xfu << (4 * pin))) | (function << (4 * pin)));
}

/* ---- SPI: zuma_touch.c's, on USI3, mode 3, any length ---- */
static void
spi_flush(void)
{
	uint32_t v = rd(spi) & ~3u, i;

	wr(spi, v);
	wr(spi + 0x20, 0);
	wr(spi, (v | (1u << 5)) & ~(1u << 6));
	for (i = 0; i < 1000 && ((rd(spi + 0x14) >> 6) & 0x7F); i++) {
		spin_us(1);
	}
	for (i = 0; i < 1000 && ((rd(spi + 0x14) >> 15) & 0x7F); i++) {
		(void)rd(spi + 0x1C);
	}
	wr(spi, rd(spi) & ~(1u << 5));
	wr(spi + 0x8, rd(spi + 0x8) & ~6u);
}

static int
spi_chunk(const uint8_t *t, uint8_t *r, uint32_t n)
{
	uint32_t ch = rd(spi) & ~((1u << 0) | (1u << 1) | (1u << 6)), i, w;

	wr(spi + 0x20, 0);
	wr(spi + 0x20, n | (1u << 16));
	for (i = 0; i < n; i++) {
		wr(spi + 0x18, t[i]);
	}
	wr(spi, ch | 3);
	for (w = 0; w < 5000 && ((rd(spi + 0x14) >> 15) & 0x7F) < n; w++) {
		spin_us(1);
	}
	for (i = 0; i < n; i++) {
		r[i] = (uint8_t)rd(spi + 0x1C);
	}
	spi_flush();
	return w < 5000 ? 0 : -1;
}

static int
spi_xfer(uint32_t len)
{
	int r = 0;

	wr(spi + 0xC, 0);                       /* chip select low */
	spin_us(1);
	for (uint32_t o = 0; o < len && !r; o += 64) {
		r = spi_chunk(tx + o, rx + o, len - o > 64 ? 64 : len - o);
	}
	wr(spi + 0xC, 1);
	spin_us(1);
	if (r) {
		spi_errors++;
	}
	return r;
}

static int
clock_up(void)
{
	if (!(rd(pmu + 0x2A84) & 1)) {
		return -1;                      /* HSI0 is off */
	}
	wr(cmu + 0x1020, (rd(cmu + 0x1020) & ~1u) | 1u);        /* the crystal */
	wr(cmu + 0x1820, rd(cmu + 0x1820) & ~0xFu);
	wr(cmu + 0x20D0, rd(cmu + 0x20D0) | (3u << 20));        /* reset synchronizer, clock */
	wr(cmu + 0x2124, rd(cmu + 0x2124) | (3u << 20));
	wr(cmu + 0x20FC, rd(cmu + 0x20FC) | (3u << 20));        /* (the touch screen's: the bus of all USIs) */
	wr(cmu + 0x2100, rd(cmu + 0x2100) | (3u << 20));
	wr(sysreg + 0x1020, (rd(sysreg + 0x1020) & ~7u) | 2u);  /* USI3 is an SPI */
	wr(spi + 0xC4, 0);
	wr(spi + 0xC8, (rd(spi + 0xC8) & ~4u) | 2u);            /* CLKREQ_ON */
	wr(spi + 0xC, 1); wr(spi + 0x10, 0); wr(spi + 0x8, 0); wr(spi + 0x20, 0);
	wr(spi + 0x24, 0x1E); wr(spi + 0x24, 0); wr(spi + 0x28, 0);
	wr(spi + 0x2C, 1);                                      /* samsung,spi-feedback-delay */
	wr(spi + 0x8, 0x3FFu << 19);
	spi_flush();
	wr(spi, (rd(spi) & ~(1u << 4)) | (1u << 3) | (1u << 2)); /* mode 3 */
	return 0;
}

/* ---- the chip's supplies: LDO 9, 10 and 11 of the second PMIC (S2MPG15, ACPM channel 2, bus 1) ---- */
extern int zacpm_channel(uint32_t chan);
extern int zacpm_xfer(int ch, uint32_t cmd[4], uint32_t wait_us);

static int
supplies_up(void)
{
	static const struct {
		uint8_t reg;                    /* L9S_CTRL.. (s2mpg15-register.h): bit 7 on, bits 5..0 the voltage */
		uint32_t base, step, least, most;       /* microvolts; the limits of Google's zuma-pmic.dtsi */
		const char *name;
	} ldo[3] = {
		{ 0x37, 725000, 12500, 725000, 1300000, "core" },
		{ 0x38, 700000, 25000, 1600000, 1950000, "radio" },
		{ 0x39, 700000, 25000, 1600000, 1950000, "auxiliary" },
	};
	int channel = zacpm_channel(2), result = 0;

	for (unsigned i = 0; i < 3; i++) {
		uint32_t cmd[4] = { (1u << 12) | (1u << 8) | ldo[i].reg, 0, 0, 0 }, value, volts;

		if (channel < 0 || zacpm_xfer(channel, cmd, 100000) != 0 || (cmd[1] >> 24) != 0) {
			printf("zuma-gnss: the %s supply cannot be read\n", ldo[i].name);
			return -1;
		}
		value = (cmd[1] >> 8) & 0xff;
		volts = ldo[i].base + ldo[i].step * (value & 0x3f);
		if (volts < ldo[i].least || volts > ldo[i].most) {
			printf("zuma-gnss: the %s supply is set to %u uV (%#x), not in Google's limits: left alone\n", ldo[i].name, volts, value);
			result = -1;
			continue;
		}
		if ((value & 0x80) == 0) {
			uint32_t on[4] = { (1u << 12) | (1u << 8) | ldo[i].reg, 2u | (0x80u << 8) | (0x80u << 16), 0, 0 };
			int failed = zacpm_xfer(channel, on, 100000) != 0 || (on[1] >> 24) != 0;

			printf("zuma-gnss: the %s supply, %u uV: %s\n", ldo[i].name, volts, failed ? "CANNOT BE SWITCHED ON" : "switched on");
			result = failed ? -1 : result;
			sleep_ms(1);
		} else {
			printf("zuma-gnss: the %s supply, %u uV: on\n", ldo[i].name, volts);
		}
	}
	return result;
}

/* ---- the chip ---- */
static bool
hello(void)
{
	hellos++;
	pin_put(gpp4, MCU_REQ, 1);
	for (int n = 1; !pin_get(gph3, MCU_RESP); n++) {
		if (n > 100) {
			pin_put(gpp4, MCU_REQ, 0);
			hello_failures++;
			return false;
		}
		sleep_us(n < 10 ? 100 : 1000);
		if (n % 20 == 0 && !pin_get(gph3, MCU_RESP)) {
			pin_put(gpp4, MCU_REQ, 0);
			sleep_ms(1);
			pin_put(gpp4, MCU_REQ, 1);
			sleep_ms(1);
		}
	}
	return true;
}

static void
take_status(uint8_t status)
{
	static const uint16_t block[4] = { 32, 256, 2048, 16384 };

	room = (uint32_t)block[(status >> 3) & 3] * (status & 7);
}

static void
received(const uint8_t *data, uint32_t n)
{
	lck_mtx_lock(&gnss_lock);
	for (uint32_t i = 0; i < n; i++) {
		if (in_head - in_tail == RING) {
			dropped += n - i;
			break;
		}
		in_ring[in_head++ % RING] = data[i];
	}
	bytes_in += n;
	wakeup(&in_ring);
	selwakeup(&in_select);          /* under the lock: selrecord() on another processor must not meet it (waitq_deinit() panics) */
	lck_mtx_unlock(&gnss_lock);
}

static int
receive(void)
{
	uint32_t n, got;

	bzero(tx, HEAD);
	tx[0] = CMD_RECEIVE;
	if (spi_xfer(HEAD)) {
		return -1;
	}
	take_status(rx[0]);
	n = rx[1] | ((uint32_t)rx[2] << 8);
	if (n == 0) {
		return 0;
	}
	if (n > FRAME - HEAD) {
		if (n == 0xffff) {
			bad_lengths++;
			return -1;
		}
		n = FRAME - HEAD;
	}
	bzero(tx, n + HEAD);
	tx[0] = CMD_RECEIVE;
	if (spi_xfer(n + HEAD)) {
		return -1;
	}
	take_status(rx[0]);
	got = rx[1] | ((uint32_t)rx[2] << 8);
	received(rx + HEAD, got < n ? got : n);
	frames_in++;
	return 0;
}

static int
send(void)
{
	uint32_t n, got;

	lck_mtx_lock(&gnss_lock);
	n = out_head - out_tail;
	n = n > FRAME - HEAD ? FRAME - HEAD : n;
	n = n > room ? room : n;
	for (uint32_t i = 0; i < n; i++) {
		tx[HEAD + i] = out_ring[out_tail++ % RING];
	}
	wakeup(&out_ring);
	lck_mtx_unlock(&gnss_lock);
	if (n == 0) {
		return 0;
	}
	tx[0] = CMD_SEND;
	tx[1] = (uint8_t)n;
	tx[2] = (uint8_t)(n >> 8);
	if (spi_xfer(n + HEAD)) {
		return -1;
	}
	take_status(rx[0]);
	got = rx[1] | ((uint32_t)rx[2] << 8);
	if (got == 0xffff) {
		bad_lengths++;
		got = 0;
	}
	if (got != 0) {
		received(rx + HEAD, got < n ? got : n);
	}
	frames_out++;
	bytes_out += n;
	return 0;
}

static void
gnss_thread(__unused void *arg, __unused wait_result_t wr)
{
	for (;;) {
		struct timespec wait = { 0, (long)poll_us * 1000 };

		lck_mtx_lock(&gnss_lock);
		if (!opened) {
			(void)msleep(&kicked, &gnss_lock, PZERO, "gnss", NULL);
		} else if (!kicked) {
			(void)msleep(&kicked, &gnss_lock, PZERO, "gnss", &wait);
		}
		kicked = false;
		bool work = opened && (out_head != out_tail || pin_get(gpa5, HOST_REQ));
		lck_mtx_unlock(&gnss_lock);
		if (!work) {
			continue;
		}
		if (!hello()) {
			sleep_ms(20);
			continue;
		}
		for (int waits = 0; opened && waits < 500;) {
			bool more = out_head != out_tail;

			if (pin_get(gpa5, HOST_REQ) || (more && room == 0)) {
				if (receive() != 0) {
					break;
				}
			} else if (!more) {
				break;
			}
			if (more && room == 0) {
				sleep_ms(1);            /* the chip's buffer is full */
				waits++;
			} else if (more) {
				if (send() != 0) {
					break;
				}
				waits = 0;
			}
		}
		pin_put(gpp4, MCU_REQ, 0);
	}
}

/* ---- /dev/hakios-gnss ---- */
static int
gnss_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(&gnss_lock);
	if (opened) {
		lck_mtx_unlock(&gnss_lock);
		return EBUSY;
	}
	if (!clocked && (supplies_up() != 0 || clock_up() != 0)) {
		lck_mtx_unlock(&gnss_lock);
		return EIO;
	}
	clocked = true;
	in_head = in_tail = out_head = out_tail = 0;
	room = ROOM_AT_START;
	opened = kicked = true;
	wakeup(&kicked);
	lck_mtx_unlock(&gnss_lock);
	return 0;
}

static int
gnss_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(&gnss_lock);
	opened = false;
	wakeup(&in_ring);
	wakeup(&out_ring);
	lck_mtx_unlock(&gnss_lock);
	return 0;
}

static int
gnss_read(__unused dev_t dev, struct uio *uio, int flags)
{
	uint8_t part[512];
	int error = 0;

	lck_mtx_lock(&gnss_lock);
	while (in_head == in_tail && opened && error == 0) {
		if (flags & FNONBLOCK) {
			error = EAGAIN;
		} else {
			error = msleep(&in_ring, &gnss_lock, PZERO | PCATCH, "gnssrd", NULL);
		}
	}
	while (error == 0 && in_head != in_tail && uio_resid(uio) > 0) {
		uint32_t n = 0;

		while (n < sizeof(part) && (user_ssize_t)n < uio_resid(uio) && in_head != in_tail) {
			part[n++] = in_ring[in_tail++ % RING];
		}
		lck_mtx_unlock(&gnss_lock);
		error = uiomove((caddr_t)part, (int)n, uio);
		lck_mtx_lock(&gnss_lock);
	}
	lck_mtx_unlock(&gnss_lock);
	return error;
}

static int
gnss_write(__unused dev_t dev, struct uio *uio, int flags)
{
	uint8_t part[512];
	int error = 0;

	while (error == 0 && uio_resid(uio) > 0) {
		uint32_t n = uio_resid(uio) > (user_ssize_t)sizeof(part) ? sizeof(part) : (uint32_t)uio_resid(uio);

		lck_mtx_lock(&gnss_lock);
		while (RING - (out_head - out_tail) < n && opened && error == 0) {
			error = (flags & FNONBLOCK) ? EAGAIN : msleep(&out_ring, &gnss_lock, PZERO | PCATCH, "gnsswr", NULL);
		}
		lck_mtx_unlock(&gnss_lock);
		if (error == 0 && !opened) {
			error = EIO;
		}
		if (error == 0 && (error = uiomove((caddr_t)part, (int)n, uio)) == 0) {
			lck_mtx_lock(&gnss_lock);
			for (uint32_t i = 0; i < n; i++) {
				out_ring[out_head++ % RING] = part[i];
			}
			kicked = true;
			wakeup(&kicked);
			lck_mtx_unlock(&gnss_lock);
		}
	}
	return error;
}

static int
gnss_select(__unused dev_t dev, int which, void *wql, struct proc *p)
{
	int ready = 0;

	lck_mtx_lock(&gnss_lock);
	if (which == FREAD) {
		ready = in_head != in_tail || !opened;
		if (!ready) {
			selrecord(p, &in_select, wql);
		}
	} else if (which == FWRITE) {
		ready = 1;
	}
	lck_mtx_unlock(&gnss_lock);
	return ready;
}

static int
gnss_ioctl(__unused dev_t dev, __unused u_long command, __unused caddr_t data, __unused int flag, __unused struct proc *p)
{
	return ENOTTY;
}

static const struct cdevsw gnss_cdevsw = {
	.d_open = gnss_open, .d_close = gnss_close, .d_read = gnss_read, .d_write = gnss_write, .d_ioctl = gnss_ioctl,
	.d_stop = eno_stop, .d_reset = eno_reset, .d_select = gnss_select, .d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/* ---- sysctls ---- */
static int
nstandby_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int value, changed = 0, error;

	if (gph3 == 0) {
		return ENXIO;
	}
	value = (int)pin_get(gph3, NSTANDBY);
	error = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (error == 0 && changed) {
		pin_put(gph3, NSTANDBY, value != 0);
	}
	return error;
}

static int
gnss_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char line[400];

	if (gph3 == 0) {
		return ENXIO;
	}
	snprintf(line, sizeof(line), "open %d nstandby %u host_req %u mcu_req %u mcu_resp %u hello %u failed %u out %u/%u in %u/%u room %u "
	    "errors %u bad %u dropped %u", opened, pin_get(gph3, NSTANDBY), pin_get(gpa5, HOST_REQ), pin_get(gpp4, MCU_REQ),
	    pin_get(gph3, MCU_RESP), hellos, hello_failures, frames_out, bytes_out, frames_in, bytes_in, room, spi_errors,
	    bad_lengths, dropped);
	return sysctl_io_string(req, line, sizeof(line), 0, NULL);
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, gnss_nstandby, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, nstandby_sysctl, "I", "");
SYSCTL_PROC(_kern_hakios, OID_AUTO, gnss_chip, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, gnss_sysctl, "A", "");

void hakios_zuma_gnss_init(void);
extern bool hakios_gnss_external;       /* mpss.c: kern.hakios.gnss is fed by a daemon */

void
hakios_zuma_gnss_init(void)
{
	int32_t enabled = 0;
	thread_t thread;
	int major;

	if (!PE_parse_boot_argn("gnss", &enabled, sizeof(enabled)) || enabled <= 0) {
		return;
	}
	PE_parse_boot_argn("gnss_poll_us", &poll_us, sizeof(poll_us));
	poll_us = poll_us < 500 ? 500 : poll_us > 100000 ? 100000 : poll_us;
	spi = ml_io_map(SPI_PHYS, 0x1000);
	cmu = ml_io_map(CMU_PHYS, 0x4000);
	sysreg = ml_io_map(SYSREG_PHYS, 0x2000);
	pmu = ml_io_map(PMU_PHYS, 0x4000);
	gpa5 = ml_io_map(GPA5_PHYS, 0x1000);
	gpp4 = ml_io_map(GPP4_PHYS, 0x1000);
	gph3 = ml_io_map(GPH3_PHYS, 0x1000);
	if (!spi || !cmu || !sysreg || !pmu || !gpa5 || !gpp4 || !gph3) {
		printf("zuma-gnss: could not map its registers\n");
		gph3 = 0;
		return;
	}
	gpp4 += GPP4;
	pin_put(gpp4, MCU_REQ, 0);
	pin_mode(gpp4, MCU_REQ, 1, 0);
	pin_put(gph3, NSTANDBY, 0);             /* asleep until asked for */
	pin_mode(gph3, NSTANDBY, 1, 0);
	pin_mode(gph3, MCU_RESP, 0, 1);
	pin_mode(gpa5, HOST_REQ, 0, 0);
	if ((major = cdevsw_add(-1, &gnss_cdevsw)) < 0 ||
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600, "hakios-gnss") == NULL) {
		printf("zuma-gnss: no /dev/hakios-gnss\n");
		return;
	}
	if (kernel_thread_start(gnss_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "zuma_gnss_thread");
		thread_deallocate(thread);
	}
	hakios_gnss_external = true;
	printf("zuma-gnss: BCM4776 on USI3: /dev/hakios-gnss\n");
}

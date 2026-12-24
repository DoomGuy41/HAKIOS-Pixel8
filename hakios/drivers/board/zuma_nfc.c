/*
 * The Google Pixel 8's NFC controller (board "shiba"): an ST54L at address 8 of PERIC1's hsi2c 0, the vibration motor's bus
 * (zuma_haptic.c, whose transfers this uses). Only on board "shiba" and with boot-arg nfc=1.
 *
 * /dev/hakios-nfc carries NCI packets, the NFC Forum's protocol: a write() is one packet, a read() gives one (258 bytes at
 * most), select() works. Opening it switches the clock to the chip on and resets it, as Google's st21nfc.c does; the chip then
 * says CORE_RESET_NTF by itself. What the packets say is libhakios-nfc.dylib's affair (components/nfc/), which plays the driver
 * library of Apple's nfcd. The chip's firmware is the one Android left; nothing here can write it.
 *
 * The chip raises gpa7-6 while it has something to say: external interrupt 32 + 42, level high, masked from its arrival until
 * the thread has emptied the chip. It wants to be read as a head of 3 bytes, then the rest; bytes 0x7e before a head are idle.
 *
 * Addresses: pinctrl 0x154D0000 (gpa7 at +0xC0; its interrupts' trigger, mask and pending words at +0x718, +0x918, +0xA18),
 * 0x12040000 (gph1 at +0x20: pin 6 the reset, active low), PMU 0x15463E84 bit 16 (the clock's pad follows the chip's request),
 * which only BL31 may write.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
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

extern bool hakios_zuma_i2c0_transfer(uint8_t addr, bool read, uint8_t *buf, unsigned len);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);

#define ST54L           0x08
#define ALIVE_PHYS      0x154D0000ULL
#define GPA7            0xC0
#define EINT_CON        0x718
#define EINT_MASK       0x918
#define EINT_PEND       0xA18
#define IRQ             6
#define INTID           (32 + 42)
#define GPIO_HSI1_PHYS  0x12040000ULL
#define GPH1            0x20
#define RESET           6
#define PMU_CLOCK_PAD   0x15463E84ULL
#define PAD_FOLLOWS     (1u << 16)
#define SMC_PRIV_REG    0x82000504UL
#define PRIV_REG_RMW    2

#define PACKET          258u    /* a head of 3 bytes and 255 */
#define PACKETS         64u     /* a power of two */
#define IDLE            0x7e

static vm_offset_t alive, hsi1, pmu;
static struct { uint16_t length; uint8_t data[PACKET]; } ring[PACKETS];
static uint32_t head, tail;                     /* free-running */
static bool opened;
static struct selinfo in_select;
static LCK_GRP_DECLARE(nfc_group, "hakios-nfc");
static LCK_MTX_DECLARE(nfc_lock, &nfc_group);
static uint32_t packets_in, packets_out, idle_reads, read_errors, write_errors, dropped, interrupts;

static uint64_t
smc4(uint64_t f, uint64_t a, uint64_t b, uint64_t c, uint64_t d)
{
	register uint64_t x0 __asm__("x0") = f;
	register uint64_t x1 __asm__("x1") = a;
	register uint64_t x2 __asm__("x2") = b;
	register uint64_t x3 __asm__("x3") = c;
	register uint64_t x4 __asm__("x4") = d;

	__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4) : :
	    "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return x0;
}

static bool
chip_speaks(void)
{
	return (rd(alive + GPA7 + 4) >> IRQ) & 1;
}

static void
reset_line(uint32_t level)
{
	wr(hsi1 + GPH1 + 4, (rd(hsi1 + GPH1 + 4) & ~(1u << RESET)) | (level << RESET));
}

static void
clock_pad(bool on)
{
	uint64_t r = smc4(SMC_PRIV_REG, PMU_CLOCK_PAD, PRIV_REG_RMW, PAD_FOLLOWS, on ? PAD_FOLLOWS : 0);

	if (r != 0) {
		printf("zuma-nfc: the clock's pad: BL31 says %#llx\n", r);
	}
}

static void
interrupt(__unused void *context, __unused uint32_t intid)
{
	wr(alive + EINT_MASK, rd(alive + EINT_MASK) | (1u << IRQ));
	interrupts++;
	thread_wakeup(&interrupts);
}

static bool
chip_read(uint8_t *data, uint32_t n)
{
	static const uint8_t wait_ms[3] = { 2, 3, 5 };

	for (int i = 0; i < 3; i++) {
		if (hakios_zuma_i2c0_transfer(ST54L, true, data, n)) {
			return true;
		}
		sleep_ms(wait_ms[i]);
	}
	read_errors++;
	return false;
}

/* one packet out of the chip */
static void
receive(void)
{
	static uint8_t b[PACKET + 3];
	uint32_t idle = 0;

	if (!chip_read(b, 3)) {
		sleep_ms(10);
		return;
	}
	while (idle < 3 && b[idle] == IDLE) {
		idle++;
	}
	if (idle == 3) {
		idle_reads++;
		sleep_ms(1);
		return;
	}
	if (idle != 0) {
		memmove(b, b + idle, 3 - idle);
		if (!chip_read(b + 3 - idle, idle)) {
			return;
		}
	}
	if (b[2] != 0 && !chip_read(b + 3, b[2])) {
		return;
	}
	lck_mtx_lock(&nfc_lock);
	if (!opened) {
		/* nobody left to read it */
	} else if (head - tail == PACKETS) {
		dropped++;
	} else {
		ring[head % PACKETS].length = (uint16_t)(3 + b[2]);
		memcpy(ring[head % PACKETS].data, b, 3u + b[2]);
		head++;
		packets_in++;
		wakeup(&ring);
		selwakeup(&in_select);          /* (under the lock: see zuma_gnss.c) */
	}
	lck_mtx_unlock(&nfc_lock);
}

static void
nfc_thread(__unused void *arg, __unused wait_result_t wr_)
{
	for (;;) {
		if (opened && chip_speaks()) {
			receive();
			continue;
		}
		assert_wait(&interrupts, THREAD_UNINT);
		wr(alive + EINT_PEND, 1u << IRQ);
		if (opened) {
			wr(alive + EINT_MASK, rd(alive + EINT_MASK) & ~(1u << IRQ));
		}
		thread_block(THREAD_CONTINUE_NULL);
	}
}

/* ---- /dev/hakios-nfc ---- */
static int
nfc_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(&nfc_lock);
	if (opened) {
		lck_mtx_unlock(&nfc_lock);
		return EBUSY;
	}
	head = tail = 0;
	opened = true;
	lck_mtx_unlock(&nfc_lock);
	clock_pad(true);
	for (int i = 0; i < 2; i++) {           /* twice: out of its quick boot mode */
		reset_line(0);
		sleep_ms(20);
		reset_line(1);
		sleep_ms(i == 0 ? 10 : 1);
	}
	thread_wakeup(&interrupts);
	return 0;
}

static int
nfc_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(&nfc_lock);
	opened = false;
	wakeup(&ring);
	lck_mtx_unlock(&nfc_lock);
	wr(alive + EINT_MASK, rd(alive + EINT_MASK) | (1u << IRQ));
	clock_pad(false);
	return 0;
}

static int
nfc_read(__unused dev_t dev, struct uio *uio, int flags)
{
	uint8_t packet[PACKET];
	uint32_t length = 0;
	int error = 0;

	lck_mtx_lock(&nfc_lock);
	while (head == tail && opened && error == 0) {
		error = (flags & FNONBLOCK) ? EAGAIN : msleep(&ring, &nfc_lock, PZERO | PCATCH, "nfcrd", NULL);
	}
	if (error == 0 && head != tail) {
		length = ring[tail % PACKETS].length;
		if (uio_resid(uio) < (user_ssize_t)length) {
			error = EMSGSIZE;
		} else {
			memcpy(packet, ring[tail % PACKETS].data, length);
			tail++;
		}
	}
	lck_mtx_unlock(&nfc_lock);
	return error != 0 || length == 0 ? error : uiomove((caddr_t)packet, (int)length, uio);
}

static int
nfc_write(__unused dev_t dev, struct uio *uio, __unused int flags)
{
	uint8_t packet[PACKET];
	uint32_t length = (uint32_t)uio_resid(uio);
	int error;

	if (uio_resid(uio) < 3 || uio_resid(uio) > (user_ssize_t)PACKET) {
		return EINVAL;
	}
	if ((error = uiomove((caddr_t)packet, (int)length, uio)) != 0) {
		return error;
	}
	if (length != 3u + packet[2] || packet[0] == IDLE) {
		return EINVAL;
	}
	for (int i = 0; i < 25; i++) {          /* (asleep, it misses the first) */
		if (hakios_zuma_i2c0_transfer(ST54L, false, packet, length)) {
			packets_out++;
			return 0;
		}
		sleep_ms(4);
	}
	write_errors++;
	return EIO;
}

static int
nfc_select(__unused dev_t dev, int which, void *wql, struct proc *p)
{
	int ready = 1;

	if (which == FREAD) {
		lck_mtx_lock(&nfc_lock);
		ready = head != tail || !opened;
		if (!ready) {
			selrecord(p, &in_select, wql);
		}
		lck_mtx_unlock(&nfc_lock);
	}
	return ready;
}

static int
nfc_ioctl(__unused dev_t dev, __unused u_long command, __unused caddr_t data, __unused int flag, __unused struct proc *p)
{
	return ENOTTY;
}

static const struct cdevsw nfc_cdevsw = {
	.d_open = nfc_open, .d_close = nfc_close, .d_read = nfc_read, .d_write = nfc_write, .d_ioctl = nfc_ioctl,
	.d_stop = eno_stop, .d_reset = eno_reset, .d_select = nfc_select, .d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static int
nfc_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char line[400];

	if (hsi1 == 0) {
		return ENXIO;
	}
	snprintf(line, sizeof(line), "open %d speaks %d in %u out %u interrupts %u idle %u read errors %u write errors %u dropped %u; "
	    "gpa7 %#x %#x %#x int %#x %#x %#x gph1 %#x %#x %#x pad %#x",
	    opened, chip_speaks(), packets_in, packets_out, interrupts, idle_reads, read_errors, write_errors, dropped,
	    rd(alive + GPA7), rd(alive + GPA7 + 4), rd(alive + GPA7 + 8), rd(alive + EINT_CON), rd(alive + EINT_MASK), rd(alive + EINT_PEND),
	    rd(hsi1 + GPH1), rd(hsi1 + GPH1 + 4), rd(hsi1 + GPH1 + 8), rd(pmu + 0xE84));
	return sysctl_io_string(req, line, sizeof(line), 0, NULL);
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, nfc_chip, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, nfc_sysctl, "A", "");

void hakios_zuma_nfc_init(void);

void
hakios_zuma_nfc_init(void)
{
	int32_t enabled = 0;
	thread_t thread;
	int major;

	if (!PE_parse_boot_argn("nfc", &enabled, sizeof(enabled)) || enabled <= 0) {
		return;
	}
	alive = ml_io_map(ALIVE_PHYS, 0x1000);
	hsi1 = ml_io_map(GPIO_HSI1_PHYS, 0x1000);
	pmu = ml_io_map(PMU_CLOCK_PAD & ~0xfffULL, 0x1000);
	if (!alive || !hsi1 || !pmu) {
		printf("zuma-nfc: could not map its registers\n");
		hsi1 = 0;
		return;
	}
	reset_line(1);
	wr(hsi1 + GPH1 + 8, rd(hsi1 + GPH1 + 8) & ~(0xfu << (4 * RESET)));
	wr(hsi1 + GPH1, (rd(hsi1 + GPH1) & ~(0xfu << (4 * RESET))) | (1u << (4 * RESET)));
	wr(alive + EINT_MASK, rd(alive + EINT_MASK) | (1u << IRQ));
	wr(alive + EINT_CON, (rd(alive + EINT_CON) & ~(7u << (4 * IRQ))) | (1u << (4 * IRQ)));  /* level, high */
	wr(alive + GPA7 + 8, rd(alive + GPA7 + 8) & ~(0xfu << (4 * IRQ)));
	wr(alive + GPA7, rd(alive + GPA7) | (0xfu << (4 * IRQ)));                               /* an external interrupt */
	wr(alive + EINT_PEND, 1u << IRQ);
	if (gic_v3_spi_attach(INTID, false, interrupt, NULL) != KERN_SUCCESS) {
		printf("zuma-nfc: interrupt %u is taken\n", INTID);
		return;
	}
	if ((major = cdevsw_add(-1, &nfc_cdevsw)) < 0 ||
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, 501 /* mobile: nfcd */, GID_WHEEL, 0600, "hakios-nfc") == NULL) {
		printf("zuma-nfc: no /dev/hakios-nfc\n");
		return;
	}
	if (kernel_thread_start(nfc_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "zuma_nfc_thread");
		thread_deallocate(thread);
	}
	printf("zuma-nfc: ST54L: /dev/hakios-nfc\n");
}

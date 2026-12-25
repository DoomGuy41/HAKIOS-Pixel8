/*
 * The Pixel 8's modem: a Samsung Exynos Modem 5300 ("S5300") behind zuma's PCIe channel 0 (0x12100000, two lanes), its
 * own chip with its own memory. This file starts it: power, link, and the first part of its program.
 *
 * NOTHING is done at boot. Steps are asked for, one by one, by root:  sysctl kern.hakios.modem_step=N  runs 1 to N of
 * those not done yet (0: the modem off again); kern.hakios.modem says what was found.
 *
 *   1  reads   the pins, the PHY's isolation, the block's power, the SysMMU
 *   2  writes  the pins, the modem off, then on (Google's order and waits)
 *   3  writes  the PCIe PHY (zuma's settings for channel 0)
 *   4  writes  the root complex; link training, one lane at Gen1: what the modem's ROM speaks
 *   5  writes  the modem's configuration space: BAR0 (the doorbell), MSI address, bus master
 *   6  writes  the program's first part (BOOT, from /private/var/hakios/modem/boot.bin) into the shared memory, its
 *              address into the mailbox, the doorbell; then the ROM's progress (boot_stage) is followed
 *   7  writes  the link down, and up again as the modem's own program wants it: two lanes, Gen3
 *   8  writes  the rest of the program over the shared memory's queue (MAIN, VSS, APM, the NV copies, REPLAY); then
 *              what the modem says first is followed
 *   9  writes  the packets' tables, and the answers of the modem's greeting (INIT_START, PHONE_START): it is "online"
 *
 *  10  starts  the service: a thread that takes the link down and up as the modem wants, and /dev/hakios-modem, by which
 *              root's programs exchange frames: channel, 0, configuration (u16, 0 for a frame of its own), then the data
 *
 * Files, all in /private/var/hakios/modem: boot.bin, modem.bin (Google's), nv_normal.bin, nv_protected.bin, replay.bin
 * (copies of this phone's own), handover.bin (which board this is).
 *
 * Never touched: the phone's `efs` partition (IMEI, calibration): the kernel writes no partition but its own.
 *
 * Shared memory (the device tree's reserved-memory; the UEFI keeps all of it out of the RAM iOS gets): 0xea400000 IPC (8 MB) and
 * GNSS (4 MB), 0xe8000000 packets (32 MB), 0xf6200000 the mailbox ("MSI", 4 KB). It is mapped uncached: the
 * modem's accesses are not coherent here (Android's sysreg IOCC setting is not made).
 *
 * The facts are from Google's kernel for this phone (google-modules/radio/samsung/s5300: modem_ctrl_s5100.c, s51xx_pcie.c;
 * soc/gs: pcie-exynos-rc.c, pcie-exynos-zuma-rc-cal.c, pinctrl-gs.c) and the phone's device tree. No code of it is here.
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
#include <sys/kauth.h>
#include <sys/select.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/board/ipa.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

#define ELBI_PA         0x12100000ULL
#define SOC_PA          0x12114000ULL           /* "soc" + 0x4000 */
#define UDBG_PA         0x1213c000ULL           /* "udbg" + 0xc000 */
#define PHY_PA          0x12140000ULL
#define PCS_PA          0x12120000ULL
#define DBI_PA          0x12400000ULL
#define DBI2_PA         0x12500000ULL           /* "dbi" + 0x100000: the BARs' masks */
#define ATU_PA          0x12700000ULL
#define SYSMMU_PA       0x12060000ULL
#define CFG_PA          0x40ffe000ULL
#define MEM_PA          0x40000000ULL           /* 0x40000000 here is 0x14e00000 on the bus */
#define MEM_BUS         0x14e00000ULL
#define DOORBELL_BUS    0x14e60000u             /* pci_db_addr */
#define PMU_PHY         (0x15460000ULL + 0x3ec4)
#define PMU_PA          0x15460000ULL
#define PMU_HSI1_STATUS 0x2b04                  /* (read directly: the SMC refuses this one) */
#define PIN_HSI1_PA     0x12040000ULL
#define PIN_ALIVE_PA    0x154d0000ULL
#define SMC_PMU         0x82000504u

#define IPC_PA          0xea400000ULL
#define IPC_SIZE        0x800000u
#define MBOX_PA         0xf6200000ULL
#define PKT_PA          0xe8000000ULL           /* the modem has it at 0x20000000 */
#define PKT_SIZE        0x2000000u
#define PKT_TABLES      0x100000u               /* what is before the buffers */
#define PKT_UL          0x1c00000u
#define PKT_CP          0x20000000u
#define IMAGE_OFF       0x10000u                /* legacy_raw_buffer_offset (0x3000) rounded up to 64 KB */
#define IMAGE_MAX       0x100000u
/* the mailbox */
#define MB_MSI_DATA     0x00
#define MB_MSI_CHECK    0x04
#define MB_ERR          0x08
#define MB_STAGE        0x10
#define MB_IMG_LO       0x14
#define MB_IMG_HI       0x18
#define MB_IMG_SIZE     0x1c
#define STAGE_DONE      0x3fffu
#define DB_INT(n)       ((n) | 0x10000u)
/* the shared memory's control words */
#define SH_MAGIC        0x00
#define SH_ACCESS       0x04
#define SH_FMT_PTRS     0x08                    /* in and out for us to the modem, then the modem to us */
#define SH_RAW_PTRS     0x18
#define SH_SRINFO       0x64
#define SH_CAPS         0x70
#define SH_INDICATOR    0x90
#define SH_AP2CP_MSG    0x800
#define SH_CP2AP_MSG    0x804
#define SH_AP2CP_STATUS 0x808
#define SH_CP2AP_STATUS 0x80c
#define SH_HANDOVER     0x82c
#define MAGIC_IPC       0xaau
#define MAGIC_BOOT      0xbdbdu
#define RAW_TX          0x3000u
#define RAW_TX_SIZE     0x1fd000u
#define RAW_RX          0x200000u
#define RAW_RX_SIZE     0x200000u
#define CH_BOOT         0xf1
#define LINK_HDR        12u
#define CHUNK           0xc000u
#define DIR             "/private/var/hakios/modem/"

struct pin { uint8_t alive, bank, n; };
static const struct pin
	P_PERST = { 0, 0x00, 0 }, P_CLKREQ = { 0, 0x00, 1 }, P_WAKEUP = { 0, 0x00, 2 }, P_DUMP = { 0, 0x00, 3 },
	P_AP_ACTIVE = { 0, 0x20, 0 }, P_CP_WRST = { 0, 0x20, 1 }, P_PWR = { 0, 0x20, 2 }, P_NRESET = { 0, 0x20, 7 },
	P_IN_WRST = { 1, 0x00, 1 }, P_PM_WRST = { 1, 0x00, 2 },
	P_IN_PS_HOLD = { 1, 0xa0, 4 }, P_IN_WAKEUP = { 1, 0xa0, 5 }, P_IN_ACTIVE = { 1, 0xc0, 0 };

static volatile uint8_t *elbi, *soc, *udbg, *phy, *pcs, *dbi, *dbi2, *atu, *cfg, *mem, *pins[2], *mbox, *ipc, *sysmmu, *pmu, *pkt, *pkt_ul;
static LCK_GRP_DECLARE(modem_group, "hakios-modem");
static LCK_MTX_DECLARE(modem_lock, &modem_group);
static unsigned done;                           /* the last step that worked */
static char found[4096];
static size_t found_n;
static int try_bits;                            /* 1: the link may rest (L1); 2: a long look at the start; 64: then ask why it stopped */
static bool quiet;                              /* (the service: the link comes and goes all the time) */

static void say(const char *format, ...) __printflike(1, 2);
static void
say(const char *format, ...)
{
	char line[256];
	va_list ap;

	if (quiet) {
		return;
	}
	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	printf("zmodem: %s\n", line);
	found_n += scnprintf(found + found_n, sizeof(found) - found_n, "%s\n", line);
}

static inline uint32_t
rd(volatile uint8_t *base, uint32_t off)
{
	return *(volatile uint32_t *)(base + off);
}

static inline void
wr(volatile uint8_t *base, uint32_t off, uint32_t value)
{
	*(volatile uint32_t *)(base + off) = value;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline void
change(volatile uint8_t *base, uint32_t off, uint32_t clear, uint32_t set)
{
	wr(base, off, (rd(base, off) & ~clear) | set);
}

static uint64_t
pmu_smc(uint64_t address, uint64_t op, uint64_t mask, uint64_t value)
{
	register uint64_t x0 __asm__("x0") = SMC_PMU, x1 __asm__("x1") = address, x2 __asm__("x2") = op, x3 __asm__("x3") = mask;
	register uint64_t x4 __asm__("x4") = value;

	__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4) : :
	    "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return x0;
}
#define pmu_read(a)             ((uint32_t)pmu_smc((a), 0, 0, 0))
#define pmu_rmw(a, mask, v)     ((void)pmu_smc((a), 2, (mask), (v)))

static void
rest(uint32_t ms)
{
	assert_wait_timeout((event_t)&done, THREAD_UNINT, ms, NSEC_PER_MSEC);
	thread_block(THREAD_CONTINUE_NULL);
}

static void
pin_out(struct pin p, int level, uint32_t ms)
{
	volatile uint8_t *b = pins[p.alive] + p.bank;

	change(b, 0x4, 1u << p.n, level ? 1u << p.n : 0);       /* the level first */
	change(b, 0x8, 0xfu << (4 * p.n), 0);                   /* no pull */
	change(b, 0x0, 0xfu << (4 * p.n), 1u << (4 * p.n));
	if (ms) {
		rest(ms);
	}
}

static void
pin_in(struct pin p, uint32_t pull)
{
	volatile uint8_t *b = pins[p.alive] + p.bank;

	change(b, 0x8, 0xfu << (4 * p.n), pull << (4 * p.n));
	change(b, 0x0, 0xfu << (4 * p.n), 0);
}

static int
pin_get(struct pin p)
{
	return (rd(pins[p.alive] + p.bank, 0x4) >> p.n) & 1;
}

static void
pins_say(const char *when)
{
	say("%s: from the modem: ps_hold %d wakeup %d active %d wrst %d; to it: pwr %d nreset %d cp_wrst %d pm_wrst %d ap_active %d wakeup %d perst %d",
	    when, pin_get(P_IN_PS_HOLD), pin_get(P_IN_WAKEUP), pin_get(P_IN_ACTIVE), pin_get(P_IN_WRST), pin_get(P_PWR), pin_get(P_NRESET),
	    pin_get(P_CP_WRST), pin_get(P_PM_WRST), pin_get(P_AP_ACTIVE), pin_get(P_WAKEUP), pin_get(P_PERST));
}

static bool
look(void)
{
#define MAP(v, pa, size)        if ((v) == NULL) { (v) = (volatile uint8_t *)ml_io_map((pa), (size)); }
	uint32_t pd;

	MAP(pmu, PMU_PA, 0x4000);
	pd = rd(pmu, PMU_HSI1_STATUS);
	MAP(pins[1], PIN_ALIVE_PA, 0x1000);
	if ((pd & 1) == 0) {
		say("HSI1 is off (0x%x): nothing done", pd);
		return false;
	}
	MAP(pins[0], PIN_HSI1_PA, 0x1000);
	MAP(elbi, ELBI_PA, 0x2000);
	MAP(soc, SOC_PA, 0x1000);
	MAP(udbg, UDBG_PA, 0x1000);
	MAP(phy, PHY_PA, 0x3000);
	MAP(pcs, PCS_PA, 0x1000);
	MAP(dbi, DBI_PA, 0x1000);
	MAP(dbi2, DBI2_PA, 0x1000);
	MAP(atu, ATU_PA, 0x1000);
	MAP(cfg, CFG_PA, 0x2000);
	MAP(mem, MEM_PA, 0x100000);
	MAP(mbox, MBOX_PA, 0x1000);
	MAP(ipc, IPC_PA, IPC_SIZE);
	MAP(sysmmu, SYSMMU_PA, 0x1000);
	MAP(pkt, PKT_PA, PKT_SIZE);
	pkt_ul = pkt != NULL ? pkt + PKT_UL : NULL;
	pins_say("as found");
	say("HSI1 0x%x, PHY isolation 0x%x, pin functions gph0 %04x gph1 %08x", pd, pmu_read(PMU_PHY), rd(pins[0], 0) & 0xffff, rd(pins[0], 0x20));
	return true;
}

static void
modem_off(void)
{
	pin_out(P_WAKEUP, 1, 10);
	pin_out(P_WAKEUP, 0, 0);
	pin_out(P_NRESET, 0, 0);
	pin_out(P_CP_WRST, 0, 0);
	pin_out(P_PWR, 0, 30);
	pin_out(P_PM_WRST, 0, 50);
}

static bool
power(void)
{
	wr(mbox, MB_STAGE, 0);
	wr(mbox, MB_ERR, 0);
	pin_out(P_PERST, 0, 0);
	pin_in(P_IN_PS_HOLD, 0);
	pin_in(P_IN_WAKEUP, 1);
	pin_in(P_IN_ACTIVE, 0);
	pin_in(P_IN_WRST, 0);
	pin_out(P_AP_ACTIVE, 1, 0);
	pin_out(P_DUMP, 0, 0);
	modem_off();
	pins_say("off");
	pin_out(P_PM_WRST, 1, 10);
	pin_out(P_PWR, 1, 10);
	pin_out(P_NRESET, 1, 10);
	pin_out(P_CP_WRST, 1, 0);
	rest(200);
	pins_say("on");
	return true;
}

static bool
wait_bit(volatile uint8_t *base, uint32_t off, unsigned bit)
{
	for (unsigned i = 0; i < 1000; i++) {
		if (rd(base, off) & (1u << bit)) {
			return true;
		}
		delay(100);
	}
	return false;
}

static void
phy_down_up(void)
{
	static const struct { uint16_t off; uint8_t down; } r[] = {
		{ 0x1044, 0x2a }, { 0x1048, 0xaa }, { 0x104c, 0xa8 }, { 0x1050, 0x80 }, { 0x185c, 0x0a },
		{ 0x2044, 0x2a }, { 0x2048, 0xaa }, { 0x204c, 0xa8 }, { 0x2050, 0x80 }, { 0x285c, 0x0a },
	};

	change(phy, 0x204, 0x3u << 2, 0);
	wr(pcs, 0x150, 0x300d9);                /* PLL off, bias on */
	delay(5);
	for (unsigned i = 0; i < sizeof(r) / sizeof(r[0]); i++) {
		wr(phy, r[i].off, r[i].down);
	}
	delay(1);
	wr(phy, 0x208, 0xff);
	wr(phy, 0x228, 0xff);
	delay(1);
	wr(phy, 0x580, 0x0a);
	wr(phy, 0x928, 0xaa);
	wr(phy, 0x00c, 0x0a);
	change(phy, 0x600, 0, 0x2u << 4);       /* the PLL's lock signal forced off */
	wr(pcs, 0x150, 0x300de);                /* bias off too */
	delay(100);
	if ((rd(phy, 0x260) & 4) == 0) {
		change(udbg, 0x700, 0, 1u << 1);        /* the external PLL off */
	}
	delay(10);

	wr(soc, 0x0, 0x15);
	change(udbg, 0x700, 1u << 1, 0);
	delay(100);
	change(phy, 0x600, 0x3u << 4, 0);
	wr(phy, 0x00c, 0x00);
	wr(phy, 0x928, 0x55);
	wr(phy, 0x580, 0x02);
	wr(phy, 0x208, 0x00);
	wr(phy, 0x228, 0x00);
	for (unsigned i = 0; i < sizeof(r) / sizeof(r[0]); i++) {
		wr(phy, r[i].off, 0);
	}
	delay(10);
}

static const struct { uint16_t off; uint8_t v; } phy_common[] = {
	{ 0x0000, 0x88 }, { 0x001c, 0x66 }, { 0x01f4, 0x00 }, { 0x0510, 0x81 }, { 0x0514, 0x59 }, { 0x051c, 0x11 }, { 0x062c, 0x0e },
	{ 0x0644, 0x22 }, { 0x0688, 0x03 }, { 0x06d4, 0x28 }, { 0x0788, 0x64 }, { 0x078c, 0x64 }, { 0x0790, 0x50 }, { 0x0794, 0x50 },
	{ 0x0944, 0x05 }, { 0x0948, 0x05 }, { 0x094c, 0x05 }, { 0x0950, 0x05 }, { 0x0590, 0x02 }, { 0x07f8, 0xb0 }, { 0x0730, 0x08 },
	{ 0x0344, 0xc0 }, { 0x0040, 0x04 }, { 0x0204, 0x03 }, { 0x02d4, 0x1f }, { 0x0358, 0x10 }, { 0x0018, 0x01 }, { 0x0514, 0x5b },
	{ 0x0608, 0x0c }, { 0x060c, 0x0f }, { 0x0610, 0x0f }, { 0x0614, 0x0f }, { 0x0618, 0x0f }, { 0x0510, 0x80 }, { 0x0688, 0x03 },
	{ 0x0644, 0x23 }, { 0x0624, 0x11 }, { 0x0630, 0x0f }, { 0x06d0, 0x53 },
};
static const struct { uint16_t off; uint8_t v; } phy_lane[] = {         /* and 0x1000 on: the second lane */
	{ 0x1140, 0x04 }, { 0x1144, 0x04 }, { 0x1148, 0x04 }, { 0x114c, 0x02 }, { 0x1150, 0x00 }, { 0x1154, 0x00 }, { 0x1158, 0x00 },
	{ 0x115c, 0x00 }, { 0x12cc, 0x1c }, { 0x12dc, 0x6c }, { 0x130c, 0x29 }, { 0x13b4, 0x2f }, { 0x1a64, 0x05 }, { 0x1a68, 0x05 },
	{ 0x1a84, 0x05 }, { 0x1a88, 0x05 }, { 0x1a98, 0x00 }, { 0x1a9c, 0x00 }, { 0x1aa8, 0x07 }, { 0x1ab8, 0x00 }, { 0x1abc, 0x00 },
	{ 0x1af8, 0x90 }, { 0x1b34, 0x03 }, { 0x1bb0, 0x03 }, { 0x1bb4, 0x03 }, { 0x1bc0, 0x06 }, { 0x1bc4, 0x06 }, { 0x1be8, 0x01 },
	{ 0x1bf8, 0x04 }, { 0x1c98, 0x00 }, { 0x1ca4, 0x81 },
};

static bool
phy_config(bool tell)
{
	bool ext, pll, cdr, oc;

	wr(phy, 0x32c, 0x3);
	change(udbg, 0x710, 1u << 1, 0);
	change(udbg, 0x700, 1u << 1, 0);
	ext = wait_bit(udbg, 0x704, 3);
	change(soc, 0x4, 1u << 2, 0x3u << 4);   /* the PHY's clock: the external PLL */
	wr(elbi, 0x080, 0x4);                   /* root port */
	wr(elbi, 0x3a4, 0xf);
	wr(elbi, 0x3a4, 0xd);
	delay(10);
	wr(elbi, 0x3a4, 0xf);
	delay(10);
	wr(elbi, 0x1404, 1); wr(elbi, 0x1408, 1); wr(elbi, 0x1400, 1);
	wr(elbi, 0x1404, 0); wr(elbi, 0x1408, 0); wr(elbi, 0x1400, 0);
	wr(elbi, 0x3d8, 1);
	for (unsigned i = 0; i < sizeof(phy_common) / sizeof(phy_common[0]); i++) {
		wr(phy, phy_common[i].off, phy_common[i].v);
	}
	for (unsigned lane = 0; lane < 2; lane++) {
		for (unsigned i = 0; i < sizeof(phy_lane) / sizeof(phy_lane[0]); i++) {
			wr(phy, phy_lane[i].off + 0x1000 * lane, phy_lane[i].v);
		}
	}
	wr(pcs, 0x190, 0x100b0604);
	wr(pcs, 0x154, 0x000700d5);
	wr(pcs, 0x100, 0x16400000);
	wr(pcs, 0x104, 0x08600000);
	wr(pcs, 0x114, 0x18500000);
	wr(pcs, 0x124, 0x60700000);
	wr(pcs, 0x174, 0x7);
	wr(pcs, 0x178, 0x100);
	wr(pcs, 0x17c, 0x10);
	wr(elbi, 0x1404, 1);
	delay(10);
	wr(elbi, 0x1408, 1);
	wr(elbi, 0x1400, 1);
	pll = wait_bit(phy, 0x0a80, 0);
	cdr = wait_bit(phy, 0x15c0, 4);
	oc = wait_bit(phy, 0x140c, 7);
	change(udbg, 0x710, 0, 0x3u << 8);
	wr(phy, 0x32c, 0);
	wr(elbi, 0x1078, 1);
	if (tell || !pll) {
		say("PHY: external PLL %s, PLL %s, CDR %s, calibration %s", ext ? "locked" : "NOT locked", pll ? "locked" : "NOT locked",
		    cdr ? "locked" : "not locked", oc ? "done" : "not done");
	}
	return pll;
}

static bool
phy_start(void)
{
	pin_out(P_PERST, 0, 0);
	change(pins[0] + P_CLKREQ.bank, 0x8, 0xfu << 4, 0x3u << 4);     /* CLKREQ#: its function, pulled up */
	change(pins[0] + P_CLKREQ.bank, 0x0, 0xfu << 4, 0x2u << 4);
	pmu_rmw(PMU_PHY, 1, 1);
	phy_down_up();
	return phy_config(true);
}

static void
root_complex(uint32_t speed, uint32_t lanes)
{
	uint32_t v;

	wr(dbi, 0x8bc, 1);                      /* read-only registers writable */
	v = rd(dbi, 0x710);
	v = (v & ~((1u << 7) | (0x3fu << 16))) | (1u << 5) | ((lanes == 2 ? 0x3u : 0x1u) << 16);
	wr(dbi, 0x710, v);
	change(dbi, 0x80c, 0x1fu << 8, lanes << 8);
	change(dbi, 0x3c, 0xff00u, 0x100u);
	change(dbi, 0x18, 0xffffffu, 0xff0100u);
	change(dbi, 0x04, 0xffffu, 0x107u);
	change(dbi, 0x08, 0xffff0000u, 0x0604u << 16);
	change(dbi, 0x80c, 0, 1u << 17);
	wr(dbi2, 0x10, 0);                      /* the root port's own BARs off (a Samsung modem) */
	wr(dbi2, 0x30, 0);
	wr(dbi, 0x00, 0xecec144du);             /* Samsung, channel 0 */
	change(dbi, 0x7c, (0x7u << 15) | 0xfu, (0x7u << 15) | 3);
	wr(dbi, 0xb40, 0x1a);
	wr(dbi, 0xb44, 0xea);
	wr(dbi, 0x44, 0);
	change(dbi, 0xa0, 0xfu, speed);
	change(dbi, 0x98, 0xfu, 5);
}

static bool
link_train(uint32_t speed, uint32_t lanes)
{
	for (unsigned attempt = 1; attempt <= 10; attempt++) {
		uint32_t state = 0, v, count;

		if (attempt > 1 && !phy_config(false)) {
			return false;
		}
		pmu_rmw(PMU_PHY, 0x400, 0x400);
		change(udbg, 0x800, 0x3u << 5, 0);
		wr(phy, 0x32c, 0);
		wr(dbi, 0x890, 0x12000);
		pin_out(P_PERST, 1, 19);                /* perst-delay-us 18000 */
		change(elbi, 0x3bc, 0, 0x11);
		wr(elbi, 0x3a0, 2);
		wr(elbi, 0x074, 1);
		change(elbi, 0x3a8, 0xfffu, 0);
		wr(elbi, 0x474, 1);
		wr(elbi, 0x1078, 1);
		root_complex(speed, lanes);
		change(elbi, 0xc00, 1u << 2, 0);
		wr(elbi, 0xc04, 0xffffffffu);
		wr(elbi, 0xc08, 0xffffffffu);
		change(elbi, 0xc00, 0, 0x3);
		wr(elbi, 0x054, 1);
		for (count = 0; count < 4800; count++) {
			state = rd(elbi, 0x2c8) & 0x3f;
			if (state == 0x11) {
				break;
			}
			delay(10);
		}
		if (state == 0x11) {
			rest(3);
			v = rd(dbi, 0x80);
			for (unsigned i = 0; i < 3; i++) {
				wr(elbi, 4 * i, rd(elbi, 4 * i));
			}
			say("link up at try %u: Gen%u x%u", attempt, (v >> 16) & 0xf, (v >> 20) & 0x3f);
			wr(pcs, 0x150, 0x300d5);        /* PLL and bias stay on */
			return true;
		}
		if (attempt == 1 || attempt == 10) {
			say("try %u: no link (LTSSM 0x%02x), states %08x %08x %08x", attempt, state, rd(elbi, 0xc0c), rd(elbi, 0xc10), rd(elbi, 0xc14));
		}
		pin_out(P_PERST, 0, 0);
		wr(elbi, 0x054, 0);
	}
	pins_say("no link");
	return false;
}

/* An access to a link that is down is a bus error, which ends the kernel: asked for first, always */
static bool
link_ok(void)
{
	uint32_t state = rd(elbi, 0x2c8) & 0x3f;

	return state >= 0x0d && state <= 0x15;
}

static void
atu_region(unsigned n, uint32_t type, uint64_t base, uint64_t limit, uint64_t target)
{
	volatile uint8_t *r = atu + 0x200 * n;

	wr(r, 0x00, type);
	wr(r, 0x08, (uint32_t)base);
	wr(r, 0x0c, (uint32_t)(base >> 32));
	wr(r, 0x10, (uint32_t)limit);
	wr(r, 0x14, (uint32_t)target);
	wr(r, 0x18, (uint32_t)(target >> 32));
	wr(r, 0x04, 1u << 31);
}

static bool
endpoint(void)
{
	uint32_t id, v, off = 0;

	if (!link_ok()) {
		say("the link is down (LTSSM 0x%02x)", rd(elbi, 0x2c8) & 0x3f);
		return false;
	}
	atu_region(0, 4, CFG_PA, CFG_PA + 0x1fff, 1u << 24);
	atu_region(1, 0, MEM_PA, MEM_PA + 0x1fffff, MEM_BUS);
	wr(dbi, 0x20, (uint32_t)(MEM_BUS >> 16) | ((uint32_t)(MEM_BUS >> 16) + 0xf0) << 16);
	wr(elbi, 0x074, 0);
	id = rd(cfg, 0x00);
	say("behind the link: %04x:%04x, class/revision 0x%08x", id & 0xffff, id >> 16, rd(cfg, 0x08));
	if ((id & 0xffff) != 0x144d) {
		return false;
	}
	wr(cfg, 0x10, DOORBELL_BUS);
	v = rd(cfg, 0x10);
	wr(cfg, 0x14, 0);
	/* its MSI capability: where it writes to tell us something (the mailbox's first word, in memory) */
	for (uint32_t c = rd(cfg, 0x34) & 0xfc, i = 0; c != 0 && i < 16; c = (rd(cfg, c) >> 8) & 0xfc, i++) {
		if ((rd(cfg, c) & 0xff) == 0x05) {
			off = c;
			break;
		}
	}
	if (off != 0) {
		uint32_t control = rd(cfg, off);
		bool wide = control & (1u << 23);

		wr(cfg, off + 4, (uint32_t)MBOX_PA);
		if (wide) {
			wr(cfg, off + 8, 0);
		}
		wr(cfg, off + (wide ? 12 : 8), 0);
		wr(cfg, off, (control & ~(0x7u << 20)) | (((control >> 17) & 7) << 20) | (1u << 16));
	}
	change(cfg, 0x04, 0xffffu, 0x6u);       /* memory, bus master */
	say("BAR0 0x%08x, MSI at 0x%x: 0x%08x, command 0x%04x", v, off, off ? rd(cfg, off) : 0, rd(cfg, 0x04) & 0xffff);
	return true;
}

static bool
doorbell(uint32_t n)
{
	uint32_t back;

	if (!link_ok()) {
		say("doorbell: the link is down (LTSSM 0x%02x)", rd(elbi, 0x2c8) & 0x3f);
		return false;
	}
	wr(mem, DOORBELL_BUS - (uint32_t)MEM_BUS, DB_INT(n));
	back = rd(mem, DOORBELL_BUS - (uint32_t)MEM_BUS);
	if (back == 0xffffffffu) {
		say("doorbell: no answer");
		return false;
	}
	return true;
}

static vnode_t
file_open(const char *path, uint64_t *size)
{
	vfs_context_t ctx = vfs_context_current();
	vnode_t vn = NULLVP;
	struct vnode_attr va;

	if (vnode_lookup(path, 0, &vn, ctx) != 0) {
		say("no %s", path);
		return NULLVP;
	}
	VATTR_INIT(&va);
	VATTR_WANTED(&va, va_data_size);
	if (vnode_getattr(vn, &va, ctx) != 0) {
		vnode_put(vn);
		return NULLVP;
	}
	*size = va.va_data_size;
	return vn;
}

static bool
file_read(vnode_t vn, void *to, uint32_t size, uint64_t at)
{
	vfs_context_t ctx = vfs_context_current();
	int left = 0;

	return vn_rdwr(UIO_READ, vn, (caddr_t)to, (int)size, (off_t)at, UIO_SYSSPACE, 0, vfs_context_ucred(ctx), &left,
	           vfs_context_proc(ctx)) == 0 && left == 0;
}

/* A whole small file into the shared memory: its size, 0 if it is not there or not of a size allowed */
static uint32_t
file_to_shared(const char *path, uint32_t off, uint32_t least, uint32_t most)
{
	uint64_t size = 0;
	vnode_t vn = file_open(path, &size);
	uint8_t *data;
	bool ok = false;

	if (vn == NULLVP) {
		return 0;
	}
	if (size >= least && size <= most && (data = kalloc_data(size, Z_WAITOK | Z_ZERO)) != NULL) {
		if ((ok = file_read(vn, data, (uint32_t)size, 0))) {
			for (uint32_t i = 0; i < size; i += 4) {
				uint32_t w = 0;

				memcpy(&w, data + i, MIN(4, size - i));
				wr(ipc, off + i, w);
			}
		}
		kfree_data(data, size);
	}
	vnode_put(vn);
	return ok ? (uint32_t)size : 0;
}

/* The control words, before the modem looks at them */
static void
shared_init(void)
{
	static const uint16_t zero[] = { SH_MAGIC, SH_ACCESS, SH_FMT_PTRS, SH_FMT_PTRS + 4, SH_FMT_PTRS + 8, SH_FMT_PTRS + 12, SH_RAW_PTRS,
		SH_RAW_PTRS + 4, SH_RAW_PTRS + 8, SH_RAW_PTRS + 12, SH_INDICATOR, 0xa0, 0xa4, 0xa8, 0xac, SH_AP2CP_MSG, SH_CP2AP_MSG,
		SH_CP2AP_STATUS };

	for (uint32_t i = 0; i < 0x800000; i += 8) {
		*(volatile uint64_t *)(ipc + i) = 0;
	}
	for (unsigned i = 0; i < sizeof(zero) / sizeof(zero[0]); i++) {
		wr(ipc, zero[i], 0);
	}
	wr(ipc, SH_SRINFO, 0x400000);
	wr(ipc, SH_CAPS, 0xa0);
	wr(ipc, SH_AP2CP_STATUS, 1u << 14);     /* SIMs less one; with 2 its SIM driver stops it ("Invalid SIM Context") */
	wr(ipc, SH_ACCESS, 1);
	wr(ipc, SH_MAGIC, MAGIC_BOOT);
}

static bool
first_part(void)
{
	uint32_t size, stage = 0, was = ~0u;
	uint64_t at = IPC_PA + IMAGE_OFF;

	say("before: stage 0x%x, error 0x%x, msi 0x%x", rd(mbox, MB_STAGE), rd(mbox, MB_ERR), rd(mbox, MB_MSI_DATA));
	shared_init();
	if (file_to_shared(DIR "handover.bin", SH_HANDOVER, 0xa1, 0xa4) == 0) {
		say("handover.bin is needed: the modem would not know its board");
		return false;
	}
	if ((size = file_to_shared(DIR "boot.bin", IMAGE_OFF, 0x1000, IMAGE_MAX)) == 0) {
		return false;
	}
	wr(mbox, MB_IMG_LO, (uint32_t)at);
	wr(mbox, MB_IMG_HI, (uint32_t)(at >> 32));
	wr(mbox, MB_IMG_SIZE, size);
	if (!doorbell(0)) {
		return false;
	}
	for (unsigned i = 0; i < 200; i++) {
		stage = rd(mbox, MB_STAGE);
		if (stage != was) {
			say("%u ms: stage 0x%04x", i * 20, stage);
			was = stage;
		}
		if (stage == STAGE_DONE) {
			break;
		}
		rest(20);
	}
	say("%u bytes given: %s; error 0x%x, msi 0x%x", size, stage == STAGE_DONE ? "TAKEN AND STARTED" : "not finished", rd(mbox, MB_ERR),
	    rd(mbox, MB_MSI_DATA));
	pins_say("after");
	return stage == STAGE_DONE;
}

static void
link_down(void)
{
	unsigned i;

	pin_out(P_WAKEUP, 0, 5);
	if (link_ok()) {
		wr(elbi, 0x06c, 1);
		change(elbi, 0x3bc, 1, 1u << 4);
		wr(elbi, 0x118, 1);                     /* PME_Turn_Off, then the modem's acknowledgement */
		for (i = 0; i < 2000 && (rd(elbi, 0x000) & (1u << 29)) == 0; i++) {
			delay(10);
		}
		delay(10);
		wr(elbi, 0x118, 0);
		for (i = 0; i < 2000 && (rd(elbi, 0x2c8) & 0x3f) != 0x15; i++) {
			delay(10);
		}
		if (i == 2000) {
			say("link down: LTSSM 0x%02x, not L2", rd(elbi, 0x2c8) & 0x3f);
		}
	}
	change(elbi, 0xc00, 0x3, 0);
	pin_out(P_PERST, 0, 0);
	change(soc, 0x0, 0x3, 0);
	wr(elbi, 0x054, 0);
	change(elbi, 0x3a4, 1u << 1, 0);
	delay(20);
	change(elbi, 0x3a4, 0, 1u << 1);
	phy_down_up();                          /* (off, and ready to be set again) */
}

static bool
second_link(void)
{
	unsigned i;

	link_down();
	for (i = 0; i < 200 && !pin_get(P_IN_WAKEUP); i++) {
		rest(20);
	}
	pins_say("link down");
	if (!pin_get(P_IN_WAKEUP)) {
		return false;
	}
	say("the modem asks for the link after %u ms", i * 20);
	pin_out(P_WAKEUP, 1, 5);
	if (!phy_start() || !link_train(3, 2) || !endpoint()) {
		return false;
	}
	return doorbell(14);
}

/*
 * The program's parts, by the modem's first program: words and frames through the "raw" queue, each behind a 12-byte
 * header; a word is answered by a word
 */
static uint8_t *frame;
static uint16_t frame_n;
static uint8_t channel_n;

static bool
queue_put(const void *data, uint32_t size)
{
	uint32_t whole = (LINK_HDR + size + 7) & ~7u, in = rd(ipc, SH_RAW_PTRS), out, left;
	uint16_t *h = (uint16_t *)(void *)frame;

	if (data != frame + LINK_HDR) {
		memcpy(frame + LINK_HDR, data, size);
	}
	memset(frame + LINK_HDR + size, 0, whole - LINK_HDR - size);
	h[0] = 0xabcd;
	h[1] = ++frame_n;
	h[2] = 0xc000;                          /* a frame of its own */
	h[3] = (uint16_t)(LINK_HDR + size);
	frame[8] = CH_BOOT;
	frame[9] = ++channel_n;
	frame[10] = frame[11] = 0;
	for (unsigned i = 0;; i++) {
		out = rd(ipc, SH_RAW_PTRS + 4);
		if (in >= RAW_TX_SIZE || out >= RAW_TX_SIZE || (in & 7)) {
			say("the queue is broken: in 0x%x, out 0x%x", in, out);
			return false;
		}
		left = out > in ? out - in - 8 : RAW_TX_SIZE - in + out - 8;
		if (left >= whole) {
			break;
		}
		if (i == 2000) {
			say("the modem takes nothing: in 0x%x, out 0x%x", in, out);
			return false;
		}
		rest(1);
	}
	for (uint32_t i = 0; i < whole; i += 8) {
		*(volatile uint64_t *)(ipc + RAW_TX + in) = *(uint64_t *)(void *)(frame + i);
		in = in + 8 == RAW_TX_SIZE ? 0 : in + 8;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	wr(ipc, SH_RAW_PTRS, in);
	return true;
}

static bool
queue_word(uint32_t *word, unsigned ms)
{
	uint32_t in, out = rd(ipc, SH_RAW_PTRS + 12), size;
	uint64_t h;
	unsigned i;

	for (i = 0; (in = rd(ipc, SH_RAW_PTRS + 8)) == out; i++) {
		if (i >= 100 + ms) {
			return false;
		}
		if (i < 100) {
			delay(20);
		} else {
			rest(1);
		}
	}
	if (in >= RAW_RX_SIZE || out >= RAW_RX_SIZE || (out & 7)) {
		say("the modem's queue is broken: in 0x%x, out 0x%x", in, out);
		return false;
	}
	h = *(volatile uint64_t *)(ipc + RAW_RX + out);
	size = (uint32_t)(h >> 48);
	if ((h & 0xffff) != 0xabcd || size < LINK_HDR + 4 || size > 0x1000) {
		say("not a frame: %016llx", h);
		return false;
	}
	*word = rd(ipc, RAW_RX + (out + LINK_HDR) % RAW_RX_SIZE);
	wr(ipc, SH_RAW_PTRS + 12, (out + ((size + 7) & ~7u)) % RAW_RX_SIZE);
	return true;
}

static bool
ask(const char *what, const void *data, uint32_t size, uint32_t expected)
{
	uint32_t got = 0;

	if (!queue_put(data, size)) {
		return false;
	}
	if (!queue_word(&got, 8000)) {
		say("%s: 0x%x, no answer (LTSSM 0x%02x, in 0x%x out 0x%x)", what, *(const uint32_t *)data & 0xffff, rd(elbi, 0x2c8) & 0x3f,
		    rd(ipc, SH_RAW_PTRS), rd(ipc, SH_RAW_PTRS + 4));
		return false;
	}
	if (got != expected) {
		say("%s: 0x%x answered by 0x%x, not 0x%x", what, *(const uint32_t *)data & 0xffff, got, expected);
		return false;
	}
	return true;
}

static bool
part_send(const char *what, unsigned stage, vnode_t vn, uint64_t at, uint32_t size, bool check, uint32_t crc)
{
	uint32_t s = stage << 4, word = 0xa100 | s;
	uint8_t *f = frame + LINK_HDR;

	if (!ask(what, &word, 4, 0xc100 | s)) {
		return false;
	}
	for (uint32_t done_n = 0, n; done_n < size; done_n += n) {
		n = MIN(CHUNK, size - done_n);
		if (!file_read(vn, f + 12, n, at + done_n)) {
			say("%s: the file ends at %u", what, done_n);
			return false;
		}
		((uint16_t *)(void *)f)[0] = (uint16_t)(0xa10b | s);
		((uint16_t *)(void *)f)[1] = (uint16_t)(n + 8);
		((uint32_t *)(void *)f)[1] = size;
		((uint32_t *)(void *)f)[2] = done_n;
		if (!ask(what, f, n + 12, 0xc10b | s)) {
			say("%s: at %u of %u", what, done_n, size);
			return false;
		}
	}
	if (check) {
		uint32_t sum[2] = { 0xa301 | s, crc };

		if (!ask(what, sum, 8, 0xc300 | s)) {
			return false;
		}
	}
	word = 0xa10d | s;
	return ask(what, &word, 4, 0xc10d | s);
}

struct toc { char name[12]; uint32_t at, load, size, crc, index; };

static bool
program(void)
{
	static const struct { const char *name, *path; } own[] = {
		{ "NV_NORM", DIR "nv_normal.bin" }, { "NV_PROT", DIR "nv_protected.bin" }, { "REPLAY", DIR "replay.bin" },
	};
	struct toc *toc = NULL;
	uint64_t size = 0, start = mach_absolute_time(), ns;
	uint32_t word = 0xa00b, was;
	vnode_t vn = file_open(DIR "modem.bin", &size);
	bool ok = false;

	if (vn == NULLVP) {
		return false;
	}
	frame = kalloc_data(LINK_HDR + 12 + CHUNK + 16, Z_WAITOK | Z_ZERO);
	toc = kalloc_data(0x200, Z_WAITOK | Z_ZERO);
	if (frame == NULL || toc == NULL || !file_read(vn, toc, 0x200, 0) || strncmp(toc[0].name, "TOC", 12) != 0 || toc[0].size > 0x1000) {
		say("modem.bin is not one");
		goto out;
	}
	if (!ask("hello", &word, 4, 0xc00b) || !part_send("TOC", 1, vn, 0, toc[0].size, false, 0)) {
		goto out;
	}
	for (unsigned i = 2; i < 16 && toc[i].name[0] != 0; i++) {
		char name[13] = { 0 };
		vnode_t from = vn;
		uint64_t have = size;
		uint32_t at = toc[i].at;
		bool sent;

		memcpy(name, toc[i].name, 12);
		if (strcmp(name, "OFFSET") == 0 || strcmp(name, "INFO") == 0) {
			break;                          /* (INFO is the file's version, not for the modem) */
		}
		for (unsigned k = 0; k < sizeof(own) / sizeof(own[0]); k++) {
			if (strcmp(name, own[k].name) == 0) {
				from = file_open(own[k].path, &have);
				at = 0;
			}
		}
		if (from == NULLVP || (uint64_t)at + toc[i].size > have) {
			say("%s: no file, or too short", name);
			if (from != NULLVP && from != vn) {
				vnode_put(from);
			}
			goto out;
		}
		sent = part_send(name, i, from, at, toc[i].size, strcmp(name, "MAIN") == 0, toc[i].crc);
		if (from != vn) {
			vnode_put(from);
		}
		if (!sent) {
			goto out;
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - start, &ns);
		say("%s: %u bytes taken (%llu ms)", name, toc[i].size, ns / NSEC_PER_MSEC);
	}
	word = 0xa400;
	if (!ask("end", &word, 4, 0xc400)) {
		goto out;
	}
	say("the modem has its whole program");
	ok = true;
	was = 0;
	for (unsigned i = 0; i < 300 && was != 0xc1; i++) {     /* what it says first */
		word = rd(ipc, SH_CP2AP_MSG);
		if (word != was) {
			say("%u ms: message 0x%x, status 0x%x, MSI %u, LTSSM 0x%02x", i * 10, word, rd(ipc, SH_CP2AP_STATUS), rd(mbox, MB_MSI_DATA),
			    rd(elbi, 0x2c8) & 0x3f);
			was = word;
		}
		rest(10);
	}
	pins_say("started");
out:
	vnode_put(vn);
	if (frame != NULL) {
		kfree_data(frame, LINK_HDR + 12 + CHUNK + 16);
		frame = NULL;
	}
	if (toc != NULL) {
		kfree_data(toc, 0x200);
	}
	return ok;
}

/* Where the modem puts packets (4 queues of 3456 buffers of 2 KB) and takes ours from (2 queues) */
#define DL_QUEUES       4u
#define DL_EACH         0x6c0000u
#define DL_BUF          2048u
#define DL_N            (DL_EACH / DL_BUF)
#define UL_EACH         0x1b8000u

static void
packets_init(void)
{
	static const uint32_t ul_buf[2] = { 1024, 2048 };       /* the first is for short, urgent ones */
	uint32_t desc = 0x1000;

	for (uint32_t i = 0; i < PKT_TABLES; i += 8) {
		*(volatile uint64_t *)(pkt + i) = 0;
	}
	for (uint32_t i = 0; i < 0x90000; i += 8) {
		*(volatile uint64_t *)(pkt_ul + i) = 0;
	}
	wr(pkt, 0, DL_QUEUES | 1u << 4 | 1u << 6 | 0x630u << 8);
	for (uint32_t q = 0; q < DL_QUEUES; q++) {
		uint32_t info = 4 + 20 * q, buf = PKT_CP + 0x100000 + q * DL_EACH;

		wr(pkt, info + 0, PKT_CP + desc);
		wr(pkt, info + 4, DL_N);
		wr(pkt, info + 8, buf);
		for (uint32_t i = 0; i < DL_N; i++) {
			uint64_t control = (i == 0 ? 0x80 : 0) | (i == DL_N - 1 ? 0x08 : 0);

			*(volatile uint64_t *)(pkt + desc + 16 * i) = (uint64_t)(buf + i * DL_BUF) | control << 40;
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		wr(pkt, info + 12, DL_N - 1);           /* all but one given */
		wr(pkt, info + 16, 0);
		desc += 16 * DL_N;
	}
	wr(pkt_ul, 0, 2);
	desc = 0x1000;
	for (uint32_t q = 0; q < 2; q++) {
		uint32_t info = 8 + 20 * q, n = UL_EACH / ul_buf[q];

		wr(pkt_ul, info + 0, PKT_CP + PKT_UL + desc);
		wr(pkt_ul, info + 4, n);
		wr(pkt_ul, info + 8, PKT_CP + PKT_UL + 0x90000 + q * UL_EACH);
		desc += 32 * n;
	}
}

static bool
command(uint32_t c)
{
	wr(ipc, SH_AP2CP_MSG, 0xc0 | c);
	return doorbell(0);
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_INT(_kern_hakios, OID_AUTO, modem_try, CTLFLAG_RW | CTLFLAG_LOCKED, &try_bits, 0, "");

/* The link's own rest (ASPM L1 and its substates), as Android allows it once the modem is started. */
static void
link_rest(bool allow)
{
	uint32_t cap = 0;

	for (uint32_t c = 0x100, i = 0; c >= 0x100 && i < 32; c = rd(cfg, c) >> 20, i++) {
		if ((rd(cfg, c) & 0xffff) == 0x1e) {
			cap = c;
			break;
		}
	}
	if (cap == 0) {
		say("no L1 substates at the modem");
		return;
	}
	if (allow) {
		change(dbi, 0x168, 0, 0x20u << 8 | 0xf);
		wr(dbi, 0x16c, 0xa1);
		wr(dbi, 0x70 + 0x28, 1u << 10);
		change(cfg, 0x70 + 0x28, 0, 1u << 10);
		wr(cfg, cap + 0xc, 0xa1);
		change(cfg, 0x70c, 0x7u << 27, 0x7u << 27);
		change(cfg, cap + 0x8, 0, 0xf);
		change(dbi, 0x70 + 0x10, 0x3, 1u << 6 | 0x2);
		change(cfg, 0x70 + 0x10, 0x2, 1u << 6 | 1u << 8 | 0x2);
	} else {
		change(cfg, 0x70 + 0x10, 0x3, 0);
		change(dbi, 0x70 + 0x10, 0x3, 0);
		change(cfg, cap + 0x8, 0xf, 0);
		change(dbi, 0x168, 0xf, 0);
	}
	say("L1 substates at 0x%x: ours 0x%x 0x%x, its 0x%x 0x%x", cap, rd(dbi, 0x168), rd(dbi, 0x80), rd(cfg, cap + 8), rd(cfg, 0x80));
}

/* The next frame's data, in bytes. */
static uint32_t
queue_bytes(uint8_t *to, uint32_t max, unsigned ms)
{
	for (unsigned i = 0; i < ms; i++, rest(1)) {
		uint32_t in = rd(ipc, SH_RAW_PTRS + 8), out = rd(ipc, SH_RAW_PTRS + 12), size;

		if (in == out || in >= RAW_RX_SIZE || out >= RAW_RX_SIZE) {
			continue;
		}
		size = rd(ipc, RAW_RX + (out + 4) % RAW_RX_SIZE) >> 16;
		if (size < LINK_HDR || size > 0x1000) {
			say("not a frame: 0x%x 0x%x", rd(ipc, RAW_RX + out), rd(ipc, RAW_RX + (out + 4) % RAW_RX_SIZE));
			return 0;
		}
		for (uint32_t k = LINK_HDR; k < size; k += 4) {
			uint32_t w = rd(ipc, RAW_RX + (out + k) % RAW_RX_SIZE);

			if (k - LINK_HDR + 4 <= max) {
				memcpy(to + k - LINK_HDR, &w, 4);
			}
		}
		wr(ipc, SH_RAW_PTRS + 12, (out + ((size + 7) & ~7u)) % RAW_RX_SIZE);
		return size - LINK_HDR;
	}
	return 0;
}

/* Why it stopped: it keeps its memory over a warm reset, and its first part, told by a pin that it is to report, answers. */
static bool
reason(void)
{
	uint32_t word = 0xa00d, n;
	uint8_t *text = kalloc_data(0x1000, Z_WAITOK | Z_ZERO);
	bool ok = false;

	frame = kalloc_data(LINK_HDR + 12 + CHUNK + 16, Z_WAITOK | Z_ZERO);
	link_down();
	wr(mbox, MB_STAGE, 0);
	wr(mbox, MB_ERR, 0);
	pin_out(P_DUMP, 1, 0);
	pin_out(P_PM_WRST, 1, 5);
	pin_out(P_CP_WRST, 0, 0);
	for (unsigned i = 0; i < 20 && pin_get(P_IN_WRST); i++) {
		rest(1);
	}
	pin_out(P_PM_WRST, 0, 5);
	pin_out(P_CP_WRST, 1, 45);
	pin_out(P_AP_ACTIVE, 1, 100);
	found_n = 0;
	if (!phy_start() || !link_train(1, 1) || !endpoint() || !first_part() || !second_link()) {
		goto out;
	}
	if (!ask("ready", &word, 4, 0xc00d)) {
		goto out;
	}
	word = 0xa200;
	if (!queue_put(&word, 4)) {
		goto out;
	}
	for (unsigned f = 0; f < 3; f++) {
		if ((n = queue_bytes(text, 0xffc, 2000)) == 0) {
			break;
		}
		say("report: %u bytes, %08x %08x %08x %08x", n, ((uint32_t *)(void *)text)[0], ((uint32_t *)(void *)text)[1],
		    ((uint32_t *)(void *)text)[2], ((uint32_t *)(void *)text)[3]);
		for (uint32_t i = 0, from = 0; i <= MIN(n, 0xffcu); i++) {
			bool plain = i < n && text[i] >= 32 && text[i] < 127;

			if (!plain || i - from >= 180) {
				if (i - from >= 4) {
					say("  +%u \"%.*s\"", from, (int)(i - from), (char *)text + from);
				}
				from = plain ? i : i + 1;
			}
		}
		ok = true;
	}
out:
	pin_out(P_DUMP, 0, 0);
	kfree_data(text, 0x1000);
	kfree_data(frame, LINK_HDR + 12 + CHUNK + 16);
	frame = NULL;
	return ok;
}

static bool
online(void)
{
	uint32_t word = 0;
	unsigned state = 0;

	if ((rd(ipc, SH_CP2AP_MSG) & 0xff) != 0xc1) {
		say("the modem says 0x%x, not INIT_START", rd(ipc, SH_CP2AP_MSG));
		return false;
	}
	packets_init();
	wr(ipc, 0xa0, 0x3);                     /* what we can: packets from us by the tables, more channels */
	wr(ipc, 0xa8, 0);
	if (!command(0xd)) {
		return false;
	}
	say("INIT_START answered");
	uint32_t seen[15] = { 0 }, now[15];
	uint64_t start = mach_absolute_time(), ns;

	wr(mbox, MB_MSI_DATA, 0xffffffff);
	for (unsigned lines = 0;;) {
		absolutetime_to_nanoseconds(mach_absolute_time() - start, &ns);
		if (ns > ((try_bits & 2) ? 5500000000ull : 600000000ull)) {
			break;
		}
		word = rd(ipc, SH_CP2AP_MSG);
		if (word != 0) {
			wr(ipc, SH_CP2AP_MSG, 0);
		}
		now[0] = (uint32_t)(pin_get(P_IN_PS_HOLD) << 3 | pin_get(P_IN_WAKEUP) << 2 | pin_get(P_IN_ACTIVE) << 1 | pin_get(P_IN_WRST));
		now[1] = word ? word : seen[1];
		now[2] = rd(ipc, SH_CP2AP_STATUS);
		now[3] = rd(mbox, MB_MSI_DATA);
		now[4] = rd(elbi, 0x2c8) & 0x3f;
		now[4] = now[4] >= 0x11 && now[4] <= 0x14 ? 0x11 : now[4];
		for (unsigned k = 0; k < 8; k++) {
			now[5 + k] = rd(ipc, SH_FMT_PTRS + 4 * k);
		}
		now[13] = rd(ipc, SH_MAGIC);
		now[14] = rd(pkt, 4 + 16);
		if ((memcmp(now, seen, sizeof(now)) != 0 || word != 0) && lines++ < 30) {
			say("%llu us: ps_hold/wakeup/active/wrst %x, message %x%s, status %x, MSI %x, LTSSM %x, fmt %x %x %x %x raw %x %x %x %x, magic %x, dl %x", ns / 1000,
			    now[0], now[1], word ? " new" : "", now[2], now[3], now[4], now[5], now[6], now[7], now[8], now[9], now[10], now[11], now[12], now[13], now[14]);
			memcpy(seen, now, sizeof(now));
		}
		if ((word & 0xff) == 0xc8 && state == 0) {
			say("PHONE_START: the modem can 0x%x 0x%x", rd(ipc, 0xa4), rd(ipc, 0xac));
			for (unsigned k = 0; k < 8; k++) {
				wr(ipc, SH_FMT_PTRS + 4 * k, 0);
			}
			wr(ipc, SH_MAGIC, MAGIC_IPC);
			wr(ipc, SH_ACCESS, 1);
			state = 1;
			if (!command(2)) {
				return false;
			}
			say("INIT_END said: ONLINE");
			if (try_bits & 1) {
				link_rest(true);
			}
		}
		if ((word & 0xff) == 0xc7 || (word & 0xff) == 0xc9) {
			say("the modem crashed");
			break;
		}
		delay(200);
		if (ns % 4 == 0) {
			rest(1);
		}
	}
	return (try_bits & 64) ? reason() : state != 0;
}

/* The service */
#define FRAME_MAX       2048u                   /* with its header */
#define FRAMES          512u
struct ring { uint32_t ptrs, tx, tx_size, rx, rx_size, mask; };
static const struct ring fmt_ring = { SH_FMT_PTRS, 0x1000, 0x1000, 0x2000, 0x1000, 2 };
static const struct ring raw_ring = { SH_RAW_PTRS, RAW_TX, RAW_TX_SIZE, RAW_RX, RAW_RX_SIZE, 1 };
struct in_frame { uint32_t size; uint8_t data[FRAME_MAX]; };
static struct in_frame *in_frames;
static unsigned in_head, in_tail;
static struct selinfo in_select;
static bool serving, linked, owed, opened;
static unsigned inactive;
static uint16_t frame_count[256];
static uint8_t channel_count[256];
static uint64_t n_in, n_out, n_up, n_down, n_lost, n_failed;

static const struct ring *
ring_of(uint8_t channel)
{
	return channel >= 245 || (channel >= 129 && channel <= 136) ? &fmt_ring : &raw_ring;
}

static bool
ring_waits(const struct ring *r)
{
	return rd(ipc, r->ptrs) != rd(ipc, r->ptrs + 4);
}

static void
ring_take(const struct ring *r)
{
	uint32_t in = rd(ipc, r->ptrs + 8), out = rd(ipc, r->ptrs + 12);

	while (in < r->rx_size && out < r->rx_size && in != out) {
		uint32_t w0 = rd(ipc, r->rx + out), w1 = rd(ipc, r->rx + (out + 4) % r->rx_size), w2 = rd(ipc, r->rx + (out + 8) % r->rx_size);
		uint32_t size = w1 >> 16, have = (in + r->rx_size - out) % r->rx_size;

		if ((w0 & 0xffff) != 0xabcd || size < LINK_HDR || size > FRAME_MAX || size > have) {
			printf("zmodem: not a frame: %08x %08x %08x\n", w0, w1, w2);
			wr(ipc, r->ptrs + 12, in);
			return;
		}
		if (in_head - in_tail < FRAMES) {
			struct in_frame *f = &in_frames[in_head % FRAMES];

			f->data[0] = (uint8_t)w2;
			f->data[1] = 0;
			f->data[2] = (uint8_t)w1;
			f->data[3] = (uint8_t)(w1 >> 8);
			f->size = 4 + size - LINK_HDR;
			for (uint32_t i = LINK_HDR; i < size; i += 4) {
				uint32_t w = rd(ipc, r->rx + (out + i) % r->rx_size);

				memcpy(f->data + 4 + i - LINK_HDR, &w, MIN(4, size - i));
			}
			in_head++;
			n_in++;
		} else {
			n_lost++;
		}
		out = (out + ((size + 7) & ~7u)) % r->rx_size;
		wr(ipc, r->ptrs + 12, out);
	}
}

/*
 * Packets. From the modem: it fills the buffer of the descriptor at "rear" (+8 length, +13 the session's channel, status
 * 1 = done) and moves rear; we take them and move "fore", up to which the buffers are its. To it: a descriptor of 32
 * bytes per packet (+0 size and +4 the packet's size, both with 76 more, +8 address, +16 "last", +21 the channel), fore,
 * and doorbell 0 as for frames. Connection N has channel 180 + N. The packets of the one the user set (modem_net) are en1's
 * (board/cell.c); another's are records of its channel on /dev/hakios-modem, with configuration d000.
 */
#define CH_PACKETS      181u
#define CH_PACKETS_N    30u
#define UL_PADDING      76u
static uint32_t dl_done[DL_QUEUES];
static uint64_t n_dl, n_ul, n_ul_lost;
static uint8_t net_channel;
static uint32_t net_packet[FRAME_MAX / 4];

static bool
packets_wait(void)
{
	uint32_t info = 8 + 20;

	return rd(pkt_ul, info + 12) != rd(pkt_ul, info + 16);
}

static void
packets_take(void)
{
	for (uint32_t q = 0; q < DL_QUEUES; q++) {
		uint32_t info = 4 + 20 * q, rear = rd(pkt, info + 16), done_q = dl_done[q], at = done_q;

		if (rear >= DL_N || rear == done_q) {
			continue;
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		for (unsigned i = 0; at != rear && i < 256; i++) {
			uint32_t desc = 0x1000 + 16 * (q * DL_N + at), w2 = rd(pkt, desc + 8), w3 = rd(pkt, desc + 12), size = w2 & 0xffff;
			uint32_t from = 0x100000 + q * DL_EACH + at * DL_BUF;

			if (net_channel != 0 && (uint8_t)(w3 >> 16) == net_channel && size > 0 && size <= sizeof(net_packet)) {
				for (uint32_t k = 0; k < size; k += 4) {
					net_packet[k / 4] = rd(pkt, from + k);
				}
				hakios_cell_input((const uint8_t *)net_packet, size);
				n_dl++;
			} else if (size > 0 && size <= FRAME_MAX - 8 && in_head - in_tail < FRAMES) {
				struct in_frame *f = &in_frames[in_head % FRAMES];

				f->data[0] = (uint8_t)(w3 >> 16);
				f->data[1] = 0;
				f->data[2] = (uint8_t)q;
				f->data[3] = 0xd0;
				f->size = 4 + size;
				for (uint32_t k = 0; k < size; k += 4) {
					uint32_t w = rd(pkt, from + k);

					memcpy(f->data + 4 + k, &w, MIN(4, size - k));
				}
				in_head++;
				n_dl++;
			} else {
				n_lost++;
			}
			*(volatile uint64_t *)(pkt + desc) = (uint64_t)(PKT_CP + from) | (uint64_t)((at == 0 ? 0x80 : 0) | (at == DL_N - 1 ? 0x08 : 0)) << 40;
			at = (at + 1) % DL_N;
		}
		dl_done[q] = at;
		__asm__ volatile ("dsb sy" ::: "memory");
		wr(pkt, info + 12, (at + DL_N - 1) % DL_N);
	}
}

/* (modem_lock) */
static int
packet_give(uint8_t channel, const uint8_t *data, uint32_t size)
{
	uint32_t info = 8 + 20, n = UL_EACH / 2048, fore = rd(pkt_ul, info + 12), rear = rd(pkt_ul, info + 16);
	uint32_t desc = 0x1000 + 32 * (UL_EACH / 1024 + fore), to = 0x90000 + UL_EACH + fore * 2048;

	if (fore >= n || rear >= n || size == 0 || size + UL_PADDING > 2048) {
		return EIO;
	}
	if ((fore + 1) % n == rear) {
		return EAGAIN;
	}
	for (uint32_t k = 0; k < size; k += 4) {
		uint32_t w = 0;

		memcpy(&w, data + k, MIN(4, size - k));
		wr(pkt_ul, to + k, w);
	}
	wr(pkt_ul, desc + 0, size + UL_PADDING);
	wr(pkt_ul, desc + 4, size + UL_PADDING);
	wr(pkt_ul, desc + 8, PKT_CP + PKT_UL + to);
	wr(pkt_ul, desc + 12, 0);
	wr(pkt_ul, desc + 16, 1);
	wr(pkt_ul, desc + 20, (uint32_t)channel << 8);
	__asm__ volatile ("dsb sy" ::: "memory");
	wr(pkt_ul, info + 12, (fore + 1) % n);
	n_ul++;
	return 0;
}

/* en1's packets */
static bool
net_transmit(const void *packet, size_t length)
{
	bool ok = false;

	lck_mtx_lock(&modem_lock);
	if (serving && net_channel != 0 && length < 2048 && packet_give(net_channel, packet, (uint32_t)length) == 0) {
		wr(ipc, SH_AP2CP_MSG, 0x81);
		owed = !linked || !doorbell(0);
		ok = true;
	} else {
		n_ul_lost++;
	}
	lck_mtx_unlock(&modem_lock);
	return ok;
}

/* "CHANNEL ADDRESS DNS1 DNS2 MTU" (addresses as 8 hex digits): that connection is en1; "0": none */
static int
modem_net_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	char text[80] = "";
	unsigned channel = 0, address = 0, dns1 = 0, dns2 = 0, mtu = 0;
	int error;

	snprintf(text, sizeof(text), "%u", net_channel);
	error = sysctl_handle_string(oidp, text, sizeof(text), req);
	if (error || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (sscanf(text, "%u %x %x %x %u", &channel, &address, &dns1, &dns2, &mtu) < 1 ||
	    (channel != 0 && (channel < CH_PACKETS || channel >= CH_PACKETS + CH_PACKETS_N || address == 0))) {
		return EINVAL;
	}
	lck_mtx_lock(&modem_lock);
	if (!serving && channel != 0) {
		error = ENXIO;
	} else {
		net_channel = (uint8_t)channel;
	}
	lck_mtx_unlock(&modem_lock);
	if (error == 0) {
		if (channel != 0) {
			hakios_cell_attach_to(net_transmit);
		}
		hakios_cell_session(channel != 0, address, 0, 0, dns1, dns2, mtu);
	}
	return error;
}

static bool
link_up(void)
{
	pin_out(P_WAKEUP, 1, 5);
	return phy_start() && link_train(3, 2) && endpoint() && doorbell(14);
}

static void
service(void)
{
	bool theirs = pin_get(P_IN_WAKEUP), ours = ring_waits(&fmt_ring) || ring_waits(&raw_ring) || packets_wait();
	unsigned was = in_head;

	if (pin_get(P_IN_ACTIVE)) {
		inactive = 0;
	} else if (++inactive > 5) {            /* low: it has crashed (step 9 with modem_try 64 asks it why) */
		serving = false;
		printf("zmodem: the modem has stopped: message 0x%x\n", rd(ipc, SH_CP2AP_MSG));
		return;
	}
	if (theirs && !linked) {
		if ((linked = link_up())) {
			n_up++;
		} else {
			n_failed++;
		}
	} else if (!theirs && linked && !ours && !owed) {
		rest(10);
		if (!pin_get(P_IN_WAKEUP)) {
			link_down();
			linked = false;
			n_down++;
		}
	} else if (!theirs && !linked && (ours || owed)) {
		pin_out(P_WAKEUP, 1, 0);        /* it wakes, and says so by its own pin */
	}
	if (linked && owed && doorbell(0)) {
		owed = false;
	}
	ring_take(&fmt_ring);
	ring_take(&raw_ring);
	packets_take();
	if (in_head != was) {
		wakeup(&in_head);
		selwakeup(&in_select);
	}
}

static void
modem_thread(__unused void *arg, __unused wait_result_t w)
{
	for (;;) {
		uint64_t was = n_dl;

		lck_mtx_lock(&modem_lock);
		if (serving) {
			quiet = true;
			service();
			quiet = false;
		}
		lck_mtx_unlock(&modem_lock);
		rest(!serving ? 500 : linked ? (n_dl != was ? 1 : 4) : 20);
	}
}

static int
modem_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	int error = 0;

	lck_mtx_lock(&modem_lock);
	if (!serving) {
		error = ENXIO;
	} else if (opened) {
		error = EBUSY;
	} else {
		opened = true;                  /* (what came before is kept: the modem speaks first) */
	}
	lck_mtx_unlock(&modem_lock);
	return error;
}

static int
modem_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(&modem_lock);
	opened = false;
	lck_mtx_unlock(&modem_lock);
	return 0;
}

static int
modem_read(__unused dev_t dev, struct uio *uio, int flags)
{
	struct in_frame *f = kalloc_data(sizeof(*f), Z_WAITOK);
	int error = 0;

	if (f == NULL) {
		return ENOMEM;
	}
	lck_mtx_lock(&modem_lock);
	while (in_head == in_tail && error == 0) {
		error = !serving ? ENXIO : (flags & FNONBLOCK) ? EAGAIN : msleep(&in_head, &modem_lock, PZERO | PCATCH, "modemrd", NULL);
	}
	if (error == 0) {
		if (uio_resid(uio) < (user_ssize_t)in_frames[in_tail % FRAMES].size) {
			error = EMSGSIZE;
		} else {
			memcpy(f, &in_frames[in_tail % FRAMES], sizeof(*f));
			in_tail++;
		}
	}
	lck_mtx_unlock(&modem_lock);
	if (error == 0) {
		error = uiomove((caddr_t)f->data, (int)f->size, uio);
	}
	kfree_data(f, sizeof(*f));
	return error;
}

static int
modem_write(__unused dev_t dev, struct uio *uio, __unused int flags)
{
	uint32_t size = (uint32_t)uio_resid(uio), whole, in, out;
	const struct ring *r;
	uint8_t *f, channel;
	uint16_t *h, configuration;
	int error;

	if (uio_resid(uio) < 5 || uio_resid(uio) > FRAME_MAX - LINK_HDR + 4) {
		return EINVAL;
	}
	/* the user's 4 bytes end where the data begins: the header is 12, with 8 before them */
	if ((f = kalloc_data(FRAME_MAX + 16, Z_WAITOK | Z_ZERO)) == NULL) {
		return ENOMEM;
	}
	if ((error = uiomove((caddr_t)f + 8, (int)size, uio)) != 0) {
		kfree_data(f, FRAME_MAX + 16);
		return error;
	}
	h = (uint16_t *)(void *)f;
	channel = f[8];
	configuration = h[5] ? h[5] : 0xc000;
	size += 8;
	whole = (size + 7) & ~7u;
	r = ring_of(channel);
	lck_mtx_lock(&modem_lock);
	h[0] = 0xabcd;
	h[1] = ++frame_count[channel];
	h[2] = configuration;
	h[3] = (uint16_t)size;
	f[8] = channel;
	f[9] = ++channel_count[channel];
	f[10] = f[11] = 0;
	in = rd(ipc, r->ptrs);
	out = rd(ipc, r->ptrs + 4);
	if (!serving) {
		error = ENXIO;
	} else if (channel >= CH_PACKETS && channel < CH_PACKETS + CH_PACKETS_N) {
		if ((error = packet_give(channel, f + LINK_HDR, size - LINK_HDR)) == 0) {
			wr(ipc, SH_AP2CP_MSG, 0x81);
			quiet = true;
			owed = !linked || !doorbell(0);
			quiet = false;
		}
	} else if (channel == 0 || channel == CH_BOOT || in >= r->tx_size || out >= r->tx_size || (in & 7)) {
		error = EIO;
	} else if ((out > in ? out - in : r->tx_size - in + out) - 1 < whole) {
		error = EAGAIN;
	} else {
		for (uint32_t i = 0; i < whole; i += 8) {
			*(volatile uint64_t *)(ipc + r->tx + in) = *(uint64_t *)(void *)(f + i);
			in = (in + 8) % r->tx_size;
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		wr(ipc, r->ptrs, in);
		wr(ipc, SH_AP2CP_MSG, 0x80 | r->mask);
		quiet = true;
		owed = !linked || !doorbell(0);
		quiet = false;
		n_out++;
	}
	lck_mtx_unlock(&modem_lock);
	kfree_data(f, FRAME_MAX + 16);
	return error;
}

static int
modem_select(__unused dev_t dev, int which, void *wql, struct proc *p)
{
	int ready = 1;

	if (which == FREAD) {
		lck_mtx_lock(&modem_lock);
		ready = in_head != in_tail || !serving;
		if (!ready) {
			selrecord(p, &in_select, wql);
		}
		lck_mtx_unlock(&modem_lock);
	}
	return ready;
}

static const struct cdevsw modem_cdevsw = {
	.d_open = modem_open, .d_close = modem_close, .d_read = modem_read, .d_write = modem_write, .d_ioctl = eno_ioctl,
	.d_stop = eno_stop, .d_reset = eno_reset, .d_select = modem_select, .d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static bool
service_start(void)
{
	static bool made;
	thread_t thread;
	int major;

	if (!made) {
		if (in_frames == NULL && (in_frames = kalloc_data(FRAMES * sizeof(*in_frames), Z_WAITOK | Z_ZERO)) == NULL) {
			return false;
		}
		if ((major = cdevsw_add(-1, &modem_cdevsw)) < 0 ||
		    devfs_make_node(makedev(major, 0), DEVFS_CHAR, 0 /* root */, GID_WHEEL, 0600, "hakios-modem") == NULL ||
		    kernel_thread_start(modem_thread, NULL, &thread) != KERN_SUCCESS) {
			say("no /dev/hakios-modem");
			return false;
		}
		thread_set_thread_name(thread, "zuma_modem_thread");
		thread_deallocate(thread);
		made = true;
	}
	in_head = in_tail = 0;
	memset(dl_done, 0, sizeof(dl_done));
	memset(frame_count, 0, sizeof(frame_count));
	memset(channel_count, 0, sizeof(channel_count));
	linked = link_ok() && pin_get(P_IN_WAKEUP);
	owed = false;
	inactive = 0;
	serving = true;
	say("/dev/hakios-modem, link %s", linked ? "up" : "down");
	if (!linked) {
		link_down();
	}
	return true;
}

static int
modem_step_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2, oidp)
	int want = (int)done, error = sysctl_handle_int(oidp, &want, 0, req);

	if (error || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (want < 0 || want > 10) {
		return EINVAL;
	}
	lck_mtx_lock(&modem_lock);
	found_n = 0;
	found[0] = 0;
	if (want == 0) {
		serving = false;
		wakeup(&in_head);
		if (pins[0] != NULL) {
			wr(elbi, 0x054, 0);
			pin_out(P_PERST, 0, 0);
			modem_off();
			pins_say("off");
		}
		done = 0;
	}
	while (done < (unsigned)want) {
		static bool (*const steps[])(void) = { look, power, phy_start, NULL, endpoint, first_part, second_link, program, online, service_start };
		bool ok = done == 3 ? link_train(1, 1) : steps[done]();

		if (!ok) {
			say("step %u did not work", done + 1);
			error = EIO;
			break;
		}
		done++;
	}
	lck_mtx_unlock(&modem_lock);
	return error;
}

static int
modem_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2, oidp)
	char now[400];
	int error;

	snprintf(now, sizeof(now), "service %d, link %s: frames in %llu, out %llu, lost %llu; link up %llu, down %llu, failed %llu; "
	    "active %d, wakeup %d, wrst %d, message 0x%x, status 0x%x, fmt %x %x %x %x, raw %x %x %x %x\n", serving,
	    linked ? "up" : "down", n_in, n_out, n_lost, n_up, n_down, n_failed, pins[1] ? pin_get(P_IN_ACTIVE) : -1,
	    pins[1] ? pin_get(P_IN_WAKEUP) : -1, pins[1] ? pin_get(P_IN_WRST) : -1, ipc ? rd(ipc, SH_CP2AP_MSG) : 0,
	    ipc ? rd(ipc, SH_CP2AP_STATUS) : 0, ipc ? rd(ipc, 8) : 0, ipc ? rd(ipc, 12) : 0, ipc ? rd(ipc, 16) : 0, ipc ? rd(ipc, 20) : 0,
	    ipc ? rd(ipc, 24) : 0, ipc ? rd(ipc, 28) : 0, ipc ? rd(ipc, 32) : 0, ipc ? rd(ipc, 36) : 0);
	if ((error = SYSCTL_OUT(req, now, strlen(now))) == 0 && serving) {
		snprintf(now, sizeof(now), "packets in %llu, out %llu; given/filled %u/%u %u/%u %u/%u %u/%u; ours %u/%u %u/%u, words %x %x\n", n_dl, n_ul,
		    rd(pkt, 16), rd(pkt, 20), rd(pkt, 36), rd(pkt, 40), rd(pkt, 56), rd(pkt, 60), rd(pkt, 76), rd(pkt, 80),
		    rd(pkt_ul, 20), rd(pkt_ul, 24), rd(pkt_ul, 40), rd(pkt_ul, 44), rd(pkt_ul, 0), rd(pkt_ul, 4));
		error = SYSCTL_OUT(req, now, strlen(now));
	}
	return error ? error : SYSCTL_OUT(req, found, strlen(found) + 1);
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, modem_step, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, modem_step_sysctl, "I",
    "the modem's start, step by step (0: off)");
SYSCTL_PROC(_kern_hakios, OID_AUTO, modem_net, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, modem_net_sysctl, "A",
    "the connection that is en1");
SYSCTL_PROC(_kern_hakios, OID_AUTO, modem, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, modem_sysctl, "A", "what the last step found");

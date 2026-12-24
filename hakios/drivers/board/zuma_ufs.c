/*
 * The Pixel 8's storage (Google Tensor G3 "zuma", UFSHCI 3.0 at 0x13200000), from this kernel: read only, but for the
 * partition "darwinvar" of the port's GPT inside userdata (iOS's data volume), which takes WRITE(10) with FUA.
 *
 * The Pixel 8's UEFI (WinOnP8 ShibaUfsHcDxe, native mode) powers the device, runs Google's vendor init and PHY
 * calibration, switches the link to HS-G4 rate B, 2 lanes, and leaves the controller running with its request lists
 * in a reserved 16 MB DMA workspace (SHIBA_UFS_WS_BASE). This driver takes the running controller over as it is --
 * no reset, no UIC command, as WinOnP8's p8ufs.sys does for Windows -- and only queues SCSI READ(10).
 *
 * zuma specifics (Google's ufs-exynos.c): vendor HCI block at +0x1100, PRDT entries of 4 KB (TX/RXPRDT_ENTRY_SIZE 12,
 * entry k describes bytes [4096 k, 4096 k + 4096) of the transfer), HCI_UTRL_NEXUS_TYPE (+0x1140) a bit per slot.
 *
 * Every partition of logical unit 0's GPT, and of the GPT inside userdata (tools/mkdarwin.py puts the port's own
 * partitions there), is a block device /dev/zufs_NAME. Reads go through 256 KB bounce buffers in the workspace,
 * mapped Normal non-cacheable, one command per slot, up to UFS_SLOTS commands at once; the issuer sleeps until the
 * controller's interrupt says its command is done (zufs_wait).
 *
 * boot-arg zufs=0: not started.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <os/atomic_private.h>
#include <machine/machine_routines.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/buf.h>
#include <sys/conf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <vm/memory_types.h>


#include "kernel.h"
#include "cache.h"
#include "board.h"
#include "log.h"
#define printf hakios_say

extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern uint64_t hakios_normal_nc_lo, hakios_normal_nc_hi;

#define HC_PHYS     0x13200000ull
#define WS_PHYS     0x8C700000ull       /* SHIBA_UFS_WS_BASE (win/ShibaPkg/Include/Shiba.h) */
#define WS_SIZE     0x01000000ull

#define R_CAP       0x00
#define R_IS        0x20
#define R_IE        0x24
#define R_HCS       0x30
#define R_HCE       0x34
#define R_UTRIACR   0x4C
#define R_UTRLBA    0x50
#define R_UTRLBAU   0x54
#define R_UTRLDBR   0x58
#define R_UTRLCLR   0x5C
#define R_UTRLRSR   0x60
#define R_UTRLCNR   0x64
#define R_TXPRDT    0x1100
#define R_RXPRDT    0x1104
#define R_NEXUS     0x1140
#define HCS_READY   0xFu

/* the workspace, as the UEFI and p8ufs.sys lay it out */
#define WS_UTRL     0x001000u
#define WS_UCD      0x010000u
#define UCD_SZ      0x1000u
#define UCD_RSP     512u
#define UCD_PRDT    1024u
#define WS_BOUNCE   0x040000u
#define BOUNCE_SZ   0x40000u            /* 256 KB: 64 PRDT entries */
#define UFS_SLOTS   32u                 /* all the controller has (CAP.NUTRS); 32 bounce buffers fit the workspace */
#define SLOTS_ALL   (UFS_SLOTS == 32u ? 0xFFFFFFFFu : (1u << UFS_SLOTS) - 1)

#define BS          4096u
#define MAX_PARTS   192

static volatile uint8_t *hc;
static volatile uint8_t *ws;
static lck_grp_t *zufs_grp;
static lck_mtx_t *zufs_mtx;             /* slot allocation and the doorbell */
static uint32_t zufs_busy;              /* slots taken */
static int zufs_bmajor = -1;
static uint64_t zufs_reads, zufs_bytes, zufs_errors, zufs_waits, zufs_writes, zufs_flushes;
static uint64_t zufs_slot_wait_worst_us;        /* the longest wait for a free slot */
/* the one partition that takes writes: "darwinvar" of the port's GPT inside userdata (iOS's data volume, init var_apfs=1);
 * boot-arg zufs_write=0: none; zufs_fua=1: force FUA on every write instead of cached writes + SYNCHRONIZE CACHE(10) */
static uint32_t zufs_var_minor = UINT32_MAX, zufs_write_ok = 1, zufs_fua = 0;
static uint64_t zparts_userdata_first = UINT64_MAX, zparts_userdata_end;    /* userdata's blocks on LUN 0 */

struct zpart {
	char name[40];
	uint64_t first;                 /* blocks of 4096 on LUN 0 */
	uint64_t count;
};
extern uint64_t hakios_flash_bytes;     /* (miscfs/apfs/apfs_vfsops.c) */
extern int hakios_media_publish(const char *bsd_name, uint64_t bytes, uint32_t block_size, int major, int minor);
static struct zpart zparts[MAX_PARTS];
static uint32_t nzparts;

static inline uint32_t rd(uint32_t o) { return *(volatile uint32_t *)(hc + o); }
static inline void wr(uint32_t o, uint32_t v) { *(volatile uint32_t *)(hc + o) = v; }
static inline volatile uint32_t *utrd(uint32_t s) { return (volatile uint32_t *)(ws + WS_UTRL + 32 * s); }
static inline volatile uint8_t *ucd(uint32_t s) { return ws + WS_UCD + UCD_SZ * s; }
static inline volatile uint8_t *bounce(uint32_t s) { return ws + WS_BOUNCE + BOUNCE_SZ * s; }
static inline uint32_t be32(const volatile uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

/*
 * The link's hibernation (2026-12-22). With nothing queued for ZH8_IDLE_MS the link goes to Hibern8 and the PHY and its
 * clocks are switched off (rail PLL-MIPI-UFS); the next command brings them back first. The sequences are Google's:
 * ufs-exynos.c exynos_ufs_hibern8_notify() / exynos_ufs_gate_clk(), ufs-cal.h post_h8_enter[] / pre_h8_exit[], two lanes.
 * Everything happens with zufs_mtx held and no slot taken; slot_take() is the only way to a command. An entry that
 * fails is undone and turns this off for good; a link that does not come back is a dead disk: panic (the phone restarts).
 * Boot-arg and sysctl kern.hakios.ufs_h8 (1, 0; read: the counters).
 */
#define ZH8_IDLE_MS     50
#define R_UICCMD        0x90
#define R_UICARG1       0x94
#define R_UICARG2       0x98
#define R_UICARG3       0x9C
#define IS_UHXS         (1u << 5)
#define IS_UHES         (1u << 6)
#define IS_UCCS         (1u << 10)
#define HCS_UCRDY       (1u << 3)
#define V_CLKSTOP       0x11B0          /* HCI_CLKSTOP_CTRL: REFCLKOUT, REFCLK, UNIPRO_MCLK, UNIPRO_PCLK */
#define CLK_STOP_ALL    (1u << 4 | 1u << 2 | 1u << 1 | 1u << 0)
#define V_FORCE_HCS     0x11B4          /* HCI_FORCE_HCS: which clocks may be stopped */
#define MPHY_APB_EN     (1u << 10)
#define UNIPRO_MCLK_EN  (1u << 5)
#define PMA             0x4000
#define PMA_LANE        0x800
static uint32_t zh8_on;                 /* wanted */
static bool zh8_in, zh8_armed, zh8_failed;
static thread_call_t zh8_call;
static uint64_t zh8_idle_since, zh8_entered_at, zh8_time, zh8_n, zh8_exit_time, zh8_exit_worst, zh8_enter_worst;

static volatile bool zh8_moving;        /* between the two states */

/* (delay() may block, and the way into the system's sleep has no thread to come back to) */
static void
zh8_spin(uint32_t us)
{
	uint64_t span, t0 = mach_absolute_time();

	nanoseconds_to_absolutetime((uint64_t)us * NSEC_PER_USEC, &span);
	while (mach_absolute_time() - t0 < span) {
	}
}

static void
zh8_phy(const uint16_t (*steps)[3], uint32_t n)
{
	wr(V_FORCE_HCS, rd(V_FORCE_HCS) & ~(MPHY_APB_EN | UNIPRO_MCLK_EN));
	for (uint32_t i = 0; i < n; i++) {
		if (steps[i][2] == 2) {
			zh8_spin(steps[i][1]);
			continue;
		}
		wr(PMA + steps[i][0], steps[i][1]);
		if (steps[i][2] == 1) {
			wr(PMA + PMA_LANE + steps[i][0], steps[i][1]);
		}
	}
	(void)rd(PMA);
	wr(V_FORCE_HCS, rd(V_FORCE_HCS) | MPHY_APB_EN);
}

/* DME_HIBERNATE_ENTER (0x17) or _EXIT (0x18): true once the controller says it is done and well */
static bool
zh8_uic(uint32_t cmd, uint32_t done)
{
	uint32_t i;

	for (i = 0; i < 1000 && !(rd(R_HCS) & HCS_UCRDY); i++) {
		zh8_spin(1);
	}
	wr(R_IS, IS_UHXS | IS_UHES | IS_UCCS);
	wr(R_UICARG1, 0);
	wr(R_UICARG2, 0);
	wr(R_UICARG3, 0);
	__builtin_arm_dsb(0xF);
	wr(R_UICCMD, cmd);
	for (i = 0; i < 50000 && !(rd(R_IS) & done); i++) {
		zh8_spin(2);
	}
	const uint32_t is = rd(R_IS), hcs = rd(R_HCS);
	wr(R_IS, IS_UHXS | IS_UHES | IS_UCCS);
	if (!(is & done) || ((hcs >> 8) & 7) != 1) {
		printf("zufs: hibernation command %x: IS %x HCS %x result %x\n", cmd, is, hcs, rd(R_UICARG2));
		return false;
	}
	return true;
}

static void
zh8_leave(void)
{
	static const uint16_t steps[][3] = {    /* register, value, 1: both lanes, 2: wait VALUE us */
		{ 0x000, 0x11, 0 }, { 0, 0x0A, 2 }, { 0x9F4, 0x00, 1 }, { 0xA00, 0x30, 1 }, { 0xB64, 0x32, 1 }, { 0xB64, 0x22, 1 },
	};
	const uint64_t t0 = mach_absolute_time();
	const uint32_t ie = rd(R_IE);
	bool ok = false;

	zh8_moving = true;
	wr(R_IE, 0);
	wr(V_CLKSTOP, rd(V_CLKSTOP) & ~CLK_STOP_ALL);
	zh8_spin(10);
	zh8_phy(steps, sizeof(steps) / sizeof(steps[0]));
	for (uint32_t k = 0; k < 3 && !ok; k++) {
		ok = zh8_uic(0x18, IS_UHXS);
	}
	wr(R_IE, ie);
	if (!ok || (rd(R_HCS) & HCS_READY) != HCS_READY) {
		panic("zufs: the storage link does not leave hibernation (HCS %x)", rd(R_HCS));
	}
	const uint64_t now = mach_absolute_time();
	zh8_in = false;
	zh8_moving = false;
	zh8_time += t0 - zh8_entered_at;
	zh8_exit_time += now - t0;
	zh8_exit_worst = MAX(zh8_exit_worst, now - t0);
}

static void
zh8_enter(void)
{
	static const uint16_t steps[][3] = {
		{ 0x9F4, 0x08, 1 }, { 0xA00, 0x3A, 1 }, { 0x000, 0x51, 0 }, { 0xB64, 0x30, 1 }, { 0xB64, 0x33, 1 },
	};
	const uint64_t t0 = mach_absolute_time();
	const uint32_t ie = rd(R_IE);

	if (rd(R_UTRLDBR) != 0) {
		return;
	}
	zh8_moving = true;
	wr(R_IE, 0);
	if (!zh8_uic(0x17, IS_UHES)) {
		zh8_failed = true;
		zh8_moving = false;
		printf("zufs: the link does not hibernate: off\n");
		(void)zh8_uic(0x18, IS_UHXS);
		wr(R_IE, ie);
		return;
	}
	zh8_phy(steps, sizeof(steps) / sizeof(steps[0]));
	zh8_spin(50);                              /* (the device's reference clock gating wait) */
	wr(V_CLKSTOP, rd(V_CLKSTOP) | CLK_STOP_ALL);
	wr(R_IE, ie);
	zh8_in = true;
	zh8_moving = false;
	zh8_n++;
	zh8_entered_at = mach_absolute_time();
	zh8_enter_worst = MAX(zh8_enter_worst, zh8_entered_at - t0);
}

/* armed when the last slot is given back; looks again while there is traffic, stops once hibernating */
static void
zh8_arm(void)
{
	uint64_t deadline;

	clock_interval_to_deadline(ZH8_IDLE_MS, NSEC_PER_MSEC, &deadline);
	zh8_armed = true;
	thread_call_enter_delayed(zh8_call, deadline);
}

static void
zh8_idle(__unused void *a, __unused void *b)
{
	uint64_t span;

	nanoseconds_to_absolutetime((ZH8_IDLE_MS - 2) * NSEC_PER_MSEC, &span);
	lck_mtx_lock(zufs_mtx);
	zh8_armed = false;
	if (zh8_on && !zh8_failed && !zh8_in && zufs_busy == 0) {
		if (mach_absolute_time() - zh8_idle_since >= span) {
			zh8_enter();
		} else {
			zh8_arm();
		}
	}
	lck_mtx_unlock(zufs_mtx);
}

/* the system goes to sleep: the last processor, interrupts off, no thread runs any more (osfmk/arm64/psci_smp.c) */
bool hakios_ufs_sleep(void);
bool
hakios_ufs_sleep(void)
{
	if (zh8_on && !zh8_failed && !zh8_in && !zh8_moving && zufs_busy == 0) {
		zh8_enter();
	}
	return zh8_in;
}

static int
zh8_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[256], in[4] = "";
	uint64_t in_us, exit_us, worst_us, enter_us, up_us;

	if (zh8_call == NULL) {
		return ENXIO;                   /* (the driver did not start) */
	}
	if (req->newptr != USER_ADDR_NULL) {
		int err = SYSCTL_IN(req, in, MIN(req->newlen, sizeof(in) - 1));

		if (err != 0) {
			return err;
		}
		lck_mtx_lock(zufs_mtx);
		zh8_on = in[0] == '1' || in[0] == 1;
		if (!zh8_on && zh8_in) {
			zh8_leave();
		} else if (zh8_on && !zh8_in && !zh8_armed && zufs_busy == 0) {
			zh8_arm();
		}
		lck_mtx_unlock(zufs_mtx);
		return 0;
	}
	lck_mtx_lock(zufs_mtx);
	const uint64_t now = mach_absolute_time();
	absolutetime_to_nanoseconds(zh8_time + (zh8_in ? now - zh8_entered_at : 0), &in_us);
	absolutetime_to_nanoseconds(zh8_n ? zh8_exit_time / zh8_n : 0, &exit_us);
	absolutetime_to_nanoseconds(zh8_exit_worst, &worst_us);
	absolutetime_to_nanoseconds(zh8_enter_worst, &enter_us);
	absolutetime_to_nanoseconds(now, &up_us);
	const int n = scnprintf(buf, sizeof(buf), "%s%s%s, %llu times, %llu s of %llu; leaving takes %llu us (worst %llu), entering at worst "
	    "%llu", zh8_on ? "on" : "off", zh8_failed ? " (failed)" : "", zh8_in ? ", hibernating" : "", zh8_n, in_us / NSEC_PER_SEC,
	    up_us / NSEC_PER_SEC, exit_us / 1000, worst_us / 1000, enter_us / 1000);
	lck_mtx_unlock(zufs_mtx);
	return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, ufs_h8, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, zh8_sysctl, "A",
    "the storage link hibernates when idle (1/0)");

static uint32_t
slot_take(void)
{
	uint32_t s;

	uint64_t t0 = mach_absolute_time();
	bool waited = false;

	lck_mtx_lock(zufs_mtx);
	while (zufs_busy == SLOTS_ALL) {
		zufs_waits++;
		waited = true;
		(void)lck_mtx_sleep(zufs_mtx, LCK_SLEEP_DEFAULT, (event_t)&zufs_busy, THREAD_UNINT);
	}
	if (waited) {
		uint64_t ns;
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
		if (ns / 1000 > zufs_slot_wait_worst_us) {
			zufs_slot_wait_worst_us = ns / 1000;
		}
	}
	s = (uint32_t)__builtin_ctz(~zufs_busy);
	zufs_busy |= 1u << s;
	if (zh8_in) {
		zh8_leave();
	}
	lck_mtx_unlock(zufs_mtx);
	return s;
}

static void
slot_give(uint32_t s)
{
	lck_mtx_lock(zufs_mtx);
	zufs_busy &= ~(1u << s);
	if (zufs_busy == 0 && zh8_on && !zh8_failed) {
		zh8_idle_since = mach_absolute_time();
		if (!zh8_armed) {
			zh8_arm();
		}
	}
	lck_mtx_unlock(zufs_mtx);
	wakeup((caddr_t)&zufs_busy);
}

/*
 * Completion. The controller raises its interrupt (UTRCS, IS bit 0; aggregation off) when a command finishes; the
 * handler acknowledges it and wakes the thread whose slot's doorbell bit dropped. The issuer sleeps meanwhile: no
 * processor is spent waiting, and nothing depends on the issuer being given a processor again and again to look.
 * (It used to poll: 64 reads, then delay(20) a look, which blocks on a timer here: in the boot storm, every core
 * busy, a waiter starved between looks and commands of 16 KB "took" 0.5-2 s, one write long enough to time out.)
 * A sleep lasts at most 100 ms before the doorbell is read again, so a lost interrupt costs 100 ms, counted ("late").
 * Where the caller cannot sleep (interrupts or preemption off, or boot-arg zufs_irq=0) it is polled as before.
 */
#define UFS_INTID   498u                /* SPI 0x1d2 of DT ufs@13200000, level high (WinOnP8's DSDT: GSIV 498) */
#define IS_UTRCS    (1u << 0)
#define IE_UTRCE    (1u << 0)
static bool zufs_irq_on;
static volatile uint32_t zufs_waiting;          /* slots whose issuer may be asleep on zufs_slot_ev[slot] */
static uint8_t zufs_slot_ev[32];
static volatile uint64_t zufs_done_at[32];      /* when the interrupt saw slot's command done (mach time) */
static uint64_t zufs_irqs, zufs_sleeps, zufs_late, zufs_polled, zufs_cmds, zufs_worst_us;

static void
zufs_interrupt(__unused void *context, __unused uint32_t intid)
{
	uint32_t done;

	wr(R_IS, rd(R_IS));                     /* write one to clear: the level goes down */
	zufs_irqs++;
	done = os_atomic_load(&zufs_waiting, acquire) & ~rd(R_UTRLDBR);
	if (done != 0) {
		uint64_t at = mach_absolute_time();

		while (done != 0) {
			uint32_t k = (uint32_t)__builtin_ctz(done);

			if (zufs_done_at[k] == 0) {
				zufs_done_at[k] = at;
			}
			thread_wakeup((event_t)&zufs_slot_ev[k]);
			done &= done - 1;
		}
	}
}

/* Until slot s's command is done (its doorbell bit drops): 0, or ETIMEDOUT after limit_ms. */
static int
zufs_wait(uint32_t s, uint32_t limit_ms, uint64_t started)
{
	const uint32_t bit = 1u << s;
	uint64_t limit, step, now;
	bool can_sleep = zufs_irq_on && ml_get_interrupts_enabled() && preemption_enabled();
	int error = 0;

	nanoseconds_to_absolutetime((uint64_t)limit_ms * NSEC_PER_MSEC, &limit);
	nanoseconds_to_absolutetime(100 * NSEC_PER_MSEC, &step);
	for (uint32_t i = 0; i < 16 && (rd(R_UTRLDBR) & bit); i++) {
	}
	if (can_sleep) {
		zufs_done_at[s] = 0;
		os_atomic_or(&zufs_waiting, bit, release);
	}
	while (rd(R_UTRLDBR) & bit) {
		now = mach_absolute_time();
		if (now - started > limit) {
			error = ETIMEDOUT;
			break;
		}
		if (!can_sleep) {
			zufs_polled++;
			delay(20);
			continue;
		}
		assert_wait_deadline((event_t)&zufs_slot_ev[s], THREAD_UNINT, now + step);
		if (!(rd(R_UTRLDBR) & bit)) {
			clear_wait(current_thread(), THREAD_AWAKENED);
			break;
		}
		zufs_sleeps++;
		if (thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT && !(rd(R_UTRLDBR) & bit)) {
			if (zufs_late++ < 8) {
				printf("zufs: slot %u done, its interrupt not seen within 100 ms (is %x ie %x)\n", s, rd(R_IS), rd(R_IE));
			}
		}
	}
	if (can_sleep) {
		os_atomic_andnot(&zufs_waiting, bit, release);
	}
	{
		uint64_t ns, n = os_atomic_inc_orig(&zufs_cmds, relaxed);

		absolutetime_to_nanoseconds(mach_absolute_time() - started, &ns);
		if (ns / 1000 > zufs_worst_us) {
			zufs_worst_us = ns / 1000;
		}
		if (n > 0 && (n % 50000) == 0) {
			printf("zufs: %llu commands: %llu interrupts, %llu slept, %llu late, %llu polled; worst %llu us; %llu waits "
			    "for a free slot, worst %llu us\n", n, zufs_irqs, zufs_sleeps, zufs_late, zufs_polled, zufs_worst_us,
			    zufs_waits, zufs_slot_wait_worst_us);
		}
	}
	return error;
}

/* READ(10) of n blocks (n * 4096 <= 256 KB) from LBA lba of LUN 0 into dst; 0 or an errno. Slot s is the caller's. */
/*
 * The controller is I/O-coherent (DT dma-coherent; ABL sets sysreg_ufs 0x13020710 = 0x13; WinOnP8 p8ufs reads 1.1-1.5
 * GB/s straight into Windows' buffers): a read goes straight into the caller's pages, its PRDT built from their
 * physical addresses, one entry a 4 KB page: zuma's controller takes every entry for 4096 bytes whatever its count
 * says (boot v1: a buffer at ...280 read wrong from byte 3456 on), so only a 4 KB-aligned buffer goes straight; any
 * other (or one not mapped) goes
 * through the slot's bounce buffer (non-cacheable: copying out of it ran at 83 MB/s, boot u1). Boot-arg zufs_direct=0:
 * every read bounced.
 */
static uint32_t zufs_direct = 1;
static uint64_t zufs_bounced;

static int xfer_slot(uint32_t s, uint64_t lba, uint32_t n, uint8_t *dst, int write);

static int
read_slot(uint32_t s, uint64_t lba, uint32_t n, uint8_t *dst)
{
	return xfer_slot(s, lba, n, dst, 0);
}

/* WRITE(10) of n blocks from src, always through the slot's bounce buffer (only the data volume's partition) */
static int
write_slot(uint32_t s, uint64_t lba, uint32_t n, const uint8_t *src)
{
	return xfer_slot(s, lba, n, (uint8_t *)(uintptr_t)src, 1);
}

/* SYNCHRONIZE CACHE(10) on LUN 0: makes all completed cached writes durable on flash (called on DKIOCSYNCHRONIZE) */
static int
zufs_sync(void)
{
	uint32_t s = slot_take();
	volatile uint8_t *u = ucd(s);
	volatile uint32_t *d = utrd(s);
	uint64_t ucd_pa = WS_PHYS + WS_UCD + UCD_SZ * s;
	uint32_t i, ocs, status;

	for (i = 0; i < UCD_PRDT; i += 8) {
		*(volatile uint64_t *)(u + i) = 0;
	}
	u[0] = 0x01;                            /* COMMAND UPIU */
	u[1] = 0x00;                            /* no data, simple */
	u[2] = 0;                               /* LUN 0 */
	u[3] = (uint8_t)s;                      /* task tag */
	u[16] = 0x35;                           /* SYNCHRONIZE CACHE(10) */

	d[0] = (1u << 28) | (1u << 24);         /* UTP command, no data transfer, interrupt */
	d[1] = 0;
	d[2] = 0x0F;                            /* OCS: invalid until the controller writes it */
	d[3] = 0;
	d[4] = (uint32_t)ucd_pa;
	d[5] = (uint32_t)(ucd_pa >> 32);
	d[6] = ((UCD_RSP / 4) << 16) | (512 / 4);
	d[7] = ((UCD_PRDT / 4) << 16) | 0;
	__builtin_arm_dsb(0xF);

	boolean_t istate = ml_set_interrupts_enabled(FALSE);
	wr(R_UTRLDBR, 1u << s);
	ml_set_interrupts_enabled(istate);

	if (zufs_wait(s, 30000, mach_absolute_time()) != 0) {
		wr(R_UTRLCLR, ~(1u << s));
		printf("zufs: SYNCHRONIZE CACHE(10) timed out, is %x\n", rd(R_IS));
		zufs_errors++;
		slot_give(s);
		return EIO;
	}
	wr(R_UTRLCNR, 1u << s);
	__builtin_arm_dsb(0xF);
	ocs = d[2] & 0xFF;
	status = u[UCD_RSP + 6];
	slot_give(s);
	if (ocs != 0 || u[UCD_RSP + 5] != 0 || status != 0) {
		printf("zufs: SYNCHRONIZE CACHE(10): ocs %x response %x status %x\n", ocs, u[UCD_RSP + 5], status);
		zufs_errors++;
		return EIO;
	}
	zufs_flushes++;
	return 0;
}

static int
xfer_slot(uint32_t s, uint64_t lba, uint32_t n, uint8_t *dst, int write)
{
	volatile uint8_t *u = ucd(s);
	volatile uint32_t *d = utrd(s);
	volatile uint32_t *prdt = (volatile uint32_t *)(u + UCD_PRDT);
	uint64_t ucd_pa = WS_PHYS + WS_UCD + UCD_SZ * s, bb_pa = WS_PHYS + WS_BOUNCE + BOUNCE_SZ * s;
	uint32_t len = n * BS, i, ocs, status;
	uint64_t deadline, now;

	uint32_t entries = 0;
	bool direct = false;

	if (n == 0 || len > BOUNCE_SZ || lba > 0xFFFFFFFFull) {
		return EINVAL;
	}
	if (!write && zufs_direct && ((uintptr_t)dst & (BS - 1)) == 0) {
		uint32_t off = 0;
		direct = true;
		while (off < len) {
			uint64_t pa = kvtophys((vm_offset_t)(dst + off));
			uint32_t piece = BS - (uint32_t)(pa & (BS - 1));
			if (pa == 0 || entries >= (UCD_SZ - UCD_PRDT) / 16) {
				direct = false;
				break;
			}
			if (piece > len - off) {
				piece = len - off;
			}
			prdt[4 * entries + 0] = (uint32_t)pa;
			prdt[4 * entries + 1] = (uint32_t)(pa >> 32);
			prdt[4 * entries + 2] = 0;
			prdt[4 * entries + 3] = piece - 1;
			entries++;
			off += piece;
		}
	}
	if (!direct) {
		for (i = 0; i < n; i++) {
			uint64_t pa = bb_pa + (uint64_t)i * BS;
			prdt[4 * i + 0] = (uint32_t)pa;
			prdt[4 * i + 1] = (uint32_t)(pa >> 32);
			prdt[4 * i + 2] = 0;
			prdt[4 * i + 3] = BS - 1;
		}
		entries = n;
		zufs_bounced++;
		if (write) {
			memcpy((void *)(uintptr_t)bounce(s), dst, len);
			__builtin_arm_dsb(0xF);
		}
	} else {
		/* (no dirty line of the buffer may be written back over what the controller puts there) */
		hakios_cache_flush((uintptr_t)dst, (uintptr_t)dst + len);
	}
	for (i = 0; i < UCD_PRDT; i += 8) {
		*(volatile uint64_t *)(u + i) = 0;
	}
	u[0] = 0x01;                            /* COMMAND UPIU */
	u[1] = write ? 0x20 : 0x40;             /* W or R, simple */
	u[2] = 0;                               /* LUN 0 */
	u[3] = (uint8_t)s;                      /* task tag */
	u[12] = (uint8_t)(len >> 24); u[13] = (uint8_t)(len >> 16); u[14] = (uint8_t)(len >> 8); u[15] = (uint8_t)len;
	u[16] = write ? 0x2A : 0x28;            /* WRITE(10) or READ(10) */
	u[17] = (write && zufs_fua) ? 0x08 : 0; /* cached write by default; DKIOCSYNCHRONIZE issues SYNCHRONIZE CACHE(10) */
	u[18] = (uint8_t)(lba >> 24); u[19] = (uint8_t)(lba >> 16); u[20] = (uint8_t)(lba >> 8); u[21] = (uint8_t)lba;
	u[23] = (uint8_t)(n >> 8); u[24] = (uint8_t)n;

	d[0] = (1u << 28) | (write ? 0x02000000u : 0x04000000u) | (1u << 24);   /* UTP command, data direction, interrupt */
	d[1] = 0;
	d[2] = 0x0F;                            /* OCS: invalid until the controller writes it */
	d[3] = 0;
	d[4] = (uint32_t)ucd_pa;
	d[5] = (uint32_t)(ucd_pa >> 32);
	d[6] = ((UCD_RSP / 4) << 16) | (512 / 4);
	d[7] = ((UCD_PRDT / 4) << 16) | entries;
	__builtin_arm_dsb(0xF);

	boolean_t istate = ml_set_interrupts_enabled(FALSE);
	wr(R_UTRLDBR, 1u << s);
	ml_set_interrupts_enabled(istate);

	/* 30 s, as Linux gives a SCSI command of a UFS device; one that takes more than half a second is said */
	uint64_t started = mach_absolute_time(), slow;
	nanoseconds_to_absolutetime(500ull * 1000 * 1000, &slow);
	if (zufs_wait(s, 30000, started) != 0) {
		wr(R_UTRLCLR, ~(1u << s));
		printf("zufs: %s lba %llu x %u timed out, is %x\n", write ? "WRITE(10)" : "READ(10)", lba, n, rd(R_IS));
		zufs_errors++;
		return EIO;
	}
	wr(R_UTRLCNR, 1u << s);
	__builtin_arm_dsb(0xF);
	if ((now = mach_absolute_time()) - started > slow) {
		uint64_t ns;
		absolutetime_to_nanoseconds(now - started, &ns);
		uint64_t dev_ns = 0;
		if (zufs_done_at[s] > started) {
			absolutetime_to_nanoseconds(zufs_done_at[s] - started, &dev_ns);
		}
		printf("zufs: %s lba %llu x %u took %llu ms: the device %llu ms (0: done before the sleep), then %llu ms "
		    "until this thread ran\n", write ? "WRITE(10)" : "READ(10)", lba, n, ns / 1000000, dev_ns / 1000000,
		    dev_ns ? (ns - dev_ns) / 1000000 : 0);
	}
	ocs = d[2] & 0xFF;
	status = u[UCD_RSP + 6];
	if (ocs != 0 || u[UCD_RSP + 5] != 0 || status != 0) {
		printf("zufs: %s lba %llu x %u: ocs %x response %x status %x\n", write ? "WRITE(10)" : "READ(10)", lba, n, ocs, u[UCD_RSP + 5], status);
		zufs_errors++;
		return EIO;
	}
	if (write) {
		zufs_writes++;
		return 0;
	}
	if (!direct) {
		memcpy(dst, (const void *)(uintptr_t)bounce(s), len);
	} else {
		/* (nor a line fetched while it was being written be read instead of it, should the controller not snoop) */
		hakios_cache_flush((uintptr_t)dst, (uintptr_t)dst + len);
	}
	zufs_reads++;
	zufs_bytes += len;
	return 0;
}

static int
zufs_read(uint64_t lba, uint64_t n, uint8_t *dst)
{
	uint32_t s = slot_take();
	int error = 0;

	while (n != 0 && error == 0) {
		uint32_t k = n > BOUNCE_SZ / BS ? BOUNCE_SZ / BS : (uint32_t)n;
		error = read_slot(s, lba, k, dst);
		lba += k;
		n -= k;
		dst += (size_t)k * BS;
	}
	slot_give(s);
	return error;
}

static int
zufs_write(uint64_t lba, uint64_t n, const uint8_t *src)
{
	uint32_t s = slot_take();
	int error = 0;

	while (n != 0 && error == 0) {
		uint32_t k = n > BOUNCE_SZ / BS ? BOUNCE_SZ / BS : (uint32_t)n;
		error = write_slot(s, lba, k, src);
		lba += k;
		n -= k;
		src += (size_t)k * BS;
	}
	slot_give(s);
	return error;
}

static inline bool
zufs_writable(uint32_t m)
{
	return zufs_write_ok && m == zufs_var_minor;
}

/* ---- the block devices ---- */

static int
zufs_open(dev_t dev, int flags, __unused int devtype, __unused proc_t p)
{
	if ((uint32_t)minor(dev) >= nzparts) {
		return ENXIO;
	}
	return (flags & FWRITE) && !zufs_writable((uint32_t)minor(dev)) ? EROFS : 0;
}

static int
zufs_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static void
zufs_strategy(buf_t bp)
{
	uint32_t m = (uint32_t)minor(buf_device(bp));
	uint64_t off, count = buf_count(bp), end;
	caddr_t va;
	int error = 0;

	buf_setresid(bp, (uint32_t)count);
	if (m >= nzparts) {
		error = ENXIO;
	} else if (!(buf_flags(bp) & B_READ)) {
		off = (uint64_t)buf_blkno(bp) * BS;
		if (!zufs_writable(m)) {
			error = EROFS;
		} else if ((count & (BS - 1)) != 0 || off + count > zparts[m].count * BS) {
			error = EINVAL;
		} else if (count != 0 && buf_map(bp, &va) == 0) {
			error = zufs_write(zparts[m].first + off / BS, count / BS, (const uint8_t *)va);
			(void)buf_unmap(bp);
			if (error == 0) {
				buf_setresid(bp, 0);
			}
		} else if (count != 0) {
			error = EIO;
		} else {
			buf_setresid(bp, 0);
		}
	} else {
		off = (uint64_t)buf_blkno(bp) * BS;
		end = zparts[m].count * BS;
		if (off >= end) {
			error = off == end ? 0 : EINVAL;
			count = 0;
		} else if (off + count > end) {
			count = end - off;
		}
		if (count != 0 && buf_map(bp, &va) == 0) {
			uint64_t whole = count & ~(uint64_t)(BS - 1);
			if (whole != 0) {
				error = zufs_read(zparts[m].first + off / BS, whole / BS, (uint8_t *)va);
			}
			if (error == 0 && whole != count) {      /* a tail of less than a block */
				static uint8_t tail[BS];
				static lck_mtx_t *tail_mtx;
				if (tail_mtx == NULL) {
					tail_mtx = lck_mtx_alloc_init(zufs_grp, LCK_ATTR_NULL);
				}
				lck_mtx_lock(tail_mtx);
				error = zufs_read(zparts[m].first + (off + whole) / BS, 1, tail);
				if (error == 0) {
					memcpy(va + whole, tail, (size_t)(count - whole));
				}
				lck_mtx_unlock(tail_mtx);
			}
			(void)buf_unmap(bp);
			if (error == 0) {
				buf_setresid(bp, (uint32_t)(buf_count(bp) - count));
			}
		} else if (count != 0) {
			error = EIO;
		}
	}
	if (error != 0) {
		static uint32_t failed;
		uint32_t n = os_atomic_inc_orig(&failed, relaxed);

		if (n < 32 || (n % 256) == 0) {
			printf("zufs: %s of %llu bytes at block %lld of %s failed: %d\n", (buf_flags(bp) & B_READ) ? "read" : "write",
			    (unsigned long long)buf_count(bp), (long long)buf_blkno(bp), m < nzparts ? zparts[m].name : "?", error);
		}
		buf_seterror(bp, error);
	}
	buf_biodone(bp);
}

static int
zufs_ioctl(dev_t dev, u_long cmd, caddr_t data, __unused int flag, __unused proc_t p)
{
	uint32_t m = (uint32_t)minor(dev);

	if (m >= nzparts) {
		return ENXIO;
	}
	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*(uint32_t *)data = BS;
		return 0;
	case DKIOCSETBLOCKSIZE:
		return *(uint32_t *)data == BS ? 0 : EINVAL;
	case DKIOCGETBLOCKCOUNT:
		*(uint64_t *)data = zparts[m].count;
		return 0;
	case DKIOCGETMAXBLOCKCOUNTREAD:
	case DKIOCGETMAXBYTECOUNTREAD:
		*(uint64_t *)data = cmd == DKIOCGETMAXBLOCKCOUNTREAD ? 256 : 1024 * 1024;
		return 0;
	case DKIOCISWRITABLE:
		*(uint32_t *)data = zufs_writable(m) ? 1 : 0;
		return 0;
	case DKIOCSYNCHRONIZE:
		return (zufs_writable(m) && !zufs_fua) ? zufs_sync() : 0;
	case DKIOCGETMAXBLOCKCOUNTWRITE:
		*(uint64_t *)data = 256;
		return 0;
	case DKIOCGETMAXBYTECOUNTWRITE:
		*(uint64_t *)data = 1024 * 1024;
		return 0;
	case DKIOCGETMAXSEGMENTCOUNTWRITE:
		*(uint64_t *)data = 256;
		return 0;
	case DKIOCGETMAXSEGMENTCOUNTREAD:
		*(uint64_t *)data = 256;
		return 0;
	}
	return ENOTTY;
}

static int
zufs_psize(dev_t dev)
{
	return (uint32_t)minor(dev) < nzparts ? (int)BS : -1;
}

static const struct bdevsw zufs_bdevsw = {
	.d_open     = zufs_open,
	.d_close    = zufs_close,
	.d_strategy = zufs_strategy,
	.d_ioctl    = zufs_ioctl,
	.d_dump     = eno_dump,
	.d_psize    = zufs_psize,
	.d_type     = D_DISK,
};

/*
 * The character device of the data volume's partition (/dev/rufs_darwin_var, what init writes the empty container
 * through): whole blocks only, through a kernel buffer and uiomove (the kernel may not touch user memory itself).
 */
static uint8_t *zufs_cbuf;
static lck_mtx_t *zufs_cmtx;

static int
zufs_crw(dev_t dev, struct uio *uio, int write)
{
	uint32_t m = (uint32_t)minor(dev);
	int error = 0;

	if (m >= nzparts || zufs_cbuf == NULL) {
		return ENXIO;
	}
	if (write && !zufs_writable(m)) {
		return EROFS;
	}
	if (uio_offset(uio) < 0 || (uio_offset(uio) & (BS - 1)) != 0 || (uio_resid(uio) & (BS - 1)) != 0) {
		return EINVAL;
	}
	lck_mtx_lock(zufs_cmtx);
	while (error == 0 && uio_resid(uio) > 0) {
		uint64_t at = (uint64_t)uio_offset(uio) / BS, n = (uint64_t)uio_resid(uio) / BS;
		if (at >= zparts[m].count) {
			break;
		}
		if (n > BOUNCE_SZ / BS) {
			n = BOUNCE_SZ / BS;
		}
		if (n > zparts[m].count - at) {
			n = zparts[m].count - at;
		}
		if (write) {
			error = uiomove((caddr_t)zufs_cbuf, (int)(n * BS), uio);
			if (error == 0) {
				error = zufs_write(zparts[m].first + at, n, zufs_cbuf);
			}
			if (error == 0 && !zufs_fua) {
				error = zufs_sync();
			}
		} else {
			error = zufs_read(zparts[m].first + at, n, zufs_cbuf);
			if (error == 0) {
				error = uiomove((caddr_t)zufs_cbuf, (int)(n * BS), uio);
			}
		}
	}
	lck_mtx_unlock(zufs_cmtx);
	return error;
}

static int
zufs_cread(dev_t dev, struct uio *uio, __unused int flag)
{
	return zufs_crw(dev, uio, 0);
}

static int
zufs_cwrite(dev_t dev, struct uio *uio, __unused int flag)
{
	return zufs_crw(dev, uio, 1);
}

static int
zufs_copen(dev_t dev, int flags, int devtype, proc_t p)
{
	return zufs_open(dev, flags, devtype, p);
}

static const struct cdevsw zufs_cdevsw = {
	.d_open       = zufs_copen,
	.d_close      = zufs_close,
	.d_read       = zufs_cread,
	.d_write      = zufs_cwrite,
	.d_ioctl      = zufs_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = D_DISK,
};

/* One 4 KB block of the partition NAME, read only (zuma_usf.c: Google's "persist"); BLOCKS, if asked for, how many it has. */
int
hakios_zufs_read_block(const char *name, uint64_t block, uint8_t *dst, uint64_t *blocks)
{
	for (uint32_t i = 0; i < nzparts; i++) {
		if (strcmp(zparts[i].name, name) == 0) {
			if (blocks != NULL) {
				*blocks = zparts[i].count;
			}
			return block < zparts[i].count ? zufs_read(zparts[i].first + block, 1, dst) : EINVAL;
		}
	}
	return ENOENT;
}

/* ---- the partition tables ---- */

static uint8_t gpt_buf[BS * 8];

/* Partitions of the GPT at block base (LBA base + 1: the header); names with prefix, at most one level deep. */
static void
gpt_scan(uint64_t base, uint64_t limit, int depth)
{
	uint64_t entries_lba, i;
	uint32_t nent, esz, per_block;

	if (zufs_read(base + 1, 1, gpt_buf) != 0 || memcmp(gpt_buf, "EFI PART", 8) != 0) {
		printf("zufs: no GPT at block %llu\n", base + 1);
		return;
	}
	entries_lba = *(uint64_t *)(void *)(gpt_buf + 72);
	nent = *(uint32_t *)(void *)(gpt_buf + 80);
	esz = *(uint32_t *)(void *)(gpt_buf + 84);
	if (esz < 128 || esz > BS || nent > 256) {
		return;
	}
	per_block = BS / esz;
	for (i = 0; i < nent; i++) {
		uint8_t *e;
		uint64_t first, last;
		char name[36];
		uint32_t k;

		if (i % per_block == 0 && zufs_read(base + entries_lba + i / per_block, 1, gpt_buf) != 0) {
			return;
		}
		e = gpt_buf + (i % per_block) * esz;
		first = *(uint64_t *)(void *)(e + 32);
		last = *(uint64_t *)(void *)(e + 40);
		if (first == 0 || last < first || base + last >= limit) {
			continue;
		}
		for (k = 0; k < sizeof(name) - 1 && e[56 + 2 * k] != 0; k++) {
			char c = (char)e[56 + 2 * k];
			name[k] = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' ||
			    c == '-' ? c : '_';
		}
		name[k] = 0;
		if (nzparts < MAX_PARTS) {
			struct zpart *z = &zparts[nzparts++];
			strlcpy(z->name, name, sizeof(z->name));
			z->first = base + first;
			z->count = last - first + 1;
		}
		if (depth == 0 && strcmp(name, "userdata") == 0) {
			uint32_t saved = nzparts;
			uint8_t keep[BS];
			zparts_userdata_first = base + first;
			zparts_userdata_end = base + last + 1;
			memcpy(keep, gpt_buf, BS);
			gpt_scan(base + first, base + last + 1, 1);    /* the port's GPT inside userdata */
			if (nzparts != saved) {
				printf("zufs: %u partitions inside userdata\n", nzparts - saved);
			}
			memcpy(gpt_buf, keep, BS);
		}
	}
}

void hakios_zuma_ufs_init(void);

void
hakios_zuma_ufs_init(void)
{
	uint32_t on = 1, cap, i;
	uint64_t utrl, last_lba;

	if (PE_parse_boot_argn("zufs", &on, sizeof(on)) && on == 0) {
		return;
	}
	(void)PE_parse_boot_argn("zufs_direct", &zufs_direct, sizeof(zufs_direct));
	/* the workspace is RAM outside the kernel's window: Normal non-cacheable (osfmk/arm/pmap/pmap.c, VM_WIMG_WCOMB) */
	if (hakios_normal_nc_hi == 0) {
		hakios_normal_nc_lo = WS_PHYS;
		hakios_normal_nc_hi = WS_PHYS + WS_SIZE;
	} else if (!(WS_PHYS >= hakios_normal_nc_lo && WS_PHYS + WS_SIZE <= hakios_normal_nc_hi)) {
		printf("zufs: the Normal non-cacheable range is taken (%llx-%llx): not started\n",
		    hakios_normal_nc_lo, hakios_normal_nc_hi);
		return;
	}
	hc = (volatile uint8_t *)ml_io_map(HC_PHYS, 0x8000);
	ws = (volatile uint8_t *)ml_io_map_unmappable(WS_PHYS, WS_SIZE, VM_WIMG_WCOMB);
	if (hc == NULL || ws == NULL) {
		printf("zufs: no mapping\n");
		return;
	}
	cap = rd(R_CAP);
	utrl = rd(R_UTRLBA) | (uint64_t)rd(R_UTRLBAU) << 32;
	printf("zufs: cap %x hce %x hcs %x utrl %llx rsr %x dbr %x\n", cap, rd(R_HCE), rd(R_HCS), utrl, rd(R_UTRLRSR),
	    rd(R_UTRLDBR));
	if (!(rd(R_HCE) & 1) || (rd(R_HCS) & HCS_READY) != HCS_READY || !(rd(R_UTRLRSR) & 1) ||
	    utrl != WS_PHYS + WS_UTRL || (cap & 0x1F) + 1 < UFS_SLOTS || rd(R_UTRLDBR) != 0) {
		printf("zufs: the controller is not as the UEFI leaves it (UFS_NATIVE=1 build?): not started\n");
		return;
	}
	wr(R_IE, 0);
	wr(R_IS, rd(R_IS));
	wr(R_UTRLCNR, 0xFFFFFFFF);
	wr(R_UTRIACR, 0);
	for (i = 0; i < 32 * 32; i += 4) {
		*(volatile uint32_t *)(ws + WS_UTRL + i) = 0;
	}
	wr(R_TXPRDT, (1u << 31) | 12);
	wr(R_RXPRDT, 12);
	wr(R_NEXUS, 0xFFFFFFFF);

	zufs_grp = lck_grp_alloc_init("zufs", LCK_GRP_ATTR_NULL);
	zufs_mtx = lck_mtx_alloc_init(zufs_grp, LCK_ATTR_NULL);
	{
		/* completion by interrupt (zufs_wait); boot-arg zufs_irq=0: polled */
		uint32_t irq = 1;
		kern_return_t kr = KERN_NOT_SUPPORTED;

		(void)PE_parse_boot_argn("zufs_irq", &irq, sizeof(irq));
		if (irq != 0 && (kr = gic_v3_spi_attach(UFS_INTID, false, zufs_interrupt, NULL)) == KERN_SUCCESS) {
			wr(R_IS, rd(R_IS));
			wr(R_IE, IE_UTRCE);
			zufs_irq_on = true;
		}
		printf("zufs: completion by interrupt %u: %s (%d)\n", UFS_INTID, zufs_irq_on ? "on" : "off, polled", kr);
	}

	/* READ CAPACITY(10) would do; the GPT says enough. LUN 0's last block from the primary header. */
	gpt_scan(0, UINT64_MAX, 0);
	last_lba = 0;
	if (nzparts == 0) {
		printf("zufs: no partitions\n");
		return;
	}
	zufs_bmajor = bdevsw_add(-1, &zufs_bdevsw);
	if (zufs_bmajor < 0) {
		printf("zufs: no block major\n");
		return;
	}
	for (i = 0; i < nzparts; i++) {
		if (devfs_make_node(makedev(zufs_bmajor, i), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "zufs_%s",
		    zparts[i].name) == NULL) {
			continue;               /* the same name twice (_a/_b are not; a name inside userdata may be) */
		}
		if (strcmp(zparts[i].name, "darwinvar") == 0 && zufs_var_minor == UINT32_MAX && zparts[i].first > zparts_userdata_first &&
		    zparts[i].first + zparts[i].count <= zparts_userdata_end) {
			zufs_var_minor = i;
		}
		if (zparts[i].count >= 262144) {   /* 1 GB and up */
			printf("zufs: /dev/zufs_%s: %llu MB at block %llu\n", zparts[i].name, zparts[i].count / 256, zparts[i].first);
		}
	}
	/* the phone's whole flash as "disk0", whose size MobileGestalt says is the phone's (NANDSize(): Settings > General >
	 * About's Capacity, "Zero KB" without it): the GPT's header has LUN 0's last block at 32 */
	if (zufs_read(1, 1, gpt_buf) == 0 && memcmp(gpt_buf, "EFI PART", 8) == 0) {
		uint64_t last = *(uint64_t *)(void *)(gpt_buf + 32);

		hakios_flash_bytes = (last + 1) * 4096;
		(void)hakios_media_publish("disk0", (last + 1) * 4096, 4096, zufs_bmajor, 0);
	}
	(void)PE_parse_boot_argn("zufs_write", &zufs_write_ok, sizeof(zufs_write_ok));
	(void)PE_parse_boot_argn("zufs_fua", &zufs_fua, sizeof(zufs_fua));
	if (zufs_var_minor != UINT32_MAX) {
		int cmajor = cdevsw_add_with_bdev(-1, &zufs_cdevsw, zufs_bmajor);
		zufs_cmtx = lck_mtx_alloc_init(zufs_grp, LCK_ATTR_NULL);
		zufs_cbuf = (uint8_t *)kalloc_data(BOUNCE_SZ, Z_WAITOK);
		if (zufs_write_ok && !zufs_fua && zufs_sync() != 0) {
			printf("zufs: SYNCHRONIZE CACHE(10) failed at init, falling back to FUA\n");
			zufs_fua = 1;
		}
		/* the names init knows the data volume by (init/init.c var_apfs, after board/ufs.c's) */
		(void)devfs_make_node(makedev(zufs_bmajor, zufs_var_minor), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "ufs_darwin_var");
		if (cmajor >= 0) {
			(void)devfs_make_node(makedev(cmajor, zufs_var_minor), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rufs_darwin_var");
		}
		printf("zufs: /dev/ufs_darwin_var (darwinvar, %llu MB at block %llu): %s\n", zparts[zufs_var_minor].count / 256,
		    zparts[zufs_var_minor].first, !zufs_write_ok ? "read only (zufs_write=0)" :
		    zufs_fua ? "takes writes (FUA)" : "takes writes (cached + SYNCHRONIZE CACHE)");
	}
	{   /* how fast: 64 MB from the start of the biggest partition the port owns, if any */
		uint64_t t0 = mach_absolute_time(), ns;
		static uint8_t probe[BOUNCE_SZ] __attribute__((aligned(16384)));
		uint32_t k;
		for (i = 0; i < nzparts && strcmp(zparts[i].name, "darwinfull") != 0; i++) {
		}
		if (i < nzparts) {
			/* the direct path checked against the bounce buffers, at three places, before anything mounts */
			static uint8_t check[BOUNCE_SZ] __attribute__((aligned(16384)));
			static const uint64_t at[3] = { 0, 4096, 500000 };
			uint32_t asked = zufs_direct;
			for (k = 0; asked && k < 3 && at[k] + 64 <= zparts[i].count; k++) {
				zufs_direct = 0;
				int e1 = zufs_read(zparts[i].first + at[k], 64, check);
				zufs_direct = 1;
				int e2 = zufs_read(zparts[i].first + at[k], 64, probe);
				if (e1 == 0 && e2 == 0 && memcmp(check, probe, BOUNCE_SZ) != 0) {
					uint32_t diff = 0, first = BOUNCE_SZ;
					for (uint32_t b = 0; b < BOUNCE_SZ; b++) {
						if (check[b] != probe[b]) {
							diff++;
							first = first < b ? first : b;
						}
					}
					printf("zufs: block %llu: %u bytes differ, the first at %u; bounced %02x%02x%02x%02x direct %02x%02x%02x%02x; "
					    "probe at %llx\n", at[k], diff, first, check[first], check[first + 1], check[first + 2], check[first + 3],
					    probe[first], probe[first + 1], probe[first + 2], probe[first + 3], kvtophys((vm_offset_t)probe));
				}
				if (e1 != 0 || e2 != 0 || memcmp(check, probe, BOUNCE_SZ) != 0) {
					printf("zufs: DIRECT READS DIFFER from the bounced ones at block %llu (%d %d): reads are bounced\n", at[k], e1, e2);
					asked = 0;
				}
			}
			zufs_direct = asked;
			printf("zufs: direct reads %s\n", asked ? "match the bounced ones: on" : "off");
			t0 = mach_absolute_time();
			for (k = 0; k < 256; k++) {
				if (zufs_read(zparts[i].first + (uint64_t)k * 64, 64, probe) != 0) {
					break;
				}
			}
			absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
			printf("zufs: read %u MB in %llu ms (%llu bounced)\n", k / 4, ns / 1000000, zufs_bounced);
		}
	}
	(void)last_lba;
	/* (from here on: the boot's reads above are over) */
	zh8_call = thread_call_allocate_with_options(zh8_idle, NULL, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
	{
		uint32_t h8 = 0;

		(void)PE_parse_boot_argn("ufs_h8", &h8, sizeof(h8));
		zh8_on = zh8_call != NULL && h8 != 0;
	}
	printf("zufs: hibernation when idle: %s; CLKSTOP %x FORCE_HCS %x\n", zh8_on ? "on" : "off", rd(V_CLKSTOP), rd(V_FORCE_HCS));
}

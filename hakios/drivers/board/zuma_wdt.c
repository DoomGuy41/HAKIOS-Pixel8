/*
 * zuma's two watchdogs (Exynos WDT: cluster 0's at 0x10060000, cluster 1's at 0x10070000). Google's bootloader arms
 * them (~105 s); until 2026-12-18 the EL2 monitor reloaded them at every trap (monitor.md M3). Now a kernel thread
 * reloads them every 10 s: a kernel that stops scheduling threads (a hang, a panic that spins) is reset by them, its
 * ramoops log kept (a warm reset).
 *
 * Registers (Linux drivers/watchdog/s3c2410_wdt.c): WTCON +0 (bit 5 enable, bit 0 reset enable), WTDAT +4 (reload
 * value), WTCNT +8 (the counter). A reload: WTCNT = WTDAT. A watchdog the bootloader left off is left off; one left on
 * is re-armed with the bootloader's own values if something turned it off (as the monitor's wdt_rearm).
 *
 * Boot-arg zwdt=0: not fed by XNU (the monitor's MON_WDT=1 then). sysctl kern.hakios.wdt: state; writing 1 stops the
 * feeding (a test of the reset: the phone restarts ~105 s later).
 *
 * Boot-arg zdeadman=MINUTES (test images only, tools/mktest.sh; the monitor's dead man's switch until M5): that long after
 * the start, or after the last sign of life, the phone restarts into fastboot, for tests with nobody at it. sysctl
 * kern.hakios.alive: writing N gives it N minutes from now, 0 turns it off; reading says the minutes left.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void IOSleep(unsigned int milliseconds);

#define WTCON           0x0
#define WTDAT           0x4
#define WTCNT           0x8
#define WTCON_EN        (1u << 5)

static const vm_offset_t wdt_pa[2] = { 0x10060000UL, 0x10070000UL };
static vm_offset_t wdt_va[2];
static uint32_t wdt_con0[2], wdt_dat0[2];
static uint64_t wdt_feeds, wdt_rearms;
static volatile uint32_t wdt_starve;

static inline uint32_t
wrd(int i, uint32_t off)
{
	return *(volatile uint32_t *)(wdt_va[i] + off);
}

static inline void
wwr(int i, uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(wdt_va[i] + off) = v;
}

static void
wdt_feed(void)
{
	for (int i = 0; i < 2; i++) {
		const uint32_t con = wrd(i, WTCON);
		if (con & WTCON_EN) {
			wwr(i, WTCNT, wrd(i, WTDAT));
		} else if (wdt_con0[i] & WTCON_EN) {
			wwr(i, WTDAT, wdt_dat0[i]);
			wwr(i, WTCNT, wdt_dat0[i]);
			wwr(i, WTCON, wdt_con0[i]);
			wdt_rearms++;
			printf("zwdt: watchdog %d was off (WTCON %#x): re-armed as the bootloader set it\n", i, con);
		}
	}
	wdt_feeds++;
}

extern void (*hakios_sleep_feed_hook)(void);     /* osfmk/arm64/loader_return.c: fed while the system sleeps */

extern void hakios_reboot_now(bool fastboot);    /* zuma_reboot.c */
static uint32_t deadman_at;                      /* clock_get_system seconds, 0: off */

static uint32_t
deadman_now(void)
{
	clock_sec_t s;
	clock_usec_t us;

	clock_get_system_microtime(&s, &us);
	return (uint32_t)s + 1;
}

static void
deadman_look(void)
{
	if (deadman_at != 0 && deadman_now() >= deadman_at) {
		printf("zwdt: no sign of life in time (zdeadman): restarting into fastboot\n");
		hakios_reboot_now(true);
		wdt_starve = 1;                 /* (refused: the watchdog resets the phone instead) */
		deadman_at = 0;
	}
}

static int
deadman_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int left = deadman_at != 0 ? ((int)(deadman_at - deadman_now()) + 59) / 60 : 0, changed = 0;
	int err = sysctl_io_number(req, left, sizeof(left), &left, &changed);

	(void)oidp;
	if (err == 0 && changed) {
		deadman_at = left > 0 ? deadman_now() + 60 * (uint32_t)left : 0;
	}
	return err;
}

static void
wdt_thread(__unused void *arg, __unused wait_result_t w)
{
	for (;;) {
		if (!wdt_starve) {
			wdt_feed();
		}
		deadman_look();
		IOSleep(10000);
	}
}

static int
wdt_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[240];
	int n;

	if (wdt_va[0] == 0) {
		return ENODEV;
	}
	if (req->newptr != USER_ADDR_NULL) {
		char in[8] = { 0 };
		int err = SYSCTL_IN(req, in, MIN(req->newlen, sizeof(in) - 1));
		if (err != 0) {
			return err;
		}
		wdt_starve = in[0] == '1' || in[0] == 1;
		printf("zwdt: %s by sysctl\n", wdt_starve ? "NOT FED any more: the watchdog resets the phone" : "fed again");
		return 0;
	}
	n = snprintf(buf, sizeof(buf), "wdt0 WTCON %#x WTDAT %#x WTCNT %#x; wdt1 WTCON %#x WTDAT %#x WTCNT %#x; fed %llu times, "
	    "re-armed %llu%s\n", wrd(0, WTCON), wrd(0, WTDAT), wrd(0, WTCNT), wrd(1, WTCON), wrd(1, WTDAT), wrd(1, WTCNT),
	    wdt_feeds, wdt_rearms, wdt_starve ? "; STARVED" : "");
	return SYSCTL_OUT(req, buf, MIN((size_t)n, sizeof(buf)));
}
SYSCTL_DECL(_kern_hakios);
/* the system's last sleep, as osfmk/arm64/psci_smp.c psci_smp_sleep_boot_cpu() summed it up on waking */
extern char psci_sleep_last[320];
SYSCTL_STRING(_kern_hakios, OID_AUTO, sleeplast, CTLFLAG_RD | CTLFLAG_LOCKED, psci_sleep_last, 0, "the last system sleep");
SYSCTL_PROC(_kern_hakios, OID_AUTO, wdt, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, wdt_sysctl, "A",
    "zuma's watchdogs: write 1 to stop feeding them");

SYSCTL_PROC(_kern_hakios, OID_AUTO, alive, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, deadman_sysctl, "I",
    "the dead man's switch: minutes left; write N for N more, 0 for off");

void hakios_zuma_wdt_init(void);
void
hakios_zuma_wdt_init(void)
{
	uint32_t on = 1, minutes = 0;
	thread_t th;

	(void)PE_parse_boot_argn("zwdt", &on, sizeof(on));
	if (!on) {
		return;
	}
	for (int i = 0; i < 2; i++) {
		wdt_va[i] = ml_io_map(wdt_pa[i], 0x1000);
		if (wdt_va[i] == 0) {
			return;
		}
		wdt_con0[i] = wrd(i, WTCON);
		wdt_dat0[i] = wrd(i, WTDAT);
	}
	printf("zwdt: watchdogs as found: WTCON %#x/%#x, WTDAT %#x/%#x: fed every 10 s from here\n", wdt_con0[0], wdt_con0[1],
	    wdt_dat0[0], wdt_dat0[1]);
	wdt_feed();
	if (PE_parse_boot_argn("zdeadman", &minutes, sizeof(minutes)) && minutes != 0) {
		deadman_at = deadman_now() + 60 * minutes;
		printf("zwdt: dead man's switch: fastboot in %u minutes unless kern.hakios.alive is written\n", minutes);
	}
	hakios_sleep_feed_hook = wdt_feed;      /* (no thread runs while the system sleeps: its boot processor feeds them) */
	if (kernel_thread_start(wdt_thread, NULL, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "zwdt");
		thread_deallocate(th);
	}
}

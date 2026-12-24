/*
 * /dev/hakios-reboot (root, write only): restart the Pixel 8 for real. reboot(2) stops the kernel on this board but
 * nothing resets it (only the monitor's dead man's switch did, minutes later).
 *   "normal"   -> PSCI SYSTEM_RESET: the phone boots boot_a again (with fastboot's force-fastboot off).
 *   "fastboot" -> first REBOOT_MODE_BOOTLOADER (0xFC) into the PMU's SYSIP_DAT0 (PMU alive 0x15460000 + 0x810) through
 *                 BL31's priv-reg SiP call 0x82000504, then SYSTEM_RESET: ABL stops in fastboot ("Reboot mode: 0xfc
 *                 - Bootloader"), whatever force-fastboot says. As Google's pixel-zuma-reboot.c and WinOnP8's
 *                 p8reboot.c / monitor menu.c do; the EL2 monitor passes the kernel's SMCs to BL31.
 * The caller syncs first (/hakios/bin/rb).
 *
 * And the end of reboot(2), iOS's own power-off and restart: PE_halt_restart, which nothing set (halt_all_cpus() then
 * "returned to the loader" and hung).
 *   restart  -> SYSTEM_RESET, as above.
 *   halt     -> PSCI SYSTEM_OFF once the power key is up (the PMIC starts the phone again if it is held: WinOnP8's
 *               monitor/menu.c); should that return, PS_HOLD low through BL31, as Google's pixel_power_off does.
 *   a panic  -> refused, as before: the watchdogs' warm reset keeps the ramoops log, a SYSTEM_RESET might not.
 * On a cable SYSTEM_OFF does not last: the PMIC takes the cable for a reason to start (36 s later on a computer's port).
 * So with power on the cable the phone stays "off" here instead: everything unmounted, no process, the screen dark, the
 * charger's and the watchdogs' threads running. The cable pulled: SYSTEM_OFF. The power key held for a second: a start.
 * sysctl kern.hakios.offcharge=0: SYSTEM_OFF at once all the same.
 *
 * A shutdown cannot hang for ever (shutdown_guard): 60 s after it is announced (kern.willshutdown) the kernel's own
 * part is begun if launchd has not got there, and 40 s after that has begun the phone goes off (or restarts).
 */
#include <kern/clock.h>
#include <kern/debug.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/reboot.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>

extern void IOSleep(unsigned int milliseconds);
void hakios_reboot_init(void);
void hakios_reboot_now(bool fastboot);
bool hakios_zuma_battery_reboot_mode(uint32_t mode);     /* zuma_battery.c: MAXQ RSBM (the monitor no longer owns that bus) */

void hakios_zuma_host_quiesce(void);                     /* zuma_battery.c (zuma_host.h): no 5 V out of the port */

#define SMC_PRIV_REG            0x82000504UL
#define PSCI_SYSTEM_OFF         0x84000008UL
#define PSCI_SYSTEM_RESET       0x84000009UL
#define PRIV_REG_RMW            2UL
#define PMU_PS_HOLD             0x15463E9CUL    /* PS_HOLD_CONTROL: bit 8 the pin's level */
#define PS_HOLD_HIGH            0x100UL
#define PMU_SYSIP_DAT0          0x15460810UL
#define REBOOT_MODE_BOOTLOADER  0xFCUL

static uint64_t
smc5(uint64_t fid, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4)
{
	register uint64_t x0 __asm__("x0") = fid, x1 __asm__("x1") = a1, x2 __asm__("x2") = a2, x3 __asm__("x3") = a3,
	    x4 __asm__("x4") = a4;

	__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4) : : "x5", "x6", "x7", "x8", "x9", "x10",
                 "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return x0;
}

static uint64_t
smc4(uint64_t fid, uint64_t a1, uint64_t a2, uint64_t a3)
{
	return smc5(fid, a1, a2, a3, 0);
}

void
hakios_reboot_now(bool fastboot)
{
	hakios_zuma_host_quiesce();
	if (fastboot) {
		uint64_t r = smc4(SMC_PRIV_REG, PMU_SYSIP_DAT0, 1, REBOOT_MODE_BOOTLOADER);

		printf("hakios-reboot: reboot mode bootloader (0xFC in SYSIP_DAT0): %s\n", r == 0 ? "set" : "REFUSED");
		if (r != 0) {
			return;
		}
		/* SYSTEM_RESET is a cold PMIC reset that clears SYSIP_DAT0: ABL reads the mode from MAXQ's RSBM too */
		(void)hakios_zuma_battery_reboot_mode(REBOOT_MODE_BOOTLOADER);
	}
	printf("hakios-reboot: SYSTEM_RESET (%s)\n", fastboot ? "to fastboot" : "normal");
	IOSleep(200);                   /* (the console line out first) */
	(void)smc4(PSCI_SYSTEM_RESET, 0, 0, 0);
	printf("hakios-reboot: SYSTEM_RESET returned\n");
}

/* ---- the end of reboot(2) ------------------------------------------------------------------------------------------ */

enum { PE_HALT_CPU, PE_RESTART_CPU };           /* IOPlatformExpert.h: kPEHaltCPU, kPERestartCPU */

extern int (*PE_halt_restart)(unsigned int type);               /* iokit/Kernel/IOPlatformExpert.cpp */
extern void (*hakios_shutdown_hook)(int stage, int howto);      /* bsd/kern/kern_shutdown.c */
extern bool hakios_buttons_power_down(void);                    /* buttons.c */
extern void hakios_zuma_display_power(bool on);                 /* zuma_display.c */
extern volatile bool zuma_cable_power;                          /* zuma_battery.c: looked at every 5 s */

static int off_charge = 1;
static volatile int shutdown_stage = -1, shutdown_howto;
static volatile uint32_t shutdown_deadline;                     /* seconds of uptime; 0: none */

SYSCTL_DECL(_kern_hakios);

extern uint8_t *ramoops_last;                            /* serial_console.c */
static int
lastlog_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (!kauth_cred_issuser(kauth_cred_get())) {
		return EPERM;
	}
	return ramoops_last == NULL ? ENOENT : SYSCTL_OUT(req, ramoops_last, 0x200000);
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, lastlog, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, lastlog_sysctl, "S",
    "the ramoops zone as the last boot left it (bin/lastlog)");
SYSCTL_INT(_kern_hakios, OID_AUTO, offcharge, CTLFLAG_RW | CTLFLAG_LOCKED, &off_charge, 0,
    "switched off on a cable: 1 stay dark and charge, 0 SYSTEM_OFF (the phone then starts again by itself)");

static uint32_t
uptime_seconds(void)
{
	clock_sec_t s;
	clock_nsec_t ns;

	clock_get_system_nanotime(&s, &ns);
	return (uint32_t)s;
}

static void
power_off_now(void)
{
	hakios_zuma_host_quiesce();
	for (int i = 0; i < 1000 && hakios_buttons_power_down(); i++) {
		IOSleep(10);
	}
	printf("hakios-reboot: SYSTEM_OFF\n");
	IOSleep(200);                   /* (the key's bounce, and the console line out) */
	(void)smc4(PSCI_SYSTEM_OFF, 0, 0, 0);
	printf("hakios-reboot: SYSTEM_OFF returned: PS_HOLD low\n");
	(void)smc5(SMC_PRIV_REG, PMU_PS_HOLD, PRIV_REG_RMW, PS_HOLD_HIGH /* the mask */, 0);
	IOSleep(1000);
}

static int
zuma_halt_restart(unsigned int type)
{
	if (panic_active()) {
		return -1;
	}
	if (type == PE_HALT_CPU) {
		power_off_now();
	} else if (type == PE_RESTART_CPU) {
		hakios_reboot_now(false);
	}
	return -1;
}

/* off, as far as anyone can see, for as long as the cable gives power */
static void
off_and_charging(void)
{
	bool released = false;
	int held = 0;

	printf("hakios-reboot: off, on a cable: charging (the power key starts the phone)\n");
	while (zuma_cable_power) {
		IOSleep(100);
		if (!hakios_buttons_power_down()) {
			released = true;
			held = 0;
		} else if (released && ++held >= 10) {
			hakios_reboot_now(false);
		}
	}
	printf("hakios-reboot: the cable is gone\n");
}

static void
shutdown_kernel_part(__unused void *arg, __unused wait_result_t wr)
{
	(void)reboot_kernel(RB_HALT, (char *)(uintptr_t)"launchd did not finish the shutdown");
}

static void
shutdown_guard(__unused void *arg, __unused wait_result_t wr)
{
	for (;;) {
		uint32_t deadline = shutdown_deadline;
		thread_t thread;

		IOSleep(1000);
		if (deadline == 0 || deadline != shutdown_deadline || uptime_seconds() < deadline) {
			continue;
		}
		printf("hakios-reboot: the shutdown hangs in stage %d\n", shutdown_stage);
		if (shutdown_stage == 0) {
			shutdown_deadline = uptime_seconds() + 40;
			shutdown_stage = 1;
			shutdown_howto = RB_HALT;
			if (kernel_thread_start(shutdown_kernel_part, NULL, &thread) == KERN_SUCCESS) {
				thread_deallocate(thread);
				continue;
			}
		}
		if (shutdown_howto & RB_HALT) {
			power_off_now();
		}
		hakios_reboot_now(false);
	}
}

static void
zuma_shutdown_stage(int stage, int howto)
{
	static bool guarded;
	thread_t thread;

	printf("hakios-reboot: shutdown stage %d, howto %#x\n", stage, howto);
	if (!guarded && kernel_thread_start(shutdown_guard, NULL, &thread) == KERN_SUCCESS) {
		guarded = true;
		thread_deallocate(thread);
	}
	if (stage > 0) {
		shutdown_howto = howto;
	}
	shutdown_stage = stage;
	if (stage == 0) {
		shutdown_deadline = uptime_seconds() + 60;
	} else if (stage == 1) {
		shutdown_deadline = uptime_seconds() + 40;
		hakios_zuma_display_power(false);
	} else {
		if ((howto & RB_HALT) && off_charge && zuma_cable_power) {
			shutdown_deadline = 0;
			off_and_charging();
		}
		shutdown_deadline = uptime_seconds() + 25;      /* (PEHaltRestart() panics after 30) */
	}
}

static int
reboot_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static int
reboot_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static int
reboot_write(__unused dev_t dev, struct uio *uio, __unused int flag)
{
	char what[16];
	int n = (int)MIN(uio_resid(uio), (user_ssize_t)sizeof(what) - 1), error;
	bool fastboot;

	bzero(what, sizeof(what));
	if ((error = uiomove(what, n, uio)) != 0) {
		return error;
	}
	for (int i = 0; i < n; i++) {
		if (what[i] == '\n') {
			what[i] = 0;
		}
	}
	if (strcmp(what, "fastboot") == 0 || strcmp(what, "bootloader") == 0) {
		fastboot = true;
	} else if (strcmp(what, "normal") == 0) {
		fastboot = false;
	} else {
		return EINVAL;
	}
	hakios_reboot_now(fastboot);
	return EIO;
}

static const struct cdevsw reboot_cdevsw = {
	.d_open       = reboot_open,
	.d_close      = reboot_close,
	.d_read       = eno_rdwrt,
	.d_write      = reboot_write,
	.d_ioctl      = eno_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = 0,
};

/*
 * Why the chip started: the PMU's RST_STAT, and the lines of the bootloader's own log that speak of it (its buffer at
 * 0xfd800000: +0 the text's length, +8 the room, +0x10 the text). A restart that leaves no panic (a watchdog's, the
 * firmware's, a supply's) is named only there.
 */
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

#define PMU_RST_STAT    0x15460404ULL
#define BLDR_LOG        0xfd800000ULL
#define BLDR_ROOM       0x7fff0u

static bool
has_word(const char *line, const char *word)
{
	for (; *line != '\0'; line++) {
		size_t i = 0;

		while (word[i] != '\0' && (line[i] | 0x20) == word[i]) {
			i++;
		}
		if (word[i] == '\0') {
			return true;
		}
	}
	return false;
}

extern void hakios_crumbs_say(void);

static void
start_reason(void)
{
	volatile uint32_t *pmu = (volatile uint32_t *)ml_io_map(PMU_RST_STAT & ~0x3fffULL, 0x4000);
	volatile uint32_t *log = (volatile uint32_t *)ml_io_map(BLDR_LOG, 0x80000);
	uint32_t len = log[0], room = log[2], at = 0, shown = 0;
	char line[160];

	printf("hakios-reboot: RST_STAT %#x, then %#x; the bootloader's log: %u of %u bytes\n",
	    pmu[(PMU_RST_STAT & 0x3fff) / 4], pmu[(PMU_RST_STAT & 0x3fff) / 4 + 1], len, room);
	if (room != BLDR_ROOM || len > room) {
		return;
	}
	for (uint32_t i = 0; i < len && shown < 24; i++) {
		char c = ((volatile char *)log)[0x10 + i];

		if (c != '\n' && c != '\r') {
			if (at < sizeof(line) - 1) {
				line[at++] = c >= ' ' && c < 0x7f ? c : '.';
			}
			continue;
		}
		line[at] = '\0';
		if (at != 0 && (has_word(line, "reset") || has_word(line, "reason") || has_word(line, "rst") ||
		    has_word(line, "wdt") || has_word(line, "watchdog"))) {
			printf("hakios-reboot: bootloader: %s\n", line);
			shown++;
		}
		at = 0;
	}
}

void
hakios_reboot_init(void)
{
	int major = cdevsw_add(-1, &reboot_cdevsw);

	start_reason();
	hakios_crumbs_say();

	PE_halt_restart = zuma_halt_restart;
	hakios_shutdown_hook = zuma_shutdown_stage;
	if (major < 0) {
		printf("hakios-reboot: no character device\n");
		return;
	}
	(void)devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0200, "hakios-reboot");
}

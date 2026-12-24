/*
 * zuma_buttons.c: the Pixel 8's power and volume keys, as button records of /dev/hakios-touch (sys/board/input.h),
 * which user space turns into the iPhone's side button and volume keys (as board/buttons.c's on the Qualcomm phones).
 *
 * On zuma the three keys are pins of the SoC's always-on pin controller (0x154D0000, Linux pinctrl-gs.c zuma_pin_alive;
 * the phone's device tree gpio_keys), all active low, pulled up by the firmware:
 *   power        gpa4 pin 0   (bank at 0x80, DAT at +4: 0x84)
 *   volume down  gpa4 pin 1
 *   volume up    gpa6 pin 2   (bank at 0xa0, DAT 0xa4)
 * as WinOnP8's p8btn.sys and its monitor (win/monitor/menu.c) read them. ONLY READ: nothing of the pins' setup is
 * changed. A thread looks 60 times a second; a key has changed when two looks in a row say so, and a key that reads as
 * held before it was ever seen released is not believed (as board/buttons.c).
 *
 * Volume up and volume down held together 3 s: the phone restarts (hakios_reboot_now), as the EL2 monitor did until
 * 2026-12-18 (MON_RESET_CHORD; HakiOS builds now set MON_KEYRESET=0 there). zkeyreset=0: not.
 *
 * Boot-arg zbuttons=0: not started (default 1).
 */
#include <kern/clock.h>
#include <kern/thread.h>
extern void hakios_reboot_now(bool fastboot);    /* zuma_reboot.c */
extern bool (*hakios_buttons_power_hook)(void);  /* buttons.c: the system's sleep asks it (psci_smp_sleep_boot_cpu) */
extern volatile bool hakios_buttons_woke;
#include <libkern/libkern.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/systm.h>
#include <sys/sysctl.h>

extern void IOSleep(unsigned int milliseconds);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
void hakios_zuma_buttons_init(void);

#define ALIVE_PA        0x154D0000u
#define GPA4_DAT        0x84u
#define GPA6_DAT        0xA4u
#define LOOK_MS         16

static volatile uint8_t *alive;

static struct key {
	const char *name;
	uint32_t record;
	uint32_t reg, bit;
	bool last, down, live;
	uint32_t presses;
} keys[3] = {
	{ .name = "power", .record = HAKIOS_BUTTON_LOCK, .reg = GPA4_DAT, .bit = 1u << 0 },
	{ .name = "volume down", .record = HAKIOS_BUTTON_VOLUME_DOWN, .reg = GPA4_DAT, .bit = 1u << 1 },
	{ .name = "volume up", .record = HAKIOS_BUTTON_VOLUME_UP, .reg = GPA6_DAT, .bit = 1u << 2 },
};

static void
key_look(struct key *k, bool pressed)
{
	bool steady = pressed == k->last;

	k->last = pressed;
	if (!steady) {
		return;
	}
	if (!k->live) {
		if (!pressed) {
			k->live = true;
		}
		return;
	}
	if (pressed == k->down) {
		return;
	}
	k->down = pressed;
	if (pressed) {
		k->presses++;
	}
	if (k->presses <= 20 || !pressed) {
		printf("zbuttons: %s %s\n", k->name, pressed ? "PRESSED" : "released");
	}
	hakios_touch_post(pressed ? HAKIOS_BUTTON_DOWN : HAKIOS_BUTTON_UP, k->record, 0, 0);
}

/*
 * The system's sleep (osfmk/arm64/psci_smp.c psci_smp_sleep_boot_cpu()): the boot processor alone, interrupts off, looks
 * at the power button ten times a second through this -- one read of the GPIO. After a wake by it, the thread below
 * reports the press if it is already over (one still held is reported by the looks as any other).
 */
static bool
zb_power_down(void)
{
	return alive != NULL && !(*(volatile uint32_t *)(alive + GPA4_DAT) & 1);
}

static void
zb_woken(uint32_t gpa4)
{
	struct key *k = &keys[0];

	hakios_buttons_woke = false;
	if (!(gpa4 & 1) || k->down || !k->live) {
		return;
	}
	printf("zbuttons: power PRESSED to wake the system (released before it was awake)\n");
	k->presses++;
	hakios_touch_post(HAKIOS_BUTTON_DOWN, k->record, 0, 0);
	hakios_touch_post(HAKIOS_BUTTON_UP, k->record, 0, 0);
}

/*
 * kern.hakios.zbpress: writing 1 presses the power key once (down, 150 ms, up), 2 volume down, 3 volume up, as if by
 * hand: to lock and wake the phone from a shell when nobody is by it (the system's sleep, 2026-12-18).
 */
SYSCTL_DECL(_kern_hakios);
static int
zb_press_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2, oidp)
	int which = 0, error = sysctl_handle_int(oidp, &which, 0, req);

	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (which < 1 || which > 3) {
		return EINVAL;
	}
	struct key *k = &keys[which - 1];

	printf("zbuttons: %s pressed from kern.hakios.zbpress\n", k->name);
	hakios_touch_post(HAKIOS_BUTTON_DOWN, k->record, 0, 0);
	IOSleep(150);
	hakios_touch_post(HAKIOS_BUTTON_UP, k->record, 0, 0);
	return 0;
}
/* PID: sample that process for ten seconds (osfmk/arm64/prof.c) */
extern int hakios_prof_pid(int pid);

static int
prof_sysctl(__unused struct sysctl_oid *oid, __unused void *a1, __unused int a2, struct sysctl_req *req)
{
	int pid = 0;
	int error = sysctl_io_number(req, 0, sizeof(int), &pid, NULL);

	return (error != 0 || req->newptr == USER_ADDR_NULL) ? error : hakios_prof_pid(pid);
}

extern uint32_t hakios_pmu_set, hakios_prof_main;
SYSCTL_UINT(_kern_hakios, OID_AUTO, prof_main, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_prof_main, 0, "the profiler: the process's first thread alone");
SYSCTL_UINT(_kern_hakios, OID_AUTO, pmu, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_pmu_set, 0, "the core's counters beside the profiler: 1 caches and stalls, 2 walks and branches, 3 TLBs");
SYSCTL_PROC(_kern_hakios, OID_AUTO, prof, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, prof_sysctl, "I",
    "a process to sample for ten seconds");

SYSCTL_PROC(_kern_hakios, OID_AUTO, zbpress, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, zb_press_sysctl, "I",
    "press a key: 1 power, 2 volume down, 3 volume up");

static void
zb_thread(__unused void *arg, __unused wait_result_t w)
{
	uint32_t a = *(volatile uint32_t *)(alive + GPA4_DAT), b = *(volatile uint32_t *)(alive + GPA6_DAT);

	printf("zbuttons: watching power, volume down, volume up (gpa4 %#x, gpa6 %#x: %s%s%s held now)\n", a, b,
	    a & 1 ? "" : "power ", a & 2 ? "" : "vol- ", b & 4 ? "" : "vol+ ");
	uint32_t chord = 0, keyreset = 1;

	(void)PE_parse_boot_argn("zkeyreset", &keyreset, sizeof(keyreset));
	for (;;) {
		uint32_t gpa4 = *(volatile uint32_t *)(alive + GPA4_DAT), gpa6 = *(volatile uint32_t *)(alive + GPA6_DAT);

		if (hakios_buttons_woke) {
			zb_woken(gpa4);
		}
		for (unsigned i = 0; i < 3; i++) {
			uint32_t v = keys[i].reg == GPA4_DAT ? gpa4 : gpa6;
			key_look(&keys[i], !(v & keys[i].bit));
		}
		/* volume up (gpa6 pin 2) and volume down (gpa4 pin 1) together, 3 s */
		if (keyreset && !(gpa6 & 4) && !(gpa4 & 2)) {
			if (++chord == 3000 / LOOK_MS) {
				printf("zbuttons: volume up and down held 3 s: restart\n");
				hakios_reboot_now(false);
			}
		} else {
			chord = 0;
		}
		IOSleep(LOOK_MS);
	}
}

void
hakios_zuma_buttons_init(void)
{
	uint32_t on = 1;
	thread_t thread;

	(void)PE_parse_boot_argn("zbuttons", &on, sizeof(on));
	if (!on) {
		return;
	}
	alive = (volatile uint8_t *)ml_io_map(ALIVE_PA, 0x1000);
	if (alive == NULL) {
		printf("zbuttons: no mapping\n");
		return;
	}
	hakios_buttons_power_hook = zb_power_down;
	if (kernel_thread_start(zb_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "zbuttons");
		thread_deallocate(thread);
	}
}

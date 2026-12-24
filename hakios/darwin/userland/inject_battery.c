/*
 * Battery health (Settings > Battery > Battery Health). powerd works it out from the power source's NominalChargeCapacity,
 * DesignCapacity and CycleCount (iokit/Kernel/BoardBattery.cpp, the fuel gauge's), but on a model with an authentication
 * chip in the battery it first waits for that chip's verdict: "Skipping battery health loop due to missing auth". This phone's
 * battery has no such chip, so MobileGestalt's DeviceSupportsBatteryModuleAuthentication (true for the iPhone 15 Pro) is no in
 * the programs that ask it. Nothing is said to have been authenticated.
 *
 * powerd also needs what thermalmonitord tells it on an iPhone, from a table of Apple's batteries that this one is not in:
 * the resistance from which the battery is worn out ("p0Threshold") and whether shutdowns are counted ("UPOAware": no).
 * The limit is twice the resistance the battery had when new, where Google's own index of it reaches 0
 * (google_battery.c, bhi_calc_imp_index); the battery's own numbers come from its memory (bsd/dev/board/zuma_battery.c).
 * Settings asks for the slowing down on account of the battery's age: there is none here, state 2. Without both
 * resistances nothing is said, and Settings has the health as unknown.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <notify.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>

extern bool MGGetBoolAnswer(CFStringRef question);
extern CFTypeRef MGCopyAnswer(CFStringRef question, CFDictionaryRef options);

/* the question's name, and the same as MobileGestalt's callers have it (MD5 of "MGCopyAnswer" and the name, in base64) */
static bool is_auth(CFStringRef q)
{
	return q && CFGetTypeID(q) == CFStringGetTypeID() &&
	       (CFEqual(q, CFSTR("D6/BMDrlb8V3WSiqL8gL+w")) || CFEqual(q, CFSTR("DeviceSupportsBatteryModuleAuthentication")));
}

static bool get_bool(CFStringRef q)
{
	return is_auth(q) ? false : MGGetBoolAnswer(q);
}

static CFTypeRef copy_answer(CFStringRef q, CFDictionaryRef options)
{
	return is_auth(q) ? CFRetain(kCFBooleanFalse) : MGCopyAnswer(q, options);
}

__attribute__((used, section("__DATA,__interpose"))) static const struct { const void *with, *of; } interposed[] = {
	{ (const void *)get_bool, (const void *)MGGetBoolAnswer },
	{ (const void *)copy_answer, (const void *)MGCopyAnswer },
};

/* (a state lasts as long as somebody is registered for its name: the tokens are kept) */
static void tell(const char *name, uint64_t state)
{
	int token;

	if (notify_register_check(name, &token) == NOTIFY_STATUS_OK && notify_set_state(token, state) == NOTIFY_STATUS_OK)
		notify_post(name);
}

static int number(const char *name)
{
	int v = 0;
	size_t n = sizeof(v);

	return sysctlbyname(name, &v, &n, NULL, 0) == 0 ? v : 0;
}

static void tell_limits(int tries)
{
	int now = number("kern.hakios.battery_resistance"), when_new = number("kern.hakios.battery_resistance_new");

	if (now > 0 && when_new > 0) {
		tell("com.apple.system.batteryHealth.p0Threshold", (uint64_t)when_new * 2);
		tell("com.apple.system.batteryHealth.UPOAware", 0x4e4f);        /* "NO" */
		tell("com.apple.thermalmonitor.ageAwareMitigationState", 2);
	} else if (tries > 0) {
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_global_queue(0, 0), ^{
			tell_limits(tries - 1);
		});
	}
}

__attribute__((constructor)) static void start(void)
{
	if (strcmp(getprogname(), "powerd") == 0)
		tell_limits(12);
}

/*
 * CoreMotion's CLOrientationNotifier (the shared cache's copy, in backboardd and SpringBoard; locationd has its own,
 * inject_locationd.c) sends the sensor processor its configuration through the processor's HID driver interface, which it
 * opens from the orientation service's registry entry (openHidDriverInterface: IOHIDServiceClientGetRegistryID ->
 * IOServiceGetMatchingService -> IOCreatePlugInInterfaceForService). Our orientation service is the event server's own
 * (inject.c, motion_start): it has no registry entry, so there is no such interface here, and the notifier's pointer to it
 * stays NULL. Every caller but one looks before using it; the handler of the service's arrival does not -- it calls
 * sendConfiguration(), which calls through the NULL. That handler runs when the service shows up after the notifier has
 * started, which on an iPhone never happens (its sensor processor's services are there before any process) and here
 * did in about one boot of two: backboardd, SpringBoard and locationd dead at once, and with backboardd the display
 * controller's frame memory (27.11, hometl1/hometl2/fixA2).
 *
 * So sendConfiguration() is made to look as well, as CoreMotion's own CLSPUHIDDriverInterface does ("hidDriverInterface
 * NULL, unable to send command"): with no interface it returns without sending. Ten words of it are rewritten in place --
 * the 3 the call needs, once in w3 and stored from there instead of twice, leave room for the test:
 *     mov w8,#3; str x8,[sp,#0x40]; ldr x0,[x19,#0x180]; ldr x8,[x0]; ...; mov w1,#0x20; mov w3,#3; blraaz x8
 *  -> mov w3,#3; str x3,[sp,#0x40]; ldr x0,[x19,#0x180]; cbz x0,<its return>; ldr x8,[x0]; ...; mov w1,#0x20; blraaz x8
 * Every word is compared first: another build of the cache is left alone.
 */
#include <dlfcn.h>
#include <libkern/OSCacheControl.h>
#include <mach/mach.h>
#include <stdlib.h>
#include <string.h>

#ifndef HAKIOS_CACHE_MOVED
#define HAKIOS_CACHE_MOVED 0UL          /* (inject.c says it) */
#endif
/* in CLOrientationNotifier::sendConfiguration(), unslid: the iPhone 11's cache and the iPhone 15 Pro's (both 23G90) */
#define CM_SEND_CONFIGURATION_N104      (0x1a8787f08UL + HAKIOS_CACHE_MOVED)
#define CM_SEND_CONFIGURATION_D83       0x19c652f54UL

static void
coremotion_orientation_fix(uintptr_t cache_slide, void (*tell)(const char *format, ...))
{
	static const struct {
		uintptr_t at;
		uint32_t was[10], now[10];
	} builds[] = {
		{ CM_SEND_CONFIGURATION_D83,
		  { 0x52800068, 0xf90013e8, 0xf940c260, 0xf9400008, 0xf9405108, 0x9100b7e2, 0x9100b7e4, 0x910083e5, 0x52800401, 0x52800063 },
		  { 0x52800063, 0xf90013e3, 0xf940c260, 0xb4000b60, 0xf9400008, 0xf9405108, 0x9100b7e2, 0x9100b7e4, 0x910083e5, 0x52800401 } },
		{ CM_SEND_CONFIGURATION_N104,
		  { 0x52800068, 0xf90023e8, 0xf940c260, 0xf9400008, 0xf9405108, 0x910137e2, 0x910137e4, 0x910103e5, 0x52800401, 0x52800063 },
		  { 0x52800063, 0xf90023e3, 0xf940c260, 0xb4000b60, 0xf9400008, 0xf9405108, 0x910137e2, 0x910137e4, 0x910103e5, 0x52800401 } },
	};
	Dl_info info;
	uint32_t *at = NULL;
	const uint32_t *was = NULL, *now = NULL;

	for (size_t k = 0; k < sizeof(builds) / sizeof(builds[0]) && was == NULL; k++) {
		at = (uint32_t *)(builds[k].at + cache_slide);
		if (dladdr(at, &info) != 0 && (memcmp(at, builds[k].was, sizeof(builds[k].was)) == 0 || memcmp(at, builds[k].now, sizeof(builds[k].now)) == 0)) {
			was = builds[k].was;
			now = builds[k].now;
		}
	}
	if (was == NULL) {
		tell("hakios: CoreMotion in %s: CLOrientationNotifier::sendConfiguration IS NOT THIS BUILD'S: A RESPRING WILL CRASH\n", getprogname());
		return;
	}
	const size_t size = sizeof(builds[0].was);
	vm_address_t page = (vm_address_t)at & ~(vm_address_t)(vm_page_size - 1);
	vm_size_t len = (vm_size_t)((((uintptr_t)at + size + vm_page_size - 1) & ~(uintptr_t)(vm_page_size - 1)) - page);

	if (memcmp(at, now, size) == 0) {
		tell("hakios: CoreMotion in %s: CLOrientationNotifier::sendConfiguration was made to look already\n", getprogname());
		return;
	}
	if (vm_protect(mach_task_self(), page, len, FALSE, VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY) != KERN_SUCCESS) {
		tell("hakios: CoreMotion in %s: CLOrientationNotifier::sendConfiguration cannot be made writable\n", getprogname());
		return;
	}
	memcpy(at, now, size);
	vm_protect(mach_task_self(), page, len, FALSE, VM_PROT_READ | VM_PROT_EXECUTE);
	sys_icache_invalidate(at, size);
	tell("hakios: CoreMotion in %s: CLOrientationNotifier::sendConfiguration sends nothing without a driver interface\n", getprogname());
}

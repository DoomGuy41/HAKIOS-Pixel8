/*
 * libhakios-imagent.dylib: inside imagent (the Messages daemon), the RCS service plug-in kept from loading.
 *
 * RCS.imservice works through the SIM's carrier (CoreTelephony, CommCenter). This phone has no modem in Darwin and no
 * CommCenter job, and RCS spun without end: its operation controller tracking and ending operations, Swift tasks made
 * and woken ten thousand times a second (hstack, 2026-12-17: RCS.imservice frames on imagent's busy threads), 150-175 %
 * CPU and a battery drain of about 1 A, from a few minutes after boot until imagent was killed. The clocks are not
 * the cause (ContinuousClock and dispatch deadlines measured right on the phone).
 *
 * So the bundle is refused here: -[NSBundle load], -loadAndReturnError: and -principalClass answer as for a bundle
 * that does not load. iMessage and SMS plug-ins are left alone. Boot-arg imagent_rcs=1 lets RCS load again.
 */
#include <objc/message.h>
#include <objc/runtime.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

typedef bool (*load_fn)(id, SEL);
typedef bool (*load_err_fn)(id, SEL, id *);
typedef Class (*principal_fn)(id, SEL);

static load_fn orig_load;
static load_err_fn orig_load_err;
static principal_fn orig_principal;

static bool
refused(id bundle)
{
	id path = ((id (*)(id, SEL))objc_msgSend)(bundle, sel_registerName("bundlePath"));
	const char *p = path ? ((const char *(*)(id, SEL))objc_msgSend)(path, sel_registerName("UTF8String")) : NULL;
	size_t n = p ? strlen(p) : 0;

	if (n < 14 || strcmp(p + n - 14, "/RCS.imservice") != 0) {
		return false;
	}
	static bool said;
	if (!said) {
		said = true;
		fprintf(stderr, "hakios-imagent: %s not loaded (no telephony here)\n", p);
	}
	return true;
}

static bool
my_load(id self, SEL cmd)
{
	return refused(self) ? false : orig_load(self, cmd);
}

static bool
my_load_err(id self, SEL cmd, id *error)
{
	if (refused(self)) {
		if (error) {
			*error = NULL;
		}
		return false;
	}
	return orig_load_err(self, cmd, error);
}

static Class
my_principal(id self, SEL cmd)
{
	return refused(self) ? Nil : orig_principal(self, cmd);
}

__attribute__((constructor)) static void
imagent_init(void)
{
	char args[1024] = "";
	size_t size = sizeof(args) - 1;

	if (strcmp(getprogname(), "imagent") != 0) {
		return;
	}
	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0 && strstr(args, "imagent_rcs=1") != NULL) {
		return;
	}
	Class c = objc_getClass("NSBundle");
	if (c == Nil) {
		return;
	}
	Method m;
	if ((m = class_getInstanceMethod(c, sel_registerName("load"))) != NULL) {
		orig_load = (load_fn)method_setImplementation(m, (IMP)my_load);
	}
	if ((m = class_getInstanceMethod(c, sel_registerName("loadAndReturnError:"))) != NULL) {
		orig_load_err = (load_err_fn)method_setImplementation(m, (IMP)my_load_err);
	}
	if ((m = class_getInstanceMethod(c, sel_registerName("principalClass"))) != NULL) {
		orig_principal = (principal_fn)method_setImplementation(m, (IMP)my_principal);
	}
}

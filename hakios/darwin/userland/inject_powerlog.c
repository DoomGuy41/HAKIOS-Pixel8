/*
 * PerfPowerServices (the power log, what Settings > Battery draws its graph from). Its PLSMCMetricsAgent lists the keys of
 * Apple's SMC (-[PLSMCMetricsAgent getAllKeys]): it asks for key 0, 1, 2 ... until the answer is -4, no such index. This phone
 * has no SMC, every answer is another error, and the loop kept a core busy for good; the program was kept from starting for
 * that. The agent is not enabled here: +isEnabled is the class's own way to say so. (Interposing SMCGetKeyFromIndex does
 * nothing: the call is from one library of the shared cache to another, bound when the cache was built.)
 */
#include <objc/runtime.h>
#include <stdbool.h>
#include <stdio.h>
#include <mach-o/dyld.h>

static bool no(id self, SEL _cmd)
{
	(void)self;
	(void)_cmd;
	return false;
}

static void look(const struct mach_header *header, intptr_t slide)
{
	static bool done;
	Class agent;
	Method m;

	(void)header;
	(void)slide;
	if (done || (agent = objc_getClass("PLSMCMetricsAgent")) == NULL) {
		return;
	}
	if ((m = class_getClassMethod(agent, sel_registerName("isEnabled"))) != NULL) {
		done = true;
		/* (the class's own method, not the one it may inherit) */
		if (!class_addMethod(object_getClass((id)agent), sel_registerName("isEnabled"), (IMP)no, method_getTypeEncoding(m))) {
			method_setImplementation(m, (IMP)no);
		}
	}
}

__attribute__((constructor)) static void start(void)
{
	look(NULL, 0);
	_dyld_register_func_for_add_image(look);
}

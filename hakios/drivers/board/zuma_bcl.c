/*
 * The Tensor G3's own clock dividers. A warning from the main PMIC (S2MPG14: a CPU supply's current over its limit, the battery's
 * voltage too low) makes a cluster divide its clock at once, whatever rate ACPM set. Google's google_bcl driver (power/mitigation)
 * and s2mpg14-regulator.c program the limits and the dividers from the device tree; nothing did here, so the boot loader's stood: the
 * X3 ran at 364 MHz of 2914, an eighth, under load (measured 2026-12-22, `mhz2`), and the A715 at 295 of 2367 at times.
 *
 *   sysctl kern.hakios.bcl          the limits and each cluster's registers
 *   sysctl kern.hakios.bcl=1        the values of the Pixel 8's device tree (zuma-shiba-mp.dtbo)
 *
 * A cluster's registers are there only while it has power: they are touched by one of its own processors, as google_bcl does.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSAtomic.h>
#include <pexpert/pexpert.h>
#include <machine/machine_routines.h>

typedef void (*broadcastFunc)(void *);
extern kern_return_t cpu_xcall(int cpu_number, broadcastFunc func, void *param);
extern int cpu_number(void);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern int hakios_pmic_main(uint8_t reg, bool write, uint8_t *v);       /* zuma_battery.c */

#define CLKDIVSTEP      0x830
#define VDROOP_FLT      0x838           /* (cluster 0: its only CON) */
#define CON_HEAVY       0x840           /* (cluster 0: 0x83c is its STAT) */
#define CON_LIGHT       0x844
#define DIV_STAT        0x848

static struct cl {
	const uint64_t pa;
	const int cpu;
	volatile uint8_t *va;
	uint32_t reg[5];                /* 0x830 0x838 0x840 0x844 0x848 (cluster 0: 0x830 0x838 0x83c) */
	volatile uint32_t done;
} cl[3] = {
	{ .pa = 0x29c00000, .cpu = 0 }, { .pa = 0x29d00000, .cpu = 4 }, { .pa = 0x29d80000, .cpu = 8 },
};
static volatile uint32_t bcl_apply;

/* on a processor of the cluster, interrupts off */
static void
bcl_look(void *arg)
{
	struct cl *c = arg;
	const bool small = c == &cl[0];

	if (bcl_apply) {
		*(volatile uint32_t *)(c->va + CLKDIVSTEP) = 1;
		if (!small) {
			*(volatile uint32_t *)(c->va + CON_HEAVY) = 0xfff041c0;
			*(volatile uint32_t *)(c->va + CON_LIGHT) = 0xfff041c3;
		}
		__asm__ volatile ("dsb sy" ::: "memory");
	}
	c->reg[0] = *(volatile uint32_t *)(c->va + CLKDIVSTEP);
	c->reg[1] = *(volatile uint32_t *)(c->va + VDROOP_FLT);
	c->reg[2] = *(volatile uint32_t *)(c->va + (small ? 0x83c : CON_HEAVY));
	c->reg[3] = small ? 0 : *(volatile uint32_t *)(c->va + CON_LIGHT);
	c->reg[4] = small ? 0 : *(volatile uint32_t *)(c->va + DIV_STAT);
	c->done = 1;
}

static const struct { uint8_t reg, stock; const char *name; } limit[] = {
	{ 0xBB, 0x80, "X3" }, { 0xBC, 0x86, "A715" }, { 0xBE, 0x80, "X3 soft" }, { 0xBF, 0x86, "A715 soft" },
	{ 0xC1, 0x3F, "debounce" }, { 0xC2, 0x3F, "soft debounce" }, { 0x16, 0, "SMPL" }, { 0xB8, 0, "X3 x" }, { 0xB9, 0, "A715 x" },
};

static int
bcl_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char text[640];
	int n = 0, v = 0, error;

	if (req->newptr != USER_ADDR_NULL) {
		if ((error = SYSCTL_IN(req, &v, sizeof(v))) != 0) {
			return error;
		}
	}
	for (unsigned i = 0; i < sizeof(limit) / sizeof(limit[0]); i++) {
		uint8_t b = limit[i].stock;

		if (v == 1 && b != 0 && hakios_pmic_main(limit[i].reg, true, &b) != 0) {
			printf("zbcl: limit %#x not written\n", limit[i].reg);
		}
		b = 0;
		const int r = hakios_pmic_main(limit[i].reg, false, &b);

		n += scnprintf(text + n, sizeof(text) - (size_t)n, "%s%s %#x%s", i ? ", " : "limits: ", limit[i].name, b, r ? "?" : "");
	}
	bcl_apply = v == 1;
	for (unsigned i = 0; i < 3; i++) {
		if (cl[i].va == NULL) {
			cl[i].va = (volatile uint8_t *)ml_io_map(cl[i].pa, 0x1000);
		}
		cl[i].done = 0;
		boolean_t was = ml_set_interrupts_enabled(FALSE);
		if (cpu_number() == cl[i].cpu) {
			bcl_look(&cl[i]);
			ml_set_interrupts_enabled(was);
		} else {
			ml_set_interrupts_enabled(was);
			(void)cpu_xcall(cl[i].cpu, bcl_look, &cl[i]);
			for (unsigned t = 0; t < 2000 && !cl[i].done; t++) {
				delay(10);
			}
		}
		n += scnprintf(text + n, sizeof(text) - (size_t)n, " | cluster %u%s: 830 %#x 838 %#x %s %#x light %#x stat %#x", i,
		    cl[i].done ? "" : " (no answer)", cl[i].reg[0], cl[i].reg[1], i ? "heavy" : "stat", cl[i].reg[2], cl[i].reg[3], cl[i].reg[4]);
	}
	bcl_apply = 0;
	return SYSCTL_OUT(req, text, (size_t)n + 1);
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, bcl, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, bcl_sysctl, "A",
    "the clusters' clock dividers and the current limits that set them off; 1: the device tree's values");

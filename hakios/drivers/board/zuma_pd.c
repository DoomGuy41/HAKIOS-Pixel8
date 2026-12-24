/*
 * zuma's power domains (the PMU's blocks): the ones nothing in this port uses are switched off at boot, as Linux's
 * exynos-pd does for a domain no driver holds. The bootloader leaves the camera's (ISPFE, RGBP, YUVP, MCSC, GDC, TNR,
 * GSE), the codecs' (MFC, BigWave; the MFC is zuma_mfc.c's now) and G2D, EH, TPU, Aurora on: ~120 mW on the PMIC's CAM rail with the phone idle
 * (2026-12-18).
 *
 * Sequence (cal-if/zuma/flexpmu_cal_local_zuma.h, <pd>_off): the block's CMU CONTROLLER_OPTION bit 24 cleared, the PMU's
 * <PD>_CONFIGURATION bit 0 cleared, then <PD>_STATUS bit 0 waited for at 0. The PMU (alive, 0x15460000) is written
 * through BL31's privileged-register SMC (0x82000504, address, 1, value: pmucal_rae.c pmucal_write_reg); read
 * directly. A block's CMU is touched only while the PMU says the block is on (a powered-off block's registers hang
 * the bus).
 *
 * Boot-arg zpd_off=0: nothing switched off. sysctl kern.hakios.pd: every domain's state.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

extern void hakios_camera_cmu_save(vm_offset_t cmu);

#define PMU_PA          0x15460000UL
#define PMU_SIZE        0x4000
#define SMC_PRIV_REG    0x82000504UL

struct zpd {
	const char *name;
	uint32_t conf;          /* PMU offset of <PD>_CONFIGURATION (STATUS = +4) */
	uint32_t cmu;           /* the block's CMU (CONTROLLER_OPTION at +0x800), 0 none */
	bool off;               /* switched off at boot */
};

static const struct zpd zpds[] = {
	{ "G3D", 0x1a80, 0x1ee00000, false }, { "EMB_G3D", 0x1c80, 0, false },
	{ "DPUB", 0x1d00, 0x19400000, false }, { "DPUF0", 0x1d80, 0x19800000, false }, { "DPUF1", 0x1e00, 0x19c00000, false },
	{ "G2D", 0x1e80, 0x1a800000, true }, { "GDC", 0x1f00, 0x1d400000, true }, { "GSE", 0x1f80, 0x1d800000, true },
	{ "MCSC", 0x2000, 0x1d000000, true }, { "MFC", 0x2080, 0x1a400000, false }, { "RGBP", 0x2100, 0x1c400000, true },
	{ "TNR", 0x2180, 0x1cc00000, true }, { "YUVP", 0x2200, 0x1c800000, true }, { "AOC", 0x2280, 0x19000000, false },
	{ "AUR", 0x2300, 0x20a00000, true }, { "BW", 0x2380, 0x1a600000, true }, { "EH", 0x2400, 0x16c00000, true },
	{ "ISPFE", 0x2480, 0x1c000000, true }, { "TPU", 0x2500, 0x1a300000, true },
	{ "NOCL0", 0x2800, 0, false }, { "NOCL1A", 0x2880, 0, false }, { "NOCL1B", 0x2900, 0, false },
	{ "NOCL2AA", 0x2980, 0, false }, { "NOCL2AB", 0x2a00, 0, false },
	{ "HSI0", 0x2a80, 0x11000000, false }, { "HSI1", 0x2b00, 0x12000000, false },
};
#define NPD (sizeof(zpds) / sizeof(zpds[0]))

static vm_offset_t pmu;
static uint32_t pd_was[NPD];            /* STATUS bit 0 as the bootloader left it */
static int pd_result[NPD];              /* 0 untouched, 1 switched off, -1 did not go off */

static uint64_t
smc4(uint64_t fid, uint64_t a1, uint64_t a2, uint64_t a3)
{
	register uint64_t x0 __asm__("x0") = fid, x1 __asm__("x1") = a1, x2 __asm__("x2") = a2, x3 __asm__("x3") = a3;

	__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : : "x4", "x5", "x6", "x7", "x8", "x9", "x10",
                 "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return x0;
}

static inline uint32_t
pmu_rd(uint32_t off)
{
	return *(volatile uint32_t *)(pmu + off);
}

static int
pd_off(uint32_t i)
{
	const struct zpd *p = &zpds[i];

	if ((pmu_rd(p->conf + 4) & 1) == 0) {
		return 0;
	}
	if (p->cmu != 0) {
		vm_offset_t cmu = ml_io_map(p->cmu, 0x4000);
		if (cmu == 0) {
			return -1;
		}
		if (p->conf == 0x2480) {
			hakios_camera_cmu_save(cmu);    /* (zuma_camera_fe.c switches it on again) */
		}
		volatile uint32_t *opt = (volatile uint32_t *)(cmu + 0x800);
		*opt = *opt & ~(1u << 24);
	}
	if (smc4(SMC_PRIV_REG, PMU_PA + p->conf, 1, pmu_rd(p->conf) & ~1u) != 0) {
		return -1;
	}
	for (uint32_t t = 0; t < 1000; t++) {          /* up to 10 ms */
		if ((pmu_rd(p->conf + 4) & 1) == 0) {
			return 1;
		}
		delay(10);
	}
	return -1;
}

bool hakios_zuma_pd_is_on(const char *name);
bool
hakios_zuma_pd_is_on(const char *name)
{
	for (uint32_t i = 0; pmu != 0 && i < NPD; i++) {
		if (strcmp(zpds[i].name, name) == 0) {
			return pmu_rd(zpds[i].conf + 4) & 1;
		}
	}
	return false;
}

static int
pd_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[900];
	size_t n = 0;

	if (pmu == 0) {
		return ENODEV;
	}
	for (uint32_t i = 0; i < NPD && n < sizeof(buf) - 40; i++) {
		n += snprintf(buf + n, sizeof(buf) - n, "%s %s%s%s; ", zpds[i].name, (pmu_rd(zpds[i].conf + 4) & 1) ? "on" : "off",
		    pd_was[i] ? "" : " (was off)", pd_result[i] == 1 ? " (switched off)" : pd_result[i] < 0 ? " (REFUSED)" : "");
	}
	return SYSCTL_OUT(req, buf, MIN(n, sizeof(buf)));
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, pd, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, pd_sysctl, "A",
    "zuma's power domains");

void hakios_zuma_pd_init(void);
void
hakios_zuma_pd_init(void)
{
	uint32_t on = 1, n = 0;
	char line[400];
	size_t at = 0;

	pmu = ml_io_map(PMU_PA, PMU_SIZE);
	if (pmu == 0) {
		return;
	}
	(void)PE_parse_boot_argn("zpd_off", &on, sizeof(on));
	for (uint32_t i = 0; i < NPD; i++) {
		pd_was[i] = pmu_rd(zpds[i].conf + 4) & 1;
		if (on && zpds[i].off) {
			pd_result[i] = pd_off(i);
			if (pd_result[i] != 0 && at < sizeof(line) - 24) {
				at += (size_t)snprintf(line + at, sizeof(line) - at, " %s%s", zpds[i].name, pd_result[i] > 0 ? "" : "(REFUSED)");
				n += pd_result[i] > 0;
			}
		}
	}
	line[MIN(at, sizeof(line) - 1)] = 0;
	printf("zuma pd: %u unused power domains switched off:%s%s\n", n, at ? line : " none", on ? "" : " (zpd_off=0)");
}

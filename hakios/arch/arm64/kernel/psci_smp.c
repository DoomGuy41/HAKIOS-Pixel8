/*
 * More than one processor on generic (non-Apple) ARMv8 boards.
 *
 * On Apple hardware the other cores are powered up by closed drivers. Here
 * the firmware does it, through the standard power interface of ARM systems
 * (PSCI): CPU_ON starts a core at an address of the caller's choice, CPU_OFF
 * stops the calling core for good. The address we give is the kernel's own
 * reset vector (LowResetVectorBase in start.s), so that a new core takes the
 * path Apple's cores take: it finds its cpu data by its MPIDR, turns the MMU
 * on and comes out in arm_init_cpu(). The calls are made with SMC or, under
 * a hypervisor that implements them itself, with HVC; the boot loader says
 * which (/chosen/psci-method).
 *
 * The platform expert (iokit/Kernel/GenericARMPE.cpp) registers the cores of
 * the device tree and starts them here, one after the other. Signals between
 * processors are interrupts of the GIC (gic_v3_irq.c).
 *
 * A new core begins with its MMU and caches off, and what it reads then it
 * reads from memory. On real hardware that is not the same as what the
 * running processors see: under Qualcomm's hypervisor (the phone this was
 * written for) a line that is dirty in another core's cache is simply not
 * there yet. QEMU has no cache and shows none of this. So before CPU_ON
 * everything that core will read before its MMU is on is written back to
 * memory (psci_smp_start_cpu()), and what it writes in that state is read
 * only after throwing away the reader's cached copy.
 *
 * The other half is the way out. The kernel ends by returning to the boot
 * loader (loader_return.c), and the loader gets back only what it started:
 * one core, the boot processor's. psci_smp_stop_others() makes every other
 * core switch itself off first, wherever it is.
 */
#include <mach/mach_types.h>
#include <kern/clock.h>
#include <kern/cpu_number.h>
#include <kern/debug.h>
#include <kern/kalloc.h>
#include <kern/misc_protos.h>
#include <libkern/kernel_mach_header.h>
#include <machine/atomic.h>

#include <kern/processor.h>

/*
 * The boot processor's number. (Not master_cpu, which nothing set in this kernel: at -1 the boot
 * processor took itself for another core at the return to the loader.)
 */
static inline int
psci_smp_boot_cpu(void)
{
	return master_processor->cpu_id;
}
#include <arm/caches_internal.h>
#include <arm/cpu_data_internal.h>
#include <arm/cpu_internal.h>
#include <arm/machine_routines.h>
#include <arm64/proc_reg.h>
#include <arm64/psci_smp.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <pexpert/arm64/board_config.h>
#include <vm/pmap.h>

extern void loader_log_line(const char *line);     /* osfmk/arm64/loader_return.c: the log the loader keeps whole */

#if defined(GENERIC_PSCI_SMP)

#define PSCI_CPU_OFF            0x84000002u
#define PSCI_CPU_ON             0xC4000003u
#define PSCI_AFFINITY_INFO      0xC4000004u
#define PSCI_SYSTEM_RESET       0x84000009u
#define PSCI_AFFINITY_OFF       1

#define PSCI_SMP_START_SECONDS  5       /* how long a started core is waited for */
#define PSCI_SMP_STOP_SECONDS   3       /* ... and the cores that were told to stop */

extern void loader_return(void);
extern void loader_log_putc(char c);
extern unsigned long gVirtBase, gPhysBase;

/* The firmware is called with HVC, not SMC. (start.s reads this too, at its physical address.) */
uint32_t psci_smp_hvc;

/*
 * hakios: where the loader wants the other cores started (/chosen/hakios,secondary-entry), 0 if
 * nowhere in particular. Its code puts the pointer-authentication keys in place first -- under
 * Qualcomm's hypervisor the kernel's own writes to those registers do not take -- and goes on to the
 * address given as the CPU_ON context, the kernel's reset vector.
 */
static uint64_t psci_smp_loader_entry;

/*
 * Left by a core that took an exception between its first instruction and the kernel's vectors
 * (Lsecondary_early_exception in start.s). That core writes it with its cache off; it has a
 * cache line to itself so that looking at memory does not disturb anything else.
 */
struct psci_smp_start_fault {
	uint64_t valid, mpidr, esr, elr, far, lr, sp, unused;
} psci_smp_start_fault __attribute__((aligned(64)));
_Static_assert(sizeof(struct psci_smp_start_fault) == 64, "one cache line");

static uint32_t psci_smp_cpu_stage[MAX_CPUS];   /* PSCI_SMP_CPU_*, by cpu number */
static uint32_t psci_smp_started;               /* a bit per core that CPU_ON was granted for */

static int      psci_smp_stop_owner = -1;       /* the processor that began the return to the boot loader */
static bool     psci_smp_boot_wanted;           /* it was not the boot processor: that one is to finish */
static bool     psci_smp_boot_busy;             /* ... and has begun to */
static bool     psci_smp_stopping;              /* every other core switches itself off */

static int64_t
psci_call(uint64_t function, uint64_t arg1, uint64_t arg2, uint64_t arg3)
{
	register uint64_t x0 __asm__("x0") = function;
	register uint64_t x1 __asm__("x1") = arg1;
	register uint64_t x2 __asm__("x2") = arg2;
	register uint64_t x3 __asm__("x3") = arg3;

	if (psci_smp_hvc) {
		__asm__ volatile ("hvc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3) : :
                    "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
	} else {
		__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3) : :
                    "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
	}
	return (int64_t)x0;
}

static const char *psci_error(int64_t status);

/*
 * The whole phone restarted by its firmware: it comes up as it does from the power key, in Android. The
 * way out when the loader is no longer there to return to (its USB gone while the kernel runs on), which
 * loader_return() would only hang in. Returns only if the firmware refuses.
 */
void
psci_system_reset(void)
{
	int64_t status = psci_call(PSCI_SYSTEM_RESET, 0, 0, 0);

	printf("psci: SYSTEM_RESET was refused: %s\n", psci_error(status));
}

static const char *
psci_error(int64_t status)
{
	static const char *const names[] = {
		"success", "not supported", "invalid parameters", "denied", "already on", "on pending",
		"internal failure", "not present", "disabled", "invalid address",
	};

	return (status <= 0 && status > -(int64_t)(sizeof(names) / sizeof(names[0]))) ? names[-status] : "?";
}

void
psci_smp_init(void)
{
	DTEntry chosen;
	void const *prop;
	unsigned int size;

	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess &&
	    SecureDTGetProperty(chosen, "psci-method", &prop, &size) == kSuccess &&
	    size >= 3 && strncmp((const char *)prop, "hvc", 3) == 0) {
		psci_smp_hvc = 1;
	}
	{
		extern void loader_log_line(const char *line);
		char line[120];
		int found = SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess &&
		    SecureDTGetProperty(chosen, "hakios,secondary-entry", &prop, &size) == kSuccess;

		if (found && size == sizeof(uint64_t)) {
			memcpy(&psci_smp_loader_entry, prop, sizeof(psci_smp_loader_entry));
		}
		snprintf(line, sizeof(line), "hakios: psci_smp_init: secondary-entry %s, size %u, 0x%llx\n",
		    found ? "found" : "not found", found ? size : 0, psci_smp_loader_entry);
		loader_log_line(line);
	}
	{
		extern void psci_smp_idle_init(void);
		psci_smp_idle_init();           /* the power-down idle's switch (boot-arg zc2) */
	}
}

/* A processor other than the boot processor says how far it has come. */
void
psci_smp_cpu_reached(uint32_t stage)
{
	os_atomic_store(&psci_smp_cpu_stage[cpu_number()], stage, release);
}

/* ... all the way: from GenericARMCPU::initCPU(), where the scheduler takes it. */
void
psci_smp_cpu_running(void)
{
	psci_smp_cpu_reached(PSCI_SMP_CPU_RUNNING);
	/*
	 * A core whose start was given up on, arriving after the others were told to stop: its own interrupt controller's
	 * start cleared the stop it was sent, and it would run on into the loader's next kernel. It stops here.
	 */
	if (os_atomic_load(&psci_smp_stopping, acquire)) {
		psci_smp_cpu_off();
	}
}

static void
psci_smp_clean_segment(const char *name)
{
	unsigned long size = 0;
	vm_offset_t start = (vm_offset_t)getsegdatafromheader(&_mh_execute_header, name, &size);

	if (start != 0 && size != 0) {
		CleanPoC_DcacheRegion(start, size);
	}
}

/*
 * Start a registered processor: the platform's half of cpu_start(). Waits until the core has
 * joined the scheduler, and says what became of it if it has not: on a phone the log is all
 * there is to go by.
 */
kern_return_t
psci_smp_start_cpu(int cpu)
{
	cpu_data_t *cdp = cpu_datap(cpu);
	uint32_t phys_id = cdp->cpu_phys_id, stage;
	uint64_t entry = ml_static_vtop((vm_offset_t)&LowResetVectorBase);
	uint64_t now, deadline;
	int64_t status;
	bool faulted = false;
	static bool psci_smp_init_done;

	/* (psci_smp_init() is not on every way here: read /chosen once, whoever starts the first core) */
	if (!psci_smp_init_done) {
		psci_smp_init_done = true;
		psci_smp_init();
	}

	/*
	 * What that core reads with its MMU off: the code and the page tables of start.s, and what
	 * the reset vector finds its way by (ResetHandlerData, CpuDataEntries, the boot arguments,
	 * cpu_ttep, psci_smp_hvc ...), all of it in the kernel's own segments; and the cpu data of
	 * every processor, which the reset vector goes through looking for its own.
	 * Clean, not flush: the processors that are running keep using all of it.
	 */
	psci_smp_start_fault.valid = 0;
	psci_smp_clean_segment("__TEXT");
	psci_smp_clean_segment("__DATA_CONST");
	psci_smp_clean_segment("__TEXT_EXEC");
	psci_smp_clean_segment("__DATA");
	psci_smp_clean_segment("__BOOTDATA");
	for (int other = 0; other <= ml_get_max_cpu_number(); other++) {
		if (cpu_datap(other) != NULL) {
			CleanPoC_DcacheRegion((vm_offset_t)cpu_datap(other), sizeof(cpu_data_t));
		}
	}
	__builtin_arm_dsb(DSB_SY);

	os_atomic_store(&psci_smp_cpu_stage[cpu], PSCI_SMP_CPU_ASKED, release);
	/*
	 * Counted among the started before the firmware is asked, not once it has answered: the core may run before
	 * CPU_ON comes back here (this thread can be preempted right after it), and a core that ends the system
	 * meanwhile (psci_smp_stop_others()) took itself for the only one and went on to the boot loader, or was
	 * not told to stop.
	 */
	os_atomic_or(&psci_smp_started, 1u << cpu, release);
	{
		extern void loader_log_line(const char *line);
		char line[120];
		snprintf(line, sizeof(line), "hakios: psci CPU_ON cpu %d (MPIDR 0x%x) at 0x%llx, kernel entry 0x%llx\n", cpu,
		    phys_id, psci_smp_loader_entry ? psci_smp_loader_entry : entry, entry);
		loader_log_line(line);
	}
	if (psci_smp_loader_entry != 0) {
		status = psci_call(PSCI_CPU_ON, phys_id, psci_smp_loader_entry, entry);
	} else {
		status = psci_call(PSCI_CPU_ON, phys_id, entry, 0);
	}
	if (status != 0) {
		os_atomic_andnot(&psci_smp_started, 1u << cpu, relaxed);
		os_atomic_store(&psci_smp_cpu_stage[cpu], 0, release);
		printf("psci: cpu %d (MPIDR 0x%x) was not started: the firmware answers %lld (%s)\n",
		    cpu, phys_id, status, psci_error(status));
		return KERN_FAILURE;
	}

	clock_interval_to_deadline(PSCI_SMP_START_SECONDS, NSEC_PER_SEC, &deadline);
	do {
		stage = os_atomic_load(&psci_smp_cpu_stage[cpu], acquire);
		if (stage >= PSCI_SMP_CPU_RUNNING) {
			return KERN_SUCCESS;
		}
		/* memory, not this processor's copy of it */
		FlushPoC_DcacheRegion((vm_offset_t)&psci_smp_start_fault, sizeof(psci_smp_start_fault));
		/*
		 * ... and the note of this core, by its MPIDR (Aff2 to Aff0, as the reset vector compares them): one
		 * whose start was given up on earlier can take its exception only now, while this one is waited for.
		 */
		faulted = psci_smp_start_fault.valid != 0 && (psci_smp_start_fault.mpidr & 0xFFFFFF) == (phys_id & 0xFFFFFF);
		if (faulted) {
			break;
		}
		delay_for_interval(1, NSEC_PER_MSEC);
		now = mach_absolute_time();
	} while (now < deadline);

	if (faulted) {
		struct psci_smp_start_fault *f = &psci_smp_start_fault;
		uint64_t to_virtual = gVirtBase - gPhysBase;

		printf("psci: cpu %d (MPIDR 0x%llx) took an exception on its way in and has switched itself off: "
		    "ESR 0x%llx ELR 0x%llx FAR 0x%llx LR 0x%llx SP 0x%llx (ELR and LR as kernel addresses: 0x%llx 0x%llx)\n",
		    cpu, f->mpidr, f->esr, f->elr, f->far, f->lr, f->sp, f->elr + to_virtual, f->lr + to_virtual);
		os_atomic_andnot(&psci_smp_started, 1u << cpu, relaxed);        /* nothing of it is left to stop */
	} else {
		printf("psci: cpu %d (MPIDR 0x%x) was started %d seconds ago and has not joined: %s\n",
		    cpu, phys_id, PSCI_SMP_START_SECONDS,
		    stage >= PSCI_SMP_CPU_IN_KERNEL ? "it got as far as arm_init_cpu()" : "no sign of it since the firmware took the request");
	}
	return KERN_FAILURE;
}

/*
 * The calling processor switches itself off, for the end of the system (SYSTEM_ENDS: the drivers' shared interrupts go
 * with it) or for its sleep (they stay, for the boot processor to take on waking).
 */
static void __dead2
psci_smp_switch_off(bool system_ends)
{
	__builtin_arm_wsr("DAIFSet", DAIFSC_ALL);
	/* leave nothing behind that would interrupt a core that is no longer there */
	__builtin_arm_wsr64("CNTV_CTL_EL0", CNTV_CTL_EL0_IMASKED);
	if (system_ends) {
		gic_v3_irq_quiesce();
	}
	gic_v3_irq_cpu_shutdown();
	os_atomic_store(&psci_smp_cpu_stage[cpu_number()], PSCI_SMP_CPU_OFF, release);
	__builtin_arm_dsb(DSB_SY);

	(void) psci_call(PSCI_CPU_OFF, 0, 0, 0);
	for (;;) {
		__builtin_arm_wfi();    /* the firmware refused: stay out of the way all the same */
	}
}

/* The calling processor switches itself off. Its interrupted work, if any, is abandoned where it was: only for the end of the system. */
void
psci_smp_cpu_off(void)
{
	psci_smp_switch_off(true);
}

static void
psci_smp_note(const char *what, int cpu)
{
	static const char prefix[] = "\npsci: cpu ";

	for (const char *c = prefix; *c; c++) {
		loader_log_putc(*c);
	}
	loader_log_putc((char)('0' + cpu));
	for (const char *c = what; *c; c++) {
		loader_log_putc(*c);
	}
}

/* Tell every core but this one to switch itself off (psci_smp_stop_here() is where they hear it). */
static void
psci_smp_stop_rest(void)
{
	int me = cpu_number(), max_cpu = ml_get_max_cpu_number();

	os_atomic_store(&psci_smp_stopping, true, release);
	__builtin_arm_dsb(DSB_SY);
	for (int cpu = 0; cpu <= max_cpu; cpu++) {
		cpu_data_t *cdp = cpu_datap(cpu);

		if (cpu != me && cdp != NULL && (cpu == psci_smp_boot_cpu() || (psci_smp_started & (1u << cpu)))) {
			gic_v3_irq_signal_stop(cdp->cpu_phys_id);
		}
	}
	/* for those that wait with their interrupts off (wait_while_mp_kdp_trap(), after a panic) */
	__builtin_arm_sev();
}

/*
 * The system is going back to the boot loader (loader_return()). Returns on the boot processor
 * only, once the other cores are off -- or have been given up on. On any other processor it
 * does not return: that one hands the job to the boot processor, which the loader's side of
 * the return belongs to, and switches itself off like the rest.
 */
void
psci_smp_stop_others(void)
{
	int me, max_cpu;
	uint64_t now, deadline;

	if (psci_smp_started == 0) {
		return;                 /* there is only this one */
	}
	__builtin_arm_wsr("DAIFSet", DAIFSC_ALL);
	me = cpu_number();
	max_cpu = ml_get_max_cpu_number();
	if (!os_atomic_cmpxchg(&psci_smp_stop_owner, -1, me, acq_rel) && psci_smp_stop_owner != me && me != psci_smp_boot_cpu()) {
		psci_smp_cpu_off();     /* another processor is at it already */
	}

	if (me != psci_smp_boot_cpu()) {
		/*
		 * Nobody is stopped before the boot processor has answered: a core that is switched
		 * off while it holds a lock the boot processor is waiting for would take the return
		 * with it.
		 */
		psci_smp_note(" ends the system: the return to the boot loader is the boot processor's to make\n", me);
		os_atomic_store(&psci_smp_boot_wanted, true, release);
		__builtin_arm_dsb(DSB_SY);
		gic_v3_irq_signal_stop(cpu_datap(psci_smp_boot_cpu())->cpu_phys_id);
		__builtin_arm_sev();
		now = mach_absolute_time();
		nanoseconds_to_absolutetime(PSCI_SMP_STOP_SECONDS * NSEC_PER_SEC, &deadline);
		deadline += now;
		while (!os_atomic_load(&psci_smp_stopping, acquire) && now < deadline) {
			now = mach_absolute_time();
		}
		if (!os_atomic_load(&psci_smp_stopping, acquire)) {
			/*
			 * It does not hear (stuck with its interrupts off). There is no return without
			 * it; a loader that watches from its own core will find the kernel silent and
			 * take the log as it is, and so this goes into the log.
			 */
			psci_smp_note(" cannot return to the boot loader and the boot processor does not answer: all cores stop here\n", me);
			psci_smp_stop_rest();
		}
		psci_smp_cpu_off();
	}

	psci_smp_stop_rest();
	now = mach_absolute_time();
	nanoseconds_to_absolutetime(PSCI_SMP_STOP_SECONDS * NSEC_PER_SEC, &deadline);
	deadline += now;
	for (int cpu = 0; cpu <= max_cpu; cpu++) {
		cpu_data_t *cdp = cpu_datap(cpu);

		if (cpu == me || cdp == NULL || !(psci_smp_started & (1u << cpu))) {
			continue;
		}
		while (now < deadline) {
			if (os_atomic_load(&psci_smp_cpu_stage[cpu], acquire) == PSCI_SMP_CPU_OFF) {
				/* it has said it is going; the firmware knows when it has gone (if it can tell at all) */
				int64_t state = psci_call(PSCI_AFFINITY_INFO, cdp->cpu_phys_id, 0, 0);

				if (state == PSCI_AFFINITY_OFF || state < 0) {
					break;
				}
			}
			now = mach_absolute_time();
		}
		if (os_atomic_load(&psci_smp_cpu_stage[cpu], acquire) != PSCI_SMP_CPU_OFF &&
		    psci_call(PSCI_AFFINITY_INFO, cdp->cpu_phys_id, 0, 0) != PSCI_AFFINITY_OFF) {
			psci_smp_note(" did not stop: it is left running\n", cpu);
		}
	}
}

/*
 * Where a processor learns that the system is ending: the interrupt psci_smp_stop_rest() sends,
 * and the loop in which the processors wait while another one panics (they have their
 * interrupts off there). Comes back if there is nothing of the kind going on.
 */
void
psci_smp_stop_here(void)
{
	if (psci_smp_started == 0) {
		return;
	}
	if (cpu_number() != psci_smp_boot_cpu()) {
		if (os_atomic_load(&psci_smp_stopping, acquire)) {
			psci_smp_cpu_off();
		}
		return;
	}
	if (os_atomic_load(&psci_smp_boot_wanted, acquire) && !psci_smp_boot_busy) {
		psci_smp_boot_busy = true;
		loader_return();        /* stops the rest (psci_smp_stop_others()); back only if no loader listens */
		for (;;) {
			__builtin_arm_wfi();
		}
	}
}


/*
 * Any other processor at the system's sleep (GenericARMCPU::quiesceCPU(), at the end of cpu_sleep()): it says it is on
 * its way, as Apple's do in ml_arm_sleep() -- the processor that took it down waits for that (cpu_exit_wait(), a panic
 * after 10 s), and so does the boot processor before it sleeps itself -- and switches itself off. It comes back through
 * CPU_ON on waking (processor_wake(), psci_smp_start_cpu()); its state is the scheduler's, saved before it came here.
 */
extern uint32_t hakios_sicd;                    /* below: how deep the system sleeps */
static uint32_t psci_sleep_gone;                /* the processors switched off for it */

/*
 * What this core's going means to the PMU (its CPU_INFORM), as Linux says it (exynos-cpupm.c cpuhp_cpupm_offline()): 1,
 * the core alone; 2 ("CPD") for the last one of its cluster: the cluster goes with it. Without it the clusters stay on, and
 * the APM, asked for SICD, waits for them until its watchdog bites (the phone restarted, 2026-12-23).
 */
static void
psci_sleep_cluster_hint(void)
{
	const uint32_t core = (getCpuDatap()->cpu_phys_id >> 8) & 0xF, cl = core < 4 ? 0 : core < 8 ? 1 : 2;
	const uint32_t gone = os_atomic_or(&psci_sleep_gone, 1u << cpu_number(), acq_rel);
	bool last = cl != 0;

	for (int cpu = 0; cpu <= ml_get_max_cpu_number(); cpu++) {
		const uint32_t other = cpu_datap(cpu) == NULL ? 0 : (cpu_datap(cpu)->cpu_phys_id >> 8) & 0xF;

		if (cpu_datap(cpu) != NULL && (other < 4 ? 0 : other < 8 ? 1 : 2) == cl && (gone & (1u << cpu)) == 0) {
			last = false;
		}
	}
	(void)psci_call(0x82000504u, 0x15460860ull + 4 * core, 1, last ? 2 : 1);
}

void
psci_smp_cpu_sleep(void)
{
	char line[60];

	snprintf(line, sizeof(line), "hakios: sleep: cpu %d switches off\n", cpu_number());
	loader_log_line(line);
	if (hakios_sicd != 0) {
		psci_sleep_cluster_hint();
	}
	getCpuDatap()->cpu_sleep_token = ARM_CPU_ON_SLEEP_PATH;
	__builtin_arm_dsb(DSB_SY);
	psci_smp_switch_off(false);
}

/*
 * The system's sleep, on the boot processor: where Apple's processors power down, at the end of IOCPUSleepKernel()
 * (processor_sleep() -> cpu_sleep() -> PE_cpu_machine_quiesce() -> GenericARMCPU::quiesceCPU()). The other processors
 * have switched themselves off by then (CPU_OFF, quiesceCPU on each), and IOCPUSleepKernel() starts them again on wake.
 * This one stays on -- its state is the kernel's, which nothing here could restore -- and waits in WFI, with nothing but
 * its own virtual timer let through to it (gic_v3_irq_sleep_enter()): ten times a second it looks at the power button
 * (bsd/dev/board/buttons.c) and the clock, and every ten seconds it feeds the hypervisor's watchdog and the heartbeat a
 * watching loader goes by (osfmk/arm64/loader_return.c). Interrupts of the devices stay pending meanwhile and are taken
 * on waking. It wakes for:
 *   - the power button;
 *   - a wake asked for (psci_sleep_wake_at: powerd's "wake", the alarms and maintenance of iokit/Kernel/GenericARMPE.cpp);
 *   - the host's request to end the run (the loader's), so that it ends as any other;
 *   - boot-arg sleep_wake_after=SECONDS, after so long (for tests with nobody at the phone).
 * Waking is Apple's way back from a power-down without the power-down: arm_init_cpu() on this processor, as its reset
 * vector would go -- as Apple's own virtual machines do in their sleep tests (ml_arm_sleep(), test_sleep_in_vm).
 * mach_absolute_time() stops across the sleep (wake_abstime, cpu_timebase_init()); the counter goes on, and the time of
 * day is read from it (GenericARMPE::getGMTTimeOfDay()), so the calendar takes in the time asleep when it is read again
 * on waking (clock_wakeup_calendar()).
 */
#define PSCI_SLEEP_TICK_MS      100
#define PSCI_SLEEP_ALIVE_S      10
#define PSCI_CPU_SUSPEND        0xC4000001u

uint64_t psci_sleep_wake_at;            /* mach_absolute_time() of a wake asked for, 0: none */
char psci_sleep_last[512];              /* the last sleep's summary line (kern.hakios.sleeplast, zuma_wdt.c) */

extern bool hakios_buttons_power_down(void);
extern volatile bool hakios_buttons_woke;
bool (*hakios_cable_wake_hook)(void);           /* zuma_battery.c: something at the USB-C port (a plug, a charger's message) */
void (*hakios_aod_tick_hook)(void);             /* MiniIOMobileFramebuffer.cpp: the always-on display's next frame */
extern bool hakios_sleep_alive(bool feed);
extern bool hakios_ufs_sleep(void);             /* bsd/dev/board/zuma_ufs.c */
extern void hakios_wifi_sleep(void);            /* bsd/dev/board/zuma_wlan.c */
extern void hakios_wifi_sleep_tick(void);
extern uint32_t akita_pcie_state(void);         /* LTSSM state << 8 | PCS PM state (5, 6: L1.2) */
extern void gic_v3_irq_sleep_enter(void);
extern void gic_v3_irq_sleep_exit(void);
extern uint64_t wake_abstime;
extern void arm_init_cpu(cpu_data_t *cpu_data_ptr, uint64_t hib_header_phys);

static uint64_t
psci_sleep_counter(void)
{
	__builtin_arm_isb(ISB_SY);
	return __builtin_arm_rsr64("CNTVCT_EL0");
}

/* so many ticks of the counter from now, for an interval in mach_absolute_time() (a day of it fits) */
static uint64_t
psci_sleep_ticks(uint64_t abstime, uint64_t frequency)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(abstime, &ns);
	return ns / 1000 * frequency / 1000000;
}

/*
 * hakios: deeper than WFI. The boot processor powers itself down between its looks (CPU_SUSPEND, as the others in idle),
 * and as the last one of the system with the PMU told so (its CPU_INFORM 3, "SICD") and what may end it: the APM can
 * then switch off the clusters and the memory; the blocks keep their state. exynos-cpupm.c enter_power_mode(),
 * flexpmu_cal_system_zuma.h. It comes back through the reset vector (arm_init_idle_cpu -> psci_sleep_resumed()) on a
 * stack of its own, and from there to where it was: psci_ctx_save() returns a second time, 1.
 * (No SIMD registers in it: the kernel uses none here, and they trap.)
 * Its own timer stops with it: the board's (MCT v3, comparator 0) ends the power-down. hakios_sicd: 0 WFI, 1 the
 * processor alone, 3 SICD (kern.hakios.sicd, boot-arg zsicd).
 */
#define ZUMA_SMC_PRIV_REG       0x82000504u             /* BL31: write a PMU register (address, 1, value) */
#define ZUMA_PMU                0x15460000ull
#define ZUMA_INTGEN             0x15470000ull
#define ZUMA_MCT                0x100D0000ull
#define ZUMA_MCT_INTID          (32 + 758)
uint32_t hakios_sicd;
uint32_t hakios_sicd_tick = PSCI_SLEEP_TICK_MS;
bool hakios_aod_lit;                                    /* MiniIOMobileFramebuffer.cpp: the panel's pipe is in use */
extern bool zacpm_flushed(void);                        /* bsd/dev/board/zuma_acpm.c: no message to the APM under way */
static uint32_t sicd_busy;
static uint32_t sicd_tries, sicd_back, sicd_refused, sicd_stat, sicd_stat2;
static int64_t sicd_status;
static uint64_t sicd_ticks;
static bool sicd_down;
static vm_offset_t sicd_pmu, sicd_intgen, sicd_mct;
static uint64_t sicd_ctx[24];
static uint8_t sicd_stack[16384] __attribute__((aligned(16)));
extern uintptr_t resume_idle_cpu;
extern void gic_v3_irq_deep_enter(uint32_t intid);
extern void gic_v3_irq_deep_exit(uint32_t intid);
int psci_ctx_save(uint64_t *ctx) __attribute__((returns_twice));
void psci_ctx_restore(uint64_t *ctx) __attribute__((noreturn));
void psci_sleep_resumed(void);
void psci_sleep_deep_init(void);

__asm__(
	".text\n.align 2\n.globl _psci_ctx_save\n_psci_ctx_save:\n"
	"stp x19, x20, [x0, #0]\nstp x21, x22, [x0, #16]\nstp x23, x24, [x0, #32]\nstp x25, x26, [x0, #48]\n"
	"stp x27, x28, [x0, #64]\nstp x29, x30, [x0, #80]\nmov x1, sp\nstr x1, [x0, #96]\nmov w0, #0\nret\n"
	".globl _psci_ctx_restore\n_psci_ctx_restore:\n"
	"ldp x19, x20, [x0, #0]\nldp x21, x22, [x0, #16]\nldp x23, x24, [x0, #32]\nldp x25, x26, [x0, #48]\n"
	"ldp x27, x28, [x0, #64]\nldp x29, x30, [x0, #80]\nldr x1, [x0, #96]\nmov sp, x1\nmov w0, #1\nret\n");

/* the registers can only be mapped while the system is awake (zuma_acpm.c, when the level is set) */
void
psci_sleep_deep_init(void)
{
	if (sicd_mct == 0) {
		sicd_pmu = ml_io_map(ZUMA_PMU, 0x4000);
		sicd_intgen = ml_io_map(ZUMA_INTGEN, 0x4000);
		sicd_mct = ml_io_map(ZUMA_MCT, 0x1000);
	}
}

static void
sicd_pmu_write(uint32_t offset, uint32_t value)
{
	(void)psci_call(ZUMA_SMC_PRIV_REG, ZUMA_PMU + offset, 1, value);
}

#define SICD_REG(base, o)       (*(volatile uint32_t *)((base) + (o)))

static void
sicd_clear_pending(uint32_t group, uint32_t mask)
{
	(void)psci_call(ZUMA_SMC_PRIV_REG, ZUMA_INTGEN + group * 0x100 + 0xc, 1, SICD_REG(sicd_intgen, group * 0x100 + 8) & mask);
}

/* the MCT's comparator 0 off, its interrupt quiet */
static void
sicd_timer_stop(void)
{
	SICD_REG(sicd_mct, 0x210) = 0;
	for (unsigned i = 0; i < 100000 && SICD_REG(sicd_mct, 0x210) != 0; i++) {
		;
	}
	SICD_REG(sicd_mct, 0x208) = 0;
	SICD_REG(sicd_mct, 0x214) = 0;
	SICD_REG(sicd_mct, 0x218) = 1;
}

/* ... and set, so many ticks of 24.576 MHz from now (exynos_mct_v3.c) */
static void
sicd_timer_start(uint32_t ticks)
{
	sicd_timer_stop();
	SICD_REG(sicd_mct, 0x20c) = ticks;
	SICD_REG(sicd_mct, 0x214) = 1;
	SICD_REG(sicd_mct, 0x210) = 1;
	for (unsigned i = 0; i < 100000 && SICD_REG(sicd_mct, 0x210) != 1; i++) {
		;
	}
}

void
psci_sleep_resumed(void)
{
	if (sicd_down && cpu_number() == 0) {
		psci_ctx_restore(sicd_ctx);
	}
}

/* the processor down until the counter says UNTIL, or something ends it before: then the caller waits in WFI */
#define SICD_MARK(what)         do { if (sicd_tries <= 2) loader_log_line("hakios: sleep: deep: " what "\n"); } while (0)

static __attribute__((noinline)) void
psci_sleep_deep(cpu_data_t *cdp, uint32_t level, uint64_t until)
{
	static uint64_t cntkctl, bpr1, ctlr, igrpen1, pmr, before;
	static vm_offset_t stack_top;
	static uint64_t handler;
	uint64_t entry = ml_static_vtop((vm_offset_t)&LowResetVectorBase), arg = 0;
	bool refused = false;

	if (psci_smp_loader_entry != 0) {
		arg = entry;
		entry = psci_smp_loader_entry;
	}
	cntkctl = __builtin_arm_rsr64("CNTKCTL_EL1");
	pmr = __builtin_arm_rsr64("ICC_PMR_EL1");
	bpr1 = __builtin_arm_rsr64("ICC_BPR1_EL1");
	ctlr = __builtin_arm_rsr64("ICC_CTLR_EL1");
	igrpen1 = __builtin_arm_rsr64("ICC_IGRPEN1_EL1");
	__builtin_arm_wsr64("CNTV_CTL_EL0", CNTV_CTL_EL0_IMASKED);
	__builtin_arm_isb(ISB_SY);

	handler = cdp->cpu_reset_handler;
	stack_top = cdp->intstack_top;
	cdp->cpu_reset_handler = ml_static_vtop((vm_offset_t)&resume_idle_cpu);
	cdp->intstack_top = (vm_offset_t)&sicd_stack[sizeof(sicd_stack)];
	clean_dcache((vm_offset_t)cdp, sizeof(*cdp), FALSE);
	if (level >= 3) {
		sicd_pmu_write(0x3950, 0);
		sicd_pmu_write(0x3944, 0x0ff00000);     /* the cores' interrupts, nothing else */
		sicd_pmu_write(0x3970, 0);
		sicd_pmu_write(0x3964, 0);
		sicd_pmu_write(0x3a80, ~0u);
		sicd_pmu_write(0x3a84, ~0u);
		sicd_pmu_write(0x3a88, ~0u);
	}
	sicd_pmu_write(0x800, 1);
	sicd_tries++;
	before = psci_sleep_counter();
	SICD_MARK("timer");
	sicd_timer_start((uint32_t)(until - before));
	SICD_MARK("timer set, down");
	if (psci_ctx_save(sicd_ctx) == 0) {
		sicd_down = true;
		__builtin_arm_dsb(DSB_SY);
		sicd_pmu_write(0x860, level);
		sicd_status = psci_call(PSCI_CPU_SUSPEND, 0x10000, entry, arg);
		sicd_down = false;
		refused = true;
		SICD_MARK("refused");
	} else {
		sicd_down = false;
		__builtin_arm_wsr64("ICC_SRE_EL1", __builtin_arm_rsr64("ICC_SRE_EL1") | 1);
		__builtin_arm_isb(ISB_SY);
		__builtin_arm_wsr64("CNTKCTL_EL1", cntkctl);
		__builtin_arm_wsr64("CNTV_CTL_EL0", CNTV_CTL_EL0_IMASKED);
		__builtin_arm_wsr64("ICC_PMR_EL1", pmr);
		__builtin_arm_wsr64("ICC_BPR1_EL1", bpr1);
		__builtin_arm_wsr64("ICC_CTLR_EL1", ctlr);
		__builtin_arm_wsr64("ICC_IGRPEN1_EL1", igrpen1);
		__builtin_arm_isb(ISB_SY);
		SICD_MARK("back");
	}
	sicd_pmu_write(0x860, 0);
	sicd_timer_stop();
	SICD_MARK("timer stopped");
	if (level >= 3) {
		sicd_stat |= SICD_REG(sicd_pmu, 0x3950);
		sicd_stat2 |= SICD_REG(sicd_pmu, 0x3970);
		sicd_pmu_write(0x3944, 0);
		sicd_pmu_write(0x3964, 0);
		sicd_clear_pending(27, ~0u);
		sicd_clear_pending(31, ~0u);
		if (refused) {
			sicd_pmu_write(0x3a10, SICD_REG(sicd_pmu, 0x3a10) & ~(1u << 14));
			sicd_clear_pending(4, 1);
		}
	}
	if (refused) {
		sicd_refused++;
	} else {
		sicd_back++;
		sicd_ticks += psci_sleep_counter() - before;
	}
	cdp->cpu_reset_handler = handler;
	cdp->intstack_top = stack_top;
	clean_dcache((vm_offset_t)cdp, sizeof(*cdp), FALSE);
}

void
psci_smp_sleep_boot_cpu(void)
{
	cpu_data_t *cdp = getCpuDatap();
	uint64_t frequency = __builtin_arm_rsr64("CNTFRQ_EL0");
	uint64_t tick = frequency * PSCI_SLEEP_TICK_MS / 1000, alive = frequency * PSCI_SLEEP_ALIVE_S;
	uint64_t began, now, next, last_alive, wake_at = 0, test_at = 0, pending = 0, isr = 0, iar, other = 0;
	uint32_t after = 0, others_on = 0, looks = 0, early = 0, others = 0;
	const char *reason = NULL;
	char line[512];
	static uint32_t cable_quick;
	const uint32_t deep = sicd_mct != 0 ? hakios_sicd : 0;

	loader_log_line("hakios: sleep: the boot processor is the last one\n");
	/* the others have said they go (quiesceCPU); the firmware says when they have gone, if it can tell at all */
	for (int cpu = 0; cpu <= ml_get_max_cpu_number(); cpu++) {
		cpu_data_t *other = cpu_datap(cpu);
		uint64_t until = psci_sleep_counter() + 2 * frequency;
		int64_t state;

		if (other == NULL || other == cdp || !(psci_smp_started & (1u << cpu))) {
			continue;
		}
		while (other->cpu_sleep_token != ARM_CPU_ON_SLEEP_PATH && psci_sleep_counter() < until) {
			;
		}
		do {
			state = psci_call(PSCI_AFFINITY_INFO, other->cpu_phys_id, 0, 0);
		} while (state != PSCI_AFFINITY_OFF && state >= 0 && psci_sleep_counter() < until);
		if (state != PSCI_AFFINITY_OFF && state >= 0) {
			others_on++;
		}
	}

	const bool ufs_asleep = hakios_ufs_sleep();
	uint32_t l12 = 0, link = 0;
	hakios_wifi_sleep();

	/* what mach_absolute_time() says now is what it says on waking (ml_arm_sleep()) */
	wake_abstime = ml_get_timebase();
	cdp->cpu_sleep_token = ARM_CPU_ON_SLEEP_PATH;
	now = psci_sleep_counter();
	if (psci_sleep_wake_at != 0) {
		wake_at = now + (psci_sleep_wake_at > wake_abstime ? psci_sleep_ticks(psci_sleep_wake_at - wake_abstime, frequency) : 0);
	}
	if (PE_parse_boot_argn("sleep_wake_after", &after, sizeof(after)) && after != 0) {
		test_at = now + (uint64_t)after * frequency;
	}
	snprintf(line, sizeof(line), "hakios: sleep: the system sleeps (%u processor%s still on); it wakes for the power button%s%s\n",
	    others_on, others_on == 1 ? "" : "s", wake_at != 0 ? ", the wake asked for" : "", test_at != 0 ? ", sleep_wake_after" : "");
	loader_log_line(line);
	if (wake_at != 0) {
		snprintf(line, sizeof(line), "hakios: sleep: the wake asked for is in %llu s\n", (wake_at - now) / frequency);
		loader_log_line(line);
	}

	gic_v3_irq_sleep_enter();
	if (deep != 0) {
		sicd_tries = sicd_back = sicd_refused = sicd_stat = sicd_stat2 = 0;
		sicd_ticks = sicd_busy = 0;
		if (deep >= 3) {
			const uint64_t most = psci_sleep_counter() + frequency / 10;
			uint64_t quiet;

			while (!zacpm_flushed() && psci_sleep_counter() < most) {
				;
			}
			for (quiet = psci_sleep_counter() + frequency / 100; psci_sleep_counter() < quiet;) {
				;
			}
		}
		tick = frequency / 1000 * (hakios_sicd_tick >= 20 && hakios_sicd_tick <= 5000 ? hakios_sicd_tick : PSCI_SLEEP_TICK_MS);
		loader_log_line("hakios: sleep: deep: the timer's registers\n");
		SICD_REG(sicd_mct, 4) = 750;            /* 24.576 MHz / 32768 Hz, exact */
		SICD_REG(sicd_mct, 0x124) = 0;
		SICD_REG(sicd_mct, 0) = 0x100;          /* divided by 1 */
		SICD_REG(sicd_mct, 0x100) = 1;
		loader_log_line("hakios: sleep: deep: the interrupts\n");
		gic_v3_irq_deep_enter(ZUMA_MCT_INTID);
	}
	began = last_alive = now;
	next = now + tick;
	while (reason == NULL) {
		bool feed;

		if (deep != 0 && !hakios_aod_lit && next > psci_sleep_counter() + frequency / 200) {
			uint32_t level = deep;

			if (deep >= 3 && !zacpm_flushed()) {
				level = 1;
				sicd_busy++;
			}
			psci_sleep_deep(cdp, level, next);
		}
		__builtin_arm_wsr64("CNTV_CVAL_EL0", next);
		__builtin_arm_wsr64("CNTV_CTL_EL0", CNTV_CTL_EL0_ENABLE);
		__builtin_arm_isb(ISB_SY);
		__builtin_arm_dsb(DSB_SY);
		__builtin_arm_wfi();
		/*
		 * The timer's interrupt taken and ended, as gic_irq_handler() does, though with interrupts off: under the
		 * hypervisor it stays pending until it is, and every WFI after the first ended at once (some 3 million a
		 * second). Only it gets past the priority mask; anything else counted (it would be a bug).
		 */
		iar = __builtin_arm_rsr64("ICC_IAR1_EL1");
		if ((iar & 0xffffff) < 1020) {
			__builtin_arm_wsr64("ICC_EOIR1_EL1", iar);
			__builtin_arm_isb(ISB_SY);
			if ((iar & 0xffffff) != 27) {
				others++;
				other = iar & 0xffffff;
			}
		}
		now = psci_sleep_counter();
		if (now < next) {
			/* ended by something else than the timer: what the CPU interface had for it, the first time */
			if (early++ == 0) {
				pending = __builtin_arm_rsr64("ICC_HPPIR1_EL1");
				isr = __builtin_arm_rsr64("ISR_EL1");
			}
			continue;
		}
		__builtin_arm_wsr64("CNTV_CTL_EL0", CNTV_CTL_EL0_IMASKED);
		__builtin_arm_isb(ISB_SY);
		looks++;
		link = akita_pcie_state();
		hakios_wifi_sleep_tick();
		if (hakios_aod_tick_hook != NULL) {
			hakios_aod_tick_hook();
		}
		if ((link & 7) == 5 || (link & 7) == 6) {
			l12++;
		}
		next = now + tick;
		feed = now - last_alive >= alive;
		if (feed) {
			last_alive = now;
		}
		if (hakios_sleep_alive(feed)) {
			reason = "the host asks for the run to end";
		} else if (hakios_buttons_power_down()) {
			hakios_buttons_woke = true;
			reason = "the power button";
		} else if (cable_quick < 3 && hakios_cable_wake_hook != NULL && hakios_cable_wake_hook()) {
			/* (three such wakes in a row within a second of the sleep: something that does not clear; left alone) */
			cable_quick = now - began < frequency ? cable_quick + 1 : 0;
			reason = "the USB-C port";
		} else if (wake_at != 0 && now >= wake_at) {
			reason = "the wake asked for";
		} else if (test_at != 0 && now >= test_at) {
			reason = "sleep_wake_after";
		}
	}
	if (deep != 0) {
		gic_v3_irq_deep_exit(ZUMA_MCT_INTID);
	}
	psci_sleep_gone = 0;
	gic_v3_irq_sleep_exit();
	/*
	 * looks: ten a second. WFIs ended early: by something the priority mask let through, which a processor that sleeps
	 * should not have -- the first one's highest pending interrupt (ICC_HPPIR1_EL1, 1023: none) and ISR_EL1 (I 0x80,
	 * F 0x40) say what.
	 */
	if (now - began >= 10 * frequency) {
		cable_quick = 0;
	}
	snprintf(line, sizeof(line), "hakios: sleep: awake after %llu.%01llu s and %u looks: %s; %u WFIs ended early "
	    "(the first with interrupt %llu pending, ISR 0x%llx); %u other interrupts taken (the last %llu); UFS %s, PCIe L1.2 "
	    "in %u looks (last 0x%04x)\n",
	    (now - began) / frequency, (now - began) * 10 / frequency % 10, looks, reason, early, pending & 0xffffff, isr,
	    others, other, ufs_asleep ? "hibernated" : "awake", l12, link);
	if (deep != 0) {
		size_t at = strlen(line) - 1;

		snprintf(line + at, sizeof(line) - at, "; level %u: %u power-downs, %u came back by the reset vector (%llu ms down), "
		    "%u refused (the last %lld), %u with the APM busy, woken by 0x%x 0x%x\n", deep, sicd_tries, sicd_back, sicd_ticks * 1000 / frequency,
		    sicd_refused, sicd_status, sicd_busy, sicd_stat, sicd_stat2);
	}
	loader_log_line(line);
	strlcpy(psci_sleep_last, line, sizeof(psci_sleep_last));
	arm_init_cpu(cdp, 0);
	panic("arm_init_cpu() came back on waking");
}


/*
 * hakios: a core that has nothing to do for a while powers itself down (PSCI CPU_SUSPEND, power state 0x10000: zuma's
 * "C2", DT idle-states klein/makalu/makaluelp-cpu-sleep) instead of waiting in WFI, which only stops its clock. It
 * comes back through the reset vector like a core just started (its cpu_reset_handler is resume_idle_cpu since
 * cpu_machine_idle_init), into arm_init_idle_cpu and the idle thread again: nothing of the idle thread's state needs
 * keeping. Only when the next timer is further away than the state's least residency (A510 2 ms, A715 2.5 ms, X3
 * 3.5 ms: the DT's min-residency-us). Never core 0.
 *
 * With no monitor under the kernel (monitor.md M5) all of it is done here: BL31 refuses the state without the PMU's
 * hints, as Linux gives them (exynos-cpupm.c, pmucal_powermode_hint: PMU_INFORM0 = 1 once, the core's CPU_INFORM = 1
 * before the call and 0 after), and the core loses its timer's and its GIC CPU interface's registers, saved here and put
 * back in psci_smp_idle_resumed(). A refused or interrupted suspend returns, as from a WFI.
 *
 * psci_smp_c2: 1 on (kern.hakios.c2, boot-arg zc2).
 */
#define PSCI_FEATURES           0x8400000Au

/* whether the firmware has a PSCI call (its feature bits), negative: not (bsd/dev/board/zuma_acpm.c, kern.hakios.lpm) */
int psci_smp_feature(uint32_t function);
int
psci_smp_feature(uint32_t function)
{
	return (int)psci_call(PSCI_FEATURES, function, 0, 0);
}
uint32_t psci_smp_c2;
uint64_t psci_smp_c2_tries, psci_smp_c2_returned, psci_smp_c2_resumed, psci_smp_c2_short;
static uint64_t psci_smp_c2_min[3];

/*
 * The wake of a core in C2 (its own timer stops while it is powered down): core 0, which never powers down, broadcasts
 * it, as Linux's tick broadcast does -- each sleeping core's deadline (its rtcPop) is kept here; core 0's timer is set
 * for the earliest of them less the exit latency (setPop(), osfmk/arm/rtclock.c), and its timer interrupt sends the due
 * ones an IPI (rtclock_intr()); a core that goes to sleep with a deadline earlier than core 0's next timer has it set
 * again by an IPI (cpu_signal_handler_internal()). Until 2026-12-18 the monitor did it from core 0's trapped WFI, which
 * kept core 0 spinning through EL2 (100 000 WFE wake-ups a second) even in the system's sleep; with psci_c2_bcast the
 * monitor is built MON_TWI0=0 and core 0 waits in a real WFI (boot-arg zc2bc, default 1).
 */
#include <arm/rtclock.h>
#include <kern/timer_queue.h>
#include <arm/cpu_internal.h>
#define PSCI_C2_EARLY_US        400     /* the measured exit latency: 160-220 us */
uint32_t psci_c2_bcast = 1;
static uint64_t psci_c2_early;
static volatile uint64_t psci_c2_deadline[MAX_CPUS];     /* 0: not asleep */
static volatile uint32_t psci_c2_sent[MAX_CPUS];
static volatile uint32_t psci_c2_rearm;
static uint64_t psci_c2_xnu_pop = EndOfAllTime;          /* core 0: what the kernel itself asked of setPop() */
uint64_t psci_c2_kicks, psci_c2_rearms;

/* core 0, in setPop(): the deadline to set, earliest of its own and the sleeping cores' (less the latency) */
uint64_t psci_c2_pop(uint64_t time);
uint64_t
psci_c2_pop(uint64_t time)
{
	uint64_t pop = time;

	psci_c2_xnu_pop = time;
	__builtin_arm_dmb(DMB_ISH);
	for (int n = 1; n < MAX_CPUS; n++) {
		uint64_t d = psci_c2_deadline[n];

		if (d != 0 && !psci_c2_sent[n]) {
			d = d > psci_c2_early ? d - psci_c2_early : 0;
			if (d < pop) {
				pop = d;
			}
		}
	}
	return pop;
}

/* core 0, its timer interrupt: the sleeping cores whose deadline is near get an IPI */
void psci_c2_kick(uint64_t now);
void
psci_c2_kick(uint64_t now)
{
	for (int n = 1; n < MAX_CPUS; n++) {
		uint64_t d = psci_c2_deadline[n];

		if (d != 0 && !psci_c2_sent[n] && now + psci_c2_early >= d && cpu_datap(n) != NULL) {
			psci_c2_sent[n] = 1;
			psci_c2_kicks++;
			(void)cpu_signal(cpu_datap(n), SIGPnop, NULL, NULL);
		}
	}
}

/* core 0, an IPI: a core went to sleep with an earlier deadline than core 0's timer */
void psci_c2_ipi(void);
void
psci_c2_ipi(void)
{
	if (psci_c2_rearm && cpu_number() == 0) {
		spl_t s = splclock();

		psci_c2_rearm = 0;
		psci_c2_rearms++;
		(void)setPop(psci_c2_xnu_pop);
		splx(s);
	}
}

#define ZUMA_PMU_INFORM0        0x15460800ull           /* 1: C2 allowed */
#define ZUMA_PMU_CPU_INFORM(n)  (0x15460860ull + 4 * (n))       /* 1: C2 is what this core asks for */

/* what a core loses in C2 and nothing on XNU's way back from the reset vector sets again */
static struct psci_c2_state {
	uint64_t cntkctl, cntv_cval, cntv_ctl, pmr, bpr1, ctlr, igrpen1;
} psci_c2_state[MAX_CPUS];

bool psci_smp_idle_suspend(cpu_data_t *cdp);
extern void hakios_crumb(uint32_t place, uint32_t a, uint32_t b);
bool
psci_smp_idle_suspend(cpu_data_t *cdp)
{
	const uint32_t core = (cdp->cpu_phys_id >> 8) & 0xF;
	const uint32_t cl = core < 4 ? 0 : core < 8 ? 1 : 2;
	uint64_t entry, ctx;

	if (!os_atomic_load(&psci_smp_c2, relaxed) || core == 0) {
		return false;
	}
	if (psci_smp_c2_min[0] == 0) {
		nanoseconds_to_absolutetime(2000 * NSEC_PER_USEC, &psci_smp_c2_min[0]);
		nanoseconds_to_absolutetime(2500 * NSEC_PER_USEC, &psci_smp_c2_min[1]);
		nanoseconds_to_absolutetime(3500 * NSEC_PER_USEC, &psci_smp_c2_min[2]);
	}
	if (cdp->rtcPop <= mach_absolute_time() + psci_smp_c2_min[cl]) {
		os_atomic_inc(&psci_smp_c2_short, relaxed);
		return false;
	}
	entry = ml_static_vtop((vm_offset_t)&LowResetVectorBase);
	ctx = 0;
	if (psci_smp_loader_entry != 0) {
		ctx = entry;
		entry = psci_smp_loader_entry;
	}
	os_atomic_inc(&psci_smp_c2_tries, relaxed);
	if (psci_c2_bcast) {
		int me = cdp->cpu_number;

		psci_c2_sent[me] = 0;
		psci_c2_deadline[me] = cdp->rtcPop;
		__builtin_arm_dmb(DMB_ISH);
		/* (paired with psci_c2_pop(): either core 0 sees this deadline or this sees its later timer) */
		if (cdp->rtcPop - MIN(cdp->rtcPop, psci_c2_early) < cpu_datap(0)->rtcPop) {
			psci_c2_rearm = 1;
			(void)cpu_signal(cpu_datap(0), SIGPnop, NULL, NULL);
		}
	}
	{
		struct psci_c2_state *s = &psci_c2_state[cdp->cpu_number];
		static uint32_t allowed;

		s->cntkctl = __builtin_arm_rsr64("CNTKCTL_EL1");
		s->cntv_cval = __builtin_arm_rsr64("CNTV_CVAL_EL0");
		s->cntv_ctl = __builtin_arm_rsr64("CNTV_CTL_EL0");
		s->pmr = __builtin_arm_rsr64("ICC_PMR_EL1");
		s->bpr1 = __builtin_arm_rsr64("ICC_BPR1_EL1");
		s->ctlr = __builtin_arm_rsr64("ICC_CTLR_EL1");
		s->igrpen1 = __builtin_arm_rsr64("ICC_IGRPEN1_EL1");
		if (os_atomic_xchg(&allowed, 1, relaxed) == 0) {
			(void)psci_call(ZUMA_SMC_PRIV_REG, ZUMA_PMU_INFORM0, 1, 1);
		}
	}
	(void)psci_call(ZUMA_SMC_PRIV_REG, ZUMA_PMU_CPU_INFORM(core), 1, 1);
	hakios_crumb(16 + (uint32_t)cdp->cpu_number, 1, 0);
	(void)psci_call(PSCI_CPU_SUSPEND, 0x10000, entry, ctx);
	hakios_crumb(16 + (uint32_t)cdp->cpu_number, 2, 0);
	(void)psci_call(ZUMA_SMC_PRIV_REG, ZUMA_PMU_CPU_INFORM(core), 1, 0);
	psci_c2_deadline[cdp->cpu_number] = 0;
	os_atomic_inc(&psci_smp_c2_returned, relaxed);      /* not powered down after all: as from a WFI */
	return true;
}

/* arm_init_idle_cpu: a core back from a power-down */
void psci_smp_idle_resumed(void);
void
psci_smp_idle_resumed(void)
{
	const struct psci_c2_state *s = &psci_c2_state[cpu_number()];

	__builtin_arm_wsr64("ICC_SRE_EL1", __builtin_arm_rsr64("ICC_SRE_EL1") | 1);
	__builtin_arm_isb(ISB_SY);
	__builtin_arm_wsr64("CNTKCTL_EL1", s->cntkctl);
	__builtin_arm_wsr64("CNTV_CVAL_EL0", s->cntv_cval);
	__builtin_arm_wsr64("CNTV_CTL_EL0", s->cntv_ctl & 3);
	__builtin_arm_wsr64("ICC_PMR_EL1", s->pmr);
	__builtin_arm_wsr64("ICC_BPR1_EL1", s->bpr1);
	__builtin_arm_wsr64("ICC_CTLR_EL1", s->ctlr);
	__builtin_arm_wsr64("ICC_IGRPEN1_EL1", s->igrpen1);
	__builtin_arm_isb(ISB_SY);
	(void)psci_call(ZUMA_SMC_PRIV_REG, ZUMA_PMU_CPU_INFORM((getCpuDatap()->cpu_phys_id >> 8) & 0xF), 1, 0);
	psci_c2_deadline[cpu_number()] = 0;
	os_atomic_inc(&psci_smp_c2_resumed, relaxed);
	hakios_crumb(16 + (uint32_t)cpu_number(), 3, 0);
}

void psci_smp_idle_init(void);
void
psci_smp_idle_init(void)
{
	uint32_t on = 0;

	if (PE_parse_boot_argn("zc2", &on, sizeof(on))) {
		os_atomic_store(&psci_smp_c2, on ? 1 : 0, relaxed);
	}
	(void)PE_parse_boot_argn("zc2bc", &psci_c2_bcast, sizeof(psci_c2_bcast));
	nanoseconds_to_absolutetime(PSCI_C2_EARLY_US * NSEC_PER_USEC, &psci_c2_early);
}
#endif /* defined(GENERIC_PSCI_SMP) */


/*
 * The slower cores (ml_parse_cpu_topology(): an L2 access penalty, the loader's "small-core"; none with
 * boot-arg small_cores=0), for kernel work that streams through memory and should leave the faster
 * ones to the user interface (iokit/Kernel/MiniIOMobileFramebuffer.cpp): how many the topology has,
 * and the calling thread bound to the n-th of them that is up, which it then runs on. -1 when there
 * is no such core, and the thread is left as it was.
 */
#include <kern/processor.h>
#include <kern/sched_prim.h>

unsigned
hakios_slow_cores(void)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	unsigned count = 0;

	for (unsigned i = 0; i < topology->num_cpus; i++) {
		count += topology->cpus[i].l2_access_penalty != 0;
	}
	return count;
}

int
hakios_bind_slow_core(unsigned n)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	unsigned seen = 0;

	for (unsigned i = 0; i < topology->num_cpus; i++) {
		int cpu = (int)topology->cpus[i].cpu_id;
		processor_t processor;

		if (topology->cpus[i].l2_access_penalty == 0 || seen++ != n) {
			continue;
		}
		processor = cpu >= 0 && cpu < MAX_CPUS ? processor_array[cpu] : PROCESSOR_NULL;
		if (processor == PROCESSOR_NULL || processor->state < PROCESSOR_IDLE) {
			return -1;
		}
		thread_bind(processor);
		thread_block(THREAD_CONTINUE_NULL);     /* (onto it) */
		return cpu;
	}
	return -1;
}

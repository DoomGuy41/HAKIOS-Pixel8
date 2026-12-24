/* bootshim.S: what ABL boots. ABL loads the boot image "kernel" at 0x80080000 with the MMU and caches
 * off at EL2 and jumps to its first byte. Layout after uefi/build.sh: [ shim, 4 KB ][ SHIBA_UEFI.fd, 7 MB ][ payload ].
 * The shim starts a fresh ramoops log, optionally stops ABL's watchdogs, copies the FD to its link address
 * and jumps to it (GenFv put a branch to the SEC entry at the start of the FV).
 * Design after the edk2-msm / edk2-exynos / exynos9810-woa boot shims (BSD-2-Clause). Position independent. */
#ifndef FD_BASE
#define FD_BASE 0x8C000000
#endif
#ifndef FD_SIZE
#define FD_SIZE 0x00700000
#endif
#define RAMOOPS 0xFD3FF000

	.text
	.global _head
_head:
	b	_start
	.long	0
	.quad	0x80000			/* text_offset */
	.quad	0x00900000		/* image_size: uefi/build.sh writes the real one */
	.quad	0xa			/* flags: LE, 4K pages, anywhere */
	.quad	0, 0, 0
	.ascii	"ARM\x64"
	.long	0

_start:
	msr	daifset, #0xf
	/* fresh ramoops log: signature 'DBGC', start 0, size 0 */
	ldr	x4, =RAMOOPS
	ldr	w5, =0x43474244
	str	w5, [x4]
	str	wzr, [x4, #4]
	str	wzr, [x4, #8]
	str	wzr, [x4, #12]
#ifdef STOP_WATCHDOG
	ldr	x4, =0x10060000
	str	wzr, [x4]
	ldr	x4, =0x10070000
	str	wzr, [x4]
#endif
	dsb	sy
	/* copy the FD (it follows this 4 KB shim) */
	adr	x4, _head
	add	x4, x4, #0x1000
	ldr	x5, =FD_BASE
	ldr	x6, =FD_SIZE
1:	ldp	x7, x8, [x4], #16
	stp	x7, x8, [x5], #16
	subs	x6, x6, #16
	b.ne	1b
	dsb	sy
	ic	iallu
	dsb	sy
	isb
#ifdef HAKIOS_PAYLOAD_BASE
	/* HakiOS: the first blob (x4: right after the FD), if it is "P8FW" type 8, is an XNUP payload: copy its body
	 * to HAKIOS_PAYLOAD_BASE (reserved in the UEFI memory map), where HakiOS' loader looks for it */
	ldr	w5, [x4]
	ldr	w6, =0x57463850
	cmp	w5, w6
	b.ne	4f
	ldr	w5, [x4, #4]
	cmp	w5, #8
	b.ne	4f
	ldr	w6, [x4, #8]
	add	x6, x6, #15
	and	x6, x6, #~15
	cbz	x6, 4f
	add	x7, x4, #16
	ldr	x5, =HAKIOS_PAYLOAD_BASE
3:	ldp	x8, x9, [x7], #16
	stp	x8, x9, [x5], #16
	subs	x6, x6, #16
	b.ne	3b
	dsb	sy
4:
#endif
	/* EL2 is given up here for good. No stage 2, no trap, nothing resident;
	 * SMCs go straight to BL31. HCR_EL2 first: E2H off, or the registers
	 * after it have another layout. The other cores do the same in HakiOS's loader (secondary_cpu_entry). */
	mov	x5, #(1 << 31)			/* RW: EL1 is AArch64 */
	orr	x5, x5, #(3 << 40)		/* APK, API: pointer authentication not trapped */
	msr	hcr_el2, x5
	isb
	msr	vttbr_el2, xzr			/* VMID 0 on every core: broadcast TLB invalidations match */
	mrs	x5, midr_el1
	msr	vpidr_el2, x5
	mrs	x5, mpidr_el1
	msr	vmpidr_el2, x5
	mov	x5, #0x32FF			/* RES1 bits; FP, SIMD, SVE not trapped */
	msr	cptr_el2, x5
	isb
	mov	x5, #0xF
	msr	S3_4_C1_C2_0, x5		/* ZCR_EL2: full vector length */
	msr	hstr_el2, xzr
	mrs	x5, pmcr_el0
	ubfx	x5, x5, #11, #5			/* MDCR_EL2.HPMN = PMCR_EL0.N: every counter EL1's */
	msr	mdcr_el2, x5
	mov	x5, #3				/* EL1 physical counter and timer not trapped */
	msr	cnthctl_el2, x5
	msr	cntvoff_el2, xzr
	msr	cnthp_ctl_el2, xzr
	mov	x5, #0xF
	msr	S3_4_C12_C9_5, x5		/* ICC_SRE_EL2: SRE, DFB, DIB, Enable */
	isb
	msr	S3_4_C12_C11_0, xzr		/* ICH_HCR_EL2 */
	ldr	x5, =0x30D00800
	msr	sctlr_el1, x5
	isb
	tlbi	alle2
	tlbi	alle1
	dsb	sy
	isb
	ldr	x5, =FD_BASE
	msr	elr_el2, x5
	mov	x5, #0x3c5			/* EL1h, DAIF masked */
	msr	spsr_el2, x5
	mov	x0, xzr
	mov	x1, xzr
	mov	x2, xzr
	mov	x3, xzr
	isb
	eret
	.ltorg
	.ascii	"Linux version 6.1.177-android14-11 (shiba-uefi) #1 SMP PREEMPT\n\0"
	.balign	0x1000

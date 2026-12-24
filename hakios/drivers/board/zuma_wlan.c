/*
 * The Pixel 8's Wi-Fi, a Broadcom BCM4398 (rev d0): the Pixel 8a's driver made to work on the Pixel 8's chip (boot-args
 * wifi=8 wifi_4398=1). The text that follows is the original's; the numbers in it are the 8a's BCM4383.
 *
 * The Pixel 8a's Wi-Fi chip, the Broadcom BCM4383 (rev a3), from the far end of the PCIe link (hakios.akita_pcie.c
 * brings the link up; this file starts at its step 5): the chip's cores found, its ARM Cortex-R4 halted, the radio's
 * firmware and the board's calibration written into the chip's memory, the ARM started, and the firmware's answer
 * awaited -- the address of the area it shares with the host ("pcie_shared"), written at the top of its memory.
 *
 * Only with boot-arg wifi=N (and pcie=5 before it): steps 1 to N, each saying what it is about to touch before it
 * does and what it found after; a step that does not find what it needs ends the sequence.
 *
 *   1  reads   the cores, from the chip's enumeration ROM (chipcommon's EROM pointer): their ids, revisions,
 *              register and wrapper addresses; the PCIe core's revision
 *   2  writes  the chip's completion timeout on (an access the chip cannot complete is answered with an error,
 *              not left hanging: Android's 0x8a058000), the ARM's backplane powered (the PCIe core's power request,
 *              a multi-backplane chip), the bootloader's scratch registers cleared; then the ARM's state, the ARM
 *              halted, the size of its memory (the CR4's banks: 2228224 bytes at 0x6e0000 on Android), the word at
 *              the top of memory zeroed
 *   3  writes  the firmware (fw/fw_bcmdhd.bin_4383_a3) at the bottom of the memory and read back; the calibration
 *              (fw/bcmdhd.cal_4383_a3, its text turned into a list of NUL-ended "name=value" as Google's driver does)
 *              below the top with its length token in the last word (Android: 11716 bytes, token 0xf48e0b71);
 *              128 random bytes below it (a reversed TLV of type 0xfeedc0de: the firmware's heap randomisation);
 *              the firmware's first word -- its reset vector -- at address 0
 *   4  runs    the ARM let go; the word at the top of memory awaited until it is no longer the length token: it is
 *              then the address of pcie_shared (Android: 0x8d7a98 after ~770 ms). Its flags (protocol version...)
 *              and the firmware's console (its own log, in its memory) are read into the log
 *   5  writes  the message rings (msgbuf, protocol 7) in host memory -- the five common rings (H2D control and rx
 *              post, D2H control, tx and rx completions), the index arrays the chip DMAs its read and write indices
 *              to and from (the "DMA indices" its flags offer), brcmfmac's scratch and ring-update buffers --, all
 *              described in the chip's ring table; "host ready" (doorbell 1); 8 ioctl-answer and 8 event buffers
 *              posted on the control ring; 256 data buffers of 2 KB on the rx post ring (the firmware's SPLITRX puts
 *              received frames' payloads into host buffers), given back on the rx completion ring and posted again
 *   6  talks   the first ioctls: "ver" (the firmware's version, the line Android logs), "cur_etheraddr" (only its
 *              first and last bytes in the log); then the regulatory database (fw/bcmdhd_clm.blob_4383_a3, "clmload")
 *              and the transmit caps (fw/bcmdhd_txcap.blob_4383_a3, "txcapload") in chunks of 1400 bytes; events
 *              the firmware sends meanwhile are said by number
 *   7  talks   the events this driver wants ("event_msgs"), the radio's own power saving ("mpc" 1), infrastructure mode, the
 *              radio up (WLC_UP), an escan of every channel (scan parameters version 2 if "scan_ver" says so), the
 *              access points it heard: name, band, channel, signal, protection (BSSIDs shortened in the log)
 *   8  carries en0 (drivers/net/hakios.net.c) on the chip: frames received handed to the network stack, frames sent
 *              on a flow ring of our own (created with the first one); link up for the stack when associated and keyed.
 *              Then the station (sys/hakios.sta.h, drivers/wifi/hakios.sta.c): Darwin's Wi-Fi side -- wifid, Settings
 *              -- asks it for the radio's power, scans, joins and leaves; and the network of fw/network (a name and a
 *              passphrase, the tester's; only their lengths in the log) asked of it as a standing request: WPA2-PSK
 *              with AES by the firmware's own supplicant ("sup_wpa", WLC_SET_WSEC_PMK with the passphrase),
 *              WLC_SET_SSID, the events awaited (11-10: keyed 7.4 s after the request, once rx buffers were posted)
 * The chip is left running, polled (no interrupts yet: en0's thread polls); the chip's deep-sleep requests are acked as
 * brcmfmac does.
 *
 * How the chip is reached: BAR0 (64 KB at 0x60200000) shows 4 KB of the chip's backplane at the address in its
 * configuration register 0x80 (the "BAR0 window"); BAR0 + 0x2000 is always the PCIe core's registers. BAR2 (4 MB at
 * 0x60400000) shows 4 MB of the backplane from the 4 MB boundary in configuration register 0x84 (the "BAR1 window":
 * Broadcom counts its BARs in pairs); the memory 0x6e0000-0x8fffff crosses one, so writes move the window.
 *
 * Where each value comes from: Google's driver for this chip (google-modules/wlan/bcmdhd/bcm4383, android-gs-akita-
 * android16: dhd_pcie.c's dongle attach and download, siutils/aiutils, the headers; GPL, read for the facts, none of
 * it here) and Linux's brcmfmac (ISC: the EROM scan and the core reset are done its way); Android's log of the same
 * start on this phone (11-09). The firmware files are the phone's own (/vendor/firmware of its Android, fw-wifi/).
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/sched_prim.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/random.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <sys/proc.h>
#include <sys/kauth.h>
#include <sys/board/net.h>
#include <sys/board/sae.h>
#include <sys/board/sta.h>
#include <pexpert/device_tree.h>
#include <sys/errno.h>
#include <kern/locks.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#if __has_include(<vm/vm_kern_xnu.h>)
#include <vm/vm_kern_xnu.h>   /* HakiOS: kmem_alloc and KMA_* moved here in xnu-12377 */
#endif

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern uint64_t mach_absolute_time(void);
extern uint64_t kvtophys(vm_offset_t va);
extern void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);

/* from hakios.akita_pcie.c: the chip's configuration space (through the root complex's window) and its BARs */
volatile uint8_t *akita_pcie_config(void);
uint64_t akita_pcie_bar(unsigned n);
bool akita_pcie_restart(unsigned off_ms);                     /* the chip power-cycled, its link again (bcm_recover) */
void akita_bcm_run(void);

#define FW_NAME_4383            "fw_bcmdhd.bin_4383_a3"
#define NVRAM_NAME_4383         "bcmdhd.cal_4383_a3"
/* the Pixel 8's BCM4398 rev 3 ("d0"; userland/build.sh copies this phone's module calibration as bcmdhd.cal_4398) */
#define FW_NAME_4398            "fw_bcmdhd.bin_4398_d0"
#define NVRAM_NAME_4398         "bcmdhd.cal_4398"
static const char *FW_NAME = FW_NAME_4383, *NVRAM_NAME = NVRAM_NAME_4383;
static bool chip_4398;                  /* the chip is the BCM4398 (an ARM CA7 on NCI) */

/* the chip's configuration registers */
#define CFG_BAR0_WIN            0x80
#define CFG_BAR1_WIN            0x84            /* BAR2's window (4 MB aligned) */
#define CFG_INT_MASK            0x94
#define CFG_INT_MASK_CTO        (1u << 16)
#define CFG_INT_MASK_SERR       0x4u

#define BAR0_SIZE               0x4000          /* what is mapped of BAR0: the window, the PCIe core at +0x2000 */
#define BAR0_PCIE_CORE          0x2000
#define BAR2_SIZE               0x400000u

/* the PCIe core's registers (BAR0 + 0x2000) */
#define PCIE_CPL_TO_CTRL        0x3c            /* completion timeout */
#define PCIE_CONFIG_IND_ADDR    0x120
#define PCIE_CONFIG_IND_DATA    0x124
#define PCIE_POWER_CONTROL      0x1e8           /* the power requests of a multi-backplane chip */
#define SRPWR_ARM_DOMAIN        0x2u            /* domain 1: ARM, backplane, SDIO */
#define SRPWR_REQ_SHIFT         8
#define SRPWR_STATUS_SHIFT      16
#define CTO_CTRL_ANDROID        0x8a058000u     /* what Android's dhdpcie_cto_init left (threshold, clock check, on) */

/* chipcommon (the first core, at the enumeration base) */
#define CC_BASE                 0x18000000u
#define CC_CHIPID               0x000
#define CC_BL_SCRATCH_TO_BL     0x0d0           /* BackplaneAddrLow, used as the host -> bootloader word */
#define CC_BL_SCRATCH_FROM_BL   0x0d4
#define CC_EROMPTR              0x0fc

/* the enumeration ROM's descriptors (brcmfmac's names) */
#define DMP_DESC_TYPE_MSK       0x0000000fu
#define DMP_DESC_EMPTY          0x0u
#define DMP_DESC_VALID          0x1u
#define DMP_DESC_COMPONENT      0x1u
#define DMP_DESC_MASTER_PORT    0x3u
#define DMP_DESC_ADDRESS        0x5u
#define DMP_DESC_ADDRSIZE_GT32  0x8u
#define DMP_DESC_EOT            0xfu
#define DMP_COMP_PARTNUM(v)     (((v) >> 8) & 0xfffu)
#define DMP_COMP_REVISION(v)    (((v) >> 24) & 0xffu)
#define DMP_COMP_NUM_SWRAP(v)   (((v) >> 19) & 0x1fu)
#define DMP_COMP_NUM_MWRAP(v)   (((v) >> 14) & 0x1fu)
#define DMP_SLAVE_ADDR_BASE     0xfffff000u
#define DMP_SLAVE_TYPE(v)       (((v) >> 6) & 3u)
#define DMP_SLAVE_TYPE_SLAVE    0
#define DMP_SLAVE_TYPE_SWRAP    2
#define DMP_SLAVE_TYPE_MWRAP    3
#define DMP_SLAVE_SIZE_TYPE(v)  (((v) >> 4) & 3u)
#define DMP_SLAVE_SIZE_4K       0
#define DMP_SLAVE_SIZE_8K       1
#define DMP_SLAVE_SIZE_DESC     3

/* core ids */
#define CORE_CC                 0x800
#define CORE_80211              0x812
#define CORE_PMU                0x827
#define CORE_PCIE2              0x83c
#define CORE_ARM_CR4            0x83e
#define CORE_GCI                0x840
#define CORE_ARM_CA7            0x847
#define CORE_SYSMEM             0x849

/* a core's wrapper (AI) */
#define AI_IOCTRL               0x408
#define AI_IOSTATUS             0x500
#define AI_RESETCTRL            0x800
#define AI_RESETSTATUS          0x804
#define AIRC_RESET              1u
#define SICF_CLOCK_EN           0x1u
#define SICF_FGC                0x2u
#define SICF_CPUHALT            0x20u

/* the ARM CR4's registers */
#define CR4_CAP                 0x04
#define CR4_BANKIDX             0x40
#define CR4_BANKINFO            0x44

#define RAM_BASE_4383           0x6e0000u       /* Google's CR4_4383_RAM_BASE */
#define RNG_TLV_TYPE            0xfeedc0deu
#define RNG_BYTES               128u

/* pcie_shared, at the address the firmware leaves at the top of its memory */
#define SHARED_FLAGS            0
#define SHARED_CONSOLE_ADDR     20
#define SHARED_MAX_RXBUFPOST    34
#define SHARED_RX_DATAOFFSET    36
#define SHARED_H2D_MB_ADDR      40
#define SHARED_D2H_MB_ADDR      44
#define SHARED_RING_INFO_ADDR   48
#define CONSOLE_BUF_ADDR        8
#define CONSOLE_BUF_SIZE        12
#define CONSOLE_WRITE_IDX       16

static unsigned int steps, step;
static volatile uint8_t *cfg, *bar0, *bar2;
static uint32_t bar0_win = ~0u, bar2_win = ~0u;

#define CORES_MOST              32
static struct core {
	uint16_t id;
	uint8_t rev;
	uint32_t base, wrap;
	/* NCI (the BCM4398): the core's DMP control (its OOBR header + 8; 0: none), its interfaces' nodes, and its
	 * slave addresses (the sysmem's second is its RAM) */
	uint32_t dmp, node[6], addr[4];
	uint8_t nodes, addrs;
} cores[CORES_MOST];
static void tx_stats_say(const char *when);
static unsigned core_count;
static uint32_t ram_base, ram_size;

/* ---- access ---- */

static inline uint32_t
rd(volatile uint8_t *base, uint32_t off)
{
	return *(volatile uint32_t *)(base + off);
}

static inline void
wr(volatile uint8_t *base, uint32_t off, uint32_t value)
{
	*(volatile uint32_t *)(base + off) = value;
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* any backplane address through BAR0's 4 KB window */
static uint32_t
bp_rd(uint32_t address)
{
	uint32_t win = address & ~0xfffu;

	if (win != bar0_win) {
		wr(cfg, CFG_BAR0_WIN, win);
		bar0_win = win;
	}
	return rd(bar0, address & 0xfff);
}

static void
bp_wr(uint32_t address, uint32_t value)
{
	uint32_t win = address & ~0xfffu;

	if (win != bar0_win) {
		wr(cfg, CFG_BAR0_WIN, win);
		bar0_win = win;
	}
	wr(bar0, address & 0xfff, value);
}

static inline uint32_t
pcie_rd(uint32_t off)
{
	return rd(bar0, BAR0_PCIE_CORE + off);
}

static inline void
pcie_wr(uint32_t off, uint32_t value)
{
	wr(bar0, BAR0_PCIE_CORE + off, value);
}

/* the chip's memory (any backplane address) through BAR2's 4 MB window */
static volatile uint8_t *
mem_at(uint32_t address)
{
	uint32_t win = address & ~(BAR2_SIZE - 1);

	if (win != bar2_win) {
		wr(cfg, CFG_BAR1_WIN, win);
		bar2_win = win;
	}
	return bar2 + (address - win);
}

static uint32_t
mem_rd(uint32_t address)
{
	return *(volatile uint32_t *)mem_at(address);
}

static void
mem_wr(uint32_t address, uint32_t value)
{
	*(volatile uint32_t *)mem_at(address) = value;
}

/* `length` bytes (rounded up to words, the tail zero-filled) from `data` to the chip's `address` */
static void
mem_write(uint32_t address, const uint8_t *data, uint32_t length)
{
	for (uint32_t i = 0; i < length; i += 4) {
		uint32_t w = 0;

		memcpy(&w, data + i, length - i >= 4 ? 4 : length - i);
		mem_wr(address + i, w);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* how many words differ between `data` and the chip's `address` (the first ones said) */
static uint32_t
mem_compare(uint32_t address, const uint8_t *data, uint32_t length, const char *what)
{
	uint32_t bad = 0;

	for (uint32_t i = 0; i < length; i += 4) {
		uint32_t w = 0, got = mem_rd(address + i);

		memcpy(&w, data + i, length - i >= 4 ? 4 : length - i);
		if (got != w) {
			if (bad < 4) {
				printf("wifi: %u: %s: 0x%08x is 0x%08x, not 0x%08x\n", step, what, address + i, got, w);
			}
			bad++;
		}
	}
	return bad;
}

static void
sleep_ms(uint32_t ms)
{
	assert_wait_timeout((event_t)&steps, THREAD_UNINT, ms, NSEC_PER_MSEC);
	thread_block(THREAD_CONTINUE_NULL);
}

static uint64_t
micros_since(uint64_t since)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time() - since, &ns);
	return ns / 1000;
}

static bool
announce(unsigned int n, const char *what)
{
	if (n > steps) {
		return false;
	}
	step = n;
	printf("wifi: %u: %s\n", n, what);
	return true;
}

/* ---- the cores ---- */

static const char *
core_name(uint16_t id)
{
	switch (id) {
	case CORE_CC: return "chipcommon";
	case CORE_80211: return "802.11";
	case CORE_PMU: return "PMU";
	case CORE_PCIE2: return "PCIe2";
	case CORE_ARM_CR4: return "ARM CR4";
	case CORE_GCI: return "GCI";
	case CORE_ARM_CA7: return "ARM CA7";
	case CORE_SYSMEM: return "sysmem";
	default: return "";
	}
}

static struct core *
core_find(uint16_t id)
{
	for (unsigned i = 0; i < core_count; i++) {
		if (cores[i].id == id) {
			return &cores[i];
		}
	}
	return NULL;
}

static uint32_t
erom_next(uint32_t *at, uint32_t *type)
{
	uint32_t v = bp_rd(*at);

	*at += 4;
	if (type) {
		*type = v & DMP_DESC_TYPE_MSK;
		if ((*type & ~DMP_DESC_ADDRSIZE_GT32) == DMP_DESC_ADDRESS) {
			*type = DMP_DESC_ADDRESS;
		}
	}
	return v;
}

/* a component's register and wrapper addresses (brcmf_chip_dmp_get_regaddr) */
static bool
erom_regaddr(uint32_t *at, uint32_t *base, uint32_t *wrap)
{
	uint32_t type, v, wraptype;

	*base = 0;
	*wrap = 0;
	v = erom_next(at, &type);
	if (type == DMP_DESC_MASTER_PORT) {
		wraptype = DMP_SLAVE_TYPE_MWRAP;
	} else if (type == DMP_DESC_ADDRESS) {
		*at -= 4;
		wraptype = DMP_SLAVE_TYPE_SWRAP;
	} else {
		*at -= 4;
		return false;
	}
	do {
		do {
			v = erom_next(at, &type);
			if (type == DMP_DESC_EOT) {
				*at -= 4;
				return false;
			}
		} while (type != DMP_DESC_ADDRESS && type != DMP_DESC_COMPONENT);
		if (type == DMP_DESC_COMPONENT) {
			*at -= 4;
			return true;
		}
		if (v & DMP_DESC_ADDRSIZE_GT32) {
			(void)erom_next(at, NULL);
		}
		uint32_t sztype = DMP_SLAVE_SIZE_TYPE(v);

		if (sztype == DMP_SLAVE_SIZE_DESC) {
			uint32_t sz = erom_next(at, NULL);

			if (sz & DMP_DESC_ADDRSIZE_GT32) {
				(void)erom_next(at, NULL);
			}
		}
		if (sztype != DMP_SLAVE_SIZE_4K && sztype != DMP_SLAVE_SIZE_8K) {
			continue;
		}
		uint32_t stype = DMP_SLAVE_TYPE(v);

		if (*base == 0 && stype == DMP_SLAVE_TYPE_SLAVE) {
			*base = v & DMP_SLAVE_ADDR_BASE;
		}
		if (*wrap == 0 && stype == wraptype) {
			*wrap = v & DMP_SLAVE_ADDR_BASE;
		}
	} while (*base == 0 || *wrap == 0);
	return true;
}

static bool
erom_scan(void)
{
	uint32_t at = bp_rd(CC_BASE + CC_EROMPTR), start = at, type = 0;

	printf("wifi: 1: the enumeration ROM at 0x%08x\n", at);
	core_count = 0;
	while (type != DMP_DESC_EOT && at - start < 0x1000) {
		uint32_t v = erom_next(&at, &type), base, wrap;

		if (!(v & DMP_DESC_VALID) || type == DMP_DESC_EMPTY || type != DMP_DESC_COMPONENT) {
			continue;
		}
		uint16_t id = DMP_COMP_PARTNUM(v);

		v = erom_next(&at, &type);
		if ((v & DMP_DESC_TYPE_MSK) != DMP_DESC_COMPONENT) {
			printf("wifi: 1: the ROM's second component word is 0x%08x: stopped\n", v);
			return false;
		}
		unsigned nmw = DMP_COMP_NUM_MWRAP(v), nsw = DMP_COMP_NUM_SWRAP(v);
		uint8_t rev = DMP_COMP_REVISION(v);

		if (nmw + nsw == 0 && id != CORE_PMU && id != CORE_GCI) {
			continue;
		}
		if (!erom_regaddr(&at, &base, &wrap)) {
			continue;
		}
		if (core_count < CORES_MOST) {
			cores[core_count++] = (struct core){ .id = id, .rev = rev, .base = base, .wrap = wrap };
		}
		printf("wifi: 1: core 0x%03x %-10s rev %3u: registers 0x%08x, wrapper 0x%08x\n", id, core_name(id), rev,
		    base, wrap);
	}
	return core_count > 0;
}

/*
 * The cores of a chip on Broadcom's NCI interconnect (interconnect type 6 in chipcommon's id: the Pixel 8's BCM4398,
 * 2026-11-23). The facts from Google's driver for the 4398 (google-modules/wlan/bcmdhd/bcm4398, nciutils.c; GPL, read
 * for the facts, none of it here): chipcommon's EROM pointer is "EROM part 2", a list of interfaces, two words each:
 *   A  the interface's network node (bits 31:3; the wrapper of a core is the node of its first interface) and type
 *   B  bits 31:28 non-zero while more follow, 27 the core's header in EROM part 1 (the pointer's 4 KB page) rather than
 *      the OOBR (its 8 KB page), 26 a master, 25:24 address words less one (a slave's), 23:20 the backplane, 12:0 the
 *      header's offset; a slave's address words follow: base in 31:8, bit 6 a bound word after it, bit 5 three more
 *      words (64-bit), else bits 4:0 the size (1 << (n + 8) bytes)
 * A core's header: its info word (id 11:0, revision 19:12, maker 23:20) and its interface count (15:12 of the next).
 * Reads only. The cores found go into cores[] as erom_scan's do: id (0x800 added below 0x100, as Broadcom's ids are
 * numbered), revision, the first slave address, the first node.
 */
static void
nci_scan(void)
{
	uint32_t at = bp_rd(CC_BASE + CC_EROMPTR), start = at, oobr = at & ~0x1fffu, erom1 = at & ~0xfffu, b = 1u << 28;

	printf("wifi: 1: NCI: interfaces at 0x%08x, the OOBR at 0x%08x, EROM part 1 at 0x%08x\n", at, oobr, erom1);
	core_count = 0;
	while (at - start < 0x400 && (b >> 28) != 0) {
		uint32_t a = bp_rd(at), hdr, info, ifcfg, base = 0, wrap = 0;
		unsigned n;

		if (a == 0xffffffffu) {
			break;
		}
		b = bp_rd(at + 4);
		hdr = ((b & (1u << 27)) ? erom1 : oobr) + (b & 0x1fffu);
		info = bp_rd(hdr);
		ifcfg = bp_rd(hdr + 4);
		n = (ifcfg >> 12) & 0xf;
		uint16_t id = info & 0xfff;

		if (id < 0x100) {
			id |= 0x800;
		}
		printf("wifi: 1: core 0x%03x %-10s rev %3u (info 0x%08x, header 0x%08x, %u interfaces)\n", id, core_name(id),
		    (info >> 12) & 0xff, info, hdr, n);
		struct core nc = { 0 };
		for (unsigned i = 0; i < n && at - start < 0x400; i++) {
			a = bp_rd(at);
			b = bp_rd(at + 4);
			at += 8;
			if (wrap == 0 && (a & ~7u) != 0) {
				wrap = a & ~7u;
			}
			if ((a & ~7u) != 0 && nc.nodes < 6) {
				nc.node[nc.nodes++] = a & ~7u;
			}
			if (b & (1u << 26)) {
				printf("wifi: 1:   master, node 0x%08x type %u, backplane %u\n", a & ~7u, a & 7, (b >> 20) & 0xf);
				continue;
			}
			unsigned naddr = ((b >> 24) & 3) + 1;

			for (unsigned k = 0; k < naddr; k++) {
				uint32_t ad = bp_rd(at), lo = ad & ~0xffu, hi;

				at += 4;
				if (ad & 0x20) {
					hi = bp_rd(at);
					at += 12;
					printf("wifi: 1:   slave, node 0x%08x: 64-bit 0x%08x%08x\n", a & ~7u, hi, lo);
					continue;
				}
				if (ad & 0x40) {
					hi = bp_rd(at);
					at += 4;
				} else {
					hi = lo + ((1u << ((ad & 0x1f) + 8)) - 1);
				}
				if (base == 0) {
					base = lo;
				}
				if (nc.addrs < 4) {
					nc.addr[nc.addrs++] = lo;
				}
				printf("wifi: 1:   slave, node 0x%08x, backplane %u: 0x%08x-0x%08x\n", a & ~7u, (b >> 20) & 0xf, lo, hi);
			}
		}
		if (core_count < CORES_MOST) {
			cores[core_count] = nc;
			cores[core_count].id = id;
			cores[core_count].rev = (uint8_t)((info >> 12) & 0xff);
			cores[core_count].base = base;
			cores[core_count].wrap = wrap;
			cores[core_count].dmp = (hdr & ~0x1fffu) == oobr && hdr < erom1 ? hdr + 8 : 0;
			core_count++;
		}
	}
	printf("wifi: 1: NCI: %u cores\n", core_count);
}

/*
 * A core's reset and flags on NCI, as Google's driver for the 4398 does them (nciutils.c: nci_core_cflags,
 * nci_core_reset_iface, nci_core_reset_enable, nci_iscoreup; hal_nci_cmn.h). The flags (SICF_*: clock enable, force
 * gated clock, the CPU's halt in bit 5) are the DMP control word at the core's OOBR header + 8; the reset is bit 0 of
 * each of its network nodes' IDM reset control (node + 0x140, its status at + 0x144). A node that more than one core
 * has (a shared PMNI) is left alone. Each wait is 5 ms at most, as there.
 */
#define NI_IDM_RESET_CONTROL    0x140
#define NI_IDM_RESET_STATUS     0x144
#define NI_IDM_RESET_ENTRY      0x1u

static bool
nci_node_shared(uint32_t node)
{
	unsigned n = 0;

	for (unsigned i = 0; i < core_count; i++) {
		for (unsigned j = 0; j < cores[i].nodes; j++) {
			n += cores[i].node[j] == node;
		}
	}
	return n > 1;
}

static uint32_t
nci_cflags(const struct core *c, uint32_t mask, uint32_t val)
{
	if (c->dmp == 0) {
		return 0;
	}
	if (mask || val) {
		uint32_t w = (bp_rd(c->dmp) & ~mask) | val;

		bp_wr(c->dmp, w);
		for (unsigned i = 0; i < 5000 && bp_rd(c->dmp) != w; i++) {
			delay(1);
		}
	}
	return bp_rd(c->dmp);
}

/* up: out of reset on its first node that is its own */
static bool
nci_isup(const struct core *c)
{
	for (unsigned j = 0; j < c->nodes; j++) {
		if (!nci_node_shared(c->node[j])) {
			return (bp_rd(c->node[j] + NI_IDM_RESET_CONTROL) & NI_IDM_RESET_ENTRY) == 0;
		}
	}
	return false;
}

static void
nci_reset(const struct core *c, uint32_t bits, uint32_t resetbits, bool enable)
{
	nci_cflags(c, SICF_FGC | SICF_CLOCK_EN, 0);
	delay(1);
	nci_cflags(c, ~(SICF_FGC | SICF_CLOCK_EN), bits | resetbits);
	for (int j = (int)c->nodes - 1; j >= 0; j--) {
		uint32_t r = c->node[j] + NI_IDM_RESET_CONTROL;

		if (nci_node_shared(c->node[j])) {
			continue;
		}
		bp_wr(r, bp_rd(r) | NI_IDM_RESET_ENTRY);
		for (unsigned i = 0; i < 5000 && !(bp_rd(r) & NI_IDM_RESET_ENTRY); i++) {
			delay(1);
		}
	}
	nci_cflags(c, SICF_CLOCK_EN, SICF_CLOCK_EN);
	nci_cflags(c, SICF_FGC, SICF_FGC);
	delay(1);
	nci_cflags(c, SICF_FGC | SICF_CLOCK_EN, 0);
	if (!enable) {
		return;
	}
	for (int j = (int)c->nodes - 1; j >= 0; j--) {
		uint32_t r = c->node[j] + NI_IDM_RESET_CONTROL;

		if (nci_node_shared(c->node[j])) {
			continue;
		}
		bp_wr(r, bp_rd(r) & ~NI_IDM_RESET_ENTRY);
		for (unsigned i = 0; i < 5000 && (bp_rd(r) & NI_IDM_RESET_ENTRY); i++) {
			delay(1);
		}
	}
	nci_cflags(c, SICF_CLOCK_EN, SICF_CLOCK_EN);
	nci_cflags(c, SICF_FGC, SICF_FGC);
	delay(1);
	nci_cflags(c, SICF_FGC, 0);
}

static void
nci_say(const struct core *c, const char *name, const char *when)
{
	printf("wifi: 2: %s %s: %s, DMP control 0x%08x%s; reset control/status", name, when, nci_isup(c) ? "up" : "IN RESET",
	    c->dmp ? bp_rd(c->dmp) : 0, c->dmp && (bp_rd(c->dmp) & SICF_CPUHALT) ? " (halted)" : "");
	for (unsigned j = 0; j < c->nodes; j++) {
		printf(" %08x:%x/%x%s", c->node[j], bp_rd(c->node[j] + NI_IDM_RESET_CONTROL),
		    bp_rd(c->node[j] + NI_IDM_RESET_STATUS), nci_node_shared(c->node[j]) ? "(shared)" : "");
	}
	printf("\n");
}

/*
 * The 4398's step 2 (Google's driver: dhdpcie_dongle_attach, dhdpcie_cto_init, dhdpcie_check_reset_sysmem,
 * si_sysmem_size, __dhdpcie_bus_download_state's DOWNLOAD_STATE_ENTER for an ARM CA7): the completion timeout on
 * (the 4398 after rev 0: threshold 0x61a80, clock check 10, on), the ARM's power domain asked for, the sysmem out of
 * reset if it is not, its size from its banks (the ROM's skipped: coreinfo's 31:24 ROM banks and 23:16 RAM banks from
 * sysmem rev 12, each bank 8 KB x (bankinfo 6:0 + 1)), its RAM at its second slave address (Google: si_addrspace(
 * CORE_SLAVE_PORT_1, CORE_BASE_ADDR_1) on an NCI chip -- 0x2a0000 here); then the CA7 halted and out of reset
 * (si_core_reset(SICF_CPUHALT, SICF_CPUHALT), unless it is so already). The chip's memory is not written yet.
 */
#define CTO_CTRL_4398           0x8a061a80u
#define SYSMEM_COREINFO         0x00
#define SYSMEM_BANKIDX          0x10
#define SYSMEM_BANKINFO         0x40

static bool
bcm4398_step2(void)
{
	struct core *ca7 = core_find(CORE_ARM_CA7), *sm = core_find(CORE_SYSMEM);

	if (ca7 == NULL || sm == NULL) {
		printf("wifi: 2: no %s core: stopped\n", ca7 == NULL ? "ARM CA7" : "sysmem");
		return false;
	}
	if (!announce(2, "writes: completion timeout on, the ARM's domain powered, the sysmem up and sized, the CA7 halted")) {
		return false;
	}
	wr(cfg, CFG_INT_MASK, CFG_INT_MASK_CTO | CFG_INT_MASK_SERR);
	pcie_wr(PCIE_CPL_TO_CTRL, CTO_CTRL_4398);
	{
		uint32_t r = pcie_rd(PCIE_POWER_CONTROL);
		unsigned i;

		if ((r & (SRPWR_ARM_DOMAIN << SRPWR_REQ_SHIFT)) == 0) {
			pcie_wr(PCIE_POWER_CONTROL, r | (SRPWR_ARM_DOMAIN << SRPWR_REQ_SHIFT));
		}
		for (i = 0; i < 1000 && !(pcie_rd(PCIE_POWER_CONTROL) & (SRPWR_ARM_DOMAIN << SRPWR_STATUS_SHIFT)); i++) {
			delay(10);
		}
		printf("wifi: 2: power control 0x%08x -> 0x%08x%s; completion timeout 0x%08x\n", r,
		    pcie_rd(PCIE_POWER_CONTROL), i == 1000 ? " (the ARM domain did NOT come on)" : "",
		    pcie_rd(PCIE_CPL_TO_CTRL));
	}
	nci_say(ca7, "ARM CA7", "as found");
	nci_say(sm, "sysmem", "as found");
	if (!nci_isup(sm)) {
		nci_reset(sm, 0, 0, true);
		nci_say(sm, "sysmem", "after its reset");
	}
	{
		uint32_t ci = bp_rd(sm->base + SYSMEM_COREINFO), size = 0;
		unsigned rom = sm->rev >= 12 ? (ci >> 24) & 0xff : (ci >> 5) & 0x1f;
		unsigned ram = sm->rev >= 12 ? (ci >> 16) & 0xff : ci & 0x1f;

		for (unsigned b = 0; b < ram && b < 64; b++) {
			bp_wr(sm->base + SYSMEM_BANKIDX, rom + b);
			size += 8192u * ((bp_rd(sm->base + SYSMEM_BANKINFO) & 0x7f) + 1);
		}
		ram_base = sm->addrs > 2 ? sm->addr[2] : 0x2a0000;
		ram_size = size;
		printf("wifi: 2: sysmem coreinfo 0x%08x: %u ROM banks, %u RAM banks, %u bytes of RAM at 0x%08x (its slave "
		    "addresses %u: 0x%08x 0x%08x 0x%08x)\n", ci, rom, ram, size, ram_base, sm->addrs, sm->addr[0], sm->addr[1],
		    sm->addr[2]);
	}
	if (!(nci_isup(ca7) && (nci_cflags(ca7, 0, 0) & SICF_CPUHALT))) {
		nci_reset(ca7, SICF_CPUHALT, SICF_CPUHALT, true);
	}
	nci_say(ca7, "ARM CA7", "halted");
	return true;
}

/* (aiutils' _ai_core_reset: Google's driver resets the ARM this way) */
static void
core_reset(const struct core *c, uint32_t bits, uint32_t resetbits)
{
	unsigned i;

	for (i = 0; i < 300 && bp_rd(c->wrap + AI_RESETSTATUS) != 0; i++) {
		delay(1);
	}
	bp_wr(c->wrap + AI_RESETCTRL, AIRC_RESET);
	delay(10);
	for (i = 0; i < 300 && bp_rd(c->wrap + AI_RESETSTATUS) != 0; i++) {
		delay(1);
	}
	bp_wr(c->wrap + AI_IOCTRL, bits | resetbits | SICF_FGC | SICF_CLOCK_EN);
	(void)bp_rd(c->wrap + AI_IOCTRL);
	for (i = 0; i < 300 && bp_rd(c->wrap + AI_RESETSTATUS) != 0; i++) {
		delay(1);
	}
	for (i = 0; i < 10 && bp_rd(c->wrap + AI_RESETCTRL) != 0; i++) {
		bp_wr(c->wrap + AI_RESETCTRL, 0);
		for (unsigned j = 0; j < 300 && bp_rd(c->wrap + AI_RESETSTATUS) != 0; j++) {
			delay(1);
		}
	}
	bp_wr(c->wrap + AI_IOCTRL, bits | SICF_CLOCK_EN);
	(void)bp_rd(c->wrap + AI_IOCTRL);
}

static void
core_say(const struct core *c, const char *when)
{
	printf("wifi: %u: %s %s: ioctrl 0x%x, iostatus 0x%x, resetctrl 0x%x, resetstatus 0x%x\n", step, core_name(c->id),
	    when, bp_rd(c->wrap + AI_IOCTRL), bp_rd(c->wrap + AI_IOSTATUS), bp_rd(c->wrap + AI_RESETCTRL),
	    bp_rd(c->wrap + AI_RESETSTATUS));
}

/* the CR4's memory: the sum of its banks (si_tcm_size) */
static uint32_t
cr4_ram_size(const struct core *arm)
{
	uint32_t cap = bp_rd(arm->base + CR4_CAP), nab = cap & 0xf, nbb = (cap >> 4) & 0xf, size = 0;

	for (uint32_t i = 0; i < nab + nbb; i++) {
		bp_wr(arm->base + CR4_BANKIDX, i);
		uint32_t info = bp_rd(arm->base + CR4_BANKINFO);

		size += ((info & 0x7f) + 1) * ((info & 0x200) ? 1024 : 8192);
	}
	printf("wifi: %u: ARM CR4: capabilities 0x%08x, %u + %u banks, %u bytes\n", step, cap, nab, nbb, size);
	return size;
}

/* ---- the calibration ---- */

/*
 * The board's file as the firmware wants it (Google's process_nvram_vars + dhdpcie_download_nvram): '\r' dropped,
 * '#' to the end of the line dropped, empty lines dropped, each line ended by a NUL; padded to a word with NULs, then
 * one more NUL (the list's end), the whole rounded up to a word. Returns the length; *out is kalloc'ed.
 */
static uint32_t
nvram_vars(const uint8_t *text, uint64_t length, uint8_t **out, uint32_t *allocated)
{
	uint32_t size = (uint32_t)length + 8, n = 0, column = 0;
	uint8_t *v = kalloc_data(size, Z_WAITOK | Z_ZERO);
	bool comment = false;

	if (v == NULL) {
		return 0;
	}
	for (uint64_t i = 0; i < length; i++) {
		uint8_t c = text[i];

		if (c == '\r') {
			continue;
		}
		if (comment && c != '\n') {
			continue;
		}
		comment = false;
		if (c == '#') {
			comment = true;
			continue;
		}
		if (c == '\n') {
			if (column == 0) {
				continue;
			}
			v[n++] = 0;
			column = 0;
			continue;
		}
		v[n++] = c;
		column++;
	}
	if (column != 0) {
		v[n++] = 0;             /* a last line with no newline */
	}
	n = (n + 3) & ~3u;
	n += 1;                         /* the list's end */
	n = (n + 3) & ~3u;
	*out = v;
	*allocated = size;
	return n;
}

/* ---- the sequence ---- */

/* the firmware's console: what it has written since the last look (its buffer is a ring) */
static uint32_t console_read;
static bool console_forget;                     /* a new firmware (bcm_recover): its console is somewhere else */

static void
console_say(uint32_t shared)
{
	static uint32_t console, buf, size;
	uint32_t widx;

	if (console_forget) {
		console_forget = false;
		console = 0;
		console_read = 0;
	}
	if (console == 0) {
		console = mem_rd(shared + SHARED_CONSOLE_ADDR);
		if (console < ram_base || console >= ram_base + ram_size) {
			printf("wifi: %u: no console (0x%08x)\n", step, console);
			console = 0;
			return;
		}
		buf = mem_rd(console + CONSOLE_BUF_ADDR);
		size = mem_rd(console + CONSOLE_BUF_SIZE);
		printf("wifi: %u: the firmware's console at 0x%08x: buffer 0x%08x, %u bytes\n", step, console, buf, size);
		if (buf < ram_base || size == 0 || size > 0x10000 || buf + size > ram_base + ram_size) {
			console = 0;
			return;
		}
	}
	widx = mem_rd(console + CONSOLE_WRITE_IDX);
	if (widx >= size) {
		return;
	}
	char line[160];
	unsigned n = 0;

	while (console_read != widx) {
		uint32_t i = console_read;
		uint32_t w = mem_rd(buf + (i & ~3u));
		char c = (char)(w >> (8 * (i & 3)));

		console_read = (i + 1) % size;
		if (c == '\n' || c == 0 || n == sizeof(line) - 1) {
			if (n) {
				line[n] = 0;
				printf("wifi: fw: %s\n", line);
				n = 0;
			}
			continue;
		}
		if (c != '\r') {
			line[n++] = c;
		}
	}
	if (n) {
		line[n] = 0;
		printf("wifi: fw: %s\n", line);
	}
}

/* ---- the message rings (msgbuf, protocol 7: brcmfmac's pcie.c and msgbuf.c, Google's bcmpcie.h) ---- */

#define CFG_SBMBX               0x98            /* host -> chip mailbox interrupt (configuration space) */
#define PCIE_H2D_MAILBOX_0      0xa20           /* the doorbell: "a ring has new items" (core rev >= 64) */
#define PCIE_H2D_MAILBOX_1      0xa24           /* "the host is ready" */
#define PCIE_MAILBOX_INT        0xc30
#define PCIE_MAILBOX_MASK       0xc34
#define SHARED_FLAG_HOSTRDY     0x10000000u
#define SHARED_DMA_SCRATCH_LEN  52
#define SHARED_DMA_SCRATCH_ADDR 56
#define SHARED_DMA_RINGUPD_LEN  64
#define SHARED_DMA_RINGUPD_ADDR 68
#define SHARED_HOST_SCB_ADDR    64              /* (bcmdhd's layout, protocol 6+: what brcmfmac's ring update overlaps) */
#define SHARED_HOST_SCB_SIZE    72
#define SHARED_FLAGS2           80
#define SHARED_HOST_CAP         84
#define SHARED_HOST_TRAP_ADDR   88              /* sh_addr_t: where the firmware writes its extended trap data */
/* host_cap (bcmpcie.h HOSTCAP_*): what Android's dhd_set_host_cap() offers this firmware, less in-band device wake */
#define HOSTCAP_H2D_ENABLE_HOSTRDY      0x00000400
#define HOSTCAP_DS_NO_OOB_DW            0x00001000
#define HOSTCAP_EXTENDED_TRAP_DATA      0x00020000
#define HOSTCAP_UR_FW_NO_TRAP           0x00800000
#define HOSTCAP_EDL_RING                0x10000000
#define EXT_TRAP_DATA_MAXLEN            4096    /* BCMPCIE_EXT_TRAP_DATA_MAXLEN */
static uint8_t *trap_data;                      /* the extended trap data, when the firmware has written some */
#define D2H_MB_DS_ENTER_REQ     0x2u
#define D2H_MB_DS_EXIT_NOTE     0x4u
#define D2H_MB_FWHALT           0x10000000u
#define H2D_MB_DS_ACK           0x2u

#define MSG_GEN_STATUS          0x1
#define MSG_RING_STATUS         0x2
#define MSG_IOCTLPTR_REQ        0x9
#define MSG_IOCTLPTR_REQ_ACK    0xa
#define MSG_IOCTLRESP_BUF_POST  0xb
#define MSG_IOCTL_CMPLT         0xc
#define MSG_EVENT_BUF_POST      0xd
#define MSG_WL_EVENT            0xe
#define MSG_FLOW_RING_CREATE    0x3
#define MSG_FLOW_RING_CREATE_CMPLT 0x4
#define MSG_FLOW_RING_DELETE    0x5
#define MSG_FLOW_RING_DELETE_CMPLT 0x6
#define MSG_TX_POST             0xf
#define MSG_TX_STATUS           0x10
#define MSG_RXBUF_POST          0x11
#define MSG_RX_CMPLT            0x12

#define WLC_GET_VAR             262
#define WLC_SET_VAR             263
#define IOCTL_REQ_ID            0xfffeu
#define IOCTL_MAX               1518            /* what one request may carry (an Ethernet frame) */

#define RING_H2D_CTRL           0               /* the five common rings, in this order in the chip's table */
#define RING_H2D_RXPOST         1
#define RING_D2H_CTRL           2
#define RING_D2H_TXCPL          3
#define RING_D2H_RXCPL          4
#define RINGS                   5
#define CTRL_BUFS               8               /* ioctl response buffers posted (request ids 1..8) */
/*
 * EVENT BUFFERS (11-11): 32 -- Android's bcmdhd posts at least EVENT_BUF_POOL_LOW (32; 64-256 when the firmware asks
 * through the shared flags2), this driver posted 8. The firmware traps out of packet ids ("hnd_pktid_free_cnt 0",
 * TODO 35f) seconds after a failed handshake or a re-association -- bursts of events, which wait in its own pool for a
 * host buffer to go into. wifi_evbufs=N (1-32) for another count.
 */
#define EVENT_BUFS_MAX          32
#define ALL_CTRL_BUFS           (CTRL_BUFS + EVENT_BUFS_MAX)
static uint32_t event_bufs = EVENT_BUFS_MAX;
#define CTRL_BUF_SIZE           8192
#define RX_BUFS                 1023            /* the most data buffers posted on the rx post ring (its 1024 items less
                                                 * one; 2 MB; see rx_setup) */
#define RX_BUFS_LEGACY          256             /* ... when the firmware names no number (bcmdhd's LEGACY_MAX_RXBUFPOST) */
#define RX_BUF_SIZE             2048            /* brcmfmac's BRCMF_MSGBUF_MAX_PKT_SIZE */
#define RX_ID_BASE              0x100           /* their request ids: RX_ID_BASE + n (the control buffers' are 1..40) */

static const uint16_t ring_items[RINGS] = { 64, 1024, 64, 1024, 1024 };
static const uint16_t ring_item_size[RINGS] = { 40, 32, 24, 24, 40 };

static struct {
	vm_offset_t va;                 /* the uncached view */
	uint64_t pa;
	uint32_t size, used;
} dma;

static struct {
	uint8_t *ring[RINGS];
	uint64_t ring_pa[RINGS];
	uint16_t w[RINGS], r[RINGS];    /* ours: H2D write, D2H read */
	volatile uint32_t *idx;         /* the index arrays the chip DMAs to and from (4 bytes each) */
	unsigned h2d_w, h2d_r, d2h_w, d2h_r;    /* where each array starts in idx[] */
	uint8_t *ioctl_req;
	uint64_t ioctl_req_pa;
	uint8_t *ctrl_buf[ALL_CTRL_BUFS];       /* request ids 1..8 ioctl responses, 9..40 events */
	uint64_t ctrl_buf_pa[ALL_CTRL_BUFS];
	uint16_t trans_id;
	bool ioctl_done;
	int16_t ioctl_status;
	uint16_t ioctl_len;
	uint32_t ioctl_buf;             /* the request id of the buffer holding the answer */
	uint32_t shared, h2d_mb, d2h_mb, rx_dataoffset;
	uint32_t tcm_h2d_r;             /* the chip's own array of H2D read indices (4 bytes apart) */
	uint32_t tcm_d2h_w;             /* ... and of its D2H write indices (what it has written, whatever it DMAed to us) */
	uint32_t tcm_d2h_r;             /* ... and of the D2H read indices (ours, as far as it has fetched them?) */
	unsigned events;
	uint8_t *rx_buf;                /* RX_BUFS data buffers of RX_BUF_SIZE in one piece of their own (uncached view) */
	uint64_t rx_buf_pa;
	unsigned rx_posted;             /* on the rx post ring, not yet given back */
	unsigned rx_frames, rx_eapol, rx_bad, rx_bytes;
	uint16_t rx_types[8];           /* the first ethertypes seen, for the log */
	unsigned rx_type_count[8];
} mb;

/*
 * The rings' lock, from the start of the steps: once en0 is up, its thread (the completion rings, every 2-10 ms), the
 * stack's sender and the station's thread (the ioctls of a scan or a join) all reach them. bcm_ioctl takes it itself;
 * the long waits (a scan, a join) take it for each look and let go between.
 */
static lck_grp_t *wl_group;
static lck_mtx_t *wl_lock;

static inline void
wl_take(void)
{
	if (wl_lock != NULL) {
		lck_mtx_lock(wl_lock);
	}
}

static inline void
wl_give(void)
{
	if (wl_lock != NULL) {
		lck_mtx_unlock(wl_lock);
	}
}

/* how far the chip has read an H2D ring: from the array it DMAs to us, or (if that has not moved) its own */
static uint16_t
h2d_read_index(unsigned ring)
{
	uint16_t r = (uint16_t)mb.idx[mb.h2d_r + ring];

	if (r == mb.w[ring] || mb.tcm_h2d_r == 0) {
		return r;
	}
	return (uint16_t)mem_rd(mb.tcm_h2d_r + 4 * ring);
}

/* the cache's lines over these bytes written back and dropped: what the chip wrote is what is read next */
static void
dma_drop(vm_offset_t at, uint32_t length)
{
	for (vm_offset_t line = at & ~63ul; line < at + length; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* one physically contiguous piece, its cache flushed (dma_drop() before each read of what the chip put there) */
static vm_offset_t
dma_piece_cached(uint32_t size, uint64_t *pa)
{
	vm_offset_t cached = 0;

	size = (uint32_t)round_page(size);
	if (kmem_alloc_contig(kernel_map, &cached, size, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return 0;
	}
	bzero((void *)cached, size);
	dma_drop(cached, size);
	*pa = kvtophys(cached);
	return cached;
}

/* one physically contiguous piece, its cache flushed and seen through an uncached mapping from then on */
static vm_offset_t
dma_piece(uint32_t size, uint64_t *pa)
{
	vm_offset_t cached = 0;

	size = (uint32_t)round_page(size);
	if (kmem_alloc_contig(kernel_map, &cached, size, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return 0;
	}
	bzero((void *)cached, size);
	for (vm_offset_t line = cached; line < cached + size; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	*pa = kvtophys(cached);
	return ml_io_map_unmappable(*pa, size, VM_WIMG_WCOMB);
}

static bool
dma_init(uint32_t size)
{
	if (dma.va != 0 && dma.size >= round_page(size)) {     /* (a recovery: the same piece again, cleared) */
		bzero((void *)dma.va, dma.size);
		dma.used = 0;
		return true;
	}
	dma.va = dma_piece(size, &dma.pa);
	dma.size = (uint32_t)round_page(size);
	dma.used = 0;
	return dma.va != 0;
}

static void *
dma_take(uint32_t size, uint64_t *pa)
{
	uint32_t at = (dma.used + 4095) & ~4095u;

	if (at + size > dma.size) {
		return NULL;
	}
	dma.used = at + size;
	*pa = dma.pa + at;
	return (void *)(dma.va + at);
}

static inline void
put16(uint8_t *p, uint32_t off, uint16_t v)
{
	*(volatile uint16_t *)(p + off) = v;
}

static inline void
put32(uint8_t *p, uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(p + off) = v;
}

static inline uint16_t
get16(const uint8_t *p, uint32_t off)
{
	return *(const volatile uint16_t *)(p + off);
}

static inline uint32_t
get32(const uint8_t *p, uint32_t off)
{
	return *(const volatile uint32_t *)(p + off);
}

static void
mb_data_send(uint32_t value)
{
	for (unsigned i = 0; i < 100 && mem_rd(mb.h2d_mb) != 0; i++) {
		sleep_ms(10);
	}
	mem_wr(mb.h2d_mb, value);
	wr(cfg, CFG_SBMBX, 1);
}

static bool fw_halted;                          /* the firmware trapped: nothing more is asked of it until bcm_recover */
static volatile bool recovering;                /* bcm_recover at work: the station refuses work */
static thread_call_t recover_call;
static uint32_t recover_max = 3;                /* boot-arg wifi_recover=N: at most N recoveries in 5 minutes (0: none) */
static void bcm_recover(thread_call_param_t p0, thread_call_param_t p1);
static bool bcm_steps(void);
static void fw_halt_said(void);

/* the chip's mailbox word: deep sleep requests answered (as brcmfmac), a halt said -- with the firmware's console, where
 * it prints its trap (11-10, rejoin1: it halted during the fourth handshake with a wrong passphrase) */
static void
mb_data_check(void)
{
	uint32_t d;

	if (fw_halted) {
		return;
	}
	d = mem_rd(mb.d2h_mb);
	if (d == 0) {
		return;
	}
	mem_wr(mb.d2h_mb, 0);
	printf("wifi: %u: the chip's mailbox: 0x%08x%s%s%s\n", step, d, (d & D2H_MB_DS_ENTER_REQ) ? " (deep sleep asked)" :
	    "", (d & D2H_MB_DS_EXIT_NOTE) ? " (deep sleep over)" : "", (d & D2H_MB_FWHALT) ? " (THE FIRMWARE HALTED)" : "");
	if (d & D2H_MB_FWHALT) {
		fw_halted = true;
		/* where every ring stood: the firmware's write against our read on the completion rings, ours against its on
		 * the submission rings (control, rx post, the flow ring) -- which one was it waiting on? */
		printf("wifi: at the halt: D2H ctrl w %u r %u, txcpl w %u r %u, rxcpl w %u r %u; H2D ctrl w %u r %u, rxpost w %u r %u, "
		    "flow w %u r %u; %u rx buffers posted, %u frames received, %u events\n",
		    mb.idx[mb.d2h_w + 0], mb.r[RING_D2H_CTRL], mb.idx[mb.d2h_w + 1], mb.r[RING_D2H_TXCPL], mb.idx[mb.d2h_w + 2],
		    mb.r[RING_D2H_RXCPL], mb.w[RING_H2D_CTRL], h2d_read_index(RING_H2D_CTRL), mb.w[RING_H2D_RXPOST],
		    h2d_read_index(RING_H2D_RXPOST), mb.idx[mb.h2d_w + 2], mb.idx[mb.h2d_r + 2], mb.rx_posted, mb.rx_frames,
		    mb.events);
		tx_stats_say("at the halt");
		printf("wifi: the firmware's console, its last words (pcie_shared flags 0x%08x):\n", mem_rd(mb.shared + SHARED_FLAGS));
		console_say(mb.shared);
		{
			/* a trap in txq_hw_fill: the batch it was at (r10) -- its frames and the length of its headers */
			const uint32_t t = mem_rd(mb.shared + 4);       /* pcie_shared's trap_addr: type, epc, cpsr, spsr, r0 ... r12 */

			if (t >= ram_base && t + 80 <= ram_base + ram_size) {
				const uint32_t at = mem_rd(t + 4 * (4 + 10));

				if (at >= ram_base && at + 0x400 <= ram_base + ram_size) {
					printf("wifi: at the halt: r10's batch: headers of %u bytes, word 0x3e8 0x%08x, flags 0x%08x\n",
					    mem_rd(at + 4) & 0xffff, mem_rd(at + 0x3e8), mem_rd(at + 0x3dc));
				}
			}
		}
		if (recover_call != NULL && recover_max != 0) {
			recovering = true;
			thread_call_enter(recover_call);        /* (outside this lock: the chip started again from scratch) */
		}
		if (trap_data != NULL && *(volatile uint32_t *)trap_data != 0) {
			printf("wifi: its extended trap data (the first 64 bytes):");
			for (int i = 0; i < 16; i++) {
				printf(" %08x", ((volatile uint32_t *)trap_data)[i]);
			}
			printf("\n");
		}
		fw_halt_said();
		return;
	}
	if (d & D2H_MB_DS_ENTER_REQ) {
		mb_data_send(H2D_MB_DS_ACK);
	}
}

/* room for one item on an H2D ring, or NULL */
static uint8_t *
h2d_reserve(unsigned ring)
{
	unsigned h = ring;              /* the H2D rings' index in the arrays */
	uint16_t next = (uint16_t)((mb.w[ring] + 1) % ring_items[ring]);
	/*
	 * (the rx post ring's read index as last seen: there is room until the write index, one step at a time, comes to it, and only
	 * then is it read again -- uncached, for every frame received)
	 */
	static uint16_t post_seen;

	if ((ring != RING_H2D_RXPOST || next == post_seen || mb.w[ring] == 0) &&
	    (post_seen = ring == RING_H2D_RXPOST ? (uint16_t)mb.idx[mb.h2d_r + h] : post_seen,
	    next == (uint16_t)mb.idx[mb.h2d_r + h]) && next == h2d_read_index(ring)) {
		return NULL;
	}
	uint8_t *item = mb.ring[ring] + (uint32_t)mb.w[ring] * ring_item_size[ring];

	bzero(item, ring_item_size[ring]);
	return item;
}

static void
h2d_commit(unsigned ring, unsigned count)
{
	mb.w[ring] = (uint16_t)((mb.w[ring] + count) % ring_items[ring]);
	mb.idx[mb.h2d_w + ring] = mb.w[ring];
	__asm__ volatile ("dsb sy" ::: "memory");
	pcie_wr(PCIE_H2D_MAILBOX_0, 1);
}

/* ---- events ---- */

static void en0_link_update(void);
static bool en0_attached;
static bool en0_live;                           /* the rings and the flow ring there: en0 carries frames (step 8) */
static void sta_heard_add(const uint8_t *b, uint32_t blen);
static void sta_link_check(void);
static bool sta_collect;
static volatile int sta_phase;                  /* (the station's state: defined with the station, below) */
static struct hakios_sta_bss sta_bss;
static bool bss_now(struct hakios_sta_bss *x, bool locked);

#define EV_SET_SSID             0
#define EV_AUTH                 3
#define EV_DEAUTH               5
#define EV_DEAUTH_IND           6
#define EV_ASSOC                7
#define EV_DISASSOC_IND         12
#define EV_LINK                 16
#define EV_ROAM                 19
#define EV_PSK_SUP              46
#define EV_COUNTRY_CODE_CHANGED 47
#define EV_IF                   54
#define EV_ESCAN_RESULT         69
#define EV_BSSID                125             /* the access point changed while joined */
#define EV_AUTH_START           194             /* the host's part of an authentication (SAE) is due */
#define EV_STATUS_PARTIAL       8
#define EVENT_HDR               (14 + 10)       /* Ethernet, then Broadcom's header */
#define EVENT_MSG               48              /* the event itself, big-endian */

static inline uint32_t
be32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

#define HEARD_MOST              64
static struct heard {
	uint8_t bssid[6], ssid[33], ssid_len;
	uint16_t chanspec, capability;
	int16_t rssi;
} heard[HEARD_MOST];
static unsigned heard_count;
static bool escan_done;
static int escan_status = -1;
static int join_status = -1;            /* SET_SSID's status (0: joined), -1: not yet */
static bool link_up, keyed;
static int psk_status = -1;
/* SAE's events for the station's thread (sae_step), under the rings' lock: whom to start with, and the frames heard */
#define SAE_HEARD_MOST          4
static struct {
	bool start;
	uint8_t next[6], peer[6];               /* told by the event; the one under way */
	unsigned r, w;
	uint32_t length[SAE_HEARD_MOST];
	uint8_t body[SAE_HEARD_MOST][512];
} sae_heard;
static volatile bool country_changed;
static bool sta_roamed;                 /* the firmware says it moved: the network is looked at again at once (en0_poll) */

static void
escan_result(const uint8_t *d, uint32_t len)
{
	if (len < 12) {
		return;
	}
	uint32_t buflen = get32(d, 0), at = 12;
	uint16_t count = get16(d, 10);

	if (buflen > len) {
		buflen = len;
	}
	for (unsigned n = 0; n < count && at + 90 <= buflen; n++) {
		const uint8_t *b = d + at;
		uint32_t blen = get32(b, 4);
		struct heard h;

		if (blen < 90 || at + blen > buflen) {
			break;
		}
		bzero(&h, sizeof(h));
		memcpy(h.bssid, b + 8, 6);
		h.capability = get16(b, 16);
		h.ssid_len = b[18] > 32 ? 32 : b[18];
		memcpy(h.ssid, b + 19, h.ssid_len);
		h.chanspec = get16(b, 72);
		h.rssi = (int16_t)get16(b, 78);
		unsigned i;

		for (i = 0; i < heard_count; i++) {
			if (memcmp(heard[i].bssid, h.bssid, 6) == 0) {
				if (h.rssi > heard[i].rssi) {
					heard[i] = h;
				}
				break;
			}
		}
		if (i == heard_count && heard_count < HEARD_MOST) {
			heard[heard_count++] = h;
		}
		if (sta_collect) {
			sta_heard_add(b, blen);
		}
		at += (blen + 3) & ~3u;
	}
}

static void
event_handle(const uint8_t *frame, uint32_t length)
{
	if (length < EVENT_HDR + EVENT_MSG) {
		/* (11-09: three of 54 bytes during the join -- shorter than a WLC event: from the ethertype on, to decode) */
		char hex[3 * 64 + 1];
		unsigned at = 0;

		hex[0] = 0;
		for (uint32_t i = 12; i < length && i < 12 + 64; i++) {
			at += (unsigned)snprintf(hex + at, sizeof(hex) - at, " %02x", frame[i]);
		}
		printf("wifi: %u: an event of %u bytes; from byte 12:%s\n", step, length, hex);
		return;
	}
	const uint8_t *e = frame + EVENT_HDR;
	uint32_t type = be32(e + 4), status = be32(e + 8), reason = be32(e + 12), datalen = be32(e + 20);
	const uint8_t *data = e + EVENT_MSG;

	if (datalen > length - EVENT_HDR - EVENT_MSG) {
		datalen = length - EVENT_HDR - EVENT_MSG;
	}
	if (type == EV_ESCAN_RESULT) {
		escan_result(data, datalen);
		if (status != EV_STATUS_PARTIAL) {
			escan_done = true;
			escan_status = (int)status;
		}
		return;
	}
	uint16_t flags = (uint16_t)(e[2] << 8 | e[3]);
	const char *name = "";

	switch (type) {
	case EV_SET_SSID:
		name = " (set SSID: 0 joined, 1 failed, 2 no network, 3 timeout)";
		join_status = (int)status;
		break;
	case EV_AUTH:
		name = " (authentication)";
		/* (SAE's: the frame from its algorithm number on) */
		if (be32(e + 16) == 3 && datalen >= 6 && datalen <= sizeof(sae_heard.body[0]) &&
		    sae_heard.w - sae_heard.r < SAE_HEARD_MOST) {
			memcpy(sae_heard.body[sae_heard.w % SAE_HEARD_MOST], data, datalen);
			sae_heard.length[sae_heard.w % SAE_HEARD_MOST] = datalen;
			sae_heard.w++;
		}
		break;
	case EV_AUTH_START:
		name = " (SAE wanted)";
		memcpy(sae_heard.next, e + 24, 6);
		sae_heard.start = true;
		break;
	case EV_ASSOC: name = " (association)"; break;
	case EV_DEAUTH: case EV_DEAUTH_IND: name = " (deauthenticated)"; link_up = keyed = false; break;
	case EV_DISASSOC_IND: name = " (disassociated)"; link_up = keyed = false; break;
	case EV_LINK:
		link_up = (flags & 1) != 0;
		name = link_up ? " (link up)" : " (link down)";
		if (!link_up) {
			keyed = false;
		}
		break;
	case EV_PSK_SUP:
		psk_status = (int)status;
		keyed = status == 6;
		name = status == 6 ? " (supplicant: keys set)" : " (supplicant: 4 authenticating, 5 key exchange, 6 keyed, 7 timeout)";
		break;
	case EV_ROAM: case EV_BSSID:
		name = type == EV_ROAM ? " (roaming: 0 moved)" : " (the access point changed)";
		sta_roamed = sta_roamed || status == 0;
		break;
	case EV_COUNTRY_CODE_CHANGED: name = " (country code changed)"; country_changed = true; break;
	case EV_IF: name = " (interface)"; break;
	case 75: {
		/*
		 * WLC_E_ACTION_FRAME_RX: an 802.11 action frame the firmware hands up (wl_event_rx_frame_data_t, then the frame
		 * from its 802.11 header). (11-12, TODO 35e: three, 3 s apart, right after the join -- and frames for the host
		 * held until ~25 s later or for minutes: which kind are they? 3 block ack, 8 SA query, 5 radio measurement, 10
		 * WNM.) The first ten said, all of them.
		 */
		static unsigned said;
		char hex[3 * 72 + 1];
		unsigned at = 0;

		name = " (action frame received)";
		hex[0] = 0;
		for (uint32_t i = 0; i < datalen && i < 72; i++) {
			at += (unsigned)snprintf(hex + at, sizeof(hex) - at, " %02x", data[i]);
		}
		if (said++ < 10) {
			printf("wifi: %u: action frame:%s\n", step, hex);
		}
		break;
	}
	}
	printf("wifi: %u: event %u%s, status %u, reason %u, flags 0x%x, %u bytes\n", step, type, name, status, reason, flags,
	    datalen);
	en0_link_update();
	sta_link_check();
}

static void
ctrl_buf_post(uint32_t id)
{
	uint8_t *item = h2d_reserve(RING_H2D_CTRL);

	if (item == NULL) {
		printf("wifi: %u: the control ring is full\n", step);
		return;
	}
	item[0] = id <= CTRL_BUFS ? MSG_IOCTLRESP_BUF_POST : MSG_EVENT_BUF_POST;
	put32(item, 4, id);
	put16(item, 8, CTRL_BUF_SIZE);
	put32(item, 16, (uint32_t)mb.ctrl_buf_pa[id - 1]);
	put32(item, 20, (uint32_t)(mb.ctrl_buf_pa[id - 1] >> 32));
	h2d_commit(RING_H2D_CTRL, 1);
}

/* ---- received frames: data buffers on the rx post ring, given back on the rx completion ring ---- */

#define RX_POST_BATCH           32
static unsigned rx_unrung;                      /* buffers on the rx post ring the chip has not been told of */

static void
rx_post_ring(void)
{
	if (rx_unrung != 0) {
		rx_unrung = 0;
		h2d_commit(RING_H2D_RXPOST, 0);
	}
}

/*
 * Data buffers for received frames (brcmfmac's rxbuf_data_post): the firmware runs SPLITRX (its boot log: mode 4) --
 * a received data frame's payload goes straight into a HOST buffer from the rx post ring. With none posted (11-09) the
 * join associated but the WPA2 handshake never started: EAPOL's first message had nowhere to land. Posted here until
 * RX_BUFS are out (or the ring is full); each comes back with a frame on the rx completion ring and is posted again.
 */
static void
rx_post(unsigned n)
{
	uint8_t *item = h2d_reserve(RING_H2D_RXPOST);

	if (item == NULL) {
		return;
	}
	uint64_t pa = mb.rx_buf_pa + (uint64_t)n * RX_BUF_SIZE;
	item[0] = MSG_RXBUF_POST;
	put32(item, 4, RX_ID_BASE + n);	/* (a fresh id each time -- RX_ID_BASE + g * 256 + n -- delivered one frame and no more, 11-11) */
	put16(item, 10, RX_BUF_SIZE);
	put32(item, 24, (uint32_t)pa);
	put32(item, 28, (uint32_t)(pa >> 32));
	/* (the write index and the doorbell once for RX_POST_BATCH buffers: each is a write over PCIe, and work for the firmware) */
	mb.w[RING_H2D_RXPOST] = (uint16_t)((mb.w[RING_H2D_RXPOST] + 1) % ring_items[RING_H2D_RXPOST]);
	mb.rx_posted++;
	if (++rx_unrung >= RX_POST_BATCH) {
		rx_post_ring();
	}
}

/* (boot-arg wifi_rxbufs=N: fewer posted, a test -- the firmware's packet ids ran out after a few associations, 11-10) */
static uint32_t rx_bufs = RX_BUFS_LEGACY;

static bool
rx_setup(void)
{
	/*
	 * HOW MANY (11-12 evening, TODO 35e -- found in the firmware's own event logs, wifi_evhist: in EDL mode it wrote
	 * format 0xa1d0 for every unicast frame, which is pciedev_process_d2h_rxpyld's "no host buffer for this frame", and
	 * freed it; its rx post read index stood at 257 with 256 posted -- it had taken every buffer for the frames its
	 * radio writes straight into host memory (its rxlfrag pool holds 256) and had none left for a frame it has to
	 * copy up itself). bcmdhd posts what the firmware asks for: max_host_rxbufs, 16 bits at pcie_shared + 34
	 * (dhd_prot_init: MAX_HOST_RXBUFS; 0 = an old firmware, then 256); this driver posted a fixed 256 (brcmfmac's
	 * default). Now the firmware's number, at most RX_BUFS; wifi_rxbufs=N: N instead.
	 */
	uint32_t asked = mb.shared ? mem_rd(mb.shared + 32) >> 16 : 0, forced = 0;

	rx_bufs = asked ? asked : RX_BUFS_LEGACY;
	if (PE_parse_boot_argn("wifi_rxbufs", &forced, sizeof(forced)) && forced != 0) {
		rx_bufs = forced;
	}
	if (rx_bufs > RX_BUFS) {
		rx_bufs = RX_BUFS;
	}
	printf("wifi: rx buffers: the firmware asks for %u (pcie_shared + 34; its packets with host buffers: %u), %u posted\n",
	    asked, mb.shared ? mem_rd(mb.shared + 32) & 0xffff : 0, rx_bufs);
	static uint8_t *rx_area;                /* (one piece for the run: a recovery posts the same buffers again) */
	static uint64_t rx_area_pa;

	if (rx_area == NULL) {
		/* (through the cache: the frames are copied out by the processor, slow from uncached memory) */
		rx_area = (uint8_t *)dma_piece_cached(RX_BUFS * RX_BUF_SIZE, &rx_area_pa);
	}
	mb.rx_buf = rx_area;
	mb.rx_buf_pa = rx_area_pa;
	if (mb.rx_buf == NULL) {
		return false;
	}
	for (unsigned n = 0; n < rx_bufs; n++) {
		rx_post(n);
	}
	rx_post_ring();
	return true;
}

/* one received frame (Ethernet: the firmware hands 802.3 frames): counted by ethertype, EAPOL said */
static void
rx_frame(const uint8_t *f, uint32_t len, uint16_t flags, uint8_t ifidx)
{
	uint16_t type = len >= 14 ? (uint16_t)(f[12] << 8 | f[13]) : 0;
	unsigned i;

	mb.rx_frames++;
	mb.rx_bytes += len;
	for (i = 0; i < 8 && mb.rx_type_count[i] != 0 && mb.rx_types[i] != type; i++) {
	}
	if (i < 8) {
		mb.rx_types[i] = type;
		mb.rx_type_count[i]++;
	}
	/*
	 * (the 4398, 2026-11-23: frames flagged 0x2, BCMPCIE_PKT_FLAGS_FRAME_802_11, are 802.11 frames -- management ones the
	 * firmware hands up, not Ethernet: their "ethertypes" read 0xffff, 0x02cd, 0xae51. Not for en0.)
	 */
	if (flags & 0x2) {
		return;
	}
	if (en0_attached && en0_live && ifidx == 0 && len >= 14 && len <= HAKIOS_NET_FRAME_MAX) {
		hakios_net_input(f, len);
	}
	if (type == 0x888e) {
		/* EAPOL: version, type (3: key), length; the key's descriptor type and its key information (which message) */
		mb.rx_eapol++;
		printf("wifi: %u: EAPOL frame received: %u bytes, version %u, type %u, key descriptor %u, key info 0x%04x "
		    "(flags 0x%x, interface %u)\n", step, len, len > 14 ? f[14] : 0, len > 15 ? f[15] : 0, len > 18 ? f[18] : 0,
		    len > 20 ? (unsigned)(f[19] << 8 | f[20]) : 0, flags, ifidx);
	} else if (mb.rx_frames <= 8) {
		printf("wifi: %u: frame received: %u bytes, ethertype 0x%04x (flags 0x%x, interface %u)\n", step, len, type, flags,
		    ifidx);
	}
}

/* what the chip has put on the rx completion ring (and the tx completion ring: nothing sent by the host yet) */
/*
 * The D2H read doorbell (11-12, TODO 35e/35f): with the ring indices DMA'd (ours in host memory), bcmdhd does not only
 * write its read index there -- after each batch it read it RINGS H2D doorbell 0 with 0xDD000000 | ring << 16 | rd
 * (__dhd_prot_upd_read_idx: "for DMA indices case ring doorbell once n items are read to sync with dongle"); this driver
 * never did, and the firmware learned how far the host had read only as a side effect of other work -- the 11-12
 * night's "rx held unless the event logs keep it busy" and, perhaps, the old mode's trap (packet ids held by
 * completions it thinks unread). wifi_rddb=0: as before. RING: the ring's id (2-4 the common completion rings; a
 * later D2H ring: max submission rings + its D2H offset, as DHD_D2H_RING_OFFSET reads it).
 */
static bool
wifi_rddb(void)
{
	static uint32_t v = ~0u;

	if (v == ~0u) {
		v = 1;
		PE_parse_boot_argn("wifi_rddb", &v, sizeof(v));
	}
	return v != 0;
}

static void
d2h_read_doorbell(unsigned ring, uint16_t rd)
{
	if (!wifi_rddb()) {
		return;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	pcie_wr(PCIE_H2D_MAILBOX_0, 0xdd000000u | ((uint32_t)(ring & 0xff) << 16) | rd);
}

/* the lines over these bytes written back and dropped; the barrier is the caller's, once for many */
static inline void
dma_drop_lines(vm_offset_t at, uint32_t length)
{
	for (vm_offset_t line = at & ~63ul; line < at + length; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
}

/*
 * The completions [r, w) and then the frames they name made fit to be read (the ring and the frames are cached memory; nobody
 * but the chip writes the ring, and its lines are dropped before every look, so a half-written one is never kept).
 */
static void
rx_ready(uint16_t r, uint16_t w)
{
	const uint32_t size = ring_item_size[RING_D2H_RXCPL], items = ring_items[RING_D2H_RXCPL];
	const uint8_t *ring = mb.ring[RING_D2H_RXCPL];

	if (r < w) {
		dma_drop_lines((vm_offset_t)ring + r * size, (w - r) * size);
	} else {
		dma_drop_lines((vm_offset_t)ring + r * size, (items - r) * size);
		dma_drop_lines((vm_offset_t)ring, w * size);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	for (; r != w; r = (uint16_t)((r + 1) % items)) {
		const uint8_t *m = ring + r * size;
		uint32_t b = get32(m, 4) - RX_ID_BASE, len = get16(m, 14), offset = get16(m, 16);

		offset = offset != 0 ? offset : mb.rx_dataoffset;
		if (m[0] == MSG_RX_CMPLT && b < RX_BUFS && offset + len <= RX_BUF_SIZE) {
			dma_drop_lines((vm_offset_t)mb.rx_buf + b * RX_BUF_SIZE + offset, len);
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static unsigned
d2h_rx_poll(void)
{
	unsigned n = 0;
	uint16_t w = (uint16_t)mb.idx[mb.d2h_w + (RING_D2H_RXCPL - 2)];

	if (mb.rx_buf == NULL || w >= ring_items[RING_D2H_RXCPL]) {
		return 0;
	}
	if (mb.r[RING_D2H_RXCPL] != w) {
		rx_ready(mb.r[RING_D2H_RXCPL], w);
	}
	while (mb.r[RING_D2H_RXCPL] != w) {
		const uint8_t *m = mb.ring[RING_D2H_RXCPL] + (uint32_t)mb.r[RING_D2H_RXCPL] * ring_item_size[RING_D2H_RXCPL];
		uint32_t id = get32(m, 4);
		uint16_t len = get16(m, 14), offset = get16(m, 16), flags = get16(m, 18), status = get16(m, 8);

		if (m[0] == MSG_RX_CMPLT && status != 0) {
			/* (a buffer given back without a frame: flushed by the firmware? -- counted, posted again below) */
			static unsigned said;

			if (said++ < 8) {
				printf("wifi: rx completion with status %u (id 0x%x, %u bytes)\n", status, id, len);
			}
			len = 0;
		}
		if (m[0] == MSG_RX_CMPLT && id >= RX_ID_BASE && id < RX_ID_BASE + RX_BUFS) {
			unsigned b = id - RX_ID_BASE;

			if (offset == 0) {
				offset = (uint16_t)mb.rx_dataoffset;
			}
			if (offset + (uint32_t)len <= RX_BUF_SIZE) {
				rx_frame(mb.rx_buf + (uint32_t)b * RX_BUF_SIZE + offset, len, flags, m[1]);
			} else {
				mb.rx_bad++;
			}
			mb.rx_posted--;
			rx_post(b);
		} else {
			mb.rx_bad++;
			if (mb.rx_bad <= 4) {
				printf("wifi: %u: rx completion ring: message type 0x%x, id 0x%x\n", step, m[0], id);
			}
		}
		mb.r[RING_D2H_RXCPL] = (uint16_t)((mb.r[RING_D2H_RXCPL] + 1) % ring_items[RING_D2H_RXCPL]);
		if ((++n & 63) == 0) {
			mb.idx[mb.d2h_r + (RING_D2H_RXCPL - 2)] = mb.r[RING_D2H_RXCPL];
		}
	}
	if (n) {
		mb.idx[mb.d2h_r + (RING_D2H_RXCPL - 2)] = mb.r[RING_D2H_RXCPL];
		rx_post_ring();
		d2h_read_doorbell(RING_D2H_RXCPL, mb.r[RING_D2H_RXCPL]);
	}
	return n;
}

static void
rx_say(void)
{
	char types[8 * 16];
	unsigned at = 0;

	types[0] = 0;
	for (unsigned i = 0; i < 8 && mb.rx_type_count[i] != 0; i++) {
		at += (unsigned)snprintf(types + at, sizeof(types) - at, " 0x%04x:%u", mb.rx_types[i], mb.rx_type_count[i]);
	}
	printf("wifi: %u: received %u frames (%u bytes), %u EAPOL, %u bad; by ethertype:%s; %u buffers posted\n", step,
	    mb.rx_frames, mb.rx_bytes, mb.rx_eapol, mb.rx_bad, at ? types : " none", mb.rx_posted);
}

/*
 * ---- the firmware's debug info rings (bcmdhd's dhd_prot_init_info_rings; 11-11 night, TODO 35f) ----
 * The firmware keeps its event-log records (the console's "EL: <tag> <fmt>", its statistics) for the host, which
 * takes them through a pair of rings Android creates at the start: an H2D "debug buffer submit" ring (type 5) of
 * buffers posted for them, and a D2H "debug buffer completion" ring (type 4) where they come back filled. This driver
 * made neither -- and the firmware leaked them: its heap and packet ids ran out ~130 s after its start (THE TRAP).
 * Here both are made (bcmdhd's ids: the last H2D slot, max_sub - 1; the spare D2H slot, max_cpl - 1, which the
 * submit ring names as its completion ring by bcmdhd's global number max_sub + it), buffers posted, and every
 * completion posted again at once -- the records themselves are not read.
 * BUT this firmware supports the EDL ring (flags2 PCIE_SHARED2_EDL_RING) and then logs only there, as Android builds
 * bcmdhd (EWP_EDL): with the info rings made it sent nothing through them and leaked the same (info1). So by DEFAULT
 * (wifi_inforing=3) the EDL ring: one D2H ring of type 7, 256 items of 2 KB in a piece of its own, which the firmware
 * fills (host_cap HOSTCAP_EDL_RING) and this driver reads past -- THE LEAK STOPS: its free packet ids flat for minutes
 * (edl1). wifi_inforing=1: the info rings (2: their first buffers said); 4: the EDL ring, its first items said;
 * 0: neither.
 */
#define MSG_INFO_BUF_POST       0x19
#define MSG_INFO_BUF_CMPLT      0x1a
#define MSG_H2D_RING_CREATE     0x1b
#define MSG_D2H_RING_CREATE     0x1c
#define MSG_H2D_RING_CREATE_CMPLT 0x1d
#define MSG_D2H_RING_CREATE_CMPLT 0x1e
#define INFO_ITEMS              32              /* H2DRING_DYNAMIC_INFO_MAX_ITEM, D2HRING_DYNAMIC_INFO_MAX_ITEM */
#define INFO_SUB_SIZE           40              /* H2DRING_INFO_BUFPOST_ITEMSIZE */
#define INFO_CPL_SIZE           24              /* D2HRING_INFO_BUFCMPLT_ITEMSIZE */
#define INFO_BUFS               16
#define INFO_BUF_SIZE           2048
#define INFO_ID_BASE            0x3000
static struct { unsigned max_sub, max_cpl; } ring_counts;
static struct {
	uint8_t *sub, *cpl, *buf;
	uint64_t sub_pa, cpl_pa, buf_pa;
	unsigned h2d, d2h;              /* their places in the index arrays */
	uint16_t w, r;
	int d2h_status, h2d_status;     /* 1 asked, then the firmware's status (0 made) */
	unsigned completions, bytes;
	bool up;
	uint32_t mode;
	bool edl;                       /* wifi_inforing=3: the EDL ring instead (one D2H ring the firmware writes into) */
} info;
#define EDL_ITEMS               256             /* D2HRING_EDL_MAX_ITEM */
#define EDL_ITEM_SIZE           2048            /* D2HRING_EDL_ITEMSIZE */
static uint8_t *edl_ring;                       /* (its own piece, 512 KB, kept across recoveries) */

/*
 * wifi_evhist=1 (11-12 evening, TODO 35e): WHICH OF ITS LOG LINES THE FIRMWARE WRITES, counted. An EDL item is a message
 * header (12 bytes), an info header (type, length), a msgtrace header (16 bytes) and an event-log block: its length (16
 * bits), a count, the set, then records -- each its arguments (words) and LAST a header word: tag (8 bits), the number
 * of argument words (8), and the format number (16), which is the constant the firmware's code passes to event_logN
 * (fw_bcmdhd.bin: `ldr r1, =0xa1c0; movs r0, #0x30; bl event_log2` -- so a format number names the place in its code
 * that wrote the line: the drop branches all log one). Read from the block's end backward, as bcmdhd does; the counts
 * that grew are said every 30 s as tag/format+n (wifi_evhist=2: with the first two arguments of the last such record).
 */
static uint32_t evhist = ~0u;
static struct {
	uint16_t fmt;
	uint8_t tag, args;
	uint32_t count, said, a0, a1;
} evh[384];
static uint32_t evh_n, evh_lost, evh_items;

static void
edl_histogram(const uint8_t *m)
{
	if (evhist == ~0u) {
		evhist = 0;
		PE_parse_boot_argn("wifi_evhist", &evhist, sizeof(evhist));
	}
	if (evhist == 0) {
		return;
	}
	uint32_t len = get16(m, 32);            /* the block's length, its own header included */

	if (get16(m, 12) != 2 || len < 12 || 32 + len > EDL_ITEM_SIZE) {
		return;
	}
	evh_items++;
	int idx = (int)(len / 4) - 1;           /* the block's last word */
	const uint8_t *w = m + 32;

	while (idx >= 2) {
		uint32_t h = get32(w, 4 * (uint32_t)idx), tag = h & 0xff, cnt = (h >> 8) & 0xff, fmt = h >> 16, i;

		if (tag == 0) {                 /* (padding) */
			idx--;
			continue;
		}
		if ((int)cnt > idx - 2) {
			break;
		}
		for (i = 0; i < evh_n && !(evh[i].fmt == fmt && evh[i].tag == tag); i++) {
		}
		if (i == evh_n) {
			if (evh_n == sizeof(evh) / sizeof(evh[0])) {
				evh_lost++;
				idx -= (int)cnt + 1;
				continue;
			}
			evh[evh_n].fmt = (uint16_t)fmt;
			evh[evh_n].tag = (uint8_t)tag;
			evh[evh_n].count = evh[evh_n].said = 0;
			evh_n++;
		}
		evh[i].count++;
		evh[i].args = (uint8_t)cnt;
		/* (the arguments in order, the record's time stamp the last of them) */
		evh[i].a0 = cnt >= 2 ? get32(w, 4 * (uint32_t)(idx - (int)cnt)) : 0;
		evh[i].a1 = cnt >= 3 ? get32(w, 4 * (uint32_t)(idx - (int)cnt + 1)) : 0;
		idx -= (int)cnt + 1;
	}
}

/* every 30 s (en0's report): the log lines whose counts grew */
static void
edl_histogram_say(void)
{
	char line[420];
	unsigned at = 0, n = 0;

	if (evhist == 0 || evhist == ~0u) {
		return;
	}
	for (uint32_t i = 0; i < evh_n; i++) {
		if (evh[i].count == evh[i].said) {
			continue;
		}
		if (evhist >= 2) {
			at += scnprintf(line + at, sizeof(line) - at, " %x/%04x+%u(%x,%x)", evh[i].tag, evh[i].fmt,
			    evh[i].count - evh[i].said, evh[i].a0, evh[i].a1);
		} else {
			at += scnprintf(line + at, sizeof(line) - at, " %x/%04x+%u", evh[i].tag, evh[i].fmt, evh[i].count - evh[i].said);
		}
		evh[i].said = evh[i].count;
		if (++n % 16 == 0 || at > sizeof(line) - 48) {
			printf("wifi: evhist:%s\n", line);
			at = 0;
		}
	}
	if (at != 0) {
		printf("wifi: evhist:%s\n", line);
	}
	printf("wifi: evhist: %u items so far, %u kinds of line (%u more not kept)\n", evh_items, evh_n, evh_lost);
}
static uint64_t edl_ring_pa;

static void
info_buf_post(uint32_t n)
{
	uint8_t *item = info.sub + (uint32_t)info.w * INFO_SUB_SIZE;
	uint64_t pa = info.buf_pa + (uint64_t)n * INFO_BUF_SIZE;

	bzero(item, INFO_SUB_SIZE);
	item[0] = MSG_INFO_BUF_POST;
	put32(item, 4, INFO_ID_BASE + n);
	put16(item, 8, INFO_BUF_SIZE);
	put32(item, 16, (uint32_t)pa);
	put32(item, 20, (uint32_t)(pa >> 32));
	info.w = (uint16_t)((info.w + 1) % INFO_ITEMS);
	mb.idx[mb.h2d_w + info.h2d] = info.w;
	__asm__ volatile ("dsb sy" ::: "memory");
	pcie_wr(PCIE_H2D_MAILBOX_0, 1);
}

/* what the firmware has put on the debug info completion ring: each buffer posted again (the rings' lock held) */
static unsigned
info_poll(void)
{
	unsigned n = 0;

	if (!info.up) {
		return 0;
	}
	uint16_t w = (uint16_t)mb.idx[mb.d2h_w + info.d2h];

	if (info.edl) {                 /* (the EDL ring: its items are the logs themselves -- read past, counted) */
		if (w >= EDL_ITEMS) {
			return 0;
		}
		while (info.r != w) {
			if (info.mode == 4 && (info.completions < 6 || (info.completions >= 40 && info.completions < 70))) {
				/* (wifi_inforing=4: what EDL items hold -- the first few, and some after the join: 48 bytes each) */
				const uint8_t *m = edl_ring + (uint32_t)info.r * EDL_ITEM_SIZE;
				char hex[48 * 3 + 1];

				for (unsigned i = 0; i < 48; i++) {
					snprintf(hex + 3 * i, 4, " %02x", m[i]);
				}
				printf("wifi: edl: item %u (#%u):%s\n", info.r, info.completions, hex);
			}
			edl_histogram(edl_ring + (uint32_t)info.r * EDL_ITEM_SIZE);
			info.completions++;
			info.r = (uint16_t)((info.r + 1) % EDL_ITEMS);
			mb.idx[mb.d2h_r + info.d2h] = info.r;
			n++;
		}
		if (n) {
			d2h_read_doorbell(ring_counts.max_sub + info.d2h, info.r);
		}
		return n;
	}
	if (w >= INFO_ITEMS) {
		return 0;
	}
	while (info.r != w) {
		const uint8_t *m = info.cpl + (uint32_t)info.r * INFO_CPL_SIZE;
		uint32_t id = get32(m, 4);
		uint16_t len = get16(m, 12);

		if (m[0] == MSG_INFO_BUF_CMPLT && id >= INFO_ID_BASE && id < INFO_ID_BASE + INFO_BUFS) {
			info.completions++;
			info.bytes += len;
			if (info.mode == 2 && info.completions <= 20) {
				printf("wifi: info: a buffer back with %u bytes of the firmware's logs (status %d)\n", len,
				    (int16_t)get16(m, 8));
			}
			info_buf_post(id - INFO_ID_BASE);
		}
		info.r = (uint16_t)((info.r + 1) % INFO_ITEMS);
		mb.idx[mb.d2h_r + info.d2h] = info.r;
		n++;
	}
	if (n) {
		d2h_read_doorbell(ring_counts.max_sub + info.d2h, info.r);
	}
	return n;
}

static unsigned d2h_ctrl_poll(void);

/*
 * WHICH MODE (11-12 night, TODO 35e/35f) -- wifi_edl=1: the EDL ring (host_cap HOSTCAP_EDL_RING and a D2H ring of type
 * 7): the firmware's event logs go there and it never runs out of packet ids (35f's trap fixed) -- BUT it hands the
 * host one received frame after the join and then holds them all (it releases held rx only as a side effect of its
 * event logs going the old way): no ARP answer, no DNS, iOS "offline". Default (0), the old mode: no host_cap, no
 * EDL ring, event-log tags 121-482 off (0-120 left on: with them off rx is held too -- the volume, no single tag):
 * rx flows ~25 s after the join, and the firmware traps every ~2-3 minutes (its packet ids gone into event logs no
 * ring takes) and is recovered in 7.6 s -- the internet there ~75% of the time (uptime-legacy 25/35 fetches,
 * ev121-482 24/32) against ~0% with the EDL ring. Until the rx hold is understood, the mode with an internet.
 */
static bool
wifi_edl(void)
{
	static uint32_t edl = ~0u;

	if (edl == ~0u) {
		/*
		 * 11-12 EVENING: THE EDL MODE IS THE DEFAULT AGAIN -- its lost rx was never the EDL ring's doing: the driver
		 * posted 256 rx buffers where the firmware asks for 1023 (rx_setup), the firmware took them all for the frames
		 * its radio writes into host memory and had none for a frame it copies up itself, which is every unicast
		 * frame outside an A-MPDU -- the ARP answer first of all. (The old mode "worked" because its piled-up event
		 * logs kept the firmware from taking them all.) With the firmware's number posted (rxbufs-edl): 323 frames in
		 * the first 30 s, every fetch 200 from the first, no trap. wifi_edl=0: the old mode.
		 */
		edl = 1;
		PE_parse_boot_argn("wifi_edl", &edl, sizeof(edl));
	}
	return edl != 0;
}

/* the two rings asked for and the buffers posted (step 6, the rings' lock held) */
static void
info_rings_up(void)
{
	uint64_t t0;

	info.mode = wifi_edl() ? 3 : 0; /* (the EDL ring with wifi_edl=1, with host_cap's HOSTCAP_EDL_RING: rings_up) */
	PE_parse_boot_argn("wifi_inforing", &info.mode, sizeof(info.mode));
	if (info.mode == 0) {
		return;
	}
	if (ring_counts.max_cpl < 4 || ring_counts.max_sub < 3) {
		printf("wifi: 6: no spare ring slots for the debug info rings (%u submission, %u completion)\n", ring_counts.max_sub,
		    ring_counts.max_cpl);
		return;
	}
	info.h2d = ring_counts.max_sub - 1;
	info.d2h = ring_counts.max_cpl - 1;
	if (info.mode >= 3) {
		/* the EDL ring (bcmdhd's dhd_prot_init_edl_rings, used when the firmware says PCIE_SHARED2_EDL_RING and the
		 * host_cap has HOSTCAP_EDL_RING: wifi_hostcap=0x10000000): one D2H ring, type 7, 256 items of 2 KB */
		if (edl_ring == NULL) {
			edl_ring = (uint8_t *)dma_piece(EDL_ITEMS * EDL_ITEM_SIZE, &edl_ring_pa);
		}
		if (edl_ring == NULL) {
			printf("wifi: 6: no 512 KB in one piece for the EDL ring\n");
			return;
		}
		bzero(edl_ring, EDL_ITEMS * EDL_ITEM_SIZE);
		uint8_t *it = h2d_reserve(RING_H2D_CTRL);
		if (it == NULL) {
			return;
		}
		it[0] = MSG_D2H_RING_CREATE;
		put32(it, 4, 0xfff9);
		put16(it, 8, (uint16_t)info.d2h);
		put16(it, 10, 7);                       /* BCMPCIE_D2H_RING_TYPE_EDL */
		put32(it, 16, (uint32_t)edl_ring_pa);
		put32(it, 20, (uint32_t)(edl_ring_pa >> 32));
		put16(it, 24, EDL_ITEMS);
		put16(it, 26, EDL_ITEM_SIZE);
		info.d2h_status = 1;
		h2d_commit(RING_H2D_CTRL, 1);
		for (t0 = mach_absolute_time(); info.d2h_status == 1 && micros_since(t0) < 1000000;) {
			if (d2h_ctrl_poll() == 0) {
				delay(200);
			}
		}
		printf("wifi: 6: the EDL ring (D2H %u, %u x %u bytes): %s %d\n", info.d2h, EDL_ITEMS, EDL_ITEM_SIZE,
		    info.d2h_status == 0 ? "MADE" : info.d2h_status == 1 ? "no answer" : "refused", info.d2h_status);
		if (info.d2h_status == 0) {
			info.edl = true;
			info.up = true;
		}
		return;
	}
	info.sub = dma_take(INFO_ITEMS * INFO_SUB_SIZE, &info.sub_pa);
	info.cpl = dma_take(INFO_ITEMS * INFO_CPL_SIZE, &info.cpl_pa);
	info.buf = dma_take(INFO_BUFS * INFO_BUF_SIZE, &info.buf_pa);
	if (info.sub == NULL || info.cpl == NULL || info.buf == NULL) {
		printf("wifi: 6: no room for the debug info rings\n");
		return;
	}
	bzero(info.sub, INFO_ITEMS * INFO_SUB_SIZE);
	bzero(info.cpl, INFO_ITEMS * INFO_CPL_SIZE);

	/* the completion ring first (d2h_ring_create_req_t), then the submit ring naming it (h2d_ring_create_req_t) */
	uint8_t *item = h2d_reserve(RING_H2D_CTRL);
	if (item == NULL) {
		return;
	}
	item[0] = MSG_D2H_RING_CREATE;
	put32(item, 4, 0xfff9);                         /* (DHD_D2H_DBGRING_REQ_PKTID's like) */
	put16(item, 8, (uint16_t)info.d2h);
	put16(item, 10, 4);                             /* BCMPCIE_D2H_RING_TYPE_DBGBUF_CPL */
	put32(item, 16, (uint32_t)info.cpl_pa);
	put32(item, 20, (uint32_t)(info.cpl_pa >> 32));
	put16(item, 24, INFO_ITEMS);
	put16(item, 26, INFO_CPL_SIZE);
	info.d2h_status = 1;
	h2d_commit(RING_H2D_CTRL, 1);
	for (t0 = mach_absolute_time(); info.d2h_status == 1 && micros_since(t0) < 1000000;) {
		if (d2h_ctrl_poll() == 0) {
			delay(200);
		}
	}
	if (info.d2h_status != 0) {
		printf("wifi: 6: the debug info completion ring (D2H %u): %s %d\n", info.d2h, info.d2h_status == 1 ? "no answer" :
		    "refused", info.d2h_status);
		return;
	}
	if ((item = h2d_reserve(RING_H2D_CTRL)) == NULL) {
		return;
	}
	item[0] = MSG_H2D_RING_CREATE;
	put32(item, 4, 0xfffa);
	put16(item, 8, (uint16_t)info.h2d);
	item[10] = 5;                                   /* BCMPCIE_H2D_RING_TYPE_DBGBUF_SUBMIT */
	item[11] = 1;                                   /* one completion ring */
	put32(item, 16, (uint32_t)info.sub_pa);
	put32(item, 20, (uint32_t)(info.sub_pa >> 32));
	put16(item, 24, INFO_ITEMS);
	put16(item, 26, INFO_SUB_SIZE);
	put16(item, 28, (uint16_t)(ring_counts.max_sub + info.d2h));
	info.h2d_status = 1;
	h2d_commit(RING_H2D_CTRL, 1);
	for (t0 = mach_absolute_time(); info.h2d_status == 1 && micros_since(t0) < 1000000;) {
		if (d2h_ctrl_poll() == 0) {
			delay(200);
		}
	}
	if (info.h2d_status != 0) {
		printf("wifi: 6: the debug info submit ring (H2D %u): %s %d\n", info.h2d, info.h2d_status == 1 ? "no answer" :
		    "refused", info.h2d_status);
		return;
	}
	info.up = true;
	for (uint32_t i = 0; i < INFO_BUFS; i++) {
		info_buf_post(i);
	}
	printf("wifi: 6: THE DEBUG INFO RINGS are made (H2D %u, D2H %u: the firmware's logs have somewhere to go), %u buffers "
	    "of %u bytes posted\n", info.h2d, info.d2h, INFO_BUFS, INFO_BUF_SIZE);
}

static void flow_created(int16_t status, uint16_t ring);
static void flow_deleted(int16_t status, uint16_t ring);
static unsigned d2h_tx_poll(void);

/* kern.hakios.wlstat: how the rings are kept up with, since it was last read */
static struct {
	uint64_t since, polled_at;
	uint32_t polls, poll_gap_most, tx_n, tx_batches, tx_batch_most, rx_n, rx_batches, rx_batch_most, dropped, full;
	uint64_t tx_us, tx_us_most;
} wls;


/*
 * wifi_msi=2 (2026-12-22): real interrupts. The chip's MSI goes to the root port's MSI controller (akita_pcie_msi), the
 * handler wakes en0's thread (en0_wait), and the chip's registers are read only after one (and once a second, to be sure):
 * a register read every few ms would keep the link out of L1.2 (wifi_l1ss=1). Until the first interrupt has come, en0's thread
 * asks as before.
 */
extern bool akita_pcie_msi(uint64_t address, void (*arrived)(void));
extern void akita_pcie_l1ss(bool on);
extern uint32_t akita_pcie_state(void);
extern void akita_pcie_hold(bool on);
/* leaving L1.2 takes a few hundred us: with 16 frames and more within 20 ms the link stays awake until 100 ms after the last such burst */
static bool l1_held;
static uint32_t l1_frames, l1_holds;
static uint64_t l1_window_at, l1_busy_at;
static bool irq_on;                             /* the root port's side is set */
static volatile uint32_t irq_pending, irq_count;
static uint32_t irq_missed, irq_waits, irq_timeouts;    /* missed: work found by the once-a-second look */
static uint32_t l1ss_want;
static uint8_t irq_event;

static void
en0_interrupt(void)
{
	os_atomic_inc(&irq_count, relaxed);
	os_atomic_store(&irq_pending, 1, release);
	thread_wakeup((event_t)&irq_event);
}

static bool mb_look;                            /* an interrupt came: the mailbox is worth a read */

/* what the chip has put on its control completion ring */
static unsigned
d2h_ctrl_poll(void)
{
	unsigned n = 0;
	uint16_t w = (uint16_t)mb.idx[mb.d2h_w + (RING_D2H_CTRL - 2)];

	if (w >= ring_items[RING_D2H_CTRL]) {
		return 0;
	}
	while (mb.r[RING_D2H_CTRL] != w) {
		const uint8_t *m = mb.ring[RING_D2H_CTRL] + (uint32_t)mb.r[RING_D2H_CTRL] * ring_item_size[RING_D2H_CTRL];
		uint8_t type = m[0];
		uint32_t id = get32(m, 4);

		switch (type) {
		case MSG_IOCTLPTR_REQ_ACK:
			if ((int16_t)get16(m, 8) != 0) {
				printf("wifi: %u: ioctl not taken: status %d\n", step, (int16_t)get16(m, 8));
			}
			break;
		case MSG_IOCTL_CMPLT:
			mb.ioctl_status = (int16_t)get16(m, 8);
			mb.ioctl_len = get16(m, 12);
			mb.ioctl_buf = id;
			mb.ioctl_done = true;
			break;
		case MSG_WL_EVENT:
			if (id > CTRL_BUFS && id <= CTRL_BUFS + event_bufs) {
				event_handle(mb.ctrl_buf[id - 1] + mb.rx_dataoffset, get16(m, 12));
				mb.events++;
				ctrl_buf_post(id);
			}
			break;
		case MSG_FLOW_RING_CREATE_CMPLT:
			flow_created((int16_t)get16(m, 8), get16(m, 10));
			break;
		case MSG_D2H_RING_CREATE_CMPLT:
			info.d2h_status = (int16_t)get16(m, 8);
			break;
		case MSG_H2D_RING_CREATE_CMPLT:
			info.h2d_status = (int16_t)get16(m, 8);
			break;
		case MSG_FLOW_RING_DELETE_CMPLT:
			flow_deleted((int16_t)get16(m, 8), get16(m, 10));
			break;
		case MSG_GEN_STATUS:
		case MSG_RING_STATUS:
			printf("wifi: %u: %s status %d (ring %u)\n", step, type == MSG_GEN_STATUS ? "general" : "ring",
			    (int16_t)get16(m, 8), get16(m, 10));
			break;
		default:
			printf("wifi: %u: message type 0x%x on the control completion ring\n", step, type);
		}
		mb.r[RING_D2H_CTRL] = (uint16_t)((mb.r[RING_D2H_CTRL] + 1) % ring_items[RING_D2H_CTRL]);
		mb.idx[mb.d2h_r + (RING_D2H_CTRL - 2)] = mb.r[RING_D2H_CTRL];
		n++;
	}
	if (n) {
		d2h_read_doorbell(RING_D2H_CTRL, mb.r[RING_D2H_CTRL]);
	}
	{
		unsigned got = d2h_rx_poll();

		if (got != 0) {
			wls.rx_n += got;
			wls.rx_batches++;
			wls.rx_batch_most = got > wls.rx_batch_most ? got : wls.rx_batch_most;
		}
		n += got;
	}
	n += d2h_tx_poll();
	n += info_poll();
	static uint64_t mb_looked_at;
	if (!irq_on || irq_count == 0 || !en0_live || mb_look || micros_since(mb_looked_at) > 1000000) {
		mb_looked_at = mach_absolute_time();
		mb_look = false;
		mb_data_check();
	}
	return n;
}

/*
 * One ioctl: `cmd`, `in` (of `in_len`, the input) and room for `out_len` in the answer; the answer is copied into
 * `out` (up to out_len). Returns the firmware's status (0: done), or -1000 for no answer within 2 s.
 */
static int bcm_ioctl_locked(uint32_t cmd, const void *in, uint32_t in_len, void *out, uint32_t out_len);

static int
bcm_ioctl(uint32_t cmd, const void *in, uint32_t in_len, void *out, uint32_t out_len)
{
	int err;

	wl_take();
	err = bcm_ioctl_locked(cmd, in, in_len, out, out_len);
	wl_give();
	return err;
}

static int
bcm_ioctl_locked(uint32_t cmd, const void *in, uint32_t in_len, void *out, uint32_t out_len)
{
	uint8_t *item;
	uint32_t len = in_len > out_len ? in_len : out_len;

	if (len > IOCTL_MAX) {
		len = IOCTL_MAX;
	}
	if ((item = h2d_reserve(RING_H2D_CTRL)) == NULL) {
		return -1001;
	}
	bzero(mb.ioctl_req, IOCTL_MAX);
	memcpy(mb.ioctl_req, in, in_len > IOCTL_MAX ? IOCTL_MAX : in_len);
	mb.trans_id++;
	mb.ioctl_done = false;
	item[0] = MSG_IOCTLPTR_REQ;
	put32(item, 4, IOCTL_REQ_ID);
	put32(item, 8, cmd);
	put16(item, 12, mb.trans_id);
	put16(item, 14, (uint16_t)len);
	/* the answer's room: never less than the request (the firmware answers in place: brcmfmac sends the longer) */
	put16(item, 16, (uint16_t)(out_len > len ? (out_len > CTRL_BUF_SIZE ? CTRL_BUF_SIZE : out_len) : len));
	put32(item, 24, (uint32_t)mb.ioctl_req_pa);
	put32(item, 28, (uint32_t)(mb.ioctl_req_pa >> 32));
	h2d_commit(RING_H2D_CTRL, 1);

	uint64_t t0 = mach_absolute_time();

	while (!mb.ioctl_done && micros_since(t0) < 2000000) {
		if (d2h_ctrl_poll() == 0) {
			delay(200);
		}
	}
	if (!mb.ioctl_done) {
		return -1000;
	}
	if (mb.ioctl_buf >= 1 && mb.ioctl_buf <= CTRL_BUFS) {
		if (out && out_len) {
			uint32_t n = mb.ioctl_len < out_len ? mb.ioctl_len : out_len;

			memcpy(out, mb.ctrl_buf[mb.ioctl_buf - 1] + mb.rx_dataoffset, n);
		}
		ctrl_buf_post(mb.ioctl_buf);
	}
	return mb.ioctl_status;
}

/* an iovar: its name, a NUL, the data */
static int
iovar_get(const char *name, void *out, uint32_t out_len)
{
	uint8_t req[IOCTL_MAX];
	uint32_t n = (uint32_t)strlen(name) + 1;

	bzero(req, sizeof(req));
	memcpy(req, name, n);
	return bcm_ioctl(WLC_GET_VAR, req, n > out_len ? n : out_len, out, out_len);
}

static int
iovar_set(const char *name, const void *data, uint32_t len)
{
	uint8_t req[IOCTL_MAX];
	uint32_t n = (uint32_t)strlen(name) + 1;

	if (n + len > sizeof(req)) {
		return -1002;
	}
	memcpy(req, name, n);
	memcpy(req + n, data, len);
	return bcm_ioctl(WLC_SET_VAR, req, n + len, NULL, n + len);
}

/* a blob (the CLM's regulatory data, the transmit caps) in chunks of 1400 bytes, as brcmfmac's brcmf_c_download_blob */
static int
blob_load(const char *file, const char *var, const char *status_var)
{
	uint64_t size = 0;
	const uint8_t *data = hakios_image_file("fw", file, &size, NULL);
	uint8_t chunk[12 + 1400];
	uint32_t done = 0, status = 0xffffffffu;
	int err = 0;

	if (data == NULL || size == 0) {
		printf("wifi: %u: no fw/%s\n", step, file);
		return -1;
	}
	while (done < size && err == 0) {
		uint32_t n = size - done > 1400 ? 1400 : (uint32_t)(size - done);
		uint16_t flag = (uint16_t)(1u << 12);   /* the downloader's version, 1 */

		if (done == 0) {
			flag |= 0x2;            /* begin */
		}
		if (done + n == size) {
			flag |= 0x4;            /* end */
		}
		memcpy(chunk, &flag, 2);
		uint16_t type = 2;      /* (the CLM's type; the transmit caps are loaded the same way) */
		uint32_t len32 = n, crc = 0;

		memcpy(chunk + 2, &type, 2);
		memcpy(chunk + 4, &len32, 4);
		memcpy(chunk + 8, &crc, 4);
		memcpy(chunk + 12, data + done, n);
		err = iovar_set(var, chunk, 12 + n);
		done += n;
	}
	(void)iovar_get(status_var, &status, sizeof(status));
	printf("wifi: %u: fw/%s: %llu bytes by \"%s\": %d, \"%s\" %u%s\n", step, file, size, var, err, status_var, status,
	    err == 0 && status == 0 ? " (loaded)" : "");
	return err != 0 ? err : (int)status;
}

/*
 * (11-12, TODO 35e, a test) wifi_msi=1: the chip's MSI enabled in its configuration space (capability 5), its
 * address a word of our memory -- an interrupt is then just a write of the data there, counted by en0's thread
 * (msi_seen), no handler needed. Android's host takes the chip's interrupts as MSIs; this one polls with MSI off
 * (INTx): does the firmware hold received frames for a host that cannot be interrupted?
 */
static volatile uint32_t *msi_word;
static unsigned msi_seen;

static void
msi_setup(void)
{
	uint32_t want = 0;
	static uint64_t pa;

	if (!PE_parse_boot_argn("wifi_msi", &want, sizeof(want)) || want == 0) {
		return;
	}
	uint32_t at = rd(cfg, 0x34) & 0xfc;
	for (unsigned hops = 0; at >= 0x40 && at < 0x100 && hops < 32; hops++) {
		uint32_t head = rd(cfg, at);

		if ((head & 0xff) == 0x05) {
			uint16_t control = (uint16_t)(head >> 16);
			bool wide = (control & 0x80) != 0;

			if (msi_word == NULL) {
				msi_word = (volatile uint32_t *)dma_piece(4096, &pa);
			}
			if (msi_word == NULL) {
				printf("wifi: 5: MSI: no memory\n");
				return;
			}
			*msi_word = 0;
			const uint32_t data = want == 2 ? 0 : 0x5a5a;   /* (2: the vector's number) */

			wr(cfg, at + 4, (uint32_t)pa);
			if (wide) {
				wr(cfg, at + 8, (uint32_t)(pa >> 32));
				wr(cfg, at + 12, data);
			} else {
				wr(cfg, at + 8, data);
			}
			if (want == 2) {
				irq_on = akita_pcie_msi(pa, en0_interrupt);
				pcie_wr(PCIE_MAILBOX_MASK, 0xffff);     /* PCIE_MB_D2H_MB_MASK */
			}
			wr(cfg, at, (head & 0xff8fffffu) | (1u << 16));        /* enable, one vector */
			wr(cfg, 0x04, rd(cfg, 0x04) | (1u << 10) | (1u << 2));  /* INTx off; bus master on */
			printf("wifi: 5: MSI enabled at 0x%02x (control 0x%04x -> 0x%04x, %s), its writes to 0x%llx\n", at, control,
			    rd(cfg, at) >> 16, wide ? "64-bit" : "32-bit", pa);
			return;
		}
		at = (head >> 8) & 0xfc;
	}
	printf("wifi: 5: MSI: no capability 5 in the chip's configuration space\n");
}

/* step 5: the rings set up, the chip told the host is ready, buffers posted for answers and events */
static bool
rings_up(uint32_t shared)
{
	uint32_t ringinfo = mem_rd(shared + SHARED_RING_INFO_ADDR), ringmem, max_sub, max_cpl, flags;
	uint64_t pa;

	mb.shared = shared;
	mb.h2d_mb = mem_rd(shared + SHARED_H2D_MB_ADDR);
	mb.d2h_mb = mem_rd(shared + SHARED_D2H_MB_ADDR);
	mb.rx_dataoffset = mem_rd(shared + SHARED_RX_DATAOFFSET);
	flags = mem_rd(shared + SHARED_FLAGS);
	ringmem = mem_rd(ringinfo + 0);
	mb.tcm_h2d_r = mem_rd(ringinfo + 8);
	mb.tcm_d2h_w = mem_rd(ringinfo + 12);
	mb.tcm_d2h_r = mem_rd(ringinfo + 16);
	max_sub = mem_rd(ringinfo + 52) >> 16;          /* (max_tx_flowrings at +52, max_submission_queues +54) */
	max_cpl = mem_rd(ringinfo + 56) & 0xffff;
	ring_counts.max_sub = max_sub;
	ring_counts.max_cpl = max_cpl;
	printf("wifi: 5: ring info 0x%08x: ring memory 0x%08x, %u flow rings, %u submission, %u completion rings, %u "
	    "virtual interfaces; TCM index arrays 0x%08x 0x%08x 0x%08x 0x%08x\n", ringinfo, ringmem, mem_rd(ringinfo + 52) & 0xffff,
	    max_sub, max_cpl, mem_rd(ringinfo + 56) >> 16, mem_rd(ringinfo + 4), mem_rd(ringinfo + 8), mem_rd(ringinfo + 12),
	    mem_rd(ringinfo + 16));
	if (max_sub < 2 || max_sub > 600 || max_cpl < 3 || max_cpl > 64 || ringmem < ram_base || ringmem >= ram_base + ram_size) {
		printf("wifi: 5: not what a ring table looks like: stopped\n");
		return false;
	}
	if (!dma_init(512 * 1024)) {
		printf("wifi: 5: no memory in one piece for the rings: stopped\n");
		return false;
	}

	/* the index arrays: H2D write, H2D read, D2H write, D2H read, 4 bytes an entry */
	mb.idx = dma_take((2 * max_sub + 2 * max_cpl) * 4, &pa);
	mb.h2d_w = 0;
	mb.h2d_r = max_sub;
	mb.d2h_w = 2 * max_sub;
	mb.d2h_r = 2 * max_sub + max_cpl;
	mem_wr(ringinfo + 20, (uint32_t)pa);
	mem_wr(ringinfo + 24, (uint32_t)(pa >> 32));
	mem_wr(ringinfo + 28, (uint32_t)(pa + max_sub * 4));
	mem_wr(ringinfo + 32, (uint32_t)((pa + max_sub * 4) >> 32));
	mem_wr(ringinfo + 36, (uint32_t)(pa + 2 * max_sub * 4));
	mem_wr(ringinfo + 40, (uint32_t)((pa + 2 * max_sub * 4) >> 32));
	mem_wr(ringinfo + 44, (uint32_t)(pa + (2 * max_sub + max_cpl) * 4));
	mem_wr(ringinfo + 48, (uint32_t)((pa + (2 * max_sub + max_cpl) * 4) >> 32));

	/* the five common rings, each described in the chip's ring memory (16 bytes a ring) */
	for (unsigned i = 0; i < RINGS; i++) {
		if (i == RING_D2H_RXCPL || i == RING_D2H_TXCPL) {
			/* (read through the cache, dropped first: six uncached reads a frame were a quarter of the kernel's time, 2026-12-22) */
			static uint8_t *cpl[2];         /* (one piece each for the run: a recovery uses it again) */
			static uint64_t cpl_pa[2];
			const unsigned which = i == RING_D2H_TXCPL;
			const uint32_t bytes = (uint32_t)ring_items[i] * ring_item_size[i];

			if (cpl[which] == NULL) {
				cpl[which] = (uint8_t *)dma_piece_cached(bytes, &cpl_pa[which]);
			}
			if (cpl[which] != NULL) {
				bzero(cpl[which], bytes);
				dma_drop((vm_offset_t)cpl[which], bytes);
			}
			mb.ring[i] = cpl[which];
			mb.ring_pa[i] = cpl_pa[which];
		} else {
			mb.ring[i] = dma_take((uint32_t)ring_items[i] * ring_item_size[i], &mb.ring_pa[i]);
		}
		if (mb.ring[i] == NULL) {
			printf("wifi: 5: no room for ring %u: stopped\n", i);
			return false;
		}
		uint32_t d = ringmem + 16 * i;

		mem_wr(d + 4, (uint32_t)ring_items[i] | (uint32_t)ring_item_size[i] << 16);
		mem_wr(d + 8, (uint32_t)mb.ring_pa[i]);
		mem_wr(d + 12, (uint32_t)(mb.ring_pa[i] >> 32));
		mb.w[i] = mb.r[i] = 0;
	}

	/* brcmfmac's scratch and ring-update buffers */
	{
		void *scratch = dma_take(8, &pa);

		(void)scratch;
		mem_wr(shared + SHARED_DMA_SCRATCH_ADDR, (uint32_t)pa);
		mem_wr(shared + SHARED_DMA_SCRATCH_ADDR + 4, (uint32_t)(pa >> 32));
		mem_wr(shared + SHARED_DMA_SCRATCH_LEN, 8);
		/*
		 * NOT brcmfmac's ring-update buffer (11-11 night, TODO 35f): in this firmware's pcie_shared (protocol 7, bcmdhd's
		 * bcmpcie.h) offsets 64-75 are host_scb_addr (8 bytes) and host_scb_size -- memory the host lends the firmware
		 * for its station control blocks (HOSTCAP_HSCB) -- and brcmfmac's "ring update" length and address written there
		 * read as an SCB area at (address << 32 | 1024) of 8 bytes. Zero, as a host without HSCB leaves them.
		 * wifi_ringupd=1: as before.
		 */
		uint32_t ringupd_old = 0;

		PE_parse_boot_argn("wifi_ringupd", &ringupd_old, sizeof(ringupd_old));
		if (ringupd_old) {
			void *ringupd = dma_take(1024, &pa);

			(void)ringupd;
			mem_wr(shared + SHARED_DMA_RINGUPD_ADDR, (uint32_t)pa);
			mem_wr(shared + SHARED_DMA_RINGUPD_ADDR + 4, (uint32_t)(pa >> 32));
			mem_wr(shared + SHARED_DMA_RINGUPD_LEN, 1024);
		} else {
			mem_wr(shared + SHARED_HOST_SCB_ADDR, 0);
			mem_wr(shared + SHARED_HOST_SCB_ADDR + 4, 0);
			mem_wr(shared + SHARED_HOST_SCB_SIZE, 0);
		}
		/*
		 * The host's capabilities (11-11 night, TODO 35f): this driver wrote none -- every capability off, the IPC version
		 * 0. Android's dhd_set_host_cap() (dhd_msgbuf.c) writes, for this firmware (flags 0x70050107: protocol 7, host
		 * ready, in-band and no-OOB deep sleep offered): the version (7), HOSTRDY (it rings doorbell 1 after the rings,
		 * as this driver does), extended trap data (into a host buffer whose address it gives), UR_FW_NO_TRAP, and for
		 * deep sleep either in-band device wake (Pixel's build) or, without that, DS_NO_OOB_DW: "Disable DS altogether"
		 * -- (this driver has no device wake; it acks the firmware's deep-sleep requests).
		 * TRIED (11-11 night, hc-*, rejoin-ds0): that whole set halted the chip at once (the PCIe link gone after host
		 * ready); the version alone (7) -- the firmware never read the control ring: protocol 7 wants more of the host
		 * than these bits; DS_NO_OOB_DW alone (0x1000) -- joins as before, and the trap after a failed handshake is the
		 * same.
		 * WHAT IS WRITTEN WITH wifi_edl=1 (11-11 late, THE FIX OF THE TRAP; not the default since 11-12: wifi_edl()): HOSTCAP_EDL_RING alone -- the firmware's event logs and
		 * statistics then go into the EDL ring step 6 makes (info_rings_up), as on Android (its Kbuild: EWP_EDL,
		 * EWP_ECNTRS_LOGGING); without it the firmware kept them for a host ring that never came and ran out of memory
		 * and packet ids ~130 s after its start, every time. It honours the bit with the version 0.
		 * wifi_hostcap=N: N written instead (with EXTENDED_TRAP_DATA, a buffer for it given too); 1: nothing.
		 */
		uint32_t hostcap = wifi_edl() ? HOSTCAP_EDL_RING : 1;  /* (1: none written -- the old mode, 11-12: see wifi_edl) */
		(void)(HOSTCAP_DS_NO_OOB_DW | HOSTCAP_UR_FW_NO_TRAP | HOSTCAP_H2D_ENABLE_HOSTRDY);

		PE_parse_boot_argn("wifi_hostcap", &hostcap, sizeof(hostcap));
		if (hostcap != 1) {
			if (hostcap & HOSTCAP_EXTENDED_TRAP_DATA) {
				trap_data = dma_take(EXT_TRAP_DATA_MAXLEN, &pa);
				if (trap_data != NULL) {
					bzero(trap_data, EXT_TRAP_DATA_MAXLEN);
					mem_wr(shared + SHARED_HOST_TRAP_ADDR, (uint32_t)pa);
					mem_wr(shared + SHARED_HOST_TRAP_ADDR + 4, (uint32_t)(pa >> 32));
				} else {
					hostcap &= ~HOSTCAP_EXTENDED_TRAP_DATA;
				}
			}
			mem_wr(shared + SHARED_HOST_CAP, hostcap);
		}
		printf("wifi: 5: pcie_shared flags2 0x%08x, host_cap 0x%08x (%s), the firmware's host SCB size %u (%s)\n",
		    mem_rd(shared + SHARED_FLAGS2), mem_rd(shared + SHARED_HOST_CAP), hostcap == 1 ? "none written" :
		    "wifi_hostcap's", mem_rd(shared + SHARED_HOST_SCB_SIZE),
		    ringupd_old ? "brcmfmac's ring-update buffer written over it" : "zeroed");
	}
	mb.ioctl_req = dma_take(IOCTL_MAX + 2, &mb.ioctl_req_pa);
	PE_parse_boot_argn("wifi_evbufs", &event_bufs, sizeof(event_bufs));
	if (event_bufs < 1 || event_bufs > EVENT_BUFS_MAX) {
		event_bufs = EVENT_BUFS_MAX;
	}
	for (unsigned i = 0; i < CTRL_BUFS + event_bufs; i++) {
		mb.ctrl_buf[i] = dma_take(CTRL_BUF_SIZE, &mb.ctrl_buf_pa[i]);
		if (mb.ctrl_buf[i] == NULL) {
			printf("wifi: 5: no room for the control buffers: stopped\n");
			return false;
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	printf("wifi: 5: rings in host memory at 0x%llx (%u KB used): index arrays %u+%u+%u+%u, control %u x %u, rx post %u "
	    "x %u, completions %u x %u / %u x %u / %u x %u\n", dma.pa, dma.used >> 10, max_sub, max_sub, max_cpl, max_cpl,
	    ring_items[0], ring_item_size[0], ring_items[1], ring_item_size[1], ring_items[2], ring_item_size[2], ring_items[3],
	    ring_item_size[3], ring_items[4], ring_item_size[4]);

	pcie_wr(PCIE_MAILBOX_INT, pcie_rd(PCIE_MAILBOX_INT));
	{
		/*
		 * (11-12, TODO 35e, a test) wifi_intmask=N: the PCIe core's MailboxIntMask set to N -- bcmdhd's def_intmask for a
		 * core of revision 64 or later is PCIE_MB_D2H_MB_MASK, 0xffff (the D2H doorbells; bit 0, D2H doorbell 0, is the
		 * status the firmware sets after it puts work on the completion rings). This driver polls and has no
		 * interrupt handler: left 0 the host looks like one with its interrupts off -- a host asleep?
		 */
		uint32_t intmask = ~0u;

		if (PE_parse_boot_argn("wifi_intmask", &intmask, sizeof(intmask)) && intmask != ~0u) {
			pcie_wr(PCIE_MAILBOX_MASK, intmask);
			printf("wifi: 5: interrupt mask 0x%08x set (reads 0x%08x)\n", intmask, pcie_rd(PCIE_MAILBOX_MASK));
		} else {
			printf("wifi: 5: interrupt mask as found: 0x%08x\n", pcie_rd(PCIE_MAILBOX_MASK));
		}
	}
	msi_setup();
	if (flags & SHARED_FLAG_HOSTRDY) {
		pcie_wr(PCIE_H2D_MAILBOX_1, 1);
		printf("wifi: 5: host ready (doorbell 1)\n");
	}
	for (uint32_t id = 1; id <= CTRL_BUFS + event_bufs; id++) {
		ctrl_buf_post(id);
	}
	if (!rx_setup()) {
		printf("wifi: 5: no memory in one piece for the rx buffers (%u KB): frames cannot be received\n",
		    RX_BUFS * RX_BUF_SIZE / 1024);
	}
	sleep_ms(50);
	(void)d2h_ctrl_poll();
	printf("wifi: 5: %u ioctl and %u event buffers posted; the chip has read the control ring to %u (of %u written); "
	    "%u rx buffers of %u bytes posted at 0x%llx, the rx post ring read to %u (of %u); mailbox interrupts 0x%08x\n",
	    CTRL_BUFS, event_bufs, mb.idx[mb.h2d_r + RING_H2D_CTRL], mb.w[RING_H2D_CTRL], mb.rx_posted, RX_BUF_SIZE,
	    mb.rx_buf_pa, h2d_read_index(RING_H2D_RXPOST), mb.w[RING_H2D_RXPOST], pcie_rd(PCIE_MAILBOX_INT));
	return true;
}

static int
cmd_int(uint32_t cmd, uint32_t value)
{
	return bcm_ioctl(cmd, &value, 4, NULL, 4);
}

static int
iovar_int(const char *name, uint32_t value)
{
	return iovar_set(name, &value, 4);
}

static const char *
band_of(uint16_t chanspec)
{
	switch (chanspec & 0xc000) {
	case 0x0000: return "2.4";
	case 0x4000: return "6";
	case 0x8000: return "4.9";
	default: return "5";
	}
}

struct hakios_sta_scan;
static int escan_run(const struct hakios_sta_scan *what);
static unsigned scan_major;

/* step 7: the events this driver wants, the radio up, an escan of every channel, what it heard */
static void
scan_all(void)
{
	uint8_t mask[16];
	uint32_t scan_ver = 0;
	int err;
	static const uint8_t wanted[] = { EV_SET_SSID, EV_AUTH, EV_DEAUTH, EV_DEAUTH_IND, EV_ASSOC, EV_DISASSOC_IND, EV_LINK,
		                          EV_PSK_SUP, EV_COUNTRY_CODE_CHANGED, EV_IF, EV_ESCAN_RESULT, EV_ROAM, EV_BSSID,
		                          EV_AUTH_START };

	bzero(mask, sizeof(mask));
	err = iovar_get("event_msgs", mask, sizeof(mask));
	for (unsigned i = 0; i < sizeof(wanted); i++) {
		if (wanted[i] / 8 < sizeof(mask)) {
			mask[wanted[i] / 8] |= (uint8_t)(1u << (wanted[i] % 8));
		}
	}
	err = err == 0 ? iovar_set("event_msgs", mask, sizeof(mask)) : err;
	printf("wifi: 7: \"event_msgs\": %d\n", err);
	if (err != 0) {
		/*
		 * The 4398's firmware has only "event_msgs_ext" (Google's dhd_linux.c; wlioctl.h's eventmsgs_ext_t): version 1,
		 * a command (3: set the mask), the mask's length (WL_EVENTING_MASK_EXT_LEN: 211 events, 27 bytes), a get's
		 * size, the mask
		 */
		uint8_t ext[4 + 27];

		bzero(ext, sizeof(ext));
		ext[0] = 1;
		ext[1] = 3;
		ext[2] = 27;
		for (unsigned i = 0; i < sizeof(wanted); i++) {
			ext[4 + wanted[i] / 8] |= (uint8_t)(1u << (wanted[i] % 8));
		}
		printf("wifi: 7: \"event_msgs_ext\" (the mask set): %d\n", iovar_set("event_msgs_ext", ext, sizeof(ext)));
	}
	{
		/*
		 * The address: the one iBoot reports, the loader's /chosen mac-address-wifi0 (what MobileGestalt builds the
		 * phone's identity from), set before the radio comes up -- en0's on an iPhone is that one. Else the chip makes
		 * up a new one at every start, and configd's interfaces (NetworkInterfaces.plist, by address) see a new radio
		 * each time. (The loader's is a fixed local one today; the phone's own is wlan_mac1 of ABL's device tree.)
		 */
		DTEntry chosen;
		void const *mac = NULL;
		unsigned int size = 0;

		uint32_t own = 1;               /* (wifi_mac=0, a test of TODO 35e: the chip's own address, en0 made at step 8) */

		PE_parse_boot_argn("wifi_mac", &own, sizeof(own));
		if (own != 0 && SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess &&
		    SecureDTGetProperty(chosen, "mac-address-wifi0", &mac, &size) == kSuccess && size == 6) {
			const uint8_t *m = mac;

			printf("wifi: 7: \"cur_etheraddr\" set to the device tree's mac-address-wifi0 (%02x:xx:xx:xx:xx:%02x): %d\n",
			    m[0], m[5], iovar_set("cur_etheraddr", m, 6));
		} else {
			printf("wifi: 7: no mac-address-wifi0 in the device tree's /chosen: the chip's own address\n");
		}
	}
	{
		/*
		 * (11-12, TODO 35e, a test) wifi_ampdurx=N: "ampdu_rx" N before the radio is up (0: no block-ack sessions taken
		 * from the access point). With the EDL ring the firmware took in and decrypted ~1 frame a second after the join
		 * (its counters) and handed the host none for minutes -- then, once, hundreds at a time: frames held somewhere,
		 * released together; a reorder queue waiting on a hole is one such place.
		 */
		uint32_t ampdurx = ~0u;

		if (PE_parse_boot_argn("wifi_ampdurx", &ampdurx, sizeof(ampdurx)) && ampdurx <= 1) {
			printf("wifi: 7: \"ampdu_rx\" %u: %d\n", ampdurx, iovar_int("ampdu_rx", ampdurx));
		}
	}
	{
		/*
		 * "bus:host_access" 1 right before WLC_UP, as Android does (its Kbuild has WLAN_ACCEL_BOOT: dhd_cfg80211.c's
		 * wl_dongle_up; 0 again after WLC_DOWN): the host's memory there for the firmware to use. (11-12, TODO 35e: being
		 * tested.) wifi_hostaccess=0: not said.
		 */
		uint32_t ha = 1;

		PE_parse_boot_argn("wifi_hostaccess", &ha, sizeof(ha));
		if (ha != 0) {
			printf("wifi: 7: \"bus:host_access\" 1: %d\n", iovar_int("bus:host_access", 1));
		}
	}
	{
		/*
		 * (11-12 evening, TODO 35e: a test) THE FIRMWARE'S OWN OFFLOADS, never set by this driver -- its defaults held.
		 * Its wl_sendup (read in fw_bcmdhd.bin) hands a received frame first to its ARP agent (wl_arp_recv_proc: an ARP
		 * frame it "handles" is freed, never sent up), its neighbour-discovery agent (wl_nd_recv_proc), its hardware
		 * filter and its packet filter (wlc_pkt_filter_recv_proc: 0 = dropped) -- all after decryption, which is where
		 * the frames of the EDL mode vanish (the ARP answer of the router first of all). Android's dhd sets these
		 * itself after the firmware starts (arpoe / arp_ol with the host's address in arp_hostip, ndoe, pkt_filter_mode
		 * and its filters); a host that sets nothing leaves whatever the firmware build has. wifi_offloads=0: what is
		 * found is said and then all of it turned off (the host answers ARP itself); 1 (default): only said.
		 */
		uint32_t off = 1, v;
		static const char *const names[] = { "arpoe", "arp_ol", "ndoe", "pkt_filter_mode", "allmulti", "hwfilter" };

		PE_parse_boot_argn("wifi_offloads", &off, sizeof(off));
		for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
			int err;

			v = 0xdeadbeef;
			err = iovar_get(names[i], &v, sizeof(v));
			printf("wifi: 7: the firmware's \"%s\" as found: %d, 0x%x\n", names[i], err, v);
		}
		if (off == 0) {
			printf("wifi: 7: offloads off: \"arpoe\" 0: %d, \"arp_ol\" 0: %d, \"ndoe\" 0: %d\n", iovar_int("arpoe", 0),
			    iovar_int("arp_ol", 0), iovar_int("ndoe", 0));
		}
	}
	{
		/*
		 * Boot-arg wifi_noagg=1 (the 4398, 2026-11-23, a test): the firmware's aggregation off before the radio comes up
		 * -- its halt after a join was a PSM watchdog in its aggregation queue manager (AQM), PHYTX errors on frames of
		 * 1900-2200 bytes, which only A-MSDU or A-MPDU make of en0's 1514 at most
		 *
		 * (11-24) Narrower, for speed: frames that big are A-MSDUs (several packets in one frame); an A-MPDU only sends
		 * normal-sized frames back to back. And the region files Android picks by SKU are the very ones loaded here
		 * (G9BQD = "NA": cal, CLM the same bytes), so the files are not why. Values:
		 *   1  all aggregation off (A-MSDU and A-MPDU)
		 *   2  A-MSDU off only: A-MPDU both ways
		 *   3  A-MSDU off and A-MPDU only received ("ampdu_tx" 0; if the firmware refuses that, "ampdu" 0 as for 1)
		 */
		uint32_t noagg = 0;

		if (PE_parse_boot_argn("wifi_noagg", &noagg, sizeof(noagg)) && noagg != 0) {
			int r_msdu = iovar_int("amsdu", 0);

			if (noagg == 2) {
				printf("wifi: 7: wifi_noagg=2: \"amsdu\" 0: %d; A-MPDU on\n", r_msdu);
			} else if (noagg == 3) {
				int r_tx = iovar_int("ampdu_tx", 0);
				int r_rx = iovar_int("ampdu_rx", 1);

				printf("wifi: 7: wifi_noagg=3: \"amsdu\" 0: %d; \"ampdu_tx\" 0: %d; \"ampdu_rx\" 1: %d\n", r_msdu, r_tx, r_rx);
				if (r_tx != 0) {
					printf("wifi: 7: wifi_noagg=3: no \"ampdu_tx\", so \"ampdu\" 0: %d\n", iovar_int("ampdu", 0));
				}
			} else {
				printf("wifi: 7: wifi_noagg: \"amsdu\" 0: %d; \"ampdu\" 0: %d\n", r_msdu, iovar_int("ampdu", 0));
			}
		}
	}
	/* "mpc" 1: the firmware powers the radio down while it has nothing to do (no association, no scan), as Android's
	 * dhd leaves it (it clears it only around deep sleep). With 0 the WLAN-BT supply drew ~390 mW, idle and alone
	 * (the PMIC's meter, 2026-12-17). Boot-arg wifi_mpc=0: the old 0. */
	uint32_t mpc = 1;
	(void)PE_parse_boot_argn("wifi_mpc", &mpc, sizeof(mpc));
	printf("wifi: 7: \"mpc\" %u: %d; infrastructure: %d; up: %d\n", mpc, iovar_int("mpc", mpc ? 1 : 0), cmd_int(20, 1), cmd_int(2, 1));
	uint32_t roamoff = 0;
	{
		/* (11-11, a test of TODO 35f) wifi_roamoff=1: the firmware's own roaming off -- after a failed handshake it may
		 * try other access points or re-associate by itself, and its packet pool ran dry ~40 ms after such a failure */
		if (PE_parse_boot_argn("wifi_roamoff", &roamoff, sizeof(roamoff)) && roamoff) {
			printf("wifi: 7: \"roam_off\" 1: %d\n", iovar_int("roam_off", 1));
		}
	}
	{
		/*
		 * When to look for a better access point of the network joined, and what is better. As Android's driver: below
		 * -75 dBm look, every 10 s, take one 10 dB better; 5 GHz counted 8 dB up in choosing (brcmfmac's join_pref).
		 * What the firmware had is said first. wifi_roam=0: left as it was.
		 */
		uint32_t on = 1, v = ~0u;
		int32_t trigger[2] = { 0, 3 }, delta[2] = { 0, 3 };      /* (3: every band) */
		static const uint8_t prefer[8] = { 4, 2, 8, 1, 1, 2, 0, 0 };    /* RSSI_DELTA +8 on 5 GHz; then RSSI */
		int got = iovar_get("roam_off", &v, sizeof(v));
		int e1 = bcm_ioctl(54, trigger, sizeof(trigger), trigger, sizeof(trigger));
		int e2 = bcm_ioctl(56, delta, sizeof(delta), delta, sizeof(delta));

		printf("wifi: 7: roaming as found: \"roam_off\" %u (%d), trigger %d dBm (%d), delta %d dB (%d)\n", v, got, trigger[0], e1,
		    delta[0], e2);
		PE_parse_boot_argn("wifi_roam", &on, sizeof(on));
		if (on != 0 && !roamoff) {
			int32_t period[2] = { 10, 3 };

			trigger[0] = -75;
			delta[0] = 10;
			trigger[1] = delta[1] = 3;
			printf("wifi: 7: roaming: on %d, trigger -75: %d, delta 10: %d, every 10 s: %d, \"join_pref\": %d\n",
			    iovar_int("roam_off", 0), bcm_ioctl(55, trigger, sizeof(trigger), NULL, sizeof(trigger)),
			    bcm_ioctl(57, delta, sizeof(delta), NULL, sizeof(delta)),
			    bcm_ioctl(59, period, sizeof(period), NULL, sizeof(period)), iovar_set("join_pref", prefer, sizeof(prefer)));
		}
	}
	{
		/*
		 * The radio's power saving (WLC_GET_PM 85 / WLC_SET_PM 86: 0 off, 1 PM_MAX -- awake for the DTIM beacons only, 2
		 * PM_FAST -- awake while traffic flows; Android's dhd sets 2). Not set by this driver until 11-12: the firmware's
		 * own default. (11-12, TODO 35e: after the join one frame comes in, then none for minutes while ~150 go out --
		 * the chip's own rx completion index does not move: the firmware takes nothing in.) wifi_pm=N: N set, a test.
		 */
		uint32_t pm = ~0u, now = ~0u;
		int got = bcm_ioctl(85, &now, sizeof(now), &now, sizeof(now));

		if (PE_parse_boot_argn("wifi_pm", &pm, sizeof(pm)) && pm <= 2) {
			printf("wifi: 7: power saving (PM) %u as found (%d); %u set: %d\n", now, got, pm, cmd_int(86, pm));
		} else {
			printf("wifi: 7: power saving (PM) %u as found (%d), left so\n", now, got);
		}
	}
	{
		uint8_t sv[8];

		bzero(sv, sizeof(sv));
		err = iovar_get("scan_ver", sv, sizeof(sv));
		scan_ver = get16(sv, 4);
		if (err == 0 && scan_ver >= 2 && scan_ver <= 4) {
			scan_major = scan_ver;
		}
		printf("wifi: 7: \"scan_ver\": %d: structure version %u, %u bytes, the scan parameters' major version %u: "
		    "version %u used\n", err, get16(sv, 0), get16(sv, 2), scan_ver, scan_major);
	}

	/* the escan (escan_run: the parameters of the version "scan_ver" gave), every channel, its results awaited */
	uint64_t t0 = mach_absolute_time();

	err = escan_run(NULL);
	printf("wifi: 7: \"escan\" (version %u): %d\n", scan_major, err);
	if (err == EIO && !escan_done) {
		return;
	}
	printf("wifi: 7: the scan %s after %llu ms (status %d): %u access points\n", escan_done ? "ended" : "did NOT end",
	    micros_since(t0) / 1000, escan_status, heard_count);
	for (unsigned i = 0; i < heard_count; i++) {
		struct heard *h = &heard[i];
		char name[33];

		for (unsigned j = 0; j < h->ssid_len; j++) {
			name[j] = (h->ssid[j] >= 0x20 && h->ssid[j] < 0x7f) ? (char)h->ssid[j] : '?';
		}
		name[h->ssid_len] = 0;
		printf("wifi: 7: %4d dBm  %3s GHz channel %3u  %s  xx:xx:xx:xx:%02x:%02x  \"%s\"\n", h->rssi,
		    band_of(h->chanspec), h->chanspec & 0xff, (h->capability & 0x10) ? "protected" : "open     ", h->bssid[4],
		    h->bssid[5], h->ssid_len ? name : "(hidden)");
	}
}

/*
 * The network to join: fw/network of the small image (fw-wifi/network of the build, the tester's, never in a
 * repository): its name on the first line, its passphrase on the second (as upstream's hakios_wifi_network). Only
 * their lengths go into the log.
 */
static bool
network_file(uint8_t *name, unsigned *name_length, uint8_t *passphrase, unsigned *passphrase_length)
{
	uint64_t size = 0;
	const uint8_t *file = hakios_image_file("fw", "network", &size, NULL), *end, *line;
	unsigned lengths[2] = { 0, 0 }, sizes[2] = { *name_length, *passphrase_length };
	uint8_t *where[2] = { name, passphrase };

	if (file == NULL) {
		printf("wifi: %u: no fw/network in the small image (fw-wifi/network: a name, a passphrase): nothing to join\n",
		    step);
		return false;
	}
	end = file + size;
	line = file;
	for (unsigned n = 0; n < 2 && line < end; n++) {
		const uint8_t *stop = line;

		while (stop < end && *stop != '\n') {
			stop++;
		}
		lengths[n] = (unsigned)(stop - line) - (stop > line && stop[-1] == '\r' ? 1 : 0);
		if (lengths[n] > sizes[n]) {
			lengths[n] = 0;
		} else {
			memcpy(where[n], line, lengths[n]);
		}
		line = stop + 1;
	}
	printf("wifi: %u: fw/network: a name of %u bytes and a passphrase of %u bytes%s\n", step, lengths[0], lengths[1],
	    lengths[0] == 0 || lengths[1] < 8 || lengths[1] > 63 ? ": NOT A NAME OF 1 TO 32 BYTES AND A PASSPHRASE OF 8 TO 63" :
	    "");
	if (lengths[0] == 0 || lengths[1] < 8 || lengths[1] > 63) {
		return false;
	}
	*name_length = lengths[0];
	*passphrase_length = lengths[1];
	return true;
}

/*
 * ---- step 8: en0 on the chip ----
 *
 * The interface (drivers/net/hakios.net.c, sys/hakios.net.h: Ethernet to the stack, "Wi-Fi" by its subfamily) on top of
 * this driver's rings: received frames (rx_frame, interface 0) handed to hakios_net_input; frames to send copied into
 * buffers of our own and posted on ONE flow ring (a station sends everything to its access point: brcmfmac's STA flow
 * hash, one ring per priority -- one for all here), created with the first frame's destination as brcmfmac does;
 * TX_STATUS gives the buffer back. Link up for the stack once associated AND keyed (configd starts DHCP then). The
 * stack's sender and the interface's thread (its poll: the completion rings) take wl_lock; the one-shot steps before
 * are done by then. The address: the chip's own for now (it changes each start: the phone's is wlan_mac1 of the device
 * tree, to set with "cur_etheraddr" before the radio comes up -- a phone identifier, never in git).
 */
#define FLOW_ITEMS              512             /* brcmfmac's BRCMF_H2D_TXFLOWRING_MAX_ITEM and ITEMSIZE */
#define FLOW_ITEM_SIZE          48
#define FLOW_H2D_INDEX          2               /* the first flow ring: H2D ring 2 (after control and rx post) */
#define TX_BUFS                 256             /* (128 until 2026-11-24: 3768 refused with all full, run 20) */
#define TX_BUF_SIZE             2048
#define TX_ID_BASE              0x1000

static struct {
	uint8_t *ring, *buf;
	uint64_t ring_pa, buf_pa;
	uint16_t w;
	uint16_t r;                     /* the chip's read index as last looked at */
	int state;                      /* 0 none, 1 asked, 2 ready, 3 being deleted, -1 refused */
	uint32_t busy[TX_BUFS / 32];
	unsigned sent, done, dropped, outstanding;
	uint8_t address[6];
} tx;
static void tx_queue_forget(void);
static bool en0_link_said;

static void flow_create(const uint8_t *da);
static void flow_delete(void);

static void
en0_link_update(void)
{
	static const uint8_t everyone[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	bool up = link_up && keyed;

	/* the network left or lost: its flow ring deleted, as brcmfmac deletes a peer's (a new one at the next join);
	 * boot-arg wifi_flow_keep=1: kept for the next network (a test) */
	static int flow_keep = -1;

	if (flow_keep < 0) {
		uint32_t keep = 0;

		PE_parse_boot_argn("wifi_flow_keep", &keep, sizeof(keep));
		flow_keep = keep != 0;
	}
	if (!up && en0_live && tx.state == 2 && !flow_keep) {
		flow_delete();
	}
	/*
	 * The flow ring made as soon as frames can pass, not by the first frame (which was dropped while it was being
	 * made, and the ones right after it: sta5, the first DHCP request lost -- the service published 21 s after the
	 * address). A station's frames all go to its access point: any destination will do (brcmfmac: the first frame's).
	 */
	if (up && en0_live && tx.state == 0) {
		flow_create(everyone);
	}
	if (en0_attached && en0_live && up != en0_link_said) {
		en0_link_said = up;
		hakios_net_link_state(up);
		printf("wifi: en0: link %s\n", up ? "UP (associated, keys set): frames pass" : "down");
	}
}

static void
flow_created(int16_t status, uint16_t ring)
{
	tx.state = status == 0 ? 2 : -1;
	printf("wifi: en0: flow ring %u %s (status %d)\n", ring, status == 0 ? "created" : "REFUSED", status);
}

/* FLOW_RING_DELETE (brcmfmac's msgbuf_tx_flowring_delete_req: the ring's id at +8, a reason at +10) */
static void
flow_delete(void)
{
	uint8_t *item = h2d_reserve(RING_H2D_CTRL);

	if (item == NULL) {
		return;
	}
	item[0] = MSG_FLOW_RING_DELETE;
	item[1] = 0;
	put16(item, 8, FLOW_H2D_INDEX);
	tx.state = 3;
	h2d_commit(RING_H2D_CTRL, 1);
	printf("wifi: en0: flow ring %u to be deleted (the link is down)\n", FLOW_H2D_INDEX);
}

/* the ring gone: our side of it emptied (frames never sent are given back), ready for a new one at the next join */
static void
flow_deleted(int16_t status, uint16_t ring)
{
	tx.w = tx.r = 0;
	mb.idx[mb.h2d_w + FLOW_H2D_INDEX] = 0;
	bzero(tx.busy, sizeof(tx.busy));
	tx_queue_forget();
	tx.outstanding = 0;
	tx.state = 0;
	printf("wifi: en0: flow ring %u deleted (status %d)\n", ring, status);
	en0_link_update();                      /* (up again meanwhile: a new ring at once) */
}

/*
 * The flow ring's room for one more: false when full. The chip's read index (the array it DMAs, else its own) is uncached:
 * read again only when the write index has come to where it was last seen.
 */
static bool
flow_room(void)
{
	const uint16_t next = (uint16_t)((tx.w + 1) % FLOW_ITEMS);

	if (next != tx.r) {
		return true;
	}
	tx.r = (uint16_t)(mb.idx[mb.h2d_r + FLOW_H2D_INDEX] % FLOW_ITEMS);
	if (next == tx.r && mb.tcm_h2d_r != 0) {
		tx.r = (uint16_t)(mem_rd(mb.tcm_h2d_r + 4 * FLOW_H2D_INDEX) % FLOW_ITEMS);
	}
	return next != tx.r;
}

static void
flow_create(const uint8_t *da)
{
	uint8_t *item = h2d_reserve(RING_H2D_CTRL);

	if (item == NULL) {
		return;
	}
	item[0] = MSG_FLOW_RING_CREATE;
	item[1] = 0;                                    /* interface 0 */
	memcpy(item + 8, da, 6);
	memcpy(item + 14, tx.address, 6);
	item[20] = 0;                                   /* tid: best effort */
	put16(item, 22, FLOW_H2D_INDEX);
	put16(item, 28, FLOW_ITEMS);
	put16(item, 30, FLOW_ITEM_SIZE);
	put32(item, 32, (uint32_t)tx.ring_pa);
	put32(item, 36, (uint32_t)(tx.ring_pa >> 32));
	tx.state = 1;
	h2d_commit(RING_H2D_CTRL, 1);
	printf("wifi: en0: flow ring %u asked for (%u x %u bytes at 0x%llx)\n", FLOW_H2D_INDEX, FLOW_ITEMS, FLOW_ITEM_SIZE,
	    tx.ring_pa);
}

static uint32_t tx_len_max, tx_type_count[8];
static uint16_t tx_types[8];

static void
tx_stats_say(const char *when)
{
	printf("wifi: en0, %s: %u frames sent, the longest %u bytes; by ethertype: %04x %u, %04x %u, %04x %u, %04x %u, %04x %u, "
	    "%04x %u\n", when, tx.sent, tx_len_max, tx_types[0], tx_type_count[0], tx_types[1], tx_type_count[1], tx_types[2],
	    tx_type_count[2], tx_types[3], tx_type_count[3], tx_types[4], tx_type_count[4], tx_types[5], tx_type_count[5]);
}

/*
 * At most wifi_txmax= frames in flight (128 on the 4398): more brings no speed (591 Mbit/s against 594 without a limit)
 * and only waits in the chip when the signal is weak. It was 16 until 2026-12-22, for the trap tx_llc explains. A frame
 * past the limit waits in its own send buffer (TX_BUFS of them) and is posted as the chip gives buffers back (tx_drain,
 * from d2h_tx_poll); only with every buffer full is one refused.
 */
static uint16_t txq_b[TX_BUFS];
static uint16_t txq_len[TX_BUFS];
static unsigned txq_head, txq_count, txq_most;

static uint32_t txmax = ~0u;             /* (live: kern.hakios.wl_txmax) */

static uint64_t tx_posted_at[TX_BUFS];

static unsigned
tx_cap(void)
{

	if (txmax == ~0u) {
		txmax = chip_4398 ? 128 : 0;
		PE_parse_boot_argn("wifi_txmax", &txmax, sizeof(txmax));
	}
	return txmax;
}

/*
 * Who writes the LLC/SNAP header (kern.hakios.wl_llc, boot-arg wifi_llc=). The 4398's firmware reserves descriptor memory
 * for a batch at 84 bytes a frame (txq_hw_fill, 0x3bd42c), but a frame whose LLC header it adds itself takes 86, 88 with
 * the padding: 10 to a block of 960 where it counted on 11, and a batch of 11, 21, 22 or 31-34 frames ... runs out and
 * traps (pc 0x3bd468; until 2026-12-22 held off with 16 frames in flight, a fifth of the speed). Google's driver writes
 * the header in the host (HOST_SFH_LLC, the firmware's capability "host_sfhllc").
 *   0: the firmware adds it
 *   1: as Google: the data starts at an 802.3 header with the LLC behind it, flag 0x10, the descriptor has the Ethernet one
 *   2: a plain 802.3 frame: the length in the descriptor's header, the LLC first in the data
 * A frame lies TX_HEADROOM into its buffer, so that its type is where the SNAP header's belongs.
 */
#define TX_HEADROOM             8
static uint32_t tx_llc = ~0u;

#define TX_POST_BATCH           16
static unsigned tx_unrung;                      /* frames on the flow ring the chip has not been told of */

static void
tx_ring(void)
{
	if (tx_unrung != 0) {
		tx_unrung = 0;
		/* (the frames, written back to memory, and their items: there before the chip is told, once for all of them) */
		__asm__ volatile ("dsb sy" ::: "memory");
		mb.idx[mb.h2d_w + FLOW_H2D_INDEX] = tx.w;
		__asm__ volatile ("dsb sy" ::: "memory");
		pcie_wr(PCIE_H2D_MAILBOX_0, 1);
	}
}

/*
 * Buffer B, LENGTH bytes in it, onto the flow ring; with the lock held. False: the ring is full. The buffer is cached and
 * written back here; the item is made here and copied in whole words: the ring is uncached, and every access to it is a trip
 * to memory (with the header read back from an uncached buffer and two barriers a frame, this was a fifth of the kernel's time
 * in an upload, 2026-12-22).
 */
static bool
tx_post_buf(unsigned b, unsigned length)
{
	uint8_t *buf = tx.buf + (uint32_t)b * TX_BUF_SIZE;
	uint64_t words[FLOW_ITEM_SIZE / 8] = { 0 };
	uint8_t *item = (uint8_t *)words;

	if (!flow_room()) {
		return false;
	}
	if (tx_llc == ~0u) {
		tx_llc = chip_4398 ? 1 : 0;
		PE_parse_boot_argn("wifi_llc", &tx_llc, sizeof(tx_llc));
	}
	uint8_t head[14];
	uint32_t from = TX_HEADROOM + 14;
	const uint32_t llc = tx_llc, inner = length - 14 + 8;   /* (the LLC header and what follows it) */

	memcpy(head, buf + TX_HEADROOM, 14);
	item[0] = MSG_TX_POST;
	item[1] = 0;
	put32(item, 4, TX_ID_BASE + b);
	item[22] = 0x01;                                /* an 802.3 frame, priority 0 */
	item[23] = 1;                                   /* one segment */
	if (llc != 0 && (head[12] << 8 | head[13]) >= 0x600) {
		const uint16_t type = (uint16_t)(head[12] << 8 | head[13]);

		memcpy(buf, head, 12);
		buf[12] = (uint8_t)(inner >> 8);
		buf[13] = (uint8_t)inner;
		buf[14] = buf[15] = 0xaa;
		buf[16] = 0x03;
		buf[17] = buf[18] = 0;
		buf[19] = type == 0x80f3 || type == 0x8137 ? 0xf8 : 0;  /* (802.1H: AARP and IPX) */
		if (llc == 1) {
			item[22] |= 0x10;                       /* BCMPCIE_TXPOST_FLAGS_HOST_SFH_LLC */
			from = 0;
		} else {
			memcpy(head + 12, buf + 12, 2);
			from = 14;
		}
	}
	memcpy(item + 8, head, 14);
	put32(item, 32, (uint32_t)(tx.buf_pa + (uint64_t)b * TX_BUF_SIZE + from));
	put32(item, 36, (uint32_t)((tx.buf_pa + (uint64_t)b * TX_BUF_SIZE + from) >> 32));
	put16(item, 42, (uint16_t)(length + TX_HEADROOM - from));
	for (vm_offset_t line = (vm_offset_t)buf; line < (vm_offset_t)buf + TX_HEADROOM + length; line += 64) {
		__asm__ volatile ("dc cvac, %0" : : "r" (line));
	}
	{
		volatile uint64_t *to = (volatile uint64_t *)(uintptr_t)(tx.ring + (uint32_t)tx.w * FLOW_ITEM_SIZE);

		for (unsigned i = 0; i < FLOW_ITEM_SIZE / 8; i++) {
			to[i] = words[i];
		}
	}
	tx.w = (uint16_t)((tx.w + 1) % FLOW_ITEMS);
	/*
	 * The first frame is said at once; with others in flight 16 are said together, or what there is when the next
	 * completions come (d2h_tx_poll: one is always on its way while anything is in flight).
	 */
	const bool alone = tx.outstanding == 0;

	tx.outstanding++;
	tx_posted_at[b] = mach_absolute_time();
	if (++tx_unrung >= TX_POST_BATCH || alone) {
		tx_ring();
	}
	return true;
}

/* the frames waiting in their buffers, posted while the limit allows; with the lock held */
static void
tx_drain(void)
{
	unsigned cap = tx_cap();

	while (txq_count != 0 && tx.state == 2 && (cap == 0 || tx.outstanding < cap)) {
		if (!tx_post_buf(txq_b[txq_head], txq_len[txq_head])) {
			break;
		}
		txq_head = (txq_head + 1) % TX_BUFS;
		txq_count--;
	}
}

static void
tx_queue_forget(void)
{
	txq_head = 0;
	txq_count = 0;
	tx_unrung = 0;
}

/* frames en0_transmit would take now: what may be in flight and 64 behind it. No link: all (they are dropped, not kept) */
static unsigned
en0_room(void)
{
	const unsigned cap = tx_cap(), most = cap != 0 && cap + 64 < TX_BUFS ? cap + 64 : TX_BUFS;
	const unsigned used = tx.outstanding + txq_count;

	if (!en0_live || tx.state != 2) {
		return TX_BUFS;
	}
	return used < most ? most - used : 0;
}

static bool
en0_transmit_fill(void (*fill)(void *what, uint8_t *to), void *what, size_t length)
{
	uint8_t *head, *buf;
	unsigned b;
	bool ok = false;

	if (!en0_live || length < 14 || length > TX_BUF_SIZE - TX_HEADROOM) {
		return false;
	}
	lck_mtx_lock(wl_lock);
	if (tx.state == 0 && link_up) {
		static const uint8_t everyone[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };

		flow_create(everyone);                  /* (the first frame waits for the ring: dropped, the stack retries) */
	}
	if (tx.state != 2) {
		goto out;
	}
	for (b = 0; b < TX_BUFS && tx.busy[b / 32] == ~0u; b += 32) {
	}
	if (b >= TX_BUFS) {
		goto out;
	}
	b += (unsigned)__builtin_ctz(~tx.busy[b / 32]);
	buf = tx.buf + (uint32_t)b * TX_BUF_SIZE;
	fill(what, buf + TX_HEADROOM);
	uint8_t first[14 + 24];                         /* (its start as it was: posting it writes the LLC header over the type) */

	memcpy(first, buf + TX_HEADROOM, length < sizeof(first) ? length : sizeof(first));
	head = first;
	tx.busy[b / 32] |= 1u << (b % 32);
	{
		unsigned cap = tx_cap();

		if (txq_count != 0 || (cap != 0 && tx.outstanding >= cap) || !tx_post_buf(b, (unsigned)length)) {
			/* (past the limit, or the ring full: it waits in its buffer, posted by tx_drain) */
			txq_b[(txq_head + txq_count) % TX_BUFS] = (uint16_t)b;
			txq_len[(txq_head + txq_count) % TX_BUFS] = (uint16_t)length;
			txq_count++;
			if (txq_count > txq_most) {
				txq_most = txq_count;
			}
			tx_drain();     /* (posted at once if the limit allows: nothing waits with nothing in flight) */
		}
	}
	tx.sent++;
	{
		/* (the 4398, 2026-11-23: 1003 frames in the 5 s between a join and the firmware's halt -- what they were) */
		uint16_t et = (uint16_t)(head[12] << 8 | head[13]);
		unsigned k;

		if (length > tx_len_max) {
			tx_len_max = (uint32_t)length;
		}
		if (tx.sent <= 24) {
			/* the first frames after a join, one line each: what reaches the chip just before it halted (no addresses) */
			const uint8_t *ip = first + 14;
			unsigned proto = 0, port = 0;

			if (et == 0x0800 && length >= 14 + 24) {
				unsigned ihl = (ip[0] & 0xfu) * 4;

				proto = ip[9];
				if (ihl >= 20 && ihl + 4 <= 24) {
					port = (unsigned)(ip[ihl + 2] << 8 | ip[ihl + 3]);
				}
			}
			printf("wifi: en0: sent #%u: %zu bytes, ethertype %04x, to %s; IP protocol %u, destination port %u\n", tx.sent,
			    length, et, head[0] == 0xff ? "broadcast" : (head[0] & 1) ? "multicast" : "unicast", proto, port);
		}
		for (k = 0; k < 8 && tx_type_count[k] != 0 && tx_types[k] != et; k++) {
		}
		if (k < 8) {
			tx_types[k] = et;
			tx_type_count[k]++;
		}
	}
	ok = true;
out:
	if (!ok) {
		tx.dropped++;
	}
	lck_mtx_unlock(wl_lock);
	return ok;
}

struct copy_packet {
	mbuf_t packet;
	size_t length;
};

static void
copy_packet(void *what, uint8_t *to)
{
	const struct copy_packet *c = what;

	(void)mbuf_copydata(c->packet, 0, c->length, to);
}

static bool
en0_transmit(mbuf_t packet, size_t length)
{
	struct copy_packet c = { packet, length };

	return length <= mbuf_pkthdr_len(packet) && en0_transmit_fill(copy_packet, &c, length);
}

/* the tx completion ring: each sent frame's buffer given back */
static unsigned
d2h_tx_poll(void)
{
	unsigned n = 0;
	uint16_t w = (uint16_t)mb.idx[mb.d2h_w + (RING_D2H_TXCPL - 2)];

	if (tx.buf == NULL || w >= ring_items[RING_D2H_TXCPL]) {
		return 0;
	}
	if (mb.r[RING_D2H_TXCPL] == w) {
		tx_ring();
		return 0;
	}
	{
		const uint32_t size = ring_item_size[RING_D2H_TXCPL], items = ring_items[RING_D2H_TXCPL], r = mb.r[RING_D2H_TXCPL];
		const vm_offset_t ring = (vm_offset_t)mb.ring[RING_D2H_TXCPL];

		if (r < w) {
			dma_drop_lines(ring + r * size, (w - r) * size);
		} else {
			dma_drop_lines(ring + r * size, (items - r) * size);
			dma_drop_lines(ring, w * size);
		}
		__asm__ volatile ("dsb sy" ::: "memory");
	}
	while (mb.r[RING_D2H_TXCPL] != w) {
		const uint8_t *m = mb.ring[RING_D2H_TXCPL] + (uint32_t)mb.r[RING_D2H_TXCPL] * ring_item_size[RING_D2H_TXCPL];
		uint32_t id = get32(m, 4);

		if (m[0] == MSG_TX_STATUS && id >= TX_ID_BASE && id < TX_ID_BASE + TX_BUFS) {
			unsigned b = id - TX_ID_BASE;

			if (tx.busy[b / 32] & (1u << (b % 32))) {
				tx.busy[b / 32] &= ~(1u << (b % 32));
				tx.outstanding--;
				uint64_t us = micros_since(tx_posted_at[b]);

				wls.tx_us += us;
				wls.tx_us_most = us > wls.tx_us_most ? us : wls.tx_us_most;
				wls.tx_n++;
			}
			tx.done++;
		}
		mb.r[RING_D2H_TXCPL] = (uint16_t)((mb.r[RING_D2H_TXCPL] + 1) % ring_items[RING_D2H_TXCPL]);
		n++;
	}
	if (n) {
		mb.idx[mb.d2h_r + (RING_D2H_TXCPL - 2)] = mb.r[RING_D2H_TXCPL];
		wls.tx_batches++;
		wls.tx_batch_most = n > wls.tx_batch_most ? n : wls.tx_batch_most;
		d2h_read_doorbell(RING_D2H_TXCPL, mb.r[RING_D2H_TXCPL]);
		tx_drain();
	}
	tx_ring();
	return n;
}

/*
 * wifi_counters=N (a diagnosis, 11-12, TODO 35e): every N seconds the firmware's own "counters" (wl_cnt_info_t: xtlvs, the
 * WLC layer's wl_cnt_wlc_t at id 0x100, 32-bit words) -- what the radio took in and why it dropped it: no buffer, not
 * decrypted, filtered. Called on en0's thread without the rings' lock (the ioctl takes it).
 */
static void
counters_watch(void)
{
	static uint32_t every = ~0u;
	static uint64_t at;
	static uint8_t buf[4096];

	if (every == ~0u) {
		every = 0;
		PE_parse_boot_argn("wifi_counters", &every, sizeof(every));
	}
	if (every == 0 || fw_halted || recovering || micros_since(at) < every * 1000000ull) {
		return;
	}
	at = mach_absolute_time();
	bzero(buf, sizeof(buf));
	int err = iovar_get("counters", buf, sizeof(buf));
	uint32_t datalen = get16(buf, 2), off = 4;

	{
		/*
		 * wifi_counters_all=1 (11-12 evening, TODO 35e): every counter the firmware gives that is not 0, as "index=value"
		 * for each record of its answer (id 0x100 = wl_cnt_wlc_t, the WLC layer's: bcmdhd's include/wlioctl.h names the
		 * words in order; the others are the MAC's) -- two of these lines a while apart show which drop count grows.
		 */
		static uint32_t all = ~0u;
		uint32_t o = 4;

		if (all == ~0u) {
			all = 0;
			PE_parse_boot_argn("wifi_counters_all", &all, sizeof(all));
		}
		while (all != 0 && err == 0 && o + 4 <= 4 + datalen && o + 4 <= sizeof(buf)) {
			uint32_t id = get16(buf, o), len = get16(buf, o + 2), n = 0;
			char line[400];
			unsigned at = 0;

			for (uint32_t i = 0; 4 * i + 4 <= len && o + 4 + 4 * i + 4 <= sizeof(buf); i++) {
				uint32_t v = get32(buf + o + 4, 4 * i);

				if (v == 0) {
					continue;
				}
				at += scnprintf(line + at, sizeof(line) - at, " %u=%u", i, v);
				if (++n % 16 == 0 || at > sizeof(line) - 32) {
					printf("wifi: counters all: id 0x%x:%s\n", id, line);
					at = 0;
				}
			}
			if (at != 0) {
				printf("wifi: counters all: id 0x%x:%s\n", id, line);
			}
			o += 4 + ((len + 3) & ~3u);
		}
	}

	while (err == 0 && off + 4 <= 4 + datalen && off + 4 <= sizeof(buf)) {
		uint32_t id = get16(buf, off), len = get16(buf, off + 2);

		if (id == 0x100 && len >= 72 * 4 && off + 4 + len <= sizeof(buf)) {
			const uint8_t *c = buf + off + 4;
#define CNT(i) get32(c, 4 * (i))
			printf("wifi: counters: tx %u (fail %u, retrans %u, nobuf %u); rx %u frames %u bytes, error %u, ctl %u, NOBUF %u, "
			    "nondata %u, bad da %u, filter %u, overflow %u, frag %u, multi %u, crc %u, dup %u; UNDECRYPTED %u (ccmp %u), "
			    "decrypted %u\n", CNT(0), CNT(50), CNT(2), CNT(7), CNT(15), CNT(16), CNT(17), CNT(18), CNT(19), CNT(20),
			    CNT(29), CNT(30), CNT(31), CNT(57), CNT(58), CNT(59), CNT(53), CNT(61), CNT(67), CNT(71));
#undef CNT
			return;
		}
		off += 4 + ((len + 3) & ~3u);
	}
	printf("wifi: counters: %d, version %u, %u bytes: no WLC counters found\n", err, get16(buf, 0), datalen);
}

static bool intclear_masked_now;

/* (wifi_intclear=2: whether this poll masked the chip's interrupts as bcmdhd's ISR does, to unmask after the rings) */
static bool
intclear_masked(void)
{
	bool m = intclear_masked_now;

	intclear_masked_now = false;
	return m;
}

/*
 * wifi_dumps=a,b,c (a diagnosis, 11-12, TODO 35e): the firmware's own "dump" iovar for each named section ("wl dump
 * NAME": its state as text), once, 60 s after en0 carries frames -- printed line by line. Called without the lock.
 */
static void
dumps_once(void)
{
	static char names[96];
	static int state;                       /* 0 not read, 1 waiting, 2 done */
	static uint64_t live_at;
	static uint8_t out[4096];

	if (state == 0) {
		state = PE_parse_boot_arg_str("wifi_dumps", names, sizeof(names)) && names[0] ? 1 : 2;
		live_at = mach_absolute_time();
	}
	if (state != 1 || fw_halted || recovering || micros_since(live_at) < 120000000ull) {
		return;
	}
	state = 2;
	for (char *name = names; *name != 0;) {
		char *end = name;
		uint8_t req[64];

		while (*end != 0 && *end != ',') {
			end++;
		}
		size_t n = (size_t)(end - name);
		if (n > 0 && n < 40) {
			bzero(req, sizeof(req));
			memcpy(req, "dump", 5);
			memcpy(req + 5, name, n);
			bzero(out, sizeof(out));
			int err = bcm_ioctl(WLC_GET_VAR, req, sizeof(out), out, sizeof(out) - 1);
			printf("wifi: dump %.*s: %d\n", (int)n, name, err);
			if (err == 0) {
				char *line = (char *)out;
				for (unsigned k = 0; k < 120 && *line != 0; k++) {
					char *nl = line;
					while (*nl != 0 && *nl != '\n') {
						nl++;
					}
					printf("wifi: dump %.*s| %.*s\n", (int)n, name, (int)(nl - line > 200 ? 200 : nl - line), line);
					line = *nl ? nl + 1 : nl;
				}
			}
		}
		name = *end ? end + 1 : end;
	}
}

/* the interface's thread, every 2-10 ms: the completion rings (events, received frames, sent ones); a line every 30 s */
static unsigned
en0_poll(void)
{
	static uint64_t said_at;
	unsigned n;

	if (!en0_live) {
		return 0;                       /* (en0 from the start: the steps poll the rings themselves until step 8) */
	}
	lck_mtx_lock(wl_lock);
	{
		/*
		 * The chip's interrupt status (PCIe core MailboxInt), answered as an interrupt handler would: read, written back
		 * (11-12, TODO 35e, wifi_intclear=0: not). Without it the status set at the first doorbell stayed set for the
		 * whole run -- and after the join the firmware handed up one frame, then none for minutes while it took in and
		 * decrypted ~1 a second (its counters), until other traffic of its own (its event logs, the legacy way) pushed
		 * them out; with the EDL ring, never.
		 */
		static uint32_t intclear = ~0u;
		static unsigned cleared;

		if (intclear == ~0u) {
			intclear = 1;
			PE_parse_boot_argn("wifi_intclear", &intclear, sizeof(intclear));
		}
		static uint32_t st;

		static uint64_t st_looked_at;
		const bool irqs = irq_on && irq_count != 0;
		const bool rang = os_atomic_xchg(&irq_pending, 0, acq_rel) != 0;

		mb_look = mb_look || rang;
		st = 0;
		if (intclear != 0 && !fw_halted && (!irqs || rang || micros_since(st_looked_at) > 1000000)) {
			st_looked_at = mach_absolute_time();
			st = pcie_rd(PCIE_MAILBOX_INT);
			if (st != 0 && st != ~0u) {
				if (intclear == 2) {
					pcie_wr(PCIE_MAILBOX_MASK, 0);  /* (2: bcmdhd's ISR -- mask off, status cleared, DPC, mask on) */
					intclear_masked_now = true;
				}
				pcie_wr(PCIE_MAILBOX_INT, st);
				if (irqs && !rang && irq_pending == 0) {
					irq_missed++;
				}
				if (cleared++ < 4 || (cleared & (cleared - 1)) == 0) {
					printf("wifi: en0: the chip's interrupt status 0x%08x cleared (%u times)\n", st, cleared);
				}
			} else {
				st = 0;
			}
		}
	}
	if (msi_word != NULL && *msi_word != 0) {
		if (msi_seen++ < 3) {
			printf("wifi: en0: an MSI (0x%x)\n", *msi_word);
		}
		*msi_word = 0;
	}
	{
		uint64_t gap = wls.polled_at != 0 ? micros_since(wls.polled_at) : 0;

		wls.polled_at = mach_absolute_time();
		wls.polls++;
		wls.poll_gap_most = gap > wls.poll_gap_most ? (uint32_t)gap : wls.poll_gap_most;
	}
	n = d2h_ctrl_poll();
	if (l1ss_want && !fw_halted) {
		if (micros_since(l1_window_at) > 20000) {
			l1_window_at = mach_absolute_time();
			l1_frames = 0;
		}
		l1_frames += n;
		if (l1_frames >= 16) {
			l1_busy_at = mach_absolute_time();
		}
		if (!l1_held && l1_frames >= 16) {
			akita_pcie_hold(true);
			l1_held = true;
			l1_holds++;
		} else if (l1_held && micros_since(l1_busy_at) > 100000) {
			akita_pcie_hold(false);
			l1_held = false;
		}
	}
	if (intclear_masked()) {
		pcie_wr(PCIE_MAILBOX_MASK, 0xffff);     /* (the DPC done: PCIE_MB_D2H_MB_MASK on again) */
	}
	{
		/* the signal of the network joined, every 5 s (wifid's bars, RSSI) */
		static uint64_t looked_at;
		static struct hakios_sta_bss now;

		if (sta_phase == HAKIOS_STA_JOINED && link_up && keyed && (sta_roamed || micros_since(looked_at) > 5000000)) {
			looked_at = mach_absolute_time();
			sta_roamed = false;
			if (bss_now(&now, true) && now.ssid_length == sta_bss.ssid_length &&
			    memcmp(now.ssid, sta_bss.ssid, now.ssid_length) == 0) {
				/* (the firmware roams by itself: another access point of the network, its channel and elements) */
				const bool moved = memcmp(now.bssid, sta_bss.bssid, 6) != 0 || now.frequency != sta_bss.frequency;

				if (moved) {
					const unsigned from = sta_bss.frequency;
					const int16_t heard_at = sta_bss.rssi;

					sta_bss = now;
					if (sta_bss.rssi >= 0) {
						sta_bss.rssi = heard_at;        /* (0: not known; asked for in sta_quality) */
					}
					printf("wifi: station: moved to another access point of the network: %u -> %u MHz\n", from,
					    sta_bss.frequency);
					hakios_sta_roamed();
				} else if (now.rssi < 0) {
					sta_bss.rssi = now.rssi;
				}
			}
		}
	}
	{
		/*
		 * Diagnosis (11-11, TODO 35f: the firmware runs out of packet ids ~130 s after it starts, idle or not):
		 * wifi_poolwatch=N -- every N seconds the firmware's own packet-id variables read straight from its memory
		 * (fw_bcmdhd.map_4383_a3, THIS build only: total_pool_pktid_count, hnd_pktid_max, the failure count, the map's
		 * first words); wifi_console=N -- its console's new lines every N seconds.
		 */
		static uint32_t poolwatch = ~0u, console_every;
		static uint64_t pool_at, console_at;

		if (poolwatch == ~0u) {
			poolwatch = 0;
			PE_parse_boot_argn("wifi_poolwatch", &poolwatch, sizeof(poolwatch));
			PE_parse_boot_argn("wifi_console", &console_every, sizeof(console_every));
		}
		if (poolwatch != 0 && !fw_halted && micros_since(pool_at) > poolwatch * 1000000ull) {
			uint32_t map = mem_rd(0x006e01d8), w[6] = { 0 };

			pool_at = mach_absolute_time();
			if (map >= ram_base && map + 24 <= ram_base + ram_size) {
				for (int i = 0; i < 6; i++) {
					w[i] = mem_rd(map + 4 * i);
				}
			}
			printf("wifi: pool: total_pool_pktid_count %u, hnd_pktid_max %u, failures %u, map at 0x%08x: %08x %08x %08x "
			    "%08x %08x %08x; %u frames in, %u events\n", mem_rd(0x006e0108), mem_rd(0x006e01dc), mem_rd(0x006e01d4), map,
			    w[0], w[1], w[2], w[3], w[4], w[5], mb.rx_frames, mb.events);
			/* the firmware's packet pools (pktpool_t, hnd_pktpool.h: inited/type/id/istx, a mutex, freelist, avail,
			 * n_pkts, maxlen, max_pkt_bytes ...): which one grows as the free ids fall? and its heap's free memory */
			static const struct { uint32_t at; const char *name; } pools[] = {
				{ 0x006e01f0, "resv_lfrag" }, { 0x006e01f4, "shared" }, { 0x006e01f8, "shared_lfrag" },
				{ 0x006e01fc, "shared_rxlfrag" }, { 0x006e02d8, "pktfetch" },
			};
			for (unsigned k = 0; k < sizeof(pools) / sizeof(pools[0]); k++) {
				uint32_t pp = mem_rd(pools[k].at), v[8] = { 0 };

				if (pp >= ram_base && pp + 32 <= ram_base + ram_size) {
					for (int i = 0; i < 8; i++) {
						v[i] = mem_rd(pp + 4 * i);
					}
				}
				printf("wifi: pool %s at 0x%08x: %08x %08x %08x %08x %08x %08x %08x %08x\n", pools[k].name, pp, v[0], v[1],
				    v[2], v[3], v[4], v[5], v[6], v[7]);
			}
			printf("wifi: heap: in use %u, free %u, in use high-water %u\n", mem_rd(0x006e029c), mem_rd(0x006e02a8),
			    mem_rd(0x006e0294));
			{
				/*
				 * (11-12 evening) is the firmware out of memory? rte_heap's failed allocations (mf_count), its arena's
				 * low-water mark, and the packet fetch (rte_pktfetch: a frame the firmware has to read whole -- an ARP
				 * answer for its ARP agent, EAPOL -- is fetched back from the host's rx buffer into a packet of its
				 * pool, or of the heap while more than 16 KB are free and more than 16 packet ids: else the fetch
				 * fails, -27): the queue of waiting fetches (pktfetchq: +8 a byte "waiting", +0xa a count), fetches
				 * served from the heap, short ones.
				 */
				uint32_t q = mem_rd(0x006e02dc), qw[4] = { 0 }, fq = mem_rd(0x006e0280);

				if (q >= ram_base && q + 16 <= ram_base + ram_size) {
					for (int i = 0; i < 4; i++) {
						qw[i] = mem_rd(q + 4 * i);
					}
				}
				printf("wifi: heap: failed allocations %u, successes %u, arena low-water %u, overhead %u; packet fetch: queue "
				    "0x%08x: %08x %08x %08x %08x, from the heap %u, short %u, fetch requests queue 0x%08x\n",
				    mem_rd(0x006e02ac), mem_rd(0x006e02a4), mem_rd(0x006e0284), mem_rd(0x006e0298), q, qw[0], qw[1], qw[2],
				    qw[3], mem_rd(0x006e02e0), mem_rd(0x006e02d0), fq);
			}
			{
				/*
				 * (11-12, TODO 35e) the firmware's rx completion ids (g_rxcplid_list, a pointer: max, avail, ... --
				 * bcm_rxcplid_list_t): each frame handed up takes one until the firmware sees our read index pass its
				 * completion (pciedev_freeup_rxcplid). Do they run out after the join? And our D2H read indices as
				 * the chip's own array has them (ctrl, txcpl, rxcpl).
				 */
				uint32_t l = mem_rd(0x006e01b4), v[6] = { 0 };

				if (l >= ram_base && l + 24 <= ram_base + ram_size) {
					for (int i = 0; i < 6; i++) {
						v[i] = mem_rd(l + 4 * i);
					}
				}
				printf("wifi: the firmware's _pciedev_hostready %08x, _pciedevenab byte %02x, dongle_bus 0x%08x, logtrace "
				    "0x%08x\n", mem_rd(0x006e0118), (mem_rd(0x006e0134) >> 8) & 0xff, mem_rd(0x006e0220), mem_rd(0x006e0180));
				printf("wifi: rxcplids at 0x%08x: %08x %08x %08x %08x %08x %08x; the chip's D2H read indices %u %u %u "
				    "(ours %u %u %u)\n", l, v[0], v[1], v[2], v[3], v[4], v[5],
				    mb.tcm_d2h_r ? mem_rd(mb.tcm_d2h_r + 0) & 0xffff : 0, mb.tcm_d2h_r ? mem_rd(mb.tcm_d2h_r + 4) & 0xffff : 0,
				    mb.tcm_d2h_r ? mem_rd(mb.tcm_d2h_r + 8) & 0xffff : 0, mb.r[RING_D2H_CTRL], mb.r[RING_D2H_TXCPL],
				    mb.r[RING_D2H_RXCPL]);
			}
			/* every common ring's indices as the chip leaves them in host memory (and ours): where do frames go? */
			printf("wifi: rings: D2H write ctrl %u txcpl %u rxcpl %u (+%u), ours %u %u %u; H2D read ctrl %u rxpost %u flow %u, "
			    "ours %u %u %u; rx posted %u, rx bad %u; debug info %u back (%u bytes)\n", mb.idx[mb.d2h_w + 0], mb.idx[mb.d2h_w + 1], mb.idx[mb.d2h_w + 2],
			    mb.idx[mb.d2h_w + 3], mb.r[RING_D2H_CTRL], mb.r[RING_D2H_TXCPL], mb.r[RING_D2H_RXCPL],
			    mb.idx[mb.h2d_r + RING_H2D_CTRL], mb.idx[mb.h2d_r + RING_H2D_RXPOST], mb.idx[mb.h2d_r + 2],
			    mb.w[RING_H2D_CTRL], mb.w[RING_H2D_RXPOST], mb.idx[mb.h2d_w + 2], mb.rx_posted, mb.rx_bad, info.completions,
			    info.bytes);
			{
				/*
				 * (11-12 evening, TODO 35e) THE FIRMWARE'S BUS STATE, read where its own code keeps it (fw_bcmdhd.bin
				 * disassembled with the .map: pciedev_create_d2h_messages[_tx], pciedev_ds_in_host_sleep,
				 * pciedev_edl_ring_resource_check; the structure is *pciedev$dongle_bus). A frame for the host is FREED
				 * there when the firmware takes the host for asleep -- (byte 0x4f8 and its deep-sleep state 0x320 in
				 * 1..3) or its D3 byte 0x20d -- or while its byte 0x15c is 0 (counted at 0x254); in "host sleep" data
				 * frames are counted at 0x46c and dropped past the limit 0xbf0 ("In D3 Suspend. Dropping data
				 * packet", counted at 0x464), events at 0x470 / 0x468, log buffers at 0x6e4 / 0x60c. The EDL ring's
				 * record hangs at 0x6e8: its ring (byte 0 = made, +0x10 -> our read index as the firmware has it,
				 * +0x18 its write index), +8 its counts (ring full, when, ring not made).
				 */
				uint32_t pd = mem_rd(0x006e0220);

				if (pd >= ram_base && pd + 0xc80 <= ram_base + ram_size) {
					uint32_t edl = mem_rd(pd + 0x6e8), ring = 0, st = 0, rdp = 0;

					printf("wifi: bus: at 0x%08x: ds byte(0x4f8) %02x, ds state(0x320) %u, D3 byte(0x20d) %02x, up byte"
					    "(0x15c) %02x, 0xc70 %02x, 0x35b %02x, 0x2bc %08x; dropped: not up %u, D3 data %u (seen %u, "
					    "limit %u), D3 events %u (seen %u), D3 logs %u (seen %u), 0x490 %u\n", pd,
					    mem_rd(pd + 0x4f8) & 0xff, mem_rd(pd + 0x320), (mem_rd(pd + 0x20c) >> 8) & 0xff,
					    mem_rd(pd + 0x15c) & 0xff, mem_rd(pd + 0xc70) & 0xff, (mem_rd(pd + 0x358) >> 24) & 0xff,
					    mem_rd(pd + 0x2bc), mem_rd(pd + 0x254), mem_rd(pd + 0x464), mem_rd(pd + 0x46c), mem_rd(pd + 0xbf0),
					    mem_rd(pd + 0x468), mem_rd(pd + 0x470), mem_rd(pd + 0x60c), mem_rd(pd + 0x6e4), mem_rd(pd + 0x490));
					{
						/*
						 * its rx completions waiting to be written (pciedev_queue_rxcomplete_local: the list's head and
						 * tail at +0/+4, the count at +8): a completion still "in transit" (flags bit 0 of byte 3 >> 2:
						 * its payload not handed over yet) ends a flush, one marked valid (bit 2) is written; and the
						 * count of flushes its reorder callback made (pciedev_reorder_flush_cnt)
						 */
						uint32_t head = mem_rd(pd), tail = mem_rd(pd + 4), h[5] = { 0 };

						if (head >= ram_base && head + 20 <= ram_base + ram_size) {
							for (int i = 0; i < 5; i++) {
								h[i] = mem_rd(head + 4 * i);
							}
						}
						printf("wifi: bus: rx completions waiting: head 0x%08x tail 0x%08x count %u; the head's words %08x "
						    "%08x %08x %08x %08x; reorder flushes %u, 0x5bc %u\n", head, tail, mem_rd(pd + 8), h[0], h[1], h[2],
						    h[3], h[4], mem_rd(0x0079fb78), mem_rd(pd + 0x5bc));
					}
					{
						/*
						 * THE WL LAYER'S CHAIN OF RX COMPLETIONS (wl_sendup_rxcmpl: a frame whose payload is in the host's
						 * buffer already is not sent to the bus -- its completion id is chained at wl + 0xa4 {first, last,
						 * count} and the chain handed to the bus at the end of wl_dpc, for each entry of the table at
						 * [[wl + 0x60] + 0xc] (count: the byte at +0x48), by wl_flush_rxreorderqeue_flow; frames of a
						 * block-ack flow are held in the AMPDU reorder's own chain instead). wl = the softc of the device
						 * wl_rte$bcmwl (hnd_dev + 0x1c; + 0x24 the bus device it is chained to).
						 */
#define IN_RAM(a, n) ((a) >= ram_base && (a) + (n) <= ram_base + ram_size)
						uint32_t wl = mem_rd(0x0079ee4c + 0x1c), chained = mem_rd(0x0079ee4c + 0x24);

						if (IN_RAM(wl, 0xb0)) {
							uint32_t x = mem_rd(wl + 0x60), tbl = IN_RAM(x, 0x10) ? mem_rd(x + 0xc) : 0;
							int n = IN_RAM(tbl, 0x4c) ? (int8_t)(mem_rd(tbl + 0x48) & 0xff) : -1;

							printf("wifi: wl: at 0x%08x (chained to 0x%08x, its flags 0x%x), unit %u, its chain: ids %08x count "
							    "%u; flush table 0x%08x with %d entries\n", wl, chained, IN_RAM(chained, 0x18) ?
							    mem_rd(chained + 0x14) : 0, mem_rd(wl + 0x10), mem_rd(wl + 0xa4), mem_rd(wl + 0xa8), tbl, n);
							for (int i = 0; i < n && i < 8; i++) {
								uint32_t e = mem_rd(tbl + 4 * i), w = IN_RAM(e, 12) ? mem_rd(e + 8) : 0;

								printf("wifi: wl: flush entry %d: 0x%08x -> 0x%08x: chain ids %08x count %u\n", i, e, w,
								    IN_RAM(w, 0xb0) ? mem_rd(w + 0xa4) : 0, IN_RAM(w, 0xb0) ? mem_rd(w + 0xa8) : 0);
							}
						}
#undef IN_RAM
					}
					if (edl >= ram_base && edl + 12 <= ram_base + ram_size) {
						ring = mem_rd(edl);
						st = mem_rd(edl + 8);
					}
					if (ring >= ram_base && ring + 0x1c <= ram_base + ram_size) {
						rdp = mem_rd(ring + 0x10);
						printf("wifi: bus: EDL record 0x%08x, ring 0x%08x: made %02x, read-index pointer 0x%08x%s, its write "
						    "index %u", edl, ring, mem_rd(ring) & 0xff, rdp, rdp >= ram_base && rdp < ram_base + ram_size ?
						    "" : " (not its memory)", mem_rd(ring + 0x18) & 0xffff);
						if (rdp >= ram_base && rdp + 4 <= ram_base + ram_size) {
							printf(", our read index as it has it %u", mem_rd(rdp) & 0xffff);
						}
						if (st >= ram_base && st + 0x1c <= ram_base + ram_size) {
							printf("; ring full %u times (last at %u), not made %u", mem_rd(st), mem_rd(st + 4),
							    mem_rd(st + 0x18));
						}
						printf("\n");
					} else {
						printf("wifi: bus: no EDL record (0x6e8 = 0x%08x)\n", edl);
					}
				}
			}
		}
		if (console_every != 0 && !fw_halted && micros_since(console_at) > console_every * 1000000ull) {
			console_at = mach_absolute_time();
			console_say(mb.shared);
		}
	}
	if (micros_since(said_at) > 30000000) {
		said_at = mach_absolute_time();
		printf("wifi: en0: %u frames sent (%u done, %u dropped, %u out), %u received (%u bytes); link %s, keys %s%s\n",
		    tx.sent, tx.done, tx.dropped, tx.outstanding, mb.rx_frames, mb.rx_bytes, link_up ? "up" : "down",
		    keyed ? "set" : "not set", msi_word != NULL ? " (MSIs counted)" : "");
		if (msi_word != NULL) {
			printf("wifi: en0: %u MSIs so far\n", msi_seen);
		}
		printf("wifi: en0: %u frames waiting, %u at most (in flight at most %u)\n", txq_count, txq_most, tx_cap());
		printf("wifi: en0: sent: the longest %u bytes; by ethertype: %04x %u, %04x %u, %04x %u, %04x %u, %04x %u, %04x %u\n",
		    tx_len_max, tx_types[0], tx_type_count[0], tx_types[1], tx_type_count[1], tx_types[2], tx_type_count[2],
		    tx_types[3], tx_type_count[3], tx_types[4], tx_type_count[4], tx_types[5], tx_type_count[5]);
		edl_histogram_say();
		if (!fw_halted && mb.tcm_d2h_w != 0) {
			/*
			 * (11-12, TODO 35e: since the EDL ring, ~10 frames a minute come in where 400 did before -- iOS "offline":
			 * no ARP answer, no DNS. Whether the chip has written rx completions it has not DMAed the index of: its
			 * own write index of the rx completion ring beside the copy in our memory; the rx post ring likewise.)
			 */
			char types[8 * 16];
			unsigned at = 0;

			types[0] = 0;
			for (unsigned i = 0; i < 8 && mb.rx_type_count[i] != 0; i++) {
				at += (unsigned)snprintf(types + at, sizeof(types) - at, " 0x%04x:%u", mb.rx_types[i], mb.rx_type_count[i]);
			}
			printf("wifi: en0: rx completions: the chip's write index %u, its copy here %u, ours read %u; rx post: "
			    "written %u, read %u (the chip's own %u); %u posted, %u bad; ctrl %u/%u; by ethertype:%s\n",
			    mem_rd(mb.tcm_d2h_w + 4 * (RING_D2H_RXCPL - 2)) & 0xffff, mb.idx[mb.d2h_w + (RING_D2H_RXCPL - 2)],
			    mb.r[RING_D2H_RXCPL], mb.w[RING_H2D_RXPOST], mb.idx[mb.h2d_r + RING_H2D_RXPOST],
			    mem_rd(mb.tcm_h2d_r + 4 * RING_H2D_RXPOST) & 0xffff, mb.rx_posted, mb.rx_bad,
			    mem_rd(mb.tcm_d2h_w + 4 * (RING_D2H_CTRL - 2)) & 0xffff, mb.idx[mb.d2h_w + (RING_D2H_CTRL - 2)],
			    at ? types : " none");
		}
	}
	lck_mtx_unlock(wl_lock);
	counters_watch();
	dumps_once();
	return n;
}

/* en0's thread with nothing to do: until an interrupt, at most 100 ms (frames on their way out: US) */
static bool
en0_wait(unsigned us)
{
	uint64_t deadline;

	if (!irq_on || irq_count == 0 || !en0_live) {
		return false;
	}
	clock_interval_to_deadline(tx.outstanding != 0 || txq_count != 0 ? us : 100000, NSEC_PER_USEC, &deadline);
	assert_wait_deadline((event_t)&irq_event, THREAD_UNINT, deadline);
	if (os_atomic_load(&irq_pending, acquire) != 0) {
		clear_wait(current_thread(), THREAD_AWAKENED);
		return true;
	}
	irq_waits++;
	if (thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT) {
		irq_timeouts++;
	}
	return true;
}

/* the system goes to sleep (the last processor, interrupts off): the link is not held awake any more */
void hakios_wifi_sleep(void);
void
hakios_wifi_sleep(void)
{
	if (l1_held) {
		akita_pcie_hold(false);
		l1_held = false;
	}
}

/*
 * Asleep, ten times a second: an interrupt of the chip's nobody answers keeps it from letting go of the link (L1.2 for a
 * second, then never again). Its status is cleared as en0_poll does; the frames stay on the rings for en0's thread.
 */
void hakios_wifi_sleep_tick(void);
void
hakios_wifi_sleep_tick(void)
{
	extern bool akita_pcie_msi_take(void);

	if (irq_on && en0_live && !fw_halted && !recovering && akita_pcie_msi_take()) {
		pcie_wr(PCIE_MAILBOX_INT, pcie_rd(PCIE_MAILBOX_INT));
		irq_pending = 1;
	}
}

static int
wllink_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[320], in[4] = "";
	unsigned l0 = 0, l1 = 0, l12 = 0, last = 0;

	if (req->newptr != USER_ADDR_NULL) {
		int err = SYSCTL_IN(req, in, MIN(req->newlen, sizeof(in) - 1));

		if (err != 0) {
			return err;
		}
		lck_mtx_lock(wl_lock);
		l1ss_want = in[0] == '1' || in[0] == 1;
		if (en0_live && !fw_halted) {
			akita_pcie_hold(false);
			l1_held = false;
			akita_pcie_l1ss(l1ss_want != 0);
		}
		lck_mtx_unlock(wl_lock);
		return 0;
	}
	for (unsigned i = 0; i < 200; i++) {
		last = akita_pcie_state();
		if ((last >> 8) == 0x11) {
			l0++;
		} else if ((last & 7) == 5 || (last & 7) == 6) {
			l12++;
		} else {
			l1++;
		}
		delay_for_interval(1000, NSEC_PER_USEC);
	}
	const int n = scnprintf(buf, sizeof(buf), "L1.2 %s; of 200 looks 1 ms apart: L0 %u, L1.2 %u, other %u (last 0x%04x); interrupts %s, "
	    "%u; %u waits, %u ran out, %u missed; held awake %u times", l1ss_want ? "on" : "off", l0, l12, l1, last, irq_on ? "on" : "off", irq_count,
	    irq_waits, irq_timeouts, irq_missed, l1_holds);
	return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, wllink, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, wllink_sysctl, "A",
    "the radio's PCIe link: write 1/0 for L1.2, read its state and interrupts");

static struct hakios_net_link en0_link = {
	.wait = en0_wait,
	.name = "BCM4383",
	.unit = 0,
	.wireless = true,
	.up = false,
	.transmit = en0_transmit,
	.transmit_fill = en0_transmit_fill,
	.poll = en0_poll,
	.room = en0_room,
};

/*
 * EN0 FROM THE START (wifi=8 or more; boot-arg wifi_early_en0=0: at step 8 instead): hakios_net_init calls this as it
 * makes the interfaces there are, long before the radio's firmware is up -- an iPhone's en0 is there before configd
 * starts, and configd makes its network services of the interfaces it finds (11-10, sta1/sta2: with en0 coming at
 * ~87 s, configd's store had no network service at all and no global IPv4). The address the device tree's (step 7
 * gives the chip the same); the link down, nothing polled or sent until step 8 has the rings and the flow ring
 * (en0_live).
 */
void hakios_akita_wifi_early(void);

void
hakios_akita_wifi_early(void)
{
	uint32_t early = 1;
	DTEntry chosen;
	void const *mac = NULL;
	unsigned int size = 0;

	if (!PE_parse_boot_argn("wifi", &steps, sizeof(steps)) || steps < 8 ||
	    (PE_parse_boot_argn("wifi_early_en0", &early, sizeof(early)) && early == 0) ||
	    (PE_parse_boot_argn("wifi_mac", &early, sizeof(early)) && early == 0)) {
		return;
	}
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||
	    SecureDTGetProperty(chosen, "mac-address-wifi0", &mac, &size) != kSuccess || size != 6) {
		printf("wifi: en0: no mac-address-wifi0 in the device tree: en0 comes at step 8\n");
		return;
	}
	if (wl_lock == NULL) {
		wl_group = lck_grp_alloc_init("akita_wifi", LCK_GRP_ATTR_NULL);
		wl_lock = lck_mtx_alloc_init(wl_group, LCK_ATTR_NULL);
	}
	memcpy(tx.address, mac, 6);
	memcpy(en0_link.address, mac, 6);
	if (!hakios_net_attach(&en0_link)) {
		printf("wifi: en0: taken already\n");
		return;
	}
	en0_attached = true;
	printf("wifi: en0 there from the start (the device tree's address), the radio behind it from step 8\n");
}

static void
en0_attach(void)
{
	uint8_t mac[6];

	bzero(mac, sizeof(mac));
	if (iovar_get("cur_etheraddr", mac, sizeof(mac)) != 0) {
		printf("wifi: 8: no address from the chip: stopped\n");
		return;
	}
	if (tx.ring == NULL) {
		tx.ring = (uint8_t *)dma_piece(FLOW_ITEMS * FLOW_ITEM_SIZE, &tx.ring_pa);
	}
	if (tx.buf == NULL) {
		tx.buf = (uint8_t *)dma_piece_cached(TX_BUFS * TX_BUF_SIZE, &tx.buf_pa);
	}
	if (tx.ring == NULL || tx.buf == NULL) {
		printf("wifi: 8: no memory in one piece for the flow ring and the send buffers: stopped\n");
		return;
	}
	if (en0_attached) {
		if (memcmp(tx.address, mac, 6) != 0) {
			printf("wifi: 8: the chip's address is not en0's (%02x:..:%02x, en0 %02x:..:%02x)\n", mac[0], mac[5], tx.address[0],
			    tx.address[5]);
		}
	} else {
		memcpy(tx.address, mac, 6);
		memcpy(en0_link.address, mac, 6);
		if (!hakios_net_attach(&en0_link)) {
			printf("wifi: 8: en0 is taken already: stopped\n");
			return;
		}
		en0_attached = true;
	}
	lck_mtx_lock(wl_lock);
	en0_live = true;
	PE_parse_boot_argn("wifi_l1ss", &l1ss_want, sizeof(l1ss_want));
	l1_held = false;
	akita_pcie_hold(false);
	if (l1ss_want) {
		akita_pcie_l1ss(true);
	}
	en0_link_update();
	lck_mtx_unlock(wl_lock);
	printf("wifi: 8: en0 on the BCM4383 (address %02x:xx:xx:xx:xx:%02x), %u send buffers; link %s\n", tx.address[0],
	    tx.address[5], TX_BUFS, link_up && keyed ? "up" : "down until joined");
}

/*
 * ---- the station: what Darwin's Wi-Fi side asks for (sys/hakios.sta.h, through drivers/wifi/hakios.sta.c) ----
 *
 * The same thing the WCN6750's station does on redwood, for this chip: the radio on and off (WLC_UP, WLC_DOWN), a scan
 * (the escan of step 7, for a name or some channels if asked, every access point kept with its information elements --
 * wifid reads a network's protection out of them), a join (the firmware's own supplicant, as step 8 did: WPA2-PSK with
 * the passphrase -- or a PMK, handed over as its 64 hex digits, which the firmware takes for a key -- or an open
 * network), a leave (WLC_DISASSOC). All called on hakios.sta.c's thread, one at a time; the rings' lock taken for each
 * look, not across a whole scan or join (en0's frames keep coming meanwhile). A join's outcome as apple80211.c reads it:
 * 0; EAUTH when the access point took us but the keys were never set (a wrong passphrase); ETIMEDOUT; ENOENT for no
 * such network; EIO otherwise. A network lost by itself (deauthenticated, the link down) is said with hakios_sta_lost.
 */
#define STA_HEARD_MOST          64

static struct hakios_sta_bss *sta_heard;
static unsigned sta_heard_count;
/* (sta_collect, declared above: an escan of the station's, its results kept whole) */
static volatile int sta_phase = HAKIOS_STA_OFF;
static struct hakios_sta_bss sta_bss;           /* the network joined or being joined */
static int sta_last_error;
static bool sta_leaving;                        /* a leave asked: the link going down is not a loss */
static bool radio_up;

#define CHANSPEC_6G             0x4000          /* (bcmwifi_channels.h: 0x8000, used here until 2026-12-23, is 4.9 GHz) */

static unsigned
chan_to_freq(unsigned ch, uint16_t band)
{
	return band == 0 ? (ch == 14 ? 2484 : 2407 + 5 * ch) : band == CHANSPEC_6G ? (ch == 2 ? 5935 : 5950 + 5 * ch) : 5000 + 5 * ch;
}

/* the frequency of a 6 GHz chanspec's primary channel: of its centre (320 MHz: a number for it) and which 20 MHz of it */
static unsigned
six_primary(uint16_t cs)
{
	static const uint8_t wide[8] = { 31, 95, 159, 0, 63, 127, 191, 0 };
	const unsigned centre = cs & 0xff, sb = (cs >> 8) & 7;

	switch (cs & 0x3800) {
	case 0x0000: return chan_to_freq(wide[cs & 7] - 30u + 4 * ((cs >> 7) & 15), CHANSPEC_6G);
	case 0x1800: return chan_to_freq(centre - 2 + 4 * sb, CHANSPEC_6G);
	case 0x2000: return chan_to_freq(centre - 6 + 4 * sb, CHANSPEC_6G);
	case 0x2800: return chan_to_freq(centre - 14 + 4 * sb, CHANSPEC_6G);
	default: return chan_to_freq(centre, CHANSPEC_6G);
	}
}

/* 2, 5 or 6 (GHz) */
static unsigned
band_of_freq(unsigned f)
{
	return f < 5000 ? 2 : f <= 5925 ? 5 : 6;
}

/*
 * WPA3 (2026-12-23). The 4398's firmware leaves SAE's four frames to the host ("extsae" among its "cap"; no "sae") and does
 * the rest itself: the association, protected management frames ("mfp") and, as for WPA2, the 4-way handshake ("sup_wpa").
 * As Google's driver does it with wpa_supplicant (wl_cfg80211.c: wl_notify_start_auth, wl_cfg80211_mgmt_auth_tx,
 * wl_handle_auth_event, wl_cfg80211_external_auth): the event AUTH_START says whom to authenticate with; "assoc_mgr_cmd"
 * holds the firmware's own handling of the answers, sends our frames, and lets the firmware go on; the access point's frames
 * come as AUTH events; the key goes in by "pmkdb". The exchange itself is bsd/dev/board/sae.c.
 */
#define WPA2_AUTH_PSK           0x80u
#define WPA2_AUTH_PSK_SHA256    0x8000u
#define WPA3_AUTH_SAE           0x40000u

enum { SAE_WAITS, SAE_COMMITTED, SAE_CONFIRMED, SAE_ACCEPTED };
static struct hakios_sae sae;
static int sae_phase;
static unsigned sae_tries;                      /* the frame under way: sent again how often */
static uint64_t sae_sent;
static bool sae_not_begun;                      /* the join failed before a password was tried: WPA2 may be (sta_join) */
static bool join_extras;                        /* "mfp", "rsnxe", "wpaie", "roam_off" are not as a WPA2 join wants them */
static int sta_security;                        /* what the network joined was joined with */

/* what a beacon says of how its network is joined */
#define SEC_PSK                 1u
#define SEC_PSK_SHA256          2u
#define SEC_SAE                 4u
#define SEC_H2E                 8u              /* SAE's hash-to-element (the RSN extension element) */
#define SEC_MFP_REQUIRED        16u

static uint8_t
bss_security(const struct hakios_sta_bss *x)
{
	uint8_t is = 0;

	for (unsigned at = 0; at + 2 <= x->elements_length && at + 2 + x->elements[at + 1] <= x->elements_length;
	    at += 2 + x->elements[at + 1]) {
		const uint8_t *e = x->elements + at + 2;
		const unsigned n = x->elements[at + 1];

		if (x->elements[at] == 244 && n >= 1 && (e[0] & 0x20)) {
			is |= SEC_H2E;
		}
		if (x->elements[at] != 48 || n < 8) {
			continue;
		}
		/* RSN: version, group cipher, count and pairwise ciphers, count and AKMs, capabilities */
		unsigned p = 8 + 4 * get16(e, 6), akms;

		if (p + 2 > n) {
			continue;
		}
		akms = get16(e, p);
		p += 2;
		for (; akms != 0 && p + 4 <= n; akms--, p += 4) {
			if (e[p] == 0 && e[p + 1] == 0x0f && e[p + 2] == 0xac) {
				is |= e[p + 3] == 2 ? SEC_PSK : e[p + 3] == 6 ? SEC_PSK_SHA256 : e[p + 3] == 8 ? SEC_SAE : 0;
			}
		}
		if (akms == 0 && p + 2 <= n && (e[p] & 0x40)) {
			is |= SEC_MFP_REQUIRED;
		}
	}
	return is;
}

/* "assoc_mgr_cmd" 0: hold the firmware at the access point's authentication frames (1), or let it go on (0) */
static int
sae_hold(bool hold)
{
	uint8_t c[8] = { 0, 0, 8, 0, 0, 0, hold, 0 };

	return iovar_set("assoc_mgr_cmd", c, sizeof(c));
}

/* our commit or confirm, as phase says, sent (command 3: a whole 802.11 frame from offset 6) */
static int
sae_send(void)
{
	static uint8_t c[8 + 24 + HAKIOS_SAE_BODY_MOST];
	uint8_t *f = c + 6;
	size_t n;

	bzero(c, sizeof(c));
	n = 24 + (sae_phase == SAE_COMMITTED ? hakios_sae_commit(&sae, f + 24) : hakios_sae_confirm(&sae, f + 24));
	put16(c, 2, (uint16_t)n);
	put16(c, 4, 3);
	f[0] = 0xb0;                            /* an authentication frame: to, from, access point */
	memcpy(f + 4, sae_heard.peer, 6);
	memcpy(f + 10, tx.address, 6);
	memcpy(f + 16, sae_heard.peer, 6);
	sae_sent = mach_absolute_time();
	return iovar_set("assoc_mgr_cmd", c, (uint32_t)(8 + n));
}

/* the key, for the firmware's 4-way handshake ("pmkdb", a pmkid_list_v3_t of one; an older firmware's "pmkid_info") */
static int
sae_key(void)
{
	static const char *const names[] = { "pmkdb", "pmkid_info" };
	static uint8_t req[16 + 120];
	int err = -1;

	for (unsigned i = 0; i < 2 && err != 0; i++) {
		const uint32_t n = (uint32_t)strlen(names[i]) + 1;
		uint8_t *l = req + n, *k = l + 8;

		bzero(req, sizeof(req));
		memcpy(req, names[i], n);
		put16(l, 0, 3);
		put16(l, 2, 120);
		put16(l, 4, 1);
		put16(l, 6, 1);                 /* set */
		memcpy(k, sae_heard.peer, 6);
		memcpy(k + 6, sae.pmkid, 16);
		k[22] = 16;
		memcpy(k + 23, sae.pmk, 32);
		k[71] = 32;
		put32(k, 108, ~0u);             /* (for good) */
		err = bcm_ioctl(WLC_SET_VAR, req, n + 120, NULL, n + 120);
		printf("wifi: station: SAE: the key by \"%s\": %d\n", names[i], err);
	}
	memset_s(req, sizeof(req), 0, sizeof(req));
	wl_take();
	bzero(mb.ioctl_req, IOCTL_MAX);
	wl_give();
	return err;
}

/* SAE's next step, if there is one: 0, or why the join is over (EAUTH: the passphrase). On the station's thread. */
static int
sae_step(const struct hakios_sta_join *j, bool h2e)
{
	static uint8_t body[sizeof(sae_heard.body[0])], random[64];
	uint32_t length = 0;
	bool start;
	int err;

	wl_take();
	if ((start = sae_heard.start)) {
		sae_heard.start = false;
		sae_heard.r = sae_heard.w;      /* (what came before is of another exchange) */
		memcpy(sae_heard.peer, sae_heard.next, 6);
	} else if (sae_heard.r != sae_heard.w) {
		length = sae_heard.length[sae_heard.r % SAE_HEARD_MOST];
		memcpy(body, sae_heard.body[sae_heard.r % SAE_HEARD_MOST], length);
		sae_heard.r++;
	}
	wl_give();
	if (start) {
		int held = sae_hold(true);

		do {
			read_random(random, sizeof(random));
			err = hakios_sae_begin(&sae, tx.address, sae_heard.peer, j->ssid, j->ssid_length, j->passphrase,
			    j->passphrase_length, h2e, random);
		} while (err == EINTR);
		memset_s(random, sizeof(random), 0, sizeof(random));
		sae_phase = SAE_COMMITTED;
		sae_tries = 0;
		if (err == 0) {
			err = sae_send();
		}
		printf("wifi: station: SAE (%s): the firmware held: %d; commit: %d\n", h2e ? "hash to element" : "hunting and pecking",
		    held, err);
		return err != 0 ? EIO : 0;
	}
	if (sae_phase != SAE_COMMITTED && sae_phase != SAE_CONFIRMED) {
		return 0;
	}
	if (length == 0) {
		/* (nobody answers a confirm made with another passphrase: the standard has it dropped without a word) */
		if (micros_since(sae_sent) < 1000000) {
			return 0;
		}
		if (++sae_tries > 3) {
			return sae_phase == SAE_CONFIRMED ? EAUTH : ETIMEDOUT;
		}
		return sae_send() != 0 ? EIO : 0;
	}
	if (sae_phase == SAE_COMMITTED) {
		err = hakios_sae_commit_heard(&sae, body, length);
		if (err == EAGAIN) {            /* (a busy access point's token) */
			return ++sae_tries > 3 || sae_send() != 0 ? EIO : 0;
		}
		if (err == EBADMSG) {
			return 0;               /* (dropped, as the standard has it) */
		}
		if (err == 0) {
			sae_phase = SAE_CONFIRMED;
			sae_tries = 0;
			err = sae_send();
		}
		if (err != 0) {
			printf("wifi: station: SAE: the access point's commit: %d, status %u\n", err, length >= 6 ? get16(body, 4) : 0);
		}
		return err != 0 ? EIO : 0;
	}
	err = hakios_sae_confirm_heard(&sae, body, length);
	if (err == EBADMSG) {
		return 0;
	}
	printf("wifi: station: SAE: the access point's confirm: %s\n", err == 0 ? "good" : "NOT good (the passphrase)");
	if (err != 0) {
		return EAUTH;
	}
	sae_phase = SAE_ACCEPTED;
	err = sae_key();
	if (err == 0) {
		err = sae_hold(false);
		printf("wifi: station: SAE: the firmware goes on: %d\n", err);
	}
	memset_s(&sae, sizeof(sae), 0, sizeof(sae));
	return err != 0 ? EIO : 0;
}

/*
 * The settings a WPA3 join (or one with protected management frames) needs beside a WPA2 one's, and back: a WPA2 join that
 * follows none of those sets nothing here. The firmware's roaming is off meanwhile: every access point wants an exchange of
 * its own, and only a join answers for it.
 */
static int
join_extras_set(bool with_sae, bool h2e, unsigned mfp)
{
	static uint32_t roam_off;
	static const uint8_t rsnxe[] = { 244, 1, 0x20 };
	static const uint8_t rsn[] = { 48, 26, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 8, 0xc0, 0,
		                       0, 0, 0, 0x0f, 0xac, 6 };
	int e_mfp, e_x, e_ie, e_roam;

	if (!join_extras && !with_sae && mfp == 0) {
		return 0;
	}
	if (!join_extras && iovar_get("roam_off", &roam_off, sizeof(roam_off)) != 0) {
		roam_off = 0;
	}
	join_extras = with_sae || mfp != 0;
	e_mfp = iovar_int("mfp", mfp);
	e_x = iovar_set("rsnxe", rsnxe, with_sae && h2e ? sizeof(rsnxe) : 0);
	e_ie = iovar_set("wpaie", rsn, with_sae ? sizeof(rsn) : 0);
	e_roam = iovar_int("roam_off", with_sae ? 1 : roam_off);
	printf("wifi: station: \"mfp\" %u: %d, \"rsnxe\": %d, \"wpaie\": %d, \"roam_off\" %u: %d\n", mfp, e_mfp, e_x, e_ie,
	    with_sae ? 1 : roam_off, e_roam);
	return e_mfp != 0 ? e_mfp : with_sae && h2e ? e_x : 0;
}

/*
 * 6 GHz. Its channels are what the firmware says it may use there under the country it keeps to ("chan_info_list":
 * a version, a count, then flags and a chanspec each), looked at as the station starts and again when the country changed.
 * wifi_6g=0: none; 1 (default): what there is; 2: and the country iOS says the phone is in is given to the radio (it then
 * holds for 2.4 and 5 GHz as well).
 */
static struct hakios_sta_channel six[59];
static unsigned six_count;
static char radio_country[2];                   /* the country it keeps to, said only with 6 GHz there */
static volatile uint32_t country_asked;         /* two letters, 0: none waiting */
static volatile uint32_t country_given;         /* the last asked for (a firmware started again is told it again) */

static uint32_t
wifi_6g(void)
{
	uint32_t v = 1;

	PE_parse_boot_argn("wifi_6g", &v, sizeof(v));
	return v;
}

static void
six_learn(void)
{
	const uint32_t size = 8000;
	uint8_t *l, country[12];
	unsigned count, n = 0;
	int err, err_country;

	country_changed = false;
	if (!chip_4398 || wifi_6g() == 0 || (l = kalloc_data(size, Z_WAITOK | Z_ZERO)) == NULL) {
		return;
	}
	bzero(country, sizeof(country));
	err_country = iovar_get("country", country, sizeof(country));
	err = iovar_get("chan_info_list", l, size);
	count = err == 0 ? get16(l, 2) : 0;
	for (unsigned i = 0; i < count && 4 + 8 * (i + 1) <= size && n < sizeof(six) / sizeof(six[0]); i++) {
		const uint32_t is = get32(l, 4 + 8 * i), cs = get32(l, 8 + 8 * i);

		/* (20 MHz ones that this hardware and this country have: WL_CHAN_VALID_HW and _SW) */
		if ((cs & 0xf800) != (CHANSPEC_6G | 0x1000) || (is & 0x3) != 0x3) {
			continue;
		}
		six[n].frequency = (uint16_t)chan_to_freq(cs & 0xff, CHANSPEC_6G);
		six[n].flags = (is & 0x160) ? HAKIOS_STA_CHANNEL_PASSIVE : 0;   /* _PASSIVE, _RESTRICTED, _CLM_RESTRICTED */
		n++;
	}
	six_count = n;
	if (n != 0 && err_country == 0) {
		memcpy(radio_country, country, 2);
	} else {
		bzero(radio_country, sizeof(radio_country));
	}
	kfree_data(l, size);
	printf("wifi: station: \"chan_info_list\": %d, %u entries: %u channels on 6 GHz\n", err, count, n);
}

/* the country iOS says, or the firmware's change of it, taken up: on the station's thread, joined to nothing */
static void
country_look(void)
{
	const uint32_t asked = country_asked;

	if (asked != 0 && sta_phase != HAKIOS_STA_JOINED) {
		uint8_t c[12] = { (uint8_t)asked, (uint8_t)(asked >> 8), 0, 0, 0xff, 0xff, 0xff, 0xff, (uint8_t)asked,
			          (uint8_t)(asked >> 8), 0, 0 };        /* wl_country_t: letters, revision (-1), letters */

		country_asked = 0;
		printf("wifi: station: the phone's country given to the radio: %d\n", iovar_set("country", c, sizeof(c)));
		country_changed = true;
	}
	if (country_changed) {
		six_learn();
	}
}

static bool
sta_country(const char *code)
{
	const uint32_t now = (uint32_t)(uint8_t)code[0] | (uint32_t)(uint8_t)code[1] << 8;

	if (!chip_4398 || wifi_6g() < 2 || code[0] < 'A' || code[0] > 'Z' || code[1] < 'A' || code[1] > 'Z') {
		return false;
	}
	if (now != country_given) {
		country_given = country_asked = now;
	}
	return true;
}

/*
 * Where each name was heard, over all scans (sta_heard holds the last one only, and iOS's scans are mostly of a few
 * channels: the one just before a join was of three, and had not heard the network). The oldest goes first.
 */
#define STA_WHERE_MOST          48
static struct {
	uint8_t ssid[32];
	uint8_t ssid_length;
	uint8_t security;                       /* SEC_* */
	uint16_t frequency;
	uint64_t when;
} sta_where[STA_WHERE_MOST];

static void
sta_where_add(const struct hakios_sta_bss *x)
{
	unsigned at = 0;

	if (x->ssid_length == 0 || x->frequency == 0) {
		return;
	}
	for (unsigned i = 0; i < STA_WHERE_MOST; i++) {
		if (sta_where[i].frequency == x->frequency && sta_where[i].ssid_length == x->ssid_length &&
		    memcmp(sta_where[i].ssid, x->ssid, x->ssid_length) == 0) {
			at = i;
			break;
		}
		if (sta_where[i].when < sta_where[at].when) {
			at = i;
		}
	}
	memcpy(sta_where[at].ssid, x->ssid, sizeof(sta_where[at].ssid));
	sta_where[at].ssid_length = x->ssid_length;
	sta_where[at].frequency = x->frequency;
	sta_where[at].security = bss_security(x);
	sta_where[at].when = mach_absolute_time();
}

/* one access point of an escan's result (a bss_info: control channel at 88 when n_cap at 81, IEs at 116/120) */
static void bss_fill(struct hakios_sta_bss *x, const uint8_t *b, uint32_t blen);

static void
sta_heard_add(const uint8_t *b, uint32_t blen)
{
	struct hakios_sta_bss *x = NULL;
	int16_t rssi = (int16_t)get16(b, 78);
	unsigned i;

	for (i = 0; i < sta_heard_count; i++) {
		if (memcmp(sta_heard[i].bssid, b + 8, 6) == 0) {
			if (rssi <= sta_heard[i].rssi) {
				return;
			}
			x = &sta_heard[i];
			break;
		}
	}
	if (x == NULL) {
		if (sta_heard_count >= STA_HEARD_MOST) {
			return;
		}
		x = &sta_heard[sta_heard_count++];
	}
	bss_fill(x, b, blen);
	sta_where_add(x);
}

/* a bss_info (escan result, WLC_GET_BSS_INFO) as the station's record */
static void
bss_fill(struct hakios_sta_bss *x, const uint8_t *b, uint32_t blen)
{
	uint16_t chanspec = get16(b, 72), ie_off = get16(b, 116);
	uint32_t ie_len = get32(b, 120);

	bzero(x, sizeof(*x));
	memcpy(x->bssid, b + 8, 6);
	x->ssid_length = b[18] > 32 ? 32 : b[18];
	memcpy(x->ssid, b + 19, x->ssid_length);
	x->frequency = (uint16_t)((chanspec & 0xc000) == CHANSPEC_6G ? six_primary(chanspec) :
	    chan_to_freq(b[81] != 0 ? b[88] : (chanspec & 0xff), chanspec & 0xc000));
	x->rssi = (int16_t)get16(b, 78);
	x->beacon_interval = get16(b, 14);
	x->capability = get16(b, 16);
	if (ie_off >= 90 && ie_off <= blen && ie_len <= blen - ie_off && ie_len <= HAKIOS_STA_ELEMENTS_MOST) {
		memcpy(x->elements, b + ie_off, ie_len);
		x->elements_length = (uint16_t)ie_len;
	}
}

/* the network joined, as the chip has it now (WLC_GET_BSS_INFO: a length, then its bss_info); LOCKED: the rings' lock held */
static bool
bss_now(struct hakios_sta_bss *x, bool locked)
{
	static uint8_t buf[2048];               /* (one for the station's thread and en0's poll: used under the lock only) */
	uint32_t blen;
	int err;

	if (!locked) {
		bool ok;

		wl_take();
		ok = bss_now(x, true);
		wl_give();
		return ok;
	}
	bzero(buf, sizeof(buf));
	put32(buf, 0, sizeof(buf));
	err = bcm_ioctl_locked(136, buf, 4, buf, sizeof(buf));
	blen = get32(buf, 4 + 4);
	if (err != 0 || blen < 128 || blen > sizeof(buf) - 4) {
		return false;
	}
	bss_fill(x, buf + 4, blen);
	return true;
}

/* frequency -> a 20 MHz chanspec (2.4 GHz 0x0000, 5 GHz 0xc000, 6 GHz 0x4000; bandwidth 20 0x1000) */
static uint16_t
freq_to_chanspec(unsigned f)
{
	if (f >= 2412 && f <= 2484) {
		return (uint16_t)(0x1000 | (f == 2484 ? 14 : (f - 2407) / 5));
	}
	if (f == 5935 || (f >= 5955 && f <= 7115)) {
		return (uint16_t)(CHANSPEC_6G | 0x1000 | (f == 5935 ? 2 : (f - 5950) / 5));
	}
	return (uint16_t)(0xc000 | 0x1000 | ((f - 5000) / 5 & 0xff));
}

/*
 * The scan parameters' major version, from "scan_ver" (a wl_scan_version_t: version, length, then scan_ver_major, each
 * 16 bits -- read as one 32-bit word it was 0x60001, "version 1, 6 bytes long", 2026-11-23). Google's driver for the
 * 4398 takes 2, 3 or 4: 2 and 3 are one layout (3 names v2's pad ssid_type); 4 puts a scan_type_ext after scan_type, the
 * fields after it 4 bytes on. The escan's own version word is the same number. 2 until "scan_ver" says.
 */
static unsigned scan_major = 2;   /* (declared above, for step 7) */

/* an escan (scan parameters v2, v3 or v4, as scan_major), its results awaited; WHAT NULL: every channel, every network
 * (step 7) */
/*
 * ssid_type 2 (WL_SCAN_INC_RNR, as Google's driver has it): the access points on 6 GHz that those on 2.4 and 5 GHz tell of are
 * looked for as well. Without it a scan of named channels never heard the 6 GHz one that a scan of all did (2026-12-24).
 * kern.hakios.wl_scan_rnr, .wl_scan_six_ms (how long each channel is listened to when 6 GHz ones are among them; 0: the radio's own).
 */
static uint32_t scan_rnr = 2, scan_six_ms;

static int
escan_run(const struct hakios_sta_scan *what)
{
	uint8_t p[8 + 76 + 2 * 64];
	uint8_t *v = p + 8;
	unsigned nch = 0, x = scan_major >= 4 ? 4 : 0, fixed = 72 + x;
	int err;

	bzero(p, sizeof(p));
	put32(p, 0, scan_major);
	put16(p, 4, 1);                 /* start */
	put16(p, 6, 0x1234);
	put16(v, 0, (uint16_t)scan_major);
	if (what != NULL && what->ssid_length != 0 && what->ssid_length <= 32) {
		put32(v, 4, what->ssid_length);
		memcpy(v + 8, what->ssid, what->ssid_length);
	}
	memset(v + 40, 0xff, 6);        /* any BSSID */
	v[46] = 2;                      /* any BSS type */
	v[47] = (uint8_t)scan_rnr;
	put32(v, 48, what != NULL && what->passive ? 1 : 0);
	/* (v4: scan_type_ext at 52, 0) */
	put32(v, 52 + x, 0xffffffffu);
	put32(v, 56 + x, what != NULL && what->dwell_ms && !what->passive ? what->dwell_ms : 0xffffffffu);
	put32(v, 60 + x, what != NULL && what->dwell_ms && what->passive ? what->dwell_ms : 0xffffffffu);
	put32(v, 64 + x, 0xffffffffu);
	for (unsigned i = 0; what != NULL && i < what->frequency_count && i < 64; i++) {
		put16(v, fixed + 2 * nch, freq_to_chanspec(what->frequencies[i]));
		nch++;
		if (what->frequencies[i] >= 5945 && scan_six_ms != 0) {
			put32(v, 60 + x, scan_six_ms);
		}
	}
	put32(v, 68 + x, nch);
	put16(v, 2, (uint16_t)(fixed + 2 * nch));
	wl_take();
	heard_count = 0;
	sta_heard_count = 0;
	sta_collect = sta_heard != NULL;
	escan_done = false;
	escan_status = -1;
	wl_give();
	err = iovar_set("escan", p, 8 + fixed + 2 * nch);
	if (err != 0) {
		sta_collect = false;
		return EIO;
	}
	uint64_t t0 = mach_absolute_time();

	while (!escan_done && micros_since(t0) < 15000000) {
		unsigned n;

		wl_take();
		n = d2h_ctrl_poll();
		wl_give();
		if (n == 0) {
			sleep_ms(5);
		}
	}
	sta_collect = false;
	return escan_done ? (escan_status == 0 ? 0 : EIO) : ETIMEDOUT;
}

/* boot-arg wifi_soft_power=1: the radio never WLC_DOWN (off = out of the network only), a test -- does WLC_DOWN drop the
 * rx buffers we posted (11-10: the firmware ran out of packet ids seconds after every re-join)? */
static int soft_power = -1;

static bool
soft(void)
{
	if (soft_power < 0) {
		uint32_t v = 0;

		PE_parse_boot_argn("wifi_soft_power", &v, sizeof(v));
		soft_power = v != 0;
	}
	return soft_power;
}

static int
sta_power(bool on)
{
	int err;

	if (fw_halted || recovering) {
		return on ? EIO : 0;
	}

	if (on == radio_up) {
		return 0;
	}
	if (!on) {
		sta_leaving = true;
		(void)cmd_int(52, 0);           /* WLC_DISASSOC */
	}
	err = soft() ? 0 : cmd_int(on ? 2 : 3, 1);     /* WLC_UP / WLC_DOWN */
	sta_leaving = false;
	if (err != 0) {
		return EIO;
	}
	radio_up = on;
	sta_phase = on ? HAKIOS_STA_IDLE : HAKIOS_STA_OFF;
	printf("wifi: station: the radio %s\n", on ? "on" : "off");
	return 0;
}

/*
 * kern.hakios.wl_six=1 (a test): iOS is told of the access points on 6 GHz alone, so that it joins there, with WPA3 and the
 * passphrase it keeps -- a WPA2 join hands us only the key made of it, which SAE cannot use; those are refused meanwhile.
 */
static uint32_t only_six;

static int
sta_scan(const struct hakios_sta_scan *what)
{
	int err, was = sta_phase;

	if (fw_halted || recovering) {
		return EIO;
	}
	if (!radio_up) {
		return ENETDOWN;
	}
	if (was == HAKIOS_STA_IDLE) {
		sta_phase = HAKIOS_STA_SCANNING;
	}
	country_look();
	err = escan_run(what);
	country_look();
	if (sta_phase == HAKIOS_STA_SCANNING) {
		sta_phase = was;
	}
	printf("wifi: station: a scan%s%s: %d, %u access points\n", what->ssid_length ? " for a name" : "",
	    what->frequency_count ? " on some channels" : "", err, sta_heard_count);
	if (only_six != 0) {
		unsigned asked = 0, first = 0, last = 0;

		for (unsigned i = 0; i < what->frequency_count; i++) {
			if (what->frequencies[i] >= 5945) {
				first = first == 0 ? what->frequencies[i] : first;
				last = what->frequencies[i];
				asked++;
			}
		}
		printf("wifi: station: wl_six: %u of %u channels asked for are on 6 GHz (%u to %u MHz)\n", asked, what->frequency_count,
		    first, last);
		for (unsigned i = 0; i < sta_heard_count; i++) {
			if (sta_heard[i].frequency >= 5945) {
				printf("wifi: station: wl_six: heard on %u MHz at %d dBm, a name of %u bytes, security %#x\n",
				    sta_heard[i].frequency, sta_heard[i].rssi, sta_heard[i].ssid_length, bss_security(&sta_heard[i]));
			}
		}
	}
	return err;
}

static void
sta_heard_each(void (*each)(const struct hakios_sta_bss *bss, void *context), void *context)
{
	for (unsigned i = 0; i < sta_heard_count; i++) {
		if (only_six != 0 && sta_heard[i].frequency < 5945) {
			continue;
		}
		each(&sta_heard[i], context);
	}
}

/*
 * Out of the network, and the radio down and up again: a new association right after a WLC_DISASSOC made the firmware
 * run out of packet ids ("lb_alloc: hnd_pktid_free_cnt 0") and trap, three times on 11-10 (a wrong passphrase, a second
 * join of the same network); off and on first, the way the radio's switch goes, it joins every time (toggle1).
 */
static void
sta_radio_cycle(void)
{
	sta_leaving = true;
	(void)cmd_int(52, 0);                   /* WLC_DISASSOC */
	for (unsigned i = 0; i < 100 && link_up; i++) {
		wl_take();
		(void)d2h_ctrl_poll();
		wl_give();
		sleep_ms(10);
	}
	if (!soft()) {
		(void)cmd_int(3, 1);            /* WLC_DOWN */
		(void)cmd_int(2, 1);            /* WLC_UP */
	}
	sta_leaving = false;
}

/*
 * The network's best access point on a band (2, 5; 6: on its preferred scanning channels), asked for by name on every channel
 * of that band (~2 s). BEST: filled; false: none.
 * On the station's thread only.
 */
static unsigned sta_channels(struct hakios_sta_channel *c, unsigned most);

static bool
sta_find(const uint8_t *ssid, uint8_t ssid_length, unsigned band, const struct hakios_sta_bss **best)
{
	static struct hakios_sta_scan what;
	static struct hakios_sta_channel c[HAKIOS_STA_CHANNELS_MOST];
	const unsigned n = sta_channels(c, HAKIOS_STA_CHANNELS_MOST);

	bzero(&what, sizeof(what));
	memcpy(what.ssid, ssid, ssid_length);
	what.ssid_length = ssid_length;
	for (unsigned i = 0; i < n; i++) {
		if (band_of_freq(c[i].frequency) == band && (band != 6 || c[i].frequency % 80 == 5975 % 80) && what.frequency_count < sizeof(what.frequencies) / sizeof(what.frequencies[0])) {
			what.frequencies[what.frequency_count++] = c[i].frequency;
		}
	}
	*best = NULL;
	if (escan_run(&what) != 0) {
		return false;
	}
	for (unsigned i = 0; i < sta_heard_count; i++) {
		const struct hakios_sta_bss *x = &sta_heard[i];

		if (band_of_freq(x->frequency) == band && x->ssid_length == ssid_length && memcmp(x->ssid, ssid, ssid_length) == 0 &&
		    (*best == NULL || x->rssi > (*best)->rssi)) {
			*best = x;
		}
	}
	return *best != NULL;
}

static uint32_t join_low;                       /* kern.hakios.wl_low=1: the next join on 2.4 GHz (a test of sta_upgrade) */

static struct hakios_sta_join sta_joined_with;  /* the request the network joined came from (to know a repeat of it) */

#define STA_JOIN_CHANNELS       8               /* (the channels one join names at most) */


/*
 * A join on the channels named: the "join" iovar, as Linux's bcm4398 wl_cfg80211.c (wl_fillup_assoc_params) -- the
 * parameters' version from "join_ver" (0, 1 or 2), the version words left 0 as there. WLC_SET_SSID takes no channels from
 * this firmware (refused at once, 2026-12-21).
 */
static int
sta_join_named(const struct hakios_sta_join *j, bool any_bssid, const uint16_t *cs, uint32_t n)
{
	static int major = -1;
	uint8_t p[80 + 2 * STA_JOIN_CHANNELS];
	uint32_t ssid, scan, assoc, num;
	int err;

	if (major < 0) {
		uint8_t v[8];

		bzero(v, sizeof(v));
		err = iovar_get("join_ver", v, sizeof(v));
		major = err == 0 ? get16(v, 4) : 0;
		printf("wifi: station: \"join_ver\": %d: version %d\n", err, major);
	}
	if (major > 2) {
		return EIO;
	}
	ssid = major == 0 ? 0 : 4;
	scan = ssid + 36;
	assoc = scan + 20 + (major == 0 ? 0 : 4);       /* (at the address: a version and flags before it from 1 on) */
	num = assoc + 8 + (major == 2 ? 4 : 0);
	bzero(p, sizeof(p));
	put32(p, ssid, j->ssid_length);
	memcpy(p + ssid + 4, j->ssid, j->ssid_length);
	put32(p, scan + 4, 80 / 20);                    /* probes a channel, ms listened (active, passive), at home */
	put32(p, scan + 8, 80);
	put32(p, scan + 12, 400);
	put32(p, scan + 16, ~0u);
	if (any_bssid) {
		memset(p + assoc, 0xff, 6);
	} else {
		memcpy(p + assoc, j->bssid, 6);
	}
	put32(p, num, n);
	for (uint32_t i = 0; i < n; i++) {
		put16(p, num + 4 + 2 * i, cs[i]);
	}
	return iovar_set("join", p, num + 4 + 2 * n);
}

/* what the scans heard of a name: SEC_* of its access points together, those of 6 GHz only for WPA3 */
static uint8_t
where_security(const struct hakios_sta_join *j, bool with_sae)
{
	uint8_t is = 0;

	for (unsigned i = 0; i < STA_WHERE_MOST; i++) {
		const uint8_t s = sta_where[i].security;

		if (sta_where[i].frequency != 0 && sta_where[i].ssid_length == j->ssid_length &&
		    memcmp(sta_where[i].ssid, j->ssid, j->ssid_length) == 0 &&
		    (with_sae ? (s & SEC_SAE) != 0 : (s & (SEC_PSK | SEC_PSK_SHA256)) != 0 && band_of_freq(sta_where[i].frequency) != 6)) {
			is |= s;
		}
	}
	return is;
}

static int
join_once(const struct hakios_sta_join *j)
{
	uint8_t pmk[2 + 2 + 256 + 2], params[36 + 12];
	uint16_t named_cs[STA_JOIN_CHANNELS];
	const bool with_sae = j->security == HAKIOS_STA_WPA3_SAE;
	bool psk = j->security == HAKIOS_STA_WPA2_PSK || with_sae, any_bssid = true;    /* (psk: keys to wait for) */
	uint8_t heard_as = 0;
	uint32_t channels = 0;
	int err, result, sae_error = 0;

	sae_not_begun = with_sae;

	if (fw_halted || recovering) {
		return EIO;
	}
	if (only_six != 0 && !with_sae) {
		printf("wifi: station: wl_six: a join without WPA3 refused\n");
		return ENOENT;
	}
	if (!radio_up) {
		return ENETDOWN;
	}
	if (j->ssid_length == 0 || j->ssid_length > 32) {
		return EINVAL;
	}
	/* the network we are on, asked for again with the same key (the standing request at every power-on, wifid's own
	 * join of it): nothing to do -- leaving and joining again is what made the firmware trap (toggle1) */
	if (sta_phase == HAKIOS_STA_JOINED && link_up && keyed && memcmp(j, &sta_joined_with, sizeof(*j)) == 0) {
		printf("wifi: station: join of the network we are on, with the same key: nothing to do\n");
		return 0;
	}
	if (sta_phase == HAKIOS_STA_JOINED || link_up) {
		sta_radio_cycle();
	}
	sta_phase = HAKIOS_STA_JOINING;
	bzero(&sta_bss, sizeof(sta_bss));
	memcpy(sta_bss.ssid, j->ssid, j->ssid_length);
	sta_bss.ssid_length = j->ssid_length;
	for (unsigned i = 0; i < 6; i++) {
		any_bssid = any_bssid && j->bssid[i] == 0;
	}
	if (psk) {
		heard_as = where_security(j, with_sae);
	}
	if (with_sae && heard_as == 0) {
		const struct hakios_sta_bss *best;

		(void)(sta_find(j->ssid, j->ssid_length, 5, &best) || sta_find(j->ssid, j->ssid_length, 2, &best) ||
		    (six_count != 0 && sta_find(j->ssid, j->ssid_length, 6, &best)));
		if ((heard_as = where_security(j, true)) == 0) {
			printf("wifi: station: join with WPA3: no access point of that name does it\n");
			sta_phase = HAKIOS_STA_IDLE;
			sta_last_error = ENOENT;
			return ENOENT;
		}
	}
	const bool h2e = with_sae && (heard_as & SEC_H2E) != 0;
	const bool sha256 = psk && !with_sae && (heard_as & (SEC_PSK | SEC_PSK_SHA256)) == SEC_PSK_SHA256;

	err = join_extras_set(with_sae, h2e, with_sae ? 2 : sha256 || (psk && (heard_as & SEC_MFP_REQUIRED)) ? 1 : 0);
	err = err | iovar_int("wpa_auth", with_sae ? WPA3_AUTH_SAE : sha256 ? WPA2_AUTH_PSK_SHA256 : psk ? WPA2_AUTH_PSK : 0) |
	    iovar_int("auth", with_sae ? 3 : 0) | iovar_int("wsec", psk ? 4 : 0) | iovar_int("sup_wpa", psk ? 1 : 0);
	if (err == 0 && psk && !with_sae) {
		/*
		 * WLC_SET_WSEC_PMK (wsec_pmk_t: key_len, flags, key): the passphrase with WSEC_PASSPHRASE (1: the firmware
		 * hashes it with the SSID), or a PMK as its 32 raw bytes with flags 0 -- what bcmdhd's wl_cfg80211 does with
		 * the PMK a supplicant hands it. wifid joins from Settings with the PMK it derived (32 bytes, "kind 6"): this
		 * driver sent it as 64 hex digits WITH flag 1, so the firmware hashed the digits as if they were a passphrase,
		 * got another key, and the handshake failed -- "incorrect password" for the right one (the tester, 11-11).
		 */
		bzero(pmk, sizeof(pmk));
		if (j->passphrase_length >= 8 && j->passphrase_length <= 63) {
			put16(pmk, 0, j->passphrase_length);
			put16(pmk, 2, 1);               /* WSEC_PASSPHRASE */
			memcpy(pmk + 4, j->passphrase, j->passphrase_length);
		} else {
			put16(pmk, 0, 32);
			put16(pmk, 2, 0);
			memcpy(pmk + 4, j->pmk, 32);
		}
		err = bcm_ioctl(268, pmk, sizeof(pmk), NULL, sizeof(pmk));
		bzero(pmk, sizeof(pmk));
		wl_take();
		bzero(mb.ioctl_req, IOCTL_MAX);
		wl_give();
	}
	if (err != 0) {
		sta_phase = HAKIOS_STA_IDLE;
		sta_last_error = EIO;
		return EIO;
	}
	bzero(params, sizeof(params));
	put32(params, 0, j->ssid_length);
	memcpy(params + 4, j->ssid, j->ssid_length);
	if (any_bssid) {
		memset(params + 36, 0xff, 6);
	} else {
		memcpy(params + 36, j->bssid, 6);
	}
	/*
	 * Heard on 2.4 GHz only so far (iOS scans a few channels at a time): its 5 GHz side looked for first, or the channels
	 * named below would keep the join from ever finding it.
	 */
	const struct hakios_sta_bss *test_low = NULL;
	if (any_bssid && join_low != 0 && !with_sae) {
		join_low = 0;
		if (sta_find(j->ssid, j->ssid_length, 2, &test_low)) {
			named_cs[channels++] = freq_to_chanspec(test_low->frequency);
		}
		printf("wifi: station: test: 2.4 GHz %s\n", test_low != NULL ? "heard: joined there" : "not heard under this name");
	} else if (any_bssid) {
		const struct hakios_sta_bss *best;
		bool low = false, high = false;

		for (unsigned i = 0; i < STA_WHERE_MOST; i++) {
			if (sta_where[i].frequency != 0 && sta_where[i].ssid_length == j->ssid_length &&
			    memcmp(sta_where[i].ssid, j->ssid, j->ssid_length) == 0) {
				low = low || sta_where[i].frequency < 5000;
				high = high || (sta_where[i].frequency >= 5000 && (with_sae || band_of_freq(sta_where[i].frequency) != 6));
			}
		}
		if (low && !high) {
			(void)sta_find(j->ssid, j->ssid_length, 5, &best);       /* (what it hears goes to sta_where) */
		}
	}
	/*
	 * wl_assoc_params_t after the name: the address, bssid_cnt (16 bits, 0), chanspec_num (0: every channel). The channels
	 * the scans heard this name on: without them the firmware searches every channel first (5.7 s before the
	 * authentication, 2026-12-21). Not found there: once more, on every channel.
	 */
	for (unsigned i = 0; test_low == NULL && i < STA_WHERE_MOST && channels < STA_JOIN_CHANNELS; i++) {
		uint16_t cs = freq_to_chanspec(sta_where[i].frequency);
		bool named = false;

		if (sta_where[i].frequency == 0 || sta_where[i].ssid_length != j->ssid_length ||
		    memcmp(sta_where[i].ssid, j->ssid, j->ssid_length) != 0) {
			continue;
		}
		/* (WPA3: where it does that, the way it is going to be done; 6 GHz has nothing else, and only by hash-to-element) */
		if (with_sae ? (sta_where[i].security & (h2e ? SEC_SAE | SEC_H2E : SEC_SAE)) != (h2e ? SEC_SAE | SEC_H2E : SEC_SAE) ||
		    (!h2e && band_of_freq(sta_where[i].frequency) == 6) : band_of_freq(sta_where[i].frequency) == 6) {
			continue;
		}
		for (uint32_t k = 0; k < channels; k++) {
			named = named || named_cs[k] == cs;
		}
		if (!named) {
			named_cs[channels++] = cs;
		}
	}
again:
	wl_take();
	join_status = -1;
	psk_status = -1;
	link_up = keyed = false;
	sae_heard.start = false;
	sae_heard.r = sae_heard.w;
	wl_give();
	sae_phase = SAE_WAITS;
	uint64_t t0 = mach_absolute_time();

	if (channels != 0 && (err = sta_join_named(j, any_bssid, named_cs, channels)) != 0) {
		printf("wifi: station: join: \"join\" on %u channels refused (%d): every channel\n", channels, err);
		channels = 0;
	}
	if (channels == 0) {
		err = bcm_ioctl(26, params, sizeof(params), NULL, sizeof(params));     /* WLC_SET_SSID */
	}
	if (err != 0) {
		sta_phase = HAKIOS_STA_IDLE;
		sta_last_error = EIO;
		return EIO;
	}
	/* until the keys are set (or, open, the link is up), the join fails, or 20 s */
	while (micros_since(t0) < 20000000) {
		unsigned n;

		wl_take();
		n = d2h_ctrl_poll();
		wl_give();
		if ((psk && keyed) || (!psk && link_up && join_status == 0) || join_status > 0) {
			break;
		}
		if (with_sae) {
			if ((sae_error = sae_step(j, h2e)) != 0) {
				break;
			}
			if (sae_phase != SAE_WAITS) {
				sae_not_begun = false;
			} else if (micros_since(t0) > 12000000) {
				break;                  /* (the firmware never asked for the exchange) */
			}
		}
		/* the supplicant gave up (PSK_SUP 7 timeout, 8 failed -- reason 14: the access point deauthenticated us): over
		 * now, not after the firmware's own retries -- at the second retry with a wrong passphrase it ran out of packet
		 * ids ("lb_alloc: hnd_pktid_free_cnt 0") and trapped (rejoin2) */
		if (psk && psk_status >= 7) {
			break;
		}
		if (n == 0) {
			sleep_ms(5);
		}
	}
	if (channels != 0 && !link_up && psk_status < 7 && join_status > 0 && (!with_sae || sae_not_begun)) {
		printf("wifi: station: join: not found on the %u channels it was heard on (status %d): every channel now\n", channels,
		    join_status);
		channels = 0;
		goto again;
	}
	if ((psk && keyed) || (!psk && link_up && join_status == 0)) {
		result = 0;
	} else if (sae_error != 0) {
		result = sae_error;
	} else if (join_status == 2) {
		result = ENOENT;
	} else if (join_status == 0 && psk && !with_sae && !keyed) {
		result = EAUTH;                 /* associated, the 4-way handshake never ended: the passphrase */
	} else if (join_status == 3 || join_status < 0) {
		result = ETIMEDOUT;
	} else {
		result = EIO;
	}
	memset_s(&sae, sizeof(sae), 0, sizeof(sae));
	if (result != 0) {
		sta_radio_cycle();              /* (out, and the radio fresh for whatever is joined next) */
		sta_phase = HAKIOS_STA_IDLE;
		sta_last_error = result;
		bzero(&sta_joined_with, sizeof(sta_joined_with));
	} else {
		sta_joined_with = *j;
		uint8_t bssid[6];

		bzero(bssid, sizeof(bssid));
		(void)bcm_ioctl(23, NULL, 0, bssid, 6); /* WLC_GET_BSSID */
		memcpy(sta_bss.bssid, bssid, 6);
		for (unsigned i = 0; i < sta_heard_count; i++) {
			if (memcmp(sta_heard[i].bssid, bssid, 6) == 0) {
				sta_bss = sta_heard[i];
				break;
			}
		}
		/* the network as the chip has it (WLC_GET_BSS_INFO: channel, signal, beacon, IEs) -- a join at the start comes
		 * before any scan of the station's, and wifid and configd read them (sta3: CHANNEL 858992977, RSSI 0) */
		{
			static struct hakios_sta_bss now;

			if (bss_now(&now, false)) {
				sta_bss = now;
			}
		}
		if (sta_bss.frequency == 0) {
			uint32_t cs = 0;

			if (iovar_get("chanspec", &cs, sizeof(cs)) == 0 && cs != 0) {
				unsigned centre = cs & 0xff, sb = (cs >> 8) & 7, bw = cs & 0x3800, ch = centre;

				ch = bw == 0x1800 ? centre - 2 + 4 * sb : bw == 0x2000 ? centre - 6 + 4 * sb : bw == 0x2800 ? centre - 14 +
				    4 * sb : centre;
				sta_bss.frequency = (uint16_t)chan_to_freq(ch, cs & 0xc000);
			}
		}

		sta_last_error = 0;
		sta_security = j->security;
		sta_phase = HAKIOS_STA_JOINED;
	}
	printf("wifi: station: join (%s, a name of %u bytes, %u channels named) after %llu ms: %d (set SSID %d, link %s, "
	    "supplicant %d); %u MHz, %d dBm\n", with_sae ? "WPA3 SAE" : sha256 ? "WPA2-PSK-SHA256" : psk ? "WPA2-PSK" : "open", j->ssid_length, channels, micros_since(t0) / 1000, result, join_status,
	    link_up ? "up" : "down", psk_status, sta_bss.frequency, sta_bss.rssi);
	return result;
}

/*
 * WPA3 that never got as far as trying the passphrase -- no access point heard that does it, or the firmware refused or never
 * asked for the exchange -- is done with WPA2 where Darwin allows it (a network of both kinds). Never after the exchange
 * began: whoever can break that must not get the weaker one for it.
 */
static int
sta_join(const struct hakios_sta_join *j)
{
	static struct hakios_sta_join weaker;
	int err = join_once(j);

	if (err == 0 || j->security != HAKIOS_STA_WPA3_SAE || !sae_not_begun || !j->wpa2_too || fw_halted || recovering || !radio_up) {
		return err;
	}
	printf("wifi: station: join with WPA3 not begun (%d): with WPA2, which the network has too\n", err);
	weaker = *j;
	weaker.security = HAKIOS_STA_WPA2_PSK;
	err = join_once(&weaker);
	memset_s(&weaker, sizeof(weaker), 0, sizeof(weaker));
	if (err == 0) {
		sta_joined_with = *j;           /* (asked for again it is this request) */
	}
	return err;
}

static int
sta_leave(void)
{
	if (fw_halted || recovering) {
		return 0;
	}
	sta_radio_cycle();                      /* (out, the radio down and up: the next join comes after a fresh start) */
	bzero(&sta_joined_with, sizeof(sta_joined_with));
	if (radio_up) {
		sta_phase = HAKIOS_STA_IDLE;
	}
	printf("wifi: station: left the network\n");
	return 0;
}

static int sta_noise;                   /* dBm; 0: not known */
static uint32_t sta_tx_kbps;

/*
 * How the network joined is heard now (sta.c asks every few seconds; wifid draws the status bar's bars from what it is told,
 * and was told once, at the join, with 0 dBm: no bars, 2026-12-22). The 4398 answers 0 to WLC_GET_RSSI and in its bss_info; its
 * signal per antenna (phy_rssi_ant: version, count, a signed byte each) and its SNR are there.
 */
/*
 * Joined on 2.4 GHz although the network may be on 5 GHz too (near again, or that side was off at the join): looked for after
 * 30 s, then less and less often, up to every 15 minutes, and moved to (WLC_REASSOC: the same key, the firmware's own
 * handshake; EV_ROAM or EV_BSSID says so) when heard at -70 dBm or better. A signal weak on 5 GHz is left alone.
 */
static void
sta_upgrade(void)
{
	static uint64_t looked_at;
	static uint32_t wait_s;
	static uint8_t for_bssid[6];
	const struct hakios_sta_bss *best;
	uint8_t p[14];
	int err;

	if (sta_bss.frequency == 0 || sta_bss.frequency >= 5000 || sta_security == HAKIOS_STA_WPA3_SAE) {
		return;                                 /* (WPA3: another access point wants an exchange of its own) */
	}
	for (unsigned i = 0; i < 6; i++) {
		if (sta_joined_with.bssid[i] != 0) {
			return;                         /* (this access point and no other was asked for) */
		}
	}
	if (memcmp(for_bssid, sta_bss.bssid, 6) != 0) {
		memcpy(for_bssid, sta_bss.bssid, 6);
		looked_at = mach_absolute_time();
		wait_s = 30;
		return;
	}
	if (micros_since(looked_at) < wait_s * 1000000ull) {
		return;
	}
	wait_s = wait_s < 450 ? wait_s * 2 : 900;
	if (!sta_find(sta_bss.ssid, sta_bss.ssid_length, 5, &best) || best->rssi < -70) {
		looked_at = mach_absolute_time();
		return;
	}
	looked_at = mach_absolute_time();
	bzero(p, sizeof(p));
	memcpy(p, best->bssid, 6);              /* wl_assoc_params: address, count of addresses (0), channels, each */
	put32(p, 8, 1);
	put16(p, 12, freq_to_chanspec(best->frequency));
	err = bcm_ioctl(53, p, sizeof(p), NULL, sizeof(p));     /* WLC_REASSOC */
	printf("wifi: station: on %u MHz; heard on %u MHz at %d dBm: moving there: %d\n", sta_bss.frequency, best->frequency,
	    best->rssi, err);
}

static bool
sta_quality(void)
{
	struct {
		uint32_t version, count;
		int8_t each[8];
	} ant = { 0 };
	int32_t snr = 0, best = 0, rate = 0;
	const int before = sta_bss.rssi;
	const uint32_t rate_before = sta_tx_kbps;

	if (fw_halted || recovering || sta_phase != HAKIOS_STA_JOINED) {
		return false;
	}
	if (iovar_get("phy_rssi_ant", &ant, sizeof(ant)) == 0) {
		for (unsigned i = 0; i < ant.count && i < 8; i++) {
			if (ant.each[i] < 0 && (best == 0 || ant.each[i] > best)) {
				best = ant.each[i];
			}
		}
	}
	if (best < 0) {
		sta_bss.rssi = (int16_t)best;
		if (iovar_get("snr", &snr, sizeof(snr)) == 0 && snr > 0 && snr < 100) {
			sta_noise = best - snr;
		}
	}
	if (bcm_ioctl(12, NULL, 0, &rate, sizeof(rate)) == 0 && rate > 0) {      /* WLC_GET_RATE: in 500 kbit/s */
		sta_tx_kbps = (uint32_t)rate * 500;
	}
	sta_upgrade();
	return sta_bss.rssi != before || sta_tx_kbps != rate_before;
}

static void
sta_state(struct hakios_sta_state *st)
{
	st->phase = (enum hakios_sta_phase)sta_phase;
	st->bss = sta_bss;
	st->noise = (int16_t)sta_noise;
	st->tx_kbps = sta_tx_kbps;
	st->last_error = sta_last_error;
	st->security = sta_security;
	memcpy(st->country, radio_country, sizeof(st->country));
}

/* the channels: 2.4 GHz 1-13; 5 GHz 36-64 (52-64 radar), 100-144 (radar), 149-165 -- the EU's (the CLM decides what it sends) */
static unsigned
sta_channels(struct hakios_sta_channel *c, unsigned most)
{
	static const uint8_t five[] = { 36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140,
		                        144, 149, 153, 157, 161, 165 };
	unsigned n = 0;

	for (unsigned ch = 1; ch <= 13 && n < most; ch++, n++) {
		c[n].frequency = (uint16_t)(2407 + 5 * ch);
		c[n].flags = 0;
	}
	for (unsigned i = 0; i < sizeof(five) && n < most; i++, n++) {
		c[n].frequency = (uint16_t)(5000 + 5 * five[i]);
		c[n].flags = five[i] >= 52 && five[i] <= 144 ? HAKIOS_STA_CHANNEL_PASSIVE | HAKIOS_STA_CHANNEL_RADAR : 0;
	}
	for (unsigned i = 0; i < six_count && n < most; i++, n++) {
		c[n] = six[i];
	}
	return n;
}

static struct hakios_sta_ops sta_ops_bcm = {
	.power = sta_power,
	.scan = sta_scan,
	.heard = sta_heard_each,
	.join = sta_join,
	.leave = sta_leave,
	.state = sta_state,
	.channels = sta_channels,
	.quality = sta_quality,
	.country = sta_country,
};

/* the firmware halted (mb_data_check, the rings' lock held): the link down, the station's radio off */
static void
fw_halt_said(void)
{
	link_up = keyed = false;
	en0_link_update();
	if (sta_phase == HAKIOS_STA_JOINED) {
		hakios_sta_lost(EIO);
	}
	sta_phase = HAKIOS_STA_OFF;
	radio_up = false;
}

/*
 * The chip's function-level reset (dhd_pcie.c's dhd_bus_perform_flr): before its power goes, always -- "F0 FLR is must before
 * pulling WL_REG_ON low" (Google's dhd_pcie_linux.c). Without it a halted chip whose other half (Bluetooth) stays powered came
 * back with all its domains up and its memory unreadable, or no configuration space at all, and one halt cost the Wi-Fi
 * until the next boot (2026-12-22).
 */
static void
bcm_flr(void)
{
	uint32_t id = rd(cfg, 0), v = 0;
	int i;

	if ((id & 0xffff) != 0x14e4) {
		printf("wifi: reset: the chip does not answer (0x%08x)\n", id);
		return;
	}
	if ((rd(cfg, 0x88) & (1u << 13)) == 0) {
		wr(cfg, 0xb4, rd(cfg, 0xb4) | 1u << 15);        /* (device control: initiate FLR; kept set as bcmdhd does) */
		sleep_ms(100);
	}
	wr(cfg, 0xb4, rd(cfg, 0xb4) & ~(1u << 15));
	for (i = 0; i < 100 && ((v = rd(cfg, 0x88)) & (1u << 13)) != 0; i++) {
		sleep_ms(1);
	}
	printf("wifi: reset: the function reset: %s (0x88: 0x%08x after %d ms)\n", (v & (1u << 13)) ? "NOT over" : "done", v, i);
}

/*
 * RECOVERY (11-11, TODO 35f): the firmware has halted -- it traps a few seconds after ANY failed WPA handshake (a wrong
 * passphrase: its own supplicant's failure path runs out of packet ids), and nothing else brings it back. As Android's
 * driver does after a trap: the chip's power off and on and its link again (akita_pcie_restart), steps 1 to 7 from
 * scratch (the firmware, the rings -- the same memory again --, the blobs, the events, the radio), en0 carrying again
 * (the same interface: Darwin's network stack never sees it go), the station's radio on -- which joins the standing
 * network again (hakios.sta.c: the last network asked for, or fw/network's). A wrong passphrase costs a few seconds,
 * not the Wi-Fi until the next boot. At most recover_max times in 5 minutes (wifi_recover=N; 0: none).
 */
static void
bcm_recover(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	static uint64_t window_start;
	static unsigned in_window, total;
	uint64_t t0 = mach_absolute_time();
	bool ok;

	if (micros_since(window_start) > 300000000ull || window_start == 0) {
		window_start = t0;
		in_window = 0;
	}
	if (in_window >= recover_max) {
		printf("wifi: recovery: %u already in 5 minutes: the firmware stays halted (Wi-Fi off until the next boot)\n",
		    in_window);
		return;
	}
	in_window++;
	total++;
	printf("wifi: recovery %u: the firmware halted -- the chip started again from scratch\n", total);

	/* en0 quiet: nothing polled or sent; the link down (Darwin was told: fw_halt_said) */
	lck_mtx_lock(wl_lock);
	en0_live = false;
	link_up = keyed = false;
	lck_mtx_unlock(wl_lock);
	/* the station's call under way (the failed join that brought this on) let finish: it fails at once now */
	for (unsigned i = 0; i < 200 && hakios_sta_busy(); i++) {
		sleep_ms(100);
	}

	/*
	 * The function's reset first (bcm_flr), then the power. Should the chip not come out of it, again, off for longer.
	 */
	static const uint16_t off_ms[] = { 100, 500, 1500, 3000 };

	ok = false;
	for (unsigned attempt = 0; attempt < sizeof(off_ms) / sizeof(off_ms[0]) && !ok; attempt++) {
		if (attempt != 0) {
			printf("wifi: recovery %u: try %u\n", total, attempt + 1);
		}
		bcm_flr();
		ok = akita_pcie_restart(off_ms[attempt]);
		if (ok) {
			lck_mtx_lock(wl_lock);
			bzero(&mb, sizeof(mb));
			bzero(&info, sizeof(info));
			rx_unrung = 0;
			trap_data = NULL;
			console_forget = true;
			tx.state = 0;
			tx.w = tx.r = 0;
			tx.outstanding = 0;
			bzero(tx.busy, sizeof(tx.busy));
			tx_queue_forget();
			fw_halted = false;
			lck_mtx_unlock(wl_lock);
			bar0_win = rd(cfg, CFG_BAR0_WIN);
			bar2_win = ~0u;                 /* (unknown after the reset: set at the next access) */
			ok = bcm_steps();
		}
		if (ok) {
			en0_attach();                   /* (en0 there already: the flow ring and send buffers again, en0_live) */
			ok = en0_live;
		}
	}
	if (!ok) {
		fw_halted = true;
		recovering = false;
		printf("wifi: recovery %u FAILED after %llu ms: Wi-Fi stays off until the next boot\n", total, micros_since(t0) / 1000);
		return;
	}
	country_asked = country_given;
	country_changed = true;
	bzero(&sta_joined_with, sizeof(sta_joined_with));       /* (the next join is a fresh one, not "the same again") */
	radio_up = true;                        /* (WLC_UP at step 7) */
	sta_phase = HAKIOS_STA_IDLE;
	recovering = false;
	printf("wifi: recovery %u: the firmware runs again after %llu ms; the station's radio %s\n", total, micros_since(t0) / 1000,
	    hakios_sta_powered() ? "on: the standing network joined again" : "left off (Darwin has it off)");
	if (hakios_sta_powered()) {
		(void)hakios_sta_ask_power(true);
	} else {
		(void)sta_power(false);
	}
}

/* the link's events, under the rings' lock (event_handle): a network joined and lost by itself is said */
static void
sta_link_check(void)
{
	if (sta_phase == HAKIOS_STA_JOINED && !sta_leaving && (!link_up || !keyed)) {
		sta_phase = radio_up ? HAKIOS_STA_IDLE : HAKIOS_STA_OFF;
		sta_last_error = ECONNRESET;
		printf("wifi: station: the network is lost (link %s, keys %s)\n", link_up ? "up" : "down", keyed ? "set" : "not set");
		hakios_sta_lost(ECONNRESET);
	}
}

/* step 8, after en0: the station attached (Darwin's Wi-Fi side can ask from now on), the network of fw/network joined
 * through it as a standing request -- again whenever the radio comes back on -- as redwood's join_given does */
static void
station_start(void)
{
	static struct hakios_sta_join what;
	unsigned name_len = sizeof(what.ssid), pass_len = sizeof(what.passphrase);
	struct hakios_sta_state *st;
	int err;

	if ((sta_heard = kalloc_data(STA_HEARD_MOST * sizeof(*sta_heard), Z_WAITOK | Z_ZERO)) == NULL) {
		printf("wifi: 8: no memory for what a scan hears: no station\n");
		return;
	}
	radio_up = true;                        /* (WLC_UP at step 7) */
	sta_phase = HAKIOS_STA_IDLE;
	memcpy(sta_ops_bcm.address, tx.address, 6);
	{
		static char cap[1024];
		int got = iovar_get("cap", cap, sizeof(cap) - 1);

		sta_ops_bcm.wpa3 = got == 0 && strnstr(cap, "extsae", sizeof(cap)) != NULL && strnstr(cap, "mfp", sizeof(cap)) != NULL;
		printf("wifi: 8: WPA3 (\"extsae\" and \"mfp\" in \"cap\"): %s (%d)\n", sta_ops_bcm.wpa3 ? "yes" : "no", got);
	}
	six_learn();
	hakios_sta_attach(&sta_ops_bcm);
	printf("wifi: 8: the station attached: Darwin's Wi-Fi side (wifid, Settings) can ask for scans and networks\n");
	bzero(&what, sizeof(what));
	if (!network_file(what.ssid, &name_len, what.passphrase, &pass_len)) {
		return;
	}
	what.ssid_length = (uint8_t)name_len;
	what.passphrase_length = (uint8_t)pass_len;
	what.security = HAKIOS_STA_WPA2_PSK;
	err = hakios_sta_ask_join_standing(&what);
	bzero(&what, sizeof(what));
	for (unsigned waited = 0; err == 0 && hakios_sta_busy() && waited < 300; waited++) {
		sleep_ms(100);
	}
	if ((st = kalloc_data(sizeof(*st), Z_WAITOK | Z_ZERO)) != NULL) {
		hakios_sta_state(st);
		printf("wifi: 8: the network of fw/network %s (%d, %d)\n", st->phase == HAKIOS_STA_JOINED ? "IS JOINED" :
		    "is NOT joined", err, st->last_error);
		kfree_data(st, sizeof(*st));
	}
	rx_say();
}

/* steps 1 to 7: the chip's cores, its ARM halted, the firmware and calibration written, the ARM let go, the rings, the
 * first ioctls and blobs, the events and the radio -- at the start, and again after a recovery (bcm_recover) */
static bool
bcm_steps(void)
{
	struct core *arm, *pcie;
	const uint8_t *fw, *nv;
	uint64_t fw_size = 0, nv_size = 0;
	uint8_t *vars = NULL;
	uint32_t vars_len = 0, vars_alloc = 0, token = 0, top, shared = 0;

	if (!announce(1, "reads: the chip's cores (enumeration ROM)")) {
		return false;
	}
	printf("wifi: 1: chipcommon id 0x%08x; PCIe core: power control 0x%08x, completion timeout 0x%08x\n",
	    bp_rd(CC_BASE + CC_CHIPID), pcie_rd(PCIE_POWER_CONTROL), pcie_rd(PCIE_CPL_TO_CTRL));
	/* the Pixel 8's BCM4398: interconnect type 6 (NCI), its cores listed by nci_scan; nothing further yet */
	if (((bp_rd(CC_BASE + CC_CHIPID) >> 28) & 0xf) == 6) {
		nci_scan();
		if (!bcm4398_step2()) {
			return false;
		}
		chip_4398 = true;
		FW_NAME = FW_NAME_4398;
		NVRAM_NAME = NVRAM_NAME_4398;
		arm = core_find(CORE_ARM_CA7);
		pcie = core_find(CORE_PCIE2);
		if (bar2 == NULL) {
			bar2 = (volatile uint8_t *)ml_io_map_unmappable(akita_pcie_bar(2), BAR2_SIZE, VM_WIMG_IO);
		}
		wr(cfg, CFG_BAR1_WIN, 0);
		bar2_win = 0;
		/* (Google's dhdpcie_init_shared_addr: the last word of RAM zeroed, where the firmware will say where its
		 * shared area is) */
		top = ram_base + ram_size - 4;
		mem_wr(top, 0);
		printf("wifi: 2: the top word 0x%08x: 0x%08x; address 0: 0x%08x\n", top, mem_rd(top), mem_rd(0));
		goto step3;
	}
	if (!erom_scan()) {
		printf("wifi: 1: no cores: stopped\n");
		return false;
	}
	arm = core_find(CORE_ARM_CR4);
	pcie = core_find(CORE_PCIE2);
	if (arm == NULL || pcie == NULL) {
		printf("wifi: 1: no %s core: stopped (an ARM CA7 or sysmem chip is not what Google's driver says the 4383 "
		    "is)\n", arm == NULL ? "ARM CR4" : "PCIe2");
		return false;
	}
	printf("wifi: 1: PCIe core revision %u (Android: buscorerev 77)\n", pcie->rev);

	/* (the ARM's registers only after its domain is powered and the completion timeout is on: step 2) */
	if (!announce(2, "writes: completion timeout on, the ARM's backplane powered, the ARM halted, its memory sized")) {
		return false;
	}
	wr(cfg, CFG_INT_MASK, CFG_INT_MASK_CTO | CFG_INT_MASK_SERR);
	pcie_wr(PCIE_CPL_TO_CTRL, CTO_CTRL_ANDROID);
	{
		uint32_t r = pcie_rd(PCIE_POWER_CONTROL);
		unsigned i;

		if ((r & (SRPWR_ARM_DOMAIN << SRPWR_REQ_SHIFT)) == 0) {
			pcie_wr(PCIE_POWER_CONTROL, r | (SRPWR_ARM_DOMAIN << SRPWR_REQ_SHIFT));
		}
		for (i = 0; i < 1000 && !(pcie_rd(PCIE_POWER_CONTROL) & (SRPWR_ARM_DOMAIN << SRPWR_STATUS_SHIFT)); i++) {
			delay(10);
		}
		printf("wifi: 2: power control 0x%08x -> 0x%08x%s; completion timeout 0x%08x\n", r,
		    pcie_rd(PCIE_POWER_CONTROL), i == 1000 ? " (the ARM domain did NOT come on)" : "",
		    pcie_rd(PCIE_CPL_TO_CTRL));
	}
	bp_wr(CC_BASE + CC_BL_SCRATCH_TO_BL, 0);
	bp_wr(CC_BASE + CC_BL_SCRATCH_FROM_BL, 0);
	pcie_wr(PCIE_CONFIG_IND_ADDR, 0x4e0);   /* (Google's attach writes this word of the core's config back) */
	pcie_wr(PCIE_CONFIG_IND_DATA, pcie_rd(PCIE_CONFIG_IND_DATA));

	if (bar2 == NULL) {                     /* (mapped once: a recovery finds the same place) */
		bar2 = (volatile uint8_t *)ml_io_map_unmappable(akita_pcie_bar(2), BAR2_SIZE, VM_WIMG_IO);
	}
	wr(cfg, CFG_BAR1_WIN, 0);
	bar2_win = 0;
	core_say(arm, "as found");
	core_reset(arm, SICF_CPUHALT, SICF_CPUHALT);
	core_say(arm, "halted");
	ram_base = RAM_BASE_4383;
	ram_size = cr4_ram_size(arm);
	if (ram_size == 0 || ram_size > 0x800000) {
		printf("wifi: 2: a memory of %u bytes cannot be: stopped\n", ram_size);
		return false;
	}
	printf("wifi: 2: memory 0x%x - 0x%x (Android: 2228224 bytes at 0x6e0000)\n", ram_base, ram_base + ram_size);
	top = ram_base + ram_size - 4;
	mem_wr(top, 0);
	printf("wifi: 2: the top word 0x%08x: 0x%08x; address 0: 0x%08x\n", top, mem_rd(top), mem_rd(0));

step3:
	if (!announce(3, "writes: the firmware, the calibration with its token, random bytes, the reset vector")) {
		return false;
	}
	fw = hakios_image_file("fw", FW_NAME, &fw_size, NULL);
	nv = hakios_image_file("fw", NVRAM_NAME, &nv_size, NULL);
	if (fw == NULL || nv == NULL) {
		printf("wifi: 3: fw/%s or fw/%s not in the small image (fw-wifi/ of the build): stopped\n", FW_NAME,
		    NVRAM_NAME);
		return false;
	}
	if (fw_size < 64 || fw_size + nv_size + 0x10000 > ram_size) {
		printf("wifi: 3: fw/%s (%llu bytes) and fw/%s (%llu) do not fit a memory of %u bytes: stopped\n", FW_NAME,
		    fw_size, NVRAM_NAME, nv_size, ram_size);
		return false;
	}
	{
		uint64_t t0 = mach_absolute_time();
		uint32_t bad;

		mem_write(ram_base, fw, (uint32_t)fw_size);
		printf("wifi: 3: fw/%s: %llu bytes to 0x%x in %llu us\n", FW_NAME, fw_size, ram_base, micros_since(t0));
		t0 = mach_absolute_time();
		bad = mem_compare(ram_base, fw, (uint32_t)fw_size, "firmware");
		printf("wifi: 3: read back in %llu us: %u words differ\n", micros_since(t0), bad);
		if (bad) {
			printf("wifi: 3: stopped\n");
			return false;
		}
	}
	vars_len = nvram_vars(nv, nv_size, &vars, &vars_alloc);
	if (vars_len == 0 || vars_len > 0x10000) {
		printf("wifi: 3: the calibration came to %u bytes: stopped\n", vars_len);
		return false;
	}
	{
		uint32_t varaddr = top - vars_len, words = vars_len / 4, rnd_addr, bad;
		uint8_t rnd[RNG_BYTES];

		mem_write(varaddr, vars, vars_len);
		bad = mem_compare(varaddr, vars, vars_len, "calibration");
		token = (~words << 16) | (words & 0xffff);
		mem_wr(top, token);
		printf("wifi: 3: fw/%s: %llu bytes of text, %u as the firmware wants them, at 0x%x; token 0x%08x (read back "
		    "0x%08x)%s (Android: 11716, 0xf48e0b71)\n", NVRAM_NAME, nv_size, vars_len, varaddr, token, mem_rd(top),
		    bad ? " -- DIFFERS" : "");
		read_random(rnd, sizeof(rnd));
		rnd_addr = varaddr - 8 - RNG_BYTES;
		mem_write(rnd_addr, rnd, RNG_BYTES);
		mem_wr(rnd_addr + RNG_BYTES, RNG_BYTES);        /* (this first TLV's length has no checksum) */
		mem_wr(rnd_addr + RNG_BYTES + 4, RNG_TLV_TYPE);
		printf("wifi: 3: %u random bytes at 0x%x, length 0x%x, type 0x%08x\n", RNG_BYTES, rnd_addr,
		    mem_rd(rnd_addr + RNG_BYTES), mem_rd(rnd_addr + RNG_BYTES + 4));
		bzero(rnd, sizeof(rnd));
	}
	{
		uint32_t vector, before = mem_rd(0);

		memcpy(&vector, fw, 4);
		if (before == 0xffffffffu) {
			printf("wifi: 3: address 0 reads 0xffffffff: the reset vector is locked (secure boot?): stopped\n");
			return false;
		}
		mem_wr(0, vector);
		printf("wifi: 3: reset vector 0x%08x at address 0 (was 0x%08x, reads 0x%08x)\n", vector, before, mem_rd(0));
	}
	kfree_data(vars, vars_alloc);

	{
		/*
		 * (11-12, TODO 35e, a test) wifi_splitrx=0: the firmware's split rx off before it runs -- _bcmsplitrx, the byte at
		 * 0x6e0133 of THIS build (fw_bcmdhd.map_4383_a3; the word at 0x6e0130 reads 0x01010100 in its image: _bcmfrwdpkt
		 * 0, 1, 1, _bcmsplitrx 1; _bcmsplitrx_mode 4 next). With split rx a frame's payload goes straight into a host
		 * buffer and the firmware fetches it back to look at it (pktfetch): under the EDL ring it decrypts frames and
		 * drops them -- is it that path? Patched only if the word is what this build has.
		 */
		uint32_t split = 1;

		if (PE_parse_boot_argn("wifi_splitrx", &split, sizeof(split)) && split == 0) {
			uint32_t w = mem_rd(0x006e0130);

			if (w == 0x01010100) {
				mem_wr(0x006e0130, w & 0x00ffffffu);
				printf("wifi: 3: split rx off (_bcmsplitrx 0: 0x%08x -> 0x%08x)\n", w, mem_rd(0x006e0130));
			} else {
				printf("wifi: 3: split rx left: the word at 0x6e0130 is 0x%08x, not this build's\n", w);
			}
		}
	}
	if (!announce(4, "runs: the ARM let go; the firmware's shared area awaited")) {
		return false;
	}
	{
		uint64_t t0 = mach_absolute_time(), us = 0;
		uint32_t v = token;

		if (chip_4398) {
			/* (Google's driver: for an ARM CA7 it is enough to clear SICF_CPUHALT in its DMP control) */
			nci_cflags(arm, SICF_CPUHALT, 0);
		} else {
			core_reset(arm, 0, 0);
		}
		while ((us = micros_since(t0)) < 5000000) {
			v = mem_rd(top);
			if (v != token) {
				break;
			}
			sleep_ms(10);
		}
		if (chip_4398) {
			nci_say(arm, "ARM CA7", "running");
		} else {
			core_say(arm, "running");
		}
		if (v == token) {
			printf("wifi: 4: the top word still the token after 5 s: the firmware did not come up\n");
			return false;
		}
		printf("wifi: 4: the top word 0x%08x after %llu ms\n", v, us / 1000);
		if (v < ram_base || v >= ram_base + ram_size) {
			printf("wifi: 4: not an address in the chip's memory: stopped\n");
			return false;
		}
		shared = v;
	}
	if (chip_4398) {
		/*
		 * The 4398 puts pcie_shared's address in the top word early (44 ms; its fields still 0) and says it is up with an
		 * interrupt (Google's driver: from PCIe core rev 68 "FW issues boot interrupt upon boot complete", waited for
		 * up to FWBOOT_INTR_TIMEOUT_MS, 5 s, before pcie_shared is read). Polled here: the PCIe core's mailbox
		 * interrupt status, or the ring information's address in pcie_shared.
		 */
		uint64_t t0 = mach_absolute_time(), us;
		uint32_t mb = 0, ri = 0;

		while ((us = micros_since(t0)) < 5000000) {
			mb = pcie_rd(PCIE_MAILBOX_INT);
			ri = mem_rd(shared + SHARED_RING_INFO_ADDR);
			if (mb != 0 || ri != 0) {
				break;
			}
			sleep_ms(5);
		}
		printf("wifi: 4: after %llu ms: mailbox interrupt status 0x%08x, ring information at 0x%08x%s\n", us / 1000, mb,
		    ri, mb == 0 && ri == 0 ? " (no boot interrupt in 5 s)" : "");
		/*
		 * (Google's dhdpcie_wait_readshared_area_addr: the top word is read again after the boot interrupt -- the 4398's
		 * first address was a temporary one: after the interrupt it read all zero, 2026-11-23)
		 */
		{
			uint32_t again = mem_rd(top);

			printf("wifi: 4: the top word after the boot interrupt: 0x%08x (was 0x%08x)\n", again, shared);
			if (again != shared && again >= ram_base && again < ram_base + ram_size) {
				shared = again;
			}
		}
		if (mem_rd(shared + SHARED_RING_INFO_ADDR) == 0) {
			sleep_ms(100);
			printf("wifi: 4: 100 ms later: ring information at 0x%08x, top word 0x%08x\n",
			    mem_rd(shared + SHARED_RING_INFO_ADDR), mem_rd(top));
		}
		{
			uint32_t w[16];

			for (unsigned i = 0; i < 16; i++) {
				w[i] = mem_rd(shared + 4 * i);
			}
			printf("wifi: 4: pcie_shared's first words: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x "
			    "%08x %08x %08x\n", w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], w[9], w[10], w[11], w[12], w[13],
			    w[14], w[15]);
		}
	}
	{
		uint32_t flags = mem_rd(shared + SHARED_FLAGS);

		printf("wifi: 4: pcie_shared at 0x%08x: flags 0x%08x (protocol version %u%s%s), max rx buffers %u, rx data "
		    "offset %u, mailboxes 0x%08x / 0x%08x, ring info 0x%08x\n", shared, flags, flags & 0xff,
		    (flags & 0x10000) ? ", DMA indices" : "", (flags & 0x100000) ? " of 2 bytes" : "",
		    *(volatile uint16_t *)mem_at(shared + SHARED_MAX_RXBUFPOST), mem_rd(shared + SHARED_RX_DATAOFFSET),
		    mem_rd(shared + SHARED_H2D_MB_ADDR), mem_rd(shared + SHARED_D2H_MB_ADDR),
		    mem_rd(shared + SHARED_RING_INFO_ADDR));
	}
	sleep_ms(500);
	console_say(shared);
	printf("wifi: 4: the %s's firmware runs\n", chip_4398 ? "BCM4398" : "BCM4383");

	if (!announce(5, "writes: the message rings in host memory, the chip told the host is ready, buffers posted")) {
		return false;
	}
	if (!rings_up(shared)) {
		console_say(shared);
		return false;
	}
	console_say(shared);

	if (!announce(6, "talks: the first ioctls (\"ver\", \"cur_etheraddr\"), the regulatory and transmit-cap blobs")) {
		return false;
	}
	{
		char ver[256];
		uint8_t mac[6];
		int err;

		bzero(ver, sizeof(ver));
		err = iovar_get("ver", ver, sizeof(ver) - 1);
		for (unsigned i = 0; i < sizeof(ver) && ver[i]; i++) {
			if (ver[i] == '\n') {
				ver[i] = 0;
			}
		}
		printf("wifi: 6: \"ver\": %d: %s\n", err, err == 0 ? ver : "(no answer)");
		bzero(mac, sizeof(mac));
		err = iovar_get("cur_etheraddr", mac, sizeof(mac));
		/* (the address is the phone's: only its first and last bytes go into the log, as Android's driver does) */
		printf("wifi: 6: \"cur_etheraddr\": %d: %02x:xx:xx:xx:xx:%02x\n", err, mac[0], mac[5]);
		console_say(shared);
		if (strncmp(ver, "wl0:", 4) == 0) {
			(void)blob_load(chip_4398 ? "bcmdhd_clm.blob_4398_d0" : "bcmdhd_clm.blob_4383_a3", "clmload", "clmload_status");
			(void)blob_load(chip_4398 ? "bcmdhd_txcap.blob_4398_d0" : "bcmdhd_txcap.blob_4383_a3", "txcapload",
			    "txcapload_status");
		}
		wl_take();
		info_rings_up();
		wl_give();
		/*
		 * The firmware's event logs (11-11 night, TODO 35f -- THE TRAP): its packet-id pool (hnd_pktid_map's free count,
		 * read from its memory with wifi_poolwatch) fell from ~254 to 0 in ~125 s from its start, idle or not, rx buffers
		 * 256 or 64, and it trapped there (hnd_pkt_get -> _hnd_die). Its console meanwhile: "EL: <tag> <fmt>" every
		 * second -- event-log records it makes for the host, which takes them through a debug info ring (or the EDL
		 * ring) that this driver never creates. "logtrace" 0 (what Android sets to keep it from waking a sleeping host)
		 * stops it sending them up. wifi_logtrace=1: left as the firmware has it.
		 */
		{
			/*
			 * ... "logtrace" is not in this firmware (-23). What stopped the leak instead: every event-log tag off
			 * ("event_log_tag_control", wl_el_tag_params_t {tag, set, flags}: flags 0, neither LOG (0x80: kept for the
			 * host) nor PRINT (0x40: the console), tags 0 to EVENT_LOG_TAG_MAX 482). Its heap grew ~900 bytes a record
			 * (wifi_poolwatch: 1159 KB -> 1389 KB in 120 s, the pools themselves unchanged) and each took a packet id.
			 * wifi_evlog=1: left on.
			 */
			uint32_t evlog = 0, failed = 0;
			uint64_t t0 = mach_absolute_time();

			evlog = wifi_edl() ? 0 : 1;     /* (the old mode: tags 121-482 off by default -- see wifi_edl) */
			PE_parse_boot_argn("wifi_evlog_off", &evlog, sizeof(evlog));
			if (evlog) {    /* (OFF by default: with every tag off, rx stopped -- 39 frames, then 1 (evlog0, soak1)) */
				/* (11-12, TODO 35e) wifi_evlog_lo/hi=N: only the tags from lo to hi off -- which ones does rx need? */
				uint32_t lo = wifi_edl() ? 0 : 121, hi = 482;

				PE_parse_boot_argn("wifi_evlog_lo", &lo, sizeof(lo));
				PE_parse_boot_argn("wifi_evlog_hi", &hi, sizeof(hi));
				printf("wifi: 6: event-log tags %u to %u to be turned off\n", lo, hi);
				for (uint16_t tag = (uint16_t)lo; tag <= hi && tag <= 482; tag++) {
					uint8_t el[4] = { (uint8_t)tag, (uint8_t)(tag >> 8), 0, 0 };

					if (iovar_set("event_log_tag_control", el, sizeof(el)) != 0) {
						failed++;
					}
				}
				printf("wifi: 6: the firmware's event logs off (tags %u-%u, %u refused) in %llu ms\n", lo, hi, failed,
				    micros_since(t0) / 1000);
				/*
				 * wifi_evlog_print=1 (11-12): the tags left on (0 to lo-1) to the firmware's CONSOLE only (PRINT, 0x40)
				 * instead of LOG (0x80, records kept for a host that has no ring for them: the old mode's leak) -- the
				 * firmware keeps logging (rx flowed only while it did) without a packet id a record?
				 */
				uint32_t print_only = 0;

				PE_parse_boot_argn("wifi_evlog_print", &print_only, sizeof(print_only));
				if (print_only) {
					failed = 0;
					for (uint16_t tag = 0; tag < lo && tag <= 482; tag++) {
						uint8_t el[4] = { (uint8_t)tag, (uint8_t)(tag >> 8), 0, 0x40 };

						if (iovar_set("event_log_tag_control", el, sizeof(el)) != 0) {
							failed++;
						}
					}
					printf("wifi: 6: event-log tags 0-%u to the console only (PRINT), %u refused\n", lo ? lo - 1 : 0, failed);
				}
				/* ("ecounters_suspend", to stop its statistics reports too: -47, not taken) */
			}
		}
		{
			uint32_t keep = 0, off = 0, now = ~0u;

			PE_parse_boot_argn("wifi_logtrace", &keep, sizeof(keep));
			if (!keep) {
				int e = iovar_set("logtrace", &off, sizeof(off));

				(void)iovar_get("logtrace", &now, sizeof(now));
				printf("wifi: 6: \"logtrace\" 0 (its event logs not sent up): %d, now %u\n", e, now);
			}
		}
		sleep_ms(200);
		(void)d2h_ctrl_poll();
		console_say(shared);
		printf("wifi: 6: control ring: written to %u; read to %u by the array in host memory, %u by the chip's own\n",
		    mb.w[RING_H2D_CTRL], mb.idx[mb.h2d_r + RING_H2D_CTRL], mem_rd(mb.tcm_h2d_r + 4 * RING_H2D_CTRL) & 0xffff);
		printf("wifi: 6: %u events so far; the firmware answers\n", mb.events);
	}

	if (!announce(7, "talks: the events wanted, the radio up, a scan of every channel")) {
		return false;
	}
	scan_all();
	console_say(shared);

	return true;
}

void
akita_bcm_run(void)
{
	if (!PE_parse_boot_argn("wifi", &steps, sizeof(steps)) || steps == 0) {
		return;
	}
	/*
	 * The Pixel 8 (shiba): the chip is a BCM4398, and every step below was written for the Pixel 8a's BCM4383 (its
	 * cores, its memory's size and place, its firmware's files and protocol). Not run on the 4398 unless asked for
	 * (wifi_4398=1, research: with the phone's own 4398 firmware put in fw/ under the names below); pcie=5 alone, which
	 * brings the link up and reads the chip's identity, is safe.
	 */
	{
		uint32_t try_4398 = 0;

		PE_parse_boot_argn("wifi_4398", &try_4398, sizeof(try_4398));
		if (!try_4398) {
			printf("akita wifi: the Pixel 8's BCM4398 is not ported yet (the steps are the BCM4383's): wifi=%u not run; "
			    "wifi_4398=1 tries them anyway\n", steps);
			return;
		}
	}
	if (wl_lock == NULL) {                  /* (made already when en0 came at the start) */
		wl_group = lck_grp_alloc_init("akita_wifi", LCK_GRP_ATTR_NULL);
		wl_lock = lck_mtx_alloc_init(wl_group, LCK_ATTR_NULL);
	}
	cfg = akita_pcie_config();
	bar0 = (volatile uint8_t *)ml_io_map(akita_pcie_bar(0), BAR0_SIZE);
	bar0_win = rd(cfg, CFG_BAR0_WIN);

	PE_parse_boot_argn("wifi_recover", &recover_max, sizeof(recover_max));
	recover_call = thread_call_allocate(bcm_recover, NULL);
	if (!bcm_steps()) {
		return;
	}
	if (!announce(8, "carries: en0 on the chip, the station Darwin's Wi-Fi side talks to, the network of fw/network joined")) {
		return;
	}
	en0_attach();
	if (en0_attached) {
		station_start();
	}
	console_say(mb.shared);
	{
		/* diagnosis (11-11, TODO 35f): wifi_ioctltest=N -- the firmware's free packet ids (hnd_pktid_map +4, THIS build)
		 * before and after N "ver" iovars, then N WLC_GET_RSSI: does an ioctl cost one for good? */
		uint32_t n = 0;

		PE_parse_boot_argn("wifi_ioctltest", &n, sizeof(n));
		if (n != 0) {
			uint32_t map = mem_rd(0x006e01d8), f0, f1, f2;
			char ver[64];
			int32_t rssi;

			sleep_ms(5000);
			f0 = mem_rd(map + 4);
			for (uint32_t i = 0; i < n; i++) {
				(void)iovar_get("ver", ver, sizeof(ver));
			}
			f1 = mem_rd(map + 4);
			for (uint32_t i = 0; i < n; i++) {
				(void)bcm_ioctl(127, NULL, 0, &rssi, sizeof(rssi));     /* WLC_GET_RSSI */
			}
			f2 = mem_rd(map + 4);
			printf("wifi: ioctl test: free packet ids %u, after %u \"ver\" %u, after %u WLC_GET_RSSI %u\n", f0, n, f1, n, f2);
		}
	}
}

/*
 * kern.hakios.wl: one of the firmware's variables or commands, for looking and trying (root only, both ways). Written:
 * "NAME" (a variable got), "NAME=INT" (set), "#CMD" or "#CMD=INT" (a WLC_ command by its number). Read: the error, then the
 * answer's first bytes in hex. The keys are left out.
 */
static char wl_said[3 * 320 + 32];

static int
wl_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	static uint8_t out[512];
	char what[64];
	int error, err;
	uint32_t value = 0;

	if (proc_suser(current_proc()) != 0) {
		return EPERM;
	}
	if (req->newptr == USER_ADDR_NULL) {
		return SYSCTL_OUT(req, wl_said, strlen(wl_said) + 1);
	}
	if (req->newlen == 0 || req->newlen >= sizeof(what)) {
		return EINVAL;
	}
	bzero(what, sizeof(what));
	if ((error = SYSCTL_IN(req, what, req->newlen)) != 0) {
		return error;
	}
	if (fw_halted || recovering || !radio_up) {
		return ENETDOWN;
	}
	char *eq = strchr(what, '=');

	if (eq != NULL) {
		*eq = 0;
		value = (uint32_t)strtoul(eq + 1, NULL, 0);
	}
	if (strnstr(what, "key", sizeof(what)) != NULL || strnstr(what, "pmk", sizeof(what)) != NULL ||
	    strnstr(what, "sae", sizeof(what)) != NULL || strnstr(what, "passphrase", sizeof(what)) != NULL) {
		return EPERM;
	}
	bzero(out, sizeof(out));
	if (what[0] == '#') {
		uint32_t cmd = (uint32_t)strtoul(what + 1, NULL, 0);

		err = eq != NULL ? cmd_int(cmd, value) : bcm_ioctl(cmd, out, 4, out, sizeof(out));
	} else if (what[0] == '@') {                    /* @NAME: with the access point's address (sta_info) */
		size_t n = strlen(what + 1) + 1;

		memcpy(out, what + 1, n);
		memcpy(out + n, sta_bss.bssid, 6);
		err = bcm_ioctl(WLC_GET_VAR, out, sizeof(out), out, sizeof(out));
	} else {
		err = eq != NULL ? iovar_int(what, value) : iovar_get(what, out, sizeof(out));
	}
	size_t at = (size_t)scnprintf(wl_said, sizeof(wl_said), "%d:", err);

	for (unsigned i = 0; eq == NULL && err == 0 && i < 320; i++) {
		at += (size_t)scnprintf(wl_said + at, sizeof(wl_said) - at, "%s%02x", i % 4 == 0 ? " " : "", out[i]);
	}
	return 0;
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, wl, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_MASKED, NULL, 0, wl_sysctl, "A",
    "a variable of the Wi-Fi firmware");
SYSCTL_UINT(_kern_hakios, OID_AUTO, wl_llc, CTLFLAG_RW | CTLFLAG_LOCKED, &tx_llc, 0, "who writes the LLC header (0: the firmware)");
SYSCTL_UINT(_kern_hakios, OID_AUTO, wl_scan_rnr, CTLFLAG_RW | CTLFLAG_LOCKED, &scan_rnr, 0, "a scan's ssid_type (2: with the 6 GHz access points the others tell of)");
SYSCTL_UINT(_kern_hakios, OID_AUTO, wl_scan_six_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &scan_six_ms, 0, "ms listened on a channel in a scan with 6 GHz ones");
SYSCTL_UINT(_kern_hakios, OID_AUTO, wl_six, CTLFLAG_RW | CTLFLAG_LOCKED, &only_six, 0, "1: iOS hears of 6 GHz access points only (test)");
SYSCTL_UINT(_kern_hakios, OID_AUTO, wl_low, CTLFLAG_RW | CTLFLAG_LOCKED, &join_low, 0, "1: the next join on 2.4 GHz only (test)");
SYSCTL_UINT(_kern_hakios, OID_AUTO, wl_txmax, CTLFLAG_RW | CTLFLAG_LOCKED, &txmax, 0, "frames in flight at most (0: no limit)");

static int
wlstat_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char b[400];

	lck_mtx_lock(wl_lock);
	uint64_t ms = micros_since(wls.since) / 1000;

	scnprintf(b, sizeof(b), "%llu ms: %u polls (longest gap %u us); sent %u done in %u batches (most %u), each %llu us on the way "
	    "(most %llu), %u out, %u waiting; received %u in %u batches (most %u); dropped %u in all", ms, wls.polls, wls.poll_gap_most,
	    wls.tx_n, wls.tx_batches, wls.tx_batch_most, wls.tx_n ? wls.tx_us / wls.tx_n : 0, wls.tx_us_most, tx.outstanding, txq_count,
	    wls.rx_n, wls.rx_batches, wls.rx_batch_most, tx.dropped);
	uint64_t at = wls.polled_at;
	if (req->oldptr != USER_ADDR_NULL) {
		bzero(&wls, sizeof(wls));
		wls.since = mach_absolute_time();
		wls.polled_at = at;
	}
	lck_mtx_unlock(wl_lock);
	return SYSCTL_OUT(req, b, strlen(b) + 1);
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, wlstat, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, wlstat_sysctl, "A",
    "how the Wi-Fi rings are kept up with since the last look");

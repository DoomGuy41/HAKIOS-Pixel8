/*
 * The Pixel 8's USB port as an iPhone's (usbmux=1): zuma's DWC3 (usb@11210000) in device mode, polled, enumerating as
 * Apple's iPhone (05ac:12a8) with the "Apple Mobile Device" interface a computer's usbmuxd looks for (vendor class
 * 0xff, subclass 0xfe, protocol 2: two bulk endpoints, the usbmux protocol on them).
 *
 * Enumeration and the bulk endpoints; what comes in on bulk OUT goes to the mux (hakios.zuma_usbmux.c), and what it
 * sends goes out on bulk IN through a queue the poll thread empties, a packet at a time. Interface 0 is PTP, as on an
 * iPhone (the photos, read with a camera's protocol): its endpoints go to /dev/hakios-ptp (hakios.zuma_ptp.c), where
 * a program of the user space answers (userland/src/ptp_responder.c).
 *
 * The controller: Google's bootloader drives it for its own fastboot, and U-Boot for its own (xl), so its clocks, the
 * eUSB2 PHY and the repeater are up when the kernel starts (U-Boot's `eusb init`). Here: the controller stopped and
 * soft-reset (whatever U-Boot's gadget left), the event buffer, endpoint 0, run. Registers as Linux's drivers/usb/dwc3
 * (core.h, gadget.h, ep0.c) name them. One thread does everything; it sleeps until the event buffer's interrupt (SPI 402,
 * GIC 434, DT usb@11210000), a packet to send (zuma_usb_kick) or 50 ms pass (2026-12-18: it polled every 20 us while
 * anything moved and every millisecond otherwise: ~6 % of a core, all the time the kernel log streams over usbmux).
 * Boot-arg usb_poll=1: the old polling.
 *
 * Memory the controller reads and writes (the event buffer, TRBs, buffers): one physically contiguous piece, used through
 * a non-cacheable mapping of it (ml_io_map_wcomb); its cached mapping is cleaned once first, so that no dirty line of it
 * is written back over what the controller wrote.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/startup.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <kern/sched_prim.h>
#include <os/atomic_private.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <vm/vm_kern.h>
#if __has_include(<vm/vm_kern_xnu.h>)
#include <vm/vm_kern_xnu.h>   /* HakiOS: kmem_alloc and KMA_* moved here in xnu-12377 */
#endif

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
extern vm_offset_t kvtophys(vm_offset_t va);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
#define DWC3_INTID              434u    /* SPI 402, IRQ_USB32DRD_GIC_0_HSI0, level high */

#define DWC3_PHYS               0x11210000UL
#define DWC3_SIZE               0x10000

/* global and device registers */
#define GCTL                    0xc110
#define GSNPSID                 0xc120
#define GUSB2PHYCFG             0xc200
#define GEVNTADRLO              0xc400
#define GEVNTADRHI              0xc404
#define GEVNTSIZ                0xc408
#define GEVNTCOUNT              0xc40c
#define DCFG                    0xc700
#define DCTL                    0xc704
#define DEVTEN                  0xc708
#define DSTS                    0xc70c
#define DALEPENA                0xc720
#define DEPCMDPAR2(n)           (0xc800 + (n) * 0x10)
#define DEPCMDPAR1(n)           (0xc804 + (n) * 0x10)
#define DEPCMDPAR0(n)           (0xc808 + (n) * 0x10)
#define DEPCMD(n)               (0xc80c + (n) * 0x10)

#define GCTL_PRTCAP_MASK        (3u << 12)
#define GCTL_PRTCAP_DEVICE      (2u << 12)
#define GEVNTSIZ_INTMASK        (1u << 31)
#define DCTL_RUN_STOP           (1u << 31)
#define DCTL_CSFTRST            (1u << 30)
#define DSTS_DEVCTRLHLT         (1u << 22)
#define DSTS_SPEED(s)           ((s) & 7)
#define DEVTEN_DISCONN          (1u << 0)
#define DEVTEN_USBRST           (1u << 1)
#define DEVTEN_CONNDONE         (1u << 2)

#define CMD_SETEPCONFIG         1
#define CMD_SETTRANSFRESOURCE   2
#define CMD_SETSTALL            4
#define CMD_CLEARSTALL          5
#define CMD_STARTTRANSFER       6
#define CMD_ENDTRANSFER         8
#define CMD_DEPSTARTCFG         9
#define CMD_IOC                 (1u << 8)
#define CMD_ACT                 (1u << 10)
#define CMD_FORCERM             (1u << 11)
#define CMD_PARAM(x)            ((uint32_t)(x) << 16)
#define CMD_STATUS(c)           (((c) >> 12) & 0xf)
#define CMD_RESOURCE(c)         (((c) >> 16) & 0x7f)

#define CFG0_TYPE(t)            ((uint32_t)(t) << 1)
#define CFG0_MPS(m)             ((uint32_t)(m) << 3)
#define CFG0_FIFO(f)            ((uint32_t)(f) << 17)
#define CFG0_MODIFY             (2u << 30)
#define CFG1_XFER_COMPLETE      (1u << 8)
#define CFG1_XFER_NOT_READY     (1u << 10)
#define CFG1_EP(n)              ((uint32_t)(n) << 25)

#define TRB_HWO                 (1u << 0)
#define TRB_LST                 (1u << 1)
#define TRB_ISP_IMI             (1u << 10)
#define TRB_IOC                 (1u << 11)
#define TRB_NORMAL              (1u << 4)
#define TRB_SETUP               (2u << 4)
#define TRB_STATUS2             (3u << 4)
#define TRB_STATUS3             (4u << 4)
#define TRB_DATA                (5u << 4)

/* physical endpoints: 0 ep0 OUT, 1 ep0 IN, 2 ep1 OUT, 3 ep1 IN */
#define EP0_OUT                 0
#define EP0_IN                  1
#define BULK_OUT                2
#define BULK_IN                 3
#define BULK_MPS                512
#define BULK_BUF                16384
/* PTP (interface 0, as on an iPhone): bulk OUT ep3 (physical 6), bulk IN ep3 (7), interrupt IN ep4 (9) */
#define PTP_OUT                 6
#define PTP_IN                  7
#define PTP_INT                 9

/* the piece of memory the controller uses */
#define MEM_SIZE                (128 * 1024)
#define EVT_OFF                 0x0000          /* 4 KiB event buffer */
#define EVT_SIZE                4096
#define TRB_OFF                 0x1000          /* a TRB per physical endpoint, 16 bytes each, 64 apart */
#define SETUP_OFF               0x1400          /* the 8 bytes of a SETUP */
#define EP0_BUF_OFF             0x1800          /* ep0's data stage, up to 512 bytes */
#define OUT_BUF_OFF             0x4000
#define IN_BUF_OFF              0x8000
#define PTP_OUT_BUF_OFF         0x10000
#define PTP_IN_BUF_OFF          0x14000

struct trb {
	uint32_t bpl, bph, size, ctrl;
};

static vm_offset_t regs, mem;           /* mem: the non-cacheable mapping */
static uint64_t mem_pa;
static uint32_t evt_pos;
/* each physical endpoint's transfer resource (DEPCMD's), by physical number: up to 32 on DWC3. It was 4, and PTP's
 * endpoints 6, 7 (and the interrupt one, 9) wrote past it: over in_busy/ptp_*_running/in_zlp, and over the eUSB2 link's
 * register mappings -- the replug's re-init then wrote through 0x600000000 and panicked (11-09) */
static uint32_t resource[32];
static bool bulk_on;

/* for the battery's charger details (hakios.zuma_battery.c): a computer has configured the mux interface */
bool zuma_usb_host_configured(void);

bool
zuma_usb_host_configured(void)
{
	return bulk_on;
}

/* bulk IN: packets queued by anyone (the mux's connections, the poll thread), sent one at a time by the poll thread */
#define TXQ                     16
static uint8_t txq[TXQ][BULK_BUF];
static uint32_t txq_len[TXQ], txq_head, txq_count;
static bool in_busy, in_zlp;
static lck_grp_t *usb_grp;
static lck_mtx_t *txq_lock;
static uint8_t usb_wake_ev;
static bool usb_irq_on;
static volatile uint32_t usb_kicked;
static uint64_t usb_irqs, usb_sleeps, usb_kicks;

/* something for the thread to do (a packet queued, PTP data): any context */
void zuma_usb_kick(void);
void
zuma_usb_kick(void)
{
	if (os_atomic_xchg(&usb_kicked, 1, relaxed) == 0) {
		usb_kicks++;
		thread_wakeup((event_t)&usb_wake_ev);
	}
}

void zuma_usbmux_input(const uint8_t *data, uint32_t len);
void zuma_usbmux_reset(void);
void zuma_usbmux_init(void);
void zuma_ptp_init(void);              /* hakios.zuma_ptp.c: /dev/hakios-ptp */
void zuma_usbmux_iokit(int connected);  /* hakios.zuma_usbmux_iokit.cpp: AppleUSBDeviceMux, for lockdownd */

/* ep0's state: what the next event of it means */
enum { EP0_SETUP, EP0_DATA, EP0_WAIT_STATUS, EP0_STATUS } static ep0_state;
static unsigned ep0_status_ep;          /* the physical endpoint the status stage goes on */
static uint32_t ep0_status_type;        /* its TRB: two stages (no data) or three */
static uint8_t pending_address = 0xff;

static uint32_t seen_setups, seen_bulk_out, bulk_out_bytes, seen_events, start_result = 0xdead;
static uint32_t bulk_out_at_config;     /* seen_bulk_out when the host last configured the phone (usb_watchdog) */
static char serial[48] = "0000000000000000000000000000000000000000";

static inline uint32_t rd(uint32_t off) { return *(volatile uint32_t *)(regs + off); }
static inline void wr(uint32_t off, uint32_t v) { *(volatile uint32_t *)(regs + off) = v; }

static inline struct trb *
trb_of(unsigned ep)
{
	return (struct trb *)(mem + TRB_OFF + ep * 64);
}

static uint32_t
ep_cmd(unsigned ep, uint32_t cmd, uint32_t p0, uint32_t p1, uint32_t p2)
{
	__builtin_arm_dsb(0xf);
	wr(DEPCMDPAR2(ep), p2);
	wr(DEPCMDPAR1(ep), p1);
	wr(DEPCMDPAR0(ep), p0);
	wr(DEPCMD(ep), cmd | CMD_ACT);
	for (unsigned i = 0; i < 100000; i++) {
		uint32_t c = rd(DEPCMD(ep));

		if (!(c & CMD_ACT)) {
			static unsigned failures;

			if (CMD_STATUS(c) && failures++ < 20) {
				printf("zuma usb: endpoint %u command %#x: status %u\n", ep, cmd & 0xf, CMD_STATUS(c));
			}
			return c;
		}
		delay(1);
	}
	printf("zuma usb: endpoint %u command %#x did not finish\n", ep, cmd & 0xf);
	return ~0u;
}

static bool
start_transfer(unsigned ep, uint64_t buf_pa, uint32_t len, uint32_t type)
{
	struct trb *t = trb_of(ep);
	uint64_t trb_pa = mem_pa + TRB_OFF + ep * 64;
	uint32_t c;

	t->bpl = (uint32_t)buf_pa;
	t->bph = (uint32_t)(buf_pa >> 32);
	t->size = len;
	t->ctrl = type | TRB_LST | TRB_IOC | TRB_ISP_IMI | TRB_HWO;
	c = ep_cmd(ep, CMD_STARTTRANSFER, (uint32_t)(trb_pa >> 32), (uint32_t)trb_pa, 0);
	resource[ep] = CMD_RESOURCE(c);
	if (c == ~0u || CMD_STATUS(c)) {
		t->ctrl &= ~TRB_HWO;            /* not the controller's after all */
		return false;
	}
	return true;
}

static void
ep0_setup_next(void)
{
	ep0_state = EP0_SETUP;
	start_transfer(EP0_OUT, mem_pa + SETUP_OFF, 8, TRB_SETUP);
}

static void
ep0_stall(void)
{
	ep_cmd(EP0_OUT, CMD_SETSTALL, 0, 0, 0);
	ep0_setup_next();
}

static void
config_ep(unsigned ep, uint32_t type, uint32_t mps, bool modify)
{
	uint32_t p0 = CFG0_TYPE(type) | CFG0_MPS(mps) | ((ep & 1) ? CFG0_FIFO(ep >> 1) : 0) | (modify ? CFG0_MODIFY : 0);

	ep_cmd(ep, CMD_SETEPCONFIG, p0, CFG1_XFER_COMPLETE | CFG1_XFER_NOT_READY | CFG1_EP(ep), 0);
	if (!modify) {
		ep_cmd(ep, CMD_SETTRANSFRESOURCE, 1, 0, 0);
	}
}

/* an endpoint's configuration (action: initialize) when its transfer resource was given already */
static void
config_ep_only(unsigned ep, uint32_t type, uint32_t mps)
{
	uint32_t p0 = CFG0_TYPE(type) | CFG0_MPS(mps) | ((ep & 1) ? CFG0_FIFO(ep >> 1) : 0);

	ep_cmd(ep, CMD_SETEPCONFIG, p0, CFG1_XFER_COMPLETE | CFG1_XFER_NOT_READY | CFG1_EP(ep), 0);
}

/* descriptors */
static const uint8_t dev_desc[18] = {
	18, 1, 0x00, 0x02, 0, 0, 0, 64,
	0xac, 0x05, 0xa8, 0x12,                 /* Apple, iPhone (usbmuxd takes 0x1290..0x12af) */
	0x01, 0x10,                             /* bcdDevice 0x1001 */
	1, 2, 3, 4                              /* four configurations, as an iPhone (one alone is a phone being restored) */
};
static const uint8_t qualifier[10] = { 10, 6, 0x00, 0x02, 0, 0, 0, 64, 4, 0 };
/*
 * The BOS: a header and a USB 2.0 Extension with nothing in it (no link power management). Windows' Apple driver asks for
 * it after the charging request (GET_DESCRIPTOR 0x0f00) and, refused, sent nothing more: the device was given up.
 */
static const uint8_t bos_desc[12] = { 5, 0x0f, 12, 0, 1, 7, 0x10, 0x02, 0, 0, 0, 0 };
/*
 * THE CONFIGURATIONS, an iPhone's four (11-09): with one alone (PTP + usbmux) Windows' Apple driver took the phone for
 * one being restored -- its child "USB\VID_05AC&PID_12A8&RESTORE_MODE&MI_01", no driver (Code 28), no PTP, nothing in
 * Explorer -- while Linux (usbmuxd, gphoto2) did not mind. 1 "PTP"; 2 "iPod USB Interface" (an iPhone's audio and HID:
 * none here, no interfaces); 3 "PTP + Apple Mobile Device"; 4 the same + "Apple USB Ethernet" (tethering: its interface
 * is described, alternate setting 1 has two bulk endpoints, nothing serves them). The host picks: usbmuxd the last one
 * with usbmux (4), Windows' Apple driver its own. 1, 3 and 4 turn the endpoints on.
 */
#define PTP_INTF \
	9, 4, 0, 0, 3, 0x06, 0x01, 0x01, 5,     /* PTP (Still Image Capture), as an iPhone's interface 0: the photos */ \
	7, 5, 0x83, 2, BULK_MPS & 0xff, BULK_MPS >> 8, 0, \
	7, 5, 0x03, 2, BULK_MPS & 0xff, BULK_MPS >> 8, 0, \
	7, 5, 0x84, 3, 64, 0, 8                 /* its events: never sent */
#define MUX_INTF \
	9, 4, 1, 0, 2, 0xff, 0xfe, 2, 4,        /* Apple Mobile Device: usbmux */ \
	7, 5, 0x81, 2, BULK_MPS & 0xff, BULK_MPS >> 8, 0, \
	7, 5, 0x01, 2, BULK_MPS & 0xff, BULK_MPS >> 8, 0
static const uint8_t cfg1_desc[39] = {
	9, 2, 39, 0, 1, 1, 6, 0xc0, 250,        /* one interface, self-powered, 500 mA */
	PTP_INTF,
};
static const uint8_t cfg2_desc[9] = {
	9, 2, 9, 0, 0, 2, 7, 0xc0, 250,         /* "iPod USB Interface": no interfaces here */
};
static const uint8_t cfg3_desc[62] = {
	9, 2, 62, 0, 2, 3, 8, 0xc0, 250,
	PTP_INTF,
	MUX_INTF,
};
static const uint8_t cfg4_desc[94] = {
	9, 2, 94, 0, 3, 4, 9, 0xc0, 250,
	PTP_INTF,
	MUX_INTF,
	9, 4, 2, 0, 0, 0xff, 0xfd, 1, 10,       /* Apple USB Ethernet, setting 0: no endpoints */
	9, 4, 2, 1, 2, 0xff, 0xfd, 1, 10,       /* ... setting 1: its bulk pair (never served) */
	7, 5, 0x85, 2, BULK_MPS & 0xff, BULK_MPS >> 8, 0,
	7, 5, 0x05, 2, BULK_MPS & 0xff, BULK_MPS >> 8, 0,
};
static unsigned current_config;

static unsigned
string_desc(unsigned index, uint8_t *out)
{
	static const char *const strings[] = { NULL, "Apple Inc.", "iPhone", serial, "Apple Mobile Device", "PTP", "PTP",
		                               "iPod USB Interface", "PTP + Apple Mobile Device",
		                               "PTP + Apple Mobile Device + Apple USB Ethernet", "Apple USB Ethernet Interface" };
	const char *s;
	unsigned n = 2;

	if (index == 0) {
		out[0] = 4; out[1] = 3; out[2] = 0x09; out[3] = 0x04;
		return 4;
	}
	if (index >= sizeof(strings) / sizeof(strings[0])) {
		return 0;
	}
	for (s = strings[index]; *s && n < 254; s++) {
		out[n++] = (uint8_t)*s;
		out[n++] = 0;
	}
	out[0] = (uint8_t)n;
	out[1] = 3;
	return n;
}

/*
 * PTP's endpoints (hakios.zuma_ptp.c has the device node and its buffers): the poll thread starts every transfer, as
 * for the mux. OUT is started again whenever the node has room for a whole transfer; IN takes what a writer left.
 */
void zuma_ptp_link(int up);                                    /* the host configured (1) or went (0) */
void zuma_ptp_out(const uint8_t *data, uint32_t len);          /* what came in */
bool zuma_ptp_out_room(void);                                  /* room for BULK_BUF more */
bool zuma_ptp_in_take(uint8_t *buf, uint32_t max, uint32_t *len); /* the next IN transfer, if a writer left one */
void zuma_ptp_in_done(void);                                   /* ... and it is out */
static bool ptp_out_running, ptp_in_busy, ptp_failed;     /* failed: a start was refused; not again until configured */

static bool
ptp_service(void)
{
	uint32_t len;

	if (!bulk_on || ptp_failed) {
		return false;
	}
	if (!ptp_out_running && zuma_ptp_out_room()) {
		ptp_out_running = true;
		if (!start_transfer(PTP_OUT, mem_pa + PTP_OUT_BUF_OFF, BULK_BUF, TRB_NORMAL)) {
			printf("zuma usb: PTP's OUT endpoint refused a transfer: PTP off until the host configures again\n");
			ptp_failed = true;
			return false;
		}
	}
	if (!ptp_in_busy && zuma_ptp_in_take((uint8_t *)(mem + PTP_IN_BUF_OFF), BULK_BUF, &len)) {
		ptp_in_busy = true;
		if (!start_transfer(PTP_IN, mem_pa + PTP_IN_BUF_OFF, len, TRB_NORMAL)) {
			printf("zuma usb: PTP's IN endpoint refused a transfer: PTP off until the host configures again\n");
			ptp_failed = true;
			ptp_in_busy = false;
			zuma_ptp_in_done();
			return false;
		}
		return true;
	}
	return ptp_in_busy;
}

static void
bulk_start_out(void)
{
	start_transfer(BULK_OUT, mem_pa + OUT_BUF_OFF, BULK_BUF, TRB_NORMAL);
}

static void
bulk_enable(void)
{
	if (bulk_on) {
		return;
	}
	/*
	 * Transfer resources after DEPSTARTCFG from resource 2: every physical endpoint's in order, used or not; then each
	 * used one configured. (Physical endpoint 4, EP2 OUT, refused every Start Transfer on this phone -- "no resource",
	 * status 1 -- however it was given its resource and wherever its buffer was; PTP is on EP3, which works.)
	 */
	ep_cmd(EP0_OUT, CMD_DEPSTARTCFG | CMD_PARAM(2), 0, 0, 0);
	for (unsigned ep = 2; ep < 10; ep++) {
		ep_cmd(ep, CMD_SETTRANSFRESOURCE, 1, 0, 0);
	}
	config_ep_only(BULK_OUT, 2, BULK_MPS);
	config_ep_only(BULK_IN, 2, BULK_MPS);
	config_ep_only(PTP_OUT, 2, BULK_MPS);
	config_ep_only(PTP_IN, 2, BULK_MPS);
	wr(DALEPENA, rd(DALEPENA) | (1u << BULK_OUT) | (1u << BULK_IN) | (1u << PTP_OUT) | (1u << PTP_IN));
	bulk_on = true;
	bulk_out_at_config = seen_bulk_out;
	bulk_start_out();
	ptp_out_running = false;
	ptp_in_busy = false;
	ptp_failed = false;
	ptp_service();                          /* PTP's OUT started too */
	zuma_ptp_link(1);
	printf("zuma usb: configured: the mux interface's bulk endpoints are on\n");
	zuma_usbmux_iokit(1);
}

static void
bulk_disable(void)
{
	if (!bulk_on) {
		return;
	}
	ep_cmd(BULK_OUT, CMD_ENDTRANSFER | CMD_FORCERM | CMD_PARAM(resource[BULK_OUT]), 0, 0, 0);
	if (in_busy) {
		ep_cmd(BULK_IN, CMD_ENDTRANSFER | CMD_FORCERM | CMD_PARAM(resource[BULK_IN]), 0, 0, 0);
	}
	if (ptp_out_running) {
		ep_cmd(PTP_OUT, CMD_ENDTRANSFER | CMD_FORCERM | CMD_PARAM(resource[PTP_OUT]), 0, 0, 0);
	}
	if (ptp_in_busy) {
		ep_cmd(PTP_IN, CMD_ENDTRANSFER | CMD_FORCERM | CMD_PARAM(resource[PTP_IN]), 0, 0, 0);
	}
	ptp_out_running = ptp_in_busy = false;
	zuma_ptp_link(0);
	wr(DALEPENA, rd(DALEPENA) & ~((1u << BULK_OUT) | (1u << BULK_IN) | (1u << PTP_OUT) | (1u << PTP_IN)));
	bulk_on = false;
	lck_mtx_lock(txq_lock);
	in_busy = in_zlp = false;
	txq_count = 0;
	lck_mtx_unlock(txq_lock);
	zuma_usbmux_reset();
	zuma_usbmux_iokit(0);
}

/* a packet for the host: its header and its data, put together in a slot of the queue (wait: for room, up to 5 s) */
bool
zuma_usb_send(const void *header, uint32_t header_len, const void *data, uint32_t data_len, bool wait)
{
	if (header_len + data_len > BULK_BUF) {
		return false;
	}
	for (unsigned tries = 0; tries < 5000; tries++) {
		if (!bulk_on) {
			return false;
		}
		lck_mtx_lock(txq_lock);
		if (txq_count < TXQ) {
			unsigned slot = (txq_head + txq_count) % TXQ;

			memcpy(txq[slot], header, header_len);
			if (data_len) {
				memcpy(txq[slot] + header_len, data, data_len);
			}
			txq_len[slot] = header_len + data_len;
			txq_count++;
			lck_mtx_unlock(txq_lock);
			zuma_usb_kick();
			return true;
		}
		lck_mtx_unlock(txq_lock);
		if (!wait) {
			break;
		}
		delay_for_interval(1, NSEC_PER_MSEC);
	}
	printf("zuma usb: bulk IN queue full: a packet dropped\n");
	return false;
}

/* the poll thread: the next queued packet onto bulk IN, if it is free; true while there is something to send */
static bool
tx_service(void)
{
	uint32_t len;

	if (!bulk_on || in_busy) {
		return in_busy;
	}
	lck_mtx_lock(txq_lock);
	if (txq_count == 0) {
		lck_mtx_unlock(txq_lock);
		return false;
	}
	len = txq_len[txq_head];
	memcpy((void *)(mem + IN_BUF_OFF), txq[txq_head], len);
	lck_mtx_unlock(txq_lock);
	in_busy = true;
	in_zlp = len % BULK_MPS == 0;           /* a multiple of the packet size ends with an empty packet */
	start_transfer(BULK_IN, mem_pa + IN_BUF_OFF, len, TRB_NORMAL);
	return true;
}

/* a SETUP has come: answer it (data stage started, or the status stage expected) or stall */
static void
ep0_request(void)
{
	const uint8_t *s = (const uint8_t *)(mem + SETUP_OFF);
	uint8_t *buf = (uint8_t *)(mem + EP0_BUF_OFF);
	unsigned type = s[0], req = s[1], value = s[2] | s[3] << 8, index = s[4] | s[5] << 8, length = s[6] | s[7] << 8;
	unsigned n = 0;
	bool in = (type & 0x80) != 0, ok = true;

	if (seen_setups++ < 300) {
		printf("zuma usb: setup %02x %02x value %#x index %#x length %u\n", type, req, value, index, length);
	}
	if (type == 0x40 && req == 0x40 && length == 0) {
		/*
		 * Apple's vendor request for the charging current (Windows' Apple driver and Linux's apple-mfi-fastcharge send
		 * it; wValue the current asked for). An iPhone takes it; refused, Windows' driver asked it again twice a second
		 * and went no further: no phone in Explorer, no Trust prompt. Taken, and the charger left as it is.
		 */
		static unsigned said;

		if (said++ < 3) {
			printf("zuma usb: the host's charging request (vendor 0x40, value %#x): taken\n", value);
		}
	} else if ((type & 0x60) != 0) {
		ok = false;                     /* class or other vendor requests: none yet */
	} else if (req == 6 && in) {            /* GET_DESCRIPTOR */
		switch (value >> 8) {
		case 1: memcpy(buf, dev_desc, n = sizeof(dev_desc)); break;
		case 2:
			switch (value & 0xff) {
			case 0: memcpy(buf, cfg1_desc, n = sizeof(cfg1_desc)); break;
			case 1: memcpy(buf, cfg2_desc, n = sizeof(cfg2_desc)); break;
			case 2: memcpy(buf, cfg3_desc, n = sizeof(cfg3_desc)); break;
			case 3: memcpy(buf, cfg4_desc, n = sizeof(cfg4_desc)); break;
			default: ok = false;
			}
			break;
		case 3: n = string_desc(value & 0xff, buf); ok = n != 0; break;
		case 6: memcpy(buf, qualifier, n = sizeof(qualifier)); break;
		case 15: memcpy(buf, bos_desc, n = sizeof(bos_desc)); break;
		default: ok = false;
		}
	} else if (req == 5 && !in) {           /* SET_ADDRESS */
		pending_address = value & 0x7f;
		wr(DCFG, (rd(DCFG) & ~(0x7fu << 3)) | (pending_address << 3));
	} else if (req == 9 && !in) {           /* SET_CONFIGURATION */
		printf("zuma usb: the host chose configuration %u\n", value & 0xff);
		current_config = value & 0xff;
		if (current_config == 1 || current_config == 3 || current_config == 4) {
			bulk_enable();
		} else {
			bulk_disable();
		}
	} else if (req == 8 && in) {            /* GET_CONFIGURATION */
		buf[0] = bulk_on ? (uint8_t)current_config : 0;
		n = 1;
	} else if (req == 0 && in) {            /* GET_STATUS */
		buf[0] = (type & 0x1f) == 0 ? 1 : 0;    /* the device: self-powered */
		buf[1] = 0;
		n = 2;
	} else if (req == 10 && in) {           /* GET_INTERFACE */
		buf[0] = 0;
		n = 1;
	} else if (req == 11 || req == 1 || req == 3) {   /* SET_INTERFACE 0, CLEAR_FEATURE, SET_FEATURE */
		;
	} else {
		ok = false;
	}
	if (!ok) {
		if (seen_setups < 300) {
			printf("zuma usb: setup %02x %02x: stalled\n", type, req);
		}
		ep0_stall();
		return;
	}
	if (length == 0) {
		ep0_state = EP0_WAIT_STATUS;
		ep0_status_ep = EP0_IN;         /* two stages: the status goes IN */
		ep0_status_type = TRB_STATUS2;
		return;
	}
	ep0_status_type = TRB_STATUS3;
	if (in) {
		if (n > length) {
			n = length;
		}
		ep0_state = EP0_DATA;
		start_transfer(EP0_IN, mem_pa + EP0_BUF_OFF, n, TRB_DATA);
		ep0_status_ep = EP0_OUT;
	} else {
		/* OUT data we do not use: taken and dropped */
		ep0_state = EP0_DATA;
		start_transfer(EP0_OUT, mem_pa + EP0_BUF_OFF, (length + 63) & ~63u, TRB_DATA);
		ep0_status_ep = EP0_IN;
	}
}

static void
ep0_event(unsigned ep, unsigned event, unsigned status)
{
	if (event == 1) {                       /* XferComplete */
		switch (ep0_state) {
		case EP0_SETUP:
			ep0_request();
			break;
		case EP0_DATA:
			ep0_state = EP0_WAIT_STATUS;
			break;
		case EP0_STATUS:
			ep0_setup_next();
			break;
		default:
			break;
		}
	} else if (event == 3 && (status & 3) == 2 && ep0_state == EP0_WAIT_STATUS && ep == ep0_status_ep) {
		/* XferNotReady, the status stage: the host asks for it now */
		ep0_state = EP0_STATUS;
		start_transfer(ep, mem_pa + EP0_BUF_OFF, 0, ep0_status_type);
	}
}

static void
bulk_event(unsigned ep, unsigned event)
{
	if (ep == PTP_OUT && event == 1) {
		struct trb *t = trb_of(PTP_OUT);
		ptp_out_running = false;
		zuma_ptp_out((const uint8_t *)(mem + PTP_OUT_BUF_OFF), BULK_BUF - (t->size & 0xffffff));
		ptp_service();
		return;
	}
	if (ep == PTP_IN && event == 1) {
		ptp_in_busy = false;
		zuma_ptp_in_done();
		ptp_service();
		return;
	}
	if (ep == BULK_OUT && event == 1) {
		struct trb *t = trb_of(BULK_OUT);
		uint32_t got = BULK_BUF - (t->size & 0xffffff);
		const uint8_t *d = (const uint8_t *)(mem + OUT_BUF_OFF);

		bulk_out_bytes += got;
		seen_bulk_out++;
		zuma_usbmux_input(d, got);
		bulk_start_out();
	} else if (ep == BULK_IN && event == 1) {
		if (in_zlp) {
			in_zlp = false;
			start_transfer(BULK_IN, mem_pa + IN_BUF_OFF, 0, TRB_NORMAL);
			return;
		}
		lck_mtx_lock(txq_lock);
		if (txq_count) {
			txq_head = (txq_head + 1) % TXQ;
			txq_count--;
		}
		in_busy = false;
		lck_mtx_unlock(txq_lock);
	}
}

static void
device_event(unsigned type)
{
	switch (type) {
	case 0:                                 /* disconnect */
		printf("zuma usb: disconnected\n");
		bulk_disable();
		break;
	case 1:                                 /* USB reset */
		printf("zuma usb: bus reset\n");
		bulk_disable();
		wr(DCFG, rd(DCFG) & ~(0x7fu << 3));
		break;
	case 2: {                               /* connection done: the speed is known */
		uint32_t speed = DSTS_SPEED(rd(DSTS));

		printf("zuma usb: connected at %s speed\n", speed == 0 ? "high" : speed == 1 || speed == 3 ? "full" :
		    speed == 4 ? "super" : "some");
		config_ep(EP0_OUT, 0, 64, true);
		config_ep(EP0_IN, 0, 64, true);
		break;
	}
	default:
		break;
	}
}

/* the controller's events, handled; true if there were any */
static bool
poll_events(void)
{
	uint32_t count = rd(GEVNTCOUNT) & 0xffff;
	bool any = count >= 4;

	while (count >= 4) {
		uint32_t e = *(volatile uint32_t *)(mem + EVT_OFF + evt_pos);

		evt_pos = (evt_pos + 4) % EVT_SIZE;
		seen_events++;
		count -= 4;
		wr(GEVNTCOUNT, 4);
		if (e & 1) {
			if (((e >> 1) & 0x7f) == 0) {
				device_event((e >> 8) & 0xf);
			}
		} else {
			unsigned ep = (e >> 1) & 0x1f, event = (e >> 6) & 0xf, status = (e >> 12) & 0xf;

			if (ep <= EP0_IN) {
				ep0_event(ep, event, status);
			} else {
				bulk_event(ep, event);
			}
		}
	}
	return any;
}

static bool
controller_start(void)
{
	uint32_t id = rd(GSNPSID);

	printf("zuma usb: DWC3 %#x (GSNPSID); DCTL %#x DSTS %#x GCTL %#x GUSB2PHYCFG %#x as found\n", id, rd(DCTL),
	    rd(DSTS), rd(GCTL), rd(GUSB2PHYCFG));
	printf("zuma usb: TX FIFOs (GTXFIFOSIZ0-3): %#x %#x %#x %#x; RX %#x; GHWPARAMS3 %#x\n", rd(0xc300), rd(0xc304),
	    rd(0xc308), rd(0xc30c), rd(0xc380), rd(0xc14c));
	if (id == 0 || id == ~0u) {
		printf("zuma usb: no DWC3 answers (clocks off?): off\n");
		return false;
	}
	/* stop what U-Boot's gadget left running, then the device controller's soft reset */
	wr(DCTL, rd(DCTL) & ~DCTL_RUN_STOP);
	for (unsigned i = 0; i < 100000 && !(rd(DSTS) & DSTS_DEVCTRLHLT); i++) {
		delay(1);
	}
	wr(DCTL, DCTL_CSFTRST);
	/* up to a second (Linux's dwc3 allows DWC_usb31 more than 50 ms: the clocks are synchronized first) */
	for (unsigned i = 0; i < 100000 && (rd(DCTL) & DCTL_CSFTRST); i++) {
		delay(10);
	}
	if (rd(DCTL) & DCTL_CSFTRST) {
		printf("zuma usb: the soft reset did not finish\n");
		return false;
	}
	wr(GCTL, (rd(GCTL) & ~GCTL_PRTCAP_MASK) | GCTL_PRTCAP_DEVICE);

	evt_pos = 0;
	wr(GEVNTADRLO, (uint32_t)(mem_pa + EVT_OFF));
	wr(GEVNTADRHI, (uint32_t)((mem_pa + EVT_OFF) >> 32));
	wr(GEVNTSIZ, GEVNTSIZ_INTMASK | EVT_SIZE);
	wr(GEVNTCOUNT, rd(GEVNTCOUNT) & 0xffff);

	wr(DCFG, rd(DCFG) & ~(0x3ffu));         /* high speed, address 0 */
	ep_cmd(EP0_OUT, CMD_DEPSTARTCFG, 0, 0, 0);
	config_ep(EP0_OUT, 0, 64, false);
	config_ep(EP0_IN, 0, 64, false);
	wr(DALEPENA, (1u << EP0_OUT) | (1u << EP0_IN));
	wr(DEVTEN, DEVTEN_DISCONN | DEVTEN_USBRST | DEVTEN_CONNDONE);
	ep0_setup_next();
	wr(DCTL, rd(DCTL) | DCTL_RUN_STOP);
	printf("zuma usb: running as Apple iPhone 05ac:12a8, serial %s\n", serial);
	return true;
}

/*
 * THE USB WATCHDOG (the tester, 11-09: a phone that lost its USB link could only be got back by hand): boot-arg
 * usb_lost_reboot=SECONDS -- no host talking usbmux to the phone for that long (the mux's bulk endpoints off: cable out,
 * a link that never came back; or a host that configured it and never sent a byte) restarts the phone, the file systems synced (reboot_kernel). With Android's slot
 * active that is Android, where adb reaches it again. The first enumeration gets 3 minutes; 0 (the default): off.
 */
extern int reboot_kernel(int howto, char *message);
static uint32_t lost_reboot_s;
static uint64_t last_good;

/*
 * The system is kept from sleeping while the cable gives power, from a computer or a charger (until 2026-12-22 a computer
 * alone: asleep, nobody follows the battery's temperature and voltage nor answers the charger). kern.hakios.usb_awake=0: it may sleep (for measuring that).
 */
extern volatile bool zuma_cable_power;                         /* zuma_battery.c */
extern void hakios_usb_awake(int on);                          /* iokit/Kernel/GenericARMPE.cpp */
extern bool hakios_cpus_ready;
static int usb_awake = 1;
SYSCTL_DECL(_kern_hakios);
SYSCTL_INT(_kern_hakios, OID_AUTO, usb_awake, CTLFLAG_RW | CTLFLAG_LOCKED, &usb_awake, 0,
    "no system sleep while the cable gives power");

int zuma_usb_host_state(void);

static void
usb_awake_check(void)
{
	static int held = -1;
	const int want = usb_awake && (zuma_cable_power || zuma_usb_host_state() > 0);         /* (a computer or a charger: its currents follow temperature and voltage) */

	if (want == held || !hakios_cpus_ready) {
		return;
	}
	held = want;
	hakios_usb_awake(want);
	printf("zuma usb: %s\n", want ? "power on the cable, or the phone a host: no system sleep" : "no power on the cable: the system may sleep");
}

static void
usb_watchdog(uint64_t now)
{
	static bool fired;
	uint64_t limit;

	if (lost_reboot_s == 0 || fired) {
		return;
	}
	/* (a host that has spoken usbmux since it configured the phone: a host that only configured it -- Windows' own
	 * driver when usbipd cannot take the device, 11-09 -- is no link this side can be reached over) */
	/* ... and a bus that is alive: the host's start-of-frame number (DSTS SOFFN, bits 3-16, a new one every 125 us)
	 * still moving -- a controller that lost its link without a disconnect event, or a host that went, leaves it still
	 * while the phone believes itself configured (11-09: Windows saw only a charger, and the watchdog waited) */
	/* ... unless that number does not move here at all: 11-10, DSTS read 0x82d4e0 at every status line from the
	 * enumeration on while the host sent hundreds of packets -- the condition never held, and EVERY test run restarted
	 * 180 s after the watchdog was armed (~200 s of uptime; the reset reason "APC Watchdog Early" is reboot_kernel's).
	 * Host packets arriving while it stands still for 2000 looks: it is no sign of a live bus on this controller and is
	 * left out (the rule before it: configured, and the host has sent usbmux data since) */
	static uint32_t last_frame, frame_still, out_at_still;
	static bool sof_useless;
	uint32_t frame = (rd(DSTS) >> 3) & 0x3fff;
	bool moving = frame != last_frame;

	last_frame = frame;
	if (moving) {
		frame_still = 0;
		out_at_still = seen_bulk_out;
	} else {
		frame_still++;
	}
	if (!sof_useless && frame_still >= 2000 && seen_bulk_out != out_at_still) {
		sof_useless = true;
		printf("zuma usb: the start-of-frame number stands still (DSTS %#x) while the host sends: not a sign of the bus "
		    "for usb_lost_reboot\n", rd(DSTS));
	}
	if (bulk_on && seen_bulk_out != bulk_out_at_config && (sof_useless || frame_still < 2000)) {   /* (2000 looks: 2 s or more) */
		last_good = now;
		return;
	}
	nanoseconds_to_absolutetime((uint64_t)lost_reboot_s * NSEC_PER_SEC, &limit);
	if (now > last_good && now - last_good > limit) {     /* (last_good is ahead during the first grace) */
		fired = true;
		printf("zuma usb: usb_lost_reboot: no host for %u s: restarting (to the active slot)\n", lost_reboot_s);
		(void)reboot_kernel(0 /* RB_AUTOBOOT */, (char *)"zuma usb: the USB link was lost");
	}
}

/* a fresh start of the controller, asked from elsewhere (the battery driver, when the cable comes back): done by the poll
 * thread, which owns the controller */
static volatile int restart_asked;

/*
 * THE eUSB2 LINK AGAIN (U-Boot's `eusb init`, cmd/hakios_eusb.c, as Google's Linux driver brings it up at every plug):
 * when the cable goes the repeater loses power, and the link between the SoC's eUSB2 PHY and it must be made again --
 * a restart of the controller alone left the host seeing nothing (11-09). The link control (ESS_CTL, 0x11100000) and
 * the PHY (0x11110000); the PMU's isolation bit stays as the bootloader left it (the SoC kept its power).
 */
#define USBCON_PHYS             0x11100000UL
#define EUSB_PHYS               0x11110000UL
#define USBCON_LINKCTRL         0x04
#define USBCON_LINK_CLKRST      0x0c
#define USBCON_UTMI_CTRL        0x10
#define EUSB_RST_CTRL           0x00
#define EUSB_CMN_CTRL           0x04
#define EUSB_PLLCFG0            0x08
#define EUSB_PLLCFG1            0x0c
#define EUSB_TXTUNE             0x14
#define EUSB_TESTSE             0x20
static vm_offset_t usbcon_regs, eusb_regs;

static void
clrset(vm_offset_t base, uint32_t off, uint32_t clr, uint32_t set)
{
	volatile uint32_t *r = (volatile uint32_t *)(base + off);

	*r = (*r & ~clr) | set;
}

static void
eusb_reinit(void)
{
	if (usbcon_regs == 0) {
		usbcon_regs = ml_io_map(USBCON_PHYS, 0x1000);
		eusb_regs = ml_io_map(EUSB_PHYS, 0x1000);
	}
	/* the link: Q-channel off, filters, a link reset, VBUS and B-session forced valid */
	clrset(usbcon_regs, USBCON_LINKCTRL, 1u << 8, 1u << 9 | 1u << 10 | 1u << 11 | 1u << 12);
	delay(500);
	clrset(usbcon_regs, USBCON_LINKCTRL, 0xf0, 1u << 8 | 0xf0);
	clrset(usbcon_regs, USBCON_LINK_CLKRST, 0, 1);
	delay(10);
	clrset(usbcon_regs, USBCON_LINK_CLKRST, 1, 0);
	clrset(usbcon_regs, USBCON_UTMI_CTRL, 0, 3);
	/* the eUSB2 PHY: held in reset, repeater mode at 19.2 MHz (PLL feedback 368), out of IDDQ, enabled, out of reset */
	clrset(eusb_regs, EUSB_RST_CTRL, 0, 1u << 0 | 1u << 1 | 1u << 4 | 1u << 5);
	clrset(eusb_regs, EUSB_CMN_CTRL, 7u << 4, 1u << 10);
	clrset(eusb_regs, EUSB_PLLCFG0, 0xfffu << 8, 368u << 8);
	clrset(eusb_regs, EUSB_PLLCFG1, 0xfu << 8, 0);
	clrset(eusb_regs, EUSB_TXTUNE, 3u << 1, 0);
	clrset(eusb_regs, EUSB_TESTSE, 1u << 6, 0);
	clrset(eusb_regs, EUSB_CMN_CTRL, 1u << 0, 0);
	delay(10);
	clrset(eusb_regs, EUSB_RST_CTRL, 1u << 0, 0);
	delay(10);
	clrset(eusb_regs, EUSB_CMN_CTRL, 0, 1u << 0);
	delay(3600);
	clrset(eusb_regs, EUSB_RST_CTRL, 1u << 4 | 1u << 5, 0);
	printf("zuma usb: the eUSB2 link made again: RST_CTRL %#x CMN_CTRL %#x LINKCTRL %#x UTMI_CTRL %#x\n",
	    *(volatile uint32_t *)(eusb_regs + EUSB_RST_CTRL), *(volatile uint32_t *)(eusb_regs + EUSB_CMN_CTRL),
	    *(volatile uint32_t *)(usbcon_regs + USBCON_LINKCTRL), *(volatile uint32_t *)(usbcon_regs + USBCON_UTMI_CTRL));
}

void zuma_usb_reconnect(void);
void
zuma_usb_reconnect(void)
{
	restart_asked = 1;
	zuma_usb_kick();
}

/*
 * TESTS OF THE WAY BACK, with no hands at the cable (boot-args, seconds after the start): usb_reinit_at -- the replug's
 * re-init (the eUSB2 link, the controller) with the cable in; usb_stop_at -- the phone off the bus, as a pulled cable,
 * for usb_lost_reboot to notice.
 */
static void
usb_tests(void)
{
	static bool parsed;
	static uint32_t reinit_s, stop_s;
	static uint64_t reinit_at, stop_at;
	uint64_t now = mach_absolute_time();

	if (!parsed) {
		parsed = true;
		PE_parse_boot_argn("usb_reinit_at", &reinit_s, sizeof(reinit_s));
		PE_parse_boot_argn("usb_stop_at", &stop_s, sizeof(stop_s));
		nanoseconds_to_absolutetime((uint64_t)reinit_s * NSEC_PER_SEC, &reinit_at);
		nanoseconds_to_absolutetime((uint64_t)stop_s * NSEC_PER_SEC, &stop_at);
	}
	if (reinit_s && now >= reinit_at) {
		reinit_s = 0;
		printf("zuma usb: usb_reinit_at: the way back after a replug, with the cable in\n");
		restart_asked = 1;
	}
	if (stop_s && now >= stop_at) {
		stop_s = 0;
		printf("zuma usb: usb_stop_at: off the bus (a test of usb_lost_reboot)\n");
		bulk_disable();
		wr(DCTL, rd(DCTL) & ~DCTL_RUN_STOP);
	}
}

/*
 * THE PORT AS A HOST (boot-arg zhost, zuma_host.h: the role, and the 5 V for what is plugged in; zuma_xhci.c: the host).
 * This thread owns the controller in both roles: asked for a host, it takes the device mode down, runs the host until it
 * is asked for the device mode again (or the host's half fails), and starts the device mode anew as after a replug, the
 * registers the host needed otherwise put back.
 */
extern bool zuma_xhci_init(void);
extern bool zuma_xhci_run(vm_offset_t dwc3, bool (*stay)(void), void (*wait)(uint32_t ms));
extern void zuma_xhci_irq(void);
extern int zuma_xhci_connected(void);
bool zuma_usb_host(bool on);
int zuma_usb_host_state(void);

#define GSBUSCFG0               0xc100
#define GUCTL1                  0xc11c
#define GUCTL                   0xc12c
#define GFLADJ                  0xc630
#define GCTL_PRTCAP_HOST        (1u << 12)

static uint32_t host_arg;
static bool host_memory;
static bool host_ready;                 /* the thread runs and the host has its memory */
static volatile bool host_wanted, host_on, host_failed;
static volatile uint32_t host_events;

/* the port a host's or a device's from now on; false: it cannot be a host's */
bool
zuma_usb_host(bool on)
{
	if (on && !host_ready) {
		return false;
	}
	host_wanted = on;
	zuma_usb_kick();
	return true;
}

/* -1 the host failed; 0 it does not run (yet); 1 it runs, nothing plugged in; 2 with something */
int
zuma_usb_host_state(void)
{
	return host_failed ? -1 : !host_on ? 0 : zuma_xhci_connected() > 0 ? 2 : 1;
}

static bool
host_stays(void)
{
	usb_awake_check();
	return host_wanted;
}

static void
host_wait(uint32_t ms)
{
	uint64_t limit;

	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &limit);
	assert_wait_deadline((event_t)&usb_wake_ev, THREAD_UNINT, limit);
	const bool kicked = os_atomic_xchg(&usb_kicked, 0, relaxed) != 0;
	const bool events = os_atomic_xchg(&host_events, 0, relaxed) != 0;
	if (kicked || events) {
		clear_wait(current_thread(), THREAD_AWAKENED);
		return;
	}
	(void)thread_block(THREAD_CONTINUE_NULL);
}

static void
host_run(void)
{
	static const uint16_t kept[] = { GSBUSCFG0, GUCTL1, GUCTL, GFLADJ, GUSB2PHYCFG, GCTL };
	uint32_t was[sizeof(kept) / sizeof(kept[0])];

	printf("zuma usb: the port is a host's\n");
	bulk_disable();
	wr(GEVNTSIZ, rd(GEVNTSIZ) | GEVNTSIZ_INTMASK);
	wr(DCTL, rd(DCTL) & ~DCTL_RUN_STOP);
	for (unsigned i = 0; i < 20000 && !(rd(DSTS) & DSTS_DEVCTRLHLT); i++) {
		delay(1);
	}
	for (unsigned i = 0; i < sizeof(kept) / sizeof(kept[0]); i++) {
		was[i] = rd(kept[i]);
	}
	eusb_reinit();
	wr(DCTL, DCTL_CSFTRST);
	for (unsigned i = 0; i < 100000 && (rd(DCTL) & DCTL_CSFTRST); i++) {
		delay(10);
	}
	/*
	 * As Google's dwc3_exynos_core_init() and dwc3_otg_set_host_mode(): no bursts of undefined length; sparse control
	 * transfers, no extra delay, the timeout of 200; the frame's length from the 19.2 MHz reference (0x20, 12 + 1);
	 * the PHY awake and its free-running clock not counted on.
	 */
	wr(GSBUSCFG0, rd(GSBUSCFG0) & ~1u);
	wr(GUCTL, (rd(GUCTL) & ~(0x7ffu | 0x3ffu << 22)) | 0x34u << 22 | 1u << 21 | 1u << 17 | 1u << 14 | 200);
	wr(GUCTL1, (rd(GUCTL1) & ~(7u << 21)) | 1u << 21);
	wr(GFLADJ, (rd(GFLADJ) & ~(0x7fu << 24 | 0x3fffu << 8 | 0x3fu)) | 1u << 31 | 0xcu << 24 | 1u << 23 | 1u << 7 | 0x20);
	wr(GUSB2PHYCFG, rd(GUSB2PHYCFG) & ~(1u << 30 | 1u << 8 | 1u << 6));
	wr(GCTL, (rd(GCTL) & ~(GCTL_PRTCAP_MASK | 1u << 10)) | GCTL_PRTCAP_HOST);
	printf("zuma usb: host: GCTL %#x GUCTL %#x GUCTL1 %#x GFLADJ %#x GUSB2PHYCFG %#x VER_NUMBER %#x\n", rd(GCTL), rd(GUCTL),
	    rd(GUCTL1), rd(GFLADJ), rd(GUSB2PHYCFG), rd(0xc1a0));

	host_on = true;
	if (!zuma_xhci_run(regs, host_stays, host_wait)) {
		host_failed = true;
	}
	host_on = false;

	for (unsigned i = 0; i < sizeof(kept) / sizeof(kept[0]); i++) {
		wr(kept[i], was[i]);
	}
	wr(GCTL, (rd(GCTL) & ~GCTL_PRTCAP_MASK) | GCTL_PRTCAP_DEVICE);
	printf("zuma usb: the port is a device's again%s\n", host_failed ? " (the host failed)" : "");
	restart_asked = 1;                      /* (the loop's: the link made again, the device mode started) */
	last_good = mach_absolute_time();
}

/* the event buffer has events: masked until the thread has read them (as Linux's dwc3_interrupt / thread_interrupt) */
static void
usb_interrupt(__unused void *context, __unused uint32_t intid)
{
	if (host_on) {
		zuma_xhci_irq();
		host_events = 1;
	} else {
		wr(GEVNTSIZ, rd(GEVNTSIZ) | GEVNTSIZ_INTMASK);
	}
	usb_irqs++;
	thread_wakeup((event_t)&usb_wake_ev);
}

/* until an event, a kick or LIMIT (mach time) */
static void
usb_wait(uint64_t limit)
{
	assert_wait_deadline((event_t)&usb_wake_ev, THREAD_UNINT, limit);
	const bool kicked = os_atomic_xchg(&usb_kicked, 0, relaxed) != 0;     /* (a kick before the wait was set) */
	wr(GEVNTSIZ, rd(GEVNTSIZ) & ~GEVNTSIZ_INTMASK);
	if (kicked || (rd(GEVNTCOUNT) & 0xffff) != 0 || restart_asked) {
		clear_wait(current_thread(), THREAD_AWAKENED);
		return;
	}
	usb_sleeps++;
	(void)thread_block(THREAD_CONTINUE_NULL);
}

static void
zuma_usb_thread(__unused void *parameter, __unused wait_result_t result)
{
	usb_grp = lck_grp_alloc_init("zuma usb", LCK_GRP_ATTR_NULL);
	txq_lock = lck_mtx_alloc_init(usb_grp, LCK_ATTR_NULL);
	zuma_usbmux_init();
	zuma_ptp_init();
	/*
	 * The Pixel 8 (2026-11-23): its U-Boot has no `eusb init` yet, so nothing has made the eUSB2 link when the kernel
	 * starts, and the soft reset waits on the PHY's clock for good ("the soft reset did not finish"). The link made
	 * here, as after a replug, and the controller started again.
	 */
	bool started = controller_start();

	if (!started) {
		printf("zuma usb: the eUSB2 link made here, and the controller started again\n");
		eusb_reinit();
		started = controller_start();
	}
	if (!started) {
		start_result = 0;
		for (unsigned i = 0; i < 24; i++) {     /* on the screen (-v) for two minutes: why there is no USB */
			printf("zuma usb: NOT STARTED (GSNPSID %#x DCTL %#x DSTS %#x GCTL %#x)\n", rd(GSNPSID), rd(DCTL),
			    rd(DSTS), rd(GCTL));
			delay_for_interval(5000, NSEC_PER_MSEC);
		}
		return;
	}
	start_result = 1;
	/*
	 * Polled: while transfers come and go, the controller is looked at again after 20 us (a 16 KB transfer takes about
	 * 300 us at high speed: the bus stays busy); after 20 ms with nothing, once a millisecond. A millisecond between
	 * every look held AFC to 6-8 MB/s, one transfer a millisecond.
	 */
	uint64_t now, last_busy = 0, next_status = 0, next_summary, busy_window, five_s, ten_min, fifty_ms;
	unsigned statuses = 0;
	uint32_t poll = 0;

	PE_parse_boot_argn("usb_poll", &poll, sizeof(poll));
	if (!poll) {
		kern_return_t kr = gic_v3_spi_attach(DWC3_INTID, false, usb_interrupt, NULL);
		usb_irq_on = kr == KERN_SUCCESS;
		printf("zuma usb: by interrupt %u: %s (%d)\n", DWC3_INTID, usb_irq_on ? "on" : "off, polled", kr);
	}
	nanoseconds_to_absolutetime(50 * NSEC_PER_MSEC, &fifty_ms);

	PE_parse_boot_argn("usb_lost_reboot", &lost_reboot_s, sizeof(lost_reboot_s));
	{
		uint64_t grace;
		/* (the first enumeration: 3 minutes, or the limit if longer, from here) */
		nanoseconds_to_absolutetime((uint64_t)(180 > lost_reboot_s ? 180 - lost_reboot_s : 0) * NSEC_PER_SEC, &grace);
		last_good = mach_absolute_time() + grace;
	}
	if (lost_reboot_s) {
		printf("zuma usb: usb_lost_reboot=%u: the phone restarts after that long with no host\n", lost_reboot_s);
	}
	nanoseconds_to_absolutetime(20 * NSEC_PER_MSEC, &busy_window);
	nanoseconds_to_absolutetime(5 * NSEC_PER_SEC, &five_s);
	nanoseconds_to_absolutetime(600 * NSEC_PER_SEC, &ten_min);
	next_summary = mach_absolute_time() + ten_min;
	host_ready = host_arg == 1 && host_memory;
	for (;;) {
		usb_tests();
		if (!host_wanted) {
			host_failed = false;
		} else if (!host_failed) {
			host_run();
		}
		if (restart_asked) {
			restart_asked = 0;
			printf("zuma usb: started again (the cable came back)\n");
			bulk_disable();
			wr(DCTL, rd(DCTL) & ~DCTL_RUN_STOP);            /* (off the bus while the link is made again) */
			eusb_reinit();
			(void)controller_start();
			statuses = 0;           /* (the status lines again, to see the new link come up) */
		}
		const bool events = poll_events();
		bool busy = events;

		usb_watchdog(mach_absolute_time());
		usb_awake_check();

		busy = tx_service() || busy;
		busy = ptp_service() || busy;
		now = mach_absolute_time();
		if (busy) {
			last_busy = now;
		}
		if (now >= next_status && statuses < 24) {      /* every 5 s for two minutes: on the screen with -v */
			statuses++;
			next_status = now + five_s;
			printf("zuma usb: DCTL %#x DSTS %#x DCFG %#x: %u events, %u setups, %u bulk OUT, %s%s\n", rd(DCTL),
			    rd(DSTS), rd(DCFG), seen_events, seen_setups, seen_bulk_out, bulk_on ? "configured" :
			    "not configured", ptp_failed ? "; PTP off" : "");
		}
		if (now >= next_summary) {                      /* and every ten minutes after */
			next_summary = now + ten_min;
			printf("zuma usb: %u setups, %u bulk OUT transfers (%u bytes); %llu interrupts, %llu sleeps, %llu kicks\n",
			    seen_setups, seen_bulk_out, bulk_out_bytes, usb_irqs, usb_sleeps, usb_kicks);
		}
		if (usb_irq_on) {
			/* (a transfer in flight ends with an event; a new packet kicks) */
			if (!events) {
				usb_wait(now + fifty_ms);
			}
		} else if (now - last_busy < busy_window) {
			delay(20);
		} else {
			delay_for_interval(1, NSEC_PER_MSEC);
		}
	}
}

static void
zuma_usb_start(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	thread_t thread;

	if (kernel_thread_start(zuma_usb_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "zuma_usb_thread");
		thread_deallocate(thread);
	} else {
		printf("zuma usb: no thread\n");
	}
}

void
hakios_zuma_usbmux_init(void)
{
	uint64_t deadline;
	vm_offset_t cached = 0;
	static thread_call_t start;

	PE_parse_boot_argn("usb_serial", serial, sizeof(serial));
	{
		DTEntry chosen;
		const void *sn = NULL;
		unsigned int size = 0;

		if (SecureDTLookupEntry(NULL, "/product", &chosen) == kSuccess &&
		    SecureDTGetProperty(chosen, "serial-number", &sn, &size) == kSuccess && sn != NULL && size > 0) {
			size = MIN(size, (unsigned int)sizeof(serial) - 1);
			memcpy(serial, sn, size);
			serial[size] = 0;
		}
	}
	regs = ml_io_map(DWC3_PHYS, DWC3_SIZE);
	if (kmem_alloc_contig(kernel_map, &cached, MEM_SIZE, MEM_SIZE - 1, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_PERMANENT,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("zuma usb: no memory for the controller; off\n");
		return;
	}
	FlushPoC_DcacheRegion(cached, MEM_SIZE);
	mem_pa = kvtophys(cached);
	mem = ml_io_map_wcomb((vm_offset_t)mem_pa, MEM_SIZE);
	if (!regs || !mem) {
		printf("zuma usb: could not map the controller or its memory; off\n");
		return;
	}
	bzero((void *)mem, MEM_SIZE);
	PE_parse_boot_argn("zhost", &host_arg, sizeof(host_arg));
	host_memory = host_arg == 1 && zuma_xhci_init();
	/* its own thread once the kernel is up, two seconds from now */
	start = thread_call_allocate(zuma_usb_start, NULL);
	clock_interval_to_deadline(2, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(start, deadline);
}

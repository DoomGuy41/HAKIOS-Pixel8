/*
 * The Pixel 8's USB-C port as a HOST (boot-arg zhost): zuma's DWC3 (usb@11210000) with its xHCI half in charge, for
 * what is plugged into the phone: keyboards, mice, hubs. USB 2 only (the SuperSpeed PHY stays detached, as in device
 * mode: zuma_usbdev.c, zu_phy_init()).
 *
 * IOUSBHostFamily is not open source, so nothing of Apple's enumerates here. This is a small host stack of our own: the
 * controller (xHCI 1.1), enumeration, hubs (polled, up to five deep, with the transaction translators' addresses for
 * slow devices behind a fast hub), and HID. A HID interface goes where a Bluetooth keyboard goes: /dev/hakios-hid
 * (hid.c) with its own report descriptor, and code of ours in backboardd makes it a HID service of iOS. Every other
 * interface is said in the log, by its class, and left alone.
 *
 * It runs on zuma_usbmux.c's thread, which owns the controller: zuma_xhci_run() returns when the port is no host's any
 * more (STAY says so) or when the controller fails. All waiting is by WAIT, woken by the controller's interrupt.
 *
 * Memory: one physically contiguous piece through a non-cacheable mapping, as in zuma_usbmux.c (the controller is not
 * coherent). Registers and contexts are named as in the xHCI specification.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <os/atomic_private.h>
#include <sys/systm.h>
#include <sys/board/input.h>
#include <vm/vm_kern.h>
#if __has_include(<vm/vm_kern_xnu.h>)
#include <vm/vm_kern_xnu.h>
#endif

extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
extern vm_offset_t kvtophys(vm_offset_t va);

bool zuma_xhci_init(void);
bool zuma_xhci_run(vm_offset_t dwc3, bool (*stay)(void), void (*wait)(uint32_t ms));
void zuma_xhci_irq(void);
int zuma_xhci_connected(void);

/* capability, operational (from CAPLENGTH) and runtime (from RTSOFF) registers */
#define HCSPARAMS1              0x04
#define HCSPARAMS2              0x08
#define HCCPARAMS1              0x10
#define DBOFF                   0x14
#define RTSOFF                  0x18
#define USBCMD                  0x00
#define USBSTS                  0x04
#define CRCR                    0x18
#define DCBAAP                  0x30
#define CONFIG                  0x38
#define PORTSC(p)               (0x400 + 0x10 * ((p) - 1))
#define IMAN                    0x20
#define IMOD                    0x24
#define ERSTSZ                  0x28
#define ERSTBA                  0x30
#define ERDP                    0x38

#define CMD_RUN                 (1u << 0)
#define CMD_HCRST               (1u << 1)
#define CMD_INTE                (1u << 2)
#define CMD_HSEE                (1u << 3)
#define STS_HCH                 (1u << 0)
#define STS_HSE                 (1u << 2)
#define STS_EINT                (1u << 3)
#define STS_CNR                 (1u << 11)
#define STS_HCE                 (1u << 12)

#define PORT_CCS                (1u << 0)
#define PORT_PED                (1u << 1)
#define PORT_PR                 (1u << 4)
#define PORT_PP                 (1u << 9)
#define PORT_CSC                (1u << 17)
#define PORT_PRC                (1u << 21)
#define PORT_CHANGES            0x00FE0000u
#define PORT_KEEP               0x0E00C200u     /* power, indicator, wake: what a write must repeat */
#define PORT_SPEED(v)           (((v) >> 10) & 0xF)

#define T_NORMAL                1u
#define T_SETUP                 2u
#define T_DATA                  3u
#define T_STATUS                4u
#define T_LINK                  6u
#define T_ENABLE_SLOT           9u
#define T_DISABLE_SLOT          10u
#define T_ADDRESS_DEVICE        11u
#define T_CONFIGURE_EP          12u
#define T_EVALUATE_CTX          13u
#define T_RESET_EP              14u
#define T_STOP_EP               15u
#define T_SET_DEQUEUE           16u
#define T_EV_TRANSFER           32u
#define T_EV_COMMAND            33u
#define TYPE(t)                 ((t) << 10)
#define TRB_ISP                 (1u << 2)
#define TRB_IOC                 (1u << 5)
#define TRB_IDT                 (1u << 6)
#define TRB_IN                  (1u << 16)

#define CC_SUCCESS              1
#define CC_SHORT                13

enum { SPEED_FULL = 1, SPEED_LOW, SPEED_HIGH, SPEED_SUPER };

/* the piece of memory */
#define SLOTS                   8u
#define X_DCBAA                 0x0000u
#define X_SCRATCHES             0x0800u
#define X_ERST                  0x0C00u
#define X_CMDS                  0x1000u
#define X_EVENTS                0x2000u
#define RING_N                  256u            /* the command and the event ring: 4 KiB each */
#define X_DEV(slot)             (0x4000u + ((slot) - 1) * 0x8000u)
#define D_CTX                   0x0000u         /* the device context, the controller's */
#define D_IN                    0x1000u         /* the input context, ours */
#define D_EP0                   0x2000u         /* endpoint 0's ring */
#define EP0_N                   64u
#define D_RING(i)               (0x2400u + (i) * 0x100u)
#define INT_N                   16u
#define D_REPORT(i)             (0x3000u + (i) * 0x400u)
#define REPORT_MAX              0x400u
#define D_BUF                   0x4000u         /* endpoint 0's data stage */
#define BUF_MAX                 0x1000u
#define X_SCRATCH               (0x4000u + SLOTS * 0x8000u)
#define SCRATCH_MAX             16u
#define X_SIZE                  (X_SCRATCH + SCRATCH_MAX * 0x1000u)

#define HIDS                    4u              /* a device's HID interfaces */
#define HUB_PORTS               15u
#define ROOT_PORTS              4u
#define TRIES                   3u              /* a device that does not enumerate: then left until unplugged */

struct ring {
	uint32_t at;                            /* in the piece of memory */
	uint32_t n, next, cycle;
};

struct hid {
	struct ring ring;
	uint32_t id;                            /* its number at /dev/hakios-hid; 0: none */
	uint32_t length;                        /* what a transfer asks for */
	uint8_t dci, address, interface, errors;
	bool fault, off;
};

struct port {
	uint8_t slot, tries;
	uint64_t since;                         /* connected since; 0: nothing there */
};

struct device {
	bool used, hub;
	uint8_t slot, speed, root, level, tt_slot, tt_port, mps0, nports, nhids;
	uint32_t route;
	uint16_t vendor, product, version;
	char name[48], maker[48];
	struct ring ep0;
	struct hid hid[HIDS];
	struct port port[HUB_PORTS + 1];        /* (a hub's: from 1) */
};

static vm_offset_t mem, cap, op, rt, db;
static uint64_t mem_pa;
static uint32_t ctx_size, nroot, ev_next, ev_cycle;
static struct ring cmds;
static bool usb2_port[ROOT_PORTS + 1];
static struct port root[ROOT_PORTS + 1];
static struct device devices[SLOTS + 1];        /* by slot */
static uint8_t conf[BUF_MAX];
static volatile bool irq_on;
static bool dead;
static volatile int connected;
static uint32_t next_id = 0x1000;               /* (MiniIOHIDResource.cpp numbers its own from 1) */
static bool (*x_stay)(void);
static void (*x_wait)(uint32_t ms);

static inline uint32_t r32(vm_offset_t a) { return *(volatile uint32_t *)a; }
static inline void w32(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; }
static inline volatile uint32_t *at(uint32_t off) { return (volatile uint32_t *)(mem + off); }
static inline void barrier(void) { __builtin_arm_dsb(0xf); }

static void
w64(vm_offset_t a, uint64_t v)
{
	w32(a, (uint32_t)v);
	w32(a + 4, (uint32_t)(v >> 32));
}

static uint64_t
ms_from_now(uint32_t ms)
{
	uint64_t t;

	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &t);
	return t;
}

/* ---- rings ---------------------------------------------------------------------------------------------------------- */

static void
ring_make(struct ring *r, uint32_t off, uint32_t n)
{
	bzero((void *)(mem + off), n * 16);
	r->at = off;
	r->n = n;
	r->next = 0;
	r->cycle = 1;
}

/* a TRB on the ring; its physical address */
static uint64_t
ring_put(struct ring *r, uint64_t ptr, uint32_t status, uint32_t control)
{
	volatile uint32_t *t = at(r->at + r->next * 16);
	const uint64_t pa = mem_pa + r->at + r->next * 16;

	t[0] = (uint32_t)ptr;
	t[1] = (uint32_t)(ptr >> 32);
	t[2] = status;
	barrier();
	t[3] = control | r->cycle;
	if (++r->next == r->n - 1) {
		t = at(r->at + r->next * 16);
		t[0] = (uint32_t)(mem_pa + r->at);
		t[1] = (uint32_t)((mem_pa + r->at) >> 32);
		t[2] = 0;
		barrier();
		t[3] = TYPE(T_LINK) | 2 /* toggle the cycle */ | r->cycle;
		r->next = 0;
		r->cycle ^= 1;
	}
	return pa;
}

static void
doorbell(uint32_t slot, uint32_t target)
{
	barrier();
	w32(db + 4 * slot, target);
}

static void report_done(struct device *d, unsigned dci, unsigned code, uint32_t left);

/* the next event, copied; false when there is none */
static bool
event_take(uint32_t e[4])
{
	volatile uint32_t *t = at(X_EVENTS + ev_next * 16);
	const uint32_t c = t[3];

	if ((c & 1) != ev_cycle) {
		return false;
	}
	barrier();
	e[0] = t[0];
	e[1] = t[1];
	e[2] = t[2];
	e[3] = c;
	if (++ev_next == RING_N) {
		ev_next = 0;
		ev_cycle ^= 1;
	}
	w64(rt + ERDP, (mem_pa + X_EVENTS + ev_next * 16) | 8 /* event handler busy: let go */);
	return true;
}

/* an event nobody waits for: a report; a port's change is seen by looking at the ports */
static void
event_other(const uint32_t e[4])
{
	const uint32_t slot = e[3] >> 24, dci = (e[3] >> 16) & 0x1F;

	if (((e[3] >> 10) & 0x3F) == T_EV_TRANSFER && slot >= 1 && slot <= SLOTS && devices[slot].used && dci > 1) {
		report_done(&devices[slot], dci, e[2] >> 24, e[2] & 0xFFFFFF);
	}
}

static void
pause_ms(uint32_t ms)
{
	const uint64_t end = ms_from_now(ms);
	uint32_t e[4];

	do {
		while (event_take(e)) {
			event_other(e);
		}
		x_wait(MIN(ms, 10u));
	} while (mach_absolute_time() < end);
}

/* ---- commands ------------------------------------------------------------------------------------------------------- */

/* a command and its completion code (1: done), negative when none came; the slot it names in *SLOT */
static int
command(uint64_t ptr, uint32_t control, uint32_t *slot)
{
	uint64_t end, pa;
	uint32_t e[4];
	bool leaving = false;

	if (dead) {
		return -1;
	}
	pa = ring_put(&cmds, ptr, 0, control);
	doorbell(0, 0);
	end = ms_from_now(6000);                /* (Address Device waits for the device: up to 5 s) */
	for (;;) {
		while (event_take(e)) {
			if (((e[3] >> 10) & 0x3F) == T_EV_COMMAND && (((uint64_t)e[1] << 32) | (e[0] & ~0xFu)) == pa) {
				if (slot != NULL) {
					*slot = e[3] >> 24;
				}
				return (int)(e[2] >> 24);
			}
			event_other(e);
		}
		if (!x_stay() && !leaving) {            /* (the port is needed back: not the whole time for a device that went) */
			leaving = true;
			end = ms_from_now(200);
		}
		if ((r32(op + USBSTS) & (STS_HSE | STS_HCE)) || mach_absolute_time() >= end) {
			printf("zuma xhci: command %u did not finish (USBSTS %#x)\n", (control >> 10) & 0x3F, r32(op + USBSTS));
			dead = true;
			return -1;
		}
		x_wait(10);
	}
}

/* an endpoint that stopped at an error (HALTED) or that is to be stopped: its ring goes on from where the next TRB goes */
static bool
endpoint_again(struct device *d, unsigned dci, struct ring *r, bool halted)
{
	const uint32_t where = (uint32_t)d->slot << 24 | dci << 16;
	int c = command(0, TYPE(halted ? T_RESET_EP : T_STOP_EP) | where, NULL);

	if (c != CC_SUCCESS && halted) {        /* (it was not halted after all) */
		c = command(0, TYPE(T_STOP_EP) | where, NULL);
	}
	return command((mem_pa + r->at + r->next * 16) | r->cycle, TYPE(T_SET_DEQUEUE) | where, NULL) == CC_SUCCESS;
}

/* ---- control transfers ---------------------------------------------------------------------------------------------- */

/* the bytes moved (in: at X_DEV(slot) + D_BUF), or the completion code negated; -100: no answer in a second */
static int
control(struct device *d, uint8_t type, uint8_t request, uint16_t value, uint16_t index, uint16_t length)
{
	const bool in = (type & 0x80) != 0;
	const uint64_t end = ms_from_now(1000);
	uint32_t e[4], left = 0;

	if (dead || length > BUF_MAX) {
		return -100;
	}
	ring_put(&d->ep0, type | (uint32_t)request << 8 | (uint32_t)value << 16 | (uint64_t)(index | (uint32_t)length << 16) << 32, 8,
	    TYPE(T_SETUP) | TRB_IDT | (length == 0 ? 0 : in ? 3u << 16 : 2u << 16));
	if (length != 0) {
		ring_put(&d->ep0, mem_pa + X_DEV(d->slot) + D_BUF, length, TYPE(T_DATA) | TRB_ISP | (in ? TRB_IN : 0));
	}
	ring_put(&d->ep0, 0, 0, TYPE(T_STATUS) | TRB_IOC | (length == 0 || !in ? TRB_IN : 0));
	doorbell(d->slot, 1);
	for (;;) {
		while (event_take(e)) {
			const int code = (int)(e[2] >> 24);

			if (((e[3] >> 10) & 0x3F) != T_EV_TRANSFER || e[3] >> 24 != d->slot || ((e[3] >> 16) & 0x1F) != 1) {
				event_other(e);
				continue;
			}
			if (code == CC_SHORT) {
				left = e[2] & 0xFFFFFF;         /* (the data stage's; the status stage's event follows) */
				continue;
			}
			if (code == CC_SUCCESS) {
				return (int)(length - MIN(left, length));
			}
			endpoint_again(d, 1, &d->ep0, true);
			return -code;
		}
		if (!x_stay() || (r32(op + USBSTS) & (STS_HSE | STS_HCE)) || mach_absolute_time() >= end) {
			endpoint_again(d, 1, &d->ep0, false);
			return -100;
		}
		x_wait(10);
	}
}

static int
descriptor(struct device *d, uint8_t type, uint8_t request_type, uint8_t index, uint16_t windex, uint8_t *to, uint16_t length)
{
	int n = control(d, request_type, 6 /* GET_DESCRIPTOR */, (uint16_t)(type << 8 | index), windex, length);

	if (n > 0) {
		memcpy(to, (void *)(mem + X_DEV(d->slot) + D_BUF), (size_t)n);
	}
	return n;
}

/* a string descriptor in English, its plain characters alone (it goes into XML and the log) */
static void
string_get(struct device *d, uint8_t index, char *to, size_t size)
{
	uint8_t s[255];
	size_t k = 0;
	int n;

	to[0] = 0;
	if (index == 0 || (n = descriptor(d, 3, 0x80, index, 0x0409, s, sizeof(s))) < 4) {
		return;
	}
	for (int i = 2; i + 1 < MIN(n, s[0]) && k + 1 < size; i += 2) {
		const uint8_t c = s[i];

		if (s[i + 1] == 0 && c >= ' ' && c < 0x7F && c != '<' && c != '>' && c != '&' && c != '"') {
			to[k++] = (char)c;
		}
	}
	to[k] = 0;
}

/* ---- contexts ------------------------------------------------------------------------------------------------------- */

/* context N of the input context: 0 the control one, 1 the slot's, 1 + DCI an endpoint's */
static volatile uint32_t *
input_ctx(struct device *d, unsigned n)
{
	return at(X_DEV(d->slot) + D_IN + n * ctx_size);
}

static void
input_clear(struct device *d)
{
	bzero((void *)(mem + X_DEV(d->slot) + D_IN), 33 * ctx_size);
}

static void
input_slot(struct device *d, unsigned entries)
{
	volatile uint32_t *s = input_ctx(d, 1);

	s[0] = d->route | (uint32_t)d->speed << 20 | (d->hub ? 1u << 26 : 0) | entries << 27;
	s[1] = (uint32_t)d->root << 16 | (d->hub ? (uint32_t)d->nports << 24 : 0);
	s[2] = d->tt_slot | (uint32_t)d->tt_port << 8;
}

static void
input_ep0(struct device *d)
{
	volatile uint32_t *c = input_ctx(d, 2);
	const uint64_t ring = (mem_pa + d->ep0.at + d->ep0.next * 16) | d->ep0.cycle;

	c[1] = 3u << 1 | 4u << 3 /* control */ | (uint32_t)d->mps0 << 16;
	c[2] = (uint32_t)ring;
	c[3] = (uint32_t)(ring >> 32);
	c[4] = 8;
}

static int
with_input(struct device *d, uint32_t type)
{
	return command(mem_pa + X_DEV(d->slot) + D_IN, TYPE(type) | (uint32_t)d->slot << 24, NULL);
}

/* ---- HID ------------------------------------------------------------------------------------------------------------ */

/* what a keyboard and a mouse send in the boot protocol (HID 1.11, appendix B), for one whose own descriptor does not come */
static const uint8_t boot_keyboard[] = {
	0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81,
	0x02, 0x95, 0x01, 0x75, 0x08, 0x81, 0x01, 0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x05, 0x07, 0x19, 0x00, 0x2A,
	0xFF, 0x00, 0x81, 0x00, 0xC0,
};
static const uint8_t boot_mouse[] = {
	0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00, 0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95,
	0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75, 0x05, 0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F,
	0x75, 0x08, 0x95, 0x02, 0x81, 0x06, 0xC0, 0xC0,
};

static void
report_ask(struct device *d, unsigned i)
{
	struct hid *h = &d->hid[i];

	ring_put(&h->ring, mem_pa + X_DEV(d->slot) + D_REPORT(i), h->length, TYPE(T_NORMAL) | TRB_ISP | TRB_IOC);
	doorbell(d->slot, h->dci);
}

static void
report_done(struct device *d, unsigned dci, unsigned code, uint32_t left)
{
	for (unsigned i = 0; i < d->nhids; i++) {
		struct hid *h = &d->hid[i];

		if (h->dci != dci || h->id == 0 || h->off) {
			continue;
		}
		if (code != CC_SUCCESS && code != CC_SHORT) {
			h->fault = true;                /* (seen to in the loop: that takes commands of its own) */
			return;
		}
		h->errors = 0;
		if (left < h->length) {
			hakios_hid_post(HAKIOS_HID_REPORT, h->id, mach_absolute_time(), (void *)(mem + X_DEV(d->slot) + D_REPORT(i)),
			    h->length - left);
		}
		report_ask(d, i);
		return;
	}
}

/* an endpoint after an error: made to go on, ten times in a row at most */
static void
report_fault(struct device *d, unsigned i)
{
	struct hid *h = &d->hid[i];

	h->fault = false;
	if (++h->errors > 10 || !endpoint_again(d, h->dci, &h->ring, true)) {
		printf("zuma xhci: slot %u: endpoint %#x keeps failing: left alone\n", d->slot, h->address);
		h->off = true;
		return;
	}
	(void)control(d, 0x02, 1 /* CLEAR_FEATURE */, 0 /* ENDPOINT_HALT */, h->address, 0);
	report_ask(d, i);
}

/* the interface told to /dev/hakios-hid: its properties, as IOCFSerialize writes a dictionary */
static void
hid_tell(struct device *d, struct hid *h, const uint8_t *desc, uint32_t length)
{
	static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	const size_t size = 1024 + (length + 2) / 3 * 4;
	char *xml = kalloc_data(size, Z_WAITOK | Z_ZERO);
	size_t n;

	if (xml == NULL) {
		return;
	}
	n = (size_t)scnprintf(xml, size, "<dict><key>Transport</key><string>USB</string><key>VendorID</key><integer size=\"32\">%#x</integer>"
	    "<key>ProductID</key><integer size=\"32\">%#x</integer><key>VersionNumber</key><integer size=\"32\">%#x</integer>"
	    "<key>Product</key><string>%s</string><key>Manufacturer</key><string>%s</string><key>ReportDescriptor</key><data>",
	    d->vendor, d->product, d->version, d->name[0] ? d->name : "USB device", d->maker);
	for (uint32_t i = 0; i < length; i += 3) {
		const uint32_t left = length - i;
		const uint32_t v = (uint32_t)desc[i] << 16 | (left > 1 ? (uint32_t)desc[i + 1] << 8 : 0) | (left > 2 ? desc[i + 2] : 0);

		xml[n++] = digits[v >> 18];
		xml[n++] = digits[(v >> 12) & 63];
		xml[n++] = left > 1 ? digits[(v >> 6) & 63] : '=';
		xml[n++] = left > 2 ? digits[v & 63] : '=';
	}
	n += (size_t)scnprintf(xml + n, size - n, "</data></dict>");
	h->id = next_id++;
	hakios_hid_post(HAKIOS_HID_ADD, h->id, mach_absolute_time(), xml, (uint32_t)n + 1);
	kfree_data(xml, size);
}

/* ---- enumeration ---------------------------------------------------------------------------------------------------- */

static void
device_gone(struct device *d)
{
	if (!d->used) {
		return;
	}
	for (unsigned p = 1; d->hub && p <= d->nports; p++) {
		if (d->port[p].slot != 0) {
			device_gone(&devices[d->port[p].slot]);
		}
	}
	for (unsigned i = 0; i < d->nhids; i++) {
		if (d->hid[i].id != 0) {
			hakios_hid_post(HAKIOS_HID_REMOVE, d->hid[i].id, mach_absolute_time(), NULL, 0);
			d->hid[i].id = 0;
		}
	}
	printf("zuma xhci: slot %u gone (\"%s\")\n", d->slot, d->name);
	if (!dead) {
		(void)command(0, TYPE(T_DISABLE_SLOT) | (uint32_t)d->slot << 24, NULL);
	}
	at(X_DCBAA)[2 * d->slot] = at(X_DCBAA)[2 * d->slot + 1] = 0;
	d->used = false;
}

static bool
hub_start(struct device *d, uint8_t config)
{
	uint8_t h[16] = { 0 };
	int n;

	if (control(d, 0x00, 9 /* SET_CONFIGURATION */, config, 0, 0) < 0 ||
	    (n = descriptor(d, 0x29, 0xA0, 0, 0, h, sizeof(h))) < 7 || h[2] == 0) {
		return false;
	}
	d->hub = true;
	d->nports = MIN(h[2], HUB_PORTS);
	input_clear(d);
	input_ctx(d, 0)[1] = 1;                 /* the slot's context alone: it is a hub */
	input_slot(d, 1);
	if (d->speed == SPEED_HIGH) {
		input_ctx(d, 1)[2] |= (uint32_t)((h[3] >> 5) & 3) << 16;        /* the TT's think time */
	}
	n = with_input(d, T_CONFIGURE_EP);
	if (n != CC_SUCCESS) {
		printf("zuma xhci: slot %u: the controller does not take the hub (code %d)\n", d->slot, n);
		return false;
	}
	for (unsigned p = 1; p <= d->nports; p++) {
		(void)control(d, 0x23, 3 /* SET_FEATURE */, 8 /* PORT_POWER */, (uint16_t)p, 0);
	}
	pause_ms(2 * h[5] + 20);
	printf("zuma xhci: slot %u: a hub of %u ports\n", d->slot, d->nports);
	return true;
}

/* the endpoint's interval as the controller counts it: 125 us << the value */
static uint32_t
interval_of(const struct device *d, uint8_t b)
{
	uint32_t v = 3;

	if (d->speed == SPEED_HIGH) {
		return b == 0 ? 0 : MIN(b, 16u) - 1;
	}
	while (v < 10 && (2u << v) <= 8u * MAX(b, 1u)) {
		v++;
	}
	return v;
}

/* the HID interfaces of the configuration in conf[], LENGTH bytes of it: their endpoints on, their descriptors read */
static bool
interfaces_start(struct device *d, int length)
{
	struct { uint8_t interface, subclass, protocol; uint16_t report; } of[HIDS];
	uint8_t class = 0, sub = 0, proto = 0, number = 0, alternate = 0, entries = 1;
	uint16_t report = 0;
	uint8_t *desc;
	int c;

	input_clear(d);
	for (int i = 0; i + 2 <= length && conf[i] >= 2 && i + conf[i] <= length; i += conf[i]) {
		const uint8_t *b = conf + i;

		if (b[1] == 4 && b[0] >= 9) {                   /* an interface */
			number = b[2];
			alternate = b[3];
			class = b[5];
			sub = b[6];
			proto = b[7];
			report = 0;
			printf("zuma xhci: slot %u: interface %u.%u: class %#x/%#x/%#x%s\n", d->slot, number, alternate, class, sub, proto,
			    class == 3 ? ": HID" : class == 8 ? ": storage, no driver yet" : class == 1 ? ": audio, no driver yet" :
			    class == 2 || class == 0xA ? ": communications, no driver yet" : ": no driver");
		} else if (b[1] == 0x21 && b[0] >= 9 && class == 3) {   /* its HID descriptor */
			report = (uint16_t)(b[7] | b[8] << 8);
		} else if (b[1] == 5 && b[0] >= 7 && class == 3 && alternate == 0 && (b[2] & 0x80) && (b[3] & 3) == 3 &&
		    d->nhids < HIDS && (d->nhids == 0 || of[d->nhids - 1].interface != number)) {
			struct hid *h = &d->hid[d->nhids];
			const uint32_t mps = (b[4] | (uint32_t)b[5] << 8) & 0x7FF;
			const uint32_t burst = d->speed == SPEED_HIGH ? MIN((b[5] >> 3) & 3u, 2u) : 0;
			const uint32_t esit = mps * (burst + 1);
			volatile uint32_t *ctx;
			uint64_t ring;

			if (mps == 0 || esit > REPORT_MAX) {
				continue;
			}
			bzero(h, sizeof(*h));
			h->interface = number;
			h->address = b[2];
			h->dci = (uint8_t)((b[2] & 0xF) * 2 + 1);
			h->length = esit;
			ring_make(&h->ring, X_DEV(d->slot) + D_RING(d->nhids), INT_N);
			ring = (mem_pa + h->ring.at) | 1;
			ctx = input_ctx(d, 1 + h->dci);
			ctx[0] = interval_of(d, b[6]) << 16;
			ctx[1] = 3u << 1 | 7u << 3 /* interrupt in */ | burst << 8 | mps << 16;
			ctx[2] = (uint32_t)ring;
			ctx[3] = (uint32_t)(ring >> 32);
			ctx[4] = esit | esit << 16;
			input_ctx(d, 0)[1] |= 1u << h->dci;
			entries = MAX(entries, h->dci);
			of[d->nhids].interface = number;
			of[d->nhids].subclass = sub;
			of[d->nhids].protocol = proto;
			of[d->nhids].report = report;
			d->nhids++;
		}
	}
	if (d->nhids != 0) {
		input_ctx(d, 0)[1] |= 1;
		input_slot(d, entries);
		if ((c = with_input(d, T_CONFIGURE_EP)) != CC_SUCCESS) {
			printf("zuma xhci: slot %u: the endpoints are not taken (code %d)\n", d->slot, c);
			d->nhids = 0;
			return false;
		}
	}
	if ((c = control(d, 0x00, 9 /* SET_CONFIGURATION */, conf[5], 0, 0)) < 0) {
		printf("zuma xhci: slot %u: configuration %u refused (%d)\n", d->slot, conf[5], c);
		d->nhids = 0;
		return false;
	}
	if (d->nhids == 0) {
		return true;
	}
	if ((desc = kalloc_data(BUF_MAX, Z_WAITOK | Z_ZERO)) == NULL) {
		return false;
	}
	for (unsigned i = 0; i < d->nhids; i++) {
		const bool boot = of[i].subclass == 1 && (of[i].protocol == 1 || of[i].protocol == 2);
		const uint16_t want = MIN(of[i].report, (uint16_t)BUF_MAX);
		const char *how = "its own report descriptor";
		int n = -1;

		if (boot) {
			(void)control(d, 0x21, 0x0B /* SET_PROTOCOL */, 1 /* report */, of[i].interface, 0);
		}
		(void)control(d, 0x21, 0x0A /* SET_IDLE */, 0, of[i].interface, 0);     /* a report when something changed */
		if (want != 0) {
			n = descriptor(d, 0x22, 0x81, 0, of[i].interface, desc, want);
		}
		if (n < 8 && boot) {
			const bool keyboard = of[i].protocol == 1;

			n = keyboard ? (int)sizeof(boot_keyboard) : (int)sizeof(boot_mouse);
			memcpy(desc, keyboard ? boot_keyboard : boot_mouse, (size_t)n);
			(void)control(d, 0x21, 0x0B, 0 /* boot */, of[i].interface, 0);
			how = "the boot protocol";
		}
		printf("zuma xhci: slot %u: HID interface %u, endpoint %#x, %u bytes: %s (%d bytes)\n", d->slot, of[i].interface,
		    d->hid[i].address, d->hid[i].length, how, n);
		if (n >= 8) {
			hid_tell(d, &d->hid[i], desc, (uint32_t)n);
			report_ask(d, i);
		}
	}
	kfree_data(desc, BUF_MAX);
	return true;
}

/* the device that has just been reset, at root port ROOTPORT (HUB NULL) or at port P of HUB; its slot, or 0 */
static uint8_t
device_new(struct device *hub, unsigned p, uint8_t speed)
{
	static const char *const speeds[] = { "?", "full", "low", "high", "super" };
	uint32_t slot = 0;
	uint8_t b[18] = { 0 };
	struct device *d;
	int c, n = 0;

	if ((c = command(0, TYPE(T_ENABLE_SLOT), &slot)) != CC_SUCCESS || slot == 0 || slot > SLOTS) {
		printf("zuma xhci: no slot for the device (code %d, slot %u)\n", c, slot);
		return 0;
	}
	d = &devices[slot];
	bzero(d, sizeof(*d));
	bzero((void *)(mem + X_DEV(slot)), 0x4000);
	d->used = true;
	d->slot = (uint8_t)slot;
	d->speed = speed;
	d->mps0 = speed == SPEED_HIGH ? 64 : 8;
	if (hub == NULL) {
		d->root = (uint8_t)p;
	} else {
		d->root = hub->root;
		d->level = hub->level + 1;
		d->route = hub->route | (uint32_t)MIN(p, 15u) << (4 * hub->level);
		if (speed != SPEED_HIGH) {
			d->tt_slot = hub->speed == SPEED_HIGH ? hub->slot : hub->tt_slot;
			d->tt_port = hub->speed == SPEED_HIGH ? (uint8_t)p : hub->tt_port;
		}
	}
	ring_make(&d->ep0, X_DEV(slot) + D_EP0, EP0_N);
	at(X_DCBAA)[2 * slot] = (uint32_t)(mem_pa + X_DEV(slot) + D_CTX);
	at(X_DCBAA)[2 * slot + 1] = (uint32_t)((mem_pa + X_DEV(slot) + D_CTX) >> 32);
	input_clear(d);
	input_ctx(d, 0)[1] = 3;
	input_slot(d, 1);
	input_ep0(d);
	if ((c = with_input(d, T_ADDRESS_DEVICE)) != CC_SUCCESS) {
		printf("zuma xhci: slot %u: no address (code %d)\n", slot, c);
		goto failed;
	}
	pause_ms(10);
	if ((n = descriptor(d, 1, 0x80, 0, 0, b, 8)) < 8) {
		goto silent;
	}
	if (speed == SPEED_FULL && b[7] != d->mps0 && (b[7] == 16 || b[7] == 32 || b[7] == 64)) {
		d->mps0 = b[7];
		input_clear(d);
		input_ctx(d, 0)[1] = 2;
		input_ep0(d);
		if ((c = with_input(d, T_EVALUATE_CTX)) != CC_SUCCESS) {
			printf("zuma xhci: slot %u: packets of %u not taken (code %d)\n", slot, d->mps0, c);
			goto failed;
		}
	}
	if ((n = descriptor(d, 1, 0x80, 0, 0, b, 18)) < 18) {
		goto silent;
	}
	d->vendor = (uint16_t)(b[8] | b[9] << 8);
	d->product = (uint16_t)(b[10] | b[11] << 8);
	d->version = (uint16_t)(b[12] | b[13] << 8);
	string_get(d, b[14], d->maker, sizeof(d->maker));
	string_get(d, b[15], d->name, sizeof(d->name));
	printf("zuma xhci: slot %u: %04x:%04x \"%s\" by \"%s\", %s speed, class %#x, route %#x\n", slot, d->vendor, d->product, d->name,
	    d->maker, speeds[MIN(speed, 4u)], b[4], d->route);
	if ((n = descriptor(d, 2, 0x80, 0, 0, conf, 9)) < 9) {
		goto silent;
	}
	n = descriptor(d, 2, 0x80, 0, 0, conf, (uint16_t)MIN((uint32_t)(conf[2] | conf[3] << 8), BUF_MAX));
	if (n < 9) {
		goto silent;
	}
	if (b[4] == 9 ? d->level < 5 && hub_start(d, conf[5]) : interfaces_start(d, n)) {
		return (uint8_t)slot;
	}
	goto failed;
silent:
	printf("zuma xhci: slot %u: a descriptor does not come (%d)\n", slot, n);
failed:
	device_gone(d);
	return 0;
}

/* ---- ports ---------------------------------------------------------------------------------------------------------- */

/* what is at port P (of HUB, or a root port) now that it says CONNECTED, CHANGED since; true when it is to be reset */
static bool
port_look(struct port *p, bool is_connected, bool changed)
{
	if (p->slot != 0 && (!is_connected || changed)) {
		device_gone(&devices[p->slot]);
		p->slot = 0;
	}
	if (!is_connected) {
		p->since = 0;
		p->tries = 0;
		return false;
	}
	if (p->since == 0 || changed) {
		p->since = ms_from_now(120);            /* (let the plug settle) */
		p->tries = 0;
		return false;
	}
	return p->slot == 0 && p->tries < TRIES && mach_absolute_time() >= p->since;
}

static void
root_look(unsigned p)
{
	uint32_t v = r32(op + PORTSC(p));

	if (v & PORT_CHANGES) {
		w32(op + PORTSC(p), (v & PORT_KEEP) | (v & PORT_CHANGES));
	}
	/* (a port that switched itself off under its device is a change too) */
	if (!port_look(&root[p], (v & PORT_CCS) != 0, (v & PORT_CSC) != 0 || (root[p].slot != 0 && !(v & PORT_PED)))) {
		return;
	}
	root[p].tries++;
	w32(op + PORTSC(p), (v & PORT_KEEP) | PORT_PR);
	for (unsigned t = 0; t < 50 && !((v = r32(op + PORTSC(p))) & PORT_PRC); t++) {
		pause_ms(10);
	}
	w32(op + PORTSC(p), (v & PORT_KEEP) | PORT_PRC);
	pause_ms(20);
	v = r32(op + PORTSC(p));
	printf("zuma xhci: root port %u reset: PORTSC %#x\n", p, v);
	if ((v & PORT_PED) && PORT_SPEED(v) >= SPEED_FULL && PORT_SPEED(v) <= SPEED_HIGH) {
		root[p].slot = device_new(NULL, p, (uint8_t)PORT_SPEED(v));
	}
	root[p].since = ms_from_now(500);               /* (the next try, if it is needed) */
}

static bool
hub_port(struct device *d, unsigned p, uint32_t *status)
{
	const volatile uint8_t *b = (void *)(mem + X_DEV(d->slot) + D_BUF);

	if (control(d, 0xA3, 0 /* GET_STATUS */, 0, (uint16_t)p, 4) != 4) {
		return false;
	}
	*status = b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
	return true;
}

static void
hub_look(struct device *d)
{
	for (unsigned p = 1; p <= d->nports && d->used && !dead && x_stay(); p++) {
		uint32_t s;

		if (!hub_port(d, p, &s)) {
			return;                         /* (gone, most likely: the port above it will say so) */
		}
		for (unsigned change = 0; change < 5; change++) {
			if (s & (1u << (16 + change))) {
				(void)control(d, 0x23, 1 /* CLEAR_FEATURE */, (uint16_t)(16 + change), (uint16_t)p, 0);
			}
		}
		if (!port_look(&d->port[p], (s & 1) != 0, (s & (1u << 16)) != 0 || (d->port[p].slot != 0 && !(s & 2)))) {
			continue;
		}
		d->port[p].tries++;
		(void)control(d, 0x23, 3 /* SET_FEATURE */, 4 /* PORT_RESET */, (uint16_t)p, 0);
		for (unsigned t = 0; t < 25; t++) {
			pause_ms(20);
			if (!hub_port(d, p, &s)) {
				return;
			}
			if (s & (1u << 20)) {
				break;
			}
		}
		(void)control(d, 0x23, 1, 20 /* C_PORT_RESET */, (uint16_t)p, 0);
		pause_ms(20);
		if (s & 2) {
			d->port[p].slot = device_new(d, p, s & (1u << 10) ? SPEED_HIGH : s & (1u << 9) ? SPEED_LOW : SPEED_FULL);
		}
		d->port[p].since = ms_from_now(500);
	}
}

/* ---- the controller ------------------------------------------------------------------------------------------------- */

static bool
until_clear(vm_offset_t a, uint32_t bits, uint32_t ms)
{
	for (uint32_t t = 0; t < ms * 10; t++) {
		if (!(r32(a) & bits)) {
			return true;
		}
		delay(100);
	}
	return false;
}

static void
controller_stop(void)
{
	irq_on = false;
	w32(rt + IMAN, 1);
	w32(op + USBCMD, r32(op + USBCMD) & ~(CMD_RUN | CMD_INTE | CMD_HSEE));
	for (unsigned t = 0; t < 200 && !(r32(op + USBSTS) & STS_HCH); t++) {
		delay(100);
	}
}

static bool
controller_start(vm_offset_t dwc3)
{
	uint32_t s1, s2, cc, slots, scratch, xecp;

	cap = dwc3;
	s1 = r32(cap + HCSPARAMS1);
	s2 = r32(cap + HCSPARAMS2);
	cc = r32(cap + HCCPARAMS1);
	op = cap + (r32(cap) & 0xFF);
	rt = cap + (r32(cap + RTSOFF) & ~0x1Fu);
	db = cap + (r32(cap + DBOFF) & ~3u);
	slots = s1 & 0xFF;
	nroot = MIN(s1 >> 24, ROOT_PORTS);
	scratch = ((s2 >> 16) & 0x3E0) | s2 >> 27;
	ctx_size = cc & 4 ? 64 : 32;
	printf("zuma xhci: version %#x, %u slots, %u ports, contexts of %u, %u scratch pages, HCCPARAMS1 %#x\n", r32(cap) >> 16, slots,
	    s1 >> 24, ctx_size, scratch, cc);
	if (slots == 0 || nroot == 0 || scratch > SCRATCH_MAX || !(cc & 1)) {
		printf("zuma xhci: not a controller this driver can use\n");
		return false;
	}
	controller_stop();
	w32(op + USBCMD, CMD_HCRST);
	delay(1000);
	if (!until_clear(op + USBCMD, CMD_HCRST, 1000) || !until_clear(op + USBSTS, STS_CNR, 1000)) {
		printf("zuma xhci: the reset does not end (USBCMD %#x USBSTS %#x)\n", r32(op + USBCMD), r32(op + USBSTS));
		return false;
	}

	bzero((void *)mem, X_SIZE);
	bzero(devices, sizeof(devices));
	bzero(root, sizeof(root));
	bzero(usb2_port, sizeof(usb2_port));
	ev_next = 0;
	ev_cycle = 1;
	ring_make(&cmds, X_CMDS, RING_N);
	for (uint32_t i = 0; i < scratch; i++) {
		at(X_SCRATCHES)[2 * i] = (uint32_t)(mem_pa + X_SCRATCH + i * 0x1000);
		at(X_SCRATCHES)[2 * i + 1] = (uint32_t)((mem_pa + X_SCRATCH + i * 0x1000) >> 32);
	}
	if (scratch != 0) {
		at(X_DCBAA)[0] = (uint32_t)(mem_pa + X_SCRATCHES);
		at(X_DCBAA)[1] = (uint32_t)((mem_pa + X_SCRATCHES) >> 32);
	}
	at(X_ERST)[0] = (uint32_t)(mem_pa + X_EVENTS);
	at(X_ERST)[1] = (uint32_t)((mem_pa + X_EVENTS) >> 32);
	at(X_ERST)[2] = RING_N;
	barrier();
	w32(op + CONFIG, MIN(slots, SLOTS));
	w64(op + DCBAAP, mem_pa + X_DCBAA);
	w64(op + CRCR, (mem_pa + X_CMDS) | 1);
	w32(rt + ERSTSZ, 1);
	w64(rt + ERDP, mem_pa + X_EVENTS);
	w64(rt + ERSTBA, mem_pa + X_ERST);
	w32(rt + IMOD, 500);                    /* 125 us between interrupts */

	/* which root ports are USB 2 (the supported-protocol capabilities); without any, the first */
	xecp = (cc >> 16) * 4;
	for (unsigned n = 0; xecp != 0 && xecp < 0x8000 && n < 32; n++) {
		const uint32_t v = r32(cap + xecp);

		if ((v & 0xFF) == 2) {
			const uint32_t where = r32(cap + xecp + 8), first = where & 0xFF, count = (where >> 8) & 0xFF;

			for (uint32_t p = first; p < first + count && p <= nroot; p++) {
				usb2_port[p] = v >> 24 == 2;
			}
			printf("zuma xhci: ports %u-%u: USB %u\n", first, first + count - 1, v >> 24);
		}
		if (((v >> 8) & 0xFF) == 0) {
			break;
		}
		xecp += ((v >> 8) & 0xFF) * 4;
	}

	irq_on = true;
	w32(rt + IMAN, 3);
	w32(op + USBCMD, CMD_RUN | CMD_INTE | CMD_HSEE);
	for (unsigned t = 0; t < 200 && (r32(op + USBSTS) & STS_HCH); t++) {
		delay(100);
	}
	for (unsigned p = 1; p <= nroot; p++) {
		const uint32_t v = r32(op + PORTSC(p));

		if (usb2_port[p] && !(v & PORT_PP)) {
			w32(op + PORTSC(p), (v & PORT_KEEP) | PORT_PP);
		}
	}
	printf("zuma xhci: runs (USBCMD %#x USBSTS %#x)\n", r32(op + USBCMD), r32(op + USBSTS));
	return !(r32(op + USBSTS) & (STS_HCH | STS_HSE | STS_HCE));
}

/* the interrupt (level): let go of here, the events read by the thread */
void
zuma_xhci_irq(void)
{
	if (irq_on) {
		w32(op + USBSTS, STS_EINT);
		w32(rt + IMAN, 3);
	}
}

/* how many root ports something is plugged into (powered or not, known or not) */
int
zuma_xhci_connected(void)
{
	return connected;
}

/* once, early: memory in one piece is easy to have then */
bool
zuma_xhci_init(void)
{
	vm_offset_t cached = 0;

	if (kmem_alloc_contig(kernel_map, &cached, round_page(X_SIZE), 0xFFFF, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_PERMANENT,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("zuma xhci: no memory\n");
		return false;
	}
	FlushPoC_DcacheRegion(cached, round_page(X_SIZE));
	mem_pa = kvtophys(cached);
	mem = ml_io_map_wcomb((vm_offset_t)mem_pa, round_page(X_SIZE));
	return mem != 0;
}

/* the host, until STAY() is false (true) or the controller fails (false) */
bool
zuma_xhci_run(vm_offset_t dwc3, bool (*stay)(void), void (*wait)(uint32_t ms))
{
	uint64_t next_ports = 0, next_hubs = 0;
	uint32_t e[4];

	if (mem == 0) {
		return false;
	}
	x_stay = stay;
	x_wait = wait;
	dead = false;
	connected = 0;
	if (!controller_start(dwc3)) {
		controller_stop();
		return false;
	}
	while (stay() && !dead) {
		uint64_t now = mach_absolute_time();

		while (event_take(e)) {
			event_other(e);
		}
		if (r32(op + USBSTS) & (STS_HSE | STS_HCE)) {
			printf("zuma xhci: the controller failed (USBSTS %#x)\n", r32(op + USBSTS));
			dead = true;
			break;
		}
		for (unsigned s = 1; s <= SLOTS; s++) {
			for (unsigned i = 0; devices[s].used && i < devices[s].nhids; i++) {
				if (devices[s].hid[i].fault) {
					report_fault(&devices[s], i);
				}
			}
		}
		if (now >= next_ports) {
			int n = 0;

			for (unsigned p = 1; p <= nroot; p++) {
				if (usb2_port[p]) {
					root_look(p);
					n += r32(op + PORTSC(p)) & PORT_CCS;
				}
			}
			connected = n;
			next_ports = ms_from_now(50);
		}
		if (now >= next_hubs) {
			for (unsigned s = 1; s <= SLOTS; s++) {
				if (devices[s].used && devices[s].hub) {
					hub_look(&devices[s]);
				}
			}
			next_hubs = ms_from_now(250);
		}
		wait(50);
	}
	const bool failed = dead;

	dead = true;                            /* (nothing is asked of the controller any more) */
	for (unsigned s = 1; s <= SLOTS; s++) {
		device_gone(&devices[s]);
	}
	controller_stop();
	connected = 0;
	return !failed;
}

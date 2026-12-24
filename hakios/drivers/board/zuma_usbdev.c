/*
 * The Pixel 8's USB-C port in device mode, from iOS: a serial port for the PC (boot-arg zusb).
 *
 * Tensor G3's USB 3.1 DRD controller is a Synopsys DWC3 at 0x11210000 (DT usb@11210000, "samsung,exynos9-dwusb",
 * dr_mode peripheral) with Samsung's eUSB2/USB3 combo PHY at 0x11100000, in the HSI0 power domain (PMU pd-hsi0 at
 * 0x15462A80), guarded by s2mpu_s0_hsi0 (0x11070000) and clocked by CMU_HSI0 (0x11000000). Its gates
 * (CLK_CON_GAT_*_USB32DRD_*: bit 20 MANUAL, 21 CG_VAL, 28 automatic gating) are forced on and its Q-channels
 * (QCH_CON_USB32DRD_*: bit 0 ENABLE) turned off before anything of it is read. Offsets: Google's cal-if/zuma/cmucal-sfr.c.
 *
 * zusb=1: the domain and CMU_HSI0's USB registers, logged ("zusb: ..."), nothing changed, the controller not read.
 * zusb=2: the clocks forced on, the controller read, and the device itself, high speed only: the core reset
 *         (DCTL.CSFTRST) with ABL's PHY settings kept, one event buffer polled by a thread (no interrupt), EP0's
 *         control transfers and a CDC-ACM function (interface 0: notifications on 0x83, never sent; interface 1:
 *         bulk 0x81 in, 0x02 out). The PC sees a modem port (Linux: /dev/ttyACM*, cdc_acm). /dev/zusb is its
 *         other end: read is what the PC sent (blocks), write goes to the PC (dropped while no PC has configured
 *         the device). rc.jobs puts a shell on it.
 *
 * DMA: one physically contiguous 64 KB block, cached, cleaned before the controller reads and flushed before the
 * processor reads (the controller is not coherent: no dma-coherent in its DT). Each TRB has its own cache line.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/vm_param.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <kern/locks.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include "cache.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern void IOSleep(unsigned int milliseconds);
extern void delay(int usec);
extern void hakios_reboot_now(bool fastboot);
void hakios_zuma_usbdev_init(void);
void hakios_zuma_usbmux_init(void);
static volatile int zu_reboot_req;      /* 1: normal, 2: fastboot (vendor SETUP bRequest 0xF0) */

#define PMU_PA          0x15460000UL
#define PD_HSI0_OFF     0x2A80U
#define PMU_USBPHY_OFF  0x3EB0U
#define PMU_DPPHY_OFF   0x3EB4U
#define CMU_HSI0_PA     0x11000000UL
#define S2M_HSI0_PA     0x11070000UL
#define DWC3_PA         0x11210000UL
#define DWC3_SIZE       0x10000UL
#define PHY_PA          0x11100000UL
#define EUSB_PA         0x11110000UL

/* CMU_HSI0: the controller's gates and Q-channels */
static const uint16_t usb_gates[] = {
	0x20ac,         /* USB32DRD_REF_CLK_40 */
	0x20a0,         /* USBSUBCTL_APB_PCLK */
	0x20b4,         /* USBDPPHY_CTRL_PCLK */
	0x20b8,         /* EUSB_CTRL_PCLK */
	0x20a4,         /* USBLINK_ACLK */
	0x20c0,         /* USBDPPHY_TCA_APB_CLK */
	0x20d8,         /* EUSB_APB_CLK */
	0x2004,         /* AD_APB_EUSBPHY_HSI0 PCLKM */
	0x20dc,         /* EUSB_PHY_REFCLK_26 */
	0x20e0,         /* RTC_CLK_HSI0 */
	0x20e8,         /* U3REWA_ALV_CLK */
	0x20e4,         /* SUSPEND_CLK_26 */
	0x2090,         /* RSTNSYNC_CLK_HSI0_EUSB */
};
static const uint16_t usb_qchs[] = { 0x30bc, 0x30c0, 0x30b0, 0x30b8, 0x30b4, 0x30a8 };
#define CMU_MUX_USB32DRD_USER   0x650
#define CMU_MUX_USB20_USER      0x640
#define CMU_MUX_USB32DRD        0x1008
#define CMU_MUX_USB20_REF       0x1004
#define CMU_DIV_USB32DRD        0x1808
#define CMU_PLL_USB_CON3        0x10c

#define GSBUSCFG0       0xC100
#define GCTL            0xC110
#define GSTS            0xC118
#define GSNPSID         0xC120
#define GHWPARAMS3      0xC14C
#define GUSB2PHYCFG0    0xC200
#define GUSB3PIPECTL0   0xC2C0
#define GEVNTADRLO      0xC400
#define GEVNTADRHI      0xC404
#define GEVNTSIZ        0xC408
#define GEVNTCOUNT      0xC40C
#define DCFG            0xC700
#define DCTL            0xC704
#define DEVTEN          0xC708
#define DSTS            0xC70C
#define DALEPENA        0xC720
#define DEPCMDPAR2(n)   (0xC800 + (n) * 0x10)
#define DEPCMDPAR1(n)   (0xC804 + (n) * 0x10)
#define DEPCMDPAR0(n)   (0xC808 + (n) * 0x10)
#define DEPCMD(n)       (0xC80C + (n) * 0x10)

#define DCTL_RUN_STOP   (1u << 31)
#define DCTL_CSFTRST    (1u << 30)
#define DCTL_KEEP_CONN  (1u << 19)
#define DSTS_HALTED     (1u << 22)

#define CMD_SETEPCONFIG 1
#define CMD_SETXFERRES  2
#define CMD_SETSTALL    4
#define CMD_STARTXFER   6
#define CMD_ENDXFER     8
#define CMD_STARTCFG    9
#define CMD_ACT         (1u << 10)
#define CMD_FORCERM     (1u << 11)

#define TRB_HWO         (1u << 0)
#define TRB_LST         (1u << 1)
#define TRB_ISP         (1u << 10)
#define TRB_IOC         (1u << 11)
#define TRB_NORMAL      (1u << 4)
#define TRB_SETUP       (2u << 4)
#define TRB_STATUS2     (3u << 4)
#define TRB_STATUS3     (4u << 4)
#define TRB_DATA        (5u << 4)

/* physical endpoints: 2n out, 2n + 1 in */
#define EP0_OUT         0
#define EP0_IN          1
#define EP_BULK_IN      3       /* 0x81 */
#define EP_BULK_OUT     4       /* 0x02 */
#define EP_NOTIFY       7       /* 0x83 */

/* the DMA block */
#define DMA_SIZE        0x10000
#define D_EVENTS        0x0000
#define EVENTS_SIZE     0x1000
#define D_TRB0          0x1000
#define D_TRB_OUT       0x1040
#define D_TRB_IN        0x1080
#define D_SETUP         0x2000
#define D_EP0BUF        0x2200
#define EP0BUF_SIZE     0x200
#define D_OUTBUF        0x4000
#define OUTBUF_SIZE     0x1000
#define D_INBUF         0x8000
#define INBUF_SIZE      0x4000

#define RING            0x10000

static volatile uint8_t *dwc;
static uint8_t *dma;
static uint64_t dma_pa;

static lck_grp_t *zu_grp;
static lck_mtx_t *zu_mtx;
static uint8_t rx_ring[RING], tx_ring[RING];
static uint32_t rx_head, rx_tail, tx_head, tx_tail;      /* head: written up to; tail: read from (free running) */
static volatile int configured;

static int out_busy, in_busy;
static uint32_t in_len, out_rsc, in_rsc;
static uint32_t bulk_mps = 512, ep0_mps = 64;

/* EP0: waiting for a SETUP packet, data stage running, waiting for the status stage, status stage running */
enum { EP0_SETUP_WAIT, EP0_DATA, EP0_STATUS_WAIT, EP0_STATUS };
static int ep0_state;
static int ep0_data;            /* the request's data stage: 0 none, 1 in, 2 out */
static int ep0_status_ep;       /* the endpoint whose XferNotReady (status) came during the data stage, + 1 */
static uint32_t ep0_active_ep, ep0_rsc;
static int ep0_line_coding_out;
static uint8_t line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };     /* 115200 8N1 */

static inline uint32_t rd(volatile uint8_t *b, uint32_t o) { return *(volatile uint32_t *)(b + o); }
static inline void wr(volatile uint8_t *b, uint32_t o, uint32_t v) { *(volatile uint32_t *)(b + o) = v; }

/* -------------------------------------------------------------------------------- descriptors */

static const uint8_t dev_desc[18] = {
	18, 1, 0x00, 0x02, 0x02, 0x00, 0x00, 64,
	0x6b, 0x1d, 0x04, 0x01,                 /* 1d6b:0104, the Linux Foundation's multifunction gadget */
	0x00, 0x01, 1, 2, 3, 1,
};

static const uint8_t qual_desc[10] = { 10, 6, 0x00, 0x02, 0x02, 0x00, 0x00, 64, 1, 0 };

#define CFG_TOTAL       67
static const uint8_t cfg_desc[CFG_TOTAL] = {
	9, 2, CFG_TOTAL, 0, 2, 1, 0, 0x80, 250,
	9, 4, 0, 0, 1, 0x02, 0x02, 0x00, 0,             /* communications, ACM, no AT commands */
	5, 0x24, 0x00, 0x10, 0x01,                      /* header */
	5, 0x24, 0x01, 0x00, 1,                         /* call management */
	4, 0x24, 0x02, 0x02,                            /* ACM: line coding */
	5, 0x24, 0x06, 0, 1,                            /* union */
	7, 5, 0x83, 3, 16, 0, 9,
	9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0,             /* data */
	7, 5, 0x81, 2, 0x00, 0x02, 0,
	7, 5, 0x02, 2, 0x00, 0x02, 0,
};

static const char *const strings[] = { NULL, "HakiOS", "iOS on Pixel 8 (serial)", "hakios-shiba" };

/* -------------------------------------------------------------------------------- the controller */

static int
depcmd(uint32_t ep, uint32_t cmd, uint32_t p0, uint32_t p1, uint32_t p2)
{
	uint32_t r;

	wr(dwc, DEPCMDPAR2(ep), p2);
	wr(dwc, DEPCMDPAR1(ep), p1);
	wr(dwc, DEPCMDPAR0(ep), p0);
	wr(dwc, DEPCMD(ep), cmd | CMD_ACT);
	for (int i = 0; i < 50000; i++) {
		r = rd(dwc, DEPCMD(ep));
		if ((r & CMD_ACT) == 0) {
			if ((r >> 12) & 0xF) {
				printf("zusb: endpoint %u command %#x: status %u\n", ep, cmd & 0xF, (r >> 12) & 0xF);
				return -1;
			}
			return (int)((r >> 16) & 0x7F);
		}
		delay(2);
	}
	printf("zusb: endpoint %u command %#x: no answer\n", ep, cmd & 0xF);
	return -1;
}

static void
trb_go(uint32_t ep, uint32_t off, uint64_t buf, uint32_t len, uint32_t ctl, uint32_t *rsc)
{
	volatile uint32_t *t = (volatile uint32_t *)(dma + off);
	int r;

	t[0] = (uint32_t)buf;
	t[1] = (uint32_t)(buf >> 32);
	t[2] = len;
	t[3] = ctl | TRB_HWO | TRB_LST | TRB_IOC;
	hakios_cache_clean((uintptr_t)t, (uintptr_t)t + 16);
	r = depcmd(ep, CMD_STARTXFER, (uint32_t)((dma_pa + off) >> 32), (uint32_t)(dma_pa + off), 0);
	if (rsc != NULL && r >= 0) {
		*rsc = (uint32_t)r;
	}
}

static uint32_t
trb_left(uint32_t off)
{
	volatile uint32_t *t = (volatile uint32_t *)(dma + off);

	hakios_cache_flush((uintptr_t)t, (uintptr_t)t + 16);
	return t[2] & 0xFFFFFF;
}

static void
ep_config(uint32_t ep, uint32_t type, uint32_t mps, uint32_t action, uint32_t interval)
{
	uint32_t p0 = (type << 1) | (mps << 3) | (action << 30), p1 = (1u << 8) | (ep << 25);

	if (ep & 1) {
		p0 |= (ep >> 1) << 17;          /* the IN endpoint's transmit FIFO */
	}
	if (ep <= 1) {
		p1 |= 1u << 10;                 /* EP0: XferNotReady, for the status stage */
	}
	if (interval) {
		p1 |= (interval - 1) << 16;
	}
	(void)depcmd(ep, CMD_SETEPCONFIG, p0, p1, 0);
	if (action == 0) {
		(void)depcmd(ep, CMD_SETXFERRES, 1, 0, 0);
	}
}

static void
setup_go(void)
{
	ep0_state = EP0_SETUP_WAIT;
	ep0_status_ep = 0;
	ep0_active_ep = EP0_OUT;
	hakios_cache_flush((uintptr_t)dma + D_SETUP, (uintptr_t)dma + D_SETUP + 64);
	trb_go(EP0_OUT, D_TRB0, dma_pa + D_SETUP, 8, TRB_SETUP | TRB_ISP, &ep0_rsc);
}

static void
stall(void)
{
	(void)depcmd(EP0_OUT, CMD_SETSTALL, 0, 0, 0);
	setup_go();
}

/* the status stage, on the endpoint the controller asked for it on */
static void
status_go(uint32_t ep)
{
	ep0_state = EP0_STATUS;
	ep0_active_ep = ep;
	trb_go(ep, D_TRB0, dma_pa + D_EP0BUF, 0, ep0_data ? TRB_STATUS3 : TRB_STATUS2, &ep0_rsc);
}

static void
ep0_reset(void)
{
	wr(dwc, DALEPENA, 3);
	if (ep0_state != EP0_SETUP_WAIT) {
		if (ep0_state == EP0_DATA || ep0_state == EP0_STATUS) {
			(void)depcmd(ep0_active_ep, CMD_ENDXFER | CMD_FORCERM | (ep0_rsc << 16), 0, 0, 0);
		}
		setup_go();
	}
}

static void
end_bulk(void)
{
	if (out_busy) {
		(void)depcmd(EP_BULK_OUT, CMD_ENDXFER | CMD_FORCERM | (out_rsc << 16), 0, 0, 0);
	}
	if (in_busy) {
		(void)depcmd(EP_BULK_IN, CMD_ENDXFER | CMD_FORCERM | (in_rsc << 16), 0, 0, 0);
	}
	out_busy = in_busy = 0;
	lck_mtx_lock(zu_mtx);
	configured = 0;
	tx_tail = tx_head;
	lck_mtx_unlock(zu_mtx);
	wakeup((caddr_t)&tx_tail);
}

static void
configure(void)
{
	end_bulk();
	(void)depcmd(EP0_OUT, CMD_STARTCFG | (2u << 16), 0, 0, 0);
	ep_config(EP_BULK_IN, 2, bulk_mps, 0, 0);
	ep_config(EP_BULK_OUT, 2, bulk_mps, 0, 0);
	ep_config(EP_NOTIFY, 3, 16, 0, bulk_mps == 512 ? 9 : 1);
	wr(dwc, DALEPENA, rd(dwc, DALEPENA) | (1u << EP_BULK_IN) | (1u << EP_BULK_OUT) | (1u << EP_NOTIFY));
	lck_mtx_lock(zu_mtx);
	configured = 1;
	lck_mtx_unlock(zu_mtx);
	printf("zusb: configured by the PC (bulk packets of %u)\n", bulk_mps);
}

/* a SETUP packet: the length of the IN data put in the EP0 buffer, 0 for none, -1 to stall, -2 for OUT data */
static int
request(const uint8_t *s)
{
	uint8_t type = s[0], req = s[1], *b = dma + D_EP0BUF;
	uint16_t value = (uint16_t)(s[2] | s[3] << 8), length = (uint16_t)(s[6] | s[7] << 8);
	int n;

	if ((type & 0x60) == 0x20) {            /* class: CDC */
		switch (req) {
		case 0x20:                       /* SET_LINE_CODING */
			ep0_line_coding_out = 1;
			return -2;
		case 0x21:                       /* GET_LINE_CODING */
			memcpy(b, line_coding, 7);
			return 7;
		case 0x22:                       /* SET_CONTROL_LINE_STATE */
		case 0x23:                       /* SEND_BREAK */
			return 0;
		}
		return -1;
	}
	if ((type & 0x60) == 0x40) {            /* vendor: out-of-band debug control (never blocked by userland) */
		if (req == 0xF0) {              /* wValue 0: normal reboot, 1: fastboot reboot */
			zu_reboot_req = value ? 2 : 1;
			return 0;
		}
		return -1;
	}
	if ((type & 0x60) != 0) {
		return -1;
	}
	switch (req) {
	case 0:                                  /* GET_STATUS */
		b[0] = b[1] = 0;
		return 2;
	case 1:                                  /* CLEAR_FEATURE */
	case 3:                                  /* SET_FEATURE */
		return 0;
	case 5:                                  /* SET_ADDRESS */
		wr(dwc, DCFG, (rd(dwc, DCFG) & ~(0x7Fu << 3)) | ((value & 0x7Fu) << 3));
		return 0;
	case 6:                                  /* GET_DESCRIPTOR */
		switch (value >> 8) {
		case 1:
			memcpy(b, dev_desc, sizeof(dev_desc));
			b[7] = (uint8_t)ep0_mps;
			n = sizeof(dev_desc);
			break;
		case 2:
			memcpy(b, cfg_desc, sizeof(cfg_desc));
			if (bulk_mps != 512) {
				b[9 + 9 + 5 + 5 + 4 + 5 + 7 + 9 + 4] = (uint8_t)bulk_mps;
				b[9 + 9 + 5 + 5 + 4 + 5 + 7 + 9 + 5] = 0;
				b[9 + 9 + 5 + 5 + 4 + 5 + 7 + 9 + 7 + 4] = (uint8_t)bulk_mps;
				b[9 + 9 + 5 + 5 + 4 + 5 + 7 + 9 + 7 + 5] = 0;
			}
			n = sizeof(cfg_desc);
			break;
		case 6:
			memcpy(b, qual_desc, sizeof(qual_desc));
			n = sizeof(qual_desc);
			break;
		case 3:
			if ((value & 0xFF) == 0) {
				b[0] = 4; b[1] = 3; b[2] = 0x09; b[3] = 0x04;
				n = 4;
			} else if ((value & 0xFF) < sizeof(strings) / sizeof(strings[0])) {
				const char *str = strings[value & 0xFF];
				n = 2;
				for (; *str != '\0' && n < 62; str++) {
					b[n++] = (uint8_t)*str;
					b[n++] = 0;
				}
				b[0] = (uint8_t)n;
				b[1] = 3;
			} else {
				return -1;
			}
			break;
		default:
			return -1;
		}
		return n < length ? n : length;
	case 8:                                  /* GET_CONFIGURATION */
		b[0] = configured ? 1 : 0;
		return 1;
	case 9:                                  /* SET_CONFIGURATION */
		if (value == 1) {
			configure();
		} else {
			end_bulk();
		}
		return 0;
	case 10:                                 /* GET_INTERFACE */
		b[0] = 0;
		return 1;
	case 11:                                 /* SET_INTERFACE */
		return 0;
	}
	return -1;
}

static void
ep0_event(uint32_t ep, uint32_t type, uint32_t status)
{
	if (type == 3) {                         /* XferNotReady */
		if ((status & 3) != 2) {         /* (only the status stage's) */
			return;
		}
		if (ep0_state == EP0_STATUS_WAIT) {
			status_go(ep);
		} else if (ep0_state == EP0_DATA) {
			ep0_status_ep = (int)ep + 1;
		}
		return;
	}
	if (type != 1) {                         /* XferComplete */
		return;
	}
	switch (ep0_state) {
	case EP0_SETUP_WAIT: {
		uint8_t s[8];
		int n;

		hakios_cache_flush((uintptr_t)dma + D_SETUP, (uintptr_t)dma + D_SETUP + 64);
		memcpy(s, dma + D_SETUP, 8);
		ep0_line_coding_out = 0;
		n = request(s);
		if (n == -1) {
			stall();
		} else if (n == -2) {
			ep0_state = EP0_DATA;
			ep0_data = 2;
			ep0_active_ep = EP0_OUT;
			hakios_cache_flush((uintptr_t)dma + D_EP0BUF, (uintptr_t)dma + D_EP0BUF + EP0BUF_SIZE);
			trb_go(EP0_OUT, D_TRB0, dma_pa + D_EP0BUF, ep0_mps, TRB_DATA | TRB_ISP, &ep0_rsc);
		} else if (s[0] & 0x80) {
			ep0_state = EP0_DATA;
			ep0_data = 1;
			ep0_active_ep = EP0_IN;
			hakios_cache_clean((uintptr_t)dma + D_EP0BUF, (uintptr_t)dma + D_EP0BUF + EP0BUF_SIZE);
			trb_go(EP0_IN, D_TRB0, dma_pa + D_EP0BUF, (uint32_t)n, TRB_DATA, &ep0_rsc);
		} else {
			ep0_data = 0;
			ep0_state = EP0_STATUS_WAIT;
		}
		break;
	}
	case EP0_DATA:
		if (ep0_data == 2) {
			hakios_cache_flush((uintptr_t)dma + D_EP0BUF, (uintptr_t)dma + D_EP0BUF + EP0BUF_SIZE);
			if (ep0_line_coding_out) {
				memcpy(line_coding, dma + D_EP0BUF, 7);
			}
		}
		ep0_state = EP0_STATUS_WAIT;
		if (ep0_status_ep) {
			status_go((uint32_t)ep0_status_ep - 1);
		}
		break;
	case EP0_STATUS:
		setup_go();
		break;
	}
}

static void
bulk_out_go(void)
{
	hakios_cache_flush((uintptr_t)dma + D_OUTBUF, (uintptr_t)dma + D_OUTBUF + OUTBUF_SIZE);
	out_busy = 1;
	trb_go(EP_BULK_OUT, D_TRB_OUT, dma_pa + D_OUTBUF, OUTBUF_SIZE, TRB_NORMAL | TRB_ISP, &out_rsc);
}

/* what the thread does besides events: the next IN transfer, the next OUT one when there is room */
static void
bulk_pump(void)
{
	uint32_t n = 0, room;

	if (!configured) {
		return;
	}
	lck_mtx_lock(zu_mtx);
	room = RING - (rx_head - rx_tail);
	if (!in_busy && tx_head != tx_tail) {
		n = tx_head - tx_tail;
		if (n > INBUF_SIZE) {
			n = INBUF_SIZE;
		}
		if (n > 1 && n % bulk_mps == 0) {
			n--;                             /* a short packet ends it: no zero-length one needed */
		}
		for (uint32_t i = 0; i < n; i++) {
			dma[D_INBUF + i] = tx_ring[(tx_tail + i) % RING];
		}
	}
	lck_mtx_unlock(zu_mtx);
	if (n) {
		in_len = n;
		in_busy = 1;
		hakios_cache_clean((uintptr_t)dma + D_INBUF, (uintptr_t)dma + D_INBUF + n);
		trb_go(EP_BULK_IN, D_TRB_IN, dma_pa + D_INBUF, n, TRB_NORMAL, &in_rsc);
	}
	if (!out_busy && room >= OUTBUF_SIZE) {
		bulk_out_go();
	}
}

static void
bulk_event(uint32_t ep, uint32_t type)
{
	uint32_t n;

	if (type != 1) {
		return;
	}
	if (ep == EP_BULK_OUT && out_busy) {
		out_busy = 0;
		n = OUTBUF_SIZE - trb_left(D_TRB_OUT);
		hakios_cache_flush((uintptr_t)dma + D_OUTBUF, (uintptr_t)dma + D_OUTBUF + OUTBUF_SIZE);
		lck_mtx_lock(zu_mtx);
		for (uint32_t i = 0; i < n; i++) {
			rx_ring[(rx_head + i) % RING] = dma[D_OUTBUF + i];
		}
		rx_head += n;
		lck_mtx_unlock(zu_mtx);
		wakeup((caddr_t)&rx_head);
	} else if (ep == EP_BULK_IN && in_busy) {
		in_busy = 0;
		lck_mtx_lock(zu_mtx);
		tx_tail += in_len;
		lck_mtx_unlock(zu_mtx);
		wakeup((caddr_t)&tx_tail);
	}
}

static void
device_event(uint32_t ev)
{
	uint32_t type = (ev >> 8) & 0xF, speed;

	switch (type) {
	case 0:                                  /* disconnect */
		end_bulk();
		ep0_reset();
		printf("zusb: the PC is gone\n");
		break;
	case 1:                                  /* bus reset */
		end_bulk();
		ep0_reset();
		wr(dwc, DCFG, rd(dwc, DCFG) & ~(0x7Fu << 3));
		printf("zusb: bus reset\n");
		break;
	case 2:                                  /* connection done */
		speed = rd(dwc, DSTS) & 7;
		ep0_mps = (speed == 4 || speed == 5) ? 512 : 64;
		bulk_mps = speed == 0 ? 512 : speed >= 4 ? 1024 : 64;
		ep_config(EP0_OUT, 0, ep0_mps, 2, 0);
		ep_config(EP0_IN, 0, ep0_mps, 2, 0);
		printf("zusb: connected, speed %u (EP0 packets of %u)\n", speed, ep0_mps);
		break;
	}
}

static void
zu_thread(__unused void *arg, __unused wait_result_t w)
{
	uint32_t pos = 0, idle = 0;

	for (;;) {
		if (zu_reboot_req != 0) {
			int mode = zu_reboot_req;
			zu_reboot_req = 0;
			IOSleep(50);            /* let EP0 status stage complete on the host first */
			hakios_reboot_now(mode == 2);
		}
		uint32_t count = rd(dwc, GEVNTCOUNT) & 0xFFFC;

		if (count == 0) {
			bulk_pump();
			IOSleep(idle < 2000 ? 1 : 4);
			idle++;
			continue;
		}
		idle = 0;
		hakios_cache_flush((uintptr_t)dma + D_EVENTS, (uintptr_t)dma + D_EVENTS + EVENTS_SIZE);
		for (uint32_t i = 0; i < count; i += 4) {
			uint32_t ev = *(volatile uint32_t *)(dma + D_EVENTS + pos);

			pos = (pos + 4) % EVENTS_SIZE;
			if (ev & 1) {
				if (((ev >> 1) & 0x7F) == 0) {
					device_event(ev);
				}
			} else {
				uint32_t ep = (ev >> 1) & 0x1F, type = (ev >> 6) & 0xF, status = (ev >> 12) & 0xF;

				if (ep <= 1) {
					ep0_event(ep, type, status);
				} else {
					bulk_event(ep, type);
				}
			}
		}
		wr(dwc, GEVNTCOUNT, count);
		bulk_pump();
	}
}

/* -------------------------------------------------------------------------------- /dev/zusb */

static int
zu_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static int
zu_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static int
zu_read(__unused dev_t dev, struct uio *uio, __unused int flag)
{
	uint8_t chunk[512];
	uint32_t n;

	lck_mtx_lock(zu_mtx);
	while (rx_head == rx_tail) {
		if (lck_mtx_sleep(zu_mtx, LCK_SLEEP_DEFAULT, (event_t)&rx_head, THREAD_INTERRUPTIBLE) != THREAD_AWAKENED) {
			lck_mtx_unlock(zu_mtx);
			return EINTR;
		}
	}
	n = rx_head - rx_tail;
	if (n > sizeof(chunk)) {
		n = sizeof(chunk);
	}
	if ((user_ssize_t)n > uio_resid(uio)) {
		n = (uint32_t)uio_resid(uio);
	}
	for (uint32_t i = 0; i < n; i++) {
		chunk[i] = rx_ring[(rx_tail + i) % RING];
	}
	rx_tail += n;
	lck_mtx_unlock(zu_mtx);
	return uiomove((caddr_t)chunk, (int)n, uio);
}

static int
zu_write(__unused dev_t dev, struct uio *uio, __unused int flag)
{
	uint8_t chunk[512];
	int error = 0;

	while (uio_resid(uio) > 0) {
		uint32_t n = (uint32_t)MIN(uio_resid(uio), (user_ssize_t)sizeof(chunk));

		if ((error = uiomove((caddr_t)chunk, (int)n, uio)) != 0) {
			break;
		}
		lck_mtx_lock(zu_mtx);
		while (configured && RING - (tx_head - tx_tail) < n) {
			if (lck_mtx_sleep(zu_mtx, LCK_SLEEP_DEFAULT, (event_t)&tx_tail, THREAD_INTERRUPTIBLE) != THREAD_AWAKENED) {
				lck_mtx_unlock(zu_mtx);
				return EINTR;
			}
		}
		if (configured) {                /* no PC: dropped */
			for (uint32_t i = 0; i < n; i++) {
				tx_ring[(tx_head + i) % RING] = chunk[i];
			}
			tx_head += n;
		}
		lck_mtx_unlock(zu_mtx);
	}
	return error;
}

static int
zu_ioctl(__unused dev_t dev, __unused u_long cmd, __unused caddr_t data, __unused int flag, __unused proc_t p)
{
	return ENOTTY;
}

static int
zu_select(__unused dev_t dev, __unused int which, __unused void *wql, __unused proc_t p)
{
	return 1;
}

static const struct cdevsw zu_cdevsw = {
	.d_open       = zu_open,
	.d_close      = zu_close,
	.d_read       = zu_read,
	.d_write      = zu_write,
	.d_ioctl      = zu_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = zu_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = 0,
};

/* -------------------------------------------------------------------------------- start */

static int
zu_start(void)
{
	uint32_t saved_u2, saved_u3, saved_gctl, saved_bus, r;
	vm_offset_t va = 0;
	int i;

	if (kmem_alloc_contig(kernel_map, &va, DMA_SIZE, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("zusb: no memory\n");
		return -1;
	}
	dma = (uint8_t *)va;
	dma_pa = kvtophys(va);
	hakios_cache_flush((uintptr_t)dma, (uintptr_t)dma + DMA_SIZE);

	/* stopped, as ABL may have left it running */
	wr(dwc, DCTL, rd(dwc, DCTL) & ~(DCTL_RUN_STOP | (0xFu << 5)));
	for (i = 0; i < 100 && !(rd(dwc, DSTS) & DSTS_HALTED); i++) {
		IOSleep(1);
	}
	saved_u2 = rd(dwc, GUSB2PHYCFG0);
	saved_u3 = rd(dwc, GUSB3PIPECTL0);
	saved_gctl = rd(dwc, GCTL);
	saved_bus = rd(dwc, GSBUSCFG0);
	/* PHY clocks must not be suspended or gated when DCTL.CSFTRST is asserted, or the reset never clears */
	wr(dwc, GCTL, (saved_gctl & ~(1u << 1)) | 1u);
	wr(dwc, GUSB2PHYCFG0, saved_u2 & ~((1u << 6) | (1u << 8)));
	wr(dwc, GUSB3PIPECTL0, saved_u3 & ~(1u << 17));
	hakios_barrier();
	delay(1000);
	wr(dwc, DCTL, DCTL_CSFTRST);
	for (i = 0; i < 500 && (rd(dwc, DCTL) & DCTL_CSFTRST); i++) {
		IOSleep(1);
	}
	if (rd(dwc, DCTL) & DCTL_CSFTRST) {
		printf("zusb: the core's reset does not end (DCTL %#x DSTS %#x GSTS %#x U2 %#x U3 %#x)\n",
		    rd(dwc, DCTL), rd(dwc, DSTS), rd(dwc, GSTS), rd(dwc, GUSB2PHYCFG0), rd(dwc, GUSB3PIPECTL0));
		return -1;
	}
	wr(dwc, GSBUSCFG0, saved_bus);
	wr(dwc, GUSB2PHYCFG0, saved_u2 & ~((1u << 6) | (1u << 8)));      /* no PHY suspend, no LPM */
	wr(dwc, GUSB3PIPECTL0, saved_u3 & ~(1u << 17));
	wr(dwc, GCTL, (saved_gctl & ~((3u << 12) | (3u << 4) | (1u << 1))) | (2u << 12) | 1u);

	wr(dwc, GEVNTADRLO, (uint32_t)(dma_pa + D_EVENTS));
	wr(dwc, GEVNTADRHI, (uint32_t)((dma_pa + D_EVENTS) >> 32));
	wr(dwc, GEVNTSIZ, EVENTS_SIZE | (1u << 31));                    /* no interrupt: polled */
	wr(dwc, GEVNTCOUNT, rd(dwc, GEVNTCOUNT) & 0xFFFC);

	r = rd(dwc, DCFG);
	r &= ~(7u | (0x7Fu << 3) | (0x1Fu << 17) | (1u << 22));
	r |= (4u << 17) | (1u << 23);           /* high speed, address 0, 4 packets, no LPM, streams ignored */
	wr(dwc, DCFG, r);

	if (depcmd(EP0_OUT, CMD_STARTCFG, 0, 0, 0) < 0) {
		return -1;
	}
	ep_config(EP0_OUT, 0, 64, 0, 0);
	ep_config(EP0_IN, 0, 64, 0, 0);
	wr(dwc, DALEPENA, 3);
	setup_go();
	wr(dwc, DEVTEN, 0xF);                   /* disconnect, reset, connection done, link state */

	r = rd(dwc, DCTL) & ~(DCTL_KEEP_CONN | (0xFu << 5));
	wr(dwc, DCTL, r | DCTL_RUN_STOP);
	for (i = 0; i < 100 && (rd(dwc, DSTS) & DSTS_HALTED); i++) {
		IOSleep(1);
	}
	printf("zusb: device started (DMA at %#llx), DCTL %#x, DSTS %#x\n", dma_pa, rd(dwc, DCTL), rd(dwc, DSTS));
	return 0;
}

/* CMU_HSI0's USB registers; with FORCE, the controller's gates and Q-channels set so that its clocks run */
static void
zu_clocks(volatile uint8_t *cmu, int force)
{
	unsigned i;

	printf("zusb: CMU_HSI0 PLL_USB CON3 %#x; muxes USB32DRD_USER %#x USB20_USER %#x USB32DRD %#x USB20_REF %#x; "
	    "divider USB32DRD %#x\n", rd(cmu, CMU_PLL_USB_CON3), rd(cmu, CMU_MUX_USB32DRD_USER), rd(cmu, CMU_MUX_USB20_USER),
	    rd(cmu, CMU_MUX_USB32DRD), rd(cmu, CMU_MUX_USB20_REF), rd(cmu, CMU_DIV_USB32DRD));
	printf("zusb: gates");
	for (i = 0; i < sizeof(usb_gates) / sizeof(usb_gates[0]); i++) {
		printf(" %#x=%#x", usb_gates[i], rd(cmu, usb_gates[i]));
	}
	printf("\nzusb: Q-channels");
	for (i = 0; i < sizeof(usb_qchs) / sizeof(usb_qchs[0]); i++) {
		printf(" %#x=%#x", usb_qchs[i], rd(cmu, usb_qchs[i]));
	}
	printf("\n");
	if (!force) {
		return;
	}
	for (i = 0; i < sizeof(usb_gates) / sizeof(usb_gates[0]); i++) {
		wr(cmu, usb_gates[i], (rd(cmu, usb_gates[i]) & ~(1u << 28)) | (1u << 20) | (1u << 21));
	}
	for (i = 0; i < sizeof(usb_qchs) / sizeof(usb_qchs[0]); i++) {
		wr(cmu, usb_qchs[i], rd(cmu, usb_qchs[i]) & ~1u);
	}
	hakios_barrier();
	IOSleep(1);
	printf("zusb: clocks forced on; gate USBLINK_ACLK now %#x\n", rd(cmu, 0x20a4));
}

static void
zu_s2mpu_open(void)
{
	volatile uint8_t *s2m = (volatile uint8_t *)ml_io_map(S2M_HSI0_PA, 0x5000);
	uint32_t ctrl0, prot, nctx, cfg = 0, mask;

	if (s2m == NULL) {
		printf("zusb: no mapping of S2MPU_HSI0\n");
		return;
	}
	ctrl0 = rd(s2m, 0x0);
	prot = rd(s2m, 0x50);
	nctx = rd(s2m, 0x100) & 0xF;
	printf("zusb: S2MPU_HSI0 ctrl0 %#x prot %#x nctx %u\n", ctrl0, prot, nctx);
	if (nctx == 0) {
		return;
	}
	if (nctx > 8) {
		nctx = 8;
	}
	for (uint32_t i = 0; i < nctx; i++) {
		cfg |= (0x8u | i) << (i * 4);
	}
	wr(s2m, 0x104, cfg);
	for (uint32_t vid = 0; vid < nctx; vid++) {
		for (uint32_t gb = 0; gb < 64; gb = (gb + 1 == 4) ? 34 : gb + 1) {
			wr(s2m, 0x4004 + vid * 0x200 + gb * 8, 3u << 1);
		}
	}
	wr(s2m, 0x1000, 1);
	wr(s2m, 0x102C, 1);
	for (uint32_t t = 0; t < 10000 && !(rd(s2m, 0x1030) & 1); t += 10) {
		delay(10);
	}
	mask = (1u << nctx) - 1;
	wr(s2m, 0x70, mask);
	wr(s2m, 0x0, 0);
	wr(s2m, 0x50, mask);
	wr(s2m, 0x10, 0);
}

/* Bring up Exynos blkcon (0x11100000) in HS-only (pipe3 detached) mode and the Synopsys eUSB2 PHY (0x11110000)
 * at 19.2 MHz so utmi_clk runs before DCTL.CSFTRST (matches Google's exynos-usb-blkcon.c + phy-exynos-eusb.c). */
static void
zu_phy_init(volatile uint8_t *blk, volatile uint8_t *eusb)
{
	uint32_t v;

	printf("zusb: EUSB before 0x00..0x20: %#x %#x %#x %#x %#x %#x %#x %#x %#x; HSP_MISC %#x\n",
	    rd(eusb, 0x00), rd(eusb, 0x04), rd(eusb, 0x08), rd(eusb, 0x0c), rd(eusb, 0x10),
	    rd(eusb, 0x14), rd(eusb, 0x18), rd(eusb, 0x1c), rd(eusb, 0x20), rd(blk, 0x114));

	/* exynos_usbcon_init_link: disable Q-channel gating, force QACT, bypass VBUS/BVALID debounce */
	v = rd(blk, 0x04);
	v |= (0xFu << 9);                       /* dis_bvalid/vbusvalid/id0/linkgate_qact */
	v &= ~(1u << 8);                        /* force_qact = 0 */
	delay(500);
	wr(blk, 0x04, v);
	delay(500);
	v |= (1u << 8) | (0xFu << 4);           /* force_qact = 1, bus_filter_bypass = 0xf */
	/* exynos_usbcon_detach_pipe3_phy: HS-only (detach USB3 PIPE3, pclk = suspend_clk) */
	v |= (1u << 16) | (1u << 18);           /* force_pipe_en = 1, force_rxelecidle = 1 */
	v &= ~(1u << 17);                       /* force_phystatus = 0 */
	wr(blk, 0x04, v);

	v = rd(blk, 0x0c) & ~(1u << 1);         /* link_pclk_sel = 0 (suspend_clk) */
	wr(blk, 0x0c, v | 1u);                  /* link_sw_rst = 1 */
	delay(10);
	wr(blk, 0x0c, v & ~1u);                 /* link_sw_rst = 0 */

	wr(blk, 0x10, rd(blk, 0x10) | 3u);      /* force_bvalid | force_vbusvalid */
	wr(blk, 0x114, (rd(blk, 0x114) & ~0xF3u) | 0x12u);   /* HSP_MISC: eUSB-only rcal mux */

	/* phy_exynos_eusb_initiate (19.2 MHz, ver_minor 0): hold reset, configure PLL, release reset & enable */
	wr(eusb, 0x00, rd(eusb, 0x00) | 0x33u); /* phy_reset + ovrd + utmi_port_reset + ovrd */
	v = rd(eusb, 0x04);
	v |= (1u << 10);                        /* phy_cfg_rptr_mode = 1 */
	v &= ~((7u << 4) | 1u);                 /* ref_freq_sel = 0 (19.2 MHz), phy_enable = 0 */
	wr(eusb, 0x04, v);
	wr(eusb, 0x08, (rd(eusb, 0x08) & ~(0xFFFu << 8)) | (368u << 8)); /* pll_fb_div = 368 */
	wr(eusb, 0x0c, rd(eusb, 0x0c) & ~(0xFu << 8));                   /* pll_ref_div = 0 */
	wr(eusb, 0x14, rd(eusb, 0x14) & ~(3u << 1));                     /* fsls_vref_tune = 0 */
	wr(eusb, 0x20, rd(eusb, 0x20) & ~(1u << 6));                     /* test_iddq = 0 */
	hakios_barrier();
	delay(10);
	wr(eusb, 0x00, rd(eusb, 0x00) & ~1u);   /* release phy_reset */
	delay(10);
	wr(eusb, 0x04, rd(eusb, 0x04) | 1u);    /* phy_enable = 1 */
	delay(1000);
	delay(28);
	delay(2500);
	wr(eusb, 0x00, rd(eusb, 0x00) & ~0x30u); /* release utmi_port_reset + ovrd */
	hakios_barrier();
	delay(100);

	printf("zusb: EUSB after  0x00..0x20: %#x %#x %#x %#x %#x %#x %#x %#x %#x\n",
	    rd(eusb, 0x00), rd(eusb, 0x04), rd(eusb, 0x08), rd(eusb, 0x0c), rd(eusb, 0x10),
	    rd(eusb, 0x14), rd(eusb, 0x18), rd(eusb, 0x1c), rd(eusb, 0x20));
}

void
hakios_zuma_usbdev_init(void)
{
	uint32_t on = 0, status;
	volatile uint8_t *pmu, *cmu, *phy, *eusb;
	thread_t thread;
	int major;

	(void)PE_parse_boot_argn("zusb", &on, sizeof(on));
	if (!on) {
		return;
	}
	pmu = (volatile uint8_t *)ml_io_map(PMU_PA, 0x4000);
	if (pmu == NULL) {
		printf("zusb: no mapping of the PMU\n");
		return;
	}
	status = rd(pmu, PD_HSI0_OFF + 4);
	printf("zusb: HSI0 power domain: configuration %#x, status %#x (%s); PHY iso %#x / %#x\n",
	    rd(pmu, PD_HSI0_OFF), status, (status & 0xF) ? "on" : "off",
	    rd(pmu, PMU_USBPHY_OFF), rd(pmu, PMU_DPPHY_OFF));
	if ((status & 0xF) == 0) {
		printf("zusb: the controller's domain is off: not read\n");
		return;
	}
	cmu = (volatile uint8_t *)ml_io_map(CMU_HSI0_PA, 0x4000);
	if (cmu == NULL) {
		printf("zusb: no mapping of CMU_HSI0\n");
		return;
	}
	zu_clocks(cmu, on >= 2);
	if (on < 2) {
		return;
	}
	zu_s2mpu_open();
	dwc = (volatile uint8_t *)ml_io_map(DWC3_PA, DWC3_SIZE);
	phy = (volatile uint8_t *)ml_io_map(PHY_PA, 0x1000);
	eusb = (volatile uint8_t *)ml_io_map(EUSB_PA, 0x1000);
	if (dwc == NULL || phy == NULL || eusb == NULL) {
		printf("zusb: no mapping of the controller\n");
		return;
	}
	uint32_t abl_bus = rd(dwc, GSBUSCFG0), abl_u2 = rd(dwc, GUSB2PHYCFG0), abl_u3 = rd(dwc, GUSB3PIPECTL0), abl_gctl = rd(dwc, GCTL);
	zu_phy_init(phy, eusb);
	wr(dwc, GSBUSCFG0, abl_bus);
	wr(dwc, GUSB2PHYCFG0, abl_u2 & ~((1u << 6) | (1u << 8)));
	wr(dwc, GUSB3PIPECTL0, abl_u3 & ~(1u << 17));
	wr(dwc, GCTL, (abl_gctl & ~((3u << 12) | (3u << 4) | (1u << 1))) | (2u << 12) | 1u);
	uint32_t id = rd(dwc, GSNPSID), gctl = rd(dwc, GCTL), dsts = rd(dwc, DSTS), dctl = rd(dwc, DCTL);
	printf("zusb: GSNPSID %#x, GHWPARAMS3 %#x, GCTL %#x (PrtCapDir %u), GSTS %#x, GSBUSCFG0 %#x\n",
	    id, rd(dwc, GHWPARAMS3), gctl, (gctl >> 12) & 3, rd(dwc, GSTS), rd(dwc, GSBUSCFG0));
	printf("zusb: DCFG %#x, DCTL %#x (run %u), DSTS %#x (speed %u, link state %u, halted %u)\n",
	    rd(dwc, DCFG), dctl, dctl >> 31, dsts, dsts & 7, (dsts >> 18) & 0xF, (dsts >> 22) & 1);
	printf("zusb: GUSB2PHYCFG0 %#x, GUSB3PIPECTL0 %#x; PHY 0x00..0x1c: %#x %#x %#x %#x %#x %#x %#x %#x\n",
	    rd(dwc, GUSB2PHYCFG0), rd(dwc, GUSB3PIPECTL0), rd(phy, 0x00), rd(phy, 0x04), rd(phy, 0x08), rd(phy, 0x0c),
	    rd(phy, 0x10), rd(phy, 0x14), rd(phy, 0x18), rd(phy, 0x1c));
	if (on == 3) {
		hakios_zuma_usbmux_init();
		return;
	}
	zu_grp = lck_grp_alloc_init("zusb", LCK_GRP_ATTR_NULL);
	zu_mtx = lck_mtx_alloc_init(zu_grp, LCK_ATTR_NULL);
	if (zu_start() != 0) {
		return;
	}
	major = cdevsw_add(-1, &zu_cdevsw);
	if (major >= 0) {
		(void)devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600, "zusb");
	}
	if (kernel_thread_start(zu_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "zusb");
		thread_deallocate(thread);
	}
}

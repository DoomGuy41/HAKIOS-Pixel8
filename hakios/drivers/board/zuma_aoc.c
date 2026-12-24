/*
 * zuma_aoc.c: the Pixel 8's speaker and microphones, driven by XNU (monitor.md M4, 2026-12-18).
 *
 * The phone's sound goes through Google's audio DSP, the AoC, and two cs35l41 amplifiers on SPI. Until 2026-12-18 the
 * EL2 monitor brought them up (WinOnP8 win/monitor/audio.c, MON_AUDIO=1) and XNU wrote samples to it by HVC; this is
 * that code as a kernel driver, so the monitor can go. The steps, as Linux's drivers do them on this phone:
 *  - AoC: aoc.bin's body to its carveout (0x94000000, 48 MB; not XNU's memory), the GSA's mailbox asked to check and
 *    load it (LOAD_AOC_FW_IMG), the firmware's parameters after the image, then Trusty's hwmgr asked to start it (a
 *    page shared with Trusty by FF-A, a ql-tipc device on it, port com.android.trusty.gsa.hwmgr.aoc, AOC START), and
 *    the AoC's control block awaited (AOC_MAGIC). Its services are then rings and queues in the carveout
 *    (Google's aoc_ipc_core, zuma_aoc_ipc.h), each with a doorbell bit in one of three mailboxes.
 *  - Amplifiers (2 x cs35l41, spi@111C0000, PIO): Linux's register sequence and DSP firmware (zuma_aoc_script.h,
 *    from a trace of Linux on this phone; the DSP blocks in /fw/ampfw.bin), replayed with the AoC's commands.
 *  - Streams: playback to audio_playback1 (the speaker), capture from audio_capture0 (the microphones), 48 kHz S16
 *    stereo. The AoC plays only while a capture runs, so both start together, on the first sample written or read.
 *    Unlike the monitor (which kept them running for good), they stop again (amplifiers off) after ZAOC_IDLE_MS with
 *    nothing written and nobody listening: an idle phone keeps neither the AoC's audio nor the amplifiers awake.
 * The samples come from zuma_audio.c (the /dev/hakios-audio sink and /dev/hakios-mic) through zaoc_write/zaoc_read,
 * into 32 KB FIFOs a kernel thread moves to and from the AoC's rings every 10 ms while the streams run.
 *
 * The motor's waveform (zuma_haptic.c, haptic_pcm=1) goes the same way while the streams run: the ring "audio_haptics", the AoC's
 * source 10 in its mode Haptics, bound to the speaker's sink, which puts it in slots 2 and 3 of the four the speakers' bus has
 * (Android's mixer_paths: "TDM_0_RX Mixer EP8", "RX Slots" 2 and 3).
 *
 * Trusty, the GSA and FF-A are reached by SMC; while the monitor is still there it passes them on unchanged.
 * Files: /fw/aoc.bin.z (aoc.bin, zlib: 29 MB -> 9 MB, inflated here straight into the carveout) and /fw/ampfw.bin of
 * the small image (tools/shibafw.sh; never committed).
 * Boot-arg zaoc=0: none of this (the monitor's audio, MON_AUDIO=1, then). sysctl kern.hakios.aoc: the state.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/zlib.h>
#include <kern/kalloc.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

#include "zuma_aoc_ipc.h"
#include "zuma_aoc_script.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern void IOSleep(unsigned int milliseconds);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

void hakios_zuma_aoc_init(void);
int zaoc_state(void);
uint32_t zaoc_write(const void *data, uint32_t bytes);
uint32_t zaoc_read(void *data, uint32_t bytes);
void zaoc_info(uint64_t r[8]);

#define AOC_CARVE       0x94000000UL
#define AOC_CARVE_SZ    0x03000000UL
#define AOC_DRAM_AOC    0x98000000UL            /* AOC_BINARY_DRAM_BASE: the carveout as the AoC sees it */
#define AUD_BUF         0x93F00000UL            /* the end of tpu_fw (unused): auth header, ql-tipc page, FF-A rx/tx */
#define GSA_MB          0x16490000UL
#define AOC_REQ         0x154B0000UL
#define CHIPID          0x10000000UL
#define AUD_SPI         0x111C0000UL
#define CMU_HSI0        0x11000000UL
#define USI_SW          0x11021000UL            /* +0x18 */
#define CS1_PAGE        0x15060000UL            /* gpn1 (CUSTOM_ALIVE + 0x20), pin 0: amplifier 1's chip select */
#define ZAOC_IDLE_MS    4000u
#define AF_SZ           32768u

static const vm_offset_t mbox_pa[3] = { 0x15200000UL, 0x15220000UL, 0x15240000UL };
static const vm_offset_t rst_pa[2] = { 0x10840000UL, 0x12040000UL };   /* gpp1-1 (PERIC0) +0x20, gph2-1 (HSI1) +0x40 */
static const uint32_t rst_off[2] = { 0x20, 0x40 };

static vm_offset_t carve, abuf, gsa, aocreq, chipid, spi, cmu, usisw, cs1, mbox[3], rstv[2];
static volatile uint32_t za_state;              /* 0 off, 1 booting, 2 AoC up and amps set, 3 streams running, 0xEn failed */
static uint32_t za_err, za_cmd_err, za_rd_diff, za_ms_boot, za_starts, za_stops;
static uint64_t za_n_pb, za_n_cap, za_n_sil, za_n_cap_drop;
static uint64_t za_last_use;                    /* mach time of the last write or read */
static bool za_want;                            /* a write or a read asked for the streams */

static LCK_GRP_DECLARE(zaoc_grp, "zaoc");
static LCK_MTX_DECLARE(zaoc_mtx, &zaoc_grp);    /* the FIFOs, za_want, za_last_use */
static uint8_t pb_fifo[AF_SZ], cap_fifo[AF_SZ];
static uint32_t pb_w, pb_r, cap_w, cap_r;       /* byte counters (wrap at 2^32; AF_SZ divides it) */
static uint32_t pb_sent;                        /* bytes written into the AoC's playback ring */
static uint8_t hap_fifo[AF_SZ];                 /* the motor's samples: 48 kHz S16, the same in both channels */
static uint32_t hap_w, hap_r, hap_sent;
static volatile bool za_hap_want, za_hap_on;
static bool za_hap_failed;
static uint64_t za_n_hap, za_n_hap_sil;
static uint8_t a_tmp[3840];

static inline uint32_t
rd(vm_offset_t a)
{
	return *(volatile uint32_t *)a;
}

static inline void
wr(vm_offset_t a, uint32_t v)
{
	*(volatile uint32_t *)a = v;
}

static inline void
dsb(void)
{
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint64_t
ms_since(uint64_t t0)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	return ns / 1000000;
}

static void
udelay_(uint32_t us)
{
	if (us >= 2000) {
		IOSleep((us + 999) / 1000);
	} else {
		delay(us);
	}
}

/* ---- SMC (Trusty, FF-A): x0..x7 in, x0..x3 out ---- */
static void
smc8(uint64_t a[8])
{
	register uint64_t x0 __asm__("x0") = a[0], x1 __asm__("x1") = a[1], x2 __asm__("x2") = a[2], x3 __asm__("x3") = a[3];
	register uint64_t x4 __asm__("x4") = a[4], x5 __asm__("x5") = a[5], x6 __asm__("x6") = a[6], x7 __asm__("x7") = a[7];
	__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                         : : "memory", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
	a[0] = x0; a[1] = x1; a[2] = x2; a[3] = x3;
}

/* ---- GSA NS mailbox (gsa_mbox.c): SR0 cmd, SR1 argc, SR2.. args, INTGR1 bit 0; the reply INTSR0 bit 0 ---- */
static uint32_t
gsa_cmd(uint32_t cmd, const uint32_t *args, uint32_t argc, uint32_t ms, uint32_t *rsp)
{
	uint64_t t0 = mach_absolute_time();
	uint32_t i;

	wr(gsa + 0x80, cmd);
	wr(gsa + 0x84, argc);
	for (i = 0; i < argc; i++) {
		wr(gsa + 0x88 + 4 * i, args[i]);
	}
	wr(gsa + 0x24, 1);
	wr(gsa + 0x40, 1);
	while (!(rd(gsa + 0x2C) & 1)) {
		if (ms_since(t0) > ms) {
			return 0xFFFFFFFFu;
		}
		IOSleep(1);
	}
	if (rsp) {
		*rsp = rd(gsa + 0x88) ? rd(gsa + 0x8C) : 0;
	}
	i = rd(gsa + 0x84);
	wr(gsa + 0x24, 1);
	return i;
}

/* ---- Trusty (lib/sm, lib/trusty/tipc_dev_ql.c) ---- */
static long
tz_std(uint32_t nr, uint32_t a0, uint32_t a1, uint32_t a2)
{
	uint64_t a[8] = { nr, a0, a1, a2, 0, 0, 0, 0 };
	long r;

	smc8(a);
	r = (int)a[0];
	for (int i = 0; i < 100000; i++) {
		uint64_t b[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
		if (r == -12) {
			b[0] = 0x3C000002u;             /* SM_ERR_FIQ_INTERRUPTED: SMC_SC_RESTART_FIQ */
		} else if (r == -5) {
			b[0] = nr; b[1] = a0; b[2] = a1; b[3] = a2;     /* SM_ERR_BUSY: again */
		} else if (r == -3 || r == -13) {
			b[0] = 0x3C000000u;             /* INTERRUPTED, CPU_IDLE: SMC_SC_RESTART_LAST */
		} else {
			break;
		}
		smc8(b);
		r = (int)b[0];
	}
	return r;
}

static void
tz_nop(void)
{
	for (int i = 0; i < 1000; i++) {
		uint64_t a[8] = { 0x3C000003u, 0, 0, 0, 0, 0, 0, 0 };  /* SMC_SC_NOP */
		smc8(a);
		long r = (int)a[0];
		if (r != -12 && r != -3 && r != -14 && r != -5) {
			break;
		}
	}
}

struct qhdr { uint16_t opcode, flags; uint32_t status, handle, payload_len; };
static uint32_t q_lo, q_hi;
#define QH      ((volatile struct qhdr *)(abuf + 0x1000))
#define QP      ((volatile uint8_t *)(abuf + 0x1000 + 16))

static long
q_cmd(uint16_t op, uint32_t handle, uint32_t len)
{
	QH->opcode = op; QH->flags = 0; QH->status = 0; QH->handle = handle; QH->payload_len = len;
	dsb();
	return tz_std(0x32000020u, q_lo, q_hi, 16 + len);   /* SMC_SC_HANDLE_QL_TIPC_DEV_CMD */
}

static uint32_t
q_wait(uint32_t h, uint32_t mask)                       /* tipc events: 1 READY, 2 ERROR, 4 HUP, 8 MSG */
{
	for (int i = 0; i < 2000; i++) {
		for (int k = 0; k < 8; k++) {
			QP[k] = 0;
		}
		long r = q_cmd(2, h, 8);                    /* QL_TIPC_DEV_GET_EVENT */
		if (r < 0 || QH->status) {
			return 0x80000000u;
		}
		uint32_t ev = *(volatile uint32_t *)QP;
		if (ev & mask) {
			return ev;
		}
		tz_nop();
		IOSleep(1);
	}
	return 0;
}

/* FF-A 1.0 share of the ql-tipc page with Trusty (endpoint 0x8000), as Linux's trusty.c does at API version 5 */
static int
ffa_share(uint64_t pa, uint64_t *handle)
{
	uint64_t a[8] = { 0x84000063u, 0x10000, 0, 0, 0, 0, 0, 0 };        /* FFA_VERSION 1.0 */
	smc8(a);
	uint64_t b[8] = { 0x84000069u, 0, 0, 0, 0, 0, 0, 0 };             /* FFA_ID_GET */
	smc8(b);
	uint32_t me = (uint32_t)b[2];
	uint64_t c[8] = { 0xC4000066u, AUD_BUF + 0x2000, AUD_BUF + 0x3000, 1, 0, 0, 0, 0 };   /* FFA_RXTX_MAP */
	smc8(c);
	if (c[0] != 0x84000061u && !(c[0] == 0x84000060u && (int)c[2] == -7)) {  /* SUCCESS, or ALREADY_MAPPED */
		printf("zaoc: FF-A rxtx_map: %#llx %#llx\n", c[0], c[2]);
		return -1;
	}
	volatile uint8_t *t = (volatile uint8_t *)(abuf + 0x2000);
	for (int i = 0; i < 128; i++) {
		t[i] = 0;
	}
	*(volatile uint16_t *)(t + 0) = (uint16_t)me;
	t[2] = (2u << 4) | (1u << 2);                       /* NORMAL_MEMORY_UNCACHED: mapped so here */
	*(volatile uint32_t *)(t + 28) = 1;
	*(volatile uint16_t *)(t + 32) = 0x8000;
	t[34] = 1u << 1;                                    /* RW */
	*(volatile uint32_t *)(t + 36) = 48;
	*(volatile uint32_t *)(t + 48) = 1;
	*(volatile uint32_t *)(t + 52) = 1;
	*(volatile uint64_t *)(t + 64) = pa;
	*(volatile uint32_t *)(t + 72) = 1;
	dsb();
	uint64_t d[8] = { 0x84000073u, 80, 80, 0, 0, 0, 0, 0 };            /* FFA_MEM_SHARE */
	smc8(d);
	if (d[0] != 0x84000061u) {
		printf("zaoc: FF-A mem_share: %#llx %#llx\n", d[0], d[2]);
		return -1;
	}
	*handle = (d[2] & 0xFFFFFFFFu) | (d[3] << 32);
	return 0;
}

static int
hwmgr_aoc_start(void)
{
	static const char port[] = "com.android.trusty.gsa.hwmgr.aoc";
	uint64_t hnd = 0;
	long r;
	uint32_t i, h, ev, state = 0;

	printf("zaoc: FF-A: sharing the ql-tipc page\n");
	if (ffa_share(AUD_BUF + 0x1000, &hnd)) {
		return -1;
	}
	q_lo = (uint32_t)hnd; q_hi = (uint32_t)(hnd >> 32);
	for (i = 0; i < 1024; i++) {
		((volatile uint32_t *)(abuf + 0x1000))[i] = 0;
	}
	r = tz_std(0x3200001Eu, q_lo, q_hi, 4096);          /* SMC_SC_CREATE_QL_TIPC_DEV */
	if (r) {
		printf("zaoc: Trusty: ql-tipc device not made (%ld)\n", r);
		return -2;
	}
	for (i = 0; i < 16; i++) {
		QP[i] = 0;
	}
	for (i = 0; i < sizeof(port); i++) {
		QP[16 + i] = (uint8_t)port[i];
	}
	r = q_cmd(1, 0, 16 + sizeof(port));                 /* CONNECT */
	h = QH->handle;
	if (r < 0 || QH->status || !((ev = q_wait(h, 0xF)) & 1)) {
		printf("zaoc: Trusty: hwmgr connect failed\n");
		return -3;
	}
	*(volatile uint32_t *)(QP + 0) = 1;                 /* HWMGR_CMD_STATE_CMD */
	*(volatile uint32_t *)(QP + 4) = 1;                 /* GSA_AOC_START */
	r = q_cmd(3, h, 8);                                 /* SEND */
	if (r >= 0 && (q_wait(h, 0xE) & 8) && q_cmd(4, h, 0) >= 0) {   /* RECV: {cmd | 1 << 31, err, state} */
		state = *(volatile uint32_t *)(QP + 8) | (*(volatile uint32_t *)(QP + 4) << 16);
	}
	q_cmd(5, h, 0);                                     /* DISCONNECT */
	tz_std(0x3200001Fu, q_lo, q_hi, 4096);              /* SMC_SC_SHUTDOWN_QL_TIPC_DEV */
	printf("zaoc: Trusty: hwmgr AOC START: state %#x\n", state);
	return state == 2 ? 0 : -4;
}

/* ---- the AoC: load, start, services ---- */
static void *aipc;
static aoc_service *a_out_ctl, *a_in_ctl, *a_pb, *a_cap, *a_hap;

static aoc_service *
aoc_svc(const char *name)
{
	struct aoc_control_block *cb = aipc;

	for (uint32_t i = 0; i < cb->services; i++) {
		const char *nm = (const char *)aipc + cb->services_offset + i * cb->service_size;
		uint32_t k;
		for (k = 0; name[k] && nm[k] == name[k]; k++) {
		}
		if (!name[k] && !nm[k]) {
			return (aoc_service *)(uintptr_t)nm;
		}
	}
	return NULL;
}

static voidpf
z_get(__unused voidpf opaque, unsigned items, unsigned size)
{
	size_t n = (size_t)items * size + 16;
	uint8_t *p = kalloc_data(n, Z_WAITOK);

	if (p == NULL) {
		return Z_NULL;
	}
	*(size_t *)p = n;
	return p + 16;
}

static void
z_put(__unused voidpf opaque, voidpf address)
{
	if (address != NULL) {
		uint8_t *p = (uint8_t *)address - 16;
		kfree_data(p, *(size_t *)p);
	}
}

/* aoc.bin's 4 KB auth header to hdr, its body into the carveout (_aoc_fw_commit): the body's length, 0 if it fails */
static const uint8_t *fw_plain, *fw_z, *fw_amp;          /* found by hakios_zuma_aoc_init, on the boot thread */
static uint64_t fw_plain_len, fw_z_len, fw_amp_len;

static uint64_t
aoc_fw_place(uint8_t *hdr)
{
	uint64_t flen = fw_plain_len, out = 0;
	const uint8_t *fw = fw_plain;

	if (fw != NULL) {
		if (flen <= 4096 || flen - 4096 > AOC_CARVE_SZ) {
			return 0;
		}
		memcpy(hdr, fw, 4096);
		zaoc_io_to((void *)carve, fw + 4096, flen - 4096);
		return flen - 4096;
	}
	fw = fw_z;
	flen = fw_z_len;
	if (fw == NULL) {
		return 0;
	}
	/* inflated through a cached 64 KB buffer: zlib reads back what it wrote, and the carveout is uncached */
	const uint32_t chunk = 65536;
	uint8_t *buf = kalloc_data(chunk, Z_WAITOK);
	z_stream zs;
	int zr = Z_OK;

	if (buf == NULL) {
		return 0;
	}
	bzero(&zs, sizeof(zs));
	zs.zalloc = z_get;
	zs.zfree = z_put;
	zs.next_in = (Bytef *)(uintptr_t)fw;
	zs.avail_in = (uInt)flen;
	if (inflateInit(&zs) != Z_OK) {
		kfree_data(buf, chunk);
		return 0;
	}
	while (zr == Z_OK) {
		zs.next_out = buf;
		zs.avail_out = chunk;
		zr = inflate(&zs, Z_NO_FLUSH);
		uint64_t n = chunk - zs.avail_out, off = 0;
		if (zr != Z_OK && zr != Z_STREAM_END) {
			break;
		}
		while (off < n) {
			if (out < 4096) {
				uint64_t k = MIN(n - off, 4096 - out);
				memcpy(hdr + out, buf + off, k);
				out += k; off += k;
			} else {
				if (out - 4096 + (n - off) > AOC_CARVE_SZ) {
					zr = Z_DATA_ERROR;
					break;
				}
				zaoc_io_to((void *)(carve + (out - 4096)), buf + off, n - off);
				out += n - off; off = n;
			}
		}
	}
	inflateEnd(&zs);
	kfree_data(buf, chunk);
	if (zr != Z_STREAM_END || out <= 4096) {
		printf("zaoc: aoc.bin.z: inflate stopped (%d) after %llu bytes\n", zr, out);
		return 0;
	}
	return out - 4096;
}

static int
aoc_boot(void)
{
	static uint8_t hdr[4096];
	uint32_t len, img_size, rsp = 0;
	uint64_t body;

	wr(aocreq, 1);                                      /* aoc_req: request_aoc_on */
	for (int i = 0; i < 1000 && !(rd(aocreq + 0x40) & 1); i++) {
		delay(100);
	}
	printf("zaoc: AoC power asked (%#x); placing its firmware\n", rd(aocreq + 0x40));
	body = aoc_fw_place(hdr);
	printf("zaoc: firmware placed: %llu bytes\n", body);
	if (body < 0x1000) {
		return -1;
	}
	len = *(const uint32_t *)(hdr + 1036);              /* auth header v2: the body's length */
	img_size = *(volatile uint32_t *)(carve + 12);      /* superbin image_size: the IPC's offset */
	if (*(const uint32_t *)(hdr + 1024) != 0x00434F41u || *(volatile uint32_t *)carve != 0xaabbccddu ||
	    len > body || img_size >= AOC_CARVE_SZ) {
		return -2;
	}
	zaoc_io_to((void *)abuf, hdr, 4096);
	dsb();
	{
		uint32_t a[4] = { (uint32_t)AUD_BUF, 0, (uint32_t)AOC_CARVE, 0 };
		uint32_t e = gsa_cmd(90, a, 4, 10000, NULL);  /* GSA_MB_CMD_LOAD_AOC_FW_IMG */
		if (e) {
			printf("zaoc: the GSA did not load the AoC's firmware: %#x\n", e);
			return -3;
		}
	}
	{   /* aoc_pass_fw_information */
		vm_offset_t ipc = carve + img_size;
		uint32_t c0 = rd(chipid), c10 = rd(chipid + 0x10), v;
		uint64_t top = AOC_DRAM_AOC + AOC_CARVE_SZ;
		const uint32_t kv[][2] = {
			{ 0x1001, 0x40302 }, { 0x1002, 0x10000 }, { 0x1003, 0 }, { 0x1005, (uint32_t)AOC_CARVE },
			{ 0x1006, (uint32_t)AOC_CARVE_SZ }, { 0x1007, (uint32_t)(top - 0x400000) }, { 0x1008, 0x400000 },
			{ 0x100C, (uint32_t)(top - 0x404000) }, { 0x100D, 0x4000 }, { 0x100E, (uint32_t)(top - 0x414000) },
			{ 0x100F, 0x10000 }, { 0x1009, 0 }, { 0x100A, 0 }, { 0x100B, 0 }, { 0x1010, 0 }, { 0x1011, 0 },
			{ 0x1012, ((c0 & 0xF) << 4) | ((c10 >> 16) & 0xF) }, { 0x1013, c0 & 0xFF }, { 0x1014, 0 },
			{ 0x1015, 0 }, { 0x1016, c0 & 0xFFFFF000u }, { 0x1017, 0 },
		};
		uint32_t n = sizeof(kv) / sizeof(kv[0]);
		uint64_t t0;

		wr(ipc, 0x0a0cda7a); wr(ipc + 4, n); wr(ipc + 8, 12 + n * 12);
		for (uint32_t i = 0; i < n; i++) {
			v = kv[i][0] == 0x1011 ? (uint32_t)mach_absolute_time() * 2654435761u : kv[i][1];
			wr(ipc + 12 + i * 12, kv[i][0]); wr(ipc + 16 + i * 12, 4); wr(ipc + 20 + i * 12, v);
		}
		dsb();
		printf("zaoc: the GSA loaded it; Trusty asked to start it\n");
		if (hwmgr_aoc_start()) {
			return -4;
		}
		t0 = mach_absolute_time();
		while (rd(ipc) != 0xA0C00A0Cu) {            /* AOC_MAGIC in the control block */
			if (ms_since(t0) > 5000) {
				(void)gsa_cmd(91, (uint32_t[]){ 0 }, 1, 100, &rsp);
				printf("zaoc: the AoC did not come up: GSA state %#x\n", rsp);
				return -5;
			}
			IOSleep(1);
		}
		aipc = (void *)ipc;
	}
	a_out_ctl = aoc_svc("audio_output_control");
	a_in_ctl = aoc_svc("audio_input_control");
	a_pb = aoc_svc("audio_playback1");
	a_cap = aoc_svc("audio_capture0");
	a_hap = aoc_svc("audio_haptics");                   /* (NULL: no waveform for the motor) */
	return (a_out_ctl && a_in_ctl && a_pb && a_cap) ? 0 : -6;
}

static void aoc_signal(aoc_service *s);

/* the AoC's other services (zuma_usf.c: the sensor hub). NULL: the AoC is not up, or has no such service */
void *zaoc_service(const char *name);
bool zaoc_service_write(void *service, const void *message, size_t bytes);
int zaoc_service_read(void *service, void *message, size_t room);
void *
zaoc_service(const char *name)
{
	return za_state >= 2 && za_state < 0xE0 && aipc != NULL ? (void *)aoc_svc(name) : NULL;
}

bool
zaoc_service_write(void *service, const void *message, size_t bytes)
{
	if (!aoc_service_write_message(service, aipc, AOC_DOWN, message, bytes)) {
		return false;
	}
	aoc_signal(service);
	return true;
}

/* its counters: sent to the AoC, taken by it, sent by it, taken by us; then its interrupt, flags and room to send */
void zaoc_service_counts(void *service, uint32_t r[7]);
void
zaoc_service_counts(void *service, uint32_t r[7])
{
	struct aoc_ipc_service_header *h = service;

	r[0] = h->regions[AOC_DOWN].tx;
	r[1] = h->regions[AOC_DOWN].rx;
	r[2] = h->regions[AOC_UP].tx;
	r[3] = h->regions[AOC_UP].rx;
	r[4] = (uint32_t)aoc_service_irq_index(service);
	r[5] = h->flags;
	r[6] = (uint32_t)aoc_service_slots_available_to_write(service, AOC_DOWN);
}

/* the I-th service, NULL: no more */
void *zaoc_service_at(uint32_t i, char name[33]);
void *
zaoc_service_at(uint32_t i, char name[33])
{
	struct aoc_control_block *cb = aipc;
	const char *nm;

	if (za_state < 2 || za_state >= 0xE0 || cb == NULL || i >= cb->services) {
		return NULL;
	}
	nm = (const char *)aipc + cb->services_offset + i * cb->service_size;
	for (uint32_t k = 0; k < 32; k++) {
		name[k] = nm[k];
	}
	name[32] = 0;
	return (void *)(uintptr_t)nm;
}

/* the next message's bytes, 0: none */
int
zaoc_service_read(void *service, void *message, size_t room)
{
	size_t bytes = room;

	if (!aoc_service_can_read_message(service, AOC_UP) || !aoc_service_read_message(service, aipc, AOC_UP, message, &bytes)) {
		return 0;
	}
	return (int)bytes;
}

static void
aoc_signal(aoc_service *s)                              /* mailbox-wc.c: 1 << (irq % 16) at INTGR0 */
{
	int irq = aoc_service_irq_index(s);

	if (irq >= 0 && irq < 48) {
		wr(mbox[irq / 16] + 0x20, 1u << (irq % 16));
	}
}

static int
aoc_cmd(int ch, const uint8_t *cmd, uint32_t len)       /* aoc_alsa_hw.c aoc_audio_control */
{
	static uint8_t rsp[1024];
	aoc_service *s = ch ? a_in_ctl : a_out_ctl;
	size_t sz;
	uint64_t t0;

	while (aoc_service_can_read_message(s, AOC_UP)) {
		sz = sizeof(rsp);
		aoc_service_read_message(s, aipc, AOC_UP, rsp, &sz);
	}
	if (!aoc_service_write_message(s, aipc, AOC_DOWN, cmd, len)) {
		za_cmd_err++;
		return -1;
	}
	aoc_signal(s);
	t0 = mach_absolute_time();
	while (!aoc_service_can_read_message(s, AOC_UP)) {
		if (ms_since(t0) > 1000) {
			za_cmd_err++;
			printf("zaoc: AoC command %#x: no answer\n", cmd[4] | (cmd[5] << 8));
			return -2;
		}
		delay(50);
	}
	sz = sizeof(rsp);
	aoc_service_read_message(s, aipc, AOC_UP, rsp, &sz);
	if (sz == 4) {
		za_cmd_err++;
		printf("zaoc: AoC command %#x: error %#x\n", cmd[4] | (cmd[5] << 8), *(uint32_t *)rsp);
	}
	return (int)sz;
}

/* ---- amplifiers: SPI (spi-s3c64xx.c, PIO), cs35l41 framing (cs35l41-spi.c's regmap) ---- */
static void
a_gpio(vm_offset_t con, int pin, int v)
{
	wr(con, (rd(con) & ~(0xFu << (pin * 4))) | (1u << (pin * 4)));
	wr(con + 4, (rd(con + 4) & ~(1u << pin)) | ((uint32_t)!!v << pin));
}

static void
a_spi_flush(void)
{
	uint32_t v = rd(spi) & ~3u;

	wr(spi, v);
	wr(spi + 0x20, 0);
	wr(spi, (v | (1u << 5)) & ~(1u << 6));
	for (int i = 0; i < 1000 && ((rd(spi + 0x14) >> 6) & 0x7F); i++) {
		delay(1);
	}
	for (int i = 0; i < 1000 && ((rd(spi + 0x14) >> 15) & 0x7F); i++) {
		(void)*(volatile uint8_t *)(spi + 0x1C);
	}
	wr(spi, rd(spi) & ~(1u << 5));
}

static void
a_spi_init(void)
{
	static const uint32_t gates[] = { 0x211c, 0x20f4, 0x20f8, 0x20b0 };   /* USI1 HSI0 gates (cmucal-sfr.c) */

	for (uint32_t i = 0; i < 4; i++) {
		wr(cmu + gates[i], rd(cmu + gates[i]) | (3u << 20));
	}
	wr(cmu + 0x1018, rd(cmu + 0x1018) | 1);             /* OSCCLK */
	wr(cmu + 0x1818, rd(cmu + 0x1818) & ~0xFu);         /* /1: SCK 6.1 MHz */
	wr(cmu + 0x30c8, rd(cmu + 0x30c8) | 2u);            /* QCH CLOCK_REQ */
	delay(10);
	wr(usisw + 0x18, (rd(usisw + 0x18) & ~7u) | 4);
	wr(spi + 0xC8, (rd(spi + 0xC8) & ~4u) | 2u);        /* USI_OPTION CLKREQ_ON */
	wr(spi + 0xC4, 0);                                  /* USI_CON out of reset */
	wr(usisw + 0x18, (rd(usisw + 0x18) & ~7u) | 2);
	wr(spi + 0x0C, 1);
	wr(spi + 0x10, 0);
	wr(spi + 0x08, 0);
	wr(spi + 0x20, 0);
	wr(spi + 0x24, 0x1e); wr(spi + 0x24, 0);
	wr(spi + 0x28, 0);
	wr(spi + 0x08, 0x3FFu << 19);
	a_spi_flush();
	wr(spi, rd(spi) & ~((1u << 4) | (1u << 3) | (1u << 2)));
	wr(spi + 0x2C, 1);
	a_gpio(cs1 + 0x20, 0, 1);
}

static int
a_spi_xfer(int amp, uint8_t *buf, uint32_t len)
{
	int ok = 0;

	if (amp == 0) {
		wr(spi + 0x0C, 0);                          /* manual CS, the native line active */
	} else {
		a_gpio(cs1 + 0x20, 0, 0);
		wr(spi + 0x0C, 1u | 2u | (2u << 4));        /* cs-gpio, AUTO, NSC_CNT_2 */
	}
	for (uint32_t off = 0; off < len;) {
		uint32_t n = len - off > 64 ? 64 : len - off, i, t;
		uint32_t ch = (rd(spi) & ~1u) | 2u;
		wr(spi + 0x20, rd(spi + 0x20) & ~(1u << 16));
		wr(spi + 0x20, n);
		wr(spi + 0x20, rd(spi + 0x20) | (1u << 16));
		wr(spi + 0x08, rd(spi + 0x08) & ~1u);
		for (i = 0; i < n; i++) {
			wr(spi + 0x18, buf[off + i]);
		}
		wr(spi, ch | 1u);
		for (t = 0; t < 20000 && ((rd(spi + 0x14) >> 15) & 0x7F) < n; t++) {
			delay(1);
		}
		if (t >= 20000) {
			ok = -1;
		}
		for (i = 0; i < n; i++) {
			buf[off + i] = *(volatile uint8_t *)(spi + 0x1C);
		}
		a_spi_flush();
		off += n;
	}
	if (amp == 1) {
		a_gpio(cs1 + 0x20, 0, 1);
	}
	wr(spi + 0x0C, 1);
	return ok;
}

static uint8_t a_spibuf[6 + 20480];
static const uint8_t *a_ampf;

static int
amp_wr(int amp, uint32_t reg, uint32_t val)
{
	uint8_t *b = a_spibuf;

	b[0] = reg >> 24; b[1] = reg >> 16; b[2] = reg >> 8; b[3] = reg; b[4] = b[5] = 0;
	b[6] = val >> 24; b[7] = val >> 16; b[8] = val >> 8; b[9] = val;
	return a_spi_xfer(amp, b, 10);
}

static uint32_t
amp_rd(int amp, uint32_t reg)
{
	uint8_t *b = a_spibuf;

	b[0] = (reg >> 24) | 0x80; b[1] = reg >> 16; b[2] = reg >> 8; b[3] = reg; b[4] = b[5] = 0;
	b[6] = b[7] = b[8] = b[9] = 0;
	a_spi_xfer(amp, b, 10);
	return ((uint32_t)b[6] << 24) | ((uint32_t)b[7] << 16) | ((uint32_t)b[8] << 8) | b[9];
}

static int
amp_blk(int amp, uint32_t reg, uint32_t len)
{
	uint32_t n = *(const uint32_t *)(a_ampf + 4);
	const uint8_t *p = a_ampf + 8, *d = NULL;

	for (uint32_t i = 0; i < n; i++) {
		uint32_t m = *(const uint32_t *)p, rg = *(const uint32_t *)(p + 4), ln = *(const uint32_t *)(p + 8);
		if (rg == reg && ln == len && (m & (1u << amp))) {
			d = p + 12;
			break;
		}
		p += 12 + ((ln + 3) & ~3u);
	}
	if (!d || len > sizeof(a_spibuf) - 6) {
		return -1;
	}
	a_spibuf[0] = reg >> 24; a_spibuf[1] = reg >> 16; a_spibuf[2] = reg >> 8; a_spibuf[3] = reg;
	a_spibuf[4] = a_spibuf[5] = 0;
	memcpy(a_spibuf + 6, d, len);
	return a_spi_xfer(amp, a_spibuf, 6 + len);
}

static void
amp_reset(int amp)
{
	a_gpio(rstv[amp] + rst_off[amp], 1, 0);
	udelay_(2200);
	a_gpio(rstv[amp] + rst_off[amp], 1, 1);
	udelay_(3500);
}

static uint32_t za_diff_said;                          /* (the differing reads said since the last start or stop) */

/* what the amplifiers say of themselves (cs35l41.h): power, faults latched (IRQ1_STATUS1: bit 31 short, 17 too hot, 15
 * warm, 6-8 the boost), the DSP's answer (mailbox 2: 0 running, 1 paused, 2 ready to stop) */
static void
amps_say(const char *when)
{
	for (int a = 0; a < 2; a++) {
		uint32_t on = amp_rd(a, 0x2014), blocks = amp_rd(a, 0x2018), i1 = amp_rd(a, 0x10010), i2 = amp_rd(a, 0x10014),
		    i3 = amp_rd(a, 0x10018), raw = amp_rd(a, 0x10090), mb = amp_rd(a, 0x13004), vol = amp_rd(a, 0x6000),
		    gain = amp_rd(a, 0x6c04), core = amp_rd(a, 0x2bc1000);

		printf("zaoc: %s: amplifier %d: enabled %#x, blocks %#x, irq %#x %#x %#x (now %#x), dsp %#x core %#x, volume %#x "
		    "gain %#x\n", when, a, on, blocks, i1, i2, i3, raw, mb, core, vol, gain);
	}
}

/*
 * The amplifiers' DSP cores run since the first start: as_stop only pauses them (mailbox command 1), and as_start --
 * recorded from Linux's first start -- would start them again: the core then answered its RESUME with 0xffffffff, every
 * start after the first (2026-12-21; the samples went on being taken).
 * As Linux (cs35l41.c, halo_booted), a later start leaves the core and its memory protection (0x2bc....) alone and only
 * resumes it.
 */
static bool amp_dsp_on;
static bool amp_redo;                                   /* set both amplifiers up from their reset at the next start */
static uint32_t za_redone;

static bool
amps_running(void)                                      /* the DSPs' answer to RESUME: 0, within 5 ms (as Linux waits) */
{
	bool ok = true;

	for (int a = 0; a < 2; a++) {
		uint32_t st = ~0u;

		for (int i = 0; i < 5 && (st = amp_rd(a, 0x13004)) != 0; i++) {
			udelay_(1000);
		}
		ok = ok && st == 0;
	}
	return ok;
}

static void
aud_run(const struct aop *ops, uint32_t n)
{
	za_diff_said = 0;
	for (uint32_t i = 0; i < n; i++) {
		const struct aop *o = &ops[i];

		if (ops == as_start && amp_dsp_on && o->op < 2 && ((o->reg >> 16) == 0x02bc || (o->op == 1 && o->reg == 0x13004))) {
			continue;                           /* (the core runs already; its answer: amps_running()) */
		}
		switch (o->op) {
		case 0: if (amp_wr(o->a, o->reg, o->val)) { za_err++; } break;
		case 1: {
			uint32_t got = amp_rd(o->a, o->reg);

			if (o->reg == 0x10010 && (got & 0x800000) != 0) {
				break;                          /* (powered down already: Linux read it a few times until then) */
			}
			if (got != o->val) {
				za_rd_diff++;
				if (za_diff_said++ < 24) {
					printf("zaoc: amplifier %u: %#x reads %#x, Linux read %#x\n", o->a, o->reg, got, o->val);
				}
			}
			break;
		}
		case 2: if (amp_blk(o->a, o->reg, o->val)) { za_err++; } break;
		case 3: udelay_(o->val); break;
		case 4: amp_reset(o->a); break;
		case 5: aoc_cmd(o->a, &aoc_cmd_bytes[o->reg], o->val); break;
		}
	}
}

#define NOPS(t) ((uint32_t)(sizeof(t) / sizeof((t)[0])))

/* ---- streams ---- */
static uint32_t
af_put(uint8_t *q, uint32_t *w, uint32_t r, const uint8_t *d, uint32_t n)
{
	uint32_t room = AF_SZ - (*w - r), i;

	if (n > room) {
		n = room;
	}
	for (i = 0; i < n; i++) {
		q[(*w + i) % AF_SZ] = d[i];
	}
	*w += n;
	return n;
}

static uint32_t
af_get(uint8_t *q, uint32_t w, uint32_t *r, uint8_t *d, uint32_t n)
{
	uint32_t have = w - *r, i;

	if (n > have) {
		n = have;
	}
	for (i = 0; i < n; i++) {
		d[i] = q[(*r + i) % AF_SZ];
	}
	*r += n;
	return n;
}

static void
streams_start(void)                                     /* capture, amplifiers on, playback endpoint, source on */
{
	uint64_t t0 = mach_absolute_time();
	uint32_t e = za_err, c = za_cmd_err;

	bool resumed = amp_dsp_on && !amp_redo;

	/* as_stop mutes both (AMP_OUT_MUTE bit 4) and as_start, recorded from a first start, never had to undo it: every sound
	 * after the first 4 s of quiet was silent (2026-12-21). Linux's cs35l41_digital_mute clears it. */
	for (int a = 0; a < 2 && resumed; a++) {
		if (amp_wr(a, 0x2024, 0)) {
			za_err++;
		}
	}
	if (!amp_redo) {
		aud_run(as_start, NOPS(as_start));
	}
	if (amp_redo || !amps_running()) {
		amps_say(amp_redo ? "asked to be set up again" : "the DSP does not run");
		if (!amp_redo) {
			aud_run(as_stop, NOPS(as_stop));
		}
		amp_redo = amp_dsp_on = false;
		za_redone++;
		aud_run(as_probe, NOPS(as_probe));              /* (the amplifiers' reset, their firmware and set-up) */
		aud_run(as_setup, NOPS(as_setup));
		aud_run(as_start, NOPS(as_start));
		printf("zaoc: the amplifiers set up from their reset: the DSPs %s\n", amps_running() ? "run" : "DO NOT RUN");
	}
	amp_dsp_on = true;
	pb_sent = (uint32_t)aoc_ring_bytes_written(a_pb, AOC_DOWN);
	for (int i = 0; i < 4; i++) {                       /* aplay's start: 4 x 1920 bytes */
		bzero(a_tmp, 1920);
		if (aoc_service_write_message(a_pb, aipc, AOC_DOWN, a_tmp, 1920)) {
			pb_sent += 1920;
		}
	}
	za_starts++;
	za_state = 3;
	printf("zaoc: streams started (%s) in %llu ms (%u SPI errors, %u AoC command errors)\n", resumed ? "the DSPs resumed" :
	    "the DSPs started", ms_since(t0), za_err - e,
	    za_cmd_err - c);
}

/* the motor's source: Linux's aoc_audio_path_bind, aoc_audio_playback_set_params(2) and aoc_audio_playback_source_on for its PCM 7 */
#define HAP_AHEAD       7680u                           /* bytes ahead of the AoC, 40 ms: as the speaker's, so that both keep in step */
static void
hap_source(bool on)
{
	const uint8_t source[10] = { 0, 0, 10, 0, 201, 0, 0, 0, 10, on };
	const uint8_t bind[11] = { 0, 0, 11, 0, 15, 1, 0, 0, 10, 0, on };                       /* CMD_AUDIO_OUTPUT_BIND2: to sink 0 */

	(void)aoc_cmd(0, on ? bind : source, on ? sizeof(bind) : sizeof(source));
	if (on) {
		static const uint8_t setup[28] = { 0, 0, 28, 0, 206, 0, 0, 0, 0, 0, 0, 0, 0x80, 0xbb, 0, 0, 0, 0, 0, 0,
			2, 1, 5, 1, 0, 10, 1, 3 };      /* 2 channels, 16 bits, 48 kHz, fixed point; source 10, wrap, mode Haptics */
		static const uint8_t setup2[18] = { 0, 0, 18, 0, 42, 1, 0, 0, 10, 0, 0x3c, 0, 0, 0, 0x0f, 0, 0, 3 };

		(void)aoc_cmd(0, setup, sizeof(setup));
		(void)aoc_cmd(0, setup2, sizeof(setup2));
		hap_sent = (uint32_t)aoc_ring_bytes_written(a_hap, AOC_DOWN);
		bzero(a_tmp, 1920);
		for (uint32_t i = 0; i < HAP_AHEAD / 1920; i++) {
			if (aoc_service_write_message(a_hap, aipc, AOC_DOWN, a_tmp, 1920)) {
				hap_sent += 1920;
			}
		}
	}
	(void)aoc_cmd(0, on ? source : bind, on ? sizeof(source) : sizeof(bind));
}

/* on and off as zuma_haptic.c asks, while the streams run; then FIFO -> ring, silence when nothing comes */
static void
hap_pump(void)
{
	static uint64_t fed;                            /* when the last samples came */

	if (za_hap_want != za_hap_on && !za_hap_failed && a_hap != NULL) {
		const uint32_t c = za_cmd_err;
		const bool on = za_hap_want;

		za_hap_on = za_hap_on && on;
		hap_source(on);
		lck_mtx_lock(&zaoc_mtx);
		hap_r = hap_w;
		lck_mtx_unlock(&zaoc_mtx);
		if (on && za_cmd_err != c) {
			printf("zaoc: the AoC does not take the motor's waveform\n");
			za_hap_failed = true;
			hap_source(false);
			return;
		}
		za_hap_on = on;
	}
	for (int k = 0; k < 8 && za_hap_on; k++) {
		const uint32_t ahead = hap_sent - (uint32_t)aoc_ring_bytes_read(a_hap, AOC_DOWN);
		uint32_t got;

		if (ahead > 15360u - 960u) {
			break;
		}
		lck_mtx_lock(&zaoc_mtx);
		got = af_get(hap_fifo, hap_w, &hap_r, a_tmp, MIN(15360u - ahead, (uint32_t)sizeof(a_tmp)) & ~3u) & ~3u;
		lck_mtx_unlock(&zaoc_mtx);
		if (got != 0) {
			fed = mach_absolute_time();
		} else {
			/* (between two blocks of a waveform only when it would run dry: silence there is a click) */
			if (ahead >= (ms_since(fed) > 30 ? HAP_AHEAD : 1920u)) {
				break;
			}
			got = 1920;
			bzero(a_tmp, got);
			za_n_hap_sil += got;
		}
		if (!aoc_service_write_message(a_hap, aipc, AOC_DOWN, a_tmp, got)) {
			break;
		}
		hap_sent += got;
		za_n_hap += got;
	}
}

static void
streams_stop(void)                                      /* source off, amplifiers off, capture stop */
{
	uint64_t t0 = mach_absolute_time();
	uint32_t e = za_err, c = za_cmd_err;

	if (za_hap_on) {
		za_hap_on = false;
		hap_source(false);
	}
	aud_run(as_stop, NOPS(as_stop));
	za_stops++;
	za_state = 2;
	printf("zaoc: streams stopped in %llu ms (%u SPI errors, %u AoC command errors): %llu bytes played, %llu of them "
	    "silence\n", ms_since(t0), za_err - e, za_cmd_err - c, za_n_pb, za_n_sil);
}

/* FIFO -> the AoC's playback ring (never more than 15360 bytes ahead of it, like aplay's buffer; silence when nothing
 * comes), the capture ring -> FIFO. */
static void
pump(void)
{
	for (int k = 0; k < 8; k++) {
		uint32_t consumed = (uint32_t)aoc_ring_bytes_read(a_pb, AOC_DOWN), ahead = pb_sent - consumed, n, got;
		if (ahead > 15360u - 960u) {
			break;
		}
		n = MIN(15360u - ahead, (uint32_t)sizeof(a_tmp)) & ~3u;
		lck_mtx_lock(&zaoc_mtx);
		got = af_get(pb_fifo, pb_w, &pb_r, a_tmp, n) & ~3u;
		lck_mtx_unlock(&zaoc_mtx);
		if (!got) {
			if (ahead >= 7680) {
				break;                      /* enough queued: wait for samples */
			}
			got = 1920;
			bzero(a_tmp, got);
			za_n_sil += got;
		}
		if (aoc_service_write_message(a_pb, aipc, AOC_DOWN, a_tmp, got)) {
			pb_sent += got;
			za_n_pb += got;
		} else {
			break;
		}
	}
	for (int k = 0; k < 8; k++) {
		size_t avail = aoc_ring_bytes_available_to_read(a_cap, AOC_UP), sz;
		if (!avail) {
			break;
		}
		sz = MIN(avail, sizeof(a_tmp));
		aoc_service_read_message(a_cap, aipc, AOC_UP, a_tmp, &sz);
		za_n_cap += sz;
		lck_mtx_lock(&zaoc_mtx);
		if (AF_SZ - (cap_w - cap_r) < sz) {         /* drop the oldest */
			cap_r = cap_w - (AF_SZ - (uint32_t)sz);
			za_n_cap_drop += sz;
		}
		af_put(cap_fifo, &cap_w, cap_r, a_tmp, (uint32_t)sz);
		lck_mtx_unlock(&zaoc_mtx);
	}
}

static int
audio_boot(void)
{
	uint64_t alen = 0, t0 = mach_absolute_time();
	int r;

	a_ampf = fw_amp;
	alen = fw_amp_len;
	if (a_ampf == NULL || alen < 8 || *(const uint32_t *)a_ampf != 0x46504d41u) {
		printf("zaoc: /fw/ampfw.bin missing: no sound\n");
		return 0xE1;
	}
	/* the sensors' supplies, on before the AoC looks for them (Linux's aoc.c: reset_sensor_power) */
	{
		extern int hakios_pmic_sub_ldo(uint8_t reg, uint32_t min, uint32_t lo, uint32_t hi, uint8_t *was);
		uint8_t v18 = 0, v33 = 0;
		const int a = hakios_pmic_sub_ldo(0x35, 700000, 1600000, 1950000, &v18),        /* L7S_SENSORS */
		    b = hakios_pmic_sub_ldo(0x33, 1800000, 2500000, 3300000, &v33);             /* L5S_PROX */

		printf("zaoc: the sensors' supplies: 1.8 V %d (was %#x), 3.3 V %d (was %#x) (0: on)\n", a, v18, b, v33);
		IOSleep(5);
	}
	if ((r = aoc_boot()) != 0) {
		printf("zaoc: the AoC did not start (%d)\n", r);
		return 0xE0 | (-r & 0xF);
	}
	printf("zaoc: the AoC is up (%llu ms)\n", ms_since(t0));
	a_spi_init();
	aud_run(as_probe, NOPS(as_probe));
	aud_run(as_setup, NOPS(as_setup));
	za_ms_boot = (uint32_t)ms_since(t0);
	printf("zaoc: the amplifiers are set up: %u ms in all, %u SPI errors, %u AoC command errors, %u reads that "
	    "differ from Linux's\n", za_ms_boot, za_err, za_cmd_err, za_rd_diff);
	return 2;
}

static uint32_t za_delay_s = 3;

static void
zaoc_thread(__unused void *arg, __unused wait_result_t w)
{
	/* (30 s until 2026-12-21, so that a failure here would not hide the phone: every sound before ~55 s was lost) */
	IOSleep(za_delay_s * 1000);
	printf("zaoc: starting the AoC\n");
	za_state = (uint32_t)audio_boot();
	if (za_state != 2) {
		return;
	}
	for (;;) {
		if (za_state == 2) {
			lck_mtx_lock(&zaoc_mtx);
			while (!za_want) {
				(void)lck_mtx_sleep(&zaoc_mtx, LCK_SLEEP_DEFAULT, (event_t)&za_want, THREAD_UNINT);
			}
			lck_mtx_unlock(&zaoc_mtx);
			streams_start();
		}
		pump();
		hap_pump();
		lck_mtx_lock(&zaoc_mtx);
		if (ms_since(za_last_use) > ZAOC_IDLE_MS && pb_w == pb_r) {
			za_want = false;
		}
		bool stop = !za_want;
		lck_mtx_unlock(&zaoc_mtx);
		if (stop) {
			streams_stop();
			continue;
		}
		IOSleep(10);
	}
}

static void
used(void)                                              /* (the lock held) */
{
	za_last_use = mach_absolute_time();
	if (!za_want) {
		za_want = true;
		thread_wakeup((event_t)&za_want);
	}
}

/*
 * The motor's waveform, for zuma_haptic.c. haptic_ask: wanted or no longer (wanted: the streams are started, or kept);
 * haptic_state: 0 not on, 1 on (the bus runs, the samples are taken), -1 there is none; haptic_write: 48 kHz, one channel.
 */
void zaoc_haptic_ask(bool want);
int zaoc_haptic_state(void);
void zaoc_haptic_write(const int16_t *samples, uint32_t n);
void
zaoc_haptic_ask(bool want)
{
	if (za_state < 2 || za_state >= 0xE0 || a_hap == NULL || za_hap_failed) {
		return;
	}
	lck_mtx_lock(&zaoc_mtx);
	za_hap_want = want;
	if (want) {
		used();
	}
	lck_mtx_unlock(&zaoc_mtx);
}

int
zaoc_haptic_state(void)
{
	return za_state < 2 || za_state >= 0xE0 || a_hap == NULL || za_hap_failed ? -1 : za_hap_on ? 1 : 0;
}

void
zaoc_haptic_write(const int16_t *samples, uint32_t n)
{
	lck_mtx_lock(&zaoc_mtx);
	for (uint32_t i = 0; i < n && za_hap_on; i++) {
		const int16_t both[2] = { samples[i], samples[i] };

		if (AF_SZ - (hap_w - hap_r) < sizeof(both)) {
			break;
		}
		af_put(hap_fifo, &hap_w, hap_r, (const uint8_t *)both, sizeof(both));
	}
	lck_mtx_unlock(&zaoc_mtx);
}

int
zaoc_state(void)
{
	return (int)za_state;
}

/* samples (48 kHz S16 stereo) into the playback FIFO: the bytes taken (whole frames: what fits) */
uint32_t
zaoc_write(const void *data, uint32_t bytes)
{
	uint32_t n;

	if (za_state < 2 || za_state >= 0xE0) {
		return 0;
	}
	bytes &= ~3u;
	lck_mtx_lock(&zaoc_mtx);
	used();
	n = MIN(bytes, (AF_SZ - (pb_w - pb_r)) & ~3u);
	af_put(pb_fifo, &pb_w, pb_r, data, n);
	lck_mtx_unlock(&zaoc_mtx);
	return n;
}

/* the oldest captured samples (48 kHz S16 stereo) out of the capture FIFO; a read keeps the streams running */
uint32_t
zaoc_read(void *data, uint32_t bytes)
{
	uint32_t n;

	if (za_state < 2 || za_state >= 0xE0) {
		return 0;
	}
	lck_mtx_lock(&zaoc_mtx);
	used();
	n = af_get(cap_fifo, cap_w, &cap_r, data, bytes & ~3u) & ~3u;
	lck_mtx_unlock(&zaoc_mtx);
	return n;
}

/* as the monitor's HVC 0xC6000020 said it: r[1] state (1 up, 2 streams running), r[2] playback bytes queued, r[3] bytes
 * played, r[4] silence, r[5] FIFO size, r[6] capture bytes queued, r[7] capture bytes dropped */
void
zaoc_info(uint64_t r[8])
{
	r[0] = 0;
	r[1] = za_state >= 0xE0 ? za_state : (za_state >= 2 ? za_state - 1 : 0);
	r[2] = pb_w - pb_r; r[3] = za_n_pb; r[4] = za_n_sil; r[5] = AF_SZ; r[6] = cap_w - cap_r; r[7] = za_n_cap_drop;
}

static int
zaoc_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[420];
	int n = snprintf(buf, sizeof(buf), "state %#x (2 ready, 3 streams running); boot %u ms; streams started %u, stopped %u "
	    "times; played %llu bytes (%llu silence), captured %llu (%llu dropped); queued %u/%u; errors: SPI %u, AoC "
	    "commands %u, reads unlike Linux's %u; the motor's waveform %s, %llu bytes (%llu silence)\n", za_state, za_ms_boot, za_starts, za_stops, za_n_pb, za_n_sil, za_n_cap,
	    za_n_cap_drop, pb_w - pb_r, cap_w - cap_r, za_err, za_cmd_err, za_rd_diff,
	    a_hap == NULL ? "not there" : za_hap_failed ? "refused" : za_hap_on ? "on" : "off", za_n_hap, za_n_hap_sil);
	return SYSCTL_OUT(req, buf, MIN((size_t)n, sizeof(buf)));
}
static int
zaoc_redo_sysctl SYSCTL_HANDLER_ARGS                   /* written: the amplifiers from their reset at the next start */
{
#pragma unused(oidp, arg1, arg2)
	int v = (int)za_redone, error = sysctl_handle_int(oidp, &v, 0, req);

	if (error == 0 && req->newptr != USER_ADDR_NULL) {
		amp_redo = true;
	}
	return error;
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, aoc_redo, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, zaoc_redo_sysctl, "I",
    "how often the amplifiers were set up again; written: at the next start");
SYSCTL_PROC(_kern_hakios, OID_AUTO, aoc, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, zaoc_sysctl, "A",
    "the AoC's audio (zuma_aoc.c)");

void
hakios_zuma_aoc_init(void)
{
	uint32_t on = 1;
	thread_t th;

	(void)PE_parse_boot_argn("zaoc", &on, sizeof(on));
	(void)PE_parse_boot_argn("zaoc_delay", &za_delay_s, sizeof(za_delay_s));
	if (!on) {
		return;
	}
	carve = ml_io_map_wcomb(AOC_CARVE, AOC_CARVE_SZ);
	abuf = ml_io_map_wcomb(AUD_BUF, 0x4000);
	gsa = ml_io_map(GSA_MB, 0x1000);
	aocreq = ml_io_map(AOC_REQ, 0x1000);
	chipid = ml_io_map(CHIPID, 0x1000);
	spi = ml_io_map(AUD_SPI, 0x1000);
	cmu = ml_io_map(CMU_HSI0, 0x4000);
	usisw = ml_io_map(USI_SW, 0x1000);
	cs1 = ml_io_map(CS1_PAGE, 0x1000);
	for (int i = 0; i < 3; i++) {
		mbox[i] = ml_io_map(mbox_pa[i], 0x1000);
	}
	for (int i = 0; i < 2; i++) {
		rstv[i] = ml_io_map(rst_pa[i], 0x1000);
	}
	if (!carve || !abuf || !gsa || !aocreq || !chipid || !spi || !cmu || !usisw || !cs1 || !mbox[0] || !mbox[1] ||
	    !mbox[2] || !rstv[0] || !rstv[1]) {
		printf("zaoc: registers not mapped: no sound\n");
		return;
	}
	fw_plain = hakios_image_file("fw", "aoc.bin", &fw_plain_len, NULL);
	fw_z = hakios_image_file("fw", "aoc.bin.z", &fw_z_len, NULL);
	fw_amp = hakios_image_file("fw", "ampfw.bin", &fw_amp_len, NULL);
	printf("zaoc: /fw: aoc.bin %llu, aoc.bin.z %llu, ampfw.bin %llu bytes; the AoC starts in %u s\n", fw_plain ? fw_plain_len : 0,
	    fw_z ? fw_z_len : 0, fw_amp ? fw_amp_len : 0, za_delay_s);
	za_state = 1;
	if (kernel_thread_start(zaoc_thread, NULL, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "zaoc");
		thread_deallocate(th);
	}
}

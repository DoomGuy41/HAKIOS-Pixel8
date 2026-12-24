/*
 * zuma_usf.c: the Pixel 8's sensors (2026-12-22). They hang off the AoC, whose firmware runs Google's sensor framework (USF):
 * ICM45631 (accelerometer, gyroscope), MMC5633 (compass), TMD3719 (light, proximity), ICP20100 (pressure). The AoC is started by
 * zuma_aoc.c; this file speaks to its services "com.google.usf" (channel 0) and "com.google.usf.non_wake_up" (1).
 *
 * Each service carries many channels (Linux's aoc_channel_dev.c): a message's first word is its channel's number (from the hub, the top
 * bit too: one that need not wake us); channel 0 takes commands { 0, command (0 open, 1 close), channel }. What comes on a channel that
 * was not opened, the hub only complains about in its log ("USF: Message on unopened channel").
 *
 * The messages are FlatBuffers in FlatBuffers: UsfMsg { type: 1 request, 2 answer, 3 a part of a long one, 4 batch, 5 event, 9 samples;
 * payload }, a request's payload UsfMsgReq { request (3 server by id, 8 start sampling, 21-24 registry), number, server, payload }.
 * The hub needs its registry (which chip on which bus, how it is turned) and this phone's factory calibration before it starts
 * a chip. /fw/usf.bin has the messages Android sends, with the registry's scripts out of Google's vendor partition
 * (tools/usfgen.py); where they say so (kind 5) this driver adds the calibration, read from the phone's own persist partition,
 * /sensors/registry (each .reg a script too). Without it the sensors work uncalibrated. Then START for each sensor: a recorded request with the server, type and period put in.
 * What the messages are was worked out for WinOnP8 (win/sensor/p8sensor.c, the user's); a sample batch is
 *   u32 1, u16 type, ..., u16 at 14: count (10 bits) | dimensions << 10; then for each sample 8 bytes of time and dimensions floats.
 * Units: m/s2 on Android's axes (x right, y up, z out of the screen, +9.81 on the side that is up), which are Darwin's with the
 * other sign; rad/s, the same on both; lux.
 *
 * Boot-arg zusf=1: on. kern.hakios.usf: what came; write "SERVER TYPE MS [1: on change]" to start another sensor,
 * "t X Y Z" to feign another way up (milli-g; "t": no longer), "l" a lift, "p" the hub's lift event, looked at as a real one,
 * "n" and "f" near and far.
 */
#include <kern/thread.h>
#include <kern/kalloc.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <sys/board/motion.h>
#include "persist_core.h"

extern void IOSleep(unsigned int milliseconds);
extern int hakios_zufs_read_block(const char *name, uint64_t block, uint8_t *dst, uint64_t *blocks);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void hakios_als_report(uint32_t millilux, const char *source);
extern void hakios_zuma_aod_light(uint32_t mlx);         /* zuma_display.c: the always-on display's light */
extern void hakios_zuma_aod_cover(bool covered);
extern bool hakios_aod_lit;                             /* the always-on display is on */
extern volatile int32_t hakios_imu_asked[2];
extern bool hakios_display_te2(void);
extern void hakios_display_state(uint32_t *dbv, uint32_t *hz);
extern void *zaoc_service(const char *name);
extern bool zaoc_service_write(void *service, const void *message, size_t bytes);
extern void *zaoc_service_at(uint32_t i, char name[33]);
extern void zaoc_service_counts(void *service, uint32_t r[7]);
extern int zaoc_service_read(void *service, void *message, size_t room);
extern void hakios_imu_feed(const int32_t mg[3], const int32_t rate[3]);
extern void HakiosSensorPresent(const char *name);

enum { USF_ACCEL = 1, USF_MAG = 2, USF_GYRO = 4, USF_LIGHT = 5, USF_PRESSURE = 6, USF_PROXIMITY = 8, USF_NORTH = 11, USF_ROTATION = 15, USF_PICKUP = 45, USF_STEPS = 57,
    USF_TYPES = 64 };
#define SERVER_LIGHT    23
#define SERVER_PROXIMITY 25
#define SERVER_MAG      28
#define SERVER_PRESSURE 29
#define SERVER_ACCEL    31
#define SERVER_GYRO     32
#define SERVER_LIFT     45
#define SERVER_ROTATION 47
#define SERVER_NORTH    54
#define SERVER_STEPS    57
#define MESSAGE_MAX     2048
#define CHANNEL(c)      ((c) + 2)       /* ours on each of the two services */

static LCK_GRP_DECLARE(usf_grp, "usf");
static LCK_MTX_DECLARE(usf_mtx, &usf_grp);
static void *usf_ch[2];
static const uint8_t *usf_file;
static uint64_t usf_file_len;
static uint8_t usf_rx[MESSAGE_MAX];
static uint32_t usf_state;              /* 1 waits for the AoC, 2 set up, 3 running, 0xE.: failed */
static uint32_t usf_sent, usf_got, usf_answers, usf_refused, usf_number = 200;
static struct {
	uint32_t count, dims;
	uint32_t raw[5];
} usf_last[USF_TYPES];

static inline uint32_t u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline uint16_t u16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }

/* a float's bits times SCALE, as a whole number (no floating point in the kernel) */
static int32_t
scaled(uint32_t bits, int32_t scale)
{
	const int e = (int)((bits >> 23) & 0xff) - 127;
	const bool negative = (bits >> 31) != (scale < 0);
	uint64_t v;

	if (e == 128 || e == -127) {
		return 0;
	}
	v = (uint64_t)((bits & 0x7fffff) | 0x800000) * (uint64_t)(scale < 0 ? -(int64_t)scale : scale);
	v = e <= 23 ? (23 - e < 63 ? v >> (23 - e) : 0) : (e - 23 > 20 ? 2000000000 : v << (e - 23));
	v = MIN(v, 2000000000);
	return negative ? -(int32_t)v : (int32_t)v;
}

/* a FlatBuffers table's field (its slot 4, 6, 8...): where it is, 0: not there */
static uint32_t
field(const uint8_t *b, uint32_t len, uint32_t table, uint32_t slot)
{
	uint32_t vt, at;
	int32_t back;

	if (len < 8 || table > len - 4) {
		return 0;
	}
	back = (int32_t)u32(b + table);
	if (back <= 0 || (uint32_t)back > table || (vt = table - (uint32_t)back) > len - 4 || slot + 2 > u16(b + vt) ||
	    vt + slot + 2 > len) {
		return 0;
	}
	at = u16(b + vt + slot);
	return at == 0 || table + at > len - 4 ? 0 : table + at;
}

/* the bytes a field points to */
static const uint8_t *
bytes(const uint8_t *b, uint32_t len, uint32_t at, uint32_t *n)
{
	uint32_t v;

	if (at == 0 || u32(b + at) > len || (v = at + u32(b + at)) > len - 4 || u32(b + v) > len - 4 - v) {
		return NULL;
	}
	*n = u32(b + v);
	return b + v + 4;
}

static uint64_t lift_asked;             /* the hub's lift event is being looked at since then (mach time; 0: none) */
static int32_t usf_rate[3];
static int32_t usf_as_if[3];            /* a test's gravity instead of the chip's, milli-g, until the screen goes dark (all 0: none) */
static bool usf_rated;                  /* the gyroscope runs */

static void
samples(const uint8_t *p, uint32_t len)
{
	const uint32_t type = u16(p + 4), count = u16(p + 14) & 0x3ff, dims = u16(p + 14) >> 10, stride = 8 + 4 * dims;
	const uint8_t *last;

	if (count == 0 || dims == 0 || 16 + (uint64_t)count * stride > len || type >= USF_TYPES) {
		return;
	}
	last = p + 16 + (count - 1) * stride + 8;
	usf_last[type].count += count;
	usf_last[type].dims = dims;
	for (uint32_t i = 0; i < dims && i < 5; i++) {
		usf_last[type].raw[i] = u32(last + 4 * i);
	}
	if (type == USF_GYRO && dims >= 3) {
		for (int i = 0; i < 3; i++) {
			usf_rate[i] = scaled(u32(last + 4 * i), 1000);
		}
		usf_rated = true;
	} else if (type == USF_ACCEL && dims >= 3) {
		int32_t mg[3];

		for (int i = 0; i < 3; i++) {
			mg[i] = scaled(u32(last + 4 * i), -10197) / 100;        /* 1000 / 9.80665 */
		}
		if (usf_as_if[0] | usf_as_if[1] | usf_as_if[2]) {
			memcpy(mg, usf_as_if, sizeof(mg));
		}
		hakios_imu_feed(mg, usf_rated ? usf_rate : NULL);
	} else if (type == USF_LIGHT) {
		hakios_als_report((uint32_t)MAX(scaled(u32(last), 1000), 0), "tmd3719");
		hakios_zuma_aod_light((uint32_t)MAX(scaled(u32(last), 1000), 0));
	} else if (type == USF_MAG && dims >= 3) {
		const uint32_t v[3] = { u32(last), u32(last + 4), u32(last + 8) };

		hakios_motion_put(HAKIOS_MOTION_MAG, v, 3);
	} else if (type == USF_PROXIMITY) {
		const uint32_t v[3] = { scaled(u32(last), 1000) < 4000, (uint32_t)scaled(u32(last), 1000), 0 };        /* (cm; 5: far) */

		hakios_motion_put(HAKIOS_MOTION_PROXIMITY, v, 3);
	} else if ((type == USF_ROTATION || type == USF_NORTH) && dims >= 4) {
		const uint32_t sign = u32(last + 12) & 0x80000000;      /* (w >= 0, and so not sent) */
		const uint32_t v[3] = { u32(last) ^ sign, u32(last + 4) ^ sign, u32(last + 8) ^ sign };

		hakios_motion_put(type == USF_NORTH ? HAKIOS_MOTION_NORTH : HAKIOS_MOTION_ROTATION, v, dims >= 5 ? (int32_t)u32(last + 16) : 0);
	} else if (type == USF_PRESSURE) {
		const uint32_t v[3] = { u32(last), 0, 0 };

		hakios_motion_put(HAKIOS_MOTION_PRESSURE, v, 3);
	} else if (type == USF_PICKUP) {
		if (lift_asked == 0) {
			lift_asked = mach_absolute_time();      /* (passed on by lift_look(), or not) */
		}
	} else if (type == USF_STEPS) {
		const uint32_t v[3] = { u32(last), 0, 0 };

		hakios_motion_put(HAKIOS_MOTION_STEPS, v, 3);
	}
}

/* one message, its channel's number in front */
static bool
usf_write(unsigned c, const uint8_t *m, uint32_t len)
{
	static uint8_t b[MESSAGE_MAX];
	const uint32_t channel = CHANNEL(c);

	if (len > sizeof(b) - 4) {
		return false;
	}
	memcpy(b, &channel, 4);
	memcpy(b + 4, m, len);
	return zaoc_service_write(usf_ch[c], b, len + 4);
}

static uint32_t usf_log;                /* boot-arg zusf_log=1: the AoC's own log and the hub's answers in ours */
static uint32_t usf_id;                 /* the last answer's first number: a start's sampling id */

static void
hex(const char *what, uint32_t a, const uint8_t *p, uint32_t n)
{
	for (uint32_t i = 0; i < n; i += 64) {
		char h[132];
		int k = 0;

		for (uint32_t j = i; j < n && j < i + 64; j++) {
			k += scnprintf(h + k, sizeof(h) - (size_t)k, "%02x", p[j]);
		}
		printf("%s %u %u: %s\n", what, a, i, h);
	}
}

/* one message; true: an answer, *WHY its error (0: none) */
static bool
message(const uint8_t *b, uint32_t len, uint32_t *why, int depth)
{
	const uint32_t root = len >= 12 ? u32(b) : 0, at = root ? field(b, len, root, 4) : 0;
	const uint8_t *p;
	uint32_t type, n = 0, r;
	bool answered = false;

	if (at == 0) {
		return false;
	}
	type = u32(b + at);
	p = bytes(b, len, field(b, len, root, 6), &n);
	if (type == 2) {
		r = p != NULL && n >= 8 ? field(p, n, u32(p), 8) : 0;
		*why = r != 0 ? u32(p + r) : 0;
		usf_id = 0;
		if (p != NULL && n >= 8) {
			uint32_t m = 0, f;
			const uint8_t *q = bytes(p, n, field(p, n, u32(p), 10), &m);

			if (q != NULL && m >= 8 && (f = field(q, m, u32(q), 4)) != 0) {
				usf_id = u32(q + f);
			}
			if (usf_log > 1) {
				hex("usfans", usf_sent, p, n);
			}
		}
		return true;
	}
	if (p == NULL || n < 8) {
		return false;
	}
	if (type == 5 || type == 9) {
		if (n >= 16 && u32(p) == 1) {
			samples(p, n);
			return false;
		}
		for (uint32_t slot = 6; slot <= 10; slot += 2) {
			uint32_t m = 0;
			const uint8_t *q = bytes(p, n, field(p, n, u32(p), slot), &m);

			if (q != NULL && m >= 16 && u32(q) == 1) {
				samples(q, m);
				return false;
			}
		}
	} else if (type == 4 && depth == 0) {
		/* a batch: a vector of messages */
		const uint32_t list = field(p, n, u32(p), 4);
		uint32_t v, count;

		if (list == 0 || u32(p + list) > n || (v = list + u32(p + list)) > n - 4) {
			return false;
		}
		count = u32(p + v);
		for (uint32_t i = 0; i < count && i < 64 && v + 8 + 4 * i <= n; i++) {
			uint32_t e = v + 4 + 4 * i, m = 0, item = u32(p + e) < n ? e + u32(p + e) : n;

			/* (each item a table with the message's bytes, or the bytes themselves) */
			if (item <= n - 4 && (m = u32(p + item)) >= 12 && m <= n - 4 - item) {
				answered |= message(p + item + 4, m, why, 1);
			}
		}
	}
	return answered;
}

/* everything both services have for us; true once an answer was among it */
static bool
drain(uint32_t *why)
{
	bool answered = false;
	int n;

	for (int c = 0; c < 2; c++) {
		for (int k = 0; k < 64 && usf_ch[c] != NULL && (n = zaoc_service_read(usf_ch[c], usf_rx, sizeof(usf_rx))) > 0; k++) {
			usf_got++;
			if (usf_log > 1 && c == 1 && usf_got < 60) {
				hex("usfraw", usf_got, usf_rx, (uint32_t)n);
			}
			/* (what was started on channel 2 sends its samples through the second service, still as channel 2) */
			if (n > 4 && (u32(usf_rx) & 0x7fffffff) - CHANNEL(0) < 2 &&
			    message(usf_rx + 4, (uint32_t)n - 4, why, 0)) {
				answered = true;
				usf_answers++;
			}
		}
	}
	return answered;
}

/* sent, and with WAIT_MS its answer's error waited for (-1: none came) */
static int
ask(unsigned ch, const uint8_t *m, uint32_t len, uint32_t wait_ms)
{
	uint32_t why = 0;

	for (int t = 0; !usf_write(ch & 1, m, len); t++) {
		if (t >= 250) {
			return -2;
		}
		IOSleep(2);
	}
	usf_sent++;
	for (uint32_t t = 0; t < wait_ms; t += 2) {
		if (drain(&why)) {
			usf_refused += why != 0;
			return (int)why;
		}
		IOSleep(2);
	}
	return wait_ms ? -1 : 0;
}

static const uint8_t *
record(uint32_t *at, uint32_t *len, uint32_t *ch, uint32_t *kind)
{
	const uint8_t *r = usf_file + *at;

	if (*at + 4 > usf_file_len || *at + 4 + u16(r) > usf_file_len) {
		return NULL;
	}
	*len = u16(r);
	*ch = r[2];
	*kind = r[3];
	*at += 4 + *len;
	return r + 4;
}

/* ---- the phone's own calibration ---- */

static uint32_t cal_number;             /* the messages' numbers go on from the registry's */
static uint32_t cal_refused;

static void
put32(uint8_t **p, const uint32_t *w, uint32_t n)
{
	memcpy(*p, w, 4 * n);
	*p += 4 * n;
}

/* one script to the hub's registry, whole or in parts of CAL_PART as Android sends it */
#define CAL_PART        940u
static void
cal_send(const char *name, const uint8_t *text, uint32_t bytes)
{
	static uint8_t whole[PC_FILE_MAX + 128], part[CAL_PART + 80];
	const uint32_t data = (bytes + 1 + 3) & ~3u, reg = 28 + data, load = 40 + reg, all = 28 + load;
	const uint32_t head[] = { 12, 0x000c0008, 0x00080004, 8, 1, 4, load,
		16, 0x0014000c, 0x000c0008, 0x00100004, 12, 5, 0x18, cal_number++, 4, reg,
		12, 0x000c0008, 0x00040008, 8, 0x00036100, 4, bytes + 1 };
	uint8_t *p = whole;
	int e = 0;

	bzero(whole, sizeof(whole));
	put32(&p, head, sizeof(head) / 4);
	memcpy(p, text, bytes);
	if (all <= CAL_PART) {
		e = ask(0, whole, all + 4, 1200);       /* (Android's have four bytes more too) */
	}
	for (uint32_t at = 0; all > CAL_PART && at < all; at += CAL_PART) {
		const uint32_t n = MIN(all - at, CAL_PART), more = at == 0 ? 36 : 40;
		const uint32_t outer[] = { 12, 0x000c0008, 0x00080004, 8, 3, 4, more + n };
		const uint32_t first[] = { 16, 0x0010000c, 0x00040008, 0x000c0000, 12, all, 1, 4, n };
		const uint32_t next[] = { 16, 0x0014000c, 0x0008000c, 0x00100004, 12, at, all, 1, 4, n };

		bzero(part, sizeof(part));
		p = part;
		put32(&p, outer, 7);
		put32(&p, at == 0 ? first : next, more / 4);
		memcpy(p, whole + at, n);
		e = ask(0, part, 28 + more + n + 4, at + n == all ? 1200 : 0);
	}
	if (e != 0) {
		cal_refused++;
		printf("usf: %s: %d\n", name, e);
	}
}

static int
cal_read(uint64_t block, uint8_t *to)
{
	return hakios_zufs_read_block("persist", block, to, NULL);
}

static void
calibration(void)
{
	static struct pc state;                 /* (32 KB: too much for the stack) */
	struct pc *c = &state;
	uint64_t blocks = 0;
	int e = hakios_zufs_read_block("persist", 0, c->work, &blocks);

	if (e == 0) {
		c->read = cal_read;
		c->file = cal_send;
		c->blocks = (uint32_t)MIN(blocks, UINT32_MAX);
		e = persist_files(c, "/sensors/registry");
	}
	printf("usf: the phone's calibration: %d, %u files, %u not taken%s\n", e, c->files, cal_refused,
	    e == 0 && c->files != 0 ? "" : " (sensors uncalibrated)");
}

/* START: the recorded request with its server (0x30), number (0x38), type (0x6c) and period in ns (0x7c) */
static int
start(uint32_t server, uint32_t type, uint32_t period_ms, bool on_change)
{
	uint32_t at = 4, len, ch, kind;
	const uint8_t *r;
	uint8_t m[160];

	while ((r = record(&at, &len, &ch, &kind)) != NULL) {
		if (kind == (on_change ? 4u : 3u) && len == 144) {
			const uint32_t number = ++usf_number;
			const uint64_t ns = (uint64_t)period_ms * NSEC_PER_MSEC;

			memcpy(m, r, len);
			memcpy(m + 0x30, &server, 4);
			memcpy(m + 0x38, &number, 4);
			m[0x6c] = (uint8_t)type;
			memcpy(m + 0x7c, &ns, 8);
			return ask(0, m, len, 400);     /* (on channel 1 it starts too, but is not answered: no id to stop it by) */
		}
	}
	return -3;
}

/* the AoC's own log, as text where it is text */
static void
aoc_log(const char *when)
{
	static uint8_t m[MESSAGE_MAX];
	static uint32_t lines;
	void *s = usf_log ? zaoc_service("logging") : NULL;
	int n;

	while (s != NULL && lines < 1500 && (n = zaoc_service_read(s, m, sizeof(m) - 1)) > 0) {
		char t[260];
		int k = 0;

		for (int i = 0; i < n && k < 250; i++) {
			if (m[i] >= 32 && m[i] < 127) {
				t[k++] = (char)m[i];
			} else if (k == 0 || t[k - 1] != '~') {
				t[k++] = '~';
			}
		}
		t[k] = 0;
		if (n <= 4 || strnstr(t, "CHRE", sizeof(t)) != NULL || strnstr(t, "udio", sizeof(t)) != NULL || strnstr(t, "ontroller", sizeof(t)) != NULL) {
			continue;
		}
		lines++;
		printf("aoclog %s %d: %s\n", when, n, t);
	}
}

static void
aoc_services(void)
{
	char name[33];
	void *s;
	uint32_t r[7];

	for (uint32_t i = 0; usf_log > 2 && (s = zaoc_service_at(i, name)) != NULL; i++) {
		zaoc_service_counts(s, r);
		printf("aoc service %u %s: down %u/%u up %u/%u irq %u flags %x\n", i, name, r[0], r[1], r[2], r[3], r[4], r[5]);
	}
}

/* request TYPE to SERVER with PAYLOAD (n bytes, whole words) on channel CH: UsfMsg { 1, [UsfMsgReq { type, number, server, [payload] }] } */
static int
request(unsigned ch, uint32_t type, uint32_t server, const void *payload, uint32_t n)
{
	uint32_t m[19 + 32] = {
		0x10, 0x000c000c, 0x00080004, 0, 0x0c, 1, 4, 44 + n,            /* 0x20: the request */
		0x14, 0x00140010, 0x00080004, 0x0010000c, 0, 0x10, type, ++usf_number, server, 4, n,
	};

	if (n > 128 || n % 4 != 0) {
		return -3;
	}
	memcpy(m + 19, payload, n);
	return ask(ch, (const uint8_t *)m, 76 + n, 400);
}

/* STOP (request 9: { sampling id }) to the server that started it */
static int
stop(uint32_t server, uint32_t id)
{
	const uint32_t p[5] = { 0x0c, 0x00080006, 0x00000004, 0x08, id };

	return request(0, 9, server, p, sizeof(p));
}

/* what the hub's light and proximity sensors must know of the screen over them (UsfDispInfo, the recorded one with ours put in) */
static int
display(uint32_t dbv, uint32_t hz)
{
	uint32_t at = 4, len, ch, kind;
	const uint8_t *r;
	uint8_t m[184];
	uint64_t ns;

	while ((r = record(&at, &len, &ch, &kind)) != NULL) {
		if (kind == 6 && len == sizeof(m)) {
			memcpy(m, r, len);
			absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
			memcpy(m + 0x6c, &ns, 8);
			memcpy(m + 0xa8, &hz, 4);
			memcpy(m + 0xac, &dbv, 4);
			return ask(ch, m, len, 400);
		}
	}
	return -3;
}

static struct {
	uint32_t server, type, id, ms;          /* MS: running, that often; 0: stopped */
	bool on_change;
} usf_run[] = {
	{ SERVER_ACCEL, USF_ACCEL, 0, 0, false },
	{ SERVER_GYRO, USF_GYRO, 0, 0, false },
	{ SERVER_LIGHT, USF_LIGHT, 0, 0, true },
	{ SERVER_MAG, USF_MAG, 0, 0, false },
	{ SERVER_PROXIMITY, USF_PROXIMITY, 0, 0, true },
	{ SERVER_LIFT, USF_PICKUP, 0, 0, true },
	{ SERVER_ROTATION, USF_ROTATION, 0, 0, false },
	{ SERVER_NORTH, USF_NORTH, 0, 0, false },
	{ SERVER_PRESSURE, USF_PRESSURE, 0, 0, false },
	{ SERVER_STEPS, USF_STEPS, 0, 0, true },
};

/* sensor I every MS (0: stopped) */
static void
usf_set(unsigned i, uint32_t ms)
{
	static uint32_t said;
	int e = 0;

	if (usf_run[i].ms == ms) {
		return;
	}
	if (usf_run[i].ms != 0) {
		e = stop(usf_run[i].server, usf_run[i].id);
		if (usf_run[i].type == USF_GYRO) {
			usf_rated = false;
		}
	}
	if (ms != 0) {
		e = start(usf_run[i].server, usf_run[i].type, ms, usf_run[i].on_change);
		usf_run[i].id = usf_id;
	}
	if (e != 0 || said < 40) {
		said++;
		printf("usf: sensor %u every %u ms (was %u): %d, id %#x\n", usf_run[i].type, ms, usf_run[i].ms, e, usf_run[i].id);
	}
	usf_run[i].ms = ms;
}

/*
 * Lift to wake. The hub's gesture fires at any handling of the phone (a knock on the table, a step with it in the hand), an iPhone's
 * only once the phone is held to be looked at. So the hub's event only starts a look, with the accelerometer (50 a second) and the
 * proximity sensor for LIFT_LOOK_MS at most: the lift counts when the phone comes to rest, LIFT_STILL samples long, the way one holds it
 * to read -- upright or on a side, the screen tilted up by LIFT_TILT or more, not leaning over the face -- with nothing before the
 * screen, and got there by turning: LIFT_SWING_SEEN during the look, or LIFT_SWING_KNOWN from how it lay when that was last known
 * (at most LIFT_KNOWN_MS ago). If that is not known, the pose alone decides. In the first LIFT_DARK_MS of darkness no event is asked for.
 */
#define LIFT_LOOK_MS            1000
#define LIFT_DARK_MS            1500
#define LIFT_KNOWN_MS           60000
#define LIFT_STILL              5
#define LIFT_STILL_WITHIN       998     /* cosine, thousandths: 3.6 degrees */
#define LIFT_TILT               420     /* gravity along the screen, milli-g: 25 degrees */
#define LIFT_SWING_SEEN         966     /* cosines, thousandths: 15 degrees */
#define LIFT_SWING_KNOWN        940     /* 20 degrees */

static struct {
	uint32_t seen, seen_near;       /* usf_last's counts taken */
	uint32_t still;
	int32_t first[3], last[3], rest[3];     /* gravity, milli-g: the look's first sample, its latest, how the phone lay */
	int32_t from[3];                /* the first of the STILL samples */
	bool begun, turned;
	uint64_t rest_at;               /* when it lay so (0: not known) */
	uint32_t taken, refused;
} lift;

static uint32_t
lift_ms(uint64_t since)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time() - since, &ns);
	return (uint32_t)MIN(ns / NSEC_PER_MSEC, UINT32_MAX);
}

/* whether A and B, both about 1000 long, are further apart than the angle with that cosine (thousandths) */
static bool
lift_apart(const int32_t a[3], const int32_t b[3], int32_t cosine)
{
	const int64_t dot = (int64_t)a[0] * b[0] + (int64_t)a[1] * b[1] + (int64_t)a[2] * b[2];
	const uint64_t aa = (uint64_t)((int64_t)a[0] * a[0] + (int64_t)a[1] * a[1] + (int64_t)a[2] * a[2]);
	const uint64_t bb = (uint64_t)((int64_t)b[0] * b[0] + (int64_t)b[1] * b[1] + (int64_t)b[2] * b[2]);

	/* dot < cosine |a| |b|, squared (cosine > 0): 2^23 * 2^23 / 10^6 * 10^6 stays within 64 bits */
	return dot <= 0 || (uint64_t)(dot * dot) < aa * bb / 1000000 * (uint64_t)(cosine * cosine);
}

/* Android's axes: x right, y up, z out of the screen; what points up is positive */
static bool
lift_pose(const int32_t g[3])
{
	const int64_t along = (int64_t)g[0] * g[0] + (int64_t)g[1] * g[1], all = along + (int64_t)g[2] * g[2];

	return all > 850 * 850 && all < 1150 * 1150 && along >= LIFT_TILT * LIFT_TILT && g[2] > -350 &&
	       g[1] > -350;
}

static void
lift_end(const char *why, bool taken)
{
	static uint32_t said;

	if (taken) {
		const uint32_t v[3] = { 0x3f800000, 0, 0 };

		lift.taken++;
		hakios_motion_put(HAKIOS_MOTION_PICKUP, v, 3);
	} else {
		lift.refused++;
	}
	if (said < 200) {
		said++;
		printf("usf: lift: %s after %u ms (%d %d %d milli-g, was %d %d %d)\n", why, lift_ms(lift_asked), lift.last[0], lift.last[1],
		    lift.last[2], lift.rest_at != 0 ? lift.rest[0] : 0, lift.rest_at != 0 ? lift.rest[1] : 0,
		    lift.rest_at != 0 ? lift.rest[2] : 0);
	}
	if (lift.begun) {
		memcpy(lift.rest, lift.last, sizeof(lift.rest));
		lift.rest_at = mach_absolute_time();
	}
	lift.begun = lift.turned = false;
	lift.still = 0;
	lift_asked = 0;
}

/* the latest sample since the last look, in the dark while lift_asked */
static void
lift_look(void)
{
	const bool known = lift.rest_at != 0 && lift_ms(lift.rest_at) < LIFT_KNOWN_MS;

	if (usf_last[USF_ACCEL].count != lift.seen) {
		lift.seen = usf_last[USF_ACCEL].count;
		for (int i = 0; i < 3; i++) {
			lift.last[i] = scaled(usf_last[USF_ACCEL].raw[i], 10197) / 100;
		}
		if (!lift.begun) {
			lift.begun = true;
			memcpy(lift.first, lift.last, sizeof(lift.first));
		}
		lift.turned |= lift_apart(lift.first, lift.last, LIFT_SWING_SEEN);
		if (!lift_pose(lift.last)) {
			lift.still = 0;
		} else if (lift.still++ == 0 || lift_apart(lift.from, lift.last, LIFT_STILL_WITHIN) || lift.last[2] > lift.from[2] + 40) {
			memcpy(lift.from, lift.last, sizeof(lift.from));        /* (still moving, or being laid down) */
			lift.still = 1;
		}
		if (lift.still >= LIFT_STILL && (!known || lift.turned || lift_apart(lift.rest, lift.last, LIFT_SWING_KNOWN))) {
			const bool near = usf_last[USF_PROXIMITY].count != lift.seen_near &&
			    scaled(usf_last[USF_PROXIMITY].raw[0], 1000) < 4000;        /* (cm; 5: far) */

			lift_end(near ? "no, something before the screen" : "yes", !near);
			return;
		}
	}
	if (lift_ms(lift_asked) > LIFT_LOOK_MS) {
		lift_end(!lift.begun ? "no, the accelerometer is silent" : lift.still >= LIFT_STILL ? "no, held as before" :
		    "no, not held to be read", false);
	}
}

/*
 * What runs: while the screen is dark only the hub's own lift-to-wake gesture (and a call's proximity); lit, the light sensor, the accelerometer (10 a second for the orientation, or as
 * often as Darwin's motion stack asks, to 100) and, if asked for, the gyroscope. Returns how long to sleep, ms.
 */
static uint32_t
usf_switch(bool lit)
{
	static uint64_t dark_since;             /* 0: the screen is lit */
	const int32_t a = hakios_imu_asked[0], g = hakios_imu_asked[1];

	if (lit) {
		dark_since = lift_asked = 0;
		lift.begun = lift.turned = false;
		lift.still = 0;
	} else if (dark_since == 0) {
		dark_since = mach_absolute_time();
		lift.rest_at = usf_run[0].ms != 0 ? dark_since : 0;     /* (how it is held as the screen goes dark) */
		for (int i = 0; i < 3; i++) {
			lift.rest[i] = scaled(usf_last[USF_ACCEL].raw[i], 10197) / 100;
		}
	}
	const bool look = !lit && lift_asked != 0;

	if (look && usf_run[0].ms == 0) {
		lift.seen = usf_last[USF_ACCEL].count;
		lift.seen_near = usf_last[USF_PROXIMITY].count;
	}
	uint32_t accel = look ? 20 : !lit ? 0 : a <= 0 ? 100 : MIN(MAX((uint32_t)a / 1000, 10), 100);
	const uint32_t want = lit ? hakios_motion_wanted() : 0;
	const bool fused = (want & (1u << HAKIOS_MOTION_ROTATION | 1u << HAKIOS_MOTION_NORTH)) != 0;
	const uint32_t gyro = !lit || (g <= 0 && !fused) ? 0 : fused ? 10 : MIN(MAX((uint32_t)g / 1000, 10), 100);

	accel = gyro != 0 ? MIN(accel, gyro) : accel;   /* (one sample carries both) */
	if (!lit) {
		bzero(usf_as_if, sizeof(usf_as_if));
	}
	usf_set(0, accel);
	usf_set(1, gyro);
	usf_set(2, lit ? 200 : 0);
	usf_set(3, want & (1u << HAKIOS_MOTION_MAG | 1u << HAKIOS_MOTION_NORTH) ? 50 : 0);
	usf_set(6, want & 1u << HAKIOS_MOTION_ROTATION ? 10 : 0);
	usf_set(7, want & 1u << HAKIOS_MOTION_NORTH ? 10 : 0);
	usf_set(8, want & 1u << HAKIOS_MOTION_PRESSURE ? 200 : 0);
	/* (a call's: the screen is dark because the sensor said near, and lights when it says far) */
	usf_set(4, look || (lit && hakios_aod_lit) || (hakios_motion_wanted() & 1u << HAKIOS_MOTION_PROXIMITY) ? 100 : 0);
	usf_set(5, !lit && lift_ms(dark_since) >= LIFT_DARK_MS && (hakios_motion_wanted() & 1u << HAKIOS_MOTION_PICKUP) ? 100 : 0);
	usf_set(9, hakios_motion_wanted() & 1u << HAKIOS_MOTION_STEPS ? 1000 : 0);     /* (screen on or off: a walk is a walk) */
	return look ? 10 : !lit ? (usf_run[4].ms != 0 ? 50 : 250) : MIN(accel, 50);
}

/* The always-on display covered (a pocket, face down on a table): near for COVER_MS, dark; far, lit at once. Only by readings
 * that came since it went on. */
#define COVER_MS        2000
static void
usf_cover(bool aod)
{
	static uint64_t near_since;
	static uint32_t seen;
	static bool on, covered;

	if (!aod) {
		if (on) {
			hakios_zuma_aod_cover(false);
		}
		on = covered = false;
		near_since = 0;
		return;
	}
	if (!on) {
		on = true;
		seen = (uint32_t)usf_last[USF_PROXIMITY].count;
	}
	const bool near = (uint32_t)usf_last[USF_PROXIMITY].count != seen && scaled(usf_last[USF_PROXIMITY].raw[0], 1000) < 4000;

	if (!near) {
		near_since = 0;
	} else if (near_since == 0) {
		near_since = mach_absolute_time();
	}
	const bool now = near && lift_ms(near_since) >= COVER_MS;

	if (now != covered) {
		covered = now;
		hakios_zuma_aod_cover(now);
	}
}

static void
usf_thread(__unused void *arg, __unused wait_result_t w)
{
	uint32_t at = 4, len, ch, kind, failed = 0, why, sent = 0;
	const uint8_t *r;
	uint64_t t0, ns;
	bool ready = false;

	usf_state = 1;
	for (int i = 0; i < 1200 && (usf_ch[0] = zaoc_service("com.google.usf")) == NULL; i++) {
		IOSleep(100);
	}
	usf_ch[1] = zaoc_service("com.google.usf.non_wake_up");
	if (usf_ch[0] == NULL || usf_ch[1] == NULL) {
		printf("usf: the AoC has no sensor services: no sensors\n");
		usf_state = 0xE1;
		return;
	}
	lck_mtx_lock(&usf_mtx);
	(void)drain(&why);
	aoc_log("before");
	aoc_services();
	for (unsigned c = 0; c < 2; c++) {
		const uint32_t open[3] = { 0, 0, CHANNEL(c) };

		(void)zaoc_service_write(usf_ch[c], open, sizeof(open));
	}
	t0 = mach_absolute_time();
	while ((r = record(&at, &len, &ch, &kind)) != NULL) {
		if (kind == 2) {
			ready = ask(ch, r, len, 300) == 0;
		} else if (kind == 5 && !ready) {
			cal_number = len >= 4 ? u32(r) : 0;
			calibration();
		} else if (kind <= 1 && !ready) {
			const int e = ask(ch, r, len, kind == 1 ? 1200 : 0);

			sent++;
			aoc_log("setup");
			if (e != 0) {
				failed++;
				printf("usf: setup message %u: %d\n", sent, e);
			}
		}
	}
	usf_state = 2;
	const bool te2 = hakios_display_te2();
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	printf("usf: the sensor hub %s (%u messages, %u not taken) in %llu ms; the panel's TE2 %s\n",
	    ready ? "was set up already" : "set up", sent, failed, ns / NSEC_PER_MSEC, te2 ? "on" : "not set");
	usf_state = 3;
	HakiosSensorPresent("compass");
	aoc_services();
	lck_mtx_unlock(&usf_mtx);
	for (uint32_t dbv, hz, told_dbv = ~0u, told_hz = 0, nap, since = 0;; since += nap) {
		lck_mtx_lock(&usf_mtx);
		hakios_display_state(&dbv, &hz);
		if (((dbv == 0) != (told_dbv == 0) || since >= 200) && (dbv != told_dbv || hz != told_hz)) {
			since = 0;              /* (a brightness on its way: five times a second) */
			if (told_dbv == 0 && dbv != 0) {
				(void)hakios_display_te2();     /* (the panel slept) */
			}
			const int e = display(dbv, hz);

			if (told_dbv == ~0u || e != 0) {
				printf("usf: the display's state (DBV %u, %u Hz): %d\n", dbv, hz, e);
			}
			told_dbv = dbv;
			told_hz = hz;
		}
		nap = usf_switch(dbv != 0);
		(void)drain(&why);
		usf_cover(dbv != 0 && hakios_aod_lit);
		if (dbv == 0 && lift_asked != 0) {
			if (usf_run[0].ms != 0) {
				lift_look();
			} else {
				nap = 0;                /* (just come: the accelerometer at once) */
			}
		}
		aoc_log("run");
		lck_mtx_unlock(&usf_mtx);
		IOSleep(nap);
	}
}

static int
usf_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char b[900], in[100];
	int n;

	if (req->newptr != USER_ADDR_NULL) {
		int v[4] = { 0 }, error;

		bzero(in, sizeof(in));
		if (usf_state != 3) {
			return ENXIO;
		}
		if ((error = SYSCTL_IN(req, in, MIN(req->newlen, sizeof(in) - 1))) != 0) {
			return error;
		}
		if (in[0] == 't') {                     /* "t X Y Z": as if held that way */
			if (sscanf(in + 1, "%d %d %d", &usf_as_if[0], &usf_as_if[1], &usf_as_if[2]) != 3) {
				bzero(usf_as_if, sizeof(usf_as_if));
			}
			return 0;
		}
		if (in[0] == 'p') {
			lck_mtx_lock(&usf_mtx);
			lift_asked = lift_asked != 0 ? lift_asked : mach_absolute_time();
			lck_mtx_unlock(&usf_mtx);
			return 0;
		}
		if (in[0] == 'l' || in[0] == 'n' || in[0] == 'f') {     /* as if the phone was lifted; as if near, far */
			const uint32_t v[3] = { in[0] == 'n', 0, 0 };

			hakios_motion_put(in[0] == 'l' ? HAKIOS_MOTION_PICKUP : HAKIOS_MOTION_PROXIMITY, v, 3);
			return 0;
		}
		if (usf_log > 1 && in[0] == 'r') {      /* "r CHANNEL TYPE SERVER [WORD...]": any request, its words in hex */
			uint32_t w[8] = { 0 };
			const int k = sscanf(in + 1, "%d %d %d %x %x %x %x %x %x", &v[0], &v[1], &v[2], &w[0], &w[1], &w[2], &w[3], &w[4], &w[5]);

			lck_mtx_lock(&usf_mtx);
			n = k < 3 ? EINVAL : request((unsigned)v[0] & 1, (uint32_t)v[1], (uint32_t)v[2], w, 4 * (uint32_t)(k - 3));
			lck_mtx_unlock(&usf_mtx);
			printf("usf: request %d to %d: %d\n", v[1], v[2], n);
			return 0;
		}
		if (sscanf(in, "%d %d %d %d", &v[0], &v[1], &v[2], &v[3]) < 3) {
			return EINVAL;
		}
		lck_mtx_lock(&usf_mtx);
		n = start((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], v[3] != 0);
		lck_mtx_unlock(&usf_mtx);
		printf("usf: start server %d type %d every %d ms: %d\n", v[0], v[1], v[2], n);
		return n == 0 ? 0 : EIO;
	}
	n = scnprintf(b, sizeof(b), "state %x; %u sent, %u received, %u answers, %u refused; lifts: %u, not taken for one %u", usf_state,
	    usf_sent, usf_got, usf_answers, usf_refused, lift.taken, lift.refused);
	for (int c = 0; c < 2 && usf_ch[c] != NULL; c++) {
		uint32_t r[7];

		zaoc_service_counts(usf_ch[c], r);
		n += scnprintf(b + n, sizeof(b) - (size_t)n, "\n channel %d: to the hub %u, taken %u; from it %u, taken %u; interrupt %u, "
		    "flags %x, room %u", c, r[0], r[1], r[2], r[3], r[4], r[5], r[6]);
	}
	for (int t = 0; t < USF_TYPES; t++) {
		if (usf_last[t].count != 0) {
			n += scnprintf(b + n, sizeof(b) - (size_t)n, "\n type %d: %u,", t, usf_last[t].count);
			for (uint32_t i = 0; i < usf_last[t].dims && i < 5; i++) {
				n += scnprintf(b + n, sizeof(b) - (size_t)n, " %d", scaled(usf_last[t].raw[i], 1000));
			}
		}
	}
	return SYSCTL_OUT(req, b, (size_t)n + 1);
}
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, usf, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, usf_sysctl, "A",
    "the sensor hub: samples by type, the last one's values times 1000");

void hakios_zuma_usf_init(void);
void
hakios_zuma_usf_init(void)
{
	uint32_t on = 0;
	thread_t th;

	(void)PE_parse_boot_argn("zusf", &on, sizeof(on));
	(void)PE_parse_boot_argn("zusf_log", &usf_log, sizeof(usf_log));
	if (!on) {
		return;
	}
	usf_file = hakios_image_file("fw", "usf.bin", &usf_file_len, NULL);
	if (usf_file == NULL || usf_file_len < 8 || memcmp(usf_file, "USF1", 4) != 0) {
		printf("usf: no /fw/usf.bin: no sensors\n");
		return;
	}
	if (kernel_thread_start(usf_thread, NULL, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "usf");
		thread_deallocate(th);
	}
}

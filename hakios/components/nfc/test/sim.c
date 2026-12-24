/* A simulated ST54L and tags, for tests of nfc_core.c: it answers NCI packets as the real one was seen to. */
#include "sim.h"
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

void (*sim_log)(const char *);
static pthread_mutex_t m = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t c = PTHREAD_COND_INITIALIZER;
static struct { int n; uint8_t b[258]; } q[256];
static int in, out;
static bool opened, polling;
static int here, active, asleep;                /* bits of the tags */
static uint8_t ntag[540], vic[1024], fel[16 * 32], file[600];
static int selected_file;
static uint8_t chain[4096];
static int chained;
static const uint8_t vuid[8] = { 1, 2, 3, 4, 5, 6, 4, 0xe0 }, idm[8] = { 1, 0x27, 3, 4, 5, 6, 7, 8 };

static void
put(const uint8_t *b, int n)
{
	memcpy(q[in % 256].b, b, (size_t)n);
	q[in % 256].n = n;
	in++;
	pthread_cond_broadcast(&c);
}
#define PUT(...) do { const uint8_t b_[] = { __VA_ARGS__ }; put(b_, sizeof(b_)); } while (0)

void
sim_message(const uint8_t *d, int n)
{
	int k = 0;
	uint32_t sum = 0;

	pthread_mutex_lock(&m);
	memset(ntag, 0, sizeof(ntag));
	memcpy(ntag + 12, (uint8_t[]){ 0xe1, 0x10, 0x3e, 0x00 }, 4);
	memcpy(ntag + 16, (uint8_t[]){ 1, 3, 0xa0, 0x0c, 0x34 }, 5);    /* a lock TLV first, as NTAG21x are sold */
	k = 21;
	ntag[k++] = 3;
	if (n < 255) { ntag[k++] = (uint8_t)n; } else { ntag[k++] = 0xff; ntag[k++] = (uint8_t)(n >> 8); ntag[k++] = (uint8_t)n; }
	if (k + n < 500) { memcpy(ntag + k, d, (size_t)n); ntag[k + n] = 0xfe; }
	memset(vic, 0, sizeof(vic));
	memcpy(vic, (uint8_t[]){ 0xe1, 0x40, 0x7f, 0x01 }, 4);
	k = 4;
	vic[k++] = 3;
	if (n < 255) { vic[k++] = (uint8_t)n; } else { vic[k++] = 0xff; vic[k++] = (uint8_t)(n >> 8); vic[k++] = (uint8_t)n; }
	memcpy(vic + k, d, (size_t)n); vic[k + n] = 0xfe;
	memset(fel, 0, sizeof(fel));
	memcpy(fel, (uint8_t[]){ 0x10, 4, 1, 0, 31, 0, 0, 0, 0, 0, 1, 0, (uint8_t)(n >> 8), (uint8_t)n }, 14);
	for (int i = 0; i < 14; i++) sum += fel[i];
	fel[14] = (uint8_t)(sum >> 8); fel[15] = (uint8_t)sum;
	if (n <= 31 * 16) memcpy(fel + 16, d, (size_t)n);
	file[0] = (uint8_t)(n >> 8); file[1] = (uint8_t)n;
	memcpy(file + 2, d, (size_t)n);
	pthread_mutex_unlock(&m);
}

static void
activate(int tag)
{
	active = tag; asleep = 0; polling = false; selected_file = 0;
	switch (tag) {
	case SIM_NTAG: PUT(0x61, 5, 23, 1, 1, 2, 0, 0xff, 1, 12, 0x44, 0, 7, 4, 1, 2, 3, 4, 5, 6, 1, 0, 0, 0, 0, 0); break;
	case SIM_DESFIRE: PUT(0x61, 5, 29, 2, 2, 4, 0, 0xff, 1, 12, 0x44, 3, 7, 4, 9, 8, 7, 6, 5, 4, 1, 0x20, 0, 0, 0, 6, 5, 0x75, 0x77, 0x81, 2, 0x80); break;
	case SIM_PLAIN4: PUT(0x61, 5, 28, 5, 2, 4, 0, 0xff, 1, 9, 4, 0, 4, 8, 9, 8, 7, 1, 0x20, 0, 0, 0, 8, 7, 0x78, 0x77, 0x92, 2, 'a', 'b', 'c'); break;
	case SIM_VICINITY: PUT(0x61, 5, 21, 3, 1, 6, 6, 0xff, 1, 10, 0, 0x5a, 1, 2, 3, 4, 5, 6, 4, 0xe0, 6, 0x20, 0x20, 0); break;
	case SIM_FELICA: PUT(0x61, 5, 29, 4, 1, 3, 2, 0xff, 1, 18, 1, 16, 1, 0x27, 3, 4, 5, 6, 7, 8, 0xf0, 1, 2, 3, 4, 5, 6, 7, 2, 1, 1, 0); break;
	}
}

static void
look(void)
{
	if (!polling || here == 0) return;
	if ((here & (here - 1)) == 0) { activate(here); return; }
	polling = false; asleep = here;
	if (here & SIM_NTAG) PUT(0x61, 3, 17, 1, 2, 0, 12, 0x44, 0, 7, 4, 1, 2, 3, 4, 5, 6, 1, 0, (here >> 1) ? 2 : 0);
	if (here & SIM_DESFIRE) PUT(0x61, 3, 17, 2, 4, 0, 12, 0x44, 3, 7, 4, 9, 8, 7, 6, 5, 4, 1, 0x20, (here >> 2) ? 2 : 0);
	if (here & SIM_VICINITY) PUT(0x61, 3, 15, 3, 6, 6, 10, 0, 0x5a, 1, 2, 3, 4, 5, 6, 4, 0xe0, 0);
}

void
sim_place(int tags)
{
	pthread_mutex_lock(&m);
	here = tags;
	look();
	pthread_mutex_unlock(&m);
}

/* an answer, cut into packets; frames get their status */
static void
answer(const uint8_t *a, int n, bool frame)
{
	uint8_t all[1200], p[258];

	memcpy(all, a, (size_t)n);
	if (frame) all[n++] = 0;
	for (int at = 0; at < n || at == 0; ) {
		int part = n - at > 100 ? 100 : n - at;
		p[0] = at + part < n ? 0x10 : 0; p[1] = 0; p[2] = (uint8_t)part;
		memcpy(p + 3, all + at, (size_t)part);
		put(p, 3 + part);
		at += part;
	}
}

static void
to_tag(const uint8_t *d, int n)
{
	uint8_t a[700];
	int k = 0;

	PUT(0x60, 6, 3, 1, 0, 1);
	if (!(active & here)) { PUT(0x60, 8, 2, 0xb2, 0); return; }
	if (active == SIM_NTAG) {
		if (d[0] == 0x30) { memcpy(a, ntag + d[1] * 4, 16); answer(a, 16, true); return; }
		if (d[0] == 0xa2 && n == 6) { memcpy(ntag + d[1] * 4, d + 2, 4); a[0] = 0xa; answer(a, 1, true); return; }
	} else if (active == SIM_VICINITY && !memcmp(d + 2, vuid, 8)) {
		a[0] = 0;
		if (d[1] == 0x20) { memcpy(a + 1, vic + d[10] * 4, 4); answer(a, 5, true); return; }
		if (d[1] == 0x21 && n == 15) { memcpy(vic + d[10] * 4, d + 11, 4); answer(a, 1, true); return; }
		if (d[1] == 0x22) { answer(a, 1, true); return; }
	} else if (active == SIM_FELICA && d[0] == n && !memcmp(d + 2, idm, 8)) {
		int count = d[13];
		k = 1; a[k++] = d[1] + 1; memcpy(a + k, idm, 8); k += 8; a[k++] = 0; a[k++] = 0;
		if (d[1] == 6) { a[k++] = (uint8_t)count; for (int i = 0; i < count; i++, k += 16) memcpy(a + k, fel + d[15 + 2 * i] * 16, 16); }
		else for (int i = 0; i < count; i++) memcpy(fel + d[15 + 2 * i] * 16, d + 14 + 2 * count + 16 * i, 16);
		a[0] = (uint8_t)k;
		answer(a, k, true); return;
	} else if (active == SIM_DESFIRE || active == SIM_PLAIN4) {
		static const uint8_t cc[15] = { 0, 15, 0x20, 0, 59, 0, 52, 4, 6, 0xe1, 4, 2, 0, 0, 0 };
		static const uint8_t ver[9] = { 4, 1, 1, 1, 0, 0x18, 5, 0x91, 0xaf };
		int off = d[2] << 8 | d[3];
		if (d[0] == 0x90 && active == SIM_DESFIRE) { answer(ver, 9, false); return; }
		if (active == SIM_PLAIN4) { answer((uint8_t[]){ 0x6a, 0x82 }, 2, false); return; }
		if (d[1] == 0xa4 && d[2] == 0) selected_file = d[5] << 8 | d[6];
		if (d[1] == 0xb0) { memcpy(a, (selected_file == 0xe103 ? cc : file) + off, d[4]); k = d[4]; }
		if (d[1] == 0xd6) memcpy(file + off, d + 5, d[4]);
		a[k++] = 0x90; a[k++] = 0;
		answer(a, k, false); return;
	}
	PUT(0x60, 8, 2, 0xb2, 0);
}

static bool
sim_send(const uint8_t *b, int n)
{
	pthread_mutex_lock(&m);
	if (b[0] >> 5 == 0) {
		memcpy(chain + chained, b + 3, b[2]); chained += b[2];
		if (b[0] & 0x10) PUT(0x60, 6, 3, 1, 0, 1); else { int k = chained; chained = 0; to_tag(chain, k); }
	} else if (b[0] == 0x20 && b[1] == 0) { PUT(0x40, 0, 1, 0); PUT(0x60, 0, 9, 2, 1, 0x20, 2, 4, 6, 2, 9, 0x27);
	} else if (b[0] == 0x20 && b[1] == 1) { PUT(0x40, 1, 5, 0, 0, 0, 0, 0);
	} else if (b[0] == 0x20) { PUT(0x40, b[1], 2, 0, 0);
	} else if (b[0] == 0x2f) { PUT(0x4f, 2, 1, 0); PUT(0x6f, 2, 1, 7); PUT(0x60, 0, 9, 0xa0, 1, 0x20, 2, 4, 6, 2, 9, 0x27);
	} else if (b[0] == 0x21) switch (b[1]) {
	case 0: PUT(0x41, 0, 1, 0); break;
	case 3: PUT(0x41, 3, 1, 0); polling = true; active = asleep = 0; look(); break;
	case 4: { int t = 1 << (b[3] - 1); PUT(0x41, 4, 1, (asleep & t) ? 0 : 1);
		if (asleep & t) { if (here & t) { activate(t); } else { asleep = 0; polling = true; PUT(0x60, 7, 1, 0xa1); } } break; }
	case 6: if (!polling && !active && !asleep) { PUT(0x41, 6, 1, 3); break; }     /* (as the ST54L: semantic error) */
		PUT(0x41, 6, 1, 0); if (active) { PUT(0x61, 6, 2, b[3], 0); }
		if (b[3] == 1) asleep = here;
		else { asleep = 0; }
		polling = false; active = 0; break;
	case 8: PUT(0x41, 8, 1, 0);
		if (active == SIM_FELICA && here & active && (b[3] == 0xff || b[3] == 0x12))
			PUT(0x61, 8, 22, 0, 1, 19, 1, 1, 0x27, 3, 4, 5, 6, 7, 8, 0xf0, 1, 2, 3, 4, 5, 6, 7, 0x12, 0xfc);
		else PUT(0x61, 8, 2, 0xb2, 0);
		break;
	case 0x10: PUT(0x41, 0x10, 1, 0); PUT(0x61, 0x10, 1, (active & here) ? 0 : 0xb2); break;
	}
	pthread_mutex_unlock(&m);
	(void)n;
	return true;
}

static bool sim_open(void) { pthread_mutex_lock(&m); in = out = 0; opened = true; polling = false; active = asleep = 0; PUT(0x60, 0, 9, 2, 1, 0x20, 2, 4, 6, 2, 9, 0x27); pthread_mutex_unlock(&m); return true; }
static void sim_close(void) { pthread_mutex_lock(&m); opened = false; pthread_cond_broadcast(&c); pthread_mutex_unlock(&m); }
static int
sim_receive(uint8_t b[258])
{
	int n = 0;
	pthread_mutex_lock(&m);
	while (in == out && opened) pthread_cond_wait(&c, &m);
	if (in != out && opened) { n = q[out % 256].n; memcpy(b, q[out % 256].b, (size_t)n); out++; }
	pthread_mutex_unlock(&m);
	return n;
}
static void quiet(const char *l) { if (sim_log) sim_log(l); }
const struct nfc_io sim_io = { sim_open, sim_close, sim_send, sim_receive, quiet };

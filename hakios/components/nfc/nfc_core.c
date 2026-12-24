/* See nfc_core.h. NCI 2.0; the start sequence is the ST54L's (what ST's own HAL sends it). */
#include "nfc_core.h"
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define TAGS    8
#define ALL(a)  (a), (int)sizeof(a)

enum state { IDLE, POLLING, CHOICE, ACTIVE };   /* CHOICE: tags are known, none is talked to */

static const struct nfc_io *io;
static const struct nfc_events *events;
static pthread_mutex_t calls = PTHREAD_MUTEX_INITIALIZER;       /* one operation at a time */
static pthread_mutex_t m = PTHREAD_MUTEX_INITIALIZER;           /* what follows, shared with the receiving thread */
static pthread_cond_t changed = PTHREAD_COND_INITIALIZER;
static pthread_t receiver;
static bool running;
static enum state state;
static int technologies;
static struct nfc_tag tags[TAGS];
static struct nfc_tag *current, *list[TAGS];
static int listed, next_tag;
static uint8_t response[258], notice[258];
static int response_length, notice_length;
static uint8_t wanted_notice[2];
static uint8_t data[4096 + 258];
static int data_length, credits, max_payload;
static bool data_done, data_failed, frame_interface;
static uint8_t version[16];

static void say(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void
say(const char *format, ...)
{
	char line[300];
	va_list ap;

	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	io->log(line);
}

static struct timespec
deadline(int ms)
{
	struct timespec t;

	clock_gettime(CLOCK_REALTIME, &t);
	t.tv_sec += ms / 1000;
	t.tv_nsec += (long)(ms % 1000) * 1000000;
	if (t.tv_nsec >= 1000000000) {
		t.tv_sec++;
		t.tv_nsec -= 1000000000;
	}
	return t;
}

/* ---- what the controller says ---- */
static struct nfc_tag *
new_tag(void)
{
	struct nfc_tag *t = &tags[next_tag++ % TAGS];

	memset(t, 0, sizeof(*t));
	t->used = true;
	return t;
}

/* the technology's parameters, the same in RF_DISCOVER_NTF and RF_INTF_ACTIVATED_NTF */
static void
technology_of(struct nfc_tag *t, uint8_t technology, const uint8_t *p, int n)
{
	t->technology = technology;
	switch (technology) {
	case TECH_A:
		if (n >= 3 && p[2] <= 10 && 3 + p[2] <= n) {
			memcpy(t->atqa, p, 2);
			t->uid_length = p[2];
			memcpy(t->uid, p + 3, p[2]);
			if (n >= 5 + p[2] && p[3 + p[2]] == 1) {
				t->sak = p[4 + p[2]];
			}
		}
		break;
	case TECH_B:                            /* (ATQB whole, with the 0x50 the controller leaves out) */
		if (n >= 12 && p[0] >= 11) {
			t->uid[0] = 0x50;
			memcpy(t->uid + 1, p + 1, 11);
			t->uid_length = 12;
		}
		break;
	case TECH_F:
		if (n >= 18 && p[1] >= 16) {
			memcpy(t->uid, p + 2, 8);
			memcpy(t->pmm, p + 10, 8);
			t->uid_length = 8;
			if (p[1] >= 18 && n >= 20) {
				memcpy(t->system, p + 18, 2);
			}
		}
		break;
	case TECH_V:
		if (n >= 10) {
			t->flags = p[0];
			t->dsfid = p[1];
			memcpy(t->uid, p + 2, 8);
			t->uid_length = 8;
		}
		break;
	}
}

/* ATS from its T0 on: the historical bytes, and the guard time */
static void
answer_to_select(struct nfc_tag *t, const uint8_t *p, int n)
{
	int at = 1;

	if (n < 1) {
		return;
	}
	at += (p[0] >> 4) & 1;
	if (p[0] & 0x20) {
		t->sfgi = at < n ? p[at] & 0xf : 0;
		at++;
	}
	at += (p[0] >> 6) & 1;
	if (at < n) {
		t->history_length = (uint8_t)(n - at > 48 ? 48 : n - at);
		memcpy(t->history, p + at, t->history_length);
	}
}

static void
activated(const uint8_t *p, int n)
{
	struct nfc_tag *t = NULL;
	int rest;
	bool report;

	if (n < 7 || 7 + p[6] > n) {
		return;
	}
	report = state == POLLING;
	for (int i = 0; !report && i < listed; i++) {
		if (list[i]->id == p[0] && list[i]->protocol == p[2]) {
			t = list[i];
		}
	}
	if (t == NULL) {
		t = new_tag();
		list[0] = t;
		listed = 1;
	}
	t->id = p[0];
	t->protocol = p[2];
	frame_interface = p[1] == 1;
	max_payload = p[4] != 0 ? p[4] : 255;
	credits = p[5];
	technology_of(t, p[3], p + 7, p[6]);
	rest = 7 + p[6];                        /* the exchange's technology and two rates, then the activation's parameters */
	if (t->technology == TECH_A && t->protocol == PROTO_ISO_DEP && rest + 5 <= n && p[rest + 3] >= 1) {
		int length = p[rest + 4];

		t->history_length = 0;
		answer_to_select(t, p + rest + 5, length > n - rest - 5 ? n - rest - 5 : length);
	}
	t->active = true;
	t->asleep = false;
	current = t;
	state = ACTIVE;
	if (report) {
		say("tag: technology %d protocol %d", t->technology, t->protocol);
		events->tags(list, 1);
	}
}

static void
discovered(const uint8_t *p, int n)
{
	struct nfc_tag *t;

	if (n < 5 || 4 + p[3] >= n || state != POLLING) {
		return;
	}
	if (listed < TAGS) {
		t = new_tag();
		t->id = p[0];
		t->protocol = p[1];
		t->asleep = true;
		technology_of(t, p[2], p + 4, p[3]);
		list[listed++] = t;
	}
	if (p[4 + p[3]] != 2) {                 /* the last one */
		state = CHOICE;
		say("%d tags", listed);
		events->tags(list, listed);
	}
}

static void
deactivated(const uint8_t *p, int n)
{
	int kind = n > 0 ? p[0] : 0;
	bool by_us = n > 1 && p[1] == 0;

	if (current != NULL) {
		current->active = false;
		current->asleep = kind == 1 || kind == 2;
		current = NULL;
	}
	if (kind == 1 || kind == 2) {
		state = CHOICE;
	} else {
		state = kind == 3 ? POLLING : IDLE;
		for (int i = 0; i < listed; i++) {
			list[i]->used = false;
		}
		listed = 0;
	}
	data_failed = true;
	if (!by_us) {
		say("the tag is gone (%d, %d)", kind, n > 1 ? p[1] : -1);
		events->lost();
	}
}

static void
receive_packet(const uint8_t *b, int n)
{
	int length = b[2];

	switch (b[0] >> 5) {
	case 0:                                 /* data */
		if (data_length + length <= (int)sizeof(data)) {
			memcpy(data + data_length, b + 3, (size_t)length);
			data_length += length;
		} else {
			data_failed = true;
		}
		if (!(b[0] & 0x10)) {
			data_done = true;
		}
		break;
	case 2:                                 /* a response */
		memcpy(response, b, (size_t)n);
		response_length = n;
		break;
	case 3:                                 /* a notification */
		if (b[0] == 0x60 && b[1] == 0x00 && length >= 5) {
			memset(version, 0, sizeof(version));
			memcpy(version, b + 8, (size_t)(length - 5 > 16 ? 16 : length - 5));
		} else if (b[0] == 0x60 && b[1] == 0x06) {
			for (int i = 0; i < b[3] && 5 + 2 * i < n; i++) {
				if (b[4 + 2 * i] == 0) {
					credits += b[5 + 2 * i];
				}
			}
		} else if (b[0] == 0x60 && b[1] == 0x08) {      /* the interface's errors: no answer, no tag */
			data_failed = true;
		} else if (b[0] == 0x61 && b[1] == 0x03) {
			discovered(b + 3, length);
		} else if (b[0] == 0x61 && b[1] == 0x05) {
			activated(b + 3, length);
		} else if (b[0] == 0x61 && b[1] == 0x06) {
			/* (or it had found a tag while it was told to stop, and we look again already) */
			if (!(b[2] > 0 && b[3] == 0 && state == POLLING && current == NULL)) {
				deactivated(b + 3, length);
			}
		}
		if (b[0] == wanted_notice[0] && b[1] == wanted_notice[1]) {
			memcpy(notice, b, (size_t)n);
			notice_length = n;
			wanted_notice[0] = 0;
		}
		break;
	}
	pthread_cond_broadcast(&changed);
}

static void *
receive_thread(void *arg)
{
	uint8_t b[258];
	int n;

	(void)arg;
#ifdef __APPLE__
	pthread_setname_np("hakios.nfc");
#endif
	while ((n = io->receive(b)) > 0) {
		if (n >= 3 && n == 3 + b[2]) {
			pthread_mutex_lock(&m);
			receive_packet(b, n);
			pthread_mutex_unlock(&m);
		}
	}
	pthread_mutex_lock(&m);
	running = false;
	data_failed = true;
	pthread_cond_broadcast(&changed);
	pthread_mutex_unlock(&m);
	return NULL;
}

/* ---- what it is told ---- */
/* (m held) waits until the length is not 0; its value, or -1 */
static int
wait_length(const int *length, int ms)
{
	struct timespec until = deadline(ms);

	while (*length == 0 && running) {
		if (pthread_cond_timedwait(&changed, &m, &until) != 0) {
			break;
		}
	}
	return *length != 0 ? *length : -1;
}

/*
 * (m held) A command and its response's status: 0 is well. notice0/notice1: also wait for this notification, whose length it
 * then gives (negative: neither came).
 */
static int
command(const uint8_t *c, int n, uint8_t notice0, uint8_t notice1, int ms)
{
	bool sent;

	if (!running) {
		return -1;
	}
	response_length = 0;
	notice_length = 0;
	wanted_notice[0] = notice0;
	wanted_notice[1] = notice1;
	pthread_mutex_unlock(&m);
	sent = io->send(c, n);
	pthread_mutex_lock(&m);
	if (!sent || wait_length(&response_length, 2000) < 0) {
		say("command %02x %02x: %s", c[0], c[1], sent ? "no response" : "not taken");
		return -1;
	}
	if (response[0] != (0x40 | (c[0] & 0xf)) || response[1] != c[1] || (response_length > 3 && response[3] != 0)) {
		say("command %02x %02x: %02x %02x status %02x", c[0], c[1], response[0], response[1], response_length > 3 ? response[3] : 0);
		return -2;
	}
	return notice0 == 0 ? 0 : wait_length(&notice_length, ms);
}

/* (m held) 0 to idle, 1 to sleep, 3 to polling */
static bool
deactivate(uint8_t kind)
{
	const uint8_t c[] = { 0x21, 0x06, 0x01, kind };
	bool notified = state == ACTIVE || (state == CHOICE && kind == 3);      /* else there is only a response */

	if (command(ALL(c), notified ? 0x61 : 0, 0x06, 1000) < 0) {
		return false;
	}
	if (!notified) {
		uint8_t done[2] = { kind, 0 };

		deactivated(done, 2);
	}
	return true;
}

static bool
discover(void)
{
	uint8_t c[12] = { 0x21, 0x03 };
	int n = 0;
	static const struct { int bit; uint8_t mode; } modes[] = {
		{ NFC_POLL_A, TECH_A }, { NFC_POLL_B, TECH_B }, { NFC_POLL_F, TECH_F }, { NFC_POLL_V, TECH_V },
	};

	for (int i = 0; i < 4; i++) {
		if (technologies & modes[i].bit) {
			c[4 + 2 * n] = modes[i].mode;
			c[5 + 2 * n] = 1;
			n++;
		}
	}
	c[2] = (uint8_t)(1 + 2 * n);
	c[3] = (uint8_t)n;
	listed = 0;
	state = POLLING;                        /* (a tag may be there before the response is) */
	if (command(c, 4 + 2 * n, 0, 0, 0) != 0) {
		state = IDLE;
		return false;
	}
	return true;
}

void
nfc_setup(const struct nfc_io *how, const struct nfc_events *what)
{
	io = how;
	events = what;
}

const uint8_t *
nfc_version(void)
{
	return version;
}

bool
nfc_running(void)
{
	return running;
}

static bool
configure(void)
{
	static const uint8_t reset[] = { 0x20, 0x00, 0x01, 0x01 }, init[] = { 0x20, 0x01, 0x02, 0x00, 0x00 };
	static const uint8_t mode_on[] = { 0x2f, 0x02, 0x02, 0x02, 0x01 };              /* ST's PROP_NFC_MODE_SET: resets it */
	static const uint8_t config[] = { 0x20, 0x02, 0x0a, 0x03, 0xa1, 0x01, 0x1e, 0xa2, 0x01, 0x19, 0x80, 0x01, 0x01 };
	/* types 1, 2, 3 and 5 as frames, ISO-DEP as itself */
	static const uint8_t map[] = { 0x21, 0x00, 0x10, 0x05, 0x01, 0x01, 0x01, 0x02, 0x01, 0x01, 0x03, 0x01, 0x01,
		                       0x04, 0x01, 0x02, 0x06, 0x01, 0x01 };
	static const int none;

	wait_length(&none, 60);                 /* (it says CORE_RESET_NTF by itself first) */
	return command(ALL(reset), 0x60, 0x00, 1000) > 0 && command(ALL(init), 0, 0, 0) == 0 &&
	       command(ALL(mode_on), 0x60, 0x00, 1000) > 0 && command(ALL(init), 0, 0, 0) == 0 &&
	       command(ALL(config), 0, 0, 0) == 0 && command(ALL(map), 0, 0, 0) == 0;
}

static void
stop(void)
{
	static const uint8_t mode_off[] = { 0x2f, 0x02, 0x02, 0x02, 0x00 };

	pthread_mutex_lock(&m);
	if (running) {
		if (state != IDLE) {
			deactivate(0);
		}
		command(ALL(mode_off), 0, 0, 0);
	}
	pthread_mutex_unlock(&m);
	io->close();
	pthread_join(receiver, NULL);
	state = IDLE;
	current = NULL;
	listed = 0;
}

static bool started;                            /* (under calls) there is a receiving thread */

bool
nfc_start(void)
{
	bool good;

	pthread_mutex_lock(&calls);
	if (started && !running) {              /* the controller was taken away */
		stop();
		started = false;
	}
	good = started;
	for (int i = 0; !good && i < 2 && io->open(); i++) {
		running = true;
		if (pthread_create(&receiver, NULL, receive_thread, NULL) != 0) {
			running = false;
			io->close();
			break;
		}
		pthread_mutex_lock(&m);
		good = configure();
		pthread_mutex_unlock(&m);
		if (!good) {
			stop();
		}
	}
	started = good;
	pthread_mutex_unlock(&calls);
	return good;
}

void
nfc_stop(void)
{
	pthread_mutex_lock(&calls);
	if (started) {
		stop();
		started = false;
	}
	pthread_mutex_unlock(&calls);
}

bool
nfc_poll(int which)
{
	bool good = true;

	pthread_mutex_lock(&calls);
	pthread_mutex_lock(&m);
	if (state != IDLE) {
		good = deactivate(0);
	}
	technologies = which;
	if (good && which != 0) {
		good = discover();
	}
	pthread_mutex_unlock(&m);
	pthread_mutex_unlock(&calls);
	return good;
}

bool
nfc_repoll(void)
{
	return nfc_poll(technologies);
}

/* ---- a tag ---- */
/* (m held) */
static int
select_tag(struct nfc_tag *t)
{
	uint8_t c[] = { 0x21, 0x04, 0x03, t->id, t->protocol, t->protocol == PROTO_ISO_DEP ? 2 : 1 };

	if (!t->used) {
		return NFC_LOST;
	}
	if (state == ACTIVE && !t->active && !deactivate(1)) {
		return NFC_FAILED;
	}
	if (state == ACTIVE) {
		return NFC_OK;
	}
	if (state != CHOICE || command(ALL(c), 0x61, 0x05, 1000) < 0 || !t->active) {
		return NFC_LOST;
	}
	return NFC_OK;
}

int
nfc_connect(struct nfc_tag *t)
{
	int error;

	pthread_mutex_lock(&calls);
	pthread_mutex_lock(&m);
	error = select_tag(t);
	pthread_mutex_unlock(&m);
	pthread_mutex_unlock(&calls);
	return error;
}

int
nfc_release(struct nfc_tag *t)
{
	int error = NFC_OK;

	pthread_mutex_lock(&calls);
	pthread_mutex_lock(&m);
	/* (type A alone: the others keep no state worth ending, and have no sleep they all come back from) */
	if (t->used && t->active && t->technology == TECH_A && !deactivate(1)) {
		error = NFC_LOST;
	}
	pthread_mutex_unlock(&m);
	pthread_mutex_unlock(&calls);
	return error;
}

/* (calls held) */
static int
exchange(struct nfc_tag *t, const uint8_t *c, int n, uint8_t *answer, int room, int ms, int *got)
{
	struct timespec until;
	int error = NFC_OK;

	*got = 0;
	pthread_mutex_lock(&m);
	if (!t->used || !t->active) {
		error = NFC_LOST;
	}
	data_length = 0;
	data_done = data_failed = false;
	until = deadline(ms);
	for (int at = 0; error == NFC_OK && at < n; ) {
		uint8_t packet[258];
		int part = n - at > max_payload ? max_payload : n - at;
		bool sent;

		while (credits == 0 && !data_failed && error == NFC_OK) {
			if (pthread_cond_timedwait(&changed, &m, &until) != 0) {
				error = NFC_RF_ERROR;
			}
		}
		if (data_failed || error != NFC_OK) {
			break;
		}
		if (credits != 255) {
			credits--;
		}
		packet[0] = at + part < n ? 0x10 : 0;
		packet[1] = 0;
		packet[2] = (uint8_t)part;
		memcpy(packet + 3, c + at, (size_t)part);
		at += part;
		pthread_mutex_unlock(&m);
		sent = io->send(packet, 3 + part);
		pthread_mutex_lock(&m);
		if (!sent) {
			error = NFC_FAILED;
		}
	}
	while (error == NFC_OK && !data_done && !data_failed) {
		if (pthread_cond_timedwait(&changed, &m, &until) != 0) {
			error = NFC_RF_ERROR;
		}
	}
	if (error == NFC_OK && !data_done) {
		error = NFC_RF_ERROR;
	}
	if (error == NFC_OK && frame_interface && (data_length < 1 || data[--data_length] != 0)) {      /* a frame ends with its status */
		error = NFC_RF_ERROR;
	}
	if (error == NFC_OK) {
		*got = data_length > room ? room : data_length;
		memcpy(answer, data, (size_t)*got);
	}
	pthread_mutex_unlock(&m);
	return error;
}

int
nfc_exchange(struct nfc_tag *t, const uint8_t *c, int n, uint8_t *answer, int room, int ms, int *got)
{
	int error;

	pthread_mutex_lock(&calls);
	error = exchange(t, c, n, answer, room, ms, got);
	pthread_mutex_unlock(&calls);
	return error;
}

/* (calls held) type 3: who answers for a system? The answer (18 or 20 bytes: length, 1, IDm, PMm, system), or NULL */
static const uint8_t *
ask_system(struct nfc_tag *t, uint8_t high, uint8_t low)
{
	const uint8_t c[] = { 0x21, 0x08, 0x04, high, low, 1, 0 };
	const uint8_t *found = NULL;

	pthread_mutex_lock(&m);
	if (t->used && t->active && command(ALL(c), 0x61, 0x08, 500) >= 5 + 17 && notice[3] == 0 && notice[4] >= 1 && notice[5] >= 17) {
		found = notice + 5;
	}
	pthread_mutex_unlock(&m);
	return found;                           /* (the next command alone changes it) */
}

void
nfc_system_code(struct nfc_tag *t)
{
	const uint8_t *p;

	pthread_mutex_lock(&calls);
	if (t->protocol == PROTO_T3T && t->system[0] == 0 && t->system[1] == 0 && (p = ask_system(t, 0xff, 0xff)) != NULL && p[0] >= 19) {
		memcpy(t->system, p + 18, 2);
	}
	pthread_mutex_unlock(&calls);
}

int
nfc_present(struct nfc_tag *t)
{
	static const uint8_t nak[] = { 0x21, 0x10, 0x00 };
	uint8_t c[12] = { 0x30, 0 }, answer[64];
	int n = 2, got, error = NFC_LOST;

	pthread_mutex_lock(&calls);
	if (t->used && t->active) {
		switch (t->protocol) {
		case PROTO_ISO_DEP:
			pthread_mutex_lock(&m);
			error = command(ALL(nak), 0x61, 0x10, 500) >= 4 && notice[3] == 0 ? NFC_OK : NFC_LOST;
			pthread_mutex_unlock(&m);
			break;
		case PROTO_T3T:
			error = ask_system(t, 0xff, 0xff) != NULL ? NFC_OK : NFC_LOST;
			break;
		case PROTO_T5T:
			c[0] = 0x22;
			c[1] = 0x20;
			memcpy(c + 2, t->uid, 8);
			c[10] = 0;
			n = 11;
			/* FALLTHROUGH */
		default:
			error = exchange(t, c, n, answer, sizeof(answer), 300, &got) == NFC_OK ? NFC_OK : NFC_LOST;
		}
	} else if (t->used && t->asleep) {      /* can it still be selected? */
		pthread_mutex_lock(&m);
		error = select_tag(t);
		pthread_mutex_unlock(&m);
	}
	pthread_mutex_unlock(&calls);
	return error;
}

/* ---- NDEF: the message in the tag (all with calls held) ---- */
/* types 2 and 5: the block that holds a byte */
static int
read_block(struct nfc_tag *t, uint32_t block, uint8_t *out, uint32_t size)
{
	uint8_t c[12], answer[64];
	int n = 0, got, error;

	if (t->protocol == PROTO_T2T) {
		if (block > 255) {
			return NFC_FAILED;
		}
		c[n++] = 0x30;
		c[n++] = (uint8_t)block;
		error = exchange(t, c, n, answer, sizeof(answer), 500, &got);
		if (error == NFC_OK && got != 16) {
			error = NFC_RF_ERROR;           /* a NAK */
		}
		memcpy(out, answer, 16);        /* four pages at once */
		return error;
	}
	c[n++] = 0x22;
	c[n++] = block > 255 ? 0x30 : 0x20;
	memcpy(c + n, t->uid, 8);
	n += 8;
	c[n++] = (uint8_t)block;
	if (block > 255) {
		c[n++] = (uint8_t)(block >> 8);
	}
	error = exchange(t, c, n, answer, sizeof(answer), 500, &got);
	if (error == NFC_OK && (got < 2 || answer[0] != 0 || (size != 0 && got - 1 != (int)size) || got - 1 > 32)) {
		error = NFC_RF_ERROR;
	}
	if (error == NFC_OK) {
		memcpy(out, answer + 1, (size_t)(got - 1));
		if (size == 0) {
			t->ndef.block = (uint32_t)(got - 1);
		}
	}
	return error;
}

static int
write_block(struct nfc_tag *t, uint32_t block, const uint8_t *in)
{
	uint8_t c[64], answer[64];
	uint32_t size = t->ndef.block;
	int n = 0, got, error;

	if (t->protocol == PROTO_T2T) {
		c[n++] = 0xa2;
		c[n++] = (uint8_t)block;
		memcpy(c + n, in, 4);
		error = exchange(t, c, n + 4, answer, sizeof(answer), 500, &got);
		return error == NFC_OK && (got != 1 || (answer[0] & 0xf) != 0xa) ? NFC_RF_ERROR : error;
	}
	c[n++] = t->uid[6] == 0x07 ? 0x62 : 0x22;       /* (Texas Instruments' want the option flag with a write) */
	c[n++] = block > 255 ? 0x31 : 0x21;
	memcpy(c + n, t->uid, 8);
	n += 8;
	c[n++] = (uint8_t)block;
	if (block > 255) {
		c[n++] = (uint8_t)(block >> 8);
	}
	memcpy(c + n, in, size);
	error = exchange(t, c, n + (int)size, answer, sizeof(answer), 500, &got);
	return error == NFC_OK && (got < 1 || answer[0] != 0) ? NFC_RF_ERROR : error;
}

static int
read_bytes(struct nfc_tag *t, uint32_t at, uint8_t *out, uint32_t n)
{
	uint32_t size = t->ndef.block, step = t->protocol == PROTO_T2T ? 16 : size;
	uint8_t b[64];
	int error;

	while (n > 0) {
		uint32_t in = at % size, part = step - in > n ? n : step - in;

		if ((error = read_block(t, at / size, b, size)) != NFC_OK) {
			return error;
		}
		memcpy(out, b + in, part);
		out += part;
		at += part;
		n -= part;
	}
	return NFC_OK;
}

static int
write_bytes(struct nfc_tag *t, uint32_t at, const uint8_t *in, uint32_t n)
{
	uint32_t size = t->ndef.block;
	uint8_t b[64];
	int error;

	while (n > 0) {
		uint32_t off = at % size, part = size - off > n ? n : size - off;

		if (part != size && (error = read_block(t, at / size, b, size)) != NFC_OK) {
			return error;
		}
		memcpy(b + off, in, part);
		if ((error = write_block(t, at / size, b)) != NFC_OK) {
			return error;
		}
		in += part;
		at += part;
		n -= part;
	}
	return NFC_OK;
}

/* types 2 and 5: finds the message's TLV */
static int
find_message(struct nfc_tag *t)
{
	struct nfc_ndef *d = &t->ndef;
	uint32_t at = d->base, length, head;
	uint8_t b[4];
	int error;

	while (at < d->end) {
		if ((error = read_bytes(t, at, b, 1)) != NFC_OK) {
			return error;
		}
		if (b[0] == 0) {
			at++;
			continue;
		}
		if (b[0] == 0xfe || at + 2 > d->end) {
			break;
		}
		if ((error = read_bytes(t, at + 1, b + 1, at + 4 <= d->end ? 3 : 1)) != NFC_OK) {
			return error;
		}
		head = b[1] == 0xff ? 4 : 2;
		length = b[1] == 0xff ? (uint32_t)b[2] << 8 | b[3] : b[1];
		if (b[0] == 3) {
			uint32_t room = d->end - at;

			if (head + length > room) {
				break;
			}
			d->at = at;
			d->length = length;
			d->max = room < 2 + 255 ? room - 2 : room - 4;
			d->known = true;
			return NFC_OK;
		}
		at += head + length;
	}
	return NFC_NOT_NDEF;
}

/* type 4: a command that must end with 90 00 */
static int
file_command(struct nfc_tag *t, const uint8_t *c, int n, uint8_t *answer, int room, int *got)
{
	int error = exchange(t, c, n, answer, room, 3000, got);

	if (error == NFC_OK && (*got < 2 || answer[*got - 2] != 0x90 || answer[*got - 1] != 0)) {
		return NFC_NOT_NDEF;
	}
	*got -= 2;
	return error;
}

static int
check_type4(struct nfc_tag *t)
{
	static const uint8_t application[] = { 0x00, 0xa4, 0x04, 0x00, 0x07, 0xd2, 0x76, 0x00, 0x00, 0x85, 0x01, 0x01, 0x00 };
	static const uint8_t capability[] = { 0x00, 0xa4, 0x00, 0x0c, 0x02, 0xe1, 0x03 }, read_it[] = { 0x00, 0xb0, 0x00, 0x00, 0x0f };
	static const uint8_t read_length[] = { 0x00, 0xb0, 0x00, 0x00, 0x02 };
	struct nfc_ndef *d = &t->ndef;
	uint8_t a[300], select[] = { 0x00, 0xa4, 0x00, 0x0c, 0x02, 0, 0 };
	int got, error;

	if ((error = file_command(t, ALL(application), a, sizeof(a), &got)) != NFC_OK ||
	    (error = file_command(t, ALL(capability), a, sizeof(a), &got)) != NFC_OK ||
	    (error = file_command(t, ALL(read_it), a, sizeof(a), &got)) != NFC_OK) {
		return error;
	}
	if (got < 15 || a[7] != 4 || a[8] < 6) {
		return NFC_NOT_NDEF;
	}
	d->read_size = (uint32_t)a[3] << 8 | a[4];
	d->write_size = (uint32_t)a[5] << 8 | a[6];
	d->read_size = d->read_size < 1 || d->read_size > 250 ? 250 : d->read_size;
	d->write_size = d->write_size < 1 || d->write_size > 250 ? 250 : d->write_size;
	memcpy(d->file, a + 9, 2);
	d->max = ((uint32_t)a[11] << 8 | a[12]) - 2;
	d->writable = a[14] == 0;
	if (a[13] != 0) {
		return NFC_NOT_NDEF;            /* (not readable without a key) */
	}
	memcpy(select + 5, d->file, 2);
	if ((error = file_command(t, ALL(select), a, sizeof(a), &got)) != NFC_OK ||
	    (error = file_command(t, ALL(read_length), a, sizeof(a), &got)) != NFC_OK) {
		return error;
	}
	d->length = got >= 2 ? (uint32_t)a[0] << 8 | a[1] : 0;
	d->known = d->length <= d->max;
	return d->known ? NFC_OK : NFC_NOT_NDEF;
}

/* type 3: blocks of 16 bytes, up to 4 at once here */
static int
type3_blocks(struct nfc_tag *t, bool write, uint32_t block, int count, uint8_t *b)
{
	uint8_t c[16 + 12 + 64], a[128];
	int n = 0, got, error;

	c[n++] = 0;
	c[n++] = write ? 0x08 : 0x06;
	memcpy(c + n, t->ndef.idm, 8);
	n += 8;
	c[n++] = 1;
	c[n++] = write ? 0x09 : 0x0b;
	c[n++] = 0;
	c[n++] = (uint8_t)count;
	for (int i = 0; i < count; i++, block++) {
		if (block > 255) {
			c[n++] = 0;
			c[n++] = (uint8_t)block;
			c[n++] = (uint8_t)(block >> 8);
		} else {
			c[n++] = 0x80;
			c[n++] = (uint8_t)block;
		}
	}
	if (write) {
		memcpy(c + n, b, (size_t)count * 16);
		n += count * 16;
	}
	c[0] = (uint8_t)n;
	error = exchange(t, c, n, a, sizeof(a), 1000, &got);
	if (error == NFC_OK && (got < 12 || a[1] != c[1] + 1 || a[10] != 0 || (!write && got < 13 + count * 16))) {
		error = NFC_RF_ERROR;
	}
	if (error == NFC_OK && !write) {
		memcpy(b, a + 13, (size_t)count * 16);
	}
	return error;
}

static int
check_type3(struct nfc_tag *t)
{
	struct nfc_ndef *d = &t->ndef;
	const uint8_t *who = ask_system(t, 0x12, 0xfc);
	uint8_t *a = d->attribute;
	uint32_t sum = 0;
	int error;

	if (who == NULL) {
		return NFC_NOT_NDEF;
	}
	memcpy(d->idm, who + 2, 8);
	if ((error = type3_blocks(t, false, 0, 1, a)) != NFC_OK) {
		return error;
	}
	for (int i = 0; i < 14; i++) {
		sum += a[i];
	}
	if (sum != ((uint32_t)a[14] << 8 | a[15]) || a[0] >> 4 != 1) {
		return NFC_NOT_NDEF;
	}
	d->read_size = a[1] < 1 ? 1 : a[1] > 4 ? 4 : a[1];
	d->write_size = a[2] < 1 ? 1 : a[2] > 4 ? 4 : a[2];
	d->max = ((uint32_t)a[3] << 8 | a[4]) * 16;
	d->length = (uint32_t)a[11] << 16 | (uint32_t)a[12] << 8 | a[13];
	d->writable = a[10] == 1;
	d->known = d->length <= d->max;
	return d->known ? NFC_OK : NFC_NOT_NDEF;
}

static int
check(struct nfc_tag *t)
{
	struct nfc_ndef *d = &t->ndef;
	uint8_t b[64] = { 0 };
	int error;

	memset(d, 0, sizeof(*d));
	switch (t->protocol) {
	case PROTO_T2T:
		d->block = 4;
		if ((error = read_block(t, 3, b, 4)) != NFC_OK) {
			return error;
		}
		if (b[0] != 0xe1 || b[1] >> 4 != 1 || b[3] >> 4 != 0) {
			return NFC_NOT_NDEF;
		}
		d->writable = (b[3] & 0xf) == 0;
		d->base = 16;
		d->end = d->base + b[2] * 8u;
		if (d->end > 1024) {
			d->end = 1024;          /* (its first sector) */
		}
		return find_message(t);
	case PROTO_T5T:
		if ((error = read_block(t, 0, b, 0)) != NFC_OK) {
			return error;
		}
		if ((b[0] != 0xe1 && b[0] != 0xe2) || b[1] >> 6 != 1 || ((b[1] >> 2) & 3) != 0 || d->block < 4) {
			return NFC_NOT_NDEF;
		}
		d->writable = (b[1] & 3) == 0;
		d->base = 4;
		d->end = b[2] * 8u;
		if (b[2] == 0) {                /* the long form: 8 bytes */
			if ((error = read_bytes(t, 0, b, 8)) != NFC_OK) {
				return error;
			}
			d->base = 8;
			d->end = ((uint32_t)b[6] << 8 | b[7]) * 8;
		}
		d->end += d->base;
		return find_message(t);
	case PROTO_T3T:
		return check_type3(t);
	case PROTO_ISO_DEP:
		return check_type4(t);
	}
	return NFC_NOT_NDEF;
}

int
nfc_ndef_check(struct nfc_tag *t)
{
	int error;

	pthread_mutex_lock(&calls);
	error = check(t);
	pthread_mutex_unlock(&calls);
	return error;
}

int
nfc_ndef_read(struct nfc_tag *t, uint8_t *out, uint32_t room, uint32_t *got)
{
	struct nfc_ndef *d = &t->ndef;
	uint32_t n, at = 0;
	int error = NFC_OK;

	*got = 0;
	pthread_mutex_lock(&calls);
	if (!d->known || t->protocol == PROTO_ISO_DEP) {        /* (its file may no longer be the selected one) */
		error = check(t);
	}
	n = d->length < room ? d->length : room;
	if (error == NFC_OK && (t->protocol == PROTO_T2T || t->protocol == PROTO_T5T)) {
		error = read_bytes(t, d->at + (d->length < 255 ? 2 : 4), out, n);
		at = n;
	}
	while (error == NFC_OK && at < n) {
		uint8_t b[300];
		uint32_t part = n - at;
		int length = 0;

		if (t->protocol == PROTO_T3T) {
			uint32_t blocks = (part + 15) / 16;

			blocks = blocks > d->read_size ? d->read_size : blocks;
			part = part > blocks * 16 ? blocks * 16 : part;
			error = type3_blocks(t, false, 1 + at / 16, (int)blocks, b);
		} else {
			uint8_t c[] = { 0x00, 0xb0, (uint8_t)((at + 2) >> 8), (uint8_t)(at + 2), 0 };

			part = part > d->read_size ? d->read_size : part;
			c[4] = (uint8_t)part;
			error = file_command(t, ALL(c), b, sizeof(b), &length);
			if (error == NFC_OK && length < 1) {
				error = NFC_RF_ERROR;
			}
			part = error == NFC_OK && (uint32_t)length < part ? (uint32_t)length : part;
		}
		if (error == NFC_OK) {
			memcpy(out + at, b, part);
			at += part;
		}
	}
	if (error == NFC_OK) {
		*got = n;
	}
	pthread_mutex_unlock(&calls);
	return error;
}

/* the message's length is 0 while it is written: a tag taken away too early holds no half message */
static int
write_message(struct nfc_tag *t, const uint8_t *in, uint32_t n)
{
	struct nfc_ndef *d = &t->ndef;
	int error = check(t), got;

	if (error != NFC_OK) {
		return error;
	}
	if (!d->writable || n > d->max) {
		return NFC_FAILED;
	}
	if (t->protocol == PROTO_T2T || t->protocol == PROTO_T5T) {
		uint8_t head[4] = { 3, 0 };
		static const uint8_t end = 0xfe;
		uint32_t size = n < 255 ? 2 : 4;

		if ((error = write_bytes(t, d->at, head, 2)) != NFC_OK || (error = write_bytes(t, d->at + size, in, n)) != NFC_OK) {
			return error;
		}
		if (d->at + size + n < d->end && (error = write_bytes(t, d->at + size + n, &end, 1)) != NFC_OK) {
			return error;
		}
		head[1] = n < 255 ? (uint8_t)n : 0xff;
		head[2] = (uint8_t)(n >> 8);
		head[3] = (uint8_t)n;
		return write_bytes(t, d->at, head, size);
	}
	if (t->protocol == PROTO_T3T) {
		uint8_t b[64], *a = d->attribute;

		for (int last = 0; last < 2; last++) {
			uint32_t sum = 0;

			a[9] = last ? 0 : 0x0f;
			if (last) {
				a[11] = (uint8_t)(n >> 16);
				a[12] = (uint8_t)(n >> 8);
				a[13] = (uint8_t)n;
			}
			for (int i = 0; i < 14; i++) {
				sum += a[i];
			}
			a[14] = (uint8_t)(sum >> 8);
			a[15] = (uint8_t)sum;
			if ((error = type3_blocks(t, true, 0, 1, a)) != NFC_OK || last) {
				return error;
			}
			for (uint32_t at = 0; at < n; at += d->write_size * 16) {
				uint32_t part = n - at > d->write_size * 16 ? d->write_size * 16 : n - at;

				memset(b, 0, sizeof(b));
				memcpy(b, in + at, part);
				if ((error = type3_blocks(t, true, 1 + at / 16, (int)((part + 15) / 16), b)) != NFC_OK) {
					return error;
				}
			}
		}
	}
	for (int step = 0; step < 2; step++) {          /* type 4: length 0, the message, the length */
		uint8_t c[5 + 250] = { 0x00, 0xd6, 0, 0, 2, step ? (uint8_t)(n >> 8) : 0, step ? (uint8_t)n : 0 }, a[16];

		if ((error = file_command(t, c, 7, a, sizeof(a), &got)) != NFC_OK || step) {
			break;
		}
		for (uint32_t at = 0; at < n; ) {
			uint32_t part = n - at > d->write_size ? d->write_size : n - at;

			c[2] = (uint8_t)((at + 2) >> 8);
			c[3] = (uint8_t)(at + 2);
			c[4] = (uint8_t)part;
			memcpy(c + 5, in + at, part);
			if ((error = file_command(t, c, 5 + (int)part, a, sizeof(a), &got)) != NFC_OK) {
				return error;
			}
			at += part;
		}
	}
	return error;
}

int
nfc_ndef_write(struct nfc_tag *t, const uint8_t *in, uint32_t n)
{
	int error;

	pthread_mutex_lock(&calls);
	error = write_message(t, in, n);
	t->ndef.known = false;
	pthread_mutex_unlock(&calls);
	return error;
}

/* for good: types 2, 3 and 5 (a type 4 tag has no common way) */
int
nfc_ndef_lock(struct nfc_tag *t)
{
	uint8_t b[64];
	int error;

	pthread_mutex_lock(&calls);
	error = check(t);
	if (error == NFC_OK && t->protocol == PROTO_T2T) {
		if ((error = read_block(t, 2, b, 4)) == NFC_OK) {
			b[7] = (b[7] & 0xf0) | 0x0f;            /* the capability container's access byte, then the static locks */
			b[2] = b[3] = 0xff;
			if ((error = write_block(t, 3, b + 4)) == NFC_OK) {
				error = write_block(t, 2, b);
			}
		}
	} else if (error == NFC_OK && t->protocol == PROTO_T5T) {
		if ((error = read_bytes(t, 0, b, 4)) == NFC_OK) {
			b[1] |= 3;
			error = write_bytes(t, 0, b, 4);
		}
		for (uint32_t i = 0; error == NFC_OK && i < t->ndef.end / t->ndef.block && i < 256; i++) {
			uint8_t c[11] = { t->uid[6] == 0x07 ? 0x62 : 0x22, 0x22 }, a[16];
			int got;

			memcpy(c + 2, t->uid, 8);
			c[10] = (uint8_t)i;
			error = exchange(t, c, 11, a, sizeof(a), 500, &got);
		}
	} else if (error == NFC_OK && t->protocol == PROTO_T3T) {
		uint8_t *a = t->ndef.attribute;
		uint32_t sum = 0;

		a[10] = 0;
		for (int i = 0; i < 14; i++) {
			sum += a[i];
		}
		a[14] = (uint8_t)(sum >> 8);
		a[15] = (uint8_t)sum;
		error = type3_blocks(t, true, 0, 1, a);
	} else if (error == NFC_OK) {
		error = NFC_FAILED;
	}
	t->ndef.known = false;
	pthread_mutex_unlock(&calls);
	return error;
}

int
nfc_mifare(struct nfc_tag *t)
{
	static const uint8_t get_version[] = { 0x90, 0x60, 0x00, 0x00, 0x00 };
	uint8_t a[64];
	int got, kind = MIFARE_NOT;

	if (t->technology != TECH_A) {
		return MIFARE_NOT;
	}
	if (t->protocol != PROTO_ISO_DEP) {
		return (t->sak & 0x18) != 0 ? MIFARE_CLASSIC : t->protocol == PROTO_T2T ? MIFARE_ULTRALIGHT : MIFARE_NONE;
	}
	if (t->history_length >= 3 && t->history[0] == 0xc1 && t->history[1] == 0x05 && t->history[2] == 0x2f) {
		return MIFARE_PLUS;
	}
	if (t->sak == 0x20 && t->history_length == 1 && t->history[0] == 0x80) {
		pthread_mutex_lock(&calls);
		if (exchange(t, ALL(get_version), a, sizeof(a), 1000, &got) == NFC_OK && got >= 9 && a[got - 2] == 0x91 && a[got - 1] == 0xaf) {
			kind = (a[1] & 0xf) == 2 ? MIFARE_PLUS : MIFARE_DESFIRE;
		}
		pthread_mutex_unlock(&calls);
	}
	return kind;
}

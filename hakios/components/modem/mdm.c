#define __STDC_WANT_LIB_EXT1__ 1
/* mdm SECONDS [CHANNEL:HEX ...]: sends frames to the Pixel's modem through modemd, prints what comes back.
 * mdm sim: the state of the card in both slots, without its numbers.
 * mdm pin SLOT: the card's code from standard input (never shown), sent once, and only if the card asks for it and has
 * all 3 tries left.
 * CHANNEL:HEX as is; or CHANNEL=ID[:HEX] for a request with Samsung's 12-byte header (0, 0, id, size, token). */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

static double
now(void)
{
	struct timeval t;

	gettimeofday(&t, NULL);
	return t.tv_sec + t.tv_usec / 1e6;
}

/* the answer to one request; its size, 0 if none came */
static ssize_t
answer(int fd, unsigned slot, unsigned id, const uint8_t *data, size_t n, uint8_t *out, size_t max, double wait)
{
	static uint32_t token = 0x5100;
	uint8_t b[2048] = { (uint8_t)(244 + slot) }, *m = b + 4;
	uint16_t size = (uint16_t)(12 + n), t = (uint16_t)id;
	double end = now() + wait;

	token++;
	memcpy(m + 2, &t, 2);
	memcpy(m + 4, &size, 2);
	memcpy(m + 6, &token, 4);
	memcpy(m + 12, data, n);
	if (write(fd, b, 4 + size) != 4 + size) {
		return 0;
	}
	memset_s(b, sizeof(b), 0, sizeof(b));
	while (now() < end) {
		ssize_t got = recv(fd, out, max, 0);

		if (got >= 16 && out[0] == 244 + slot && out[4] == 1 && memcmp(out + 6, &t, 2) == 0 && memcmp(out + 10, &token, 4) == 0) {
			return got - 4;
		}
		if (got < 0) {
			usleep(3000);
		}
	}
	return 0;
}

/* A card's status, from +12: card (0 none, 1 there), its common PIN's state, count; then 63 bytes for each
 * application: kind, state (2 PIN, 3 PUK, 4 locked, 5 ready), 0, AID's length, AID[16], label's length, label[32], ... at 57 the PIN's
 * state, at 59 its tries left */
static int
card(int fd, unsigned slot, uint8_t *m)
{
	uint8_t b[2048];
	ssize_t n = answer(fd, slot, 0x200, NULL, 0, b, sizeof(b), 3);

	if (n < 15) {
		printf("slot %u: no answer\n", slot);
		return -1;
	}
	memcpy(m, b + 4, (size_t)n);
	printf("slot %u: card %u, %u applications\n", slot, m[12], m[14]);
	for (int i = 0; i < m[14] && 15 + 63 * (i + 1) <= n; i++) {
		const uint8_t *a = m + 15 + 63 * i;

		printf("  kind %u, state %u, PIN state %u, tries left %u\n", a[0], a[1], a[57], a[59]);
	}
	return m[14];
}

static int
pin(int fd, unsigned slot)
{
	uint8_t m[2048], b[2048], code[26] = { 0 };
	char line[32] = { 0 };
	size_t n;
	int result;

	if (fgets(line, sizeof(line), stdin) == NULL || (n = strspn(line, "0123456789")) < 4 || n > 8 || card(fd, slot, m) < 1) {
		printf("no card, or no code of 4 to 8 digits\n");
		return 1;
	}
	if (m[15 + 1] != 2 || m[15 + 59] != 3) {
		printf("not sent: the card asks for no PIN, or has not all 3 tries left\n");
		return 1;
	}
	code[0] = (uint8_t)n;
	memcpy(code + 1, line, n);
	code[9] = m[15 + 3] <= 16 ? m[15 + 3] : 0;
	memcpy(code + 10, m + 15 + 4, code[9]);
	n = (size_t)answer(fd, slot, 0x201, code, sizeof(code), b, sizeof(b), 10);
	memset_s(code, sizeof(code), 0, sizeof(code));
	memset_s(line, sizeof(line), 0, sizeof(line));
	result = n >= 12 ? b[4 + 10] | b[4 + 11] << 8 : -1;
	printf("PIN sent: %s (%d)\n", result == 0 ? "accepted" : result < 0 ? "no answer" : "refused", result);
	sleep(2);
	card(fd, slot, m);
	return result != 0;
}

int
main(int argc, char **argv)
{
	int fd = socket(AF_UNIX, SOCK_DGRAM, 0), size = 1 << 18, show = getenv("ALL") ? 4096 : 48;
	double start = now(), end = start + (argc > 1 ? atof(argv[1]) : 1);
	uint8_t b[4096];
	uint32_t token = (uint32_t)time(NULL) & 0xffffff;

	struct sockaddr_un me = { .sun_family = AF_UNIX }, to = { .sun_family = AF_UNIX, .sun_path = "/private/var/run/modemd.sock" };

	snprintf(me.sun_path, sizeof(me.sun_path), "/private/var/run/mdm.%d", getpid());
	setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size));
	fcntl(fd, F_SETFL, O_NONBLOCK);
	if (bind(fd, (struct sockaddr *)&me, sizeof(me)) != 0 || connect(fd, (struct sockaddr *)&to, sizeof(to)) != 0) {
		perror("modemd");
		unlink(me.sun_path);
		return 1;
	}
	send(fd, "", 0, 0);
	if (argc > 1 && (strcmp(argv[1], "sim") == 0 || strcmp(argv[1], "pin") == 0)) {
		int error = 0;

		if (argv[1][0] == 'p') {
			error = pin(fd, argc > 2 && argv[2][0] == '2' ? 2 : 1);
		} else {
			card(fd, 1, b);
			card(fd, 2, b);
		}
		unlink(me.sun_path);
		return error;
	}
	for (int i = 2; i < argc; i++) {
		char *s;
		size_t n = 4;
		unsigned channel = strtoul(argv[i], &s, 0), id = 0;

		memset(b, 0, sizeof(b));
		b[0] = channel;
		if (*s == '=') {
			id = strtoul(s + 1, &s, 16);
			n = 16;
		}
		if (*s == ':') {
			s++;
		}
		for (unsigned v; n < 2000 && sscanf(s, "%2x", &v) == 1; s += 2) {
			b[n++] = v;
		}
		if (id) {
			uint16_t size = n - 4, t = id;

			memcpy(b + 6, &t, 2);
			memcpy(b + 8, &size, 2);
			token++;
			memcpy(b + 10, &token, 4);
		}
		printf("> %u id %x, %zu bytes: %s\n", channel, id, n - 4, write(fd, b, n) == (ssize_t)n ? "sent" : strerror(errno));
	}
	while (now() < end) {
		ssize_t n;

		n = read(fd, b, sizeof(b));
		if (n < 0) {
			if (errno != EAGAIN) {
				perror("read");
				break;
			}
			usleep(5000);
			continue;
		}
		printf("%6.2f < %u cfg %02x%02x, %zd:", now() - start, b[0], b[3], b[2], n - 4);
		for (int i = 4; i < n && i < 4 + show; i++) {
			printf("%s%02x", (i & 3) ? "" : " ", b[i]);
		}
		printf("%s\n", n > 4 + show ? " ..." : "");
	}
	unlink(me.sun_path);
	return 0;
}

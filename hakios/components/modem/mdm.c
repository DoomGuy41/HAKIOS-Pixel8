/* mdm SECONDS [CHANNEL:HEX ...]: sends frames to the Pixel's modem (/dev/hakios-modem), prints what comes back.
 * CHANNEL:HEX as is; or CHANNEL=ID[:HEX] for a request with Samsung's 12-byte header (0, 0, id, size, token). */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <unistd.h>

static double
now(void)
{
	struct timeval t;

	gettimeofday(&t, NULL);
	return t.tv_sec + t.tv_usec / 1e6;
}

int
main(int argc, char **argv)
{
	int fd = open("/dev/hakios-modem", O_RDWR | O_NONBLOCK), show = getenv("ALL") ? 4096 : 48;
	double start = now(), end = start + (argc > 1 ? atof(argv[1]) : 1);
	uint8_t b[4096];
	uint32_t token = (uint32_t)time(NULL) & 0xffffff;

	if (fd < 0) {
		perror("/dev/hakios-modem");
		return 1;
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
		struct pollfd p = { fd, POLLIN, 0 };
		ssize_t n;

		n = read(fd, b, sizeof(b));
		if (n < 0) {
			if (errno != EAGAIN) {
				perror("read");
				return 1;
			}
			(void)p;
			usleep(5000);
			continue;
		}
		printf("%6.2f < %u cfg %02x%02x, %zd:", now() - start, b[0], b[3], b[2], n - 4);
		for (int i = 4; i < n && i < 4 + show; i++) {
			printf("%s%02x", (i & 3) ? "" : " ", b[i]);
		}
		printf("%s\n", n > 4 + show ? " ..." : "");
	}
	return 0;
}

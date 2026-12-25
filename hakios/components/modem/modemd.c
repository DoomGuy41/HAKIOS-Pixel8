/* modemd: the Pixel modem's daemon. It starts the modem (kern.hakios.modem_step), answers its file service (channel 41:
 * the modem keeps its settings, "NV", in the phone's files) and passes the other frames on: a program sends a datagram to
 * SOCKET from a path of its own and gets every frame from then on until it goes (mdm.c).
 *
 * The files are our own copies in DIR; the partition they came from is never touched. The first state of each is kept as
 * NAME.first, and a write replaces the whole file at its end. The modem also opens files by path: the operators'
 * settings, which it reads from DIR/carrierconfig; nothing else can be opened, and only for reading. */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#define DIR     "/private/var/hakios/modem/"
#define SOCKET  "/private/var/run/modemd.sock"
#define CH_RFS  41
#define PIECE   2012u
#define CLIENTS 4

enum { READ = 1, WRITE, STATUS, OPEN, CLOSE, REQUEST, UNPROTECT, PROTECT };
struct __attribute__((packed)) rfs { uint16_t command, number; uint32_t length, w[4]; uint8_t data[PIECE + 32]; };

static const char *const names[] = { NULL, "nv_normal.bin", "nv_user.bin", "nv_protected.bin" };
static int device, sock;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;        /* clients */
static struct sockaddr_un clients[CLIENTS];
static struct { int kind, fd; uint32_t file, at, left; uint16_t number; char path[128], new[128]; } io = { .fd = -1 };

static void __attribute__((format(printf, 1, 2)))
say(const char *format, ...)
{
	time_t t = time(NULL);
	char when[32];
	va_list ap;

	strftime(when, sizeof(when), "%m-%d %H:%M:%S", localtime(&t));
	printf("%s ", when);
	va_start(ap, format);
	vprintf(format, ap);
	va_end(ap);
	printf("\n");
	fflush(stdout);
}

static bool
frame_send(uint8_t channel, const void *data, size_t n)
{
	uint8_t f[4 + 2048] = { channel };

	if (n > 2036) {
		return false;
	}
	memcpy(f + 4, data, n);
	for (int i = 0; i < 2000; i++) {
		if (write(device, f, n + 4) == (ssize_t)(n + 4)) {
			return true;
		}
		if (errno != EAGAIN) {
			break;
		}
		usleep(1000);
	}
	say("frame for channel %u: %s", channel, strerror(errno));
	return false;
}

static void
rfs_send(int command, uint16_t number, uint32_t length, uint32_t a, uint32_t b, uint32_t c, const void *data, uint32_t n)
{
	struct rfs r = { .command = (uint16_t)command, .number = number, .length = length, .w = { a, b, c } };

	if (n) {
		memcpy(&r.w[3], data, n);
	}
	frame_send(CH_RFS, &r, 8 + length);
}

/* 0 well, 3 not read, 4 not written, 6 not understood */
static void
rfs_status(uint16_t number, uint32_t status, uint32_t file)
{
	rfs_send(STATUS, number, 8, status, file, 0, NULL, 0);
	if (status) {
		say("file %u: refused, %u (%s)", file, status, strerror(errno));
	}
}

static void
io_end(bool good)
{
	if (io.fd >= 0) {
		if (io.kind == WRITE) {
			good = good && fsync(io.fd) == 0;
		}
		close(io.fd);
		if (io.kind == WRITE) {
			if (!good || rename(io.new, io.path) != 0) {
				unlink(io.new);
			}
		}
	}
	io.fd = -1;
	io.kind = 0;
}

static bool
copy(const char *from, const char *to)
{
	int a = open(from, O_RDONLY), b = open(to, O_RDWR | O_CREAT | O_TRUNC, 0600);
	static char buf[65536];
	bool good = a >= 0 && b >= 0;
	ssize_t n;

	while (good && (n = read(a, buf, sizeof(buf))) != 0) {
		good = n > 0 && write(b, buf, (size_t)n) == n;
	}
	good = good && fsync(b) == 0;
	close(a);
	close(b);
	return good;
}

/* files opened by path, by the number the modem gave them */
#define FILES 8
static struct opened { uint32_t file, at, left; int fd; uint16_t number; } opened[FILES];

static struct opened *
opened_find(uint32_t file)
{
	for (int i = 0; file && i < FILES; i++) {
		if (opened[i].file == file) {
			return &opened[i];
		}
	}
	return NULL;
}

static void
opened_close(struct opened *o)
{
	close(o->fd);
	o->file = 0;
}

/* file, unknown, path, flags of Linux */
static void
path_open(const struct rfs *r)
{
	static const char root[] = "carrierconfig/";
	const char *path = (const char *)&r->w[2], *name;
	uint32_t file = r->w[0], flags = 2;
	struct opened *o = opened_find(file);
	char real[320];
	struct stat st;

	if (r->length >= 0x10c) {
		memcpy(&flags, (const uint8_t *)r->w + 0x108, sizeof(flags));
	}
	if (file <= 3 || r->length <= 8 || strnlen(path, r->length - 8 < 256 ? r->length - 8 : 256) == (r->length - 8 < 256 ? r->length - 8 : 256) ||
	    (name = strstr(path, root)) == NULL || strstr(name, "..") || (flags & 3) != 0) {
		say("file %u by path: refused (flags %x)", file, flags);
		rfs_status(r->number, 1, file);
		return;
	}
	if (o) {
		opened_close(o);
	}
	for (int i = 0; i < FILES && !o; i++) {
		o = opened[i].file ? NULL : &opened[i];
	}
	snprintf(real, sizeof(real), DIR "%s", name);
	if (!o || (o->fd = open(real, O_RDONLY | O_NOFOLLOW)) < 0) {
		say("%s: %s", name, o ? strerror(errno) : "too many open");
		rfs_status(r->number, 1, file);
		return;
	}
	if (fstat(o->fd, &st) != 0 || !S_ISREG(st.st_mode)) {
		close(o->fd);
		rfs_status(r->number, 1, file);
		return;
	}
	o->file = file;
	o->at = o->left = 0;
	say("%s: open, %lld bytes", name, (long long)st.st_size);
	/* the size stands behind the 8 bytes that Android's service counts */
	struct rfs a = { .command = STATUS, .number = r->number, .length = 8, .w = { 0, file, (uint32_t)st.st_size } };
	frame_send(CH_RFS, &a, 20);
}

static void
path_give(struct opened *o)
{
	uint8_t data[PIECE];
	ssize_t n = pread(o->fd, data, o->left < PIECE ? o->left : PIECE, o->at);

	if (n <= 0) {
		o->left = 0;
		rfs_status(o->number, n == 0 ? 8 : 3, o->file);         /* 8: the file's end */
		return;
	}
	rfs_send(READ, o->number, 12 + (uint32_t)n, o->file, o->at, (uint32_t)n, data, (uint32_t)n);
	o->at += (uint32_t)n;
	o->left -= (uint32_t)n;
}

static void
piece_ask(void)
{
	rfs_send(WRITE, io.number, 12, io.file, io.at, io.left < PIECE ? io.left : PIECE, NULL, 0);
}

static void
piece_give(void)
{
	uint8_t data[PIECE];
	uint32_t n = io.left < PIECE ? io.left : PIECE;

	if (pread(io.fd, data, n, io.at) != (ssize_t)n) {
		rfs_status(io.number, 3, io.file);
		io_end(false);
		return;
	}
	rfs_send(READ, io.number, 12 + n, io.file, io.at, n, data, n);
	io.at += n;
	io.left -= n;
}

static void
request(const struct rfs *r)
{
	uint32_t file = r->w[0];
	char first[128];
	struct stat st;
	struct opened *o = opened_find(file);

	if (o) {
		if (r->w[3] != 1) {
			rfs_status(r->number, 7, file);
			return;
		}
		if (r->w[1] != UINT32_MAX) {
			o->at = r->w[1];
		}
		o->number = r->number;
		o->left = r->w[2];
		path_give(o);
		return;
	}
	io_end(false);
	if (file < 1 || file > 3 || (r->w[3] != 1 && r->w[3] != 2)) {
		rfs_status(r->number, 6, file);
		return;
	}
	snprintf(io.path, sizeof(io.path), DIR "%s", names[file]);
	snprintf(io.new, sizeof(io.new), "%s.new", io.path);
	snprintf(first, sizeof(first), "%s.first", io.path);
	if (stat(io.path, &st) != 0 || (uint64_t)r->w[1] + r->w[2] > (uint64_t)st.st_size || r->w[2] == 0) {
		say("file %u: %u bytes from %u asked, it has %lld", file, r->w[2], r->w[1], (long long)st.st_size);
		rfs_status(r->number, 6, file);
		return;
	}
	io.kind = r->w[3] == 1 ? READ : WRITE;
	io.file = file;
	io.at = r->w[1];
	io.left = r->w[2];
	io.number = r->number;
	if (io.kind == WRITE) {
		if ((access(first, F_OK) != 0 && !copy(io.path, first)) || !copy(io.path, io.new)) {
			io.kind = 0;
			unlink(io.new);
			rfs_status(r->number, 4, file);
			return;
		}
	}
	io.fd = open(io.kind == READ ? io.path : io.new, io.kind == READ ? O_RDONLY : O_RDWR);
	say("%s: the modem %s %u bytes from %u", names[file], io.kind == READ ? "reads" : "writes", io.left, io.at);
	if (io.fd < 0) {
		rfs_status(r->number, io.kind == READ ? 3 : 4, file);
		io_end(false);
	} else if (io.kind == READ) {
		piece_give();
	} else {
		piece_ask();
	}
}

static void
rfs(const struct rfs *r, size_t n)
{
	if (n < 8 || r->length > n - 8 || (r->command != READ && r->length < 4)) {
		say("file service: %zu bytes, not a message", n);
		return;
	}
	switch (r->command) {
	case UNPROTECT:
	case PROTECT:
	case CLOSE:
		if (r->command == CLOSE && opened_find(r->w[0])) {
			opened_close(opened_find(r->w[0]));
		}
		rfs_status(r->number, 0, r->w[0]);
		break;
	case OPEN:
		if (r->w[0] > 3) {
			path_open(r);
			break;
		}
		rfs_status(r->number, r->w[0] >= 1 && r->w[0] <= 3 ? 0 : 6, r->w[0]);
		break;
	case REQUEST:
		if (r->length >= 16) {
			request(r);
		}
		break;
	case READ:                      /* what we gave has come: status, file */
		if (r->length >= 8 && opened_find(r->w[1])) {
			struct opened *o = opened_find(r->w[1]);

			if (r->w[0] == 0 && o->left) {
				path_give(o);
			} else if (r->w[0] == 0) {
				rfs_status(o->number, 0, o->file);
			}
			break;
		}
		if (io.kind == READ) {
			if (r->w[0] != 0) {
				io_end(false);
			} else if (io.left) {
				piece_give();
			} else {
				rfs_status(io.number, 0, io.file);
				io_end(true);
			}
		}
		break;
	case WRITE: {                   /* status, file, size, data */
		uint32_t size = r->w[2];

		if (io.kind != WRITE || r->length < 12 || r->w[0] != 0 || r->w[1] != io.file || size == 0 || size > io.left || size > r->length - 12 ||
		    pwrite(io.fd, &r->w[3], size, io.at) != (ssize_t)size) {
			say("file service: a write that does not fit (status %u, file %u, %u bytes)", r->w[0], r->w[1], size);
			rfs_status(r->number, 4, r->w[1]);
			io_end(false);
			break;
		}
		io.at += size;
		io.left -= size;
		if (io.left) {
			piece_ask();
		} else {
			uint16_t number = io.number;
			uint32_t file = io.file;

			io_end(true);
			rfs_status(number, 0, file);
			say("%s: written", names[file]);
		}
		break;
	}
	case STATUS:
		break;
	default:
		say("file service: command %u not known", r->command);
	}
}

static bool
modem_start(void)
{
	int step = 0, want = 10;
	size_t n = sizeof(step);

	sysctlbyname("kern.hakios.modem_step", &step, &n, NULL, 0);
	if (step == 10) {
		return true;
	}
	return sysctlbyname("kern.hakios.modem_step", NULL, NULL, &want, sizeof(want)) == 0;
}

/* what programs send */
static void *
programs(void *arg)
{
	static uint8_t b[4096];

	for (;;) {
		struct sockaddr_un from = { 0 };
		socklen_t len = sizeof(from);
		ssize_t n = recvfrom(sock, b, sizeof(b), 0, (struct sockaddr *)&from, &len);
		int free = -1, i;

		if (n < 0) {
			if (errno != EINTR) {
				say(SOCKET ": %s", strerror(errno));
				sleep(1);
			}
			continue;
		}
		if (from.sun_path[0]) {
			from.sun_len = (uint8_t)len;
			pthread_mutex_lock(&lock);
			for (i = 0; i < CLIENTS; i++) {
				if (clients[i].sun_len && strcmp(clients[i].sun_path, from.sun_path) == 0) {
					break;
				}
				free = clients[i].sun_len ? free : i;
			}
			if (i == CLIENTS && free >= 0) {
				clients[free] = from;
			}
			pthread_mutex_unlock(&lock);
		}
		if (n > 4 && b[0] != CH_RFS && write(device, b, (size_t)n) != n) {
			say("a frame for channel %u: %s", b[0], strerror(errno));
		}
	}
	return arg;
}

/* what the modem sends */
static void
serve(void)
{
	static uint8_t b[4096];
	ssize_t n;

	while ((n = read(device, b, sizeof(b))) >= 4 || (n < 0 && errno == EINTR)) {
		if (n < 0) {
			continue;
		}
		if (b[0] == CH_RFS) {
			rfs((const struct rfs *)(const void *)(b + 4), (size_t)n - 4);
			continue;
		}
		pthread_mutex_lock(&lock);
		for (int i = 0; i < CLIENTS; i++) {
			if (clients[i].sun_len && sendto(sock, b, (size_t)n, MSG_DONTWAIT, (struct sockaddr *)&clients[i], clients[i].sun_len) < 0 &&
			    errno != ENOBUFS && errno != EAGAIN) {
				memset(&clients[i], 0, sizeof(clients[i]));     /* it is gone */
			}
		}
		pthread_mutex_unlock(&lock);
	}
	say("the modem is gone: %s", n < 0 ? strerror(errno) : "nothing read");
}

int
main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = SOCKET };
	int size = 1 << 18;
	pthread_t thread;

	signal(SIGPIPE, SIG_IGN);
	umask(077);
	if (!modem_start()) {
		say("the modem does not start (sysctl kern.hakios.modem)");
		return 1;
	}
	if ((device = open("/dev/hakios-modem", O_RDWR)) < 0) {
		say("/dev/hakios-modem: %s", strerror(errno));
		return 1;
	}
	unlink(SOCKET);
	sock = socket(AF_UNIX, SOCK_DGRAM, 0);
	setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &size, sizeof(size));
	setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size));
	if (bind(sock, (struct sockaddr *)&a, sizeof(a)) != 0) {
		say(SOCKET ": %s", strerror(errno));
		return 1;
	}
	if (pthread_create(&thread, NULL, programs, NULL) != 0) {
		return 1;
	}
	say("ready");
	serve();
	unlink(SOCKET);
	return 1;
}

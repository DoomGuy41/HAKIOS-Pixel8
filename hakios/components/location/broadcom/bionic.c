/*
 * Android's libc, as far as Broadcom's GNSS software uses it, on Darwin's (hgnss.c). Most functions are the same and go
 * straight through; here are the ones that are not: other numbers (errno, flags, signals, clocks), other structures (stat,
 * dirent, pthread's), the way variable arguments are passed, and the paths (/vendor and /data live under `root`, the chip
 * is /dev/hakios-gnss). No network: positions need none, and what helps the receiver is given to it by hgnss.c.
 */
#include <arpa/inet.h>
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <libgen.h>
#include <locale.h>
#include <mach/mach_time.h>
#include <math.h>
#include <netdb.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include <wchar.h>
#include <wctype.h>
#include <xlocale.h>
#include <zlib.h>

#include "hgnss.h"

/* ---- errno ---- */
static const struct { uint8_t darwin, linux_; } errors[] = {
	{ EDEADLK, 35 }, { EAGAIN, 11 }, { EINPROGRESS, 115 }, { EALREADY, 114 }, { ENOTSOCK, 88 }, { EDESTADDRREQ, 89 },
	{ EMSGSIZE, 90 }, { EPROTOTYPE, 91 }, { ENOPROTOOPT, 92 }, { EPROTONOSUPPORT, 93 }, { ENOTSUP, 95 }, { EAFNOSUPPORT, 97 },
	{ EADDRINUSE, 98 }, { EADDRNOTAVAIL, 99 }, { ENETDOWN, 100 }, { ENETUNREACH, 101 }, { ENETRESET, 102 },
	{ ECONNABORTED, 103 }, { ECONNRESET, 104 }, { ENOBUFS, 105 }, { EISCONN, 106 }, { ENOTCONN, 107 }, { ESHUTDOWN, 108 },
	{ ETIMEDOUT, 110 }, { ECONNREFUSED, 111 }, { ELOOP, 40 }, { ENAMETOOLONG, 36 }, { EHOSTUNREACH, 113 }, { ENOTEMPTY, 39 },
	{ ENOLCK, 37 }, { ENOSYS, 38 }, { EOVERFLOW, 75 }, { ECANCELED, 125 }, { EILSEQ, 84 }, { EOPNOTSUPP, 95 },
};
static __thread int linux_errno;

static int
to_linux(int e)
{
	for (unsigned i = 0; i < sizeof(errors) / sizeof(errors[0]); i++) {
		if (errors[i].darwin == e) {
			return errors[i].linux_;
		}
	}
	return e;
}

static int
to_darwin(int e)
{
	for (unsigned i = 0; i < sizeof(errors) / sizeof(errors[0]); i++) {
		if (errors[i].linux_ == e) {
			return errors[i].darwin;
		}
	}
	return e;
}

static int *b_errno(void) { return &linux_errno; }
#define SET(call) ({ __typeof__(call) r_ = (call); if (r_ == (__typeof__(r_)) -1) linux_errno = to_linux(errno); r_; })
#define SETP(call) ({ __typeof__(call) r_ = (call); if (r_ == NULL) linux_errno = to_linux(errno); r_; })
#define SETN(call) ({ errno = 0; __typeof__(call) r_ = (call); if (errno != 0) linux_errno = to_linux(errno); r_; })
static char *b_strerror(int e) { return strerror(to_darwin(e)); }
static char *b_strerror_r(int e, char *b, size_t n) { strerror_r(to_darwin(e), b, n); return b; }

/* ---- variable arguments: Android passes them as fixed ones, in registers first; Darwin all on the stack, 8 bytes each ---- */
struct va { uint64_t *stack; uint8_t *gr_top, *vr_top; int gr_offs, vr_offs; };
struct regs { double q[16]; uint64_t x[8]; uint64_t fp, lr; uint64_t stack[]; };

static struct va
va_of(struct regs *r, int named)
{
	return (struct va){ r->stack, (uint8_t *)&r->x[8], (uint8_t *)&r->q[16], -8 * (8 - named), -128 };
}

static uint64_t
va_word(struct va *v)
{
	uint64_t w;

	if (v->gr_offs < 0) {
		w = *(uint64_t *)(void *)(v->gr_top + v->gr_offs);
		v->gr_offs += 8;
		return w;
	}
	return *v->stack++;
}

static uint64_t
va_real(struct va *v)
{
	if (v->vr_offs < 0) {
		uint64_t w = *(uint64_t *)(void *)(v->vr_top + v->vr_offs);
		v->vr_offs += 16;
		return w;
	}
	return *v->stack++;
}

static double
from_quad(uint64_t low, uint64_t high)
{
	int e = (int)((high >> 48) & 0x7fff);
	double m = ldexp((double)((1ull << 48) | (high & 0xffffffffffffull)), -48) + ldexp((double)(low >> 11), -101);

	if (e == 0) {
		m = 0;
	} else if (e == 0x7fff) {
		m = (high & 0xffffffffffffull) || low ? NAN : INFINITY;
	} else {
		m = ldexp(m, e - 16383);
	}
	return (high >> 63) ? -m : m;
}

typedef __attribute__((neon_vector_type(2))) uint64_t quad;

static quad
to_quad(double d)
{
	union { double d; uint64_t u; } v = { d };
	uint64_t sign = v.u >> 63, m = v.u & 0xfffffffffffffull;
	int e = (int)((v.u >> 52) & 0x7ff);

	if (e == 0) {
		return (quad){ 0, sign << 63 };         /* (denormals too) */
	}
	e = e == 0x7ff ? 0x7fff : e - 1023 + 16383;
	return (quad){ m << 60, (sign << 63) | ((uint64_t)e << 48) | (m >> 4) };
}

#define MOST 64
static void
arguments(const char *f, struct va v, uint64_t *slot)
{
	int n = 0;

	for (; *f != 0 && n < MOST - 3; f++) {
		bool quad_ = false;

		if (*f != '%') {
			continue;
		}
		for (f++; *f != 0 && strchr("-+ #0'123456789.*hljztqL", *f) != NULL; f++) {
			if (*f == '*') {
				slot[n++] = va_word(&v);
			}
			quad_ |= *f == 'L';
		}
		if (*f == 0) {
			break;
		}
		if (*f == '%' || *f == 'm') {
			continue;
		}
		if (strchr("aAeEfFgG", *f) == NULL) {
			slot[n++] = va_word(&v);
		} else if (!quad_) {
			slot[n++] = va_real(&v);
		} else {
			uint64_t low, high;
			double d;

			if (v.vr_offs < 0) {
				memcpy(&low, v.vr_top + v.vr_offs, 8);
				memcpy(&high, v.vr_top + v.vr_offs + 8, 8);
				v.vr_offs += 16;
			} else {
				v.stack = (uint64_t *)(((uintptr_t)v.stack + 15) & ~15ull);
				low = *v.stack++;
				high = *v.stack++;
			}
			d = from_quad(low, high);
			memcpy(&slot[n++], &d, 8);
		}
	}
}

static void
pointers(struct va v, uint64_t *slot)
{
	for (int i = 0; i < 24; i++) {
		slot[i] = va_word(&v);
	}
}

static int
print(char *to, size_t size, const char *f, struct va v)
{
	uint64_t slot[MOST];

	arguments(f, v, slot);
	return vsnprintf(to, size, f, (va_list)(void *)slot);
}

static int
print_to(FILE *to, const char *f, struct va v)
{
	uint64_t slot[MOST];

	arguments(f, v, slot);
	return vfprintf(to, f, (va_list)(void *)slot);
}

/* NAME, entered with variable arguments: the registers in a struct regs, then f_NAME */
#define VARIADIC(name) \
	extern void v_##name(void); \
	__asm__(".globl _v_" #name "\n.p2align 2\n_v_" #name ":\n" \
	    "stp x29, x30, [sp, #-16]!\n mov x29, sp\n sub sp, sp, #192\n" \
	    "stp q0, q1, [sp]\n stp q2, q3, [sp, #32]\n stp q4, q5, [sp, #64]\n stp q6, q7, [sp, #96]\n" \
	    "stp x0, x1, [sp, #128]\n stp x2, x3, [sp, #144]\n stp x4, x5, [sp, #160]\n stp x6, x7, [sp, #176]\n" \
	    "mov x0, sp\n bl _f_" #name "\n mov sp, x29\n ldp x29, x30, [sp], #16\n ret\n"); \
	__attribute__((used)) long f_##name(struct regs *r); \
	long f_##name(struct regs *r)

VARIADIC(printf) { return print_to(stdout, (char *)r->x[0], va_of(r, 1)); }
VARIADIC(fprintf) { return print_to((FILE *)r->x[0], (char *)r->x[1], va_of(r, 2)); }
VARIADIC(snprintf) { return print((char *)r->x[0], r->x[1], (char *)r->x[2], va_of(r, 3)); }
VARIADIC(sscanf) { uint64_t s[24]; pointers(va_of(r, 2), s); return vsscanf((char *)r->x[0], (char *)r->x[1], (va_list)(void *)s); }
VARIADIC(fscanf) { uint64_t s[24]; pointers(va_of(r, 2), s); return vfscanf((FILE *)r->x[0], (char *)r->x[1], (va_list)(void *)s); }
VARIADIC(swprintf) { (void)r; return -1; }
VARIADIC(syslog) { (void)r; return 0; }
VARIADIC(verbose_abort)
{
	char line[512];
	print(line, sizeof(line), (char *)r->x[0], va_of(r, 1));
	say("C++ library: %s\n", line);
	abort();
}

static int log_line(const char *tag, const char *f, struct va v)
{
	char line[1200];

	print(line, sizeof(line), f, v);
	size_t n = strlen(line);
	while (n > 0 && line[n - 1] == '\n') {
		line[--n] = 0;
	}
	say("%s: %s\n", tag != NULL ? tag : "", line);
	return (int)n;
}
VARIADIC(log_print) { return log_line((char *)r->x[1], (char *)r->x[2], va_of(r, 3)); }
VARIADIC(log_buf_print) { return log_line((char *)r->x[2], (char *)r->x[3], va_of(r, 4)); }
static int b_log_vprint(int p, const char *tag, const char *f, struct va *v) { (void)p; return log_line(tag, f, *v); }
static int b_log_buf_write(int b, int p, const char *tag, const char *t) { (void)b; (void)p; say("%s: %s\n", tag ? tag : "", t); return 1; }
static int b_vsnprintf(char *to, size_t n, const char *f, struct va *v) { return print(to, n, f, *v); }
static int b_vsnprintf_chk(char *to, size_t n, int g, size_t m, const char *f, struct va *v) { (void)g; return print(to, n < m ? n : m, f, *v); }
static int b_vsprintf(char *to, const char *f, struct va *v) { return print(to, 65536, f, *v); }
static int b_vsprintf_chk(char *to, int g, size_t m, const char *f, struct va *v) { (void)g; return print(to, m < 65536 ? m : 65536, f, *v); }
static int b_vfprintf(FILE *to, const char *f, struct va *v) { return print_to(to, f, *v); }
static int b_vsscanf(const char *s, const char *f, struct va *v) { uint64_t a[24]; pointers(*v, a); return vsscanf(s, f, (va_list)(void *)a); }
static int b_vasprintf(char **to, const char *f, struct va *v)
{
	int n = print(NULL, 0, f, *v);
	return n >= 0 && (*to = malloc((size_t)n + 1)) != NULL ? print(*to, (size_t)n + 1, f, *v) : -1;
}

/* ---- paths and files ---- */
enum { PLAIN, CHIP, STANDBY, CONTROL };
static uint8_t kind[1024];

static const char *
place(const char *path, char *out, size_t size)
{
	static const struct { const char *from, *to; } where[] = {
		{ "/dev/ttyBCM", "/dev/hakios-gnss" }, { "/vendor/etc/gnss/", "%/" }, { "/vendor/firmware/", "%/" },
		{ "/data/vendor/gps", "%/data" }, { "/data/gps", "%/data" }, { "/sdcard", "%/data" }, { "/data/", "%/data/" },
	};

	if (path == NULL) {
		return NULL;
	}
	/* named pipes: in a RAM file system of their own (hgnss.c), the APFS here has none */
	const char *last = strrchr(path, '/');
	if (last != NULL && strncmp(path, "/data/", 6) == 0 &&
	    (strstr(last, ".pipe") != NULL || strcmp(last, "/glgpsctrl") == 0 || strcmp(last, "/nmea_out") == 0)) {
		snprintf(out, size, "%s/pipes%s", root, last);
		return out;
	}
	for (unsigned i = 0; i < sizeof(where) / sizeof(where[0]); i++) {
		size_t n = strlen(where[i].from);

		if (strncmp(path, where[i].from, n) == 0) {
			const char *to = where[i].to;

			snprintf(out, size, "%s%s%s", *to == '%' ? root : "", *to == '%' ? to + 1 : to, path + n);
			return out;
		}
	}
	return path;
}
#define AT(p) place((p), (char[1024]){ 0 }, 1024)

static void
standby(const void *data, size_t n)
{
	int value = n > 0 && *(const char *)data != '0';

	trace("nstandby %d\n", value);
	if (sysctlbyname("kern.hakios.gnss_nstandby", NULL, NULL, &value, sizeof(value)) != 0) {
		say("nstandby cannot be set: %s\n", strerror(errno));
	}
}

static int control_said[2] = { -1, -1 };

/* what lhd tells Android's driver (/dev/bbd_control): read here, and said when asked to */
static void *
control_reader(void *arg)
{
	int fd = (int)(intptr_t)arg;
	char line[512];
	ssize_t n;

	while ((n = read(fd, line, sizeof(line) - 1)) > 0) {
		line[n] = 0;
		trace("bbd_control: %s\n", line);
	}
	close(fd);
	return NULL;
}

static int
open_flags(int f)
{
	int d = f & 3;

	d |= f & 0x40 ? O_CREAT : 0;
	d |= f & 0x80 ? O_EXCL : 0;
	d |= f & 0x100 ? O_NOCTTY : 0;
	d |= f & 0x200 ? O_TRUNC : 0;
	d |= f & 0x400 ? O_APPEND : 0;
	d |= f & 0x800 ? O_NONBLOCK : 0;
	d |= f & 0x4000 ? O_DIRECTORY : 0;
	d |= f & 0x8000 ? O_NOFOLLOW : 0;
	d |= f & 0x80000 ? O_CLOEXEC : 0;
	return d;
}

static int
b_open(const char *path, int flags, int mode)
{
	const char *real = AT(path);
	int fd, k = PLAIN;

	if (strstr(path, "/nstandby") != NULL) {
		fd = open("/dev/null", O_RDWR);
		k = STANDBY;
	} else if (strcmp(path, "/dev/bbd_control") == 0) {
		pthread_t t;

		fd = -1;
		if (socketpair(AF_UNIX, SOCK_STREAM, 0, control_said) == 0) {
			fd = control_said[0];
			pthread_create(&t, NULL, control_reader, (void *)(intptr_t)control_said[1]);
			pthread_detach(t);
			k = CONTROL;
		}
	} else {
		fd = SET(open(real, open_flags(flags), mode));
		k = strcmp(path, "/dev/ttyBCM") == 0 ? CHIP : PLAIN;
	}
	trace("open %s (%#x) = %d%s%s\n", path, flags, fd, fd < 0 ? " " : "", fd < 0 ? strerror(errno) : "");
	if (fd >= 0 && fd < (int)sizeof(kind)) {
		kind[fd] = (uint8_t)k;
	}
	return fd;
}
static int b_open_2(const char *path, int flags) { return b_open(path, flags, 0); }
static int b_openat(int at, const char *path, int flags, int mode) { return *path == '/' ? b_open(path, flags, mode) : SET(openat(at, path, open_flags(flags), mode)); }
static int b_close(int fd) { if (fd >= 0 && fd < (int)sizeof(kind)) { kind[fd] = PLAIN; } return SET(close(fd)); }

static uint64_t chip_in, chip_out;
static ssize_t
b_read(int fd, void *to, size_t n)
{
	ssize_t r = SET(read(fd, to, n));

	if (r > 0 && fd < (int)sizeof(kind) && kind[fd] == CHIP) {
		if (tracing > 1 || (tracing && chip_in < 4096)) {
			say("chip -> %zd: %02x %02x %02x %02x...\n", r, ((uint8_t *)to)[0], ((uint8_t *)to)[1], ((uint8_t *)to)[2], ((uint8_t *)to)[3]);
		}
		chip_in += (uint64_t)r;
	}
	return r;
}

static ssize_t
b_write(int fd, const void *from, size_t n)
{
	if (fd >= 0 && fd < (int)sizeof(kind)) {
		if (kind[fd] == STANDBY) {
			standby(from, n);
			return (ssize_t)n;
		}
		if (kind[fd] == CHIP) {
			if (tracing > 1 || (tracing && chip_out < 4096)) {
				say("chip <- %zu: %02x %02x %02x %02x...\n", n, ((const uint8_t *)from)[0], n > 1 ? ((const uint8_t *)from)[1] : 0,
				    n > 2 ? ((const uint8_t *)from)[2] : 0, n > 3 ? ((const uint8_t *)from)[3] : 0);
			}
			chip_out += n;
		}
	}
	return SET(write(fd, from, n));
}
static ssize_t b_read_chk(int fd, void *to, size_t n, size_t m) { (void)m; return b_read(fd, to, n); }
static ssize_t b_write_chk(int fd, const void *from, size_t n, size_t m) { (void)m; return b_write(fd, from, n); }

static int standby_write(void *cookie, const char *data, int n) { (void)cookie; standby(data, (size_t)n); return n; }
static FILE *
b_fopen(const char *path, const char *mode)
{
	FILE *f;

	if (strstr(path, "/nstandby") != NULL) {
		return funopen(NULL, NULL, standby_write, NULL, NULL);
	}
	f = SETP(fopen(AT(path), mode));
	trace("fopen %s (%s) = %s\n", path, mode, f != NULL ? "yes" : strerror(errno));
	return f;
}

struct linux_stat {
	uint64_t dev, ino; uint32_t mode, nlink, uid, gid; uint64_t rdev, pad1; int64_t size; int32_t blksize, pad2; int64_t blocks;
	struct { int64_t s, ns; } atim, mtim, ctim; uint32_t unused[2];
};
static int
fill(int r, const struct stat *s, struct linux_stat *l)
{
	if (r != 0) {
		linux_errno = to_linux(errno);
		return -1;
	}
	*l = (struct linux_stat){ .dev = (uint64_t)s->st_dev, .ino = s->st_ino, .mode = s->st_mode, .nlink = s->st_nlink, .uid = s->st_uid,
		.gid = s->st_gid, .rdev = (uint64_t)s->st_rdev, .size = s->st_size, .blksize = s->st_blksize, .blocks = s->st_blocks,
		.atim = { s->st_atimespec.tv_sec, s->st_atimespec.tv_nsec }, .mtim = { s->st_mtimespec.tv_sec, s->st_mtimespec.tv_nsec },
		.ctim = { s->st_ctimespec.tv_sec, s->st_ctimespec.tv_nsec } };
	return 0;
}
static int b_stat(const char *p, struct linux_stat *l) { struct stat s; return fill(stat(AT(p), &s), &s, l); }
static int b_lstat(const char *p, struct linux_stat *l) { struct stat s; return fill(lstat(AT(p), &s), &s, l); }
static int b_fstat(int fd, struct linux_stat *l) { struct stat s; return fill(fstat(fd, &s), &s, l); }

struct linux_dirent { uint64_t ino; int64_t off; uint16_t reclen; uint8_t type; char name[256]; };
static struct linux_dirent *
b_readdir(DIR *d)
{
	static __thread struct linux_dirent l;
	struct dirent *e = readdir(d);

	if (e == NULL) {
		return NULL;
	}
	l.ino = e->d_ino;
	l.reclen = sizeof(l);
	l.type = e->d_type;
	strlcpy(l.name, e->d_name, sizeof(l.name));
	return &l;
}
static DIR *b_opendir(const char *p) { DIR *d = SETP(opendir(AT(p))); trace("opendir %s = %s\n", p, d ? "yes" : "no"); return d; }
static int b_access(const char *p, int m) { return SET(access(AT(p), m)); }
static int b_unlink(const char *p) { trace("unlink %s\n", p); return SET(unlink(AT(p))); }
static int b_remove(const char *p) { return SET(remove(AT(p))); }
static int b_rename(const char *a, const char *b) { return SET(rename(AT(a), AT(b))); }
static int b_mkdir(const char *p, uint32_t m) { return SET(mkdir(AT(p), (mode_t)m)); }
static int b_chmod(const char *p, uint32_t m) { return SET(chmod(AT(p), (mode_t)m)); }
static int b_mkfifo(const char *p, uint32_t m) { int r = SET(mkfifo(AT(p), (mode_t)m)); trace("mkfifo %s = %d\n", p, r); return r; }
static ssize_t b_readlink(const char *p, char *b, size_t n) { return SET(readlink(AT(p), b, n)); }
static ssize_t b_readlink_chk(const char *p, char *b, size_t n, size_t m) { (void)m; return b_readlink(p, b, n); }
static char *b_realpath(const char *p, char *o) { return SETP(realpath(AT(p), o)); }
static int b_umask_chk(uint32_t m) { return umask((mode_t)m); }
static int b_pipe(int *fd) { return SET(pipe(fd)); }
static int b_dup_fail(void) { linux_errno = 38; return -1; }

static int
b_fcntl(int fd, int command, uint64_t argument)
{
	int r;

	switch (command) {
	case 0: case 1: case 2:
		return SET(fcntl(fd, command, (int)argument));
	case 1030:
		return SET(fcntl(fd, F_DUPFD_CLOEXEC, (int)argument));
	case 3:
		if ((r = SET(fcntl(fd, F_GETFL))) >= 0) {
			r = (r & 3) | (r & O_NONBLOCK ? 0x800 : 0) | (r & O_APPEND ? 0x400 : 0);
		}
		return r;
	case 4:
		return SET(fcntl(fd, F_SETFL, open_flags((int)argument) & (O_NONBLOCK | O_APPEND)));
	case 5: case 6: case 7: {
		struct { int16_t type, whence; int64_t start, len; int32_t pid; } *l = (void *)argument;
		static const int16_t type[3] = { F_RDLCK, F_WRLCK, F_UNLCK };
		struct flock k = { .l_start = l->start, .l_len = l->len, .l_whence = l->whence, .l_type = type[l->type % 3] };

		return SET(fcntl(fd, command == 5 ? F_GETLK : command == 6 ? F_SETLK : F_SETLKW, &k));
	}
	}
	linux_errno = 22;
	return -1;
}

static int
b_ioctl(int fd, int command, uint64_t argument)
{
	if ((uint32_t)command == 0x541b) {
		return SET(ioctl(fd, FIONREAD, (int *)argument));
	}
	trace("ioctl %#x on %d\n", command, fd);
	linux_errno = 25;
	return -1;
}

static int b_select(int n, fd_set *r, fd_set *w, fd_set *e, struct timeval *t)
{
	struct timeval c;
	int k;

	if (t != NULL) {
		c.tv_sec = t->tv_sec;
		c.tv_usec = (int)*(int64_t *)(void *)((uint8_t *)t + 8);
	}
	k = SET(select(n, r, w, e, t != NULL ? &c : NULL));
	return k;
}
static void b_FD_SET_chk(int fd, uint64_t *s, size_t n) { if (fd >= 0 && (size_t)fd < n * 8) { s[fd / 64] |= 1ull << (fd % 64); } }
static int b_FD_ISSET_chk(int fd, const uint64_t *s, size_t n) { return fd >= 0 && (size_t)fd < n * 8 && ((s[fd / 64] >> (fd % 64)) & 1); }

static int b_tcget(int fd, uint8_t *t) { (void)fd; bzero(t, 36); return 0; }
static int b_zero(void) { return 0; }
static void *b_null(void) { return NULL; }
static int b_one(void) { return 1; }

static int
b_socket(int domain, int type, int protocol)
{
	int fd = -1;

	if (domain == AF_UNIX) {
		fd = SET(socket(AF_UNIX, type & 0xf, protocol));
		if (fd >= 0 && (type & 0x800)) {
			fcntl(fd, F_SETFL, O_NONBLOCK);
		}
	} else {
		linux_errno = 97;
	}
	trace("socket %d %#x = %d\n", domain, type, fd);
	return fd;
}

static int
b_connect(int fd, const uint8_t *address, uint32_t length)
{
	struct sockaddr_un u = { .sun_family = AF_UNIX };

	if (length < 3 || address[0] != AF_UNIX) {
		linux_errno = 97;
		return -1;
	}
	trace("connect %s\n", address + 2 + (address[2] == 0));
	strlcpy(u.sun_path, AT((const char *)address + 2 + (address[2] == 0)), sizeof(u.sun_path));
	u.sun_len = (uint8_t)SUN_LEN(&u);
	return SET(connect(fd, (struct sockaddr *)&u, sizeof(u)));
}
static int
b_getsockopt(int fd, int level, int option, void *value, uint32_t *length)
{
	if (level == 1 && option == 4) {
		int r = SET(getsockopt(fd, SOL_SOCKET, SO_ERROR, value, length));
		if (r == 0) {
			*(int *)value = to_linux(*(int *)value);
		}
		return r;
	}
	linux_errno = 92;
	return -1;
}
static int b_getaddrinfo(const char *n, const char *s, const void *h, void **r) { (void)s; (void)h; *r = NULL; trace("address of %s asked for\n", n); return 4; }

/* ---- time ---- */
static int
b_clock_gettime(int id, struct timespec *t)
{
	static const clockid_t ids[] = { CLOCK_REALTIME, CLOCK_UPTIME_RAW, CLOCK_PROCESS_CPUTIME_ID, CLOCK_THREAD_CPUTIME_ID, CLOCK_UPTIME_RAW,
		CLOCK_REALTIME, CLOCK_UPTIME_RAW, CLOCK_MONOTONIC_RAW };

	if (id < 0 || id > 7) {
		linux_errno = 22;
		return -1;
	}
	return SET(clock_gettime(ids[id], t));
}
static int64_t b_elapsed_ns(void) { return (int64_t)clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW); }
static int64_t b_elapsed_ms(void) { return b_elapsed_ns() / 1000000; }
static int
b_gettimeofday(int64_t *tv, void *tz)
{
	struct timeval t;

	(void)tz;
	gettimeofday(&t, NULL);
	tv[0] = t.tv_sec;
	tv[1] = t.tv_usec;
	return 0;
}

/* ---- threads: the state is behind a pointer in the caller's structure, made when first used (zero: not yet) ---- */
struct box { uint32_t first, pad; _Atomic(void *) real; };

static pthread_mutex_t *
mutex_of(struct box *b)
{
	pthread_mutex_t *m = atomic_load(&b->real), *mine;
	void *none = NULL;

	if (m != NULL) {
		return m;
	}
	pthread_mutexattr_t a;
	pthread_mutexattr_init(&a);
	pthread_mutexattr_settype(&a, (b->first & 0xc000) == 0x4000 ? PTHREAD_MUTEX_RECURSIVE : (b->first & 0xc000) == 0x8000 ?
	    PTHREAD_MUTEX_ERRORCHECK : PTHREAD_MUTEX_NORMAL);
	mine = malloc(sizeof(*mine));
	pthread_mutex_init(mine, &a);
	if (!atomic_compare_exchange_strong(&b->real, &none, mine)) {
		pthread_mutex_destroy(mine);
		free(mine);
		return none;
	}
	return mine;
}

static pthread_cond_t *
cond_of(struct box *b)
{
	pthread_cond_t *c = atomic_load(&b->real), *mine;
	void *none = NULL;

	if (c != NULL) {
		return c;
	}
	mine = malloc(sizeof(*mine));
	pthread_cond_init(mine, NULL);
	if (!atomic_compare_exchange_strong(&b->real, &none, mine)) {
		pthread_cond_destroy(mine);
		free(mine);
		return none;
	}
	return mine;
}

static int b_mutexattr_init(long *a) { *a = 0; return 0; }
static int b_mutexattr_settype(long *a, int type) { *a = type; return 0; }
static int
b_mutex_init(struct box *b, const long *a)
{
	bzero(b, 40);
	b->first = a != NULL && (*a & 3) == 1 ? 0x4000 : a != NULL && (*a & 3) == 2 ? 0x8000 : 0;
	return 0;
}
static int
b_mutex_destroy(struct box *b)
{
	pthread_mutex_t *m = atomic_exchange(&b->real, NULL);
	if (m != NULL) {
		pthread_mutex_destroy(m);
		free(m);
	}
	return 0;
}
static int b_mutex_lock(struct box *b) { return to_linux(pthread_mutex_lock(mutex_of(b))); }
static int b_mutex_trylock(struct box *b) { return to_linux(pthread_mutex_trylock(mutex_of(b))); }
static int b_mutex_unlock(struct box *b) { return to_linux(pthread_mutex_unlock(mutex_of(b))); }
static int b_cond_init(struct box *b, const void *a) { (void)a; bzero(b, 48); return 0; }
static int
b_cond_destroy(struct box *b)
{
	pthread_cond_t *c = atomic_exchange(&b->real, NULL);
	if (c != NULL) {
		pthread_cond_destroy(c);
		free(c);
	}
	return 0;
}
static int b_cond_signal(struct box *b) { return to_linux(pthread_cond_signal(cond_of(b))); }
static int b_cond_broadcast(struct box *b) { return to_linux(pthread_cond_broadcast(cond_of(b))); }
static int b_cond_wait(struct box *b, struct box *m) { return to_linux(pthread_cond_wait(cond_of(b), mutex_of(m))); }
static int b_cond_timedwait(struct box *b, struct box *m, const struct timespec *t) { return to_linux(pthread_cond_timedwait(cond_of(b), mutex_of(m), t)); }
static int
b_cond_clockwait(struct box *b, struct box *m, int clock, const struct timespec *t)
{
	struct timespec now, left = { 0, 0 };
	int64_t ns;

	b_clock_gettime(clock, &now);
	ns = (t->tv_sec - now.tv_sec) * 1000000000ll + t->tv_nsec - now.tv_nsec;
	if (ns > 0) {
		left.tv_sec = ns / 1000000000;
		left.tv_nsec = ns % 1000000000;
	}
	return to_linux(pthread_cond_timedwait_relative_np(cond_of(b), mutex_of(m), &left));
}
static int
b_once(_Atomic int *once, void (*run)(void))
{
	int none = 0;

	if (atomic_load(once) == 2) {
		return 0;
	}
	if (atomic_compare_exchange_strong(once, &none, 1)) {
		run();
		atomic_store(once, 2);
	} else {
		while (atomic_load(once) != 2) {
			usleep(100);
		}
	}
	return 0;
}
static int
b_key_create(int *key, void (*gone)(void *))
{
	pthread_key_t k;
	int r = pthread_key_create(&k, gone);

	*key = (int)k;
	return to_linux(r);
}
static int b_key_delete(int k) { return pthread_key_delete((pthread_key_t)k); }
static void *b_getspecific(int k) { return pthread_getspecific((pthread_key_t)k); }
static int b_setspecific(int k, const void *v) { return pthread_setspecific((pthread_key_t)k, v); }
static int b_attr_init(uint32_t *a) { bzero(a, 56); return 0; }
static int b_attr_setdetachstate(uint32_t *a, int d) { a[0] = d != 0; return 0; }
static int
b_create(pthread_t *t, const uint32_t *a, void *(*run)(void *), void *arg)
{
	pthread_attr_t d;
	int r;

	pthread_attr_init(&d);
	pthread_attr_setstacksize(&d, 2 << 20);
	pthread_attr_setdetachstate(&d, a != NULL && a[0] ? PTHREAD_CREATE_DETACHED : PTHREAD_CREATE_JOINABLE);
	r = pthread_create(t, &d, run, arg);
	pthread_attr_destroy(&d);
	return to_linux(r);
}
static int b_setname(pthread_t t, const char *n) { if (pthread_equal(t, pthread_self())) { pthread_setname_np(n); } return 0; }
static int b_gettid(void) { uint64_t id = 0; pthread_threadid_np(NULL, &id); return (int)id; }

/* ---- signals: the few that end a program; a crash is left to Darwin ---- */
struct linux_sigaction { int flags, pad; void (*handler)(int); uint64_t mask; void *restorer; };
static int
b_sigaction(int n, const struct linux_sigaction *new, struct linux_sigaction *old)
{
	if (old != NULL) {
		bzero(old, sizeof(*old));
	}
	if (new != NULL && (n == 1 || n == 2 || n == 13 || n == 15) && new->handler == SIG_IGN) {
		signal(n, SIG_IGN);
	}
	return 0;
}
static int b_sigemptyset(uint64_t *s) { *s = 0; return 0; }
static int b_sigaddset(uint64_t *s, int n) { *s |= 1ull << (n - 1); return 0; }

/* ---- the rest ---- */
static long
b_syscall(long n, uint64_t a, uint64_t b, uint64_t c)
{
	switch (n) {
	case 178:
		return b_gettid();
	case 98:                /* futex: wait (woken often enough) and wake */
		(void)a; (void)c;
		if ((b & 0x7f) == 0 || (b & 0x7f) == 9) {
			usleep(1000);
		}
		return 0;
	case 278:
		arc4random_buf((void *)a, b);
		return (long)b;
	}
	say("system call %ld\n", n);
	linux_errno = 38;
	return -1;
}
static long
b_sysconf(int n)
{
	switch (n) {
	case 39: case 40: return 16384;
	case 96: case 97: return sysconf(_SC_NPROCESSORS_ONLN);
	case 98: return sysconf(_SC_PHYS_PAGES);
	}
	return -1;
}
static uint64_t b_getauxval(uint64_t t) { return t == 6 ? 16384 : 0; }
static int b_property_get2(const char *n, char *v) { trace("property %s\n", n); *v = 0; return 0; }
static int b_property_get(const char *n, char *v, const char *d) { trace("property %s\n", n); strlcpy(v, d != NULL ? d : "", 92); return (int)strlen(v); }
static int b_cxa_atexit(void *f, void *a, void *d) { (void)f; (void)a; (void)d; return 0; }
extern void _tlv_atexit(void (*)(void *), void *);
static int b_thread_atexit(void (*f)(void *), void *o, void *d) { (void)d; _tlv_atexit(f, o); return 0; }
__attribute__((noreturn)) static void b_abort(void) { say("abort() from %p\n", __builtin_return_address(0)); abort(); }
__attribute__((noreturn)) static void b_exit(int n) { say("exit(%d)\n", n); fflush(NULL); _exit(n); }
__attribute__((noreturn)) static void b_stack(void) { say("a stack was overwritten, caller %p\n", __builtin_return_address(0)); abort(); }
__attribute__((noreturn)) static void b_assert2(const char *f, int l, const char *fn, const char *e) { say("%s:%d: %s: assertion \"%s\"\n", f, l, fn, e); abort(); }
__attribute__((noreturn)) static void b_assert(const char *f, int l, const char *e) { b_assert2(f, l, "", e); }
__attribute__((noreturn)) static void b_raise(void) { say("a C++ exception from %p\n", __builtin_return_address(0)); abort(); }
static void b_abort_message(const char *m) { say("abort message: %s\n", m); }
static int b_fork(void) { say("fork() refused\n"); linux_errno = 38; return -1; }
static void *b_dlsym(void *h, const char *n) { void *p = bionic_symbol(n); (void)h; trace("dlsym %s = %p\n", n, p); return p; }
static int b_register(void *f) { (void)f; return 0; }
/* Android's sensor service is not there: whoever keeps asking for it on a thread of its own waits for good */
static void *
b_wait_for_service(const char *name)
{
	trace("service %s asked for%s\n", name, pthread_main_np() ? " by the main thread" : "");
	while (!pthread_main_np()) {
		sleep(86400);
	}
	return NULL;
}
__attribute__((naked)) static void b_from_binder(void) { __asm__("stp xzr, xzr, [x8]\n ret\n"); }
static const char *sensor_descriptor = "android.frameworks.sensorservice.ISensorManager";
static uint64_t zeros[64];
static FILE *files[3];

/* the program's entry comes here: main is ours to call */
__attribute__((noreturn)) static void
b_libc_init(void *raw, void *onexit, int (*program)(int, char **, char **), void *arrays)
{
	static char *environment[] = { "PATH=/system/bin", NULL };

	(void)raw; (void)onexit; (void)arrays;
	b_exit(program(program_argc, program_argv, environment));
}

static size_t b_strlen_chk(const char *s, size_t n) { (void)n; return strlen(s); }
static char *b_strcpy_chk(char *d, const char *s, size_t n) { (void)n; return strcpy(d, s); }
static char *b_strcat_chk(char *d, const char *s, size_t n) { (void)n; return strcat(d, s); }
static char *b_strncat_chk(char *d, const char *s, size_t l, size_t n) { (void)n; return strncat(d, s, l); }
static char *b_strncpy_chk(char *d, const char *s, size_t l, size_t n) { (void)n; return strncpy(d, s, l); }
static char *b_strncpy_chk2(char *d, const char *s, size_t l, size_t n, size_t m) { (void)n; (void)m; return strncpy(d, s, l); }
static size_t b_strlcpy_chk(char *d, const char *s, size_t l, size_t n) { (void)n; return strlcpy(d, s, l); }
static char *b_strchr_chk(const char *s, int c, size_t n) { (void)n; return strchr(s, c); }
static char *b_strrchr_chk(const char *s, int c, size_t n) { (void)n; return strrchr(s, c); }
static void *b_memcpy_chk(void *d, const void *s, size_t l, size_t n) { (void)n; return memcpy(d, s, l); }
static void *b_memmove_chk(void *d, const void *s, size_t l, size_t n) { (void)n; return memmove(d, s, l); }
static void *b_memset_chk(void *d, int c, size_t l, size_t n) { (void)n; return memset(d, c, l); }
static size_t b_fwrite_chk(const void *b, size_t s, size_t c, FILE *f, size_t n) { (void)n; return fwrite(b, s, c, f); }
static void b_sincos(double x, double *s, double *c) { *s = sin(x); *c = cos(x); }
static void b_sincosf(float x, float *s, float *c) { *s = sinf(x); *c = cosf(x); }

static double b_strtod(const char *s, char **e) { return SETN(strtod(s, e)); }
static float b_strtof(const char *s, char **e) { return SETN(strtof(s, e)); }
static long b_strtol(const char *s, char **e, int b) { return SETN(strtol(s, e, b)); }
static unsigned long b_strtoul(const char *s, char **e, int b) { return SETN(strtoul(s, e, b)); }
static double b_strtod_l(const char *s, char **e, void *l) { (void)l; return b_strtod(s, e); }
static float b_strtof_l(const char *s, char **e, void *l) { (void)l; return b_strtof(s, e); }
static long b_strtol_l(const char *s, char **e, int b, void *l) { (void)l; return b_strtol(s, e, b); }
static unsigned long b_strtoul_l(const char *s, char **e, int b, void *l) { (void)l; return b_strtoul(s, e, b); }
static quad b_strtold(const char *s, char **e) { return to_quad(b_strtod(s, e)); }
static quad b_strtold_l(const char *s, char **e, void *l) { (void)l; return to_quad(b_strtod(s, e)); }
static quad b_wcstold(const wchar_t *s, wchar_t **e) { return to_quad(wcstod(s, e)); }

/* one byte, one character: the "C" locale is the only one */
static char *b_setlocale(int c, const char *l) { (void)c; (void)l; return "C"; }
static locale_t b_newlocale(int m, const char *n, locale_t b) { (void)m; (void)n; (void)b; return newlocale(LC_ALL_MASK, "C", NULL); }
static size_t b_mbrtowc(wchar_t *w, const char *s, size_t n, void *st) { (void)st; if (s == NULL) { return 0; } if (n == 0) { return (size_t)-2; } if (w) { *w = (uint8_t)*s; } return *s != 0; }
static size_t b_mbrlen(const char *s, size_t n, void *st) { return b_mbrtowc(NULL, s, n, st); }
static size_t b_wcrtomb(char *s, wchar_t w, void *st) { (void)st; if (s != NULL) { *s = (char)w; } return 1; }
static size_t b_mbsnrtowcs(wchar_t *d, const char **s, size_t n, size_t l, void *st)
{
	size_t i;
	(void)st;
	for (i = 0; i < n && (d == NULL || i < l); i++) {
		if (d != NULL) { d[i] = (uint8_t)(*s)[i]; }
		if ((*s)[i] == 0) { if (d != NULL) { *s = NULL; } return i; }
	}
	if (d != NULL) { *s += i; }
	return i;
}
static size_t b_mbsrtowcs(wchar_t *d, const char **s, size_t l, void *st) { return b_mbsnrtowcs(d, s, strlen(*s) + 1, l, st); }
static size_t b_wcsnrtombs(char *d, const wchar_t **s, size_t n, size_t l, void *st)
{
	size_t i;
	(void)st;
	for (i = 0; i < n && (d == NULL || i < l); i++) {
		if (d != NULL) { d[i] = (char)(*s)[i]; }
		if ((*s)[i] == 0) { if (d != NULL) { *s = NULL; } return i; }
	}
	if (d != NULL) { *s += i; }
	return i;
}
static size_t b_strftime_l(char *b, size_t n, const char *f, const struct tm *t, void *l) { (void)l; return strftime(b, n, f, t); }

#define SAME(n)         { #n, (void *)&n }
#define OURS(n)         { #n, (void *)&b_##n }
#define AS(n, f)        { #n, (void *)&f }
static const struct { const char *name; void *address; } table[] = {
	AS(__errno, b_errno), OURS(strerror), AS(__gnu_strerror_r, b_strerror_r),
	AS(printf, v_printf), AS(fprintf, v_fprintf), AS(snprintf, v_snprintf), AS(sscanf, v_sscanf), AS(fscanf, v_fscanf),
	AS(swprintf, v_swprintf), AS(syslog, v_syslog), AS(_ZNSt3__122__libcpp_verbose_abortEPKcz, v_verbose_abort),
	AS(__android_log_print, v_log_print), AS(__android_log_buf_print, v_log_buf_print), AS(__android_log_vprint, b_log_vprint),
	AS(__android_log_buf_write, b_log_buf_write), AS(__android_log_default_aborter, b_abort_message), AS(android_set_abort_message, b_abort_message),
	OURS(vsnprintf), AS(__vsnprintf_chk, b_vsnprintf_chk), OURS(vsprintf), AS(__vsprintf_chk, b_vsprintf_chk), OURS(vfprintf),
	OURS(vsscanf), OURS(vasprintf),
	OURS(open), AS(__open_2, b_open_2), OURS(openat), OURS(close), OURS(read), OURS(write), AS(__read_chk, b_read_chk),
	AS(__write_chk, b_write_chk), OURS(fopen), OURS(stat), OURS(lstat), OURS(fstat), OURS(readdir), OURS(opendir), OURS(access),
	OURS(unlink), OURS(remove), OURS(rename), OURS(mkdir), OURS(chmod), OURS(mkfifo), OURS(readlink), AS(__readlink_chk, b_readlink_chk),
	OURS(realpath), AS(__umask_chk, b_umask_chk), OURS(pipe), OURS(fcntl), OURS(ioctl), OURS(select), AS(__FD_SET_chk, b_FD_SET_chk),
	AS(__FD_ISSET_chk, b_FD_ISSET_chk), SAME(closedir), SAME(fsync), AS(fdatasync, fsync), SAME(isatty), SAME(chdir), SAME(getcwd),
	SAME(ftruncate), AS(sendfile, b_dup_fail), AS(statvfs, b_dup_fail), AS(utimensat, b_dup_fail), AS(symlink, b_dup_fail),
	AS(link, b_dup_fail), AS(unlinkat, b_dup_fail), AS(fchmodat, b_dup_fail), AS(fchmod, b_zero), AS(truncate, b_dup_fail),
	AS(pathconf, b_dup_fail), AS(fdopendir, b_null),
	AS(tcgetattr, b_tcget), AS(tcsetattr, b_zero), AS(tcflush, b_zero), AS(cfsetispeed, b_zero), AS(cfsetospeed, b_zero),
	OURS(socket), OURS(connect), OURS(getsockopt), AS(setsockopt, b_zero), OURS(getaddrinfo), AS(android_getaddrinfofornetwork, b_getaddrinfo),
	AS(android_setsocknetwork, b_dup_fail), AS(freeaddrinfo, b_zero), SAME(gai_strerror), SAME(inet_addr), SAME(inet_aton),
	SAME(inet_ntoa), SAME(inet_ntop), SAME(inet_pton),
	OURS(clock_gettime), OURS(gettimeofday), AS(_ZN7android15elapsedRealtimeEv, b_elapsed_ms), AS(_ZN7android19elapsedRealtimeNanoEv, b_elapsed_ns),
	SAME(time), SAME(localtime), SAME(localtime_r), SAME(gmtime_r), SAME(strftime), AS(strftime_l, b_strftime_l), SAME(strptime), SAME(timegm),
	AS(timelocal, mktime), SAME(difftime), SAME(sleep), SAME(usleep), SAME(nanosleep),
	AS(pthread_mutexattr_init, b_mutexattr_init), AS(pthread_mutexattr_settype, b_mutexattr_settype), AS(pthread_mutexattr_destroy, b_zero),
	AS(pthread_mutex_init, b_mutex_init), AS(pthread_mutex_destroy, b_mutex_destroy), AS(pthread_mutex_lock, b_mutex_lock),
	AS(pthread_mutex_trylock, b_mutex_trylock), AS(pthread_mutex_unlock, b_mutex_unlock), AS(pthread_cond_init, b_cond_init),
	AS(pthread_cond_destroy, b_cond_destroy), AS(pthread_cond_signal, b_cond_signal), AS(pthread_cond_broadcast, b_cond_broadcast),
	AS(pthread_cond_wait, b_cond_wait), AS(pthread_cond_timedwait, b_cond_timedwait), AS(pthread_cond_clockwait, b_cond_clockwait),
	AS(pthread_once, b_once), AS(pthread_key_create, b_key_create), AS(pthread_key_delete, b_key_delete), AS(pthread_getspecific, b_getspecific),
	AS(pthread_setspecific, b_setspecific), AS(pthread_attr_init, b_attr_init), AS(pthread_attr_destroy, b_zero),
	AS(pthread_attr_setdetachstate, b_attr_setdetachstate), AS(pthread_create, b_create), SAME(pthread_join), SAME(pthread_detach),
	SAME(pthread_self), SAME(pthread_equal), AS(pthread_setname_np, b_setname), OURS(gettid),
	OURS(sigaction), OURS(sigemptyset), OURS(sigaddset), AS(sigprocmask, b_zero), OURS(syscall), OURS(sysconf), OURS(getauxval),
	AS(__system_property_get, b_property_get2), OURS(property_get), AS(__cxa_atexit, b_cxa_atexit), AS(__cxa_finalize, b_zero),
	AS(__cxa_thread_atexit_impl, b_thread_atexit), AS(__register_atfork, b_zero), OURS(abort), OURS(exit), AS(_exit, b_exit),
	AS(__stack_chk_fail, b_stack), AS(__assert, b_assert), AS(__assert2, b_assert2), AS(_Unwind_RaiseException, b_raise), AS(_Unwind_Resume, b_raise),
	OURS(fork), AS(execv, b_dup_fail), AS(waitpid, b_dup_fail), OURS(dlsym), AS(__libc_init, b_libc_init), AS(nice, b_zero),
	AS(GpsOpen, b_zero), AS(GpsClose, b_zero), AS(RegisterCallback, b_register), AS(RequestAGPS, b_zero),
	AS(acquire_wake_lock, b_zero), AS(release_wake_lock, b_zero), SAME(getopt), SAME(optind), SAME(getpid), SAME(getenv),
	{ "stdin", &files[0] }, { "stdout", &files[1] }, { "stderr", &files[2] },
	AS(__strlen_chk, b_strlen_chk), AS(__strcpy_chk, b_strcpy_chk), AS(__strcat_chk, b_strcat_chk), AS(__strncat_chk, b_strncat_chk),
	AS(__strncpy_chk, b_strncpy_chk), AS(__strncpy_chk2, b_strncpy_chk2), AS(__strlcpy_chk, b_strlcpy_chk), AS(__strchr_chk, b_strchr_chk),
	AS(__strrchr_chk, b_strrchr_chk), AS(__memcpy_chk, b_memcpy_chk), AS(__memmove_chk, b_memmove_chk), AS(__memset_chk, b_memset_chk),
	AS(__fwrite_chk, b_fwrite_chk),
	SAME(memchr), SAME(memcmp), SAME(memcpy), SAME(memmove), SAME(memset), SAME(strcasecmp), SAME(strcat), SAME(strchr), SAME(strcmp),
	SAME(strcpy), SAME(strcspn), SAME(strdup), SAME(strlen), SAME(strncat), SAME(strncmp), SAME(strncpy), SAME(strnlen), SAME(strrchr),
	SAME(strstr), SAME(strtok), SAME(strtok_r), SAME(malloc), SAME(calloc), SAME(realloc), SAME(free), SAME(aligned_alloc), SAME(posix_memalign),
	SAME(fclose), SAME(fflush), SAME(fread), SAME(fwrite), SAME(fgets), SAME(fputs), SAME(fputc), SAME(feof), SAME(fileno), SAME(fdopen),
	SAME(fseek), SAME(fseeko), SAME(ftello), SAME(getc), SAME(ungetc), SAME(getline), SAME(puts), SAME(setbuf), SAME(getwc), SAME(ungetwc),
	SAME(fputwc), SAME(rand), SAME(srand), SAME(atoi), SAME(atol), SAME(atof),
	OURS(strtod), OURS(strtof), OURS(strtol), OURS(strtoul), AS(strtoll, b_strtol), AS(strtoull, b_strtoul), OURS(strtod_l), OURS(strtof_l),
	AS(strtoll_l, b_strtol_l), AS(strtoull_l, b_strtoul_l), OURS(strtold), OURS(strtold_l), OURS(wcstold),
	SAME(acos), SAME(asin), SAME(asinf), SAME(atan), SAME(atan2), SAME(atan2f), SAME(cos), SAME(cosf), SAME(exp), SAME(expf), SAME(exp2),
	SAME(fmod), SAME(fmodf), SAME(frexp), SAME(frexpf), SAME(ldexp), SAME(ldexpf), SAME(log), SAME(logf), SAME(log10), SAME(log10f), SAME(modf),
	SAME(pow), SAME(powf), SAME(sin), SAME(sinf), SAME(tan), SAME(tanf), OURS(sincos), OURS(sincosf),
	OURS(setlocale), OURS(newlocale), SAME(freelocale), SAME(uselocale), SAME(localeconv), AS(__ctype_get_mb_cur_max, b_one), SAME(btowc),
	SAME(wctob), OURS(mbrtowc), OURS(mbrlen), OURS(wcrtomb), OURS(mbsnrtowcs), OURS(mbsrtowcs), OURS(wcsnrtombs), SAME(mbtowc),
	SAME(iswalpha_l), SAME(iswblank_l), SAME(iswcntrl_l), SAME(iswdigit_l), SAME(iswlower_l), SAME(iswprint_l), SAME(iswpunct_l),
	SAME(iswspace_l), SAME(iswupper_l), SAME(iswxdigit_l), SAME(towlower_l), SAME(towupper_l), SAME(strcoll_l), SAME(strxfrm_l),
	SAME(wcscoll_l), SAME(wcsxfrm_l), SAME(wcslen), SAME(wcstod), SAME(wcstof), SAME(wcstol), SAME(wcstoll), SAME(wcstoul), SAME(wcstoull),
	SAME(wmemchr), SAME(wmemcmp), SAME(deflate), SAME(deflateEnd), SAME(deflateInit2_), SAME(deflateReset),
	/* no network: OpenSSL and the like are never got to work */
	AS(SSL_library_init, b_one), AS(SSL_load_error_strings, b_zero), AS(TLS_client_method, b_null), AS(SSL_CTX_new, b_null),
	AS(CRYPTO_num_locks, b_one), AS(CRYPTO_set_id_callback, b_zero), AS(CRYPTO_set_locking_callback, b_zero), AS(OPENSSL_malloc, malloc),
	AS(OPENSSL_free, free), AS(SSL_CTX_free, b_zero), AS(SSL_free, b_zero), AS(SSL_new, b_null), AS(ERR_get_error_line, b_zero),
	/* no Android services: gpsd's sensor service is not there (SensorsMask 0) */
	AS(AServiceManager_waitForService, b_wait_for_service), AS(ABinderProcess_isThreadPoolStarted, b_one), AS(ABinderProcess_joinThreadPool, b_zero),
	AS(AIBinder_DeathRecipient_new, b_null), AS(AIBinder_DeathRecipient_delete, b_zero), AS(AIBinder_linkToDeath, b_zero),
	AS(AIBinder_decStrong, b_zero), AS(AIBinder_incStrong, b_zero), AS(AIBinder_setMinSchedulerPolicy, b_zero), AS(AIBinder_Weak_new, b_null),
	AS(AIBinder_Weak_delete, b_zero), AS(AIBinder_Weak_promote, b_null), AS(AStatus_newOk, b_null), AS(AStatus_isOk, b_one), AS(AStatus_delete, b_zero),
	AS(_ZN4aidl7android10frameworks13sensorservice14ISensorManager10fromBinderERKN3ndk10SpAIBinderE, b_from_binder),
	{ "_ZN4aidl7android10frameworks13sensorservice14ISensorManager10descriptorE", &sensor_descriptor },
	{ "_ZTVN11unwindstack20AndroidLocalUnwinderE", zeros },
	AS(_ZN4aidl7android10frameworks13sensorservice20BnEventQueueCallbackC2Ev, b_zero),
	AS(_ZN4aidl7android10frameworks13sensorservice20BnEventQueueCallbackD2Ev, b_zero),
	AS(_ZN11unwindstack15AndroidUnwinder6UnwindERNS_19AndroidUnwinderDataE, b_zero),
};

void *
bionic_symbol(const char *name)
{
	files[0] = stdin;
	files[1] = stdout;
	files[2] = stderr;
	for (unsigned i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
		if (strcmp(table[i].name, name) == 0) {
			return table[i].address;
		}
	}
	return NULL;
}

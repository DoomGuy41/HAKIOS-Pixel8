/*
 * hgnss: the Pixel 8's satellite receiver (Broadcom BCM4776, bsd/dev/board/zuma_gnss.c) for iOS, through Broadcom's own
 * Android programs, run by a small loader (elf.c, bionic.c). They are the phone's vendor files, kept on the phone only
 * (tools/gnssfw.sh).
 *
 *   hgnss lhd        loads the chip's RAM and carries its data (vendor/bin/hw/lhd)
 *   hgnss gpsd       the positions (vendor/bin/hw/gpsd)
 *   hgnss run        the daemon (rc.jobs): waits for iOS to want positions (kern.hakios.gnss_next, which Apple's gpsd asks
 *                    through gnss_device.cpp), then runs lhd, gpsd and "session", and stops them, the chip asleep, after
 *   hgnss session    asks gpsd for positions and gives them to the kernel (kern.hakios.gnss_report); requests on its input
 *   hgnss client [S]  asks gpsd for positions through Android's GPS HAL module (gps.default.so) and says what comes, for S seconds
 *
 * HGNSS_TRACE=1: what the programs ask for.
 */
#include <errno.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <netdb.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <spawn.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mount.h>
#include <sys/param.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <sys/ucontext.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "hgnss.h"

int tracing;
const char *root = "/private/var/hakios-gnss";
int program_argc;
char **program_argv;
static const char *role = "hgnss";

void
say(const char *format, ...)
{
	char line[1500];
	struct timeval t;
	struct tm tm;
	va_list a;

	gettimeofday(&t, NULL);
	localtime_r(&t.tv_sec, &tm);
	int n = snprintf(line, sizeof(line), "%02d:%02d:%02d.%03d %s: ", tm.tm_hour, tm.tm_min, tm.tm_sec, (int)(t.tv_usec / 1000), role);
	va_start(a, format);
	n += vsnprintf(line + n, sizeof(line) - (size_t)n, format, a);
	va_end(a);
	if (n >= (int)sizeof(line)) {
		n = sizeof(line) - 1;
		line[n - 1] = '\n';
	}
	write(2, line, (size_t)n);
}

static void
crashed(int n, siginfo_t *info, void *context)
{
	const ucontext_t *u = context;
	uint64_t pc = (uint64_t)__darwin_arm_thread_state64_get_pc(u->uc_mcontext->__ss), o = 0;
	uint64_t fp = (uint64_t)__darwin_arm_thread_state64_get_fp(u->uc_mcontext->__ss);
	uint64_t lr = (uint64_t)__darwin_arm_thread_state64_get_lr(u->uc_mcontext->__ss);
	const char *w = elf_where(pc, &o);

	say("signal %d at %#llx (%s+%#llx), address %p\n", n, pc, w ? w : "?", o, info->si_addr);
	w = elf_where(lr, &o);
	say("  from %#llx (%s+%#llx)\n", lr, w ? w : "?", o);
	for (int i = 0; i < 20 && fp > 0x100000000ull && (fp & 7) == 0; i++) {
		uint64_t *f = (uint64_t *)fp;

		o = 0;
		w = elf_where(f[1], &o);
		say("  from %#llx (%s+%#llx)\n", f[1], w ? w : "?", o);
		if (f[0] <= fp) {
			break;
		}
		fp = f[0];
	}
	_exit(128 + n);
}

/* a small RAM file system for the programs' named pipes, mounted once */
static void
pipes_ready(void)
{
	char path[1024];
	struct statfs f;

	snprintf(path, sizeof(path), "%s/data/.mount", root);
	int lock = open(path, O_CREAT | O_RDWR, 0644);
	flock(lock, LOCK_EX);
	snprintf(path, sizeof(path), "%s/pipes", root);
	mkdir(path, 0755);
	if (statfs(path, &f) != 0 || strcmp(f.f_fstypename, "ramfs") != 0) {
		if (mount("ramfs", path, MNT_NOSUID | MNT_NODEV, NULL) != 0) {
			say("no file system for the pipes: %s\n", strerror(errno));
		}
	}
	close(lock);
}

/* ---- the client: AOSP's hardware/gps.h ---- */
struct location { size_t size; uint16_t flags; double latitude, longitude, altitude; float speed, bearing, accuracy; int64_t utc_ms; };
struct callbacks {
	size_t size;
	void (*location)(struct location *);
	void (*status)(void *);
	void (*satellites_old)(void *);
	void (*nmea)(int64_t, const char *, int);
	void (*capabilities)(uint32_t);
	void (*acquire)(void);
	void (*release)(void);
	pthread_t (*thread)(const char *, void (*)(void *), void *);
	void (*want_time)(void);
	void (*system_info)(const void *);
	void (*satellites)(void *);
	void *later[32];        /* (Broadcom's module looks at newer ones: none) */
};
struct gps {
	size_t size;
	int (*init)(struct callbacks *);
	int (*start)(void);
	int (*stop)(void);
	void (*cleanup)(void);
	int (*inject_time)(int64_t, int64_t, int);
	int (*inject_location)(double, double, float);
	void (*delete_aiding)(uint16_t);
	int (*mode)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);
	const void *(*extension)(const char *);
};
struct module { uint32_t tag; uint16_t api, hal; const char *id, *name, *author; struct { int (*open)(const struct module *, const char *, void **); } *methods; };
struct device { uint32_t tag, version; struct module *module; uint64_t reserved[12]; int (*close)(void *); const struct gps *(*gps)(struct device *); };

/* the kernel's side: include/board/loc.h, which has the same (struct hakios_gnss_fix, _hint, _request) */
struct report {
	uint32_t version, valid; double lat, lon; float alt, hacc, vacc, speed, course; uint32_t has; int64_t utc_ms;
	uint32_t satellites, session_status;
};
struct request {
	uint32_t version, generation, wanted, has_position;
	struct { uint32_t version, kind; double lat, lon; float hacc; uint32_t unc_ms; int64_t utc_ms; uint32_t source, reserved; } position;
};
struct heard { uint8_t constellation, id, flags, reserved; float cn0, elevation, azimuth, carrier; };
struct sky { uint32_t version, count; struct heard heard[64]; };
_Static_assert(sizeof(struct sky) == 8 + 64 * 20, "struct hakios_gnss_sky_list");
_Static_assert(sizeof(struct report) == 64, "struct hakios_gnss_fix");
_Static_assert(sizeof(struct request) == 64, "struct hakios_gnss_request");

static uint32_t fixes, sky_reports, satellites_used, satellites_heard;
static bool to_kernel;
static _Atomic uint64_t last_fix_ns;

static void
give(const struct report *r)
{
	if (sysctlbyname("kern.hakios.gnss_report", NULL, NULL, (void *)(uintptr_t)r, sizeof(*r)) != 0) {
		say("the kernel does not take a report: %s\n", strerror(errno));
	}
}

static void
on_location(struct location *l)
{
	fixes++;
	if (to_kernel) {
		struct report r = { .version = 2, .valid = (l->flags & 1) != 0, .lat = l->latitude, .lon = l->longitude, .alt = (float)l->altitude,
			.hacc = (l->flags & 16) ? l->accuracy : 100, .speed = l->speed, .course = l->bearing, .utc_ms = l->utc_ms,
			.satellites = satellites_used,
			.has = ((l->flags & 2) ? 1u : 0) | ((l->flags & 4) ? 4u : 0) | ((l->flags & 8) ? 8u : 0) | 16u };

		give(&r);
		last_fix_ns = r.valid ? clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW) : 0;
		if (fixes == 1 || fixes % 300 == 0) {
			say("fix %u: to %.1f m, %u satellites used\n", fixes, r.hacc, r.satellites);
		}
		return;
	}
	say("fix %u: flags %#x, to %.1f m (the coordinates are not said)\n", fixes, l->flags, l->accuracy);
}

static void
give_sky(const struct sky *k)
{
	(void)sysctlbyname("kern.hakios.gnss_sky", NULL, NULL, (void *)(uintptr_t)k, sizeof(*k));
}

/*
 * GnssSvStatus: a size, the count, then entries of 40 bytes (gpsd fills them so) that each begin with their own size: number
 * (16 bit) at 8, system at 10, C/N0, elevation, azimuth at 12, flags (4: used) at 24, carrier (Hz) at 28, C/N0 at the
 * antenna's base at 32
 */
static void
on_satellites(void *p)
{
	const uint8_t *b = p, *e = b + 16;
	int n = *(const int *)(const void *)(b + 8), used = 0;
	size_t step = n > 0 ? *(const size_t *)(const void *)e : 0;
	struct sky sky = { .version = 1 };
	char line[600];
	int k = 0;

	if (step != 0 && (step < 25 || step > 64)) {
		return;
	}
	line[0] = 0;
	for (int i = 0; i < n && i < 64; i++) {
		const uint8_t *s = e + (size_t)i * step;
		struct heard *h = &sky.heard[sky.count];
		int16_t number;

		memcpy(&number, s + 8, 2);
		memcpy(&h->cn0, s + 12, 12);
		if (step >= 32) {
			memcpy(&h->carrier, s + 28, 4);
		}
		h->constellation = s[10];
		h->id = (uint8_t)number;
		h->flags = s[24];
		used += (s[24] & 4) != 0;
		k += k < (int)sizeof(line) - 24 ? snprintf(line + k, sizeof(line) - (size_t)k, " %u/%d:%.0f%s", s[10], number, h->cn0, s[24] & 4 ? "*" : "") : 0;
		sky.count++;
	}
	satellites_used = (uint32_t)used;
	satellites_heard = (uint32_t)n;
	if (to_kernel) {
		give_sky(&sky);
	}
	if (to_kernel ? sky_reports++ % 60 == 0 : sky_reports++ % 5 == 0 || n > 0) {
		say("satellites %d, used %d%s\n", n, used, line);
	}
}
static void on_status(void *p) { say("status %u\n", *(const uint16_t *)(const void *)((const uint8_t *)p + 8)); }
static void on_nothing(void *p) { (void)p; }
static void on_nmea(int64_t t, const char *s, int n) { (void)t; (void)s; (void)n; }
static void on_capabilities(uint32_t c) { say("capabilities %#x\n", c); }
static void on_void(void) { }
static void on_info(const void *p) { (void)p; }

struct start { void (*run)(void *); void *arg; };
static void *started(void *p) { struct start s = *(struct start *)p; free(p); s.run(s.arg); return NULL; }
static pthread_t
on_thread(const char *name, void (*run)(void *), void *arg)
{
	struct start *s = malloc(sizeof(*s));
	pthread_attr_t a;
	pthread_t t = NULL;

	(void)name;
	*s = (struct start){ run, arg };
	pthread_attr_init(&a);
	pthread_attr_setstacksize(&a, 2 << 20);
	pthread_create(&t, &a, started, s);
	return t;
}

/* nothing for three seconds: the position is no longer one */
static void *
ageing(void *arg)
{
	(void)arg;
	for (;;) {
		uint64_t last = last_fix_ns;

		sleep(1);
		if (last != 0 && last == last_fix_ns && clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW) - last > 3000000000ull) {
			struct report none = { .version = 2, .session_status = 1 };

			last_fix_ns = 0;
			give(&none);
			say("the position is lost (%u satellites heard)\n", satellites_heard);
		}
	}
	return NULL;
}

/* until the parent says that nothing is wanted, or is gone */
static void
serve(const struct gps *g)
{
	struct request r;
	pthread_t t;

	pthread_create(&t, NULL, ageing, NULL);
	while (read(0, &r, sizeof(r)) == (ssize_t)sizeof(r) && r.wanted) {
		if (r.has_position) {
			say("a rough position, to %.0f m, is given to the receiver: %d\n", r.position.hacc,
			    g->inject_location(r.position.lat, r.position.lon, r.position.hacc));
		}
	}
}

static int
client(struct image *hal, int seconds)
{
	static struct callbacks calls = { offsetof(struct callbacks, later), on_location, on_status, on_nothing, on_nmea, on_capabilities, on_void, on_void,
		on_thread, on_void, on_info, on_satellites };
	struct module *m = (struct module *)elf_symbol(hal, "HMI");
	struct device *d = NULL;
	const struct gps *g;

	if (m == NULL || m->methods->open(m, "gps", (void **)&d) != 0 || d == NULL || (g = d->gps(d)) == NULL) {
		say("the GPS module does not open\n");
		return 1;
	}
	if (g->init(&calls) != 0) {
		say("init failed\n");
		return 1;
	}
	int64_t now = (int64_t)(clock_gettime_nsec_np(CLOCK_REALTIME) / 1000000), up = (int64_t)(clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW) / 1000000);
	say("time given: %d\n", g->inject_time(now, up, 1000));
	say("mode: %d\n", g->mode(0, 0, 1000, 0, 0));
	say("start: %d\n", g->start());
	if (to_kernel) {
		serve(g);
	} else {
		sleep((unsigned)seconds);
	}
	g->stop();
	usleep(500000);
	g->cleanup();
	if (to_kernel) {
		struct report none = { .version = 2, .session_status = 1 };
		struct sky empty = { .version = 1 };
		give(&none);
		give_sky(&empty);
	}
	say("%u fixes, %u reports of the sky\n", fixes, sky_reports);
	return 0;
}

/* ---- Broadcom's orbit predictions (four days, every system's), which spare the receiver half a minute and more of a cold start ---- */
#define LTO_HOST "gllto2.glpals.com"
#define LTO_PATH "/4day/v5/latest/lto2.dat"

static bool
lto_fetch(void)
{
	struct addrinfo hints = { .ai_socktype = SOCK_STREAM }, *list = NULL;
	char path[1024], fresh[1024], *body = NULL, *data;
	size_t size = 0;
	ssize_t n;
	int s = -1;
	bool done = false;
	struct timeval limit = { 8, 0 };

	if (getaddrinfo(LTO_HOST, "80", &hints, &list) != 0) {
		return false;
	}
	for (struct addrinfo *a = list; a != NULL && s < 0; a = a->ai_next) {
		struct pollfd p;

		if ((s = socket(a->ai_family, SOCK_STREAM, 0)) < 0) {
			continue;
		}
		fcntl(s, F_SETFL, O_NONBLOCK);
		p = (struct pollfd){ .fd = s, .events = POLLOUT };
		if ((connect(s, a->ai_addr, a->ai_addrlen) != 0 && errno != EINPROGRESS) || poll(&p, 1, 5000) != 1 || (p.revents & (POLLERR | POLLHUP))) {
			close(s);
			s = -1;
			continue;
		}
		fcntl(s, F_SETFL, 0);
	}
	freeaddrinfo(list);
	if (s < 0) {
		return false;
	}
	setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof(limit));
	static const char ask[] = "GET " LTO_PATH " HTTP/1.0\r\nHost: " LTO_HOST "\r\nUser-Agent: Mozilla/5.0\r\n\r\n";
	data = malloc(1 << 20);
	if (data != NULL && write(s, ask, sizeof(ask) - 1) == (ssize_t)sizeof(ask) - 1) {
		while (size < (1 << 20) - 1 && (n = read(s, data + size, (1 << 20) - 1 - size)) > 0) {
			size += (size_t)n;
		}
		data[size] = 0;
		if (size > 12 && memcmp(data, "HTTP/1.", 7) == 0 && memcmp(data + 8, " 200", 4) == 0 && (body = strstr(data, "\r\n\r\n")) != NULL) {
			char *length = strcasestr(data, "\r\nContent-Length:");

			body += 4;
			size -= (size_t)(body - data);
			if (size > 10000 && (length == NULL || length > body || strtoul(length + 17, NULL, 10) == size)) {
				snprintf(path, sizeof(path), "%s/data/lto2.dat", root);
				snprintf(fresh, sizeof(fresh), "%s.new", path);
				int fd = open(fresh, O_CREAT | O_TRUNC | O_WRONLY, 0644);
				if (fd >= 0) {
					done = write(fd, body, size) == (ssize_t)size;
					close(fd);
					done = done && rename(fresh, path) == 0;
				}
			}
		}
	}
	close(s);
	free(data);
	say("orbit predictions: %s, %zu bytes\n", done ? "fetched" : "NOT fetched", size);
	return done;
}

static double
lto_age_hours(void)
{
	char path[1024];
	struct stat st;

	snprintf(path, sizeof(path), "%s/data/lto2.dat", root);
	return stat(path, &st) == 0 ? difftime(time(NULL), st.st_mtimespec.tv_sec) / 3600 : 1e9;
}

/* ---- the daemon ---- */
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t news = PTHREAD_COND_INITIALIZER;
static bool wanted;
static int session_input = -1;

static bool
next(struct request *r, uint32_t known)
{
	size_t size = sizeof(*r);

	return sysctlbyname("kern.hakios.gnss_next", r, &size, &known, sizeof(known)) == 0 && size == sizeof(*r) && r->version == 1;
}

static void *
listener(void *arg)
{
	struct request r = { 0 };

	(void)arg;
	for (;;) {
		if (!next(&r, r.generation)) {
			sleep(1);
			continue;
		}
		pthread_mutex_lock(&lock);
		wanted = r.wanted != 0;
		if (session_input >= 0) {
			(void)write(session_input, &r, sizeof(r));
		}
		pthread_cond_broadcast(&news);
		pthread_mutex_unlock(&lock);
	}
	return NULL;
}

static pid_t
start_role(const char *self, const char *what, int input)
{
	extern char **environ;
	posix_spawn_file_actions_t f;
	char *args[] = { (char *)(uintptr_t)self, (char *)(uintptr_t)what, NULL };
	pid_t pid = -1;

	posix_spawn_file_actions_init(&f);
	if (input >= 0) {
		posix_spawn_file_actions_adddup2(&f, input, 0);
	}
	if (posix_spawn(&pid, self, &f, NULL, args, environ) != 0) {
		pid = -1;
	}
	posix_spawn_file_actions_destroy(&f);
	return pid;
}

static void
finish(pid_t *pid, int patience_ms)
{
	if (*pid <= 0) {
		return;
	}
	for (int t = 0; t < patience_ms; t += 50) {
		if (waitpid(*pid, NULL, WNOHANG) == *pid) {
			*pid = -1;
			return;
		}
		usleep(50000);
	}
	kill(*pid, SIGKILL);
	waitpid(*pid, NULL, 0);
	*pid = -1;
}

static void *lto_later(void *arg) { (void)arg; lto_fetch(); return NULL; }

static int
daemon_main(const char *self)
{
	struct request r;
	pid_t pid[3] = { -1, -1, -1 };          /* lhd, gpsd, session */
	char path[1024];
	pthread_t t;

	if (!next(&r, 0)) {
		say("no receiver of the board's here\n");
		return 0;
	}
	snprintf(path, sizeof(path), "%s/gpsd", root);
	if (access(path, R_OK) != 0) {
		say("Broadcom's software is not on this phone (tools/gnssfw.sh)\n");
		return 0;
	}
	pthread_create(&t, NULL, listener, NULL);
	for (;;) {
		int ends[2], status, off = 0;
		uint64_t since;

		pthread_mutex_lock(&lock);
		while (!wanted) {
			pthread_cond_wait(&news, &lock);
		}
		pthread_mutex_unlock(&lock);

		if (lto_age_hours() > 72) {
			lto_fetch();
		} else if (lto_age_hours() > 20 && pthread_create(&t, NULL, lto_later, NULL) == 0) {
			pthread_detach(t);
		}
		since = clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW);
		snprintf(path, sizeof(path), "%s/pipes/.gps.interface.pipe.to_gpsd", root);
		unlink(path);
		pid[0] = start_role(self, "lhd", -1);
		usleep(200000);
		pid[1] = start_role(self, "gpsd", -1);
		for (int i = 0; i < 100 && access(path, F_OK) != 0; i++) {
			usleep(100000);
		}
		if (pipe(ends) != 0) {
			return 1;
		}
		fcntl(ends[1], F_SETFD, FD_CLOEXEC);
		pid[2] = start_role(self, "session", ends[0]);
		close(ends[0]);
		pthread_mutex_lock(&lock);
		session_input = ends[1];
		bool lost = false;
		while (wanted && !lost) {
			struct timespec second = { 2, 0 };

			pthread_cond_timedwait_relative_np(&news, &lock, &second);
			for (int i = 0; i < 3; i++) {
				if (pid[i] <= 0 || waitpid(pid[i], &status, WNOHANG) == pid[i]) {
					say("%s has ended (%#x)\n", i == 0 ? "lhd" : i == 1 ? "gpsd" : "session", pid[i] <= 0 ? -1 : status);
					pid[i] = -1;
					lost = true;
				}
			}
		}
		session_input = -1;
		pthread_mutex_unlock(&lock);
		close(ends[1]);                 /* the session stops the engine and ends */
		finish(&pid[2], 3000);
		for (int i = 1; i >= 0; i--) {
			if (pid[i] > 0) {
				kill(pid[i], SIGTERM);
			}
			finish(&pid[i], 1000);
		}
		sysctlbyname("kern.hakios.gnss_nstandby", NULL, NULL, &off, sizeof(off));
		say("the receiver ran for %llu s\n", (clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW) - since) / 1000000000ull);
		if (lost) {
			sleep(5);
		}
	}
}

int
main(int argc, char **argv)
{
	char path[1024];
	struct sigaction sa = { .sa_sigaction = crashed, .sa_flags = SA_SIGINFO };
	static const int fatal[] = { SIGSEGV, SIGBUS, SIGILL, SIGABRT, SIGFPE, SIGTRAP };

	if (argc < 2) {
		fprintf(stderr, "hgnss run | lhd | gpsd | session | client [seconds]\n");
		return 2;
	}
	role = argv[1];
	tracing = getenv("HGNSS_TRACE") != NULL ? atoi(getenv("HGNSS_TRACE")) : 0;
	for (unsigned i = 0; i < sizeof(fatal) / sizeof(fatal[0]); i++) {
		sigaction(fatal[i], &sa, NULL);
	}
	signal(SIGPIPE, SIG_IGN);
	umask(022);
	snprintf(path, sizeof(path), "%s/data", root);
	mkdir(path, 0755);

	pipes_ready();
	if (strcmp(role, "run") == 0) {
		uint32_t size = sizeof(path);

		return _NSGetExecutablePath(path, &size) == 0 ? daemon_main(strdup(path)) : 1;
	}
	to_kernel = strcmp(role, "session") == 0;

	snprintf(path, sizeof(path), "%s/libc++.so", root);
	struct image *cxx = elf_load(path);
	snprintf(path, sizeof(path), "%s/%s", root, strcmp(role, "client") == 0 || to_kernel ? "gps.default.so" : role);
	struct image *program = cxx != NULL ? elf_load(path) : NULL;
	if (program == NULL) {
		return 1;
	}
	elf_finish();
	elf_start(cxx);
	elf_start(program);
	if (strcmp(role, "client") == 0 || to_kernel) {
		return client(program, argc > 2 ? atoi(argv[2]) : 60);
	}
	static char *lhd[] = { "/vendor/bin/hw/lhd", "/vendor/etc/gnss/lhd.conf", NULL };
	static char *gpsd[] = { "/vendor/bin/hw/gpsd", "-c", "/vendor/etc/gnss/gps.xml", NULL };
	program_argv = strcmp(role, "lhd") == 0 ? lhd : gpsd;
	program_argc = strcmp(role, "lhd") == 0 ? 2 : 3;
	((void (*)(void))program->entry)();
	return 0;
}

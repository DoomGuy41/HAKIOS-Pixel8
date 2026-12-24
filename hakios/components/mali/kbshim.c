/*
 * kbshim.c: what Mesa's kbase backend needs of Linux that Darwin does differently, for /dev/mali0 (zuma_kbase.c):
 * - mmap(fd, offset) of the device: KB_HAKIOS_MMAP (Darwin cannot mmap a character device); the offset is kbase's
 *   handle in CPU pages (KBASE_MMAP_HANDLE), turned back into 4 KB units. The tracking page and the user register
 *   page (LATEST_FLUSH, read as 0: Mesa's cache-flush waits stay conservative) are anonymous memory.
 * - munmap of such a region: KB_HAKIOS_MUNMAP on each device descriptor that mapped one, else Darwin's munmap;
 * - ioctl GET_GPUPROPS: the size comes back in a field (KB_HAKIOS_GET_GPUPROPS).
 * And for the panthor uAPI on the same device (zuma_panthor.c, a context whose first ioctl is DRM's VERSION):
 * - libdrm's calls Mesa makes (compat/xf86drm.h declares them): drmGetVersion, GEM close and the sync objects, with
 *   DRM's absolute CLOCK_MONOTONIC timeouts made relative (the kernel's), ETIMEDOUT returned as -ETIME as Linux does;
 *   sync files and PRIME are not there (ENOTSUP).
 * - drmGetVersion asks the kernel only when HAKIOS_KMD=panthor (else NULL: Mesa takes kbase, as before), or when
 *   /hakios/etc/gpu-panthor or /private/var/db/hakios-metal-cache/gpu-panthor (no reflash) exists and HAKIOS_KMD is
 *   not kbase.
 * - mmap of a BO (offset handle << 32): PT_HAKIOS_MMAP, falling back to kbase's when the context is kbase's
 *   (ENOTTY); the LATEST_FLUSH_ID page (1 << 56): anonymous zeroes, as for kbase; munmap: PT_HAKIOS_MUNMAP too.
 * Built without the compat headers that redirect mmap, munmap and ioctl here.
 */
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <stdarg.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <pthread.h>
#include "hakios_kbase.h"
#include "../../drivers/board/pt_drm.h"

#define KB_GET_GPUPROPS_LINUX_NR 3
#define KB_TRACKING_HANDLE (3ull << 12)
#define KB_USER_REG_HANDLE (47ull << 12)
#define KB_MAX_FD 16

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static int mali_major = -2;
static int fds[KB_MAX_FD];
static int nfds;

static int
is_mali(int fd)
{
	struct stat st;

	if (fd < 0 || fstat(fd, &st) != 0 || !S_ISCHR(st.st_mode)) {
		return 0;
	}
	if (mali_major == -2) {
		struct stat m;
		mali_major = stat("/dev/mali0", &m) == 0 ? (int)major(m.st_rdev) : -1;
	}
	return mali_major >= 0 && (int)major(st.st_rdev) == mali_major;
}

static void
remember(int fd)
{
	pthread_mutex_lock(&lock);
	for (int i = 0; i < nfds; i++) {
		if (fds[i] == fd) {
			pthread_mutex_unlock(&lock);
			return;
		}
	}
	if (nfds < KB_MAX_FD) {
		fds[nfds++] = fd;
	}
	pthread_mutex_unlock(&lock);
}

void *
hakios_kb_mmap(void *addr, size_t len, int prot, int flags, int fd, off_t off)
{
	struct kb_hakios_mmap m;
	uint64_t page = (uint64_t)getpagesize(), handle;

	if (!is_mali(fd)) {
		return mmap(addr, len, prot, flags, fd, off);
	}
	/* Mesa scales only the two fixed handles by the page size (KBASE_MMAP_HANDLE); BO cookies, alias cookies, EXEC
	 * VAs and queue IO handles come as they are (the kernel's own numbers) */
	if ((uint64_t)off == (KB_TRACKING_HANDLE >> 12) * page || (uint64_t)off == (KB_USER_REG_HANDLE >> 12) * page) {
		return mmap(NULL, len, (uint64_t)off == (KB_TRACKING_HANDLE >> 12) * page ? PROT_NONE : PROT_READ,
		    MAP_ANON | MAP_PRIVATE, -1, 0);
	}
	if ((uint64_t)off == DRM_PANTHOR_USER_MMIO_OFFSET_64BIT) {
		return mmap(NULL, len, PROT_READ, MAP_ANON | MAP_PRIVATE, -1, 0);
	}
	if ((uint64_t)off != 0 && ((uint64_t)off & ((1ull << PT_BO_MMAP_SHIFT) - 1)) == 0) {
		struct pt_hakios_mmap pm = { .offset = (uint64_t)off, .length = len, .prot = (uint32_t)prot };
		if (ioctl(fd, PT_HAKIOS_MMAP, &pm) == 0) {
			remember(fd);
			return (void *)(uintptr_t)pm.out_address;
		}
		if (errno != ENOTTY) {
			return MAP_FAILED;
		}
	}
	handle = (uint64_t)off;
	m.handle = handle;
	m.length = len;
	m.prot = (uint32_t)prot;
	m.padding = 0;
	m.out_address = 0;
	if (ioctl(fd, KB_HAKIOS_MMAP, &m) != 0) {
		return MAP_FAILED;
	}
	remember(fd);
	return (void *)(uintptr_t)m.out_address;
}

int
hakios_kb_munmap(void *addr, size_t len)
{
	struct kb_hakios_munmap u = { .address = (uint64_t)(uintptr_t)addr, .length = len };
	int list[KB_MAX_FD], n;

	pthread_mutex_lock(&lock);
	n = nfds;
	for (int i = 0; i < n; i++) {
		list[i] = fds[i];
	}
	pthread_mutex_unlock(&lock);
	for (int i = 0; i < n; i++) {
		struct pt_hakios_munmap pu = { .address = (uint64_t)(uintptr_t)addr };
		if (is_mali(list[i]) && (ioctl(list[i], KB_HAKIOS_MUNMAP, &u) == 0 || ioctl(list[i], PT_HAKIOS_MUNMAP, &pu) == 0)) {
			return 0;
		}
	}
	return munmap(addr, len);
}

int
hakios_kb_ioctl(int fd, unsigned long req, ...)
{
	va_list ap;
	void *arg;

	va_start(ap, req);
	arg = va_arg(ap, void *);
	va_end(ap);
	/* kbase's GET_GPUPROPS: _IOW(0x80, 3, { u64 buffer; u32 size; u32 flags; }) */
	if (((req >> 8) & 0xFF) == 0x80 && (req & 0xFF) == KB_GET_GPUPROPS_LINUX_NR && IOCPARM_LEN(req) == 16 && is_mali(fd)) {
		const struct { uint64_t buffer; uint32_t size, flags; } *in = arg;
		struct kb_hakios_props p = { .buffer = in->buffer, .size = in->size, .flags = in->flags };
		if (ioctl(fd, KB_HAKIOS_GET_GPUPROPS, &p) != 0) {
			return -1;
		}
		return (int)p.out_size;
	}
	return ioctl(fd, req, arg);
}

/* ---- libdrm, for Mesa's panthor backend (compat/xf86drm.h) ---- */

typedef struct {
	int version_major, version_minor, version_patchlevel;
	int name_len; char *name;
	int date_len; char *date;
	int desc_len; char *desc;
} hk_drm_version;

static int
drm_ioctl(int fd, unsigned long req, void *arg)
{
	int r;

	do {
		r = ioctl(fd, req, arg);
	} while (r == -1 && (errno == EINTR || errno == EAGAIN));
	return r;
}

static int
want_panthor(void)
{
	const char *e = getenv("HAKIOS_KMD");

	if (e != NULL && strcmp(e, "panthor") == 0) {
		return 1;
	}
	if (e != NULL && strcmp(e, "kbase") == 0) {
		return 0;
	}
	return access("/hakios/etc/gpu-panthor", F_OK) == 0 ||
	    access("/private/var/db/hakios-metal-cache/gpu-panthor", F_OK) == 0;
}

void *
drmGetVersion(int fd)
{
	char name[64] = { 0 }, date[64] = { 0 }, desc[128] = { 0 };
	struct drm_version v = { .name_len = sizeof(name) - 1, .name = (uintptr_t)name, .date_len = sizeof(date) - 1,
		.date = (uintptr_t)date, .desc_len = sizeof(desc) - 1, .desc = (uintptr_t)desc };
	hk_drm_version *out;

	if (!is_mali(fd) || !want_panthor() || drm_ioctl(fd, DRM_IOCTL_VERSION, &v) != 0) {
		return NULL;
	}
	out = calloc(1, sizeof(*out));
	if (out == NULL) {
		return NULL;
	}
	out->version_major = v.version_major;
	out->version_minor = v.version_minor;
	out->version_patchlevel = v.version_patchlevel;
	out->name = strdup(name);
	out->name_len = (int)strlen(name);
	out->date = strdup(date);
	out->date_len = (int)strlen(date);
	out->desc = strdup(desc);
	out->desc_len = (int)strlen(desc);
	return out;
}

void
drmFreeVersion(void *p)
{
	hk_drm_version *v = p;

	if (v != NULL) {
		free(v->name);
		free(v->date);
		free(v->desc);
		free(v);
	}
}

int
drmCloseBufferHandle(int fd, uint32_t handle)
{
	struct drm_gem_close c = { .handle = handle };

	return drm_ioctl(fd, DRM_IOCTL_GEM_CLOSE, &c);
}

int
drmSyncobjCreate(int fd, uint32_t flags, uint32_t *handle)
{
	struct drm_syncobj_create c = { .flags = flags };

	if (drm_ioctl(fd, DRM_IOCTL_SYNCOBJ_CREATE, &c) != 0) {
		return -1;
	}
	*handle = c.handle;
	return 0;
}

int
drmSyncobjDestroy(int fd, uint32_t handle)
{
	struct drm_syncobj_destroy d = { .handle = handle };

	return drm_ioctl(fd, DRM_IOCTL_SYNCOBJ_DESTROY, &d);
}

/* DRM's absolute CLOCK_MONOTONIC deadline -> the kernel's relative one (INT64_MAX: none, <= 0: poll) */
static int64_t
relative(int64_t abs_ns)
{
	struct timespec ts;
	int64_t now;

	if (abs_ns == INT64_MAX || abs_ns < 0) {
		return INT64_MAX;
	}
	clock_gettime(CLOCK_MONOTONIC, &ts);
	now = (int64_t)ts.tv_sec * 1000000000ll + ts.tv_nsec;
	return abs_ns > now ? abs_ns - now : 0;
}

static int
sync_wait(int fd, uint32_t *handles, uint64_t *points, unsigned n, int64_t timeout, unsigned flags, uint32_t *first)
{
	int r;

	for (;;) {
		if (points != NULL) {
			struct drm_syncobj_timeline_wait w = { .handles = (uintptr_t)handles, .points = (uintptr_t)points,
				.timeout_nsec = relative(timeout), .count_handles = n, .flags = flags };
			r = ioctl(fd, DRM_IOCTL_SYNCOBJ_TIMELINE_WAIT, &w);
			if (r == 0 && first != NULL) {
				*first = w.first_signaled;
			}
		} else {
			struct drm_syncobj_wait w = { .handles = (uintptr_t)handles, .timeout_nsec = relative(timeout),
				.count_handles = n, .flags = flags };
			r = ioctl(fd, DRM_IOCTL_SYNCOBJ_WAIT, &w);
			if (r == 0 && first != NULL) {
				*first = w.first_signaled;
			}
		}
		if (r == 0) {
			return 0;
		}
		if (errno != EINTR && errno != EAGAIN) {
			break;
		}
	}
	if (errno == ETIMEDOUT) {
		errno = ETIME;
	}
	return -errno;
}

int
drmSyncobjWait(int fd, uint32_t *handles, unsigned n, int64_t timeout, unsigned flags, uint32_t *first)
{
	return sync_wait(fd, handles, NULL, n, timeout, flags, first);
}

int
drmSyncobjTimelineWait(int fd, uint32_t *handles, uint64_t *points, unsigned n, int64_t timeout, unsigned flags,
    uint32_t *first)
{
	return sync_wait(fd, handles, points, n, timeout, flags, first);
}

int
drmSyncobjReset(int fd, const uint32_t *handles, uint32_t n)
{
	struct drm_syncobj_array a = { .handles = (uintptr_t)handles, .count_handles = n };

	return drm_ioctl(fd, DRM_IOCTL_SYNCOBJ_RESET, &a);
}

int
drmSyncobjSignal(int fd, const uint32_t *handles, uint32_t n)
{
	struct drm_syncobj_array a = { .handles = (uintptr_t)handles, .count_handles = n };

	return drm_ioctl(fd, DRM_IOCTL_SYNCOBJ_SIGNAL, &a);
}

int
drmSyncobjTimelineSignal(int fd, const uint32_t *handles, uint64_t *points, uint32_t n)
{
	struct drm_syncobj_timeline_array a = { .handles = (uintptr_t)handles, .points = (uintptr_t)points,
		.count_handles = n };

	return drm_ioctl(fd, DRM_IOCTL_SYNCOBJ_TIMELINE_SIGNAL, &a);
}

int
drmSyncobjQuery2(int fd, uint32_t *handles, uint64_t *points, uint32_t n, uint32_t flags)
{
	struct drm_syncobj_timeline_array a = { .handles = (uintptr_t)handles, .points = (uintptr_t)points,
		.count_handles = n, .flags = flags };

	return drm_ioctl(fd, DRM_IOCTL_SYNCOBJ_QUERY, &a);
}

int
drmSyncobjQuery(int fd, uint32_t *handles, uint64_t *points, uint32_t n)
{
	return drmSyncobjQuery2(fd, handles, points, n, 0);
}

int
drmSyncobjTransfer(int fd, uint32_t dst, uint64_t dst_point, uint32_t src, uint64_t src_point, uint32_t flags)
{
	struct drm_syncobj_transfer t = { .src_handle = src, .dst_handle = dst, .src_point = src_point,
		.dst_point = dst_point, .flags = flags };

	return drm_ioctl(fd, DRM_IOCTL_SYNCOBJ_TRANSFER, &t);
}

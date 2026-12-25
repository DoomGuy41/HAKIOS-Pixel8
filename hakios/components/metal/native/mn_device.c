/*
 * mn_device.c: Native Mali-G715 device, BO cache, linear pool, buffers,
 * textures (baked MALI_TEXTURE descriptors, IOSurface import, views, swizzles),
 * samplers (baked MALI_SAMPLER descriptors), and format tables.
 */
#include <dispatch/dispatch.h>
#include "mn_internal.h"
#include "drm-uapi/mali_kbase_ioctl.h"
#include <sys/ioctl.h>
#include <sys/mman.h>
#ifdef __APPLE__
#include <mach/mach.h>
#endif
#include <stdarg.h>
#ifdef __APPLE__
#include <dlfcn.h>
#include <signal.h>
#include <sys/ucontext.h>
#endif

_Thread_local const char *mn_compiling_shader;

#ifdef __APPLE__
static void
mn_fault_handler(int sig, siginfo_t *info, void *ctx_in)
{
	ucontext_t *uc = ctx_in;
	char path[256], line[1024];
	const char *pn = getprogname();
	snprintf(path, sizeof(path), "/private/var/tmp/mn-fault-%s.txt", pn ? pn : "proc");
	int n = snprintf(line, sizeof(line), "pid %d sig %d addr %p%s%s:",
	                 (int)getpid(), sig, info ? info->si_addr : NULL,
	                 mn_compiling_shader ? " compiling " : "",
	                 mn_compiling_shader ? mn_compiling_shader : "");
	uintptr_t pcs[8];
	unsigned np = 0;
	if (uc && uc->uc_mcontext) {
		pcs[np++] = (uintptr_t)__darwin_arm_thread_state64_get_pc(uc->uc_mcontext->__ss);
		pcs[np++] = (uintptr_t)__darwin_arm_thread_state64_get_lr(uc->uc_mcontext->__ss);
		uintptr_t fp = (uintptr_t)__darwin_arm_thread_state64_get_fp(uc->uc_mcontext->__ss);
		while (np < 8 && fp >= 0x100000000ull && (fp & 7) == 0) {
			uintptr_t *fr = (uintptr_t *)fp;
			uintptr_t next = fr[0], lr = fr[1] & 0x7fffffffffffull;
			if (!lr) break;
			pcs[np++] = lr;
			if (next <= fp || next - fp > 1024 * 1024) break;
			fp = next;
		}
	}
	for (unsigned i = 0; i < np && n < (int)sizeof(line) - 64; i++) {
		Dl_info di = {0};
		if (dladdr((void *)pcs[i], &di) && di.dli_fname) {
			const char *bn = strrchr(di.dli_fname, '/');
			n += snprintf(line + n, sizeof(line) - n, " %s+0x%lx(%s)",
			              bn ? bn + 1 : di.dli_fname,
			              (unsigned long)(pcs[i] - (uintptr_t)di.dli_fbase),
			              di.dli_sname ? di.dli_sname : "?");
		} else {
			n += snprintf(line + n, sizeof(line) - n, " 0x%lx", (unsigned long)pcs[i]);
		}
	}
	if (n < (int)sizeof(line) - 2) { line[n++] = '\n'; line[n] = 0; }
	int fd = open(path, O_WRONLY | O_CREAT | O_APPEND, 0666);
	if (fd >= 0) { (void)write(fd, line, (size_t)n); close(fd); }
	signal(sig, SIG_DFL);
	raise(sig);
}

static void
mn_install_fault_handler(void)
{
	struct sigaction sa = {0};
	sa.sa_sigaction = mn_fault_handler;
	sa.sa_flags = SA_SIGINFO | SA_RESETHAND;
	sigaction(SIGSEGV, &sa, NULL);
	sigaction(SIGBUS, &sa, NULL);
	sigaction(SIGILL, &sa, NULL);
	sigaction(SIGABRT, &sa, NULL);
}
#endif

/* ---------- Thread-local error ---------- */
static _Thread_local char mn_err_buf[256];

void
mn_fail(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(mn_err_buf, sizeof(mn_err_buf), fmt, ap);
	va_end(ap);
}

const char *
mn_last_error(void)
{
	return mn_err_buf;
}

const char *
hakios_metal_error(void)
{
	return mn_err_buf;
}

/* ---------- Resource ID table (for argument buffers) ---------- */
struct mn_id_slot {
	void *obj;
	int kind;
};

static pthread_mutex_t mn_id_lock = PTHREAD_MUTEX_INITIALIZER;
static struct mn_id_slot *mn_id_tab;
static unsigned mn_id_cap, mn_id_used;
#define MN_ID_GONE ((void *)(uintptr_t)1)

static unsigned
mn_id_hash(void *p)
{
	uint64_t x = (uint64_t)(uintptr_t)p;
	x ^= x >> 33;
	x *= 0xff51afd7ed558ccdull;
	x ^= x >> 33;
	return (unsigned)x;
}

static void
mn_id_put_locked(void *obj, int kind)
{
	if ((mn_id_used + 1) * 4 >= mn_id_cap * 3) {
		unsigned old_cap = mn_id_cap;
		struct mn_id_slot *old = mn_id_tab;
		mn_id_cap = old_cap ? old_cap * 2 : 1024;
		mn_id_tab = calloc(mn_id_cap, sizeof(*mn_id_tab));
		mn_id_used = 0;
		for (unsigned i = 0; i < old_cap; i++) {
			if (old[i].obj && old[i].obj != MN_ID_GONE)
				mn_id_put_locked(old[i].obj, old[i].kind);
		}
		free(old);
	}
	for (unsigned i = mn_id_hash(obj) & (mn_id_cap - 1);; i = (i + 1) & (mn_id_cap - 1)) {
		if (!mn_id_tab[i].obj || mn_id_tab[i].obj == MN_ID_GONE) {
			mn_id_tab[i].obj = obj;
			mn_id_tab[i].kind = kind;
			mn_id_used++;
			return;
		}
	}
}

uint64_t
mn_id_register(void *obj, int kind)
{
	pthread_mutex_lock(&mn_id_lock);
	mn_id_put_locked(obj, kind);
	pthread_mutex_unlock(&mn_id_lock);
	return (uint64_t)(uintptr_t)obj;
}

void
mn_id_unregister(void *obj)
{
	pthread_mutex_lock(&mn_id_lock);
	if (mn_id_cap) {
		for (unsigned i = mn_id_hash(obj) & (mn_id_cap - 1); mn_id_tab[i].obj;
		     i = (i + 1) & (mn_id_cap - 1)) {
			if (mn_id_tab[i].obj == obj) {
				mn_id_tab[i].obj = MN_ID_GONE;
				break;
			}
		}
	}
	pthread_mutex_unlock(&mn_id_lock);
}

/* one more reference, unless the last has been let go: then the object is being taken apart by another thread. (Taking it all
 * the same brought its memory back from the dead: it was put in the cache of free memory twice, given to two at once, and
 * unmapped by one under the other: cameracaptured's crash in memset, 23.12.) */
static bool
mn_ref_if_alive(_Atomic int *refcnt)
{
	int was = atomic_load(refcnt);

	while (was > 0) {
		if (atomic_compare_exchange_weak(refcnt, &was, was + 1))
			return true;
	}
	return false;
}

void *
mn_id_lookup(uint64_t id, int kind)
{
	void *obj = (void *)(uintptr_t)id;
	void *found = NULL;
	if (!obj || obj == MN_ID_GONE)
		return NULL;
	pthread_mutex_lock(&mn_id_lock);
	if (mn_id_cap) {
		for (unsigned i = mn_id_hash(obj) & (mn_id_cap - 1); mn_id_tab[i].obj;
		     i = (i + 1) & (mn_id_cap - 1)) {
			if (mn_id_tab[i].obj == obj) {
				/* (a texture comes held, for the caller to let go; one already on its way out is not found) */
				if (mn_id_tab[i].kind == kind && (kind != 1 || mn_ref_if_alive(&((struct mn_texture *)obj)->refcnt)))
					found = obj;
				break;
			}
		}
	}
	pthread_mutex_unlock(&mn_id_lock);
	return found;
}

/* ---------- Format table ---------- */
#define F(m, p, b)         { m, PIPE_FORMAT_##p, 1, 1, b, 0 }
#define C(m, p, w, h, b)   { m, PIPE_FORMAT_##p, w, h, b, MN_F_COMPRESSED }
#define ASTC(m, w, h, s)   C(m, ASTC_##w##x##h##s, w, h, 16)

static const struct mn_format mn_formats[] = {
	F(1, A8_UNORM, 1),
	F(10, R8_UNORM, 1), F(11, R8_SRGB, 1), F(12, R8_SNORM, 1), F(13, R8_UINT, 1), F(14, R8_SINT, 1),
	F(20, R16_UNORM, 2), F(22, R16_SNORM, 2), F(23, R16_UINT, 2), F(24, R16_SINT, 2), F(25, R16_FLOAT, 2),
	F(30, R8G8_UNORM, 2), F(31, R8G8_SRGB, 2), F(32, R8G8_SNORM, 2), F(33, R8G8_UINT, 2), F(34, R8G8_SINT, 2),
	F(40, B5G6R5_UNORM, 2), F(43, B5G5R5A1_UNORM, 2),
	F(53, R32_UINT, 4), F(54, R32_SINT, 4), F(55, R32_FLOAT, 4),
	F(60, R16G16_UNORM, 4), F(62, R16G16_SNORM, 4), F(63, R16G16_UINT, 4), F(64, R16G16_SINT, 4), F(65, R16G16_FLOAT, 4),
	F(70, R8G8B8A8_UNORM, 4), F(71, R8G8B8A8_SRGB, 4), F(72, R8G8B8A8_SNORM, 4), F(73, R8G8B8A8_UINT, 4),
	F(74, R8G8B8A8_SINT, 4), F(80, B8G8R8A8_UNORM, 4), F(81, B8G8R8A8_SRGB, 4),
	F(90, R10G10B10A2_UNORM, 4), F(91, R10G10B10A2_UINT, 4), F(92, R11G11B10_FLOAT, 4), F(93, R9G9B9E5_FLOAT, 4),
	F(94, B10G10R10A2_UNORM, 4),
	F(103, R32G32_UINT, 8), F(104, R32G32_SINT, 8), F(105, R32G32_FLOAT, 8),
	F(110, R16G16B16A16_UNORM, 8), F(112, R16G16B16A16_SNORM, 8), F(113, R16G16B16A16_UINT, 8),
	F(114, R16G16B16A16_SINT, 8), F(115, R16G16B16A16_FLOAT, 8),
	F(123, R32G32B32A32_UINT, 16), F(124, R32G32B32A32_SINT, 16), F(125, R32G32B32A32_FLOAT, 16),
	/* PVRTC 2bpp/4bpp: decoded to RGBA8 on upload (Mali has no hardware PVRTC) */
	F(160, R8G8B8A8_UNORM, 4), F(161, R8G8B8A8_SRGB, 4),
	F(162, R8G8B8A8_UNORM, 4), F(163, R8G8B8A8_SRGB, 4),
	F(164, R8G8B8A8_UNORM, 4), F(165, R8G8B8A8_SRGB, 4),
	F(166, R8G8B8A8_UNORM, 4), F(167, R8G8B8A8_SRGB, 4),
	C(170, ETC2_R11_UNORM, 4, 4, 8), C(172, ETC2_R11_SNORM, 4, 4, 8), C(174, ETC2_RG11_UNORM, 4, 4, 16),
	C(176, ETC2_RG11_SNORM, 4, 4, 16), C(178, ETC2_RGBA8, 4, 4, 16), C(179, ETC2_SRGBA8, 4, 4, 16),
	C(180, ETC2_RGB8, 4, 4, 8), C(181, ETC2_SRGB8, 4, 4, 8), C(182, ETC2_RGB8A1, 4, 4, 8), C(183, ETC2_SRGB8A1, 4, 4, 8),
	ASTC(186, 4, 4, _SRGB), ASTC(187, 5, 4, _SRGB), ASTC(188, 5, 5, _SRGB), ASTC(189, 6, 5, _SRGB), ASTC(190, 6, 6, _SRGB),
	ASTC(192, 8, 5, _SRGB), ASTC(193, 8, 6, _SRGB), ASTC(194, 8, 8, _SRGB), ASTC(195, 10, 5, _SRGB),
	ASTC(196, 10, 6, _SRGB), ASTC(197, 10, 8, _SRGB), ASTC(198, 10, 10, _SRGB), ASTC(199, 12, 10, _SRGB),
	ASTC(200, 12, 12, _SRGB),
	ASTC(204, 4, 4, ), ASTC(205, 5, 4, ), ASTC(206, 5, 5, ), ASTC(207, 6, 5, ), ASTC(208, 6, 6, ), ASTC(210, 8, 5, ),
	ASTC(211, 8, 6, ), ASTC(212, 8, 8, ), ASTC(213, 10, 5, ), ASTC(214, 10, 6, ), ASTC(215, 10, 8, ), ASTC(216, 10, 10, ),
	ASTC(217, 12, 10, ), ASTC(218, 12, 12, ),
	{ 240, PIPE_FORMAT_R8G8_UNORM, 1, 1, 2, 0 }, /* GBGR422 */
	{ 241, PIPE_FORMAT_R8G8_UNORM, 1, 1, 2, 0 }, /* BGRG422 */
	{ 250, PIPE_FORMAT_Z16_UNORM, 1, 1, 2, MN_F_DEPTH },
	{ 252, PIPE_FORMAT_Z32_FLOAT, 1, 1, 4, MN_F_DEPTH },
	{ 253, PIPE_FORMAT_S8_UINT, 1, 1, 1, MN_F_STENCIL },
	{ 260, PIPE_FORMAT_Z32_FLOAT, 1, 1, 4, MN_F_DEPTH | MN_F_STENCIL } /* (its depth; stencil: mn_texture's s_image) */,
	{ 261, PIPE_FORMAT_S8_UINT, 1, 1, 1, MN_F_STENCIL },
	/* the 32-bit extended-range formats: 8 bits a colour, as the kernel makes their surfaces ('&w3r', 'w30r' -> 'BGRA', MiniIOSurface.cpp)
	 * and as the window server reads them. As 10:10:10:2 the live Astronomy wallpapers were noise (2026-12-22) */
	{ 550, PIPE_FORMAT_B8G8R8A8_UNORM, 1, 1, 4, 0 }, /* BGR10_XR */
	{ 551, PIPE_FORMAT_B8G8R8A8_SRGB, 1, 1, 4, 0 }, /* BGR10_XR_sRGB */
	{ 552, PIPE_FORMAT_R16G16B16A16_FLOAT, 1, 1, 8, 0 }, /* BGRA10_XR */
	{ 553, PIPE_FORMAT_R16G16B16A16_FLOAT, 1, 1, 8, 0 }, /* BGRA10_XR_sRGB */
	{ 554, PIPE_FORMAT_B8G8R8A8_UNORM, 1, 1, 4, 0 }, /* BGR10_XR_alt */
	{ 555, PIPE_FORMAT_B8G8R8A8_SRGB, 1, 1, 4, 0 }, /* BGR10_XR_sRGB_alt */
};
#undef F
#undef C
#undef ASTC

const struct mn_format *
mn_find_format(unsigned mtl)
{
	for (unsigned i = 0; i < ARRAY_SIZE(mn_formats); i++) {
		if (mn_formats[i].mtl == mtl)
			return &mn_formats[i];
	}
	return NULL;
}

int
hakios_metal_format_block(unsigned pixel_format, unsigned *block_w, unsigned *block_h, unsigned *bytes)
{
	const struct mn_format *f = mn_find_format(pixel_format);
	if (!f) {
		mn_fail("pixel format %u: not supported", pixel_format);
		return 0;
	}
	if (block_w) *block_w = f->bw;
	if (block_h) *block_h = f->bh;
	if (bytes) *bytes = f->bytes;
	return 1;
}

enum pipe_format
mn_vertex_format(unsigned v)
{
	static const enum pipe_format t[56] = {
		[1] = PIPE_FORMAT_R8G8_UINT, [2] = PIPE_FORMAT_R8G8B8_UINT, [3] = PIPE_FORMAT_R8G8B8A8_UINT,
		[4] = PIPE_FORMAT_R8G8_SINT, [5] = PIPE_FORMAT_R8G8B8_SINT, [6] = PIPE_FORMAT_R8G8B8A8_SINT,
		[7] = PIPE_FORMAT_R8G8_UNORM, [8] = PIPE_FORMAT_R8G8B8_UNORM, [9] = PIPE_FORMAT_R8G8B8A8_UNORM,
		[10] = PIPE_FORMAT_R8G8_SNORM, [11] = PIPE_FORMAT_R8G8B8_SNORM, [12] = PIPE_FORMAT_R8G8B8A8_SNORM,
		[13] = PIPE_FORMAT_R16G16_UINT, [14] = PIPE_FORMAT_R16G16B16_UINT, [15] = PIPE_FORMAT_R16G16B16A16_UINT,
		[16] = PIPE_FORMAT_R16G16_SINT, [17] = PIPE_FORMAT_R16G16B16_SINT, [18] = PIPE_FORMAT_R16G16B16A16_SINT,
		[19] = PIPE_FORMAT_R16G16_UNORM, [20] = PIPE_FORMAT_R16G16B16_UNORM, [21] = PIPE_FORMAT_R16G16B16A16_UNORM,
		[22] = PIPE_FORMAT_R16G16_SNORM, [23] = PIPE_FORMAT_R16G16B16_SNORM, [24] = PIPE_FORMAT_R16G16B16A16_SNORM,
		[25] = PIPE_FORMAT_R16G16_FLOAT, [26] = PIPE_FORMAT_R16G16B16_FLOAT, [27] = PIPE_FORMAT_R16G16B16A16_FLOAT,
		[28] = PIPE_FORMAT_R32_FLOAT, [29] = PIPE_FORMAT_R32G32_FLOAT, [30] = PIPE_FORMAT_R32G32B32_FLOAT,
		[31] = PIPE_FORMAT_R32G32B32A32_FLOAT,
		[32] = PIPE_FORMAT_R32_SINT, [33] = PIPE_FORMAT_R32G32_SINT, [34] = PIPE_FORMAT_R32G32B32_SINT,
		[35] = PIPE_FORMAT_R32G32B32A32_SINT,
		[36] = PIPE_FORMAT_R32_UINT, [37] = PIPE_FORMAT_R32G32_UINT, [38] = PIPE_FORMAT_R32G32B32_UINT,
		[39] = PIPE_FORMAT_R32G32B32A32_UINT,
		[40] = PIPE_FORMAT_R10G10B10A2_SNORM, [41] = PIPE_FORMAT_R10G10B10A2_UNORM,
		[42] = PIPE_FORMAT_B8G8R8A8_UNORM,
		[45] = PIPE_FORMAT_R8_UINT, [46] = PIPE_FORMAT_R8_SINT, [47] = PIPE_FORMAT_R8_UNORM, [48] = PIPE_FORMAT_R8_SNORM,
		[49] = PIPE_FORMAT_R16_UINT, [50] = PIPE_FORMAT_R16_SINT, [51] = PIPE_FORMAT_R16_UNORM, [52] = PIPE_FORMAT_R16_SNORM,
		[53] = PIPE_FORMAT_R16_FLOAT,
	};
	return v < ARRAY_SIZE(t) ? t[v] : PIPE_FORMAT_NONE;
}

/*
 * ---------- BO allocator + bucket cache (10 s TTL) ----------
 * The window server's cache holds the full-screen targets (12-23 MB each) of an animation: Control Center and the
 * notifications took some 600 new buffers a second from the kernel, each cleared and mapped, 0.2 s of every second
 * (2026-12-23). Over the cap the buffers unused for longest go. With 256 MB it was still too small: the notifications have
 * up to 700 MB in use and in the cache together, so every opening took 20-40 of 4-24 MB from the kernel again, 1-4 ms each
 * and several in one frame (2026-12-25). bo_cache_keep stays past the ten seconds, for the first gesture after a pause.
 */
#define MN_BO_CACHE_MAX_BO (32u * 1024 * 1024)
#define MN_BO_CACHE_TTL (10ull * 1000000000ull)

static int
mn_bo_bucket(size_t size)
{
	if (size <= 4096) return 0;
	unsigned b = 64 - (unsigned)__builtin_clzll(size - 1);
	if (b < 12) return 0;
	b -= 12;
	return b < MN_BO_BUCKETS ? (int)b : -1;
}

static size_t
mn_bo_round_size(size_t size, uint64_t page_sz)
{
	if (size < page_sz)
		size = page_sz;
	/* Round to power-of-2 up to 16 MB for high cache reuse */
	if (size <= (16u * 1024 * 1024)) {
		size_t p = page_sz;
		while (p < size)
			p <<= 1;
		return p;
	}
	return ALIGN_POT(size, 4u * 1024 * 1024);
}

static pthread_mutex_t mn_host_lock = PTHREAD_MUTEX_INITIALIZER;

/* the kernel cleans a program's own pages by their physical addresses: the program may have unmapped them by now */
static void
mn_host_sync(struct mn_bo *bo, const void *at, size_t len, uint32_t type)
{
	struct kbase_ioctl_mem_sync s = { .handle = bo->gpu, .user_addr = bo->gpu + ((uintptr_t)at - (uintptr_t)bo->cpu), .size = len, .type = type };
	pthread_mutex_lock(&mn_host_lock);   /* (the kernel passes over a region another thread is syncing) */
	ioctl(bo->dev->kdev->fd, KBASE_IOCTL_MEM_SYNC, &s);
	pthread_mutex_unlock(&mn_host_lock);
}

void
mn_bo_clean(struct mn_bo *bo, const void *at, size_t len)
{
	if (bo->host_va)
		mn_host_sync(bo, at, len, BASE_SYNCSET_OP_MSYNC);
	else
		mn_cache_clean_range(at, len);
}

void
mn_bo_inval(struct mn_bo *bo, const void *at, size_t len)
{
	if (bo->host_va)
		mn_host_sync(bo, at, len, BASE_SYNCSET_OP_CSYNC);
	else
		mn_cache_inval_range(at, len);
}

static void
mn_bo_destroy_now(struct mn_bo *bo)
{
	struct mn_device *dev = bo->dev;
	if (!bo->imported)
		atomic_fetch_sub(&dev->allocated_bytes, bo->size);
	if (bo->kmod_bo) {
		pthread_mutex_lock(&dev->vm_lock);
		pan_kmod_bo_put(bo->kmod_bo);
		pthread_mutex_unlock(&dev->vm_lock);
	}
#ifdef __APPLE__
	/* Release IOSurface AFTER kbase has unmapped GPU PTEs so Mach VM cannot
	 * reuse the CPU VA for a SAME_VA BO before ctx_unmap_pt completes. */
	if (bo->iosurf_ref)
		CFRelease(bo->iosurf_ref);
#endif
	if (bo->host_va) {
		struct kbase_ioctl_mem_free fr = { .gpu_addr = bo->gpu };
		ioctl(dev->kdev->fd, KBASE_IOCTL_MEM_FREE, &fr);
		munmap(bo->host_va, bo->size);
	}
	if (bo->host_free)
		bo->host_free(bo->host_free_ctx);
	free(bo);
}

/* what is to go out of the cache, as a list for mn_bo_destroy_list() once the lock is let go: the kernel takes its time */
static struct mn_bo *
mn_bo_cache_trim_locked(struct mn_device *dev, uint64_t now)
{
	struct mn_bo *out = NULL;

	for (int i = 0; i < MN_BO_BUCKETS; i++) {
		struct mn_bo **pp = &dev->bo_buckets[i];
		while (*pp && (int64_t)(now - (*pp)->free_ns) <= (int64_t)MN_BO_CACHE_TTL)
			pp = &(*pp)->pool_next;
		while (*pp && dev->bo_cache_bytes > dev->bo_cache_keep) {       /* (the newest are in front: from here on all are too old) */
			struct mn_bo *b = *pp;
			*pp = b->pool_next;
			dev->bo_cache_bytes -= b->size;
			b->pool_next = out;
			out = b;
		}
	}
	if (dev->bo_cache_bytes <= dev->bo_cache_cap)
		return out;
	while (dev->bo_cache_bytes > dev->bo_cache_cap - dev->bo_cache_cap / 8) {
		struct mn_bo **oldest = NULL;

		for (int i = 0; i < MN_BO_BUCKETS; i++) {
			struct mn_bo **pp = &dev->bo_buckets[i];
			if (!*pp)
				continue;
			while ((*pp)->pool_next)
				pp = &(*pp)->pool_next;
			if (!oldest || (*pp)->free_ns < (*oldest)->free_ns)
				oldest = pp;
		}
		if (!oldest)
			break;
		struct mn_bo *b = *oldest;
		*oldest = NULL;
		dev->bo_cache_bytes -= b->size;
		b->pool_next = out;
		out = b;
	}
	return out;
}

static void
mn_bo_destroy_list(struct mn_bo *b)
{
	while (b) {
		struct mn_bo *next = b->pool_next;
		mn_bo_destroy_now(b);
		b = next;
	}
}

static struct mn_bo *
mn_bo_alloc_as(struct mn_device *dev, size_t size, uint32_t kmod_flags, bool cached, bool zeroed)
{
	size_t alloc_sz = mn_bo_round_size(size, dev->page_size);
	uint32_t flags = kmod_flags;
	if (cached && !(flags & (PAN_KMOD_BO_FLAG_EXECUTABLE | PAN_KMOD_BO_FLAG_GPU_UNCACHED | PAN_KMOD_BO_FLAG_NO_MMAP)))
		flags |= PAN_KMOD_BO_FLAG_WB_MMAP;

	/* Try bucket cache for normal data BOs */
	int bkt = mn_bo_bucket(alloc_sz);
	if (bkt >= 0 && !(flags & (PAN_KMOD_BO_FLAG_EXECUTABLE | PAN_KMOD_BO_FLAG_GPU_UNCACHED))) {
		pthread_mutex_lock(&dev->bo_cache_lock);
		struct mn_bo **pp = &dev->bo_buckets[bkt];
		while (*pp) {
			struct mn_bo *b = *pp;
			if (b->size == alloc_sz && b->flags == flags && b->cached == cached) {
				*pp = b->pool_next;
				b->pool_next = NULL;
				dev->bo_cache_bytes -= b->size;
				pthread_mutex_unlock(&dev->bo_cache_lock);
				atomic_store(&b->refcnt, 1);
				atomic_fetch_add(&dev->buf_reused, 1);
				if (b->cpu && zeroed) {
					memset(b->cpu, 0, b->size);
					if (b->cached)
						mn_cache_clean_range(b->cpu, b->size);
				}
				return b;
			}
			pp = &b->pool_next;
		}
		pthread_mutex_unlock(&dev->bo_cache_lock);
	}

	pthread_mutex_lock(&dev->vm_lock);
	struct pan_kmod_bo *kbo = pan_kmod_bo_alloc(dev->kdev, dev->vm, alloc_sz, flags);
	if (!kbo) {
		pthread_mutex_unlock(&dev->vm_lock);
		mn_fail("pan_kmod_bo_alloc(%zu, 0x%x) failed", alloc_sz, flags);
		return NULL;
	}

	void *cpu = NULL;
	if (!(flags & PAN_KMOD_BO_FLAG_NO_MMAP)) {
		cpu = pan_kmod_bo_mmap(kbo, PROT_READ | PROT_WRITE, MAP_SHARED, NULL);
		if (cpu == MAP_FAILED) {
			pan_kmod_bo_put(kbo);
			pthread_mutex_unlock(&dev->vm_lock);
			mn_fail("pan_kmod_bo_mmap(%zu) failed: %s", alloc_sz, strerror(errno));
			return NULL;
		}
	}

	struct pan_kmod_vm_op op = {
		.type = PAN_KMOD_VM_OP_TYPE_MAP,
		.va = { .start = PAN_KMOD_VM_MAP_AUTO_VA, .size = alloc_sz },
		.map = { .bo = kbo, .bo_offset = 0 },
	};
	if (pan_kmod_vm_bind(dev->vm, PAN_KMOD_VM_OP_MODE_IMMEDIATE, &op, 1)) {
		pan_kmod_bo_put(kbo);
		pthread_mutex_unlock(&dev->vm_lock);
		mn_fail("pan_kmod_vm_bind(%zu) failed", alloc_sz);
		return NULL;
	}
	pthread_mutex_unlock(&dev->vm_lock);

	struct mn_bo *bo = calloc(1, sizeof(*bo));
	bo->dev = dev;
	bo->kmod_bo = kbo;
	bo->cpu = cpu;
	bo->gpu = op.va.start;
	bo->size = alloc_sz;
	bo->flags = flags;
	bo->cached = cached;
	atomic_store(&bo->refcnt, 1);
	atomic_fetch_add(&dev->allocated_bytes, alloc_sz);
	atomic_fetch_add(&dev->buf_made, 1);
	atomic_fetch_add(&dev->buf_made_bytes, alloc_sz);
	return bo;
}

struct mn_bo *
mn_bo_import_host(struct mn_device *dev, void *host_ptr, size_t size)
{
	uintptr_t page_mask = (uintptr_t)dev->page_size - 1;
	uintptr_t aligned = (uintptr_t)host_ptr & ~page_mask;
	size_t off = (uintptr_t)host_ptr - aligned;
	size_t aligned_sz = ALIGN_POT(size + off, dev->page_size);

	pthread_mutex_lock(&dev->vm_lock);
	struct pan_kmod_bo *kbo = kbase_kmod_bo_import_host(dev->kdev, (void *)aligned, aligned_sz);
	if (!kbo) {
		pthread_mutex_unlock(&dev->vm_lock);
		mn_fail("kbase_kmod_bo_import_host(%p, %zu) failed", (void *)aligned, aligned_sz);
		return NULL;
	}

	struct pan_kmod_vm_op op = {
		.type = PAN_KMOD_VM_OP_TYPE_MAP,
		.va = { .start = (uint64_t)aligned, .size = aligned_sz },
		.map = { .bo = kbo, .bo_offset = 0 },
	};
	if (pan_kmod_vm_bind(dev->vm, PAN_KMOD_VM_OP_MODE_IMMEDIATE, &op, 1)) {
		pan_kmod_bo_put(kbo);
		pthread_mutex_unlock(&dev->vm_lock);
		mn_fail("pan_kmod_vm_bind(import %zu) failed", aligned_sz);
		return NULL;
	}
	pthread_mutex_unlock(&dev->vm_lock);

	struct mn_bo *bo = calloc(1, sizeof(*bo));
	bo->dev = dev;
	bo->kmod_bo = kbo;
	bo->cpu = (void *)aligned;
	bo->gpu = op.va.start;
	bo->size = aligned_sz;
	bo->imported = true;
	bo->cached = true;
	atomic_store(&bo->refcnt, 1);
	return bo;
}

void
mn_bo_ref(struct mn_bo *bo)
{
	if (bo)
		atomic_fetch_add(&bo->refcnt, 1);
}

struct mn_bo *
mn_bo_alloc(struct mn_device *dev, size_t size, uint32_t kmod_flags, bool cached)
{
	return mn_bo_alloc_as(dev, size, kmod_flags, cached, true);
}

/* a texture's memory: Metal promises nothing of what a new texture holds. Only the window server is taken at that word
 * (what it draws into it draws whole); other programs still get zeros, as they always have from the kernel. */
static struct mn_bo *
mn_bo_alloc_texture(struct mn_device *dev, size_t size)
{
	return mn_bo_alloc_as(dev, size, 0, false, !dev->window_server);
}

/* Buffers nobody took again in MN_BO_CACHE_TTL are given back, also in a process that does nothing more: trimming only when
 * the cache is over its cap left up to 48 MB in every process that had once drawn. One timer at a time, while there are any. */
static void
mn_bo_cache_tick(void *ctx)
{
	struct mn_device *dev = ctx;
	pthread_mutex_lock(&dev->bo_cache_lock);
	struct mn_bo *old = mn_bo_cache_trim_locked(dev, mn_now_ns());
	dev->bo_cache_timed = dev->bo_cache_bytes > dev->bo_cache_keep;
	const bool more = dev->bo_cache_timed;
	pthread_mutex_unlock(&dev->bo_cache_lock);
	mn_bo_destroy_list(old);
	if (more)
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(MN_BO_CACHE_TTL / 2)),
		                 dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), dev, mn_bo_cache_tick);
}

void
mn_bo_unref(struct mn_bo *bo)
{
	if (!bo)
		return;
	if (atomic_fetch_sub(&bo->refcnt, 1) > 1)
		return;

	struct mn_device *dev = bo->dev;
	int bkt = mn_bo_bucket(bo->size);
	if (!bo->imported && bkt >= 0 && bo->size <= MN_BO_CACHE_MAX_BO &&
	    !(bo->flags & (PAN_KMOD_BO_FLAG_EXECUTABLE | PAN_KMOD_BO_FLAG_GPU_UNCACHED))) {
		uint64_t now = mn_now_ns();
		struct mn_bo *old = NULL;
		pthread_mutex_lock(&dev->bo_cache_lock);
		bo->free_ns = now;
		bo->pool_next = dev->bo_buckets[bkt];
		dev->bo_buckets[bkt] = bo;
		dev->bo_cache_bytes += bo->size;
		if (dev->bo_cache_bytes > dev->bo_cache_cap)
			old = mn_bo_cache_trim_locked(dev, now);
		const bool time_it = !dev->bo_cache_timed && dev->bo_cache_bytes > dev->bo_cache_keep;
		dev->bo_cache_timed |= time_it;
		pthread_mutex_unlock(&dev->bo_cache_lock);
		mn_bo_destroy_list(old);
		if (time_it)
			dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, (int64_t)MN_BO_CACHE_TTL),
			                 dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), dev, mn_bo_cache_tick);
		return;
	}
	mn_bo_destroy_now(bo);
}

/* ---------- Linear bump pool ---------- */
void
mn_pool_init(struct mn_pool *p, struct mn_device *dev, uint32_t bo_flags, size_t chunk_size)
{
	p->dev = dev;
	p->bo_flags = bo_flags;
	p->chunk_size = chunk_size;
	p->head = NULL;
}

void
mn_pool_reset(struct mn_pool *p)
{
	struct mn_pool_chunk *c = p->head;
	if (!c)
		return;
	/* Keep the first chunk for reuse, free any overflow chunks back to BO cache */
	struct mn_pool_chunk *extra = c->next;
	c->next = NULL;
	c->pos = 0;
	while (extra) {
		struct mn_pool_chunk *n = extra->next;
		mn_bo_unref(extra->bo);
		free(extra);
		extra = n;
	}
}

void
mn_pool_fini(struct mn_pool *p)
{
	struct mn_pool_chunk *c = p->head;
	p->head = NULL;
	while (c) {
		struct mn_pool_chunk *n = c->next;
		mn_bo_unref(c->bo);
		free(c);
		c = n;
	}
}

struct mn_ptr
mn_pool_alloc(struct mn_pool *p, size_t size, size_t align)
{
	if (align < 16)
		align = 16;
	struct mn_pool_chunk *c = p->head;
	if (c) {
		size_t off = ALIGN_POT(c->pos, align);
		if (off + size <= c->bo->size) {
			c->pos = off + size;
			return (struct mn_ptr){
				.cpu = (uint8_t *)c->bo->cpu + off,
				.gpu = c->bo->gpu + off,
			};
		}
	}
	size_t csz = p->chunk_size;
	if (size + align > csz)
		csz = ALIGN_POT(size + align, p->dev->page_size);
	struct mn_bo *bo = mn_bo_alloc(p->dev, csz, p->bo_flags, false);
	if (!bo)
		return (struct mn_ptr){ NULL, 0 };
	struct mn_pool_chunk *nc = calloc(1, sizeof(*nc));
	nc->bo = bo;
	nc->pos = size;
	nc->next = p->head;
	p->head = nc;
	return (struct mn_ptr){ .cpu = bo->cpu, .gpu = bo->gpu };
}

/* ---------- Device open / close ---------- */
static struct mn_device *mn_global_dev;
static pthread_mutex_t mn_global_lock = PTHREAD_MUTEX_INITIALIZER;

static void
mn_init_proc_and_cache(struct mn_device *dev)
{
	const char *pn = getprogname();
	snprintf(dev->proc_name, sizeof(dev->proc_name), "%s", pn ? pn : "proc");
	dev->window_server = strcmp(dev->proc_name, "backboardd") == 0;
	dev->bo_cache_cap = (dev->window_server ? 640ull : 96ull) * 1024 * 1024;
	dev->bo_cache_keep = (dev->window_server ? 224ull : 0ull) * 1024 * 1024;

	const char *cdir = getenv("MESA_SHADER_CACHE_DIR");
	if (cdir && cdir[0]) {
		snprintf(dev->cache_dir, sizeof(dev->cache_dir), "%s", cdir);
	} else {
		snprintf(dev->cache_dir, sizeof(dev->cache_dir),
		         "/private/var/db/hakios-metal-cache/%u/native", (unsigned)getuid());
		mkdir("/private/var/db/hakios-metal-cache", 0777);
		char uid_dir[256];
		snprintf(uid_dir, sizeof(uid_dir), "/private/var/db/hakios-metal-cache/%u", (unsigned)getuid());
		mkdir(uid_dir, 0777);
		mkdir(dev->cache_dir, 0777);
	}
}

hakios_metal_device *
hakios_metal_open(void)
{
	pthread_mutex_lock(&mn_global_lock);
	if (mn_global_dev) {
		pthread_mutex_unlock(&mn_global_lock);
		return (hakios_metal_device *)mn_global_dev;
	}

	glsl_type_singleton_init_or_ref();

	int fd = open("/dev/mali0", O_RDWR | O_CLOEXEC);
	if (fd < 0) {
		mn_fail("open /dev/mali0 failed: %s", strerror(errno));
		pthread_mutex_unlock(&mn_global_lock);
		return NULL;
	}

	struct pan_kmod_dev *kdev =
		pan_kmod_dev_create_with_driver(fd, PAN_KMOD_DEV_FLAG_OWNS_FD, "kbase", NULL, NULL);
	if (!kdev) {
		close(fd);
		mn_fail("pan_kmod_dev_create_with_driver(kbase) failed");
		pthread_mutex_unlock(&mn_global_lock);
		return NULL;
	}

	struct pan_kmod_vm *vm = pan_kmod_vm_create(kdev, PAN_KMOD_VM_FLAG_AUTO_VA, 0, 0);
	if (!vm) {
		pan_kmod_dev_destroy(kdev);
		mn_fail("pan_kmod_vm_create failed");
		pthread_mutex_unlock(&mn_global_lock);
		return NULL;
	}

	struct mn_device *dev = calloc(1, sizeof(*dev));
	dev->fd = fd;
	dev->kdev = kdev;
	dev->vm = vm;
	dev->gpu_id = kdev->props.gpu_id ? kdev->props.gpu_id : MN_GPU_ID;
	dev->gpu_variant = kdev->props.gpu_variant ? kdev->props.gpu_variant : MN_GPU_VARIANT;
	dev->arch = pan_arch(dev->gpu_id);
	dev->model = pan_get_model(dev->gpu_id, dev->gpu_variant);
	dev->tib_size = dev->model ? pan_query_optimal_tib_size(dev->arch, dev->model) : 32768;
	dev->max_tiler_levels = 8;
	dev->page_size = kbase_kmod_page_size();
	if (dev->page_size < 4096)
		dev->page_size = 4096;

	pthread_mutex_init(&dev->lock, NULL);
	pthread_mutex_init(&dev->vm_lock, NULL);
	pthread_mutex_init(&dev->bo_cache_lock, NULL);
	pthread_mutex_init(&dev->pass_lock, NULL);
	pthread_mutex_init(&dev->static_lock, NULL);
	pthread_mutex_init(&dev->surf_lock, NULL);

	mn_pool_init(&dev->exec_pool, dev, PAN_KMOD_BO_FLAG_EXECUTABLE, 256 * 1024);
	mn_pool_init(&dev->static_pool, dev, 0, 256 * 1024);

	/* Sample positions table */
	dev->sample_pos_bo = mn_bo_alloc(dev, pan_sample_positions_buffer_size(), 0, false);
	if (dev->sample_pos_bo) {
		pan_upload_sample_positions(dev->sample_pos_bo->cpu);
		dev->sample_pos_gpu = dev->sample_pos_bo->gpu;
	}

	/* Null descriptors + dummy sampler (for txf) */
	dev->null_desc_bo = mn_bo_alloc(dev, 4096, 0, false);
	if (dev->null_desc_bo) {
		memset(dev->null_desc_bo->cpu, 0, 4096);
		dev->null_tex_gpu = dev->null_desc_bo->gpu;
		struct mali_sampler_packed *ds =
			(struct mali_sampler_packed *)((uint8_t *)dev->null_desc_bo->cpu + 64);
		pan_pack(ds, SAMPLER, cfg) {
			cfg.magnify_nearest = true;
			cfg.minify_nearest = true;
			cfg.normalized_coordinates = false;
			cfg.wrap_mode_s = MALI_WRAP_MODE_CLAMP_TO_EDGE;
			cfg.wrap_mode_t = MALI_WRAP_MODE_CLAMP_TO_EDGE;
			cfg.wrap_mode_r = MALI_WRAP_MODE_CLAMP_TO_EDGE;
		}
		dev->dummy_sampler_gpu = dev->null_desc_bo->gpu + 64;
	}

	mn_init_proc_and_cache(dev);
#ifdef __APPLE__
	mn_install_fault_handler();
#endif
	dev->stats_last_ns = mn_now_ns();
	mn_global_dev = dev;

	mn_device_init_internals(dev);

	fprintf(stderr, "HakiosMetal-native: opened Mali arch %u (gpu_id 0x%" PRIx64 ") for %s\n",
	        dev->arch, dev->gpu_id, dev->proc_name);

	pthread_mutex_unlock(&mn_global_lock);
	return (hakios_metal_device *)dev;
}

bool
hakios_metal_chip_known(uint32_t chip)
{
	(void)chip;
	return true;
}

hakios_metal_device *
hakios_metal_open_fake(void)
{
	mn_fail("fake GPU not supported in native Mali driver");
	return NULL;
}

void
hakios_metal_close(hakios_metal_device *device)
{
	(void)device; /* Process-lifetime singleton */
}

uint64_t
hakios_metal_gpu_id(hakios_metal_device *device)
{
	struct mn_device *dev = (struct mn_device *)device;
	return dev ? dev->gpu_id : MN_GPU_ID;
}

int
hakios_metal_has_compiler(void)
{
	return 1;
}

const char *
hakios_metal_compiler_build(void)
{
	return "hakios-mali-native-v11-2";
}

unsigned
hakios_metal_cache_prune(void)
{
	return 0;
}

uint64_t
hakios_metal_device_allocated_bytes(hakios_metal_device *device)
{
	struct mn_device *dev = (struct mn_device *)device;
	return dev ? atomic_load(&dev->allocated_bytes) : 0;
}

void
hakios_metal_buffer_counts(unsigned *made, unsigned *reused, unsigned long long *bytes)
{
	struct mn_device *dev = mn_global_dev;
	if (made) *made = dev ? atomic_exchange(&dev->buf_made, 0) : 0;
	if (reused) *reused = dev ? atomic_exchange(&dev->buf_reused, 0) : 0;
	if (bytes) *bytes = dev ? atomic_exchange(&dev->buf_made_bytes, 0) : 0;
}

/* ---------- Buffers ---------- */
void
mn_buffer_ref(struct mn_buffer *b)
{
	if (b) atomic_fetch_add(&b->refcnt, 1);
}

/* ---------- Live buffer VA table (for argument buffer pointers) ---------- */
static pthread_mutex_t mn_va_lock = PTHREAD_MUTEX_INITIALIZER;
static struct mn_buffer **mn_va_bufs;
static unsigned mn_va_cnt, mn_va_cap;

static void
mn_va_register_buf(struct mn_buffer *b)
{
	if (!b || !b->bo) return;
	pthread_mutex_lock(&mn_va_lock);
	if (mn_va_cnt == mn_va_cap) {
		mn_va_cap = mn_va_cap ? mn_va_cap * 2 : 256;
		mn_va_bufs = realloc(mn_va_bufs, mn_va_cap * sizeof(*mn_va_bufs));
	}
	mn_va_bufs[mn_va_cnt++] = b;
	pthread_mutex_unlock(&mn_va_lock);
}

static void
mn_va_unregister_buf(struct mn_buffer *b)
{
	if (!b) return;
	pthread_mutex_lock(&mn_va_lock);
	for (unsigned i = 0; i < mn_va_cnt; i++) {
		if (mn_va_bufs[i] == b) {
			mn_va_bufs[i] = mn_va_bufs[--mn_va_cnt];
			break;
		}
	}
	pthread_mutex_unlock(&mn_va_lock);
}

/* the buffer comes held, for the caller to let go */
struct mn_buffer *
mn_va_find_buf(uint64_t va, uint64_t *out_off)
{
	if (!va) return NULL;
	pthread_mutex_lock(&mn_va_lock);
	for (unsigned i = 0; i < mn_va_cnt; i++) {
		struct mn_buffer *b = mn_va_bufs[i];
		if (b && b->bo && va >= b->bo->gpu && va < b->bo->gpu + b->length && mn_ref_if_alive(&b->refcnt)) {
			if (out_off) *out_off = va - b->bo->gpu;
			pthread_mutex_unlock(&mn_va_lock);
			return b;
		}
	}
	pthread_mutex_unlock(&mn_va_lock);
	return NULL;
}

void
mn_buffer_unref(struct mn_buffer *b)
{
	if (!b) return;
	if (atomic_fetch_sub(&b->refcnt, 1) > 1) return;
	mn_va_unregister_buf(b);
	if (b->host) {                                          /* the pages go back once nothing on the GPU holds them */
		b->bo->host_free = b->client_free;
		b->bo->host_free_ctx = b->client_free_ctx;
	} else if (b->client_free) {
		b->client_free(b->client_free_ctx);
	}
	mn_bo_unref(b->bo);
	free(b);
}

/*
 * newBufferWithBytesNoCopy: the caller's own pages, mapped for the GPU. RenderBox wraps malloc'd memory this way, draws
 * an icon's layer into it, draws with it, and reads it: with a copy in its place, what the GPU had drawn was overwritten
 * at every submission by whatever malloc had left in the caller's pages (grain in icons), and never reached the caller.
 * The GPU has them at an address of its own, reserved here and kept until it is done with them, for the program may
 * unmap its pages first (QuartzCore does, with images in shared memory, and gives no deallocator): the kernel holds the
 * pages, and is who cleans the CPU's caches for them (mn_bo_clean). What the process cannot write gets a copy.
 */
static bool
mn_host_mappable(uintptr_t from, uintptr_t to)
{
#ifdef __APPLE__
	for (vm_address_t at = from; at < to;) {
		vm_address_t a = at;
		vm_size_t sz = 0;
		natural_t depth = 64;
		struct vm_region_submap_info_64 in;
		mach_msg_type_number_t n = VM_REGION_SUBMAP_INFO_COUNT_64;
		if (vm_region_recurse_64(mach_task_self(), &a, &sz, &depth, (vm_region_recurse_info_t)&in, &n) != KERN_SUCCESS ||
		    a > at || sz == 0 || (in.protection & (VM_PROT_READ | VM_PROT_WRITE)) != (VM_PROT_READ | VM_PROT_WRITE))
			return false;
		at = a + sz;
	}
	return true;
#else
	(void)from; (void)to;
	return false;
#endif
}

hakios_metal_buffer *
hakios_metal_buffer_new_host(hakios_metal_device *d, void *bytes, uint64_t length)
{
	struct mn_device *dev = (struct mn_device *)d;
	const uintptr_t mask = dev ? (uintptr_t)dev->page_size - 1 : 0;
	const uintptr_t from = (uintptr_t)bytes, to = (from + length + mask) & ~mask;
	if (!dev || !bytes || !length || (from & mask) || to <= from || !mn_host_mappable(from, to))
		return NULL;
	const size_t size = to - from;
	void *va = mmap(NULL, size, PROT_NONE, MAP_ANON | MAP_PRIVATE | MAP_NORESERVE, -1, 0);
	if (va == MAP_FAILED)
		return NULL;
	struct { uint64_t ptr, length, gpu_va; } range = { from, size, (uintptr_t)va };
	union kbase_ioctl_mem_import req = { .in = {
		.flags = BASE_MEM_PROT_CPU_RD | BASE_MEM_PROT_CPU_WR | BASE_MEM_PROT_GPU_RD | BASE_MEM_PROT_GPU_WR,
		.phandle = (uintptr_t)&range, .type = BASE_MEM_IMPORT_TYPE_USER_BUFFER, .padding = 1 } };
	pthread_mutex_lock(&dev->vm_lock);
	int err = ioctl(dev->kdev->fd, KBASE_IOCTL_MEM_IMPORT, &req);
	pthread_mutex_unlock(&dev->vm_lock);
	if (err) {
		munmap(va, size);
		return NULL;
	}
	struct mn_bo *bo = calloc(1, sizeof(*bo));
	bo->dev = dev;
	bo->cpu = bytes;
	bo->gpu = req.out.gpu_va;
	bo->size = size;
	bo->host_va = va;
	bo->imported = true;
	bo->cached = true;
	atomic_store(&bo->refcnt, 1);
	struct mn_buffer *b = calloc(1, sizeof(*b));
	b->dev = dev;
	b->bo = bo;
	b->length = length;
	b->cached = true;
	b->host = true;
	atomic_store(&b->refcnt, 1);
	mn_va_register_buf(b);
	return (hakios_metal_buffer *)b;
}

/* a copy's bytes as the caller has them now, unless the GPU's are newer */
void
mn_buffer_client_in(struct mn_buffer *b)
{
	if (!b->client || !b->bo->cpu || b->client == b->bo->cpu ||
	    (atomic_load(&b->gpu_wrote) && atomic_load(&b->inflight) > 0))
		return;
	memcpy(b->bo->cpu, b->client, (size_t)b->length);
}

hakios_metal_buffer *
hakios_metal_buffer_new_mode(hakios_metal_device *d, uint64_t length, int cached)
{
	struct mn_device *dev = (struct mn_device *)d;
	if (!dev) {
		mn_fail("null device");
		return NULL;
	}
	uint64_t sz = length ? length : 64;
	struct mn_bo *bo = mn_bo_alloc(dev, (size_t)sz, 0, cached != 0);
	if (!bo)
		return NULL;
	struct mn_buffer *b = calloc(1, sizeof(*b));
	b->dev = dev;
	b->bo = bo;
	b->length = length;
	b->cached = bo->cached;
	atomic_store(&b->refcnt, 1);
	mn_va_register_buf(b);
	return (hakios_metal_buffer *)b;
}

hakios_metal_buffer *
hakios_metal_buffer_new(hakios_metal_device *d, uint64_t length)
{
	return hakios_metal_buffer_new_mode(d, length, 1);
}

int
hakios_metal_buffer_cached(hakios_metal_buffer *buffer)
{
	struct mn_buffer *b = (struct mn_buffer *)buffer;
	return b && b->cached ? 1 : 0;
}

void
hakios_metal_buffer_free(hakios_metal_buffer *buffer)
{
	mn_buffer_unref((struct mn_buffer *)buffer);
}

void *
hakios_metal_buffer_contents(hakios_metal_buffer *buffer)
{
	struct mn_buffer *b = (struct mn_buffer *)buffer;
	if (!b) return NULL;
	atomic_fetch_add(&b->asked, 1);
	return b->client ? b->client : b->bo->cpu;
}

void
hakios_metal_buffer_set_client(hakios_metal_buffer *buffer, void *bytes)
{
	struct mn_buffer *b = (struct mn_buffer *)buffer;
	if (b) b->client = bytes;
}

void
hakios_metal_buffer_set_client_free(hakios_metal_buffer *buffer, void (*fn)(void *), void *ctx)
{
	struct mn_buffer *b = (struct mn_buffer *)buffer;
	if (b) {
		b->client_free = fn;
		b->client_free_ctx = ctx;
	}
}

uint64_t
hakios_metal_buffer_length(hakios_metal_buffer *buffer)
{
	struct mn_buffer *b = (struct mn_buffer *)buffer;
	return b ? b->length : 0;
}

uint64_t
hakios_metal_buffer_gpu_address(hakios_metal_buffer *buffer)
{
	struct mn_buffer *b = (struct mn_buffer *)buffer;
	return (b && b->bo) ? b->bo->gpu : 0;
}

/* ---------- Textures ---------- */
static enum mali_texture_dimension
mn_tex_dim(unsigned type)
{
	switch (type) {
	case 0: /* 1D */
	case 1: /* 1DArray */
		return MALI_TEXTURE_DIMENSION_1D;
	case 5: /* Cube */
	case 6: /* CubeArray */
		return MALI_TEXTURE_DIMENSION_CUBE;
	case 7: /* 3D */
		return MALI_TEXTURE_DIMENSION_3D;
	default: /* 2D, 2DArray, 2DMultisample */
		return MALI_TEXTURE_DIMENSION_2D;
	}
}

/* where the planes are, now that the memory is known */
static void
mn_texture_bases(struct mn_texture *t)
{
	t->plane.base = t->bo->gpu + t->plane_offset;
	if (t->has_stencil) {
		t->s_plane.base = t->bo->gpu + t->plane_offset + t->s_offset;
		t->s_image.planes[0] = &t->s_plane;
	}
}

/* the image a view of FORMAT looks at: the stencil's own for a stencil format, when there is one */
static const struct pan_image *
mn_texture_image(const struct mn_texture *t)
{
	return t->has_stencil && t->pipe_fmt == PIPE_FORMAT_S8_UINT ? &t->s_image : &t->image;
}

void
mn_texture_bake_desc(struct mn_texture *t)
{
	if (!t || !t->bo || t->desc_valid)
		return;
	struct mn_device *dev = t->dev;
	mn_texture_bases(t);
	t->iview.format = t->pipe_fmt;
	t->iview.dim = mn_tex_dim(t->type);
	t->iview.first_level = t->base_level;
	t->iview.last_level = t->base_level + (t->levels > 0 ? t->levels - 1 : 0);
	t->iview.first_layer_or_z_slice = t->base_slice;
	t->iview.last_layer_or_z_slice = t->base_slice + (t->depth > 0 ? t->depth - 1 : 0);
	t->iview.nr_samples = t->samples;
	memcpy(t->iview.swizzle, t->swizzle, 4);
	t->iview.planes[0].image = mn_texture_image(t);
	t->iview.planes[0].plane_idx = 0;

	/* Allocate payload in static_pool if needed (linear single-level needs 0 extra payload on v11
	 * if we use pan_iview_get_surface_stride, or allocate pan_texture_estimate_payload_size) */
	unsigned payload_sz = GENX(pan_texture_estimate_payload_size)(&t->iview);
	pthread_mutex_lock(&dev->static_lock);
	struct mn_ptr payload = payload_sz ? mn_pool_alloc(&dev->static_pool, payload_sz, 64)
	                                   : (struct mn_ptr){ NULL, 0 };
	struct mn_ptr desc_ptr = mn_pool_alloc(&dev->static_pool, pan_size(TEXTURE), 64);
	pthread_mutex_unlock(&dev->static_lock);

	struct pan_ptr p = { .cpu = payload.cpu, .gpu = payload.gpu };
	GENX(pan_sampled_texture_emit)(&t->iview, &t->desc, &p);
	memcpy(desc_ptr.cpu, &t->desc, pan_size(TEXTURE));
	t->desc_gpu = desc_ptr.gpu;
	t->desc_valid = true;
}

/* 256 words spread over the bytes, or all of them */
static uint64_t
mn_sync_sum(const uint8_t *at, size_t size, bool all)
{
	const uint64_t words = size / 8, n = all || words < 256 ? words : 256;
	uint64_t sum = size, mix = 0;
	for (uint64_t i = 0; i < n; i++) {
		uint64_t w, k = i;
		if (n != words) {
			mix = mix * 6364136223846793005ull + 1442695040888963407ull;
			k = i * words / n + (mix >> 33) % (words / n);
		}
		memcpy(&w, at + k * 8, 8);
		sum = (sum ^ w) * 0x9e3779b97f4a7c15ull;
		sum ^= sum >> 29;
	}
	return sum;
}

/*
 * The window server's pictures over its own buffers: QuartzCore fills the buffer, makes the texture and does not write again, yet all
 * of each was flushed for every frame it was drawn in (750 MB a second with the wallpaper picker open, 2026-12-22). After four
 * flushes such a one is left alone until the program asks for the buffer's bytes again or a sample of them has changed. In other
 * programs a kept pointer may be written through at any time: always flushed. With /private/var/tmp/hakios-metal-synccheck there,
 * all the bytes are compared as well and the statistics say how often leaving one alone would have been wrong.
 */
static bool
mn_sync_unchanged(struct mn_texture *t, const uint8_t *at, size_t size)
{
	struct mn_device *dev = t->dev;
	static _Atomic uint64_t looked;
	static _Atomic int check;
	if (t->parent_buf->host || t->parent_buf->client || strcmp(dev->proc_name, "backboardd") != 0)
		return false;
	const uint64_t now = mn_now_ns();
	if (now - atomic_load(&looked) > 1000000000ull) {
		atomic_store(&looked, now);
		atomic_store(&check, access("/private/var/tmp/hakios-metal-synccheck", F_OK) == 0);
	}
	const uint32_t asked = atomic_load(&t->parent_buf->asked);
	const uint64_t sum = mn_sync_sum(at, size, false), full = atomic_load(&check) ? mn_sync_sum(at, size, true) : 0;
	const bool same = t->sync_seen > 0 && asked == t->sync_asked && sum == t->sync_sum;
	if (same && t->sync_seen >= 4) {
		if (full != 0 && t->sync_full != 0 && full != t->sync_full)
			atomic_fetch_add(&dev->stat_sync_wrong, 1);
		else
			atomic_fetch_add(&dev->stat_sync_skipped, 1);
		t->sync_full = full;
		return true;
	}
	t->sync_seen = same ? t->sync_seen + 1 : 1;
	t->sync_asked = asked;
	t->sync_sum = sum;
	t->sync_full = full;
	return false;
}

void
mn_texture_sync_in(struct mn_texture *t)
{
	if (!t || !t->bo)
		return;
	if (t->origin == 4 && t->shadow_host && t->bo->cpu) {
		unsigned rows = t->height;
		size_t row_bytes = (size_t)t->width * t->bytes_per_pixel;
		for (unsigned y = 0; y < rows; y++) {
			memcpy((uint8_t *)t->bo->cpu + y * t->bytes_per_row,
			       (const uint8_t *)t->shadow_host + y * t->shadow_stride,
			       row_bytes);
		}
		if (t->bo->cached)
			mn_cache_clean_range(t->bo->cpu, (size_t)t->bytes_per_row * rows);
	} else if (t->origin == 2 && t->parent_buf && t->bo->cpu) {
		size_t sz = (size_t)t->bytes_per_row * t->height;
		if (t->plane_offset + sz > t->bo->size)
			sz = (t->plane_offset < t->bo->size) ? (t->bo->size - t->plane_offset) : 0;
		if (sz) {
			mn_buffer_client_in(t->parent_buf);
			if (t->bo->cached && !mn_sync_unchanged(t, (uint8_t *)t->bo->cpu + t->plane_offset, sz))
				mn_bo_clean(t->bo, (uint8_t *)t->bo->cpu + t->plane_offset, sz);
		}
	}
}

void
mn_texture_sync_out(struct mn_texture *t)
{
	if (!t || !t->bo || t->origin != 4 || !t->shadow_host || !t->bo->cpu)
		return;
	if (t->bo->cached)
		mn_cache_inval_range(t->bo->cpu, (size_t)t->bytes_per_row * t->height);
	unsigned rows = t->height;
	size_t row_bytes = (size_t)t->width * t->bytes_per_pixel;
	for (unsigned y = 0; y < rows; y++) {
		memcpy((uint8_t *)t->shadow_host + y * t->shadow_stride,
		       (const uint8_t *)t->bo->cpu + y * t->bytes_per_row,
		       row_bytes);
	}
}

void
mn_texture_ref(struct mn_texture *t)
{
	if (t) atomic_fetch_add(&t->refcnt, 1);
}

void
mn_texture_unref(struct mn_texture *t)
{
	if (!t) return;
	if (atomic_fetch_sub(&t->refcnt, 1) > 1) return;
	t->magic = 0;
	mn_id_unregister(t);
	mn_buffer_unref(t->parent_buf);
	mn_texture_unref(t->parent_tex);
#ifdef __APPLE__
	if (t->iosurf_ref)
		CFRelease(t->iosurf_ref);
#endif
	mn_bo_unref(t->bo);
	free(t);
}

static struct mn_texture *
mn_texture_create_internal(struct mn_device *dev, unsigned type, unsigned pixel_format,
                           unsigned width, unsigned height, unsigned depth,
                           unsigned levels, unsigned samples, unsigned usage)
{
	const struct mn_format *fmt = mn_find_format(pixel_format);
	if (!fmt) {
		mn_fail("texture: unsupported pixel format %u", pixel_format);
		return NULL;
	}
	if (!width || !height) {
		mn_fail("texture: zero dimension %ux%u", width, height);
		return NULL;
	}
	if (!depth) depth = 1;
	if (!levels) levels = 1;
	if (!samples) samples = 1;
	/* Panfrost v11 supports 1x or 4x MSAA (not 2x) */
	if (samples == 2) samples = 4;

	struct mn_texture *t = calloc(1, sizeof(*t));
	t->magic = MN_TEX_MAGIC;
	t->dev = dev;
	t->origin = 0;
	t->type = type;
	t->pixel_format = pixel_format;
	t->pipe_fmt = fmt->pipe;
	t->width = width;
	t->height = height;
	t->depth = depth;
	t->levels = levels;
	t->samples = samples;
	t->usage = usage;
	t->bytes_per_pixel = fmt->bytes;
	t->swizzle[0] = PIPE_SWIZZLE_X;
	t->swizzle[1] = PIPE_SWIZZLE_Y;
	t->swizzle[2] = PIPE_SWIZZLE_Z;
	t->swizzle[3] = PIPE_SWIZZLE_W;

	t->image.props.modifier = DRM_FORMAT_MOD_LINEAR;
	t->image.props.format = fmt->pipe;
	t->image.props.dim = mn_tex_dim(type);
	t->image.props.extent_px.width = width;
	t->image.props.extent_px.height = height;
	t->image.props.extent_px.depth = (type == 7) ? depth : 1;
	t->image.props.nr_samples = samples;
	t->image.props.nr_slices = levels;
	t->image.props.array_size = (type == 7) ? 1 : depth;
	t->image.mod_handler = pan_mod_get_handler(dev->arch, DRM_FORMAT_MOD_LINEAR);
	t->image.planes[0] = &t->plane;

	if (!pan_image_layout_init(dev->arch, &t->image, 0, NULL)) {
		free(t);
		mn_fail("texture: pan_image_layout_init failed (%ux%u fmt %u)", width, height, pixel_format);
		return NULL;
	}

	t->bytes_per_row = t->plane.layout.slices[0].tiled_or_linear.row_stride_B;
	t->allocated_bytes = t->plane.layout.data_size_B;
	if ((fmt->flags & (MN_F_DEPTH | MN_F_STENCIL)) == (MN_F_DEPTH | MN_F_STENCIL)) {
		t->s_image = t->image;
		t->s_image.props.format = PIPE_FORMAT_S8_UINT;
		t->s_image.planes[0] = &t->s_plane;
		if (!pan_image_layout_init(dev->arch, &t->s_image, 0, NULL)) {
			free(t);
			mn_fail("texture: stencil layout failed (%ux%u)", width, height);
			return NULL;
		}
		t->has_stencil = true;
		t->s_offset = ALIGN_POT(t->allocated_bytes, 4096);
		t->allocated_bytes = t->s_offset + t->s_plane.layout.data_size_B;
	}
	t->bo = mn_bo_alloc_texture(dev, (size_t)t->allocated_bytes);
	if (!t->bo) {
		free(t);
		return NULL;
	}

	atomic_store(&t->refcnt, 1);
	mn_texture_bake_desc(t);
	mn_id_register(t, 1);
	return t;
}

hakios_metal_texture *
hakios_metal_texture_new(hakios_metal_device *d, unsigned type, unsigned pixel_format,
                         unsigned width, unsigned height, unsigned usage)
{
	return (hakios_metal_texture *)mn_texture_create_internal(
		(struct mn_device *)d, type, pixel_format, width, height, 1, 1, 1, usage);
}

hakios_metal_texture *
hakios_metal_texture_new_levels(hakios_metal_device *d, unsigned type, unsigned pixel_format,
                                unsigned width, unsigned height, unsigned levels, unsigned usage)
{
	return (hakios_metal_texture *)mn_texture_create_internal(
		(struct mn_device *)d, type, pixel_format, width, height, 1, levels, 1, usage);
}

hakios_metal_texture *
hakios_metal_texture_new_compressed(hakios_metal_device *d, unsigned pixel_format,
                                    unsigned width, unsigned height, unsigned usage)
{
	return (hakios_metal_texture *)mn_texture_create_internal(
		(struct mn_device *)d, 2, pixel_format, width, height, 1, 1, 1, usage);
}

hakios_metal_texture *
hakios_metal_texture_new_multisample(hakios_metal_device *d, unsigned pixel_format,
                                     unsigned width, unsigned height, unsigned samples, unsigned usage)
{
	return (hakios_metal_texture *)mn_texture_create_internal(
		(struct mn_device *)d, 4, pixel_format, width, height, 1, 1, samples, usage);
}

hakios_metal_texture *
hakios_metal_texture_new_3d(hakios_metal_device *d, unsigned pixel_format,
                            unsigned width, unsigned height, unsigned depth, unsigned usage)
{
	return (hakios_metal_texture *)mn_texture_create_internal(
		(struct mn_device *)d, 7, pixel_format, width, height, depth, 1, 1, usage);
}

hakios_metal_texture *
hakios_metal_texture_new_array(hakios_metal_device *d, unsigned pixel_format,
                               unsigned width, unsigned height, unsigned layers, unsigned usage)
{
	return (hakios_metal_texture *)mn_texture_create_internal(
		(struct mn_device *)d, 3, pixel_format, width, height, layers, 1, 1, usage);
}

hakios_metal_texture *
hakios_metal_texture_new_layers(hakios_metal_device *d, unsigned type, unsigned pixel_format,
                                unsigned width, unsigned height, unsigned layers, unsigned usage)
{
	return (hakios_metal_texture *)mn_texture_create_internal(
		(struct mn_device *)d, type, pixel_format, width, height, layers, 1, 1, usage);
}

hakios_metal_texture *
hakios_metal_texture_new_cube(hakios_metal_device *d, unsigned pixel_format,
                              unsigned size, unsigned usage)
{
	return (hakios_metal_texture *)mn_texture_create_internal(
		(struct mn_device *)d, 5, pixel_format, size, size, 6, 1, 1, usage);
}

hakios_metal_texture *
hakios_metal_texture_new_layered(hakios_metal_device *d, unsigned type, unsigned pixel_format,
                                 unsigned width, unsigned height, unsigned layers,
                                 unsigned levels, unsigned usage)
{
	return (hakios_metal_texture *)mn_texture_create_internal(
		(struct mn_device *)d, type, pixel_format, width, height, layers, levels, 1, usage);
}

/* IOSurface-backed texture (zero-copy import when 64-byte pitch aligned; shadow fallback otherwise) */
static struct mn_bo *
mn_surf_import_cached(struct mn_device *dev, unsigned surface_id, void *surf_ref, void *base, size_t size)
{
	pthread_mutex_lock(&dev->surf_lock);
	dev->surf_tick++;
	int empty = -1, oldest = 0;
	for (int i = 0; i < MN_SURF_CACHE; i++) {
		struct mn_surf_entry *e = &dev->surf_cache[i];
		if (e->bo && e->surface_id == surface_id && e->base == base && e->size == size) {
			e->last_use = dev->surf_tick;
			struct mn_bo *bo = e->bo;
			mn_bo_ref(bo);
			pthread_mutex_unlock(&dev->surf_lock);
			return bo;
		}
		if (!e->bo && empty < 0)
			empty = i;
		if (e->bo && e->last_use < dev->surf_cache[oldest].last_use)
			oldest = i;
	}
	pthread_mutex_unlock(&dev->surf_lock);

	/* Evict any stale cached IOSurface whose host VA overlaps [base, base+size) */
	pthread_mutex_lock(&dev->surf_lock);
	uintptr_t b0 = (uintptr_t)base, b1 = b0 + size;
	for (int i = 0; i < MN_SURF_CACHE; i++) {
		struct mn_surf_entry *e = &dev->surf_cache[i];
		if (!e->bo) continue;
		uintptr_t e0 = (uintptr_t)e->base, e1 = e0 + e->size;
		if (b0 < e1 && e0 < b1) {
			mn_bo_unref(e->bo);
			memset(e, 0, sizeof(*e));
			if (empty < 0) empty = i;
		}
	}
	pthread_mutex_unlock(&dev->surf_lock);

	struct mn_bo *bo = mn_bo_import_host(dev, base, size);
	if (!bo)
		return NULL;
#ifdef __APPLE__
	if (surf_ref) {
		CFRetain(surf_ref);
		bo->iosurf_ref = surf_ref;
	}
#else
	(void)surf_ref;
#endif

	pthread_mutex_lock(&dev->surf_lock);
	int slot = empty >= 0 ? empty : oldest;
	if (dev->surf_cache[slot].bo)
		mn_bo_unref(dev->surf_cache[slot].bo);
	dev->surf_cache[slot].surface_id = surface_id;
	dev->surf_cache[slot].base = base;
	dev->surf_cache[slot].size = size;
	dev->surf_cache[slot].bo = bo;
	dev->surf_cache[slot].last_use = dev->surf_tick;
	mn_bo_ref(bo);
	pthread_mutex_unlock(&dev->surf_lock);
	return bo;
}

static hakios_metal_texture *
mn_texture_from_iosurface(struct mn_device *dev, unsigned surface_id,
                          unsigned pixel_format, unsigned width, unsigned height,
                          unsigned usage, uint64_t plane_offset, unsigned plane_row_bytes)
{
#ifndef __APPLE__
	(void)dev; (void)surface_id; (void)pixel_format; (void)width; (void)height;
	(void)usage; (void)plane_offset; (void)plane_row_bytes;
	mn_fail("IOSurface not available on host");
	return NULL;
#else
	const struct mn_format *fmt = mn_find_format(pixel_format);
	if (!fmt) {
		mn_fail("iosurface: unsupported format %u", pixel_format);
		return NULL;
	}
	IOSurfaceRef surf = IOSurfaceLookup(surface_id);
	if (!surf) {
		mn_fail("iosurface %u: lookup failed", surface_id);
		return NULL;
	}
	void *base = IOSurfaceGetBaseAddress(surf);
	size_t alloc_sz = IOSurfaceGetAllocSize(surf);
	size_t stride = plane_row_bytes ? plane_row_bytes : IOSurfaceGetBytesPerRow(surf);
	if (!base || !alloc_sz || !stride) {
		CFRelease(surf);
		mn_fail("iosurface %u: invalid geometry", surface_id);
		return NULL;
	}

	uint8_t *plane_host = (uint8_t *)base + plane_offset;
	/* Mali v11 linear images require 64-byte row pitch alignment */
	bool pitch_ok = ((stride & 63u) == 0) && (((uintptr_t)plane_host & 63u) == 0);

	struct mn_texture *t = calloc(1, sizeof(*t));
	t->magic = MN_TEX_MAGIC;
	t->dev = dev;
	t->type = 2;
	t->pixel_format = pixel_format;
	t->pipe_fmt = fmt->pipe;
	t->width = width;
	t->height = height;
	t->depth = 1;
	t->levels = 1;
	t->samples = 1;
	t->usage = usage;
	t->bytes_per_pixel = fmt->bytes;
	t->iosurface_id = surface_id;
	t->iosurf_ref = surf;
	t->swizzle[0] = PIPE_SWIZZLE_X;
	t->swizzle[1] = PIPE_SWIZZLE_Y;
	t->swizzle[2] = PIPE_SWIZZLE_Z;
	t->swizzle[3] = PIPE_SWIZZLE_W;

	t->image.props.modifier = DRM_FORMAT_MOD_LINEAR;
	t->image.props.format = fmt->pipe;
	t->image.props.dim = MALI_TEXTURE_DIMENSION_2D;
	t->image.props.extent_px.width = width;
	t->image.props.extent_px.height = height;
	t->image.props.extent_px.depth = 1;
	t->image.props.nr_samples = 1;
	t->image.props.nr_slices = 1;
	t->image.props.array_size = 1;
	t->image.mod_handler = pan_mod_get_handler(dev->arch, DRM_FORMAT_MOD_LINEAR);
	t->image.planes[0] = &t->plane;

	if (pitch_ok) {
		struct pan_image_layout_constraints lc = {
			.strict = true,
			.wsi_row_pitch_B = (uint32_t)stride,
		};
		if (pan_image_layout_init(dev->arch, &t->image, 0, &lc)) {
			struct mn_bo *bo = mn_surf_import_cached(dev, surface_id, surf, base, alloc_sz);
			if (bo) {
				t->origin = 1;
				t->bo = bo;
				t->plane_offset = (uintptr_t)plane_host - (uintptr_t)bo->cpu;
				t->bytes_per_row = stride;
				t->allocated_bytes = alloc_sz;
				atomic_store(&t->refcnt, 1);
				mn_texture_bake_desc(t);
				mn_id_register(t, 1);
				return (hakios_metal_texture *)t;
			}
		}
	}

	/* Shadow fallback (unaligned pitch, e.g. 240px R8G8 chroma plane = 480 B/row) */
	if (!pan_image_layout_init(dev->arch, &t->image, 0, NULL)) {
		CFRelease(surf);
		free(t);
		mn_fail("iosurface %u: shadow layout failed", surface_id);
		return NULL;
	}
	t->origin = 4;
	t->shadow_host = plane_host;
	t->shadow_stride = stride;
	t->shadow_size = stride * height;
	t->bytes_per_row = t->plane.layout.slices[0].tiled_or_linear.row_stride_B;
	t->allocated_bytes = t->plane.layout.data_size_B;
	t->bo = mn_bo_alloc_texture(dev, (size_t)t->allocated_bytes);
	if (!t->bo) {
		CFRelease(surf);
		free(t);
		return NULL;
	}
	mn_texture_sync_in(t);
	atomic_store(&t->refcnt, 1);
	mn_texture_bake_desc(t);
	mn_id_register(t, 1);
	return (hakios_metal_texture *)t;
#endif
}

hakios_metal_texture *
hakios_metal_texture_new_iosurface(hakios_metal_device *d, unsigned surface_id, unsigned plane,
                                   unsigned pixel_format, unsigned width, unsigned height, unsigned usage)
{
	(void)plane;
	return mn_texture_from_iosurface((struct mn_device *)d, surface_id, pixel_format,
	                                 width, height, usage, 0, 0);
}

hakios_metal_texture *
hakios_metal_texture_new_iosurface2(hakios_metal_device *d, unsigned surface_id, unsigned plane,
                                    unsigned pixel_format, unsigned width, unsigned height, unsigned usage,
                                    uint64_t chroma_offset, unsigned chroma_row_bytes)
{
	(void)plane; (void)chroma_offset; (void)chroma_row_bytes;
	return mn_texture_from_iosurface((struct mn_device *)d, surface_id, pixel_format,
	                                 width, height, usage, 0, 0);
}

hakios_metal_texture *
hakios_metal_texture_new_iosurface_plane(hakios_metal_device *d, unsigned surface_id,
                                         unsigned pixel_format, unsigned width, unsigned height,
                                         unsigned usage, uint64_t plane_offset, unsigned plane_row_bytes,
                                         unsigned plane_width, unsigned plane_height, unsigned element_bytes)
{
	(void)plane_width; (void)plane_height; (void)element_bytes;
	return mn_texture_from_iosurface((struct mn_device *)d, surface_id, pixel_format,
	                                 width, height, usage, plane_offset, plane_row_bytes);
}

hakios_metal_texture *
hakios_metal_texture_new_buffer(hakios_metal_buffer *buffer, unsigned type, unsigned pixel_format,
                                unsigned width, unsigned height, unsigned usage,
                                uint64_t offset, uint64_t bytes_per_row)
{
	struct mn_buffer *b = (struct mn_buffer *)buffer;
	if (!b || !b->bo) {
		mn_fail("texture_new_buffer: null buffer");
		return NULL;
	}
	const struct mn_format *fmt = mn_find_format(pixel_format);
	if (!fmt) {
		mn_fail("texture_new_buffer: unsupported format %u", pixel_format);
		return NULL;
	}
	struct mn_device *dev = b->dev;
	struct mn_texture *t = calloc(1, sizeof(*t));
	t->magic = MN_TEX_MAGIC;
	t->dev = dev;
	t->origin = 2;
	t->parent_buf = b;
	mn_buffer_ref(b);
	t->bo = b->bo;
	mn_bo_ref(b->bo);
	t->type = type;
	t->pixel_format = pixel_format;
	t->pipe_fmt = fmt->pipe;
	t->width = width;
	t->height = height;
	t->depth = 1;
	t->levels = 1;
	t->samples = 1;
	t->usage = usage;
	t->bytes_per_pixel = fmt->bytes;
	t->plane_offset = offset;
	t->bytes_per_row = bytes_per_row;
	t->allocated_bytes = bytes_per_row * height;
	t->swizzle[0] = PIPE_SWIZZLE_X;
	t->swizzle[1] = PIPE_SWIZZLE_Y;
	t->swizzle[2] = PIPE_SWIZZLE_Z;
	t->swizzle[3] = PIPE_SWIZZLE_W;

	t->image.props.modifier = DRM_FORMAT_MOD_LINEAR;
	t->image.props.format = fmt->pipe;
	t->image.props.dim = MALI_TEXTURE_DIMENSION_2D;
	t->image.props.extent_px.width = width;
	t->image.props.extent_px.height = height;
	t->image.props.extent_px.depth = 1;
	t->image.props.nr_samples = 1;
	t->image.props.nr_slices = 1;
	t->image.props.array_size = 1;
	t->image.mod_handler = pan_mod_get_handler(dev->arch, DRM_FORMAT_MOD_LINEAR);
	t->image.planes[0] = &t->plane;

	struct pan_image_layout_constraints lc = {
		.strict = true,
		.wsi_row_pitch_B = (uint32_t)bytes_per_row,
	};
	if (!pan_image_layout_init(dev->arch, &t->image, 0, &lc)) {
		mn_buffer_unref(b);
		mn_bo_unref(t->bo);
		free(t);
		mn_fail("texture_new_buffer: layout failed (pitch %" PRIu64 ")", bytes_per_row);
		return NULL;
	}
	atomic_store(&t->refcnt, 1);
	mn_texture_bake_desc(t);
	mn_id_register(t, 1);
	return (hakios_metal_texture *)t;
}

static unsigned char
mn_mtl_swizzle(unsigned s)
{
	switch (s) {
	case 0: return PIPE_SWIZZLE_0;
	case 1: return PIPE_SWIZZLE_1;
	case 2: return PIPE_SWIZZLE_X;
	case 3: return PIPE_SWIZZLE_Y;
	case 4: return PIPE_SWIZZLE_Z;
	case 5: return PIPE_SWIZZLE_W;
	default: return PIPE_SWIZZLE_X;
	}
}

hakios_metal_texture *
hakios_metal_texture_new_swizzled(hakios_metal_texture *texture, unsigned r, unsigned g, unsigned b, unsigned a)
{
	struct mn_texture *src = (struct mn_texture *)texture;
	if (!src || src->magic != MN_TEX_MAGIC)
		return NULL;
	struct mn_texture *t = calloc(1, sizeof(*t));
	*t = *src;
	t->parent_tex = src;
	mn_texture_ref(src);
	mn_bo_ref(t->bo);
	if (t->parent_buf) mn_buffer_ref(t->parent_buf);
#ifdef __APPLE__
	if (t->iosurf_ref) CFRetain(t->iosurf_ref);
#endif
	t->image.planes[0] = &t->plane;
	t->swizzle[0] = mn_mtl_swizzle(r);
	t->swizzle[1] = mn_mtl_swizzle(g);
	t->swizzle[2] = mn_mtl_swizzle(b);
	t->swizzle[3] = mn_mtl_swizzle(a);
	t->desc_valid = false;
	atomic_store(&t->refcnt, 1);
	mn_texture_bake_desc(t);
	mn_id_register(t, 1);
	return (hakios_metal_texture *)t;
}

hakios_metal_texture *
hakios_metal_texture_new_view(hakios_metal_texture *texture, unsigned pixel_format, unsigned type,
                              unsigned base_level, unsigned levels, unsigned base_slice, unsigned slices)
{
	struct mn_texture *src = (struct mn_texture *)texture;
	if (!src || src->magic != MN_TEX_MAGIC)
		return NULL;
	const struct mn_format *fmt = mn_find_format(pixel_format);
	if (!fmt) {
		mn_fail("texture_new_view: unsupported format %u", pixel_format);
		return NULL;
	}
	struct mn_texture *t = calloc(1, sizeof(*t));
	*t = *src;
	t->parent_tex = src;
	mn_texture_ref(src);
	mn_bo_ref(t->bo);
	if (t->parent_buf) mn_buffer_ref(t->parent_buf);
#ifdef __APPLE__
	if (t->iosurf_ref) CFRetain(t->iosurf_ref);
#endif
	t->pixel_format = pixel_format;
	t->pipe_fmt = fmt->pipe;
	t->type = type;
	t->width = MAX2(src->width >> base_level, 1u);
	t->height = MAX2(src->height >> base_level, 1u);
	t->levels = levels ? levels : 1;
	t->depth = type == 7 ? MAX2(src->depth >> base_level, 1u) : slices ? slices : 1;
	t->base_level = src->base_level + base_level;           /* (a view of a view, too) */
	t->base_slice = src->base_slice + (type == 7 ? 0 : base_slice);
	t->image.planes[0] = &t->plane;
	t->desc_valid = false;
	atomic_store(&t->refcnt, 1);

	mn_texture_bake_desc(t);
	mn_id_register(t, 1);
	return (hakios_metal_texture *)t;
}

int
hakios_metal_texture_plan_bytes(unsigned type, unsigned pixel_format, unsigned width, unsigned height,
                                unsigned depth, unsigned levels, unsigned samples, unsigned usage, uint64_t *bytes)
{
	(void)usage;
	const struct mn_format *fmt = mn_find_format(pixel_format);
	if (!fmt) {
		mn_fail("plan_bytes: unsupported format %u", pixel_format);
		return -1;
	}
	struct pan_image_plane plane = {0};
	struct pan_image img = {
		.props = {
			.modifier = DRM_FORMAT_MOD_LINEAR,
			.format = fmt->pipe,
			.dim = mn_tex_dim(type),
			.extent_px = { .width = width, .height = height, .depth = (type == 7) ? (depth ? depth : 1) : 1 },
			.nr_samples = samples == 2 ? 4 : (samples ? samples : 1),
			.nr_slices = levels ? levels : 1,
			.array_size = (type == 7) ? 1 : (depth ? depth : 1),
		},
		.mod_handler = pan_mod_get_handler(11, DRM_FORMAT_MOD_LINEAR),
		.planes = { &plane },
	};
	if (!pan_image_layout_init(11, &img, 0, NULL))
		return -1;
	uint64_t total = plane.layout.data_size_B;
	if ((fmt->flags & (MN_F_DEPTH | MN_F_STENCIL)) == (MN_F_DEPTH | MN_F_STENCIL)) {
		img.props.format = PIPE_FORMAT_S8_UINT;
		if (!pan_image_layout_init(11, &img, 0, NULL))
			return -1;
		total = ALIGN_POT(total, 4096) + plane.layout.data_size_B;
	}
	if (bytes) *bytes = total;
	return 0;
}

void hakios_metal_texture_free(hakios_metal_texture *t) { mn_texture_unref((struct mn_texture *)t); }
void
hakios_metal_texture_set_gpu_only(hakios_metal_texture *ht, int on)
{
	struct mn_texture *t = (struct mn_texture *)ht;
	if (!t || t->magic != MN_TEX_MAGIC)
		return;
	t->gpu_only = on != 0;
	/* Upgrade private/memoryless 2D render-target textures to AFBC lossless compression
	 * when explicitly enabled via MN_AFBC=1 (safe for single-level, single-sample,
	 * non-ShaderWrite, non-PixelFormatView RTs). */
	static int afbc_on = -1;
	if (afbc_on < 0) {
		const char *e = getenv("MN_AFBC");
		afbc_on = (e && e[0] == '0') ? 0 : 1;
	}
	if (afbc_on && t->gpu_only && !t->has_stencil && t->origin == 0 && t->type == 2 && t->samples == 1 &&
	    t->levels == 1 && t->depth == 1 && t->width >= 64 && t->height >= 64 &&
	    (t->usage & 4u) && !(t->usage & 0x12u) &&
	    t->image.props.modifier == DRM_FORMAT_MOD_LINEAR &&
	    /* (copied by rows through a drawing, mn_cb_staging: colours only) */
	    !util_format_is_pure_integer(t->pipe_fmt) && !util_format_is_depth_or_stencil(t->pipe_fmt) &&
	    pan_afbc_supports_format(t->dev->arch, t->pipe_fmt)) {
		uint64_t mod = DRM_FORMAT_MOD_ARM_AFBC(
			AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 | AFBC_FORMAT_MOD_SPARSE |
			(pan_afbc_can_ytr(t->pipe_fmt) ? AFBC_FORMAT_MOD_YTR : 0));
		const struct pan_mod_handler *h = pan_mod_get_handler(t->dev->arch, mod);
		if (h) {
			struct pan_image try_img = t->image;
			struct pan_image_plane try_plane = {0};
			try_img.props.modifier = mod;
			try_img.mod_handler = h;
			try_img.planes[0] = &try_plane;
			if (pan_image_layout_init(t->dev->arch, &try_img, 0, NULL)) {
				struct mn_bo *new_bo = t->bo;
				if (try_plane.layout.data_size_B > t->bo->size) {
					new_bo = mn_bo_alloc_texture(t->dev, (size_t)try_plane.layout.data_size_B);
					if (!new_bo)
						return;
					mn_bo_unref(t->bo);
					t->bo = new_bo;
				}
				t->image = try_img;
				t->plane = try_plane;
				t->image.planes[0] = &t->plane;
				t->allocated_bytes = try_plane.layout.data_size_B;
				if (t->bo->cpu && try_plane.layout.slices[0].afbc.header.surface_size_B) {
					size_t hsz = MIN2(try_plane.layout.slices[0].afbc.header.surface_size_B, t->bo->size);
					memset(t->bo->cpu, 0, hsz);
					if (t->bo->cached)
						mn_cache_clean_range(t->bo->cpu, hsz);
				}
				t->desc_valid = false;
				mn_texture_bake_desc(t);
			}
		}
	}
}
void *hakios_metal_texture_contents(hakios_metal_texture *t) {
	struct mn_texture *x = (struct mn_texture *)t;
	return (x && x->bo && x->bo->cpu) ? ((uint8_t *)x->bo->cpu + x->plane_offset) : NULL;
}
uint64_t hakios_metal_texture_bytes_per_row(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->bytes_per_row : 0; }
uint64_t hakios_metal_texture_gpu_address(hakios_metal_texture *t) {
	struct mn_texture *x = (struct mn_texture *)t;
	return (x && x->bo) ? (x->bo->gpu + x->plane_offset) : 0;
}
unsigned hakios_metal_texture_width(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->width : 0; }
unsigned hakios_metal_texture_height(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->height : 0; }
unsigned hakios_metal_texture_depth(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->depth : 0; }
unsigned hakios_metal_texture_levels(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->levels : 0; }
unsigned hakios_metal_texture_samples(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->samples : 0; }
unsigned hakios_metal_texture_format(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->pixel_format : 0; }
unsigned hakios_metal_texture_type(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->type : 0; }
unsigned hakios_metal_texture_usage(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->usage : 0; }
unsigned hakios_metal_texture_origin(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->origin : 0; }
unsigned hakios_metal_texture_bytes_per_pixel(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->bytes_per_pixel : 0; }
unsigned hakios_metal_texture_iosurface(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->iosurface_id : 0; }
uint64_t hakios_metal_texture_allocated_bytes(hakios_metal_texture *t) { return t ? ((struct mn_texture *)t)->allocated_bytes : 0; }
uint64_t hakios_metal_texture_resource_id(hakios_metal_texture *t) { return (uint64_t)(uintptr_t)t; }

/* Compact PVRTC 2bpp/4bpp -> RGBA8 software decoder (for legacy iOS apps on Mali) */
static uint32_t
mn_morton2d(uint32_t x, uint32_t y)
{
	uint32_t m = 0;
	for (uint32_t i = 0; i < 16; i++)
		m |= ((y & (1u << i)) << i) | ((x & (1u << i)) << (i + 1));
	return m;
}

static void
mn_pvrtc_unpack_color(uint32_t raw, bool is_b, uint8_t out[4])
{
	if (raw & (is_b ? 0x8000u : 0x4000u)) {
		/* Opaque RGB555 (B) or RGB554 (A) */
		out[0] = (uint8_t)(((raw >> 10) & 0x1fu) * 255u / 31u);
		out[1] = (uint8_t)(((raw >> 5) & 0x1fu) * 255u / 31u);
		out[2] = is_b ? (uint8_t)((raw & 0x1fu) * 255u / 31u)
		              : (uint8_t)(((raw >> 1) & 0x0fu) * 255u / 15u);
		out[3] = 255u;
	} else {
		/* Translucent ARGB3444 (B) or ARGB3443 (A) */
		out[3] = (uint8_t)(((raw >> 12) & 0x7u) * 255u / 7u);
		out[0] = (uint8_t)(((raw >> 8) & 0xfu) * 17u);
		out[1] = (uint8_t)(((raw >> 4) & 0xfu) * 17u);
		out[2] = is_b ? (uint8_t)((raw & 0xfu) * 17u)
		              : (uint8_t)(((raw >> 1) & 0x7u) * 255u / 7u);
	}
}

static void
mn_decode_pvrtc(const uint8_t *src, uint8_t *dst, unsigned w, unsigned h,
                uint64_t dst_row_stride, bool is_2bpp, bool has_alpha)
{
	unsigned bw = is_2bpp ? 8u : 4u, bh = 4u;
	unsigned bx_cnt = MAX2(w / bw, 2u), by_cnt = MAX2(h / bh, 2u);
	const uint64_t *blocks = (const uint64_t *)src;
	for (unsigned y = 0; y < h; y++) {
		uint8_t *row = dst + (size_t)y * dst_row_stride;
		for (unsigned x = 0; x < w; x++) {
			unsigned bx = (x / bw) % bx_cnt, by = (y / bh) % by_cnt;
			uint64_t blk = blocks[mn_morton2d(bx, by)];
			uint32_t mod = (uint32_t)(blk & 0xffffffffu);
			uint32_t col = (uint32_t)(blk >> 32);
			uint8_t ca[4], cb[4];
			mn_pvrtc_unpack_color((col >> 1) & 0x7fffu, false, ca);
			mn_pvrtc_unpack_color((col >> 16) & 0xffffu, true, cb);
			unsigned lx = x % bw, ly = y % bh;
			unsigned bit = is_2bpp ? ((ly * 8u + lx) & 31u) : ((ly * 4u + lx) * 2u);
			unsigned wgt = is_2bpp ? ((mod >> bit) & 1u) * 8u : ((mod >> bit) & 3u) * 3u;
			if (wgt > 8u) wgt = 8u;
			uint8_t *p = row + (size_t)x * 4u;
			p[0] = (uint8_t)((ca[0] * (8u - wgt) + cb[0] * wgt) / 8u);
			p[1] = (uint8_t)((ca[1] * (8u - wgt) + cb[1] * wgt) / 8u);
			p[2] = (uint8_t)((ca[2] * (8u - wgt) + cb[2] * wgt) / 8u);
			p[3] = has_alpha ? (uint8_t)((ca[3] * (8u - wgt) + cb[3] * wgt) / 8u) : 255u;
		}
	}
}

int
hakios_metal_texture_replace_3d(hakios_metal_texture *texture, unsigned level, unsigned x, unsigned y, unsigned z,
                                unsigned w, unsigned h, unsigned d, const void *bytes,
                                uint64_t bytes_per_row, uint64_t bytes_per_image)
{
	struct mn_texture *t = (struct mn_texture *)texture;
	if (!t || !t->bo || !t->bo->cpu || !bytes || level >= t->levels)
		return -1;
	if (t->pixel_format >= 160 && t->pixel_format <= 167) {
		const struct pan_image_slice_layout *psl = &t->plane.layout.slices[level];
		uint8_t *base = (uint8_t *)t->bo->cpu + t->plane_offset + psl->offset_B;
		bool is_2bpp = (t->pixel_format == 160 || t->pixel_format == 161 ||
		                t->pixel_format == 164 || t->pixel_format == 165);
		bool has_alpha = (t->pixel_format >= 164);
		mn_decode_pvrtc((const uint8_t *)bytes, base, w, h,
		                psl->tiled_or_linear.row_stride_B, is_2bpp, has_alpha);
		if (t->bo->cached)
			mn_bo_clean(t->bo, base, (size_t)h * psl->tiled_or_linear.row_stride_B);
		return 0;
	}
	if (t->image.props.modifier != DRM_FORMAT_MOD_LINEAR) {
		/* CPU upload (e.g. copyFromBuffer:toTexture:) requires linear layout; demote cleanly */
		t->image.props.modifier = DRM_FORMAT_MOD_LINEAR;
		t->image.mod_handler = pan_mod_get_handler(t->dev->arch, DRM_FORMAT_MOD_LINEAR);
		memset(&t->plane, 0, sizeof(t->plane));
		t->image.planes[0] = &t->plane;
		if (!pan_image_layout_init(t->dev->arch, &t->image, 0, NULL))
			return -1;
		t->bytes_per_row = t->plane.layout.slices[0].tiled_or_linear.row_stride_B;
		t->allocated_bytes = t->plane.layout.data_size_B;
		if (t->allocated_bytes > t->bo->size) {
			struct mn_bo *nb = mn_bo_alloc(t->dev, (size_t)t->allocated_bytes, 0, false);
			if (!nb) return -1;
			mn_bo_unref(t->bo);
			t->bo = nb;
		}
		t->desc_valid = false;
		mn_texture_bake_desc(t);
	}
	const struct mn_format *fmt = mn_find_format(t->pixel_format);
	if (!fmt) return -1;
	level += t->base_level;
	z += t->base_slice;
	const struct pan_image_slice_layout *sl = &t->plane.layout.slices[level];
	unsigned bx = x / fmt->bw, by = y / fmt->bh;
	unsigned bw = (w + fmt->bw - 1) / fmt->bw, bh = (h + fmt->bh - 1) / fmt->bh;
	size_t copy_row = (size_t)bw * fmt->bytes;
	uint64_t dst_row_stride = sl->tiled_or_linear.row_stride_B;
	uint64_t dst_slice_stride = (t->image.props.dim == MALI_TEXTURE_DIMENSION_3D)
		? sl->tiled_or_linear.surface_stride_B
		: (t->plane.layout.array_stride_B ? t->plane.layout.array_stride_B : sl->tiled_or_linear.surface_stride_B);
	uint64_t base_off = t->plane_offset + sl->offset_B;
	uint8_t *base = (uint8_t *)t->bo->cpu + base_off;
	for (unsigned s = 0; s < d; s++) {
		size_t soff = (size_t)(z + s) * dst_slice_stride;
		const uint8_t *src_s = (const uint8_t *)bytes + (size_t)s * bytes_per_image;
		for (unsigned r = 0; r < bh; r++) {
			size_t doff = soff + (size_t)(by + r) * dst_row_stride + (size_t)bx * fmt->bytes;
			if (base_off + doff + copy_row <= t->bo->size)
				memcpy(base + doff, src_s + (size_t)r * bytes_per_row, copy_row);
		}
	}
	if (t->bo->cached && base_off + (size_t)z * dst_slice_stride < t->bo->size) {
		size_t clen = (size_t)d * dst_slice_stride;
		if (base_off + (size_t)z * dst_slice_stride + clen > t->bo->size)
			clen = t->bo->size - (base_off + (size_t)z * dst_slice_stride);
		mn_bo_clean(t->bo, base + (size_t)z * dst_slice_stride, clen);
	}
	return 0;
}

int
hakios_metal_texture_read_3d(hakios_metal_texture *texture, unsigned level, unsigned x, unsigned y, unsigned z,
                             unsigned w, unsigned h, unsigned d, void *bytes,
                             uint64_t bytes_per_row, uint64_t bytes_per_image)
{
	struct mn_texture *t = (struct mn_texture *)texture;
	if (!t || !t->bo || !t->bo->cpu || !bytes || level >= t->levels)
		return -1;
	if (t->image.props.modifier != DRM_FORMAT_MOD_LINEAR) {
		/* CPU upload (e.g. copyFromBuffer:toTexture:) requires linear layout; demote cleanly */
		t->image.props.modifier = DRM_FORMAT_MOD_LINEAR;
		t->image.mod_handler = pan_mod_get_handler(t->dev->arch, DRM_FORMAT_MOD_LINEAR);
		memset(&t->plane, 0, sizeof(t->plane));
		t->image.planes[0] = &t->plane;
		if (!pan_image_layout_init(t->dev->arch, &t->image, 0, NULL))
			return -1;
		t->bytes_per_row = t->plane.layout.slices[0].tiled_or_linear.row_stride_B;
		t->allocated_bytes = t->plane.layout.data_size_B;
		if (t->allocated_bytes > t->bo->size) {
			struct mn_bo *nb = mn_bo_alloc(t->dev, (size_t)t->allocated_bytes, 0, false);
			if (!nb) return -1;
			mn_bo_unref(t->bo);
			t->bo = nb;
		}
		t->desc_valid = false;
		mn_texture_bake_desc(t);
	}
	const struct mn_format *fmt = mn_find_format(t->pixel_format);
	if (!fmt) return -1;
	level += t->base_level;
	z += t->base_slice;
	const struct pan_image_slice_layout *sl = &t->plane.layout.slices[level];
	unsigned bx = x / fmt->bw, by = y / fmt->bh;
	unsigned bw = (w + fmt->bw - 1) / fmt->bw, bh = (h + fmt->bh - 1) / fmt->bh;
	size_t copy_row = (size_t)bw * fmt->bytes;
	uint64_t src_row_stride = sl->tiled_or_linear.row_stride_B;
	uint64_t src_slice_stride = (t->image.props.dim == MALI_TEXTURE_DIMENSION_3D)
		? sl->tiled_or_linear.surface_stride_B
		: (t->plane.layout.array_stride_B ? t->plane.layout.array_stride_B : sl->tiled_or_linear.surface_stride_B);
	uint64_t base_off = t->plane_offset + sl->offset_B;
	uint8_t *base = (uint8_t *)t->bo->cpu + base_off;
	if (t->bo->cached && base_off + (size_t)z * src_slice_stride < t->bo->size) {
		size_t ilen = (size_t)d * src_slice_stride;
		if (base_off + (size_t)z * src_slice_stride + ilen > t->bo->size)
			ilen = t->bo->size - (base_off + (size_t)z * src_slice_stride);
		mn_bo_inval(t->bo, base + (size_t)z * src_slice_stride, ilen);
	}
	for (unsigned s = 0; s < d; s++) {
		size_t soff = (size_t)(z + s) * src_slice_stride;
		uint8_t *dst_s = (uint8_t *)bytes + (size_t)s * bytes_per_image;
		for (unsigned r = 0; r < bh; r++) {
			size_t doff = soff + (size_t)(by + r) * src_row_stride + (size_t)bx * fmt->bytes;
			if (base_off + doff + copy_row <= t->bo->size)
				memcpy(dst_s + (size_t)r * bytes_per_row, base + doff, copy_row);
		}
	}
	return 0;
}

/* where a texel of LEVEL and SLICE (a layer, a face or a plane) lies on the GPU, and the bytes from one row and one slice to the next */
bool
mn_texture_at(const struct mn_texture *t, unsigned level, unsigned slice, unsigned x, unsigned y, bool stencil,
              uint64_t *at, uint64_t *row, uint64_t *image)
{
	const struct mn_format *fmt = mn_find_format(stencil && t->has_stencil ? 253 : t->pixel_format);
	const struct pan_image_plane *pl = stencil && t->has_stencil ? &t->s_plane : &t->plane;

	if (!fmt || !t->bo || level >= MAX2(t->levels, 1u) || t->image.props.modifier != DRM_FORMAT_MOD_LINEAR || t->samples > 1)
		return false;
	const bool deep = t->image.props.dim == MALI_TEXTURE_DIMENSION_3D;
	if (slice >= (deep && t->type == 7 ? MAX2(t->depth >> level, 1u) : MAX2(t->depth, 1u)))
		return false;
	level += t->base_level;
	slice += t->base_slice;
	const struct pan_image_slice_layout *sl = &pl->layout.slices[level];
	*row = sl->tiled_or_linear.row_stride_B;
	*image = deep || !pl->layout.array_stride_B ? sl->tiled_or_linear.surface_stride_B : pl->layout.array_stride_B;
	*at = t->bo->gpu + t->plane_offset + (pl == &t->s_plane ? t->s_offset : 0) + sl->offset_B + slice * *image +
	      (uint64_t)(y / fmt->bh) * *row + (uint64_t)(x / fmt->bw) * fmt->bytes;
	return true;
}

int hakios_metal_texture_replace(hakios_metal_texture *t, unsigned x, unsigned y, unsigned w, unsigned h, const void *bytes, uint64_t bpr) {
	return hakios_metal_texture_replace_3d(t, 0, x, y, 0, w, h, 1, bytes, bpr, 0);
}
int hakios_metal_texture_read(hakios_metal_texture *t, unsigned x, unsigned y, unsigned w, unsigned h, void *bytes, uint64_t bpr) {
	return hakios_metal_texture_read_3d(t, 0, x, y, 0, w, h, 1, bytes, bpr, 0);
}
int hakios_metal_texture_replace_level(hakios_metal_texture *t, unsigned level, unsigned x, unsigned y, unsigned w, unsigned h, const void *bytes, uint64_t bpr) {
	return hakios_metal_texture_replace_3d(t, level, x, y, 0, w, h, 1, bytes, bpr, 0);
}
int hakios_metal_texture_read_level(hakios_metal_texture *t, unsigned level, unsigned x, unsigned y, unsigned w, unsigned h, void *bytes, uint64_t bpr) {
	return hakios_metal_texture_read_3d(t, level, x, y, 0, w, h, 1, bytes, bpr, 0);
}

int
hakios_metal_buffer_holds_region(hakios_metal_buffer *buffer, uint64_t offset, hakios_metal_texture *texture,
                                 unsigned w, unsigned h, unsigned d, uint64_t bytes_per_row, uint64_t bytes_per_image)
{
	struct mn_buffer *b = (struct mn_buffer *)buffer;
	struct mn_texture *t = (struct mn_texture *)texture;
	if (!b || !t) return -1;
	const struct mn_format *fmt = mn_find_format(t->pixel_format);
	if (!fmt) return -1;
	unsigned bw = (w + fmt->bw - 1) / fmt->bw;
	unsigned bh = (h + fmt->bh - 1) / fmt->bh;
	uint64_t row_bytes = (uint64_t)bw * fmt->bytes;
	if (bh > 1 && bytes_per_row < row_bytes) return -1;
	uint64_t img_bytes = bh ? (uint64_t)(bh - 1) * bytes_per_row + row_bytes : 0;
	uint64_t need = d > 1 ? (uint64_t)(d - 1) * bytes_per_image + img_bytes : img_bytes;
	if (offset + need > b->length) return -1;
	return 0;
}

/* ---------- Samplers (pre-baked MALI_SAMPLER descriptor) ---------- */
static enum mali_wrap_mode
mn_wrap_mode(unsigned m)
{
	switch (m) {
	case 0: return MALI_WRAP_MODE_CLAMP_TO_EDGE;
	case 1: return MALI_WRAP_MODE_MIRRORED_CLAMP_TO_EDGE;
	case 2: return MALI_WRAP_MODE_REPEAT;
	case 3: return MALI_WRAP_MODE_MIRRORED_REPEAT;
	case 4: return MALI_WRAP_MODE_CLAMP_TO_BORDER;
	case 5: return MALI_WRAP_MODE_CLAMP_TO_BORDER;
	default: return MALI_WRAP_MODE_CLAMP_TO_EDGE;
	}
}

static enum mali_func
mn_compare_func(unsigned c)
{
	switch (c) {
	case 0: return MALI_FUNC_NEVER;
	case 1: return MALI_FUNC_LESS;
	case 2: return MALI_FUNC_EQUAL;
	case 3: return MALI_FUNC_LEQUAL;
	case 4: return MALI_FUNC_GREATER;
	case 5: return MALI_FUNC_NOT_EQUAL;
	case 6: return MALI_FUNC_GEQUAL;
	default: return MALI_FUNC_ALWAYS;
	}
}

void mn_sampler_ref(struct mn_sampler *s) { if (s) atomic_fetch_add(&s->refcnt, 1); }
void mn_sampler_unref(struct mn_sampler *s) {
	if (!s) return;
	if (atomic_fetch_sub(&s->refcnt, 1) > 1) return;
	mn_id_unregister(s);
	free(s);
}

hakios_metal_sampler *
hakios_metal_sampler_new(hakios_metal_device *d, const struct hakios_metal_sampler_desc *desc)
{
	struct mn_device *dev = (struct mn_device *)d;
	if (!dev || !desc) return NULL;

	struct mn_sampler *s = calloc(1, sizeof(*s));
	s->dev = dev;
	s->mdesc = *desc;

	pan_pack(&s->desc, SAMPLER, cfg) {
		cfg.magnify_nearest = (desc->mag_filter == 0);
		cfg.minify_nearest = (desc->min_filter == 0);
		cfg.mipmap_mode = (desc->mip_filter == 2) ? MALI_MIPMAP_MODE_TRILINEAR
		                : (desc->mip_filter == 1) ? MALI_MIPMAP_MODE_NEAREST
		                                          : MALI_MIPMAP_MODE_NONE;
		cfg.normalized_coordinates = desc->normalized_coordinates != 0;
		cfg.wrap_mode_s = mn_wrap_mode(desc->s_address);
		cfg.wrap_mode_t = mn_wrap_mode(desc->t_address);
		cfg.wrap_mode_r = mn_wrap_mode(desc->r_address);
		cfg.minimum_lod = (uint16_t)(CLAMP(desc->lod_min_clamp, 0.0f, 32.0f) * 256.0f);
		cfg.maximum_lod = (uint16_t)(CLAMP(desc->lod_max_clamp, 0.0f, 32.0f) * 256.0f);
		cfg.maximum_anisotropy = desc->max_anisotropy ? desc->max_anisotropy : 1;
		cfg.compare_function = mn_compare_func(desc->compare_function);
		if (desc->border_color == 1) { /* OpaqueBlack */
			cfg.border_color_a = 0x3f800000u;
		} else if (desc->border_color == 2) { /* OpaqueWhite */
			cfg.border_color_r = 0x3f800000u;
			cfg.border_color_g = 0x3f800000u;
			cfg.border_color_b = 0x3f800000u;
			cfg.border_color_a = 0x3f800000u;
		}
	}

	pthread_mutex_lock(&dev->static_lock);
	struct mn_ptr p = mn_pool_alloc(&dev->static_pool, pan_size(SAMPLER), 64);
	pthread_mutex_unlock(&dev->static_lock);
	memcpy(p.cpu, &s->desc, pan_size(SAMPLER));
	s->desc_gpu = p.gpu;
	memcpy(s->words, &s->desc, sizeof(s->words));
	atomic_store(&s->refcnt, 1);
	mn_id_register(s, 2);
	return (hakios_metal_sampler *)s;
}

void hakios_metal_sampler_free(hakios_metal_sampler *s) { mn_sampler_unref((struct mn_sampler *)s); }
const uint32_t *hakios_metal_sampler_words(hakios_metal_sampler *s) { return s ? ((struct mn_sampler *)s)->words : NULL; }
uint64_t hakios_metal_sampler_resource_id(hakios_metal_sampler *s) { return (uint64_t)(uintptr_t)s; }

/* ---------- Diagnostics / stats ---------- */
void
mn_stats_maybe_report(struct mn_device *dev)
{
	uint64_t now = mn_now_ns();
	if (now - dev->stats_last_ns < 2000000000ull)
		return;
	dev->stats_last_ns = now;
	uint64_t cbs = atomic_exchange(&dev->stat_cbs, 0);
	uint64_t draws = atomic_exchange(&dev->stat_draws, 0);
	uint64_t passes = atomic_exchange(&dev->stat_passes, 0);
	uint64_t enc_ns = atomic_exchange(&dev->stat_encode_ns, 0);
	uint64_t gpu_ns = atomic_exchange(&dev->stat_gpu_ns, 0);
	uint64_t cln_b = atomic_exchange(&dev->stat_clean_bytes, 0);
	uint64_t cln_ns = atomic_exchange(&dev->stat_clean_ns, 0);
	if (!cbs)
		return;

	char path[320];
	snprintf(path, sizeof(path), "/private/var/db/hakios-metal-cache/%u/stats-%s.txt",
	         (unsigned)getuid(), dev->proc_name);
	FILE *f = fopen(path, "w");
	if (!f) return;
	fprintf(f, "HakiosMetal-native (%s)\n", dev->proc_name);
	fprintf(f, "2s: cbs=%" PRIu64 " passes=%" PRIu64 " draws=%" PRIu64
	           " (hidden: %" PRIu64 ") encode=%.2f ms (%.1f us/draw) gpu=%.2f ms\n",
	        cbs, passes, draws, atomic_exchange(&dev->stat_hidden, 0),
	        (double)enc_ns / 1e6,
	        draws ? (double)enc_ns / (double)draws / 1e3 : 0.0,
	        (double)gpu_ns / 1e6);
	fprintf(f, "CPU caches: cleaned %.2f MB in %.2f ms\n",
	        (double)cln_b / (1024.0 * 1024.0), (double)cln_ns / 1e6);
	const uint64_t syn_n = atomic_exchange(&dev->stat_sync_n, 0), syn_b = atomic_exchange(&dev->stat_sync_bytes, 0);
	fprintf(f, "textures left alone: %" PRIu64 ", wrongly: %" PRIu64 "\n", atomic_exchange(&dev->stat_sync_skipped, 0),
	        atomic_load(&dev->stat_sync_wrong));
	fprintf(f, "textures over buffers: %" PRIu64 ", %.2f MB in %.2f ms:", syn_n, (double)syn_b / (1024.0 * 1024.0),
	        (double)atomic_exchange(&dev->stat_sync_ns, 0) / 1e6);
	for (unsigned k = 0; k < ARRAY_SIZE(dev->stat_sync_top); k++) {
		if (dev->stat_sync_top[k].n)
			fprintf(f, " %ux%u/%u(o%u h%u)x%" PRIu64, dev->stat_sync_top[k].w, dev->stat_sync_top[k].h, dev->stat_sync_top[k].fmt,
			        dev->stat_sync_top[k].origin, dev->stat_sync_top[k].host, dev->stat_sync_top[k].n);
	}
	memset(dev->stat_sync_top, 0, sizeof(dev->stat_sync_top));
	fprintf(f, "\n");
	mn_spec_report(f);
	if (mn_pass_times_on()) {
		uint64_t hz, all[4] = {0}, count = 0;

		__asm__("mrs %0, cntfrq_el0" : "=r"(hz));
		pthread_mutex_lock(&dev->pass_lock);
		for (unsigned i = 0; i < ARRAY_SIZE(dev->pass_top); i++) {
			all[0] += dev->pass_top[i].tile; all[1] += dev->pass_top[i].frag;
			all[2] += dev->pass_top[i].flush; all[3] += dev->pass_top[i].gap; count += dev->pass_top[i].n;
		}
		fprintf(f, "passes on the GPU: %" PRIu64 ", ms: geometry %.1f, pixels %.1f, flushes %.1f, between them %.1f\n", count,
		        1e3 * (double)all[0] / (double)hz, 1e3 * (double)all[1] / (double)hz, 1e3 * (double)all[2] / (double)hz,
		        1e3 * (double)all[3] / (double)hz);
		for (unsigned k = 0; k < 24; k++) {
			unsigned at = 0;
			uint64_t most = 0;

			for (unsigned i = 0; i < ARRAY_SIZE(dev->pass_top); i++) {
				if (dev->pass_top[i].tile + dev->pass_top[i].frag + dev->pass_top[i].flush > most) {
					most = dev->pass_top[i].tile + dev->pass_top[i].frag + dev->pass_top[i].flush;
					at = i;
				}
			}
			if (!most)
				break;
			fprintf(f, "  %ux%u %s %ux [%s]: %" PRIu64 " passes, %" PRIu64 " draws, %.0f%% of it, us each: geometry %.0f, pixels %.0f, flush %.0f; %.1f ms\n",
			        dev->pass_top[at].w, dev->pass_top[at].h, util_format_short_name((enum pipe_format)dev->pass_top[at].fmt), dev->pass_top[at].samples,
			        dev->pass_top[at].how, dev->pass_top[at].n,
			        dev->pass_top[at].draws, 100.0 * (double)dev->pass_top[at].area / (double)dev->pass_top[at].n /
			        ((double)dev->pass_top[at].w * dev->pass_top[at].h), 1e6 * (double)dev->pass_top[at].tile / (double)hz / (double)dev->pass_top[at].n,
			        1e6 * (double)dev->pass_top[at].frag / (double)hz / (double)dev->pass_top[at].n,
			        1e6 * (double)dev->pass_top[at].flush / (double)hz / (double)dev->pass_top[at].n, 1e3 * (double)most / (double)hz);
			dev->pass_top[at].tile = dev->pass_top[at].frag = dev->pass_top[at].flush = 0;
		}
		memset(dev->pass_top, 0, sizeof(dev->pass_top));
		pthread_mutex_unlock(&dev->pass_lock);
	}
	fprintf(f, "allocated: %.1f MB (bo_cache: %.1f MB)\n",
	        (double)atomic_load(&dev->allocated_bytes) / (1024.0 * 1024.0),
	        (double)dev->bo_cache_bytes / (1024.0 * 1024.0));
	fclose(f);
}

/* Adreno-only draw stats stubs */
void hakios_metal_draw_stats(uint64_t out[13]) { memset(out, 0, 13 * sizeof(uint64_t)); }
void hakios_metal_draw_group_stats(uint64_t a[8], uint64_t b[8], uint64_t c[8]) {
	memset(a, 0, 8 * sizeof(uint64_t)); memset(b, 0, 8 * sizeof(uint64_t)); memset(c, 0, 8 * sizeof(uint64_t));
}
int hakios_metal_draw_changed(uint32_t *r, uint32_t *c, int n) { (void)r; (void)c; (void)n; return 0; }
void hakios_metal_draw_loads(uint32_t out[256]) { memset(out, 0, 256 * sizeof(uint32_t)); }
uint64_t hakios_metal_draw_static_overlap(void) { return 0; }
uint64_t hakios_metal_draw_static_mismatch(uint64_t *ch, char *f, size_t s) {
	if (ch) *ch = 0; if (f && s) f[0] = 0; return 0;
}

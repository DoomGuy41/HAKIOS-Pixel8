/*
 * mn_internal.h: Native Mali-G715 (Valhall v11 CSF) Metal driver internals.
 * ZERO Gallium: uses only Mesa panfrost/genxml (v11), panfrost/lib, panfrost/kmod,
 * panfrost/compiler (Valhall), compiler/air, compiler/nir, and util.
 */
#ifndef MN_INTERNAL_H
#define MN_INTERNAL_H

#define PAN_ARCH 11

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#ifdef __APPLE__
#include <mach/mach_time.h>
#include <sys/mman.h>
#include <sys/sysctl.h>
#include <IOSurface/IOSurfaceRef.h>
#endif

#include "hakios-metal/hakios_metal.h"

#include "compiler/air/nir_air.h"
#include "compiler/glsl_types.h"
#include "compiler/nir/nir.h"
#include "compiler/nir/nir_builder.h"
#include "compiler/nir/nir_serialize.h"
#include "panfrost/compiler/pan_compiler.h"
#include "panfrost/compiler/pan_nir.h"
#include "panfrost/genxml/cs_builder.h"
#include "panfrost/genxml/gen_macros.h"
#include "panfrost/lib/kmod/kbase_kmod.h"
#include "panfrost/lib/kmod/pan_kmod.h"
#include "panfrost/lib/pan_afbc.h"
#include "panfrost/lib/pan_blend.h"
#include "panfrost/lib/pan_desc.h"
#include "panfrost/lib/pan_encoder.h"
#include "panfrost/lib/pan_format.h"
#include "panfrost/lib/pan_image.h"
#include "panfrost/lib/pan_layout.h"
#include "panfrost/lib/pan_mod.h"
#include "panfrost/lib/pan_props.h"
#include "panfrost/lib/pan_samples.h"
#include "panfrost/lib/pan_shader.h"
#include "panfrost/lib/pan_texture.h"
#include "panfrost/lib/pan_util.h"
#include "util/blob.h"
#include "util/mesa-blake3.h"
#include "util/u_dynarray.h"
#include "util/u_math.h"

#define MN_GPU_ID          0xb8a21020u /* Mali-G715 r1p2 (arch 11.8) */
#define MN_GPU_VARIANT     4u
#define MN_SB_LS           0u
#define MN_SB_RENDER       2u
#define MN_SB_COMPUTE      3u
#define MN_SB_DEFERRED     6u
#define MN_MAX_SLOTS       16u
#define MN_MAX_IMG         32u /* (a compute shader's array of a texture's levels is 17 of them) */
#define MN_MAX_TEX         32u
#define MN_MAX_SAMP        16u
#define MN_MAX_VATTR       31u
#define MN_MAX_VBUF        31u
#define MN_MAX_RTS         8u
#define MN_TEX_MAGIC       0x4d4e5458u /* 'MNTX' */

/* Fixed Valhall Shader Resource Table (SRT) layout */
enum mn_res_table {
	MN_TABLE_UBO              = 0,
	MN_TABLE_ATTRIBUTE        = 1,
	MN_TABLE_ATTRIBUTE_BUFFER = 2,
	MN_TABLE_SAMPLER          = 3,
	MN_TABLE_TEXTURE          = 4,
	MN_TABLE_IMAGE            = 5,
	MN_TABLE_SSBO             = 6,
	MN_NUM_TABLES             = 7,
};

/* UBO slot 15 is reserved for driver sysvals (pushed directly into FAU). */
#define MN_UBO_SYSVALS 15u

enum mn_sysval_kind {
	MN_SV_VIEWPORT_SCALE = 0,     /* float3 (12B) */
	MN_SV_VIEWPORT_OFFSET,        /* float3 (12B) */
	MN_SV_VERTEX_INSTANCE_OFFSETS,/* uint3: raw_vtx_off, base_vtx, base_inst */
	MN_SV_BLEND_CONSTANTS,        /* float4 (16B) */
	MN_SV_SAMPLE_POSITIONS,       /* uint64 (8B) */
	MN_SV_MULTISAMPLED,           /* uint32 (4B) */
	MN_SV_NUM_WORKGROUPS,         /* uint3  (12B) */
	MN_SV_WORKGROUP_SIZE,         /* uint3  (12B) */
	MN_SV_SSBO_SIZE,              /* param = ssbo slot */
	MN_SV_TEX_SIZE,               /* param = (tex_slot) | (dim<<8) | (arr<<16) */
	MN_SV_IMG_SIZE,               /* param = (img_slot) | (dim<<8) | (arr<<16) */
	MN_SV_IMG_SAMPLES,            /* param = img_slot */
	MN_SV_RT_CONVERSION,          /* param = rt | (size<<4) */
	MN_SV_LAYER_VIEW,             /* uint4: layer, amp_id, amp_count, vp_index */
	MN_SV_TESS_INFO,              /* uint4: segs, verts_per_patch, is_tri, patch_start */
	MN_SV_THREAD_BASE,            /* uint3: the first thread of this part of a dispatchThreads: grid */
	MN_SV_GROUP_BASE,             /* uint3: and its first threadgroup */
	MN_SV_GRID_THREADS,           /* uint3: the whole grid, in threads */
};

#define MN_MAX_SYSVALS 32u

struct mn_sysval_entry {
	uint32_t kind;
	uint32_t param;
};

struct mn_sysvals {
	unsigned count;
	struct mn_sysval_entry entries[MN_MAX_SYSVALS];
};

/* ---------- Error reporting ---------- */
void mn_fail(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
const char *mn_last_error(void);

/* ---------- Timing & CPU cache maintenance ---------- */
static inline uint64_t
mn_now_ns(void)
{
#ifdef __APPLE__
	static mach_timebase_info_data_t tb;
	if (!tb.denom) mach_timebase_info(&tb);
	uint64_t t = mach_absolute_time();
	return (t / tb.denom) * tb.numer + ((t % tb.denom) * tb.numer) / tb.denom;
#else
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
#endif
}

static inline void
mn_gpu_wmb(void)
{
#ifdef __aarch64__
	__asm__ volatile("dsb ishst" ::: "memory");
#else
	__sync_synchronize();
#endif
}

static inline void
mn_cache_clean_range(const void *ptr, size_t len)
{
#ifdef __aarch64__
	if (!ptr || !len) return;
	uintptr_t p = (uintptr_t)ptr & ~(uintptr_t)63u;
	uintptr_t end = ((uintptr_t)ptr + len + 63u) & ~(uintptr_t)63u;
	for (; p < end; p += 64)
		__asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
	__asm__ volatile("dsb ish" ::: "memory");
#else
	(void)ptr; (void)len;
#endif
}

static inline void
mn_cache_inval_range(const void *ptr, size_t len)
{
#ifdef __aarch64__
	if (!ptr || !len) return;
	uintptr_t p = (uintptr_t)ptr & ~(uintptr_t)63u;
	uintptr_t end = ((uintptr_t)ptr + len + 63u) & ~(uintptr_t)63u;
	for (; p < end; p += 64)
		__asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
	__asm__ volatile("dsb ish" ::: "memory");
#else
	(void)ptr; (void)len;
#endif
}

/* ---------- GPU BO & Linear Pool ---------- */
struct mn_bo {
	struct mn_device *dev;
	struct pan_kmod_bo *kmod_bo;
	void *cpu;
	uint64_t gpu;
	size_t size;
	uint32_t flags;
	bool cached;
	bool imported;
	void *host_va;   /* a range of addresses kept for a program's own pages (GPU address; cpu is the program's, and may go) */
	void (*host_free)(void *); /* the owner's deallocator of an imported range: only after its pages left the GPU */
	void *host_free_ctx;
	void *iosurf_ref; /* Retained IOSurfaceRef: released ONLY after kmod_bo unmap */
	_Atomic int refcnt;
	struct mn_bo *pool_next;
	uint64_t free_ns;
};

struct mn_pool_chunk {
	struct mn_bo *bo;
	size_t pos;
	struct mn_pool_chunk *next;
};

struct mn_pool {
	struct mn_device *dev;
	uint32_t bo_flags;
	size_t chunk_size;
	struct mn_pool_chunk *head;
};

struct mn_ptr {
	void *cpu;
	uint64_t gpu;
};

struct mn_bo *mn_bo_alloc(struct mn_device *dev, size_t size, uint32_t kmod_flags, bool cached);
struct mn_bo *mn_bo_import_host(struct mn_device *dev, void *host_ptr, size_t size);
void mn_bo_clean(struct mn_bo *bo, const void *at, size_t len);
void mn_bo_inval(struct mn_bo *bo, const void *at, size_t len);
void mn_bo_ref(struct mn_bo *bo);
void mn_bo_unref(struct mn_bo *bo);

void mn_pool_init(struct mn_pool *p, struct mn_device *dev, uint32_t bo_flags, size_t chunk_size);
void mn_pool_reset(struct mn_pool *p);
void mn_pool_fini(struct mn_pool *p);
struct mn_ptr mn_pool_alloc(struct mn_pool *p, size_t size, size_t align);

/* ---------- Formats ---------- */
enum { MN_F_DEPTH = 1, MN_F_STENCIL = 2, MN_F_COMPRESSED = 4 };

struct mn_format {
	unsigned mtl;
	enum pipe_format pipe;
	unsigned bw, bh, bytes, flags;
};

const struct mn_format *mn_find_format(unsigned mtl);
enum pipe_format mn_vertex_format(unsigned mtl_vfmt);

/* ---------- Precompiled internal shaders (preload / blit / copy / fill) ---------- */
struct mn_internal_shader {
	uint64_t spd_gpu;
	uint64_t vary_spd_gpu;
	uint64_t bin_gpu;
	struct pan_shader_info info;
	bool valid;
};

/* ---------- Device ---------- */
#define MN_BO_BUCKETS 20
#define MN_SURF_CACHE 64

struct mn_surf_entry {
	unsigned surface_id;
	void *base;
	size_t size;
	struct mn_bo *bo;
	uint64_t last_use;
};

struct mn_device {
	int fd;
	struct pan_kmod_dev *kdev;
	struct pan_kmod_vm *vm;
	const struct pan_model *model;
	uint64_t gpu_id;
	uint32_t gpu_variant;
	unsigned arch;
	unsigned tib_size;
	unsigned max_tiler_levels;
	uint64_t page_size;

	pthread_mutex_t lock;
	pthread_mutex_t vm_lock;
	pthread_mutex_t bo_cache_lock;
	struct mn_bo *bo_buckets[MN_BO_BUCKETS];
	size_t bo_cache_bytes;
	size_t bo_cache_cap;
	size_t bo_cache_keep;     /* never given back for age alone */
	bool window_server;          /* backboardd */
	bool bo_cache_timed;         /* a look at the cache's old buffers is due (mn_bo_cache_tick) */
	_Atomic uint64_t allocated_bytes;
	_Atomic uint32_t buf_made;
	_Atomic uint32_t buf_reused;
	_Atomic uint64_t buf_made_bytes;

	/* Shared static GPU allocations */
	pthread_mutex_t static_lock;
	struct mn_pool exec_pool;    /* executable shader binaries */
	struct mn_pool static_pool;  /* baked SHADER_PROGRAM / BLEND / SAMPLER / ATTRIBUTE */
	struct mn_bo *sample_pos_bo;
	uint64_t sample_pos_gpu;
	struct mn_bo *null_desc_bo;  /* zeroed 256B + dummy sampler */
	uint64_t dummy_sampler_gpu;
	uint64_t null_tex_gpu;
	struct mn_bo *tls_bo;        /* shared growable TLS scratch BO */
	size_t tls_bo_bytes;
	struct mn_bo *wls_bo;        /* shared growable WLS (threadgroup) BO */
	size_t wls_bo_bytes;

	/* Precompiled internal shaders */
	struct mn_internal_shader blit_vs;
	struct mn_internal_shader blit_fs_rgba;
	struct mn_internal_shader blit_fs_ms;
	struct mn_internal_shader blit_fs_3d;           /* a plane of a 3D texture, between two of them (mipmaps) */
	uint64_t blit_fs_vary_gpu;
	unsigned blit_fs_vary_cnt;
	struct mn_internal_shader preload_fs[4]; /* fast-path mask 1=RT0, 2=RT1, 3=RT0+RT1 */
	struct {
		uint32_t key; /* rt_mask | load_z << 8 | load_s << 9 | ms << 10 | unsigned targets << 11 | signed ones << 19 */
		struct mn_internal_shader sh;
	} preload_ext[64];
	unsigned preload_ext_cnt;
	struct mn_internal_shader ycc_fs[2];          /* two planes to RGB; [1]: three ten-bit samples a word. Made on first use */
	struct mn_internal_shader copy_cs[3], fill_cs[3]; /* by element: 16, 4, 1 bytes; made on first use */
	bool internals_ready;

	/* IOSurface BO cache */
	pthread_mutex_t surf_lock;
	struct mn_surf_entry surf_cache[MN_SURF_CACHE];
	uint64_t surf_tick;

	/* Diagnostics / stats */
	char proc_name[64];
	char cache_dir[256];
	uint64_t stats_last_ns;
	_Atomic uint64_t stat_cbs;
	_Atomic uint64_t stat_draws;
	_Atomic uint64_t stat_hidden;           /* ... of which taken back, a later one covering them (mn_pass_hide) */
	_Atomic uint64_t stat_passes;
	_Atomic uint64_t stat_encode_ns;
	_Atomic uint64_t stat_gpu_ns;
	/* (diagnostic, mn_pass_times_on(): the GPU's time by target; summed by the queues' wait threads) */
	pthread_mutex_t pass_lock;
	struct { uint32_t w, h, fmt, samples; char how[56]; uint64_t n, draws, tile, frag, flush, gap, area; } pass_top[64];
	_Atomic uint64_t stat_clean_bytes;
	_Atomic uint64_t stat_clean_ns;
	_Atomic uint64_t stat_sync_n, stat_sync_bytes, stat_sync_ns, stat_sync_skipped, stat_sync_wrong;      /* textures over a buffer or a surface's copy, flushed at commit */
	struct { unsigned w, h, fmt, origin, host; uint64_t n; } stat_sync_top[12];     /* ... which (torn by two threads at worst) */
};

/* ---------- Buffer, Texture, Sampler ---------- */
struct mn_buffer {
	struct mn_device *dev;
	struct mn_bo *bo;
	uint64_t length;
	bool cached;
	bool host;               /* its memory is the caller's own pages (newBufferWithBytesNoCopy:) */
	void *client;            /* ... or a copy of them, when the GPU cannot map them */
	_Atomic uint32_t asked;  /* how often the program has asked where its bytes are (mn_texture_sync_in) */
	_Atomic int gpu_wrote;   /* with a copy: the GPU's is the newer one, until its command buffers are over */
	_Atomic int inflight;
	void (*client_free)(void *);
	void *client_free_ctx;
	_Atomic int refcnt;
};

void mn_buffer_client_in(struct mn_buffer *b);

struct mn_texture {
	uint32_t magic;
	struct mn_device *dev;
	struct mn_bo *bo;
	struct mn_buffer *parent_buf;
	uint32_t sync_seen, sync_asked;                 /* over a buffer: flushes since its bytes last changed; its `asked` then */
	uint64_t sync_sum, sync_full;                   /* ... and a sample of them; all of them (the check alone) */
	struct mn_texture *parent_tex;
	unsigned origin; /* 0 own, 1 iosurface, 2 buffer, 3 compressed, 4 unaligned shadow */
	unsigned type;
	unsigned pixel_format;
	enum pipe_format pipe_fmt;
	unsigned width, height, depth, levels, samples, usage;
	unsigned base_level, base_slice;                /* a view's first ones, in the image */
	unsigned bytes_per_pixel;
	uint64_t bytes_per_row;
	uint64_t plane_offset;
	uint64_t allocated_bytes;
	bool gpu_only;
	unsigned iosurface_id;
#ifdef __APPLE__
	IOSurfaceRef iosurf_ref;
#endif
	void *shadow_host;
	uint64_t shadow_stride;
	uint64_t shadow_size;

	struct pan_image_plane plane;
	struct pan_image image;
	struct pan_image_view iview;
	/* Depth32Float_Stencil8: depth is `image`, a Z32_FLOAT one, and stencil an S8 one of its own behind it in the same
	 * memory (one image of both cannot be sampled: its depth reads as 0) */
	bool has_stencil;
	struct pan_image_plane s_plane;
	struct pan_image s_image;
	uint64_t s_offset;

	/* Pre-baked Mali v11 TEXTURE descriptor (32 bytes, uploaded in static_pool) */
	struct mali_texture_packed desc;
	uint64_t desc_gpu;
	bool desc_valid;

	unsigned char swizzle[4];
	_Atomic int refcnt;
};

struct mn_sampler {
	struct mn_device *dev;
	struct hakios_metal_sampler_desc mdesc;
	/* Pre-baked Mali v11 SAMPLER descriptor (32 bytes, uploaded in static_pool) */
	struct mali_sampler_packed desc;
	uint64_t desc_gpu;
	uint32_t words[4];
	_Atomic int refcnt;
};

/* ---------- Compiled Stage, Program, Kernel ---------- */
struct mn_bind {
	unsigned metal;
	unsigned slot;
	bool write;
	unsigned level_of_plus1, level; /* an image that is one mip level of the texture at level_of_plus1 - 1 (nir_air.h) */
};

struct mn_stage {
	mesa_shader_stage stage;
	struct pan_shader_info pan_info;
	struct mn_sysvals sysvals;
	struct air_shader_info air_info;
	void *air_mem;

	struct mn_bind ubo[MN_MAX_SLOTS];
	struct mn_bind ssbo[MN_MAX_SLOTS];
	struct mn_bind img[MN_MAX_IMG];
	unsigned n_ubo, n_ssbo, n_img;
	int tg_slot;
	unsigned n_tex, n_samp;
	uint32_t inline_samp_mask;
	struct mali_sampler_packed inline_samp_desc[32];
	uint32_t inputs_mask;
	uint64_t outputs_mask;
	bool writes_psiz;
	bool has_fbfetch;

	/* Uploaded executable binary + baked SHADER_PROGRAM descriptors */
	uint64_t bin_gpu;
	uint32_t bin_size;
	uint64_t spd_gpu;       /* primary (VS points / FS / CS) */
	uint64_t spd_tri_gpu;   /* VS triangles (no_psiz_offset) */
	uint64_t spd_vary_gpu;  /* VS secondary varying shader (if secondary_enable) */
	uint64_t tls_gpu;       /* LOCAL_STORAGE descriptor (if tls/wls needed) */

	char name[160];
};

struct mn_vattr {
	bool set;
	unsigned format;
	unsigned offset;
	unsigned buffer_index;
};

struct mn_vlayout {
	bool set;
	unsigned stride;
	unsigned step_function;
	unsigned step_rate;
};

struct mn_blend_cfg {
	int enabled;
	unsigned rgb_op, alpha_op;
	unsigned src_rgb, dst_rgb, src_alpha, dst_alpha;
	unsigned write_mask;
};

struct mn_program {
	struct mn_device *dev;
	struct mn_stage *vs;
	struct mn_stage *fs;
	unsigned color_format;
	unsigned samples;
	int8_t plain_position;          /* mn_plain_position (0: not asked yet) */
	bool no_raster;                 /* rasterizationEnabled = NO: run for what its vertex function writes */
	bool alpha_to_coverage;
	struct mn_vattr vattr[MN_MAX_VATTR];
	struct mn_vlayout vlayout[MN_MAX_VBUF];
	struct mn_blend_cfg blend[MN_MAX_RTS];
	bool blend_dirty;
	bool vattr_dirty;

	/* Baked descriptors */
	uint64_t vattr_desc_gpu;
	unsigned vattr_count;
	uint64_t fs_vary_desc_gpu;
	unsigned fs_vary_count;
	uint64_t blend_desc_gpu;
	enum pipe_format baked_rt_fmts[MN_MAX_RTS];
	unsigned baked_rt_count;

	char name[256];
	_Atomic int refcnt;

	/* What a specialisation of its fragment stage needs (hakios_metal_program_specialize_part) */
	uint8_t key[32];                /* the hash of what it was made from */
	struct mn_stage *vs_iface;      /* the vertex function's varyings with their names: big fragment stages only */
	struct mn_program *base;        /* a specialisation's: the program whose vertex stage it shares, held */
};

struct mn_kernel {
	struct mn_device *dev;
	struct mn_stage *cs;
	unsigned local[3];
	bool local_variable;
	_Atomic int refcnt;
};

/* ---------- Queue & Command Buffer ---------- */
struct mn_queue {
	struct mn_device *dev;
	uint32_t group_handle;
	struct mn_bo *ring_bo;
	uint8_t *user_io;
	uint64_t ring_insert;
	uint64_t heap_ctx_va;
	uint64_t first_chunk_va;
	uint32_t heap_chunk_size;
	struct mn_bo *heap_desc_bo;
	struct mn_bo *tmp_geom_bo;
	struct mn_bo *oom_cs_bo;
	uint32_t oom_cs_len;
	struct mn_bo *oom_save_bo;
	struct mn_bo *sync_bo;
	volatile uint64_t *sync_cell;
	_Atomic uint64_t seqno_submit;
	_Atomic uint64_t seqno_done;

	pthread_mutex_t submit_lock;
	pthread_mutex_t wait_lock;
	pthread_cond_t wait_cond;
	pthread_t wait_thread;
	bool stopping;
	bool lost;         /* its group is gone and could not be made again */
	bool free_on_exit; /* freed from its own wait thread (a callback let go of the last reference): the thread does it */
	struct mn_cb *wait_head;
	struct mn_cb *wait_tail;

	/* Per-queue recycled 256 KB pool chunks (avoids global bo_cache_lock per CB) */
	pthread_mutex_t pool_lock;
	struct mn_pool_chunk *free_chunks;
	unsigned free_chunk_count;
};

/* A draw of the open pass that a later one may hide (mn_pass_hide) */
struct mn_drawn {
	uint16_t at[4];                 /* no pixel of it is outside: x0, y0, and x1, y1 past the last */
	uint8_t targets;                /* the colour attachments it writes */
	uint64_t *run;                  /* its RUN_IDVS */
};

struct mn_cb_pass_state {
	uint32_t reach[4];              /* where its draws can be: x0, y0, and x1, y1 past the last (mn_pass_bounds) */
	struct mn_drawn drawn[96];
	unsigned ndrawn;
	uint64_t time_gpu;              /* (diagnostic: this pass's struct mn_pass_time) */
	bool active;
	bool ended;     /* the encoder has ended: what it does not store may be dropped (hakios_metal_cb_end_pass) */
	unsigned unstored; /* the colour attachments whose tiles are not written */
	struct hakios_metal_render_pass rp;
	struct pan_fb_info fb;
	uint64_t tiler_gpu;
	uint64_t oom_ctx_gpu;
	uint32_t width, height;
	unsigned draw_count;
	struct pan_image_view rt_views[MN_MAX_RTS];
	struct pan_image_view z_view, s_view;

	/* Dirty tracking inside active pass (eliminates redundant state emission) */
	struct mn_program *last_prog;
	uint64_t last_scissor_u64;
	bool scissor_valid;
	float last_znear, last_zfar;
	bool depth_clamp_valid;
	uint32_t last_dcd0, last_dcd1;
	bool dcd_valid;
	uint64_t last_zsd_gpu;
	struct mali_depth_stencil_packed last_zsd;
	bool zsd_valid;
	uint64_t last_blend_gpu;
	float last_blend_color[4];
	bool blend_valid;
};

struct mn_cb {
	struct mn_queue *queue;
	struct mn_device *dev;
	struct mn_pool pool;

	/* Secondary CSF command stream being recorded directly */
	struct cs_builder cs;
	bool cs_started;
	uint64_t cs_root_gpu;
	uint32_t cs_root_size;

	/* Active render pass (consecutive draws into same pass batch together) */
	struct mn_cb_pass_state pass;

	/* Vertex textures/samplers set via cb_set_vertex_textures */
	struct mn_texture *vs_tex[MN_MAX_TEX];
	unsigned vs_tex_count;
	struct mn_sampler *vs_samp[MN_MAX_SAMP];
	unsigned vs_samp_count;

	/* Threadgroup memory lengths for compute */
	unsigned tg_len[8];

	/* Indirect args for next draw */
	struct mn_buffer *indirect_buf;
	uint64_t indirect_off;

	/* Kept references & cache maintenance lists (inline fast-path avoids malloc/free per CB) */
	struct mn_bo *kept_bos_inline[32];
	struct mn_bo **kept_bos;
	unsigned kept_bo_count, kept_bo_cap;
	struct mn_buffer *clean_bufs_inline[16];
	struct mn_buffer **clean_bufs;
	unsigned clean_buf_count, clean_buf_cap;
	struct mn_held { struct mn_buffer *b; struct mn_texture *t; } *held;    /* mn_cb_hold */
	unsigned held_count, held_cap;
	struct mn_texture *shadow_wb_inline[4];
	struct mn_texture **shadow_writebacks;
	unsigned shadow_wb_count, shadow_wb_cap;
	/* Constants the CPU gives the shader's registers (FAU): copied at commit, not as the draw is recorded -- Metal reads a buffer when
	 * the commands run, and a program may fill it until then */
	struct mn_late { uint32_t *dst; const uint8_t *src; uint32_t bytes; } *late;
	unsigned late_count, late_cap;
	/* uncompressed stand-ins of compressed textures for copies by rows (mn_cb_staging) */
	struct mn_texture **staging;
	unsigned staging_count, staging_cap;
	struct mn_texture **sync_texs;   /* sampled textures whose memory the CPU may have written: made visible once, at commit */
	unsigned sync_tex_count, sync_tex_cap;

	/* IOSurface IDs written by this CB: marked busy via KB_HAKIOS_SURFACE_BUSY (+1 at commit, -1 at GPU completion)
	 * so MiniIOMobileFramebuffer & MiniIOSurface wait for Mali before scanning out or locking */
	uint32_t busy_surfs[16];
	unsigned busy_surf_count;
	bool busy_marked;

	/* Status, completion, stats */
	_Atomic int status;
	bool skip_refused;
	unsigned skipped_count;
	char last_skipped[200];
	char error[256];

	uint64_t fence_seqno;
	uint64_t ring_at; /* where its entry begins in the queue's ring */
	unsigned replays; /* put on the ring again after the queue was lost (mn_queue_recover) */
	void *tilers;     /* the last pass's tiler context: with its copy as packed and the pass before's (mn_tiler_keep) */
	struct mn_pass_time *times;     /* (diagnostic: the passes' GPU timestamps, in the pool) */
	uint64_t encode_ns;
	unsigned encode_tick;
	uint64_t commit_ns;
	uint64_t done_ns;
	unsigned stat_passes;
	unsigned stat_draws;
	unsigned stat_hidden;
	unsigned stat_dispatches;
	unsigned stat_copies;
	unsigned stat_clears;

	void (*callback)(hakios_metal_cb *cb, void *ctx);
	void *callback_ctx;
	struct mn_cb *wait_next;
	_Atomic int refcnt; /* the owner's, and the wait thread's from commit until it has let go */
	bool called;        /* under state_lock: the callback has returned */
	pthread_mutex_t state_lock;
	pthread_cond_t state_cond;
};

/* ---------- Internal helpers across translation units ---------- */
void mn_device_init_internals(struct mn_device *dev);
#define MN_COPY_GROUP 64 /* threads in a group of the copy's shader */
struct mn_internal_shader *mn_get_ycc_fs(struct mn_device *dev, bool packed);
struct mn_internal_shader *mn_get_copy_cs(struct mn_device *dev, bool fill, unsigned element);
struct mn_internal_shader *mn_get_preload_fs(struct mn_device *dev, uint8_t rt_mask, uint8_t uints, uint8_t sints, bool load_z, bool load_s, bool ms);
bool mn_texture_at(const struct mn_texture *t, unsigned level, unsigned slice, unsigned x, unsigned y, bool stencil, uint64_t *at, uint64_t *row, uint64_t *image);
void mn_texture_bake_desc(struct mn_texture *t);
void mn_texture_sync_in(struct mn_texture *t);
void mn_texture_sync_out(struct mn_texture *t);
void mn_program_bake_vattrs(struct mn_program *p);
void mn_program_bake_blends(struct mn_program *p, const struct pan_fb_info *fb,
                            struct mn_pool *dyn_pool, const float blend_color[4],
                            uint64_t *out_blend_gpu);
void mn_program_ref(struct mn_program *p);
void mn_program_unref(struct mn_program *p);
void mn_kernel_ref(struct mn_kernel *k);
void mn_kernel_unref(struct mn_kernel *k);
void mn_buffer_ref(struct mn_buffer *b);
void mn_buffer_unref(struct mn_buffer *b);
void mn_texture_ref(struct mn_texture *t);
void mn_texture_unref(struct mn_texture *t);
void mn_sampler_ref(struct mn_sampler *s);
void mn_sampler_unref(struct mn_sampler *s);

uint64_t mn_id_register(void *obj, int kind);
void mn_id_unregister(void *obj);
void *mn_id_lookup(uint64_t id, int kind);
struct mn_buffer *mn_va_find_buf(uint64_t va, uint64_t *out_off);

void mn_cb_keep_bo(struct mn_cb *cb, struct mn_bo *bo);
void mn_cb_mark_clean(struct mn_cb *cb, struct mn_buffer *b);
void mn_cb_mark_shadow_wb(struct mn_cb *cb, struct mn_texture *t);

void mn_stats_maybe_report(struct mn_device *dev);

/*
 * Where a frame's GPU time goes, pass by pass: with /private/var/tmp/hakios-metal-passtime there, four GPU timestamps a pass (its
 * geometry begun, tiled, its pixels drawn, the caches flushed), summed by target into the stats file.
 */
struct mn_pass_time {
	uint64_t t[4];
	uint32_t w, h, fmt, samples, draws, area;       /* (AREA: the pixels of the tiles walked) */
	char how[56];                   /* targets, what of them is loaded, cleared, stored, resolved; the tile's size */
	struct mn_pass_time *before;
};
bool mn_pass_times_on(void);
void mn_spec_report(FILE *f);

#endif /* MN_INTERNAL_H */

/*
 * mn_cmd.c: Direct CSF command buffer encoder, batched render passes with
 * dirty-state tracking, resource table / FAU push emission, pre-frame preload,
 * compute dispatch, blit/copy/fill, and kbase queue submission + completion.
 */
#include "mn_internal.h"
#include <arm_neon.h>
#include <sys/ioctl.h>
#include "drm-uapi/mali_kbase_ioctl.h"

struct mn_surface_busy {
	uint32_t surface;
	int32_t delta;
};
#define MN_SURFACE_BUSY _IOW(0x80, 0xE3, struct mn_surface_busy)

static void
mn_cb_mark_busy_surf_id(struct mn_cb *cb, uint32_t sid)
{
	if (!cb || sid == 0) return;
	for (unsigned i = 0; i < cb->busy_surf_count; i++) {
		if (cb->busy_surfs[i] == sid) return;
	}
	if (cb->busy_surf_count < ARRAY_SIZE(cb->busy_surfs))
		cb->busy_surfs[cb->busy_surf_count++] = sid;
}

static void
mn_cb_mark_busy_surface(struct mn_cb *cb, const struct mn_texture *t)
{
	if (t && t->iosurface_id != 0)
		mn_cb_mark_busy_surf_id(cb, t->iosurface_id);
}

static void
mn_cb_surface_busy_ioctl(struct mn_cb *cb, int32_t delta)
{
	if (!cb || !cb->dev || cb->dev->fd < 0 || cb->busy_surf_count == 0) return;
	for (unsigned i = 0; i < cb->busy_surf_count; i++) {
		struct mn_surface_busy b = { cb->busy_surfs[i], delta };
		ioctl(cb->dev->fd, MN_SURFACE_BUSY, &b);
	}
}

/* the tiler context is the one thing of a command buffer the GPU writes in: with a copy of it the buffer can run again */
struct mn_tiler_keep {
	struct mali_tiler_context_packed desc, packed;
	struct mn_tiler_keep *before;
};

/* ---------- CS chunk allocator backed by cb->pool ---------- */
static struct cs_buffer
mn_cb_alloc_cs_chunk(void *cookie)
{
	struct mn_cb *cb = cookie;
	const uint32_t bytes = 16384;
	struct mn_ptr p = mn_pool_alloc(&cb->pool, bytes, 64);
	return (struct cs_buffer){
		.cpu = p.cpu,
		.gpu = p.gpu,
		.capacity = p.cpu ? (bytes / sizeof(uint64_t)) : 0,
	};
}

static struct cs_buffer
mn_ring_alloc_fail(void *cookie)
{
	(void)cookie;
	fprintf(stderr, "HakiosMetal-native: ring entry overflow\n");
	abort();
}

static void
mn_cb_ensure_cs(struct mn_cb *cb)
{
	if (cb->cs_started)
		return;
	struct cs_buffer root = mn_cb_alloc_cs_chunk(cb);
	struct cs_builder_conf conf = {
		.nr_registers = 96,
		.nr_kernel_registers = 4,
		.alloc_buffer = mn_cb_alloc_cs_chunk,
		.cookie = cb,
	};
	cs_builder_init(&cb->cs, &conf, root);
	cb->cs_root_gpu = root.gpu;
	cb->cs_started = true;
}

/*
 * What the GPU has written, seen by the GPU's next work: only the texture units' own read-only caches are behind (Mesa's panvk,
 * add_memory_dependency). The L2 is one for the whole GPU and the shaders' load/store caches are kept coherent with it: those two
 * are for the CPU and the panel, and a command buffer ends with them (mn_ring_put). Cleaned and emptied after each pass, as before
 * 2026-12-24, every picture a pass had drawn went out to memory and was read back from there by the next.
 */
static void
mn_cs_see_writes(struct cs_builder *b)
{
	cs_move32_to(b, cs_reg32(b, 90), 0);
	cs_flush_caches(b, MALI_CS_FLUSH_MODE_NONE, MALI_CS_FLUSH_MODE_NONE, MALI_CS_OTHER_FLUSH_MODE_INVALIDATE, cs_reg32(b, 90),
	                cs_defer(0, MN_SB_LS));
	cs_wait_slot(b, MN_SB_LS);
}

/* ---------- Reference & cache tracking on CB ---------- */
/* The encoding time of the statistics, from one call in sixteen: two clock reads a draw were 3% of backboardd */
static inline uint64_t
mn_encode_begin(struct mn_cb *cb)
{
	return (cb->encode_tick++ & 15) == 0 ? mn_now_ns() : 0;
}

static inline void
mn_encode_end(struct mn_cb *cb, uint64_t t0)
{
	if (t0) cb->encode_ns += (mn_now_ns() - t0) * 16;
}

void
mn_cb_keep_bo(struct mn_cb *cb, struct mn_bo *bo)
{
	if (!bo) return;
	/* Dedup against last 8 entries (common hot path) */
	unsigned start = cb->kept_bo_count > 8 ? cb->kept_bo_count - 8 : 0;
	for (unsigned i = start; i < cb->kept_bo_count; i++) {
		if (cb->kept_bos[i] == bo) return;
	}
	if (cb->kept_bo_count == cb->kept_bo_cap) {
		unsigned ncap = cb->kept_bo_cap ? cb->kept_bo_cap * 2 : 64;
		if (cb->kept_bos == cb->kept_bos_inline) {
			struct mn_bo **nb = malloc(ncap * sizeof(*nb));
			memcpy(nb, cb->kept_bos_inline, cb->kept_bo_count * sizeof(*nb));
			cb->kept_bos = nb;
		} else {
			cb->kept_bos = realloc(cb->kept_bos, ncap * sizeof(*cb->kept_bos));
		}
		cb->kept_bo_cap = ncap;
	}
	mn_bo_ref(bo);
	cb->kept_bos[cb->kept_bo_count++] = bo;
}

/* a word at SRC, to be at DST when the commands run (the runs of a buffer's words are one entry) */
static void
mn_cb_late(struct mn_cb *cb, uint32_t *dst, const uint8_t *src)
{
	struct mn_late *l = cb->late_count ? &cb->late[cb->late_count - 1] : NULL;

	if (l && (uint8_t *)l->dst + l->bytes == (uint8_t *)dst && l->src + l->bytes == src) {
		l->bytes += 4;
		return;
	}
	if (cb->late_count == cb->late_cap) {
		const unsigned cap = cb->late_cap ? 2 * cb->late_cap : 256;
		struct mn_late *n = realloc(cb->late, cap * sizeof(*n));

		if (!n) {
			memcpy(dst, src, 4);
			return;
		}
		cb->late = n;
		cb->late_cap = cap;
	}
	cb->late[cb->late_count++] = (struct mn_late){ dst, src, 4 };
}

/* what a lookup by address gave (mn_va_find_buf, mn_id_lookup), kept until the command buffer goes */
static void
mn_cb_hold(struct mn_cb *cb, struct mn_buffer *b, struct mn_texture *t)
{
	for (unsigned i = cb->held_count > 16 ? cb->held_count - 16 : 0; i < cb->held_count; i++) {
		if (cb->held[i].b == b && cb->held[i].t == t) {
			mn_buffer_unref(b);
			mn_texture_unref(t);
			return;
		}
	}
	if (cb->held_count == cb->held_cap) {
		cb->held_cap = cb->held_cap ? cb->held_cap * 2 : 32;
		cb->held = realloc(cb->held, cb->held_cap * sizeof(*cb->held));
	}
	cb->held[cb->held_count++] = (struct mn_held){ b, t };
}

void
mn_cb_mark_clean(struct mn_cb *cb, struct mn_buffer *b)
{
	if (!b || !b->bo) return;
	mn_cb_keep_bo(cb, b->bo);
	if (!b->cached && !b->client) return;
	for (unsigned i = 0; i < cb->clean_buf_count; i++) {
		if (cb->clean_bufs[i] == b) return;
	}
	if (cb->clean_buf_count == cb->clean_buf_cap) {
		unsigned ncap = cb->clean_buf_cap ? cb->clean_buf_cap * 2 : 32;
		if (cb->clean_bufs == cb->clean_bufs_inline) {
			struct mn_buffer **nb = malloc(ncap * sizeof(*nb));
			memcpy(nb, cb->clean_bufs_inline, cb->clean_buf_count * sizeof(*nb));
			cb->clean_bufs = nb;
		} else {
			cb->clean_bufs = realloc(cb->clean_bufs, ncap * sizeof(*cb->clean_bufs));
		}
		cb->clean_buf_cap = ncap;
	}
	mn_buffer_ref(b);
	cb->clean_bufs[cb->clean_buf_count++] = b;
}

/* What the CPU wrote to a texture that shares its memory with a buffer, or shadows an IOSurface, before the commit: once a
 * command buffer, not at each binding (backboardd spent an eighth of its CPU time cleaning the same textures per draw) */
static void
mn_cb_mark_sync(struct mn_cb *cb, struct mn_texture *t)
{
	if (!t || (t->origin != 2 && t->origin != 4)) return;
	for (unsigned i = cb->sync_tex_count; i-- > 0;) {
		if (cb->sync_texs[i] == t) return;
	}
	if (cb->sync_tex_count == cb->sync_tex_cap) {
		unsigned ncap = cb->sync_tex_cap ? cb->sync_tex_cap * 2 : 32;
		struct mn_texture **nt = realloc(cb->sync_texs, ncap * sizeof(*nt));
		if (!nt) {
			mn_texture_sync_in(t);
			return;
		}
		cb->sync_texs = nt;
		cb->sync_tex_cap = ncap;
	}
	mn_texture_ref(t);
	cb->sync_texs[cb->sync_tex_count++] = t;
}

void
mn_cb_mark_shadow_wb(struct mn_cb *cb, struct mn_texture *t)
{
	if (!t || t->origin != 4) return;
	for (unsigned i = 0; i < cb->shadow_wb_count; i++) {
		if (cb->shadow_writebacks[i] == t) return;
	}
	if (cb->shadow_wb_count == cb->shadow_wb_cap) {
		unsigned ncap = cb->shadow_wb_cap ? cb->shadow_wb_cap * 2 : 16;
		if (cb->shadow_writebacks == cb->shadow_wb_inline) {
			struct mn_texture **nb = malloc(ncap * sizeof(*nb));
			memcpy(nb, cb->shadow_wb_inline, cb->shadow_wb_count * sizeof(*nb));
			cb->shadow_writebacks = nb;
		} else {
			cb->shadow_writebacks = realloc(cb->shadow_writebacks,
			                                ncap * sizeof(*cb->shadow_writebacks));
		}
		cb->shadow_wb_cap = ncap;
	}
	mn_texture_ref(t);
	cb->shadow_writebacks[cb->shadow_wb_count++] = t;
}

/* ---------- Helper: Metal enum translations ---------- */
static enum mali_draw_mode
mn_draw_mode(unsigned mtl_prim)
{
	switch (mtl_prim) {
	case 0: return MALI_DRAW_MODE_POINTS;
	case 1: return MALI_DRAW_MODE_LINES;
	case 2: return MALI_DRAW_MODE_LINE_STRIP;
	case 3: return MALI_DRAW_MODE_TRIANGLES;
	case 4: return MALI_DRAW_MODE_TRIANGLE_STRIP;
	default: return MALI_DRAW_MODE_TRIANGLES;
	}
}

static enum mali_func
mn_depth_func(unsigned c)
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

static enum mali_stencil_op
mn_stencil_op(unsigned op)
{
	switch (op) {
	case 0: return MALI_STENCIL_OP_KEEP;
	case 1: return MALI_STENCIL_OP_ZERO;
	case 2: return MALI_STENCIL_OP_REPLACE;
	case 3: return MALI_STENCIL_OP_INCR_SAT;
	case 4: return MALI_STENCIL_OP_DECR_SAT;
	case 5: return MALI_STENCIL_OP_INVERT;
	case 6: return MALI_STENCIL_OP_INCR_WRAP;
	case 7: return MALI_STENCIL_OP_DECR_WRAP;
	default: return MALI_STENCIL_OP_KEEP;
	}
}

static void
mn_pack_buffer_desc(void *out, uint64_t addr, uint32_t size)
{
	pan_cast_and_pack(out, BUFFER, cfg) {
		cfg.size = size;
		cfg.address = addr;
	}
}

/* ---------- Stage bindings (SRT + FAU push constants) ---------- */
struct mn_draw_sysval_ctx {
	float vp_scale[3];
	float vp_offset[3];
	uint32_t raw_vtx_off;
	int32_t base_vtx;
	uint32_t base_inst;
	float blend_color[4];
	uint64_t sample_pos_gpu;
	uint32_t multisampled;
	uint32_t num_wg[3];
	uint32_t wg_size[3];
	uint32_t thread_base[3], group_base[3], grid[3];
	hakios_metal_buffer *const *bufs;
	const uint64_t *offs;
	unsigned nbuf;
	hakios_metal_texture *const *texs;
	unsigned ntex;
	const struct pan_fb_info *fb;
	uint32_t layer_view[4];
	uint32_t tess_info[4];
};

static void
mn_fill_sysval_ubo(const struct mn_stage *st, const struct mn_draw_sysval_ctx *sc, uint32_t *out_words)
{
	for (unsigned i = 0; i < st->sysvals.count; i++) {
		uint32_t *dst = out_words + i * 4;
		memset(dst, 0, 16);
		const struct mn_sysval_entry *e = &st->sysvals.entries[i];
		switch (e->kind) {
		case MN_SV_VIEWPORT_SCALE:
			memcpy(dst, sc->vp_scale, 12);
			break;
		case MN_SV_VIEWPORT_OFFSET:
			memcpy(dst, sc->vp_offset, 12);
			break;
		case MN_SV_VERTEX_INSTANCE_OFFSETS:
			dst[0] = sc->raw_vtx_off;
			dst[1] = (uint32_t)sc->base_vtx;
			dst[2] = sc->base_inst;
			break;
		case MN_SV_BLEND_CONSTANTS:
			memcpy(dst, sc->blend_color, 16);
			break;
		case MN_SV_SAMPLE_POSITIONS:
			memcpy(dst, &sc->sample_pos_gpu, 8);
			break;
		case MN_SV_MULTISAMPLED:
			dst[0] = sc->multisampled;
			break;
		case MN_SV_NUM_WORKGROUPS:
			memcpy(dst, sc->num_wg, 12);
			break;
		case MN_SV_WORKGROUP_SIZE:
			memcpy(dst, sc->wg_size, 12);
			break;
		case MN_SV_SSBO_SIZE: {
			unsigned slot = e->param;
			uint32_t sz = 0;
			if (slot < st->n_ssbo) {
				unsigned m = st->ssbo[slot].metal;
				if (m < sc->nbuf && sc->bufs[m]) {
					struct mn_buffer *b = (struct mn_buffer *)sc->bufs[m];
					uint64_t o = sc->offs ? sc->offs[m] : 0;
					sz = o < b->length ? (uint32_t)(b->length - o) : 0;
				}
			}
			dst[0] = sz;
			break;
		}
		case MN_SV_TEX_SIZE: {
			unsigned tslot = e->param & 0xffu;
			if (tslot < sc->ntex && sc->texs[tslot]) {
				struct mn_texture *t = (struct mn_texture *)sc->texs[tslot];
				dst[0] = t->width;
				dst[1] = t->height;
				dst[2] = t->depth;
			}
			break;
		}
		case MN_SV_IMG_SIZE: {
			unsigned islot = e->param & 0xffu;
			if (islot < st->n_img) {
				unsigned m = st->img[islot].metal;
				if (m < sc->ntex && sc->texs[m]) {
					struct mn_texture *t = (struct mn_texture *)sc->texs[m];
					dst[0] = t->width;
					dst[1] = t->height;
					dst[2] = t->depth;
				}
			}
			break;
		}
		case MN_SV_IMG_SAMPLES:
			dst[0] = 1;
			break;
		case MN_SV_RT_CONVERSION: {
			unsigned rt = e->param & 0xfu;
			unsigned sz = (e->param >> 4) & 0xffu;
			enum pipe_format pf = (sc->fb && rt < MN_MAX_RTS && sc->fb->rts[rt].view)
			                      ? sc->fb->rts[rt].view->format
			                      : PIPE_FORMAT_R8G8B8A8_UNORM;
			dst[0] = (uint32_t)(GENX(pan_blend_get_internal_desc)(pf, rt, sz, false) >> 32);
			break;
		}
		case MN_SV_LAYER_VIEW:
			memcpy(dst, sc->layer_view, 16);
			break;
		case MN_SV_TESS_INFO:
			memcpy(dst, sc->tess_info, 16);
			break;
		case MN_SV_THREAD_BASE:
			memcpy(dst, sc->thread_base, 12);
			break;
		case MN_SV_GROUP_BASE:
			memcpy(dst, sc->group_base, 12);
			break;
		case MN_SV_GRID_THREADS:
			memcpy(dst, sc->grid, 12);
			break;
		default:
			break;
		}
	}
}

/*
 * Constants are pushed with the values they have when the draw is encoded. A value a kernel of the same or an earlier
 * command buffer computes is not there yet (CoreAnimation's always-on screen: sum_apl_and_compute_dimming_factor leaves
 * the factor the next draw multiplies the picture with; read too early it is 0, the picture black). The command stream
 * copies those words when it gets there; the kernel's own end has waited for it and written the caches back.
 */
static void
mn_push_live_words(struct mn_cb *cb, const struct mn_stage *st, unsigned words, uint64_t fau,
                   const uint64_t live[32], const size_t len[32])
{
	struct cs_builder *b = &cb->cs;
	bool stored = false;

	for (unsigned i = 0; i < words;) {
		unsigned n = 0, ubo = 0, off = 0;

		for (; n < 4 && i + n < words && !BITSET_TEST(st->pan_info.fau.is_const, i + n); n++) {
			const unsigned u = st->pan_info.fau.words[i + n].relocation.ubo;
			const unsigned o = st->pan_info.fau.words[i + n].relocation.offset;
			if (u >= 32 || !live[u] || o + 4 > len[u] || (n && (u != ubo || o != off + 4 * n)))
				break;
			if (!n) {
				ubo = u;
				off = o;
			}
		}
		if (!n) {
			i++;
			continue;
		}
		cs_move64_to(b, cs_reg64(b, 90), live[ubo] + off);
		cs_move64_to(b, cs_reg64(b, 92), fau + 4 * i);
		cs_load_to(b, cs_reg_tuple(b, 86, n), cs_reg64(b, 90), BITFIELD_MASK(n), 0);
		cs_wait_slot(b, MN_SB_LS);
		cs_store(b, cs_reg_tuple(b, 86, n), cs_reg64(b, 92), BITFIELD_MASK(n), 0);
		stored = true;
		i += n;
	}
	if (stored)
		cs_wait_slot(b, MN_SB_LS);
}

static void
mn_emit_stage_bindings(struct mn_cb *cb, const struct mn_stage *st, struct mn_program *prog,
                       hakios_metal_buffer *const *bufs, const uint64_t *offs, unsigned nbuf,
                       hakios_metal_texture *const *texs, unsigned ntex,
                       hakios_metal_sampler *const *samps, unsigned nsamp,
                       const struct mn_draw_sysval_ctx *sc,
                       uint64_t *out_srt, uint64_t *out_fau)
{
	struct mn_device *dev = cb->dev;

	/* 0. Resolve argument buffer members (if any) into local binding tables */
	hakios_metal_buffer *arg_bufs[32];
	uint64_t arg_offs[32];
	hakios_metal_texture *arg_texs[MN_MAX_TEX];
	hakios_metal_sampler *arg_samps[MN_MAX_SAMP];
	bool has_argbuf = false;
	for (unsigned i = 0; i < st->air_info.num_resources; i++) {
		if (st->air_info.resources[i].argbuf_set != ~0u) {
			has_argbuf = true;
			break;
		}
	}
	if (has_argbuf) {
		memset(arg_bufs, 0, sizeof(arg_bufs));
		memset(arg_offs, 0, sizeof(arg_offs));
		memset(arg_texs, 0, sizeof(arg_texs));
		memset(arg_samps, 0, sizeof(arg_samps));
		for (unsigned i = 0; i < nbuf && i < 32; i++) {
			arg_bufs[i] = bufs[i];
			arg_offs[i] = offs ? offs[i] : 0;
		}
		for (unsigned i = 0; i < ntex && i < MN_MAX_TEX; i++) arg_texs[i] = texs[i];
		for (unsigned i = 0; i < nsamp && i < MN_MAX_SAMP; i++) arg_samps[i] = samps[i];
		for (unsigned i = 0; i < st->air_info.num_resources; i++) {
			const struct air_resource *r = &st->air_info.resources[i];
			if (r->argbuf_set == ~0u || r->argbuf_set >= nbuf || !bufs[r->argbuf_set])
				continue;
			struct mn_buffer *sb = (struct mn_buffer *)bufs[r->argbuf_set];
			uint64_t so = offs ? offs[r->argbuf_set] : 0;
			if (r->argbuf_whole) {
				if (r->index < 32) {
					arg_bufs[r->index] = bufs[r->argbuf_set];
					arg_offs[r->index] = so;
					if (r->index + 1 > nbuf) nbuf = r->index + 1;
				}
				continue;
			}
			if (so + r->argbuf_offset + 8 > sb->length) continue;
			const uint8_t *base = (const uint8_t *)(sb->client ? sb->client : sb->bo->cpu);
			uint64_t word = 0;
			memcpy(&word, base + so + r->argbuf_offset, 8);
			if (r->kind == AIR_RESOURCE_CONSTANT_BUFFER || r->kind == AIR_RESOURCE_DEVICE_BUFFER) {
				if (r->index < 32) {
					uint64_t off = 0;
					struct mn_buffer *ab = word ? mn_va_find_buf(word, &off) : NULL;
					arg_bufs[r->index] = (hakios_metal_buffer *)ab;
					arg_offs[r->index] = off;
					if (ab) {
						mn_cb_mark_clean(cb, ab);
						mn_cb_hold(cb, ab, NULL);
					}
					if (r->index + 1 > nbuf) nbuf = r->index + 1;
				}
			} else if (r->kind == AIR_RESOURCE_TEXTURE || r->kind == AIR_RESOURCE_IMAGE) {
				if (r->index < MN_MAX_TEX) {
					struct mn_texture *at = mn_id_lookup(word, 1);
					arg_texs[r->index] = (hakios_metal_texture *)at;
					if (at) mn_cb_hold(cb, NULL, at);
					if (r->index + 1 > ntex) ntex = r->index + 1;
				}
			} else if (r->kind == AIR_RESOURCE_SAMPLER) {
				if (r->index < MN_MAX_SAMP) {
					arg_samps[r->index] = (hakios_metal_sampler *)mn_id_lookup(word, 2);
					if (r->index + 1 > nsamp) nsamp = r->index + 1;
				}
			}
		}
		bufs = arg_bufs; offs = arg_offs;
		texs = arg_texs; samps = arg_samps;
	}

	/* 1. Sysval UBO (if needed) */
	uint32_t sv_words[MN_MAX_SYSVALS * 4];
	uint64_t sv_gpu = 0;
	if (st->sysvals.count) {
		mn_fill_sysval_ubo(st, sc, sv_words);
		size_t sv_sz = st->sysvals.count * 16u;
		struct mn_ptr svp = mn_pool_alloc(&cb->pool, sv_sz, 16);
		memcpy(svp.cpu, sv_words, sv_sz);
		sv_gpu = svp.gpu;
	}

	/* 1b. Runtime constants UBO (tg_slot: threadgroup bases + runtime buffer addresses) */
	uint32_t rt_words[24];
	uint64_t rt_gpu = 0;
	unsigned rt_bytes = 0;
	if (st->tg_slot >= 0) {
		memset(rt_words, 0, sizeof(rt_words));
		unsigned nwords = 8;
		if (st->stage == MESA_SHADER_COMPUTE && st->air_info.has_threadgroup_arg) {
			unsigned at = st->air_info.threadgroup_arg_base;
			unsigned args = MAX2(st->air_info.num_threadgroup_args, 1u);
			for (unsigned i = 0; i < args && i < 8; i++) {
				if (i != 0) rt_words[i - 1] = at;
				at += (cb->tg_len[i] + 15u) / 16u * 16u;
			}
		}
		for (unsigned i = 0; i < st->air_info.num_runtime_addresses && i < 8; i++) {
			unsigned at = st->air_info.runtime_address_bindings[i];
			uint64_t a = 0;
			if (at < nbuf && bufs[at]) {
				struct mn_buffer *rb = (struct mn_buffer *)bufs[at];
				mn_cb_mark_clean(cb, rb);
				a = rb->bo->gpu + (offs ? offs[at] : 0);
			}
			rt_words[8 + 2 * i] = (uint32_t)a;
			rt_words[9 + 2 * i] = (uint32_t)(a >> 32);
			nwords = 10 + 2 * i;
		}
		rt_bytes = nwords * 4u;
		struct mn_ptr rtp = mn_pool_alloc(&cb->pool, rt_bytes, 16);
		memcpy(rtp.cpu, rt_words, rt_bytes);
		rt_gpu = rtp.gpu;
	}

	/* 2. UBO table (slots 0..n_ubo-1, plus slot 15 if sysvals present) */
	unsigned ubo_count = st->sysvals.count ? (MN_UBO_SYSVALS + 1) : st->n_ubo;
	uint64_t ubo_tbl_gpu = 0;
	const uint8_t *ubo_cpu[32] = {0};
	size_t ubo_len[32] = {0};
	uint64_t ubo_live[32] = {0}; /* where the GPU has it, for a buffer the GPU writes before this runs */
	if (ubo_count) {
		struct mn_ptr ut = mn_pool_alloc(&cb->pool, ubo_count * pan_size(BUFFER), 64);
		memset(ut.cpu, 0, ubo_count * pan_size(BUFFER));
		for (unsigned i = 0; i < st->n_ubo; i++) {
			if ((int)i == st->tg_slot && rt_gpu) {
				mn_pack_buffer_desc((uint8_t *)ut.cpu + i * pan_size(BUFFER), rt_gpu, rt_bytes);
				if (i < 32) {
					ubo_cpu[i] = (const uint8_t *)rt_words;
					ubo_len[i] = rt_bytes;
				}
				continue;
			}
			unsigned m = st->ubo[i].metal;
			if (m < nbuf && bufs[m]) {
				struct mn_buffer *b = (struct mn_buffer *)bufs[m];
				uint64_t o = offs ? offs[m] : 0;
				uint64_t len = o < b->length ? b->length - o : 0;
				mn_cb_mark_clean(cb, b);
				mn_pack_buffer_desc((uint8_t *)ut.cpu + i * pan_size(BUFFER),
				                    b->bo->gpu + o, (uint32_t)len);
				if (i < 32) {
					ubo_cpu[i] = (const uint8_t *)(b->client ? b->client : b->bo->cpu) + o;
					ubo_len[i] = (size_t)len;
					if (atomic_load(&b->gpu_wrote))
						ubo_live[i] = b->bo->gpu + o;
				}
			}
		}
		if (st->sysvals.count) {
			mn_pack_buffer_desc((uint8_t *)ut.cpu + MN_UBO_SYSVALS * pan_size(BUFFER),
			                    sv_gpu, st->sysvals.count * 16u);
		}
		ubo_tbl_gpu = ut.gpu;
	}

	/* 3. FAU push constants */
	unsigned push_words = st->pan_info.fau.count;
	if (push_words) {
		unsigned fau_64 = DIV_ROUND_UP(push_words, 2);
		struct mn_ptr fp = mn_pool_alloc(&cb->pool, fau_64 * 8u, 16);
		uint32_t *dst = fp.cpu;
		memset(dst, 0, fau_64 * 8u);
		for (unsigned i = 0; i < push_words; i++) {
			if (BITSET_TEST(st->pan_info.fau.is_const, i)) {
				dst[i] = st->pan_info.fau.words[i].constant;
				continue;
			}
			unsigned ubo = st->pan_info.fau.words[i].relocation.ubo;
			unsigned off = st->pan_info.fau.words[i].relocation.offset;
			if (ubo == MN_UBO_SYSVALS && off + 4 <= st->sysvals.count * 16u) {
				memcpy(&dst[i], (const uint8_t *)sv_words + off, 4);
			} else if (ubo < 32 && ubo_cpu[ubo] && off + 4 <= ubo_len[ubo]) {
				if ((int)ubo == st->tg_slot)
					memcpy(&dst[i], ubo_cpu[ubo] + off, 4);         /* (rt_words, here) */
				else
					mn_cb_late(cb, &dst[i], ubo_cpu[ubo] + off);
			}
		}
		mn_push_live_words(cb, st, push_words, fp.gpu, ubo_live, ubo_len);
		*out_fau = fp.gpu | ((uint64_t)fau_64 << 56);
	} else {
		*out_fau = 0;
	}

	/* 4. Textures (copy pre-baked 32-byte MALI_TEXTURE descriptors) */
	unsigned tex_cnt = MAX2(st->n_tex, 0u);
	uint64_t tex_tbl_gpu = 0;
	if (tex_cnt) {
		struct mn_ptr tt = mn_pool_alloc(&cb->pool, tex_cnt * pan_size(TEXTURE), 64);
		memset(tt.cpu, 0, tex_cnt * pan_size(TEXTURE));
		for (unsigned i = 0; i < tex_cnt; i++) {
			if (i < ntex && texs[i]) {
				struct mn_texture *t = (struct mn_texture *)texs[i];
				if (t->magic == MN_TEX_MAGIC && t->bo) {
					mn_cb_mark_sync(cb, t);
					mn_texture_bake_desc(t);
					mn_cb_keep_bo(cb, t->bo);
					memcpy((uint8_t *)tt.cpu + i * pan_size(TEXTURE),
					       &t->desc, pan_size(TEXTURE));
				}
			}
		}
		tex_tbl_gpu = tt.gpu;
	}

	/* 5. Samplers (at least 1 for txf; honors baked inline constexpr samplers!) */
	unsigned samp_cnt = MAX2(st->n_samp, 1u);
	uint64_t samp_tbl_gpu = 0;
	if (samp_cnt == 1 && !st->inline_samp_mask && (!nsamp || !samps || !samps[0])) {
		samp_tbl_gpu = dev->dummy_sampler_gpu;
	} else {
		struct mn_ptr stbl = mn_pool_alloc(&cb->pool, samp_cnt * pan_size(SAMPLER), 64);
		for (unsigned i = 0; i < samp_cnt; i++) {
			if (i < 32 && (st->inline_samp_mask & (1u << i))) {
				memcpy((uint8_t *)stbl.cpu + i * pan_size(SAMPLER),
				       &st->inline_samp_desc[i], pan_size(SAMPLER));
			} else if (i < nsamp && samps && samps[i]) {
				struct mn_sampler *s = (struct mn_sampler *)samps[i];
				memcpy((uint8_t *)stbl.cpu + i * pan_size(SAMPLER),
				       &s->desc, pan_size(SAMPLER));
			} else {
				memcpy((uint8_t *)stbl.cpu + i * pan_size(SAMPLER),
				       (const uint8_t *)dev->null_desc_bo->cpu + 64, pan_size(SAMPLER));
			}
		}
		samp_tbl_gpu = stbl.gpu;
	}

	/* 6. Images & SSBOs */
	uint64_t img_tbl_gpu = 0;
	if (st->n_img) {
		struct mn_ptr it = mn_pool_alloc(&cb->pool, st->n_img * pan_size(TEXTURE), 64);
		memset(it.cpu, 0, st->n_img * pan_size(TEXTURE));
		for (unsigned i = 0; i < st->n_img; i++) {
			const unsigned level_of = st->img[i].level_of_plus1, level = st->img[i].level;
			unsigned m = level_of ? level_of - 1 : st->img[i].metal;
			if (m < ntex && texs[m]) {
				struct mn_texture *t = (struct mn_texture *)texs[m];
				if (level_of && level >= MAX2(t->levels, 1))
					continue;       /* no such level: the empty descriptor drops the store */
				if (t->magic == MN_TEX_MAGIC && t->bo) {
					mn_texture_bake_desc(t);
					mn_cb_keep_bo(cb, t->bo);
					mn_cb_mark_busy_surface(cb, t);
					if (t->origin == 4)
						mn_cb_mark_shadow_wb(cb, t);
					if (level_of && level > 0) {
						struct pan_image_view v = t->iview;
						struct mali_texture_packed one;
						v.first_level = v.last_level = t->base_level + level;
						if (v.dim == MALI_TEXTURE_DIMENSION_3D)
							v.last_layer_or_z_slice = MAX2(t->depth >> level, 1u) - 1;
						unsigned sz = GENX(pan_texture_estimate_payload_size)(&v);
						struct mn_ptr pay = sz ? mn_pool_alloc(&cb->pool, sz, 64) : (struct mn_ptr){ NULL, 0 };
						struct pan_ptr p = { .cpu = pay.cpu, .gpu = pay.gpu };
						GENX(pan_sampled_texture_emit)(&v, &one, &p);
						memcpy((uint8_t *)it.cpu + i * pan_size(TEXTURE), &one, pan_size(TEXTURE));
						continue;
					}
					memcpy((uint8_t *)it.cpu + i * pan_size(TEXTURE),
					       &t->desc, pan_size(TEXTURE));
				}
			}
		}
		img_tbl_gpu = it.gpu;
	}

	uint64_t ssbo_tbl_gpu = 0;
	if (st->n_ssbo) {
		struct mn_ptr st_p = mn_pool_alloc(&cb->pool, st->n_ssbo * pan_size(BUFFER), 64);
		memset(st_p.cpu, 0, st->n_ssbo * pan_size(BUFFER));
		for (unsigned i = 0; i < st->n_ssbo; i++) {
			unsigned m = st->ssbo[i].metal;
			if (m < nbuf && bufs[m]) {
				struct mn_buffer *b = (struct mn_buffer *)bufs[m];
				uint64_t o = offs ? offs[m] : 0;
				uint64_t len = o < b->length ? b->length - o : 0;
				mn_cb_mark_clean(cb, b);
				if (st->ssbo[i].write)
					atomic_store(&b->gpu_wrote, 1);
				mn_pack_buffer_desc((uint8_t *)st_p.cpu + i * pan_size(BUFFER),
				                    b->bo->gpu + o, (uint32_t)len);
			}
		}
		ssbo_tbl_gpu = st_p.gpu;
	}

	/* 7. Vertex attributes & attribute buffers (VS) OR baked varying attributes (FS) */
	uint64_t vattr_gpu = 0, vbuf_gpu = 0;
	unsigned vattr_cnt = 0, vbuf_cnt = 0;
	if (st->stage == MESA_SHADER_FRAGMENT && prog && prog->fs_vary_count) {
		vattr_gpu = prog->fs_vary_desc_gpu;
		vattr_cnt = prog->fs_vary_count;
	} else if (st->stage == MESA_SHADER_VERTEX && prog) {
		mn_program_bake_vattrs(prog);
		vattr_gpu = prog->vattr_desc_gpu;
		vattr_cnt = prog->vattr_count;
		if (vattr_cnt && nbuf) {
			vbuf_cnt = nbuf;
			struct mn_ptr vb = mn_pool_alloc(&cb->pool, vbuf_cnt * pan_size(BUFFER), 64);
			memset(vb.cpu, 0, vbuf_cnt * pan_size(BUFFER));
			for (unsigned i = 0; i < vbuf_cnt; i++) {
				if (bufs[i]) {
					struct mn_buffer *b = (struct mn_buffer *)bufs[i];
					uint64_t o = offs ? offs[i] : 0;
					uint64_t len = o < b->length ? b->length - o : 0;
					mn_cb_mark_clean(cb, b);
					mn_pack_buffer_desc((uint8_t *)vb.cpu + i * pan_size(BUFFER),
					                    b->bo->gpu + o, (uint32_t)len);
				}
			}
			vbuf_gpu = vb.gpu;
		}
	}

	/* 8. Pack top-level MALI_RESOURCE table (8 entries, 64-byte aligned) */
	unsigned nr_tables = ALIGN_POT(MN_NUM_TABLES, MALI_RESOURCE_TABLE_SIZE_ALIGNMENT);
	struct mn_ptr rtbl = mn_pool_alloc(&cb->pool, nr_tables * pan_size(RESOURCE), 64);
	memset(rtbl.cpu, 0, nr_tables * pan_size(RESOURCE));
	struct pan_ptr T = { .cpu = rtbl.cpu, .gpu = rtbl.gpu };

	if (ubo_count)
		pan_make_resource_table(T, MN_TABLE_UBO, ubo_tbl_gpu, ubo_count);
	if (vattr_cnt)
		pan_make_resource_table(T, MN_TABLE_ATTRIBUTE, vattr_gpu, vattr_cnt);
	if (vbuf_cnt)
		pan_make_resource_table(T, MN_TABLE_ATTRIBUTE_BUFFER, vbuf_gpu, vbuf_cnt);
	pan_make_resource_table(T, MN_TABLE_SAMPLER, samp_tbl_gpu, samp_cnt);
	if (tex_cnt)
		pan_make_resource_table(T, MN_TABLE_TEXTURE, tex_tbl_gpu, tex_cnt);
	if (st->n_img)
		pan_make_resource_table(T, MN_TABLE_IMAGE, img_tbl_gpu, st->n_img);
	if (st->n_ssbo)
		pan_make_resource_table(T, MN_TABLE_SSBO, ssbo_tbl_gpu, st->n_ssbo);

	*out_srt = rtbl.gpu | nr_tables;
}

/* ---------- Render Pass batching ---------- */
static bool
mn_pass_same_targets(const struct hakios_metal_render_pass *a, const struct hakios_metal_render_pass *b)
{
	if (a->color0 != b->color0 || a->color0_level != b->color0_level || a->color0_slice != b->color0_slice)
		return false;
	if (a->depth != b->depth || a->stencil != b->stencil || a->depth_level != b->depth_level || a->depth_slice != b->depth_slice)
		return false;
	for (unsigned i = 0; i < MN_MAX_RTS; i++) {
		/* (a resolve only the later encoder asks for is over everything drawn: it joins, mn_pass_begin takes it over) */
		if (a->resolve[i] && (a->resolve[i] != b->resolve[i] || a->resolve_level[i] != b->resolve_level[i] || a->resolve_slice[i] != b->resolve_slice[i]))
			return false;
	}
	for (unsigned i = 0; i < 7; i++) {
		if (a->more[i].texture != b->more[i].texture ||
		    a->more[i].level != b->more[i].level ||
		    a->more[i].slice != b->more[i].slice)
			return false;
	}
	return true;
}

/*
 * V, one level and one slice, as the 2D texture the pass's own shaders read; T's descriptor when it is that already (NULL: it is
 * not). Until 2026-12-22 level 0 of slice 0 was what a pass loaded, whichever it drew into.
 */
static void
mn_cb_flat_desc(struct mn_cb *cb, const struct mn_texture *t, const struct pan_image_view *v, void *out)
{
	static const unsigned char plain[4] = { PIPE_SWIZZLE_X, PIPE_SWIZZLE_Y, PIPE_SWIZZLE_Z, PIPE_SWIZZLE_W };

	if (t && (t->type == 2 || t->type == 4) && v->first_level == t->base_level && v->first_layer_or_z_slice == t->base_slice &&
	    v->format == t->pipe_fmt && memcmp(t->swizzle, plain, 4) == 0) {
		memcpy(out, &t->desc, pan_size(TEXTURE));
		return;
	}
	struct pan_image_view flat = *v;
	struct mali_texture_packed one;
	flat.dim = MALI_TEXTURE_DIMENSION_2D;
	flat.last_level = flat.first_level;
	flat.last_layer_or_z_slice = flat.first_layer_or_z_slice;
	memcpy(flat.swizzle, plain, 4);
	const unsigned sz = GENX(pan_texture_estimate_payload_size)(&flat);
	struct mn_ptr pay = sz ? mn_pool_alloc(&cb->pool, sz, 64) : (struct mn_ptr){ NULL, 0 };
	struct pan_ptr pp = { .cpu = pay.cpu, .gpu = pay.gpu };
	GENX(pan_sampled_texture_emit)(&flat, &one, &pp);
	memcpy(out, &one, pan_size(TEXTURE));
}

static void
mn_emit_preload_dcd_of(struct mn_cb *cb, struct pan_fb_info *fb, struct mali_draw_packed *draw, unsigned idx)
{
	struct mn_device *dev = cb->dev;
	uint8_t mask = 0, uints = 0, sints = 0;
	struct mn_texture *rts[MN_MAX_RTS] = { NULL };
	unsigned rt_cnt = MAX2(fb->rt_count, 1u);
	unsigned max_tex = 0;
	for (unsigned i = 0; i < MN_MAX_RTS && i < rt_cnt; i++) {
		if (idx != 0 || !fb->rts[i].preload || !fb->rts[i].view)
			continue;
		struct mn_texture *t = (i == 0) ? (struct mn_texture *)cb->pass.rp.color0
		                                : (struct mn_texture *)cb->pass.rp.more[i - 1].texture;
		if (!t || t->magic != MN_TEX_MAGIC || !t->bo)
			continue;
		mn_texture_bake_desc(t);
		rts[i] = t;
		mask |= (uint8_t)(1u << i);
		uints |= util_format_is_pure_uint(t->pipe_fmt) ? (uint8_t)(1u << i) : 0;
		sints |= util_format_is_pure_sint(t->pipe_fmt) ? (uint8_t)(1u << i) : 0;
		max_tex = i + 1;
	}
	struct mn_texture *zt = (idx == 1 && fb->zs.preload.z && fb->zs.view.zs) ? (struct mn_texture *)cb->pass.rp.depth : NULL;
	struct mn_texture *st = (idx == 1 && fb->zs.preload.s && fb->zs.view.s) ? (struct mn_texture *)cb->pass.rp.stencil : NULL;
	bool load_z = (zt && zt->magic == MN_TEX_MAGIC && zt->bo);
	bool load_s = (st && st->magic == MN_TEX_MAGIC && st->bo);
	if (load_z) { mn_texture_bake_desc(zt); max_tex = MAX2(max_tex, 9u); }
	if (load_s) { mn_texture_bake_desc(st); max_tex = MAX2(max_tex, 10u); }
	if (!mask && !load_z && !load_s)
		return;

	struct mn_internal_shader *sh = mn_get_preload_fs(dev, mask, uints, sints, load_z, load_s, fb->nr_samples > 1);
	if (!sh || !sh->valid)
		return;

	unsigned tex_cnt = MAX2(max_tex, 1u);
	struct mn_ptr tt = mn_pool_alloc(&cb->pool, tex_cnt * pan_size(TEXTURE), 64);
	memset(tt.cpu, 0, tex_cnt * pan_size(TEXTURE));
	for (unsigned i = 0; i < MN_MAX_RTS && i < tex_cnt; i++) {
		if (rts[i])
			mn_cb_flat_desc(cb, rts[i], &cb->pass.rt_views[i], (uint8_t *)tt.cpu + i * pan_size(TEXTURE));
	}
	if (load_z && tex_cnt > 8)
		mn_cb_flat_desc(cb, zt, &cb->pass.z_view, (uint8_t *)tt.cpu + 8 * pan_size(TEXTURE));
	if (load_s && tex_cnt > 9)
		mn_cb_flat_desc(cb, NULL, &cb->pass.s_view, (uint8_t *)tt.cpu + 9 * pan_size(TEXTURE));

	unsigned nr_tables = ALIGN_POT(MN_NUM_TABLES, MALI_RESOURCE_TABLE_SIZE_ALIGNMENT);
	struct mn_ptr rtbl = mn_pool_alloc(&cb->pool, nr_tables * pan_size(RESOURCE), 64);
	memset(rtbl.cpu, 0, nr_tables * pan_size(RESOURCE));
	struct pan_ptr T = { .cpu = rtbl.cpu, .gpu = rtbl.gpu };
	pan_make_resource_table(T, MN_TABLE_TEXTURE, tt.gpu, tex_cnt);
	pan_make_resource_table(T, MN_TABLE_SAMPLER, dev->dummy_sampler_gpu, 1);

	struct mn_ptr bptr = mn_pool_alloc(&cb->pool, rt_cnt * pan_size(BLEND), 64);
	struct mali_blend_packed *bout = bptr.cpu;
	for (unsigned i = 0; i < rt_cnt; i++) {
		if (rts[i]) {
			struct mn_texture *t = rts[i];
			pan_pack(&bout[i], BLEND, cfg) {
				cfg.enable = true;
				cfg.srgb = util_format_is_srgb(t->pipe_fmt);
				cfg.load_destination = false;
				cfg.round_to_fb_precision = !util_format_is_pure_integer(t->pipe_fmt);
				cfg.internal.mode = MALI_BLEND_MODE_OPAQUE;
				cfg.internal.fixed_function.num_comps = 4;
				cfg.internal.fixed_function.conversion.memory_format =
					GENX(pan_dithered_format_from_pipe_format)(t->pipe_fmt, false);
				cfg.internal.fixed_function.conversion.raw = util_format_is_pure_integer(t->pipe_fmt);
				cfg.internal.fixed_function.rt = i;
				cfg.equation.color_mask = 0xf;
				cfg.equation.rgb.a = MALI_BLEND_OPERAND_A_SRC;
				cfg.equation.rgb.b = MALI_BLEND_OPERAND_B_SRC;
				cfg.equation.rgb.c = MALI_BLEND_OPERAND_C_ZERO;
				cfg.equation.alpha.a = MALI_BLEND_OPERAND_A_SRC;
				cfg.equation.alpha.b = MALI_BLEND_OPERAND_B_SRC;
				cfg.equation.alpha.c = MALI_BLEND_OPERAND_C_ZERO;
			}
		} else {
			pan_pack(&bout[i], BLEND, cfg) {
				cfg.enable = false;
				cfg.internal.mode = MALI_BLEND_MODE_OFF;
			}
		}
	}

	struct mn_ptr zptr = mn_pool_alloc(&cb->pool, pan_size(DEPTH_STENCIL), 64);
	pan_cast_and_pack(zptr.cpu, DEPTH_STENCIL, cfg) {
		cfg.depth_function = MALI_FUNC_ALWAYS;
		cfg.depth_write_enable = load_z;
		cfg.stencil_test_enable = load_s;
		cfg.stencil_from_shader = load_s;
		cfg.depth_source = load_z ? MALI_DEPTH_SOURCE_SHADER : MALI_DEPTH_SOURCE_FIXED_FUNCTION;
		cfg.depth_clamp_mode = MALI_DEPTH_CLAMP_MODE_0_1;
		cfg.front_compare_function = MALI_FUNC_ALWAYS;
		cfg.back_compare_function = MALI_FUNC_ALWAYS;
		if (load_s) {
			cfg.front_stencil_fail = cfg.back_stencil_fail = MALI_STENCIL_OP_REPLACE;
			cfg.front_depth_fail = cfg.back_depth_fail = MALI_STENCIL_OP_REPLACE;
			cfg.front_depth_pass = MALI_STENCIL_OP_REPLACE;
			cfg.back_depth_pass = MALI_STENCIL_OP_REPLACE;
			cfg.front_write_mask = 0xff;
			cfg.back_write_mask = 0xff;
			cfg.front_value_mask = 0xff;
			cfg.back_value_mask = 0xff;
		}
	}

	struct mn_ptr tls_p = mn_pool_alloc(&cb->pool, pan_size(LOCAL_STORAGE), 64);
	struct pan_tls_info tls_info = {0};
	GENX(pan_emit_tls)(&tls_info, tls_p.cpu);

	pan_pack(draw, DRAW, cfg) {
		cfg.flags_0.pixel_kill_operation = (load_z || load_s) ? MALI_PIXEL_KILL_FORCE_LATE : MALI_PIXEL_KILL_FORCE_EARLY;
		cfg.flags_0.zs_update_operation = (load_z || load_s) ? MALI_PIXEL_KILL_FORCE_LATE : MALI_PIXEL_KILL_FORCE_EARLY;
		cfg.flags_0.allow_forward_pixel_to_kill = !(load_z || load_s);
		cfg.flags_0.allow_forward_pixel_to_be_killed = true;
		cfg.flags_0.clean_fragment_write = true;
		cfg.flags_0.multisample_enable = fb->nr_samples > 1;
		cfg.flags_0.evaluate_per_sample = fb->nr_samples > 1;
		cfg.flags_1.sample_mask = 0xffff;
		cfg.flags_1.render_target_mask = mask;
		cfg.minimum_z = 0.0f;
		cfg.maximum_z = 1.0f;
		cfg.blend = bptr.gpu;
		cfg.blend_count = mask ? rt_cnt : 0;
		cfg.depth_stencil = zptr.gpu;
		cfg.shader.resources = rtbl.gpu | nr_tables;
		cfg.shader.shader = sh->spd_gpu;
		cfg.shader.thread_storage = tls_p.gpu;
	}

	fb->bifrost.pre_post.modes[idx] = MALI_PRE_POST_FRAME_SHADER_MODE_INTERSECT;
}

/* what a pass loads, drawn before it: colors by the first frame shader, depth and stencil by the second */
static void
mn_emit_preload_dcd(struct mn_cb *cb, struct pan_fb_info *fb)
{
	bool any = fb->zs.preload.z || fb->zs.preload.s;
	for (unsigned i = 0; i < MN_MAX_RTS; i++)
		any |= fb->rts[i].preload;
	if (!any)
		return;
	struct mn_ptr dcd = mn_pool_alloc(&cb->pool, 3 * pan_size(DRAW), 64);
	memset(dcd.cpu, 0, 3 * pan_size(DRAW));
	fb->bifrost.pre_post.dcds.cpu = dcd.cpu;
	fb->bifrost.pre_post.dcds.gpu = dcd.gpu;
	mn_emit_preload_dcd_of(cb, fb, (struct mali_draw_packed *)dcd.cpu, 0);
	mn_emit_preload_dcd_of(cb, fb, (struct mali_draw_packed *)((uint8_t *)dcd.cpu + pan_size(DRAW)), 1);
}

/* 32-bit floats: the tile's write cannot average their samples; asked to, it never ends (CS fault 0x69, the GPU must be reset) */
static bool
mn_format_is_float32(enum pipe_format f)
{
	return util_format_is_float(f) && util_format_get_component_bits(f, UTIL_FORMAT_COLORSPACE_RGB, 0) == 32;
}

/*
 * What the pass's end writes to memory, once its encoder has ended (2026-12-22; before, every attachment was stored whatever
 * its store action, and a multisample one resolved by a second pass over the stored samples: Maps' 4x colour and depth are
 * some 60 MB a frame). Not stored: dropped with the tile. Resolved and not kept: the tile's samples averaged as it is
 * written, straight into the resolve texture. Returns the attachments resolved that way.
 */
static unsigned
mn_pass_stores(struct mn_cb *cb, struct mn_cb_pass_state *ps)
{
	struct pan_fb_info *fb = &ps->fb;
	unsigned resolved = 0;

	if (!ps->ended)
		return 0;
	if (fb->zs.view.zs && ps->rp.depth_store_action == 0)
		fb->zs.discard.z = true;
	if (fb->zs.view.s && ps->rp.stencil_store_action == 0)
		fb->zs.discard.s = true;
	for (unsigned i = 0; i < MN_MAX_RTS && i < fb->rt_count; i++) {
		if (!fb->rts[i].view || (i == 0 ? ps->rp.store_action : ps->rp.more[i - 1].store_action) != 0)
			continue;
		struct mn_texture *st = (struct mn_texture *)(i == 0 ? ps->rp.color0 : ps->rp.more[i - 1].texture);
		struct mn_texture *dt = (struct mn_texture *)ps->rp.resolve[i];
		if (!dt) {
			ps->unstored |= 1u << i;
			continue;
		}
		const unsigned level = ps->rp.resolve_level[i];
		if (dt->magic != MN_TEX_MAGIC || !dt->bo || dt->samples != 1 || st->samples < 2 || dt->pipe_fmt != st->pipe_fmt ||
		    util_format_is_pure_integer(dt->pipe_fmt) || mn_format_is_float32(dt->pipe_fmt) || MAX2(dt->width >> level, 1u) != ps->width ||
		    MAX2(dt->height >> level, 1u) != ps->height)
			continue;       /* the copy after the pass, from the stored samples */
		mn_cb_keep_bo(cb, dt->bo);
		if (dt->origin == 4)
			mn_cb_mark_shadow_wb(cb, dt);
		if (dt->origin == 2 && dt->parent_buf) {
			mn_cb_mark_clean(cb, dt->parent_buf);
			atomic_store(&dt->parent_buf->gpu_wrote, 1);
		}
		mn_cb_mark_busy_surface(cb, dt);
		ps->rt_views[i] = dt->iview;
		ps->rt_views[i].nr_samples = st->samples;
		ps->rt_views[i].first_level = ps->rt_views[i].last_level = dt->base_level + level;
		ps->rt_views[i].first_layer_or_z_slice = ps->rt_views[i].last_layer_or_z_slice = dt->base_slice + ps->rp.resolve_slice[i];
		if (!fb->rts[i].clear) {
			/* tiles nothing was drawn in are written too: they hold what the pass loaded, or nothing in particular */
			memset(fb->rts[i].clear_value, 0, sizeof(fb->rts[i].clear_value));
			fb->rts[i].clear = true;
		}
		resolved |= 1u << i;
	}
	return resolved;
}

void
hakios_metal_cb_end_pass(hakios_metal_cb *hcb)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;

	if (cb && cb->pass.active)
		cb->pass.ended = true;
}

/* the GPU's clock into the running pass's stamp K (cs_now(): what is waited for before is over) */
static void
mn_pass_stamp(struct mn_cb *cb, unsigned k)
{
	struct cs_builder *b = &cb->cs;

	if (!cb->pass.time_gpu)
		return;
	cs_move64_to(b, cs_reg64(b, 90), cb->pass.time_gpu + 8 * k);
	cs_store_state(b, cs_reg64(b, 90), 0, MALI_CS_STATE_TIMESTAMP, cs_defer(0, MN_SB_LS));
	cs_wait_slot(b, MN_SB_LS);
}

/*
 * The tiles a pass is run over: all, or -- nothing cleared, nothing resolved -- those its draws' scissors reach, the others staying
 * in memory as they are. CoreAnimation opens the screen's own target again after each effect that reads it back (32 times a frame
 * in the wallpaper editor, 2026-12-22), for a button's worth of pixels: every tile of it was walked each time.
 */
static void
mn_pass_bounds(struct mn_cb_pass_state *ps)
{
	struct pan_fb_info *fb = &ps->fb;
	const uint32_t whole = 64;      /* (whole tiles, whatever their size) */

	if (!ps->draw_count || ps->reach[2] <= ps->reach[0] || ps->reach[3] <= ps->reach[1])
		return;
	if (fb->zs.clear.z || fb->zs.clear.s)
		return;
	for (unsigned i = 0; i < MN_MAX_RTS; i++) {
		if (fb->rts[i].clear || ps->rp.resolve[i])
			return;
	}
	fb->frame_bounding_box.minx = ps->reach[0] & ~(whole - 1);
	fb->frame_bounding_box.miny = ps->reach[1] & ~(whole - 1);
	fb->frame_bounding_box.maxx = MIN2(ALIGN_POT(ps->reach[2], whole), ps->width) - 1;
	fb->frame_bounding_box.maxy = MIN2(ALIGN_POT(ps->reach[3], whole), ps->height) - 1;
}

static void
mn_pass_end(struct mn_cb *cb)
{
	struct mn_cb_pass_state *ps = &cb->pass;
	if (!ps->active)
		return;

	struct cs_builder *b = &cb->cs;
	struct mn_device *dev = cb->dev;
	struct mn_queue *q = cb->queue;

	if (ps->draw_count > 0) {
		cs_finish_tiling(b);
		cs_wait_slot(b, MN_SB_RENDER);
		cs_vt_end(b, cs_now());
	} else {
		mn_pass_stamp(cb, 0);
	}
	mn_pass_stamp(cb, 1);
	if (ps->time_gpu)
		cb->times->draws = ps->draw_count;

	/* Emit Tiler Context descriptor */
	struct mn_ptr tiler_p = { NULL, 0 };
	if (ps->draw_count > 0) {
		/* Filled at ps->tiler_gpu already allocated in pass_begin */
	}
	(void)tiler_p;

	/* Preload DCD if LoadActionLoad */
	mn_emit_preload_dcd(cb, &ps->fb);
	const unsigned resolved = mn_pass_stores(cb, ps);
	mn_pass_bounds(ps);
	if (ps->time_gpu) {
		char *at = cb->times->how, *end = at + sizeof(cb->times->how);

		for (unsigned i = 0; i < MN_MAX_RTS && i < ps->fb.rt_count && end - at > 8; i++) {
			if (ps->fb.rts[i].view)
				at += snprintf(at, (size_t)(end - at), "%u%s%s%s%s ", i, ps->fb.rts[i].preload ? "L" : "", ps->fb.rts[i].clear ? "C" : "",
				    ps->unstored & (1u << i) ? "" : "S", resolved & (1u << i) ? "r" : ps->rp.resolve[i] ? "R" : "");
		}
		snprintf(at, (size_t)(end - at), "z%s%s%s t%u", !ps->fb.zs.view.zs ? "-" : ps->fb.zs.preload.z ? "L" : "", ps->fb.zs.clear.z ? "C" : "",
		    ps->fb.zs.view.zs && !ps->fb.zs.discard.z ? "S" : "", ps->fb.tile_size);
	}
	if (ps->time_gpu)
		cb->times->area = (uint32_t)(ps->fb.frame_bounding_box.maxx - ps->fb.frame_bounding_box.minx + 1) *
		    (uint32_t)(ps->fb.frame_bounding_box.maxy - ps->fb.frame_bounding_box.miny + 1);

	/* Emit Framebuffer + optional ZS_CRC + Render Targets */
	bool has_zs = (ps->fb.zs.view.zs || ps->fb.zs.view.s);
	unsigned rt_cnt = MAX2(ps->fb.rt_count, 1u);
	size_t fbd_sz = pan_size(FRAMEBUFFER) +
	                (has_zs ? pan_size(ZS_CRC_EXTENSION) : 0) +
	                rt_cnt * pan_size(RENDER_TARGET);
	struct mn_ptr fbd_p = mn_pool_alloc(&cb->pool, fbd_sz, 64);
	memset(fbd_p.cpu, 0, fbd_sz);

	uint8_t *cur = fbd_p.cpu;
	struct pan_fbd_descs descs = {0};
	descs.fbd = (struct mali_framebuffer_packed *)cur;
	cur += pan_size(FRAMEBUFFER);
	if (has_zs) {
		descs.zs_crc = (struct mali_zs_crc_extension_packed *)cur;
		cur += pan_size(ZS_CRC_EXTENSION);
	}
	descs.rts = (struct mali_render_target_packed *)cur;

	struct pan_tls_info tls_info = {0};
	struct pan_tiler_context tctx = { .valhall.desc = ps->draw_count ? ps->tiler_gpu : 0 };
	unsigned fbd_tags = GENX(pan_emit_fbd)(&ps->fb, 0, &tls_info, &tctx, &descs);
	/* (not Mesa's DISCARD: it makes the attachment RGBA8 in the tile, and CoreAnimation reads its RGBA16Float and R32Float
	 * memoryless ones back there. The target as it is, its two write enables off) */
	for (unsigned i = 0; i < rt_cnt; i++) {
		if (ps->unstored & (1u << i))
			descs.rts[i].opaque[1] &= ~(1u << 0 | 1u << 31);
	}

	/* Fragment pass */
	cs_set_state_imm32(b, MALI_CS_SET_STATE_TYPE_SB_SEL_ENDPOINT, MN_SB_RENDER);
	cs_move64_to(b, cs_sr_reg64(b, FRAGMENT, FBD_POINTER), fbd_p.gpu | fbd_tags);
	cs_move32_to(b, cs_sr_reg32(b, FRAGMENT, BBOX_MIN),
	             ((uint32_t)ps->fb.frame_bounding_box.miny << 16) | (uint32_t)ps->fb.frame_bounding_box.minx);
	cs_move32_to(b, cs_sr_reg32(b, FRAGMENT, BBOX_MAX),
	             ((uint32_t)ps->fb.frame_bounding_box.maxy << 16) | (uint32_t)ps->fb.frame_bounding_box.maxx);
	cs_move64_to(b, cs_sr_reg64(b, FRAGMENT, TEM_POINTER), 0);
	cs_move32_to(b, cs_sr_reg32(b, FRAGMENT, TEM_ROW_STRIDE), 0);

	cs_run_fragment(b, false, MALI_TILE_RENDER_ORDER_Z_ORDER);
	cs_wait_slot(b, MN_SB_RENDER);
	mn_pass_stamp(cb, 2);

	/* Flush/invalidate texture & L2 caches so subsequent passes in this CB see the stored RT */
	mn_cs_see_writes(b);
	mn_pass_stamp(cb, 3);

	if (ps->draw_count > 0 && ps->tiler_gpu) {
		cs_move64_to(b, cs_reg64(b, 90), ps->tiler_gpu);
		cs_load_to(b, cs_reg_tuple(b, 86, 4), cs_reg64(b, 90), BITFIELD_MASK(4), 40);
		cs_wait_slot(b, MN_SB_LS);
		cs_finish_fragment(b, true, cs_reg64(b, 86), cs_reg64(b, 88), cs_now());
	}

	(void)dev;
	(void)q;
	struct hakios_metal_render_pass done_rp = ps->rp;
	ps->active = false;

	/* MSAA resolve attachments (e.g. SpringBoard 4x MSAA icons -> 1x IOSurface) */
	for (unsigned i = 0; i < MN_MAX_RTS; i++) {
		hakios_metal_texture *res = done_rp.resolve[i];
		if (!res || (resolved & (1u << i))) continue;
		hakios_metal_texture *src_t = (i == 0) ? done_rp.color0 : done_rp.more[i - 1].texture;
		if (!src_t) continue;
		struct mn_texture *st = (struct mn_texture *)src_t;
		struct mn_texture *dt = (struct mn_texture *)res;
		unsigned sl = (i == 0) ? done_rp.color0_level : done_rp.more[i - 1].level;
		unsigned dl = done_rp.resolve_level[i];
		unsigned sw = MAX2(st->width >> sl, 1u);
		unsigned sh = MAX2(st->height >> sl, 1u);
		unsigned dw = MAX2(dt->width >> dl, 1u);
		unsigned dh = MAX2(dt->height >> dl, 1u);
		hakios_metal_cb_blit_slice((hakios_metal_cb *)cb, src_t, sl, 0, 0, 0, sw, sh,
		                           res, dl, done_rp.resolve_slice[i], 0, 0, dw, dh, 0);
	}
}

static bool
mn_pass_begin(struct mn_cb *cb, const struct hakios_metal_render_pass *rp, bool is_draw)
{
	struct mn_cb_pass_state *ps = &cb->pass;
	if (ps->active) {
		/* Batch consecutive draws into the same render pass (unless any RT requests Clear) */
		bool any_clear = (rp->load_action == 2) || (rp->depth_load_action == 2) || (rp->stencil_load_action == 2);
		for (unsigned i = 0; !any_clear && i < 7; i++) {
			if (rp->more[i].texture && rp->more[i].load_action == 2)
				any_clear = true;
		}
		if (is_draw && !any_clear && mn_pass_same_targets(&ps->rp, rp)) {
			/* (another encoder on the same targets joins: the pass stores what the last one asks for) */
			ps->ended = false;
			ps->rp.store_action = rp->store_action;
			memcpy(ps->rp.resolve, rp->resolve, sizeof(ps->rp.resolve));
			memcpy(ps->rp.resolve_level, rp->resolve_level, sizeof(ps->rp.resolve_level));
			memcpy(ps->rp.resolve_slice, rp->resolve_slice, sizeof(ps->rp.resolve_slice));
			ps->rp.depth_store_action = rp->depth_store_action;
			ps->rp.stencil_store_action = rp->stencil_store_action;
			for (unsigned i = 0; i < 7; i++)
				ps->rp.more[i].store_action = rp->more[i].store_action;
			return true;
		}
		mn_pass_end(cb);
	}

	struct mn_texture *c0 = (struct mn_texture *)rp->color0;
	struct mn_texture *dtex = (struct mn_texture *)rp->depth;
	struct mn_texture *stex = (struct mn_texture *)rp->stencil;
	struct mn_texture *ref = c0 ? c0 : (dtex ? dtex : stex);
	if (!ref || ref->magic != MN_TEX_MAGIC || !ref->bo) {
		mn_fail("render pass: invalid target attachment");
		return false;
	}

	mn_cb_ensure_cs(cb);
	memset(ps, 0, sizeof(*ps));
	ps->active = true;
	ps->rp = *rp;
	unsigned ref_lvl = c0 ? rp->color0_level : rp->depth_level;
	ps->width = MAX2(ref->width >> ref_lvl, 1u);
	ps->height = MAX2(ref->height >> ref_lvl, 1u);

	struct mn_device *dev = cb->dev;
	struct mn_queue *q = cb->queue;

	struct pan_fb_info *fb = &ps->fb;
	fb->width = ps->width;
	fb->height = ps->height;
	fb->draw_extent = (struct pan_bbox){ 0, 0, ps->width - 1, ps->height - 1 };
	fb->frame_bounding_box = (struct pan_bbox){ 0, 0, ps->width - 1, ps->height - 1 };
	fb->nr_samples = ref->samples;
	fb->tile_buf_budget = dev->tib_size;
	fb->z_tile_buf_budget = 16384;
	fb->sample_positions = dev->sample_pos_gpu +
		pan_sample_positions_offset(pan_sample_pattern(fb->nr_samples));

	unsigned rt_cnt = 0;
	for (unsigned i = 0; i < MN_MAX_RTS; i++) {
		struct mn_texture *t = (i == 0) ? c0 : (struct mn_texture *)rp->more[i - 1].texture;
		if (!t || t->magic != MN_TEX_MAGIC || !t->bo)
			continue;
		rt_cnt = i + 1;
		mn_cb_keep_bo(cb, t->bo);
		if (t->origin == 4)
			mn_cb_mark_shadow_wb(cb, t);
		if (t->origin == 2 && t->parent_buf)
			mn_cb_mark_clean(cb, t->parent_buf);
		if (t->origin == 2 && t->parent_buf)
			atomic_store(&t->parent_buf->gpu_wrote, 1);
		mn_cb_mark_busy_surface(cb, t);
		if (rp->resolve[i])
			mn_cb_mark_busy_surface(cb, (const struct mn_texture *)rp->resolve[i]);
		unsigned la = (i == 0) ? rp->load_action : rp->more[i - 1].load_action;
		if (la == 1)
			mn_cb_mark_sync(cb, t);
		unsigned sa = (i == 0) ? rp->store_action : rp->more[i - 1].store_action;
		unsigned lvl = (i == 0) ? rp->color0_level : rp->more[i - 1].level;
		unsigned slc = (i == 0) ? rp->color0_slice : rp->more[i - 1].slice;
		const double *cc = (i == 0) ? rp->clear_color : rp->more[i - 1].clear_color;

		ps->rt_views[i] = t->iview;
		ps->rt_views[i].first_level = ps->rt_views[i].last_level = t->base_level + lvl;
		ps->rt_views[i].first_layer_or_z_slice = ps->rt_views[i].last_layer_or_z_slice = t->base_slice + slc;
		fb->rts[i].view = &ps->rt_views[i];
		fb->rts[i].clear = (la == 2);
		fb->rts[i].preload = (la == 1);
		fb->rts[i].discard = false;
		(void)sa;
		if (la == 2) {
			union pipe_color_union col;
			if (util_format_is_pure_uint(t->pipe_fmt)) {
				for (int k = 0; k < 4; k++) col.ui[k] = (uint32_t)cc[k];
			} else if (util_format_is_pure_sint(t->pipe_fmt)) {
				for (int k = 0; k < 4; k++) col.i[k] = (int32_t)cc[k];
			} else {
				for (int k = 0; k < 4; k++) col.f[k] = (float)cc[k];
			}
			pan_pack_color(GENX(pan_blendable_formats), fb->rts[i].clear_value,
			               &col, t->pipe_fmt, false);
		}
	}
	fb->rt_count = MAX2(rt_cnt, 1u);

	if (dtex && dtex->magic == MN_TEX_MAGIC && dtex->bo) {
		mn_cb_keep_bo(cb, dtex->bo);
		ps->z_view = dtex->iview;
		ps->z_view.first_level = ps->z_view.last_level = dtex->base_level + rp->depth_level;
		ps->z_view.first_layer_or_z_slice = ps->z_view.last_layer_or_z_slice = dtex->base_slice + rp->depth_slice;
		fb->zs.view.zs = &ps->z_view;
		fb->zs.clear.z = (rp->depth_load_action == 2);
		fb->zs.preload.z = (rp->depth_load_action == 1);
		fb->zs.discard.z = false;
		fb->zs.clear_value.depth = (float)rp->clear_depth;
	}
	if (stex && stex->magic == MN_TEX_MAGIC && stex->bo) {
		mn_cb_keep_bo(cb, stex->bo);
		ps->s_view = stex->iview;
		if (stex->has_stencil) {
			ps->s_view.format = PIPE_FORMAT_S8_UINT;
			ps->s_view.planes[0].image = &stex->s_image;
		}
		ps->s_view.first_level = ps->s_view.last_level = stex->base_level + rp->depth_level;
		ps->s_view.first_layer_or_z_slice = ps->s_view.last_layer_or_z_slice = stex->base_slice + rp->depth_slice;
		fb->zs.view.s = &ps->s_view;
		fb->zs.clear.s = (rp->stencil_load_action == 2);
		fb->zs.preload.s = (rp->stencil_load_action == 1);
		fb->zs.discard.s = false;
		fb->zs.clear_value.stencil = (uint8_t)rp->clear_stencil;
	}

	GENX(pan_select_tile_size)(fb);

	/* Allocate and pack TILER_CONTEXT descriptor now */
	struct mn_ptr tp = mn_pool_alloc(&cb->pool, sizeof(struct mn_tiler_keep), 64);
	struct mali_tiler_context_packed tctx;
	pan_pack(&tctx, TILER_CONTEXT, cfg) {
		cfg.hierarchy_mask = GENX(pan_select_tiler_hierarchy_mask)(
			ps->width, ps->height, dev->max_tiler_levels,
			fb->tile_size, q->heap_chunk_size - 64);
		cfg.fb_width = ps->width;
		cfg.fb_height = ps->height;
		cfg.heap = q->heap_desc_bo->gpu;
		cfg.sample_pattern = pan_sample_pattern(fb->nr_samples);
		cfg.first_provoking_vertex = true;
		cfg.geometry_buffer = q->tmp_geom_bo->gpu;
		cfg.geometry_buffer_size = (uint32_t)q->tmp_geom_bo->size;
	}
	struct mn_tiler_keep *tk = tp.cpu;
	tk->desc = tk->packed = tctx;
	tk->before = cb->tilers;
	cb->tilers = tk;
	ps->tiler_gpu = tp.gpu;
	if (mn_pass_times_on()) {
		struct mn_ptr p = mn_pool_alloc(&cb->pool, sizeof(struct mn_pass_time), 64);
		struct mn_pass_time *pt = p.cpu;

		memset(pt, 0, sizeof(*pt));
		pt->w = ps->width;
		pt->h = ps->height;
		pt->fmt = ref->pipe_fmt;
		pt->samples = ref->samples;
		pt->before = cb->times;
		cb->times = pt;
		ps->time_gpu = p.gpu;
	}

	cb->stat_passes++;
	return true;
}

/*
 * Diagnostic, with the pass times: each draw of the frames after the file hakios-metal-drawlist appears, 1500 lines at most, into that
 * file (its program, scissor, and what it samples: size, format, layout, kind of memory).
 */
static void
mn_draw_list(struct mn_cb *cb, struct mn_program *prog, const struct hakios_metal_scissor *sc, hakios_metal_texture *const *texs, unsigned ntex,
             unsigned count, unsigned instances)
{
	static _Atomic unsigned lines;
	static FILE *f;
	struct mn_cb_pass_state *ps = &cb->pass;
	struct mn_texture *t = (struct mn_texture *)ps->rp.color0;

	if (atomic_load(&lines) >= 1500)
		return;
	if (!f) {
		char path[200];

		if (ps->draw_count != 0 || access("/private/var/tmp/hakios-metal-drawlist", F_OK) != 0)
			return;
		snprintf(path, sizeof(path), "/private/var/db/hakios-metal-cache/%u/draws-%s.txt", (unsigned)getuid(), cb->dev->proc_name);
		f = fopen(path, "w");
		if (!f)
			return;
	}
	if (atomic_fetch_add(&lines, 1) >= 1499) {
		fflush(f);
		return;
	}
	const struct valhall_stats *v = prog->fs ? &prog->fs->pan_info.stats.valhall : NULL;
	char b[900];
	int at = snprintf(b, sizeof(b), "%p %ux%u/%u%s%s #%u %s [%ui %.1fc a%.1f t%.1f m%.1f x%u %s] n%u i%u sc %u,%u %ux%u |", (void *)cb, ps->width, ps->height, t ? t->pixel_format : 0,
	                  t && t->image.props.modifier != DRM_FORMAT_MOD_LINEAR ? "c" : "", ps->fb.rts[0].preload ? " L" : ps->fb.rts[0].clear ? " C" : "", ps->draw_count, prog->name, v ? v->instrs : 0, v ? v->cycles : 0, v ? v->alu : 0, v ? v->t : 0, v ? v->ls : 0, v ? v->threads : 0,
	                  prog->blend[0].enabled ? "blend" : "", count, instances,
	                  sc ? (unsigned)sc->x : 0, sc ? (unsigned)sc->y : 0, sc ? (unsigned)sc->width : 0, sc ? (unsigned)sc->height : 0);
	for (unsigned i = 0; i < ntex && at < (int)sizeof(b) - 60; i++) {
		struct mn_texture *x = (struct mn_texture *)texs[i];
		if (x && x->width > 1)
			at += snprintf(b + at, sizeof(b) - (size_t)at, " %u:%ux%u/%u%s o%u s%u", i, x->width, x->height, x->pixel_format,
			               x->image.props.modifier != DRM_FORMAT_MOD_LINEAR ? "c" : "", x->origin, x->iosurface_id);
	}
	fprintf(f, "%s\n", b);
}

/*
 * Where a draw lands, worked out on the CPU, for the vertex functions of CoreAnimation that do no more than multiply a position by the
 * matrix in buffer 2 (read in their code, iOS 26.6.2): attribute 0, or for path_blit the corners of a box of buffer 1 per instance.
 * CoreAnimation counts on Apple's GPUs for two things a Mali does not do: dropping what an opaque layer hides (the Home Screen starts
 * with five full-screen opaque quads, one on the other: 40% of a frame's pixels), and touching only the tiles that are drawn to,
 * whatever the scissor says (it leaves it at the whole screen).
 */
enum { MN_POS_UNKNOWN = -1, MN_POS_ATTRIBUTE = 1, MN_POS_BOX = 2 };

static int
mn_plain_position(struct mn_program *prog)
{
	static const char *const names[] = {
		"VfxXh", "VfxLlnXh", "VfxU10Xh", "VfxU11Xh", "std_vert1_lph", "variable_blur_vert_lph", "downsample_blur_vert_lph"
	};

	if (!prog->plain_position) {
		int8_t plain = strcmp(prog->vs->name, "path_blit_vert_lph") == 0 ? MN_POS_BOX : MN_POS_UNKNOWN;

		for (unsigned i = 0; i < ARRAY_SIZE(names); i++) {
			if (strcmp(prog->vs->name, names[i]) == 0)
				plain = MN_POS_ATTRIBUTE;
		}
		prog->plain_position = plain;
	}
	return prog->plain_position;
}

struct mn_extent {
	float at[4];            /* x0, y0, x1, y1 in the target's pixels */
	bool rect;              /* it is exactly that rectangle, every pixel of it once */
};

/* (MANY: memory the CPU reads through its caches only, there is a lot to look at) */
static const uint8_t *
mn_cpu_bytes(const struct mn_buffer *b, uint64_t off, uint64_t bytes, bool many)
{
	const uint8_t *p;

	if (!b || off > b->length || b->length - off < bytes || atomic_load(&((struct mn_buffer *)b)->gpu_wrote))
		return NULL;
	if (many && !b->client && !(b->bo && b->bo->cached))
		return NULL;
	p = b->client ? b->client : b->bo ? b->bo->cpu : NULL;
	return p ? p + off : NULL;
}

/* Two triangles, each with three corners of the box and each without another, opposite one */
static bool
mn_two_triangles(const uint8_t *vtx, unsigned stride, const uint32_t v[6], const float lo[4], const float hi[4])
{
	unsigned have[2] = { 0, 0 };

	for (unsigned i = 0; i < 6; i++) {
		const float *p = (const float *)(vtx + (uint64_t)v[i] * stride);
		const bool l = p[0] == lo[0], r = p[0] == hi[0], t = p[1] == lo[1], b = p[1] == hi[1];

		if (l == r || t == b)
			return false;
		have[i / 3] |= 1u << (r | b << 1);
	}
	const unsigned out0 = 0xf & ~have[0], out1 = 0xf & ~have[1];
	return util_bitcount(out0) == 1 && util_bitcount(out1) == 1 && (out0 | out1) == ((out0 & 0x9) ? 0x9u : 0x6u);
}

/* False: it cannot be told, the draw may be anywhere in its scissor. */
static bool
mn_draw_extent(struct mn_program *prog, const float vp[4], unsigned primitive, bool indexed, unsigned count, unsigned index_type,
               const struct mn_buffer *index_buf, uint64_t index_off, unsigned vtx_start, int base_vtx, unsigned instances,
               unsigned base_instance, hakios_metal_buffer *const *vs_bufs, const uint64_t *vs_offs, unsigned vs_nbuf,
               struct mn_extent *e)
{
	enum { FLOAT2 = 29, FLOAT4 = 31, LINES = 1, TRIANGLES = 3, STRIP = 4 };
	const float *m;
	float lo[4] = { INFINITY, INFINITY, 0.0f, 1.0f }, hi[4] = { -INFINITY, -INFINITY, 0.0f, 1.0f }, c[2][4];
	bool rect = false;

	if (primitive < LINES || primitive > STRIP || count < 2 || count > 4096 || vs_nbuf < 3 || prog->plain_position < 0)
		return false;
	const int kind = mn_plain_position(prog);
	if (kind < 0)
		return false;
	m = (const float *)mn_cpu_bytes((const struct mn_buffer *)vs_bufs[2], vs_offs[2], 64, false);
	if (!m || m[3] != 0.0f || m[7] != 0.0f || m[11] != 0.0f || m[15] != 1.0f)
		return false;
	if (kind == MN_POS_BOX) {
		if (instances > 64 || base_instance > 0xffff - 64 || indexed || vtx_start || count < 4)
			return false;
		const uint8_t *box = mn_cpu_bytes((const struct mn_buffer *)vs_bufs[1], vs_offs[1] + base_instance * 24u, instances * 24u, false);

		if (!box)
			return false;
		for (unsigned i = 0; i < instances; i++, box += 24) {
			const float *p = (const float *)box;

			for (unsigned k = 0; k < 2; k++) {
				lo[k] = MIN3(lo[k], p[k], p[k + 2]);
				hi[k] = MAX3(hi[k], p[k], p[k + 2]);
			}
		}
		rect = primitive == STRIP && count == 4 && instances == 1;
	} else {
		const struct mn_vattr *a = &prog->vattr[0];

		if (instances != 1 || !a->set || (a->format != FLOAT4 && a->format != FLOAT2) || a->buffer_index >= MIN2(vs_nbuf, MN_MAX_VBUF) ||
		    !prog->vlayout[a->buffer_index].set || prog->vlayout[a->buffer_index].step_function != 1)
			return false;
		const unsigned stride = prog->vlayout[a->buffer_index].stride, bytes = a->format == FLOAT4 ? 16 : 8;
		uint32_t first = vtx_start, last = vtx_start + count - 1, six[6] = { 0, 1, 2, 3, 4, 5 };

		if (indexed) {
			const uint8_t *idx = mn_cpu_bytes(index_buf, index_off, (uint64_t)count * (index_type == 1 ? 4 : 2), count > 96);
			uint32_t least = UINT32_MAX, most = 0;

			if (!idx || base_vtx < 0)
				return false;
			for (unsigned i = 0; i < count; i++) {
				const uint32_t v = index_type == 1 ? ((const uint32_t *)idx)[i] : ((const uint16_t *)idx)[i];

				least = MIN2(least, v);
				most = MAX2(most, v);
				if (i < 6)
					six[i] = v;
			}
			if (most - least > 2 * count)
				return false;
			for (unsigned i = 0; i < 6; i++)
				six[i] -= least;
			first = (uint32_t)base_vtx + least;
			last = (uint32_t)base_vtx + most;
		}
		const uint8_t *vtx = mn_cpu_bytes((const struct mn_buffer *)vs_bufs[a->buffer_index],
		    vs_offs[a->buffer_index] + a->offset + (uint64_t)first * stride, (uint64_t)(last - first) * stride + bytes, last - first > 96);
		if (!vtx || !stride)
			return false;
		const float32x2_t zw = { 0.0f, 1.0f };
		float32x4_t least = vdupq_n_f32(INFINITY), most = vdupq_n_f32(-INFINITY);
		for (uint32_t i = 0; i <= last - first; i++) {
			const float *p = (const float *)(vtx + (uint64_t)i * stride);
			const float32x4_t v = bytes == 16 ? vld1q_f32(p) : vcombine_f32(vld1_f32(p), zw);

			least = vminq_f32(least, v);
			most = vmaxq_f32(most, v);
		}
		vst1q_f32(lo, least);
		vst1q_f32(hi, most);
		if (lo[3] != 1.0f || hi[3] != 1.0f)
			return false;
		rect = primitive == TRIANGLES && count == 6 && lo[2] == 0.0f && hi[2] == 0.0f && mn_two_triangles(vtx, stride, six, lo, hi);
	}
	for (unsigned k = 0; k < 4; k++) {
		c[0][k] = c[1][k] = m[12 + k];
		for (unsigned n = 0; n < 3; n++) {
			c[0][k] += MIN2(m[4 * n + k] * lo[n], m[4 * n + k] * hi[n]);
			c[1][k] += MAX2(m[4 * n + k] * lo[n], m[4 * n + k] * hi[n]);
		}
	}
	e->at[0] = vp[0] + (c[0][0] + 1.0f) * 0.5f * vp[2];
	e->at[1] = vp[1] + (1.0f - c[1][1]) * 0.5f * vp[3];
	e->at[2] = vp[0] + (c[1][0] + 1.0f) * 0.5f * vp[2];
	e->at[3] = vp[1] + (1.0f - c[0][1]) * 0.5f * vp[3];
	for (unsigned k = 0; k < 4; k++) {
		if (!(fabsf(e->at[k]) < 1e6f))
			return false;
		if (primitive < TRIANGLES)      /* (a line's own width) */
			e->at[k] += k < 2 ? -1.0f : 1.0f;
	}
	e->rect = rect && m[1] == 0.0f && m[4] == 0.0f && c[0][2] >= 0.0f && c[1][2] <= 1.0f && e->at[0] <= e->at[2] && e->at[1] <= e->at[3];
	return true;
}

/* An opaque draw to `targets` covers all of `r`: what the pass drew to them before, wholly in there, is never seen: its RUN_IDVS becomes a NOP. */
static unsigned
mn_pass_hide(struct mn_cb_pass_state *ps, const uint16_t r[4], uint8_t targets)
{
	unsigned kept = 0, hidden = 0;

	for (unsigned i = 0; i < ps->ndrawn; i++) {
		const struct mn_drawn *d = &ps->drawn[i];

		if (!(d->targets & ~targets) && d->at[0] >= r[0] && d->at[1] >= r[1] && d->at[2] <= r[2] && d->at[3] <= r[3]) {
			*d->run = 0;
			hidden++;
		} else {
			ps->drawn[kept++] = *d;
		}
	}
	ps->ndrawn = kept;
	return hidden;
}

/* ---------- Direct CSF Draw emission ---------- */
static int
mn_cb_draw_common(hakios_metal_cb *hcb, hakios_metal_program *hprog,
                  const struct hakios_metal_render_pass *rp,
                  const struct hakios_metal_viewport *vp,
                  const struct hakios_metal_scissor *sc_in,
                  unsigned primitive, bool indexed,
                  unsigned count, unsigned index_type,
                  hakios_metal_buffer *index_buf, uint64_t index_off,
                  unsigned vtx_start, int base_vtx,
                  unsigned instance_count, unsigned base_instance,
                  hakios_metal_buffer *const *vs_bufs, const uint64_t *vs_offs, unsigned vs_nbuf,
                  hakios_metal_buffer *const *fs_bufs, const uint64_t *fs_offs, unsigned fs_nbuf,
                  hakios_metal_texture *const *fs_texs, unsigned fs_ntex,
                  hakios_metal_sampler *const *fs_samps, unsigned fs_nsamp)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_program *prog = (struct mn_program *)hprog;
	if (!cb || !prog || !rp) {
		mn_fail("draw: null argument");
		return -1;
	}
	if (!count || !instance_count)
		return 0;

	const uint64_t t0 = mn_encode_begin(cb);
	if (!mn_pass_begin(cb, rp, true))
		return -1;

	struct mn_cb_pass_state *ps = &cb->pass;
	struct cs_builder *b = &cb->cs;

	/* Where it lands */
	unsigned sx0 = sc_in ? sc_in->x : 0;
	unsigned sy0 = sc_in ? sc_in->y : 0;
	unsigned sx1 = sc_in ? MIN2(sc_in->x + sc_in->width, ps->width) : ps->width;
	unsigned sy1 = sc_in ? MIN2(sc_in->y + sc_in->height, ps->height) : ps->height;
	const bool effects = prog->no_raster || prog->vs->pan_info.writes_global || prog->fs->pan_info.writes_global ||
	    (rp->visibility && rp->visibility_mode);
	uint32_t land[4] = { sx0, sy0, sx1, sy1 };
	bool covers = false;            /* every pixel of land */
	if (!effects && !cb->indirect_buf && sx0 < sx1 && sy0 < sy1) {
		const float view[4] = { vp ? (float)vp->x : 0.0f, vp ? (float)vp->y : 0.0f, vp ? (float)vp->width : (float)ps->width,
			vp ? (float)vp->height : (float)ps->height };
		struct mn_extent e;

		if (mn_draw_extent(prog, view, primitive, indexed, count, index_type, (const struct mn_buffer *)index_buf, index_off,
		    vtx_start, base_vtx, instance_count, base_instance, vs_bufs, vs_offs, vs_nbuf, &e)) {
			land[0] = (uint32_t)MAX2(floorf(e.at[0] - 0.01f), (float)sx0);
			land[1] = (uint32_t)MAX2(floorf(e.at[1] - 0.01f), (float)sy0);
			land[2] = (uint32_t)MAX2(MIN2(ceilf(e.at[2] + 0.01f), (float)sx1), 0.0f);
			land[3] = (uint32_t)MAX2(MIN2(ceilf(e.at[3] + 0.01f), (float)sy1), 0.0f);
			if (land[0] >= land[2] || land[1] >= land[3]) {
				mn_encode_end(cb, t0);
				return 0;
			}
			covers = e.rect && rp->cull_mode == 0 && e.at[0] <= (float)land[0] + 0.02f && e.at[1] <= (float)land[1] + 0.02f &&
			    e.at[2] >= (float)land[2] - 0.02f && e.at[3] >= (float)land[3] - 0.02f;
		}
	}

	if (ps->draw_count == 0) {
		mn_pass_stamp(cb, 0);
		cs_set_state_imm32(b, MALI_CS_SET_STATE_TYPE_SB_SEL_ENDPOINT, MN_SB_RENDER);
		cs_vt_start(b, cs_now());
		cs_move64_to(b, cs_sr_reg64(b, IDVS, TILER_CTX), ps->tiler_gpu);
		cs_move32_to(b, cs_sr_reg32(b, IDVS, GLOBAL_ATTRIBUTE_OFFSET), 0);
		cs_move32_to(b, cs_sr_reg32(b, IDVS, DCD2), 0);
	}

	/* Viewport transform sysvals (Metal: top-left origin, NDC y up -> invert y) */
	float vx = vp ? (float)vp->x : 0.0f;
	float vy = vp ? (float)vp->y : 0.0f;
	float vw = vp ? (float)vp->width : (float)ps->width;
	float vh = vp ? (float)vp->height : (float)ps->height;
	float zn = vp ? (float)vp->znear : 0.0f;
	float zf = vp ? (float)vp->zfar : 1.0f;

	struct mn_draw_sysval_ctx sv = {
		.vp_scale  = { vw * 0.5f, -vh * 0.5f, zf - zn },
		.vp_offset = { vx + vw * 0.5f, vy + vh * 0.5f, zn },
		.raw_vtx_off = indexed ? (uint32_t)base_vtx : vtx_start,
		.base_vtx = indexed ? base_vtx : (int32_t)vtx_start,
		.base_inst = base_instance,
		.blend_color = { rp->blend_color[0], rp->blend_color[1], rp->blend_color[2], rp->blend_color[3] },
		.sample_pos_gpu = ps->fb.sample_positions,
		.multisampled = ps->fb.nr_samples > 1 ? 1u : 0u,
		.fb = &ps->fb,
		.layer_view = { rp->color0_slice, rp->amp_id, rp->amp_count ? rp->amp_count : 1u, rp->vp_index },
		.tess_info = { rp->tess_segs ? rp->tess_segs : 1u, rp->tess_vpp ? rp->tess_vpp : 6u,
		               rp->tess_is_tri, rp->tess_patch_start },
	};

	/* Emit VS SRT/FAU/SPD */
	sv.bufs = vs_bufs; sv.offs = vs_offs; sv.nbuf = vs_nbuf;
	sv.texs = (hakios_metal_texture *const *)cb->vs_tex; sv.ntex = cb->vs_tex_count;
	uint64_t vs_srt = 0, vs_fau = 0;
	mn_emit_stage_bindings(cb, prog->vs, prog, vs_bufs, vs_offs, vs_nbuf,
	                       (hakios_metal_texture *const *)cb->vs_tex, cb->vs_tex_count,
	                       (hakios_metal_sampler *const *)cb->vs_samp, cb->vs_samp_count,
	                       &sv, &vs_srt, &vs_fau);

	uint64_t vs_spd = (primitive == 0) ? prog->vs->spd_gpu : prog->vs->spd_tri_gpu;
	cs_move64_to(b, cs_sr_reg64(b, IDVS, VERTEX_SRT), vs_srt);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, VERTEX_FAU), vs_fau);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, VERTEX_POS_SPD), vs_spd);

	bool secondary = prog->vs->pan_info.vs.secondary_enable && prog->vs->spd_vary_gpu != 0;
	if (secondary)
		cs_move64_to(b, cs_sr_reg64(b, IDVS, VERTEX_VARY_SPD), prog->vs->spd_vary_gpu);

	/* Emit FS SRT/FAU/SPD */
	sv.bufs = fs_bufs; sv.offs = fs_offs; sv.nbuf = fs_nbuf;
	sv.texs = fs_texs; sv.ntex = fs_ntex;
	uint64_t fs_srt = 0, fs_fau = 0;
	mn_emit_stage_bindings(cb, prog->fs, prog, fs_bufs, fs_offs, fs_nbuf,
	                       fs_texs, fs_ntex, fs_samps, fs_nsamp,
	                       &sv, &fs_srt, &fs_fau);

	cs_move64_to(b, cs_sr_reg64(b, IDVS, FRAGMENT_SRT), fs_srt);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, FRAGMENT_FAU), fs_fau);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, FRAGMENT_SPD), prog->fs->spd_gpu);

	/* TSD, Blend, Vary size (dirty-tracked to avoid per-draw descriptor allocation) */
	bool prog_changed = (ps->last_prog != prog);
	if (prog_changed) {
		uint64_t tsd = (!prog->fs->tls_gpu || prog->vs->pan_info.tls_size > prog->fs->pan_info.tls_size)
		               ? prog->vs->tls_gpu : prog->fs->tls_gpu;
		cs_move64_to(b, cs_sr_reg64(b, IDVS, TSD_0), tsd);
		cs_move32_to(b, cs_sr_reg32(b, IDVS, VARY_SIZE),
		             prog->vs->pan_info.varyings.formats.generic_size_B);
		ps->last_prog = prog;
	}
	if (prog_changed || !ps->blend_valid ||
	    memcmp(ps->last_blend_color, rp->blend_color, sizeof(ps->last_blend_color)) != 0) {
		uint64_t blend_gpu = 0;
		mn_program_bake_blends(prog, &ps->fb, &cb->pool, rp->blend_color, &blend_gpu);
		ps->last_blend_gpu = blend_gpu;
		memcpy(ps->last_blend_color, rp->blend_color, sizeof(ps->last_blend_color));
		ps->blend_valid = true;
		cs_move64_to(b, cs_sr_reg64(b, IDVS, BLEND_DESC),
		             blend_gpu | MAX2(ps->fb.rt_count, 1u));
	}

	/* Scissor (dirty-tracked) */
	if (prog->no_raster) {
		sx0 = sy0 = 0;          /* (nothing is drawn, but the vertex function has to run) */
		sx1 = sy1 = 1;
		land[0] = land[1] = 0;
		land[2] = land[3] = 1;
	}
	if (sx1 == 0 || sy1 == 0 || sx0 >= sx1 || sy0 >= sy1) {
		mn_encode_end(cb, t0);
		return 0; /* Empty scissor: nothing to draw */
	}
	if (!ps->draw_count) {
		ps->reach[0] = ps->reach[1] = UINT32_MAX;
		ps->reach[2] = ps->reach[3] = 0;
	}
	ps->reach[0] = MIN2(ps->reach[0], land[0]);
	ps->reach[1] = MIN2(ps->reach[1], land[1]);
	ps->reach[2] = MAX2(ps->reach[2], land[2]);
	ps->reach[3] = MAX2(ps->reach[3], land[3]);
	struct mali_scissor_packed scissor;
	pan_pack(&scissor, SCISSOR, cfg) {
		cfg.scissor_minimum_x = sx0;
		cfg.scissor_minimum_y = sy0;
		cfg.scissor_maximum_x = sx1 - 1;
		cfg.scissor_maximum_y = sy1 - 1;
	}
	uint64_t sc_u64 = 0;
	memcpy(&sc_u64, &scissor, sizeof(sc_u64));
	if (!ps->scissor_valid || ps->last_scissor_u64 != sc_u64) {
		cs_move64_to(b, cs_sr_reg64(b, IDVS, SCISSOR_BOX), sc_u64);
		ps->last_scissor_u64 = sc_u64;
		ps->scissor_valid = true;
	}

	/* Depth clamp (dirty-tracked) */
	if (!ps->depth_clamp_valid || ps->last_znear != zn || ps->last_zfar != zf) {
		cs_move32_to(b, cs_sr_reg32(b, IDVS, LOW_DEPTH_CLAMP), fui(MIN2(zn, zf)));
		cs_move32_to(b, cs_sr_reg32(b, IDVS, HIGH_DEPTH_CLAMP), fui(MAX2(zn, zf)));
		ps->last_znear = zn;
		ps->last_zfar = zf;
		ps->depth_clamp_valid = true;
	}

	/* Depth-stencil descriptor (packed on stack; cached per-pass when unchanged) */
	struct mali_depth_stencil_packed zsd_tmp;
	pan_pack(&zsd_tmp, DEPTH_STENCIL, cfg) {
		const bool stencil = rp->stencil_state_set && !prog->no_raster;

		cfg.depth_function = rp->depth_state_set ? mn_depth_func(rp->depth_compare) : MALI_FUNC_ALWAYS;
		cfg.depth_write_enable = rp->depth_state_set && !prog->no_raster ? (rp->depth_write != 0) : false;
		cfg.depth_source = pan_depth_source(&prog->fs->pan_info);
		cfg.depth_clamp_mode = MALI_DEPTH_CLAMP_MODE_0_1;
		if (rp->depth_bias != 0.0f || rp->depth_bias_slope != 0.0f) {
			cfg.depth_bias_enable = true;
			cfg.depth_units = rp->depth_bias;
			cfg.depth_factor = rp->depth_bias_slope;
			cfg.depth_bias_clamp = rp->depth_bias_clamp;
		}
		cfg.stencil_test_enable = stencil;
		cfg.front_reference_value = (uint8_t)rp->stencil_front_reference;
		cfg.back_reference_value = (uint8_t)rp->stencil_back_reference;
		if (stencil) {
			cfg.front_compare_function = mn_depth_func(rp->stencil_front.compare);
			cfg.front_stencil_fail = mn_stencil_op(rp->stencil_front.stencil_fail);
			cfg.front_depth_fail = mn_stencil_op(rp->stencil_front.depth_fail);
			cfg.front_depth_pass = mn_stencil_op(rp->stencil_front.pass);
			cfg.front_value_mask = (uint8_t)rp->stencil_front.read_mask;
			cfg.front_write_mask = (uint8_t)rp->stencil_front.write_mask;
			cfg.back_compare_function = mn_depth_func(rp->stencil_back.compare);
			cfg.back_stencil_fail = mn_stencil_op(rp->stencil_back.stencil_fail);
			cfg.back_depth_fail = mn_stencil_op(rp->stencil_back.depth_fail);
			cfg.back_depth_pass = mn_stencil_op(rp->stencil_back.pass);
			cfg.back_value_mask = (uint8_t)rp->stencil_back.read_mask;
			cfg.back_write_mask = (uint8_t)rp->stencil_back.write_mask;
		} else {
			cfg.front_compare_function = MALI_FUNC_ALWAYS;
			cfg.back_compare_function = MALI_FUNC_ALWAYS;
		}
	}
	if (!ps->zsd_valid || memcmp(&zsd_tmp, &ps->last_zsd, sizeof(zsd_tmp)) != 0) {
		struct mn_ptr zsd_p = mn_pool_alloc(&cb->pool, pan_size(DEPTH_STENCIL), 64);
		memcpy(zsd_p.cpu, &zsd_tmp, sizeof(zsd_tmp));
		ps->last_zsd = zsd_tmp;
		ps->last_zsd_gpu = zsd_p.gpu;
		ps->zsd_valid = true;
		cs_move64_to(b, cs_sr_reg64(b, IDVS, ZSD), zsd_p.gpu);
	}

	/* DCD0 / DCD1 */
	bool blend_reads_dest = (prog->fs->pan_info.fs.outputs_read != 0) || prog->fs->has_fbfetch;
	for (unsigned i = 0; !blend_reads_dest && i < ps->fb.rt_count; i++) {
		const struct mn_blend_cfg *bc = &prog->blend[i];
		if (bc->enabled || (bc->write_mask & 0xf) != 0xf)
			blend_reads_dest = true;
	}
	/* Visibility / occlusion query */
	if (rp->visibility && rp->visibility_mode) {
		struct mn_buffer *vb = (struct mn_buffer *)rp->visibility;
		mn_cb_mark_clean(cb, vb);
		if (rp->visibility_reset) {
			uint64_t zero = 0;
			uint8_t *dstp = (uint8_t *)(vb->client ? vb->client : vb->bo->cpu) + rp->visibility_offset;
			if (rp->visibility_offset + 8 <= vb->length && dstp)
				memcpy(dstp, &zero, 8);
		}
		cs_move64_to(b, cs_sr_reg64(b, IDVS, OQ), vb->bo->gpu + rp->visibility_offset);
	} else {
		cs_move64_to(b, cs_sr_reg64(b, IDVS, OQ), 0);
	}

	const bool a2c = prog->alpha_to_coverage && ps->fb.nr_samples > 1;
	struct mali_dcd_flags_0_packed dcd0;
	pan_pack(&dcd0, DCD_FLAGS_0, cfg) {
		/* MTLWinding: 0 clockwise, 1 counter-clockwise, as seen on the target, which is how the hardware takes it too
		 * (the viewport's own flip of y is already in the positions it sees) */
		cfg.front_face_ccw = (rp->winding == 1);
		cfg.cull_front_face = (rp->cull_mode == 1) || prog->no_raster;
		cfg.cull_back_face = (rp->cull_mode == 2) || prog->no_raster;
		cfg.multisample_enable = (ps->fb.nr_samples > 1);
		cfg.evaluate_per_sample = prog->fs->pan_info.fs.sample_shading;
		cfg.alpha_to_coverage = a2c;
		if (rp->visibility && rp->visibility_mode) {
			cfg.occlusion_query = (rp->visibility_mode == 2)
			                      ? MALI_OCCLUSION_MODE_COUNTER
			                      : MALI_OCCLUSION_MODE_PREDICATE;
		}
		bool can_early = !prog->fs->pan_info.fs.can_discard &&
		                 !prog->fs->pan_info.fs.writes_depth &&
		                 !prog->fs->pan_info.writes_global && !a2c;
		cfg.pixel_kill_operation = can_early ? MALI_PIXEL_KILL_FORCE_EARLY : MALI_PIXEL_KILL_FORCE_LATE;
		cfg.zs_update_operation = can_early ? MALI_PIXEL_KILL_FORCE_EARLY : MALI_PIXEL_KILL_FORCE_LATE;
		cfg.allow_forward_pixel_to_kill =
			(prog->fs->pan_info.fs.can_fpk || !prog->fs->spd_gpu) && !blend_reads_dest && !prog->fs->pan_info.writes_global && !a2c;
		cfg.allow_forward_pixel_to_be_killed = !prog->fs->pan_info.writes_global;
		cfg.shader_modifies_coverage = prog->fs->pan_info.fs.writes_coverage ||
		                               prog->fs->pan_info.fs.can_discard || a2c;
		cfg.overdraw_alpha0 = !blend_reads_dest;
		cfg.overdraw_alpha1 = !blend_reads_dest;
	}
	struct mali_dcd_flags_1_packed dcd1;
	pan_pack(&dcd1, DCD_FLAGS_1, cfg) {
		cfg.sample_mask = 0xffff;
		cfg.render_target_mask = (uint8_t)((prog->fs->outputs_mask >> FRAG_RESULT_DATA0) &
		                                   ((1u << ps->fb.rt_count) - 1u));
		if (!cfg.render_target_mask)
			cfg.render_target_mask = 0x1;
	}
	if (!ps->dcd_valid || ps->last_dcd0 != dcd0.opaque[0] || ps->last_dcd1 != dcd1.opaque[0]) {
		cs_move32_to(b, cs_sr_reg32(b, IDVS, DCD0), dcd0.opaque[0]);
		cs_move32_to(b, cs_sr_reg32(b, IDVS, DCD1), dcd1.opaque[0]);
		ps->last_dcd0 = dcd0.opaque[0];
		ps->last_dcd1 = dcd1.opaque[0];
		ps->dcd_valid = true;
	}

	/* Tiler primitive flags + point size */
	struct mali_primitive_flags_packed pflags;
	pan_pack(&pflags, PRIMITIVE_FLAGS, cfg) {
		if (prog->vs->writes_psiz)
			cfg.point_size_array_format = MALI_POINT_SIZE_ARRAY_FORMAT_FP16;
		cfg.low_depth_cull = true;
		cfg.high_depth_cull = true;
		cfg.primitive_restart = indexed;
		cfg.position_fifo_format = prog->vs->writes_psiz ? MALI_FIFO_FORMAT_EXTENDED : MALI_FIFO_FORMAT_BASIC;
	}
	cs_move32_to(b, cs_sr_reg32(b, IDVS, TILER_FLAGS), pflags.opaque[0]);

	struct mali_primitive_size_packed psize;
	pan_pack(&psize, PRIMITIVE_SIZE, cfg) { cfg.fixed_sized = 1.0f; }
	uint64_t psize_u64 = 0;
	memcpy(&psize_u64, &psize, sizeof(psize_u64));
	cs_move64_to(b, cs_sr_reg64(b, IDVS, PRIMITIVE_SIZE), psize_u64);

	/* Index / vertex counts (direct OR true GPU-side indirect via cs_load_to) */
	enum mali_index_type itype = MALI_INDEX_TYPE_NONE;
	if (indexed && index_buf) {
		struct mn_buffer *ib = (struct mn_buffer *)index_buf;
		unsigned isz = (index_type == 1) ? 4u : 2u;
		itype = (index_type == 1) ? MALI_INDEX_TYPE_UINT32 : MALI_INDEX_TYPE_UINT16;
		mn_cb_mark_clean(cb, ib);
		cs_move64_to(b, cs_sr_reg64(b, IDVS, INDEX_BUFFER), ib->bo->gpu + index_off);
		if (cb->indirect_buf) {
			uint64_t rem = (index_off < ib->length) ? (ib->length - index_off) : 0;
			cs_move32_to(b, cs_sr_reg32(b, IDVS, INDEX_BUFFER_SIZE), (uint32_t)rem);
		} else {
			cs_move32_to(b, cs_sr_reg32(b, IDVS, INDEX_BUFFER_SIZE), count * isz);
		}
	} else {
		cs_move32_to(b, cs_sr_reg32(b, IDVS, INDEX_BUFFER_SIZE), 0);
	}

	if (cb->indirect_buf) {
		struct mn_buffer *ab = cb->indirect_buf;
		mn_cb_mark_clean(cb, ab);
		cs_move64_to(b, cs_reg64(b, 86), ab->bo->gpu + cb->indirect_off);
		if (indexed) {
			/* MTLDrawIndexedPrimitivesIndirectArguments:
			 * { indexCount, instanceCount, indexStart, baseVertex, baseInstance }
			 * maps 1:1 to IDVS SR33..SR37 (INDEX_COUNT..INSTANCE_OFFSET). */
			cs_load_to(b, cs_sr_reg_tuple(b, IDVS, INDEX_COUNT, 5),
			           cs_reg64(b, 86), 0x1f, 0);
		} else {
			/* MTLDrawPrimitivesIndirectArguments:
			 * { vertexCount, instanceCount, vertexStart, baseInstance } */
			cs_move32_to(b, cs_sr_reg32(b, IDVS, INDEX_OFFSET), 0);
			cs_load_to(b, cs_sr_reg_tuple(b, IDVS, INDEX_COUNT, 2),
			           cs_reg64(b, 86), 0x3, 0);
			cs_load_to(b, cs_sr_reg_tuple(b, IDVS, VERTEX_OFFSET, 2),
			           cs_reg64(b, 86), 0x3, 8);
		}
		cs_wait_slot(b, MN_SB_LS);
	} else {
		cs_move32_to(b, cs_sr_reg32(b, IDVS, INDEX_COUNT), count);
		cs_move32_to(b, cs_sr_reg32(b, IDVS, INSTANCE_COUNT), instance_count);
		cs_move32_to(b, cs_sr_reg32(b, IDVS, INDEX_OFFSET), 0);
		cs_move32_to(b, cs_sr_reg32(b, IDVS, VERTEX_OFFSET),
		             indexed ? (uint32_t)base_vtx : vtx_start);
		cs_move32_to(b, cs_sr_reg32(b, IDVS, INSTANCE_OFFSET), base_instance);
	}

	struct mali_primitive_flags_packed fov;
	pan_pack_nodefaults(&fov, PRIMITIVE_FLAGS, cfg) {
		cfg.draw_mode = mn_draw_mode(primitive);
		cfg.index_type = itype;
		cfg.secondary_shader = secondary;
	}
	cs_run_idvs(b, fov.opaque[0], true,
	            cs_shader_res_sel(0, 0, 1, 0),
	            cs_shader_res_sel(2, 2, 2, 0), cs_undef());

	const uint16_t at[4] = { (uint16_t)land[0], (uint16_t)land[1], (uint16_t)land[2], (uint16_t)land[3] };
	const uint8_t written = (uint8_t)((prog->fs->outputs_mask >> FRAG_RESULT_DATA0) & ((1u << ps->fb.rt_count) - 1u));
	bool opaque = covers && written && !a2c && !prog->fs->pan_info.fs.can_discard && !prog->fs->pan_info.fs.writes_coverage &&
	    !prog->fs->pan_info.fs.outputs_read && !prog->fs->has_fbfetch && !ps->fb.zs.view.zs && !ps->fb.zs.view.s;
	for (unsigned i = 0; opaque && i < ps->fb.rt_count; i++) {
		if (written & (1u << i))
			opaque = !prog->blend[i].enabled && (prog->blend[i].write_mask & 0xf) == 0xf;
	}
	if (opaque)
		cb->stat_hidden += mn_pass_hide(ps, at, written);
	if (!effects && !cs_cur_block(b) && cs_is_valid(b) && b->cur_chunk.pos && ps->ndrawn < ARRAY_SIZE(ps->drawn)) {
		uint64_t *run = b->cur_chunk.buffer.cpu + b->cur_chunk.pos - 1;

		if (*run >> 56 == MALI_CS_OPCODE_RUN_IDVS) {
			struct mn_drawn *d = &ps->drawn[ps->ndrawn++];

			memcpy(d->at, at, sizeof(d->at));
			d->targets = written ? written : 0xff;
			d->run = run;
		}
	}

	if (ps->time_gpu)
		mn_draw_list(cb, prog, sc_in, fs_texs, fs_ntex, count, instance_count);
	ps->draw_count++;
	cb->stat_draws++;
	cb->indirect_buf = NULL;
	mn_encode_end(cb, t0);
	return 0;
}

int hakios_metal_cb_draw(hakios_metal_cb *cb, hakios_metal_program *p, const struct hakios_metal_render_pass *rp,
                         const struct hakios_metal_viewport *vp, const struct hakios_metal_scissor *sc,
                         unsigned prim, unsigned vstart, unsigned vcnt, unsigned icnt,
                         hakios_metal_buffer *const *vb, const uint64_t *vo, unsigned vnb,
                         hakios_metal_buffer *const *fb, const uint64_t *fo, unsigned fnb)
{
	return mn_cb_draw_common(cb, p, rp, vp, sc, prim, false, vcnt, 0, NULL, 0, vstart, 0, icnt, 0,
	                         vb, vo, vnb, fb, fo, fnb, NULL, 0, NULL, 0);
}

int hakios_metal_cb_draw2(hakios_metal_cb *cb, hakios_metal_program *p, const struct hakios_metal_render_pass *rp,
                          const struct hakios_metal_viewport *vp, const struct hakios_metal_scissor *sc,
                          unsigned prim, unsigned vstart, unsigned vcnt, unsigned icnt,
                          hakios_metal_buffer *const *vb, const uint64_t *vo, unsigned vnb,
                          hakios_metal_buffer *const *fb, const uint64_t *fo, unsigned fnb,
                          hakios_metal_texture *const *ft, unsigned fnt,
                          hakios_metal_sampler *const *fs, unsigned fns)
{
	return mn_cb_draw_common(cb, p, rp, vp, sc, prim, false, vcnt, 0, NULL, 0, vstart, 0, icnt, 0,
	                         vb, vo, vnb, fb, fo, fnb, ft, fnt, fs, fns);
}

int hakios_metal_cb_draw3(hakios_metal_cb *cb, hakios_metal_program *p, const struct hakios_metal_render_pass *rp,
                          const struct hakios_metal_viewport *vp, const struct hakios_metal_scissor *sc,
                          unsigned prim, unsigned vstart, unsigned vcnt, unsigned icnt, unsigned base_inst,
                          hakios_metal_buffer *const *vb, const uint64_t *vo, unsigned vnb,
                          hakios_metal_buffer *const *fb, const uint64_t *fo, unsigned fnb,
                          hakios_metal_texture *const *ft, unsigned fnt,
                          hakios_metal_sampler *const *fs, unsigned fns)
{
	return mn_cb_draw_common(cb, p, rp, vp, sc, prim, false, vcnt, 0, NULL, 0, vstart, 0, icnt, base_inst,
	                         vb, vo, vnb, fb, fo, fnb, ft, fnt, fs, fns);
}

int hakios_metal_cb_draw_indexed(hakios_metal_cb *cb, hakios_metal_program *p, const struct hakios_metal_render_pass *rp,
                                 const struct hakios_metal_viewport *vp, const struct hakios_metal_scissor *sc,
                                 unsigned prim, unsigned icount, unsigned itype,
                                 hakios_metal_buffer *ibuf, uint64_t ioff, unsigned inst_cnt,
                                 int base_vtx, unsigned base_inst,
                                 hakios_metal_buffer *const *vb, const uint64_t *vo, unsigned vnb,
                                 hakios_metal_buffer *const *fb, const uint64_t *fo, unsigned fnb,
                                 hakios_metal_texture *const *ft, unsigned fnt,
                                 hakios_metal_sampler *const *fs, unsigned fns)
{
	return mn_cb_draw_common(cb, p, rp, vp, sc, prim, true, icount, itype, ibuf, ioff, 0, base_vtx,
	                         inst_cnt, base_inst, vb, vo, vnb, fb, fo, fnb, ft, fnt, fs, fns);
}

void
hakios_metal_cb_set_vertex_textures(hakios_metal_cb *hcb, hakios_metal_texture *const *textures, unsigned tc,
                                    hakios_metal_sampler *const *samplers, unsigned sc)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	if (!cb) return;
	cb->vs_tex_count = MIN2(tc, MN_MAX_TEX);
	for (unsigned i = 0; i < cb->vs_tex_count; i++)
		cb->vs_tex[i] = (struct mn_texture *)textures[i];
	cb->vs_samp_count = MIN2(sc, MN_MAX_SAMP);
	for (unsigned i = 0; i < cb->vs_samp_count; i++)
		cb->vs_samp[i] = (struct mn_sampler *)samplers[i];
}

void
hakios_metal_cb_set_indirect(hakios_metal_cb *hcb, hakios_metal_buffer *args, uint64_t offset)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	if (!cb) return;
	cb->indirect_buf = (struct mn_buffer *)args;
	cb->indirect_off = offset;
}

int
hakios_metal_cb_clear(hakios_metal_cb *hcb, const struct hakios_metal_render_pass *rp)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	if (!cb || !rp) return -1;
	const uint64_t t0 = mn_encode_begin(cb);
	if (!mn_pass_begin(cb, rp, false))
		return -1;
	mn_pass_end(cb);
	cb->stat_clears++;
	mn_encode_end(cb, t0);
	return 0;
}

/* ---------- Blit / Copy / Fill / Mipmaps ---------- */
/* the GPU's own copy and fill, in order with the command buffer's other work (mn_get_copy_cs) */
static int
mn_cb_move_memory(struct mn_cb *cb, uint64_t sa, uint64_t from_pitch, uint64_t da, uint64_t to_pitch, uint64_t row, uint64_t rows,
                  uint32_t value)
{
	if (!row || !rows)
		return 0;
	if (rows == 1)
		from_pitch = to_pitch = 0;
	const uint64_t all = sa | da | row | from_pitch | to_pitch;
	const unsigned element = !(all & 15) ? 0 : !(all & 3) ? 1 : 2;
	const uint64_t count = row / (element == 0 ? 16 : element == 1 ? 4 : 1);
	if (count > UINT32_MAX - MN_COPY_GROUP || rows > UINT32_MAX || from_pitch > UINT32_MAX || to_pitch > UINT32_MAX) {
		mn_fail("copy: %" PRIu64 " bytes x %" PRIu64 " rows is more than one job takes", row, rows);
		return -1;
	}
	struct mn_internal_shader *sh = mn_get_copy_cs(cb->dev, sa == 0, element);
	if (!sh) {
		mn_fail("copy: the shader could not be made");
		return -1;
	}

	const uint64_t t0 = mn_encode_begin(cb);
	mn_pass_end(cb);
	mn_cb_ensure_cs(cb);

	const uint32_t params[8] = { (uint32_t)sa, (uint32_t)(sa >> 32), (uint32_t)da, (uint32_t)(da >> 32),
	                             (uint32_t)from_pitch, (uint32_t)to_pitch, (uint32_t)count, value };
	struct mn_ptr up = mn_pool_alloc(&cb->pool, sizeof(params), 16);
	memcpy(up.cpu, params, sizeof(params));
	struct mn_ptr ud = mn_pool_alloc(&cb->pool, pan_size(BUFFER), 64);
	mn_pack_buffer_desc(ud.cpu, up.gpu, sizeof(params));
	unsigned nr_tables = ALIGN_POT(MN_NUM_TABLES, MALI_RESOURCE_TABLE_SIZE_ALIGNMENT);
	struct mn_ptr rt = mn_pool_alloc(&cb->pool, nr_tables * pan_size(RESOURCE), 64);
	memset(rt.cpu, 0, nr_tables * pan_size(RESOURCE));
	struct pan_ptr T = { .cpu = rt.cpu, .gpu = rt.gpu };
	pan_make_resource_table(T, MN_TABLE_UBO, ud.gpu, 1);
	struct mn_ptr tp = mn_pool_alloc(&cb->pool, pan_size(LOCAL_STORAGE), 64);
	struct pan_tls_info ti = {0};
	GENX(pan_emit_tls)(&ti, tp.cpu);

	struct cs_builder *b = &cb->cs;
	cs_set_state_imm32(b, MALI_CS_SET_STATE_TYPE_SB_SEL_ENDPOINT, MN_SB_COMPUTE);
	cs_move64_to(b, cs_sr_reg64(b, COMPUTE, SRT_0), rt.gpu | nr_tables);
	cs_move64_to(b, cs_sr_reg64(b, COMPUTE, FAU_0), 0);
	cs_move64_to(b, cs_sr_reg64(b, COMPUTE, SPD_0), sh->spd_gpu);
	cs_move64_to(b, cs_sr_reg64(b, COMPUTE, TSD_0), tp.gpu);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, GLOBAL_ATTRIBUTE_OFFSET), 0);
	struct mali_compute_size_workgroup_packed wgs;
	pan_pack(&wgs, COMPUTE_SIZE_WORKGROUP, cfg) {
		cfg.workgroup_size_x = MN_COPY_GROUP;
		cfg.workgroup_size_y = cfg.workgroup_size_z = 1;
		cfg.allow_merging_workgroups = false;
	}
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, WG_SIZE), wgs.opaque[0]);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_OFFSET_X), 0);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_OFFSET_Y), 0);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_OFFSET_Z), 0);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_SIZE_X), (uint32_t)DIV_ROUND_UP(count, MN_COPY_GROUP));
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_SIZE_Y), (uint32_t)rows);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_SIZE_Z), 1);
	cs_run_compute(b, 16, MALI_TASK_AXIS_X, cs_shader_res_sel(0, 0, 0, 0));
	cs_wait_slot(b, MN_SB_COMPUTE);
	mn_cs_see_writes(b);
	cb->stat_copies++;
	mn_encode_end(cb, t0);
	return 0;
}

static int
mn_cb_move_rows(struct mn_cb *cb, struct mn_buffer *src, uint64_t from, uint64_t from_pitch,
                struct mn_buffer *dst, uint64_t to, uint64_t to_pitch, uint64_t row, uint64_t rows, uint32_t value)
{
	if (!row || !rows)
		return 0;
	if (src)
		mn_cb_mark_clean(cb, src);
	mn_cb_mark_clean(cb, dst);
	atomic_store(&dst->gpu_wrote, 1);
	return mn_cb_move_memory(cb, src ? src->bo->gpu + from : 0, from_pitch, dst->bo->gpu + to, to_pitch, row, rows, value);
}

/* a texture whose memory the GPU's row copy reads or writes: what a pass over it would have noted */
static void
mn_cb_touch_texture(struct mn_cb *cb, struct mn_texture *t, bool write)
{
	mn_cb_keep_bo(cb, t->bo);
	mn_cb_mark_sync(cb, t);
	if (t->origin == 2 && t->parent_buf)
		mn_cb_mark_clean(cb, t->parent_buf);
	if (!write)
		return;
	mn_cb_mark_busy_surface(cb, t);         /* (drawn into: the kernel moves the surface's seed at the end) */
	if (t->origin == 4)
		mn_cb_mark_shadow_wb(cb, t);
	if (t->origin == 2 && t->parent_buf)
		atomic_store(&t->parent_buf->gpu_wrote, 1);
}

/* T to the command buffer's stand-ins, which end with it: takes over the caller's reference */
static bool
mn_cb_keep_staging(struct mn_cb *cb, struct mn_texture *t)
{
	if (cb->staging_count == cb->staging_cap) {
		const unsigned cap = cb->staging_cap ? 2 * cb->staging_cap : 8;
		struct mn_texture **n = realloc(cb->staging, cap * sizeof(*n));

		if (!n)
			return false;
		cb->staging = n;
		cb->staging_cap = cap;
	}
	cb->staging[cb->staging_count++] = t;
	return true;
}

static bool
mn_compressed(const struct mn_texture *t)
{
	return t->image.props.modifier != DRM_FORMAT_MOD_LINEAR;
}

/* A compressed texture (hakios_metal_texture_set_gpu_only) has no rows: what is copied by rows goes through a linear one of W x H
 * texels, drawn from it or into it. Until 2026-12-23 those copies were refused, and what they should have filled stayed as it was */
static hakios_metal_texture *
mn_cb_staging(struct mn_cb *cb, const struct mn_texture *t, unsigned w, unsigned h)
{
	hakios_metal_texture *s = hakios_metal_texture_new((hakios_metal_device *)cb->dev, 2, t->pixel_format, w, h, 4 | 1);

	if (s && !mn_cb_keep_staging(cb, (struct mn_texture *)s)) {
		hakios_metal_texture_free(s);
		s = NULL;
	}
	if (!s)
		mn_fail("copy: no memory for %ux%u uncompressed texels", w, h);
	return s;
}

/* W x H x D texels as the bytes they are, D slices (layers, faces or planes) */
int
hakios_metal_cb_copy_texels(hakios_metal_cb *hcb, hakios_metal_texture *from, unsigned from_level, unsigned from_slice, unsigned sx, unsigned sy,
                            unsigned w, unsigned h, unsigned d, hakios_metal_texture *to, unsigned to_level, unsigned to_slice, unsigned dx, unsigned dy)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_texture *src = (struct mn_texture *)from, *dst = (struct mn_texture *)to;
	if (!cb || !src || !dst || src->magic != MN_TEX_MAGIC || dst->magic != MN_TEX_MAGIC)
		return -1;
	const struct mn_format *f = mn_find_format(src->pixel_format), *g = mn_find_format(dst->pixel_format);
	if (!f || !g || f->bytes != g->bytes || f->bw != g->bw || f->bh != g->bh) {
		mn_fail("copy: formats %u and %u are not of one size", src->pixel_format, dst->pixel_format);
		return -1;
	}
	const unsigned sw = MAX2(src->width >> from_level, 1u), sh = MAX2(src->height >> from_level, 1u);
	const unsigned dw = MAX2(dst->width >> to_level, 1u), dh = MAX2(dst->height >> to_level, 1u);
	if (sx >= sw || sy >= sh || dx >= dw || dy >= dh) {
		mn_fail("copy: (%u, %u) of %ux%u to (%u, %u) of %ux%u", sx, sy, sw, sh, dx, dy, dw, dh);
		return -1;
	}
	w = MIN2(w, MIN2(sw - sx, dw - dx));
	h = MIN2(h, MIN2(sh - sy, dh - dy));
	if (mn_compressed(src) && w && h) {
		hakios_metal_texture *s = mn_cb_staging(cb, src, w, h);
		if (!s || hakios_metal_cb_blit(hcb, from, from_level, sx, sy, w, h, s, 0, 0, 0, w, h, 0) != 0)
			return -1;
		return hakios_metal_cb_copy_texels(hcb, s, 0, 0, 0, 0, w, h, d, to, to_level, to_slice, dx, dy);
	}
	if (mn_compressed(dst) && w && h) {
		hakios_metal_texture *s = mn_cb_staging(cb, dst, w, h);
		if (!s || hakios_metal_cb_copy_texels(hcb, from, from_level, from_slice, sx, sy, w, h, d, s, 0, 0, 0, 0) != 0)
			return -1;
		return hakios_metal_cb_blit(hcb, s, 0, 0, 0, w, h, to, to_level, dx, dy, w, h, 0);
	}
	for (unsigned plane = 0; plane < (src->has_stencil && dst->has_stencil ? 2u : 1u); plane++) {
		const uint64_t row = plane ? w : (uint64_t)DIV_ROUND_UP(w, f->bw) * f->bytes;
		for (unsigned s = 0; s < d; s++) {
			uint64_t sa, da, sr, dr, si, di;
			if (!mn_texture_at(src, from_level, from_slice + s, sx, sy, plane, &sa, &sr, &si) ||
			    !mn_texture_at(dst, to_level, to_slice + s, dx, dy, plane, &da, &dr, &di)) {
				mn_fail("copy: no such level or slice (%u, %u to %u, %u)", from_level, from_slice + s, to_level, to_slice + s);
				return -1;
			}
			mn_cb_touch_texture(cb, src, false);
			mn_cb_touch_texture(cb, dst, true);
			if (mn_cb_move_memory(cb, sa, sr, da, dr, row, plane ? h : DIV_ROUND_UP(h, f->bh), 0) != 0)
				return -1;
		}
	}
	return 0;
}

/* the same between a texture and a buffer's rows, PITCH bytes apart, its images IMAGE bytes apart */
int
hakios_metal_cb_copy_texture_buffer(hakios_metal_cb *hcb, hakios_metal_texture *texture, unsigned level, unsigned slice, unsigned x, unsigned y,
                                    unsigned w, unsigned h, unsigned d, hakios_metal_buffer *buffer, uint64_t offset, uint64_t pitch,
                                    uint64_t image, int stencil, int to_texture)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_texture *t = (struct mn_texture *)texture;
	struct mn_buffer *b = (struct mn_buffer *)buffer;
	if (!cb || !t || t->magic != MN_TEX_MAGIC || !b || !b->bo)
		return -1;
	const struct mn_format *f = mn_find_format(stencil && t->has_stencil ? 253 : t->pixel_format);
	if (!f)
		return -1;
	const uint64_t row = (uint64_t)DIV_ROUND_UP(w, f->bw) * f->bytes, rows = DIV_ROUND_UP(h, f->bh);
	const uint64_t end = offset + (d ? d - 1 : 0) * image + (rows ? rows - 1 : 0) * pitch + row;
	if (!w || !h || !d || (rows > 1 && pitch < row) || end > b->length ||
	    x + w > MAX2(t->width >> level, 1u) + f->bw - 1 || y + h > MAX2(t->height >> level, 1u) + f->bh - 1) {
		mn_fail("copy: %ux%ux%u at (%u, %u) of level %u, rows of %" PRIu64 " bytes, %" PRIu64 " of the buffer's %" PRIu64, w, h, d, x, y, level,
		        pitch, end, (uint64_t)b->length);
		return -1;
	}
	if (mn_compressed(t) && level == 0 && slice == 0 && d == 1) {
		hakios_metal_texture *s = mn_cb_staging(cb, t, w, h);
		if (!s || (!to_texture && hakios_metal_cb_blit(hcb, texture, 0, x, y, w, h, s, 0, 0, 0, w, h, 0) != 0) ||
		    hakios_metal_cb_copy_texture_buffer(hcb, s, 0, 0, 0, 0, w, h, 1, buffer, offset, pitch, image, 0, to_texture) != 0)
			return -1;
		return to_texture ? hakios_metal_cb_blit(hcb, s, 0, 0, 0, w, h, texture, 0, x, y, w, h, 0) : 0;
	}
	for (unsigned s = 0; s < d; s++) {
		uint64_t at, tr, ti;
		if (!mn_texture_at(t, level, slice + s, x, y, stencil, &at, &tr, &ti)) {
			mn_fail("copy: no level %u, slice %u, or more than one sample", level, slice + s);
			return -1;
		}
		const uint64_t ba = b->bo->gpu + offset + s * image;
		mn_cb_touch_texture(cb, t, to_texture);
		mn_cb_mark_clean(cb, b);
		if (!to_texture)
			atomic_store(&b->gpu_wrote, 1);
		if (mn_cb_move_memory(cb, to_texture ? ba : at, to_texture ? pitch : tr, to_texture ? at : ba, to_texture ? tr : pitch, row, rows, 0) != 0)
			return -1;
	}
	return 0;
}

int
hakios_metal_cb_copy_rows(hakios_metal_cb *hcb, hakios_metal_buffer *from, uint64_t from_off, uint64_t from_pitch,
                          hakios_metal_buffer *to, uint64_t to_off, uint64_t to_pitch, uint64_t row, uint64_t rows)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_buffer *src = (struct mn_buffer *)from;
	struct mn_buffer *dst = (struct mn_buffer *)to;
	if (!cb || !src || !dst) return -1;
	if (!row || !rows) return 0;
	if (from_off + (rows - 1) * from_pitch + row > src->length || to_off + (rows - 1) * to_pitch + row > dst->length) {
		mn_fail("copy: outside its buffers");
		return -1;
	}
	return mn_cb_move_rows(cb, src, from_off, from_pitch, dst, to_off, to_pitch, row, rows, 0);
}

int
hakios_metal_cb_copy(hakios_metal_cb *hcb, hakios_metal_buffer *from, uint64_t from_off,
                     hakios_metal_buffer *to, uint64_t to_off, uint64_t length)
{
	return hakios_metal_cb_copy_rows(hcb, from, from_off, 0, to, to_off, 0, length, 1);
}

int
hakios_metal_cb_fill(hakios_metal_cb *hcb, hakios_metal_buffer *buf, uint64_t off, uint64_t len, uint8_t val)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_buffer *b = (struct mn_buffer *)buf;
	if (!cb || !b || off + len > b->length) return -1;
	return mn_cb_move_rows(cb, NULL, 0, 0, b, off, 0, len, 1, val * 0x01010101u);
}

static void mn_cb_release(struct mn_cb *cb);

/* a drawing that reads two planes as one picture */
struct mn_ycc {
	struct mn_internal_shader *fs;
	struct mn_texture *chroma;
	uint32_t ubo[16];
};

static int
mn_cb_blit_affine(struct mn_cb *cb, struct mn_texture *src, unsigned from_level, unsigned from_slice, float deep,
                  struct mn_texture *dst, unsigned to_level, unsigned to_slice,
                  unsigned dx, unsigned dy, unsigned dw, unsigned dh,
                  float u0, float v0, float du_dx, float dv_dx, float du_dy, float dv_dy,
                  int linear, const struct mn_ycc *ycc)
{
	struct mn_device *dev = cb->dev;
	/* (a shader that goes by the pixel's place, and takes nothing from the vertices) */
	bool is_ms = ycc || (src->samples > 1);
	/* DEEP: how far down a 3D texture's level, 0 to 1 (its two nearest planes averaged); negative: slice FROM_SLICE */
	struct mn_internal_shader *fs = ycc ? ycc->fs : is_ms ? &dev->blit_fs_ms : deep >= 0 ? &dev->blit_fs_3d : &dev->blit_fs_rgba;
	if (!dev->blit_vs.valid || !fs->valid)
		return -1;

	unsigned dw_lvl = MAX2(dst->width >> to_level, 1u);
	unsigned dh_lvl = MAX2(dst->height >> to_level, 1u);
	struct hakios_metal_render_pass rp = {0};
	rp.color0 = (hakios_metal_texture *)dst;
	rp.color0_level = to_level;
	rp.color0_slice = to_slice;
	rp.load_action = (dx == 0 && dy == 0 && dw == dw_lvl && dh == dh_lvl) ? 0 : 1;
	rp.store_action = 1;
	if (!mn_pass_begin(cb, &rp, true))
		return -1;

	struct mn_cb_pass_state *ps = &cb->pass;
	struct cs_builder *b = &cb->cs;
	cs_set_state_imm32(b, MALI_CS_SET_STATE_TYPE_SB_SEL_ENDPOINT, MN_SB_RENDER);
	cs_vt_start(b, cs_now());

	/* one level of one slice as a 2D texture, one level of all planes, or the texture as it is */
	const bool one = !is_ms && (deep >= 0 || from_slice != 0 || (src->type != 2 && src->type != 4));

	/* UBO 0: float4 dst_rect, float4(u0, v0, du_dx, dv_dx), float4(du_dy, dv_dy, from_level, 0) */
	float ubo_data[12] = {
		(float)dx, (float)dy, (float)dw, (float)dh,
		u0, v0, du_dx, dv_dx,
		du_dy, dv_dy, one ? 0.0f : (float)from_level, MAX2(deep, 0.0f),
	};
	struct mn_ptr ubo_p = mn_pool_alloc(&cb->pool, 48, 16);
	memcpy(ubo_p.cpu, ubo_data, 48);
	struct mn_ptr ubo_desc = mn_pool_alloc(&cb->pool, pan_size(BUFFER), 64);
	mn_pack_buffer_desc(ubo_desc.cpu, ubo_p.gpu, 48);

	unsigned nr_tables = ALIGN_POT(MN_NUM_TABLES, MALI_RESOURCE_TABLE_SIZE_ALIGNMENT);
	struct mn_ptr vs_rt = mn_pool_alloc(&cb->pool, nr_tables * pan_size(RESOURCE), 64);
	memset(vs_rt.cpu, 0, nr_tables * pan_size(RESOURCE));
	struct pan_ptr VT = { .cpu = vs_rt.cpu, .gpu = vs_rt.gpu };
	pan_make_resource_table(VT, MN_TABLE_UBO, ubo_desc.gpu, 1);

	/* Sampler for blit */
	struct mn_ptr sp = mn_pool_alloc(&cb->pool, pan_size(SAMPLER), 64);
	pan_cast_and_pack(sp.cpu, SAMPLER, cfg) {
		cfg.magnify_nearest = !linear;
		cfg.minify_nearest = !linear;
		cfg.mipmap_mode = MALI_MIPMAP_MODE_NEAREST;
		cfg.minimum_lod = 0;
		cfg.maximum_lod = 32 * 256;
		cfg.normalized_coordinates = true;
		cfg.wrap_mode_s = MALI_WRAP_MODE_CLAMP_TO_EDGE;
		cfg.wrap_mode_t = MALI_WRAP_MODE_CLAMP_TO_EDGE;
		cfg.wrap_mode_r = MALI_WRAP_MODE_CLAMP_TO_EDGE;
	}
	mn_cb_mark_sync(cb, src);
	mn_texture_bake_desc(src);
	mn_cb_keep_bo(cb, src->bo);

	struct mn_ptr fs_rt = mn_pool_alloc(&cb->pool, nr_tables * pan_size(RESOURCE), 64);
	memset(fs_rt.cpu, 0, nr_tables * pan_size(RESOURCE));
	struct pan_ptr FT = { .cpu = fs_rt.cpu, .gpu = fs_rt.gpu };
	if (!is_ms && dev->blit_fs_vary_cnt)
		pan_make_resource_table(FT, MN_TABLE_ATTRIBUTE, dev->blit_fs_vary_gpu, dev->blit_fs_vary_cnt);
	uint64_t desc_gpu = src->desc_gpu;
	if (one) {
		struct mn_ptr dp = mn_pool_alloc(&cb->pool, pan_size(TEXTURE), 64);
		struct pan_image_view v = src->iview;
		v.first_level = v.last_level = src->base_level + from_level;
		if (deep < 0) {
			v.first_layer_or_z_slice = v.last_layer_or_z_slice = src->base_slice + from_slice;
			mn_cb_flat_desc(cb, NULL, &v, dp.cpu);
		} else {
			struct mali_texture_packed all;
			v.first_layer_or_z_slice = 0;
			v.last_layer_or_z_slice = MAX2(src->depth >> from_level, 1u) - 1;
			const unsigned sz = GENX(pan_texture_estimate_payload_size)(&v);
			struct mn_ptr pay = sz ? mn_pool_alloc(&cb->pool, sz, 64) : (struct mn_ptr){ NULL, 0 };
			struct pan_ptr pp = { .cpu = pay.cpu, .gpu = pay.gpu };
			GENX(pan_sampled_texture_emit)(&v, &all, &pp);
			memcpy(dp.cpu, &all, pan_size(TEXTURE));
		}
		desc_gpu = dp.gpu;
	}
	if (ycc) {
		struct mn_texture *planes[2] = { src, ycc->chroma };
		struct mn_ptr two = mn_pool_alloc(&cb->pool, 2 * pan_size(TEXTURE), 64);
		mn_cb_mark_sync(cb, ycc->chroma);
		mn_texture_bake_desc(ycc->chroma);
		mn_cb_keep_bo(cb, ycc->chroma->bo);
		for (unsigned i = 0; i < 2; i++) {
			struct pan_image_view v = planes[i]->iview;
			mn_cb_flat_desc(cb, NULL, &v, (uint8_t *)two.cpu + i * pan_size(TEXTURE));
		}
		desc_gpu = two.gpu;
		struct mn_ptr how = mn_pool_alloc(&cb->pool, sizeof(ycc->ubo), 16);
		memcpy(how.cpu, ycc->ubo, sizeof(ycc->ubo));
		struct mn_ptr hd = mn_pool_alloc(&cb->pool, pan_size(BUFFER), 64);
		mn_pack_buffer_desc(hd.cpu, how.gpu, sizeof(ycc->ubo));
		pan_make_resource_table(FT, MN_TABLE_UBO, hd.gpu, 1);
	}
	pan_make_resource_table(FT, MN_TABLE_TEXTURE, desc_gpu, ycc ? 2 : 1);
	pan_make_resource_table(FT, MN_TABLE_SAMPLER, sp.gpu, 1);

	/* Opaque replace blend + always ZSD + TLS */
	struct mn_ptr bp = mn_pool_alloc(&cb->pool, pan_size(BLEND), 64);
	pan_cast_and_pack(bp.cpu, BLEND, cfg) {
		cfg.enable = true;
		cfg.srgb = util_format_is_srgb(dst->pipe_fmt);
		cfg.round_to_fb_precision = true;
		cfg.internal.mode = MALI_BLEND_MODE_OPAQUE;
		cfg.internal.fixed_function.num_comps = 4;
		cfg.internal.fixed_function.conversion.memory_format =
			GENX(pan_dithered_format_from_pipe_format)(dst->pipe_fmt, false);
		cfg.internal.fixed_function.rt = 0;
		cfg.equation.color_mask = 0xf;
		cfg.equation.rgb.a = MALI_BLEND_OPERAND_A_SRC;
		cfg.equation.rgb.b = MALI_BLEND_OPERAND_B_SRC;
		cfg.equation.rgb.c = MALI_BLEND_OPERAND_C_ZERO;
		cfg.equation.alpha.a = MALI_BLEND_OPERAND_A_SRC;
		cfg.equation.alpha.b = MALI_BLEND_OPERAND_B_SRC;
		cfg.equation.alpha.c = MALI_BLEND_OPERAND_C_ZERO;
	}
	struct mn_ptr zp = mn_pool_alloc(&cb->pool, pan_size(DEPTH_STENCIL), 64);
	pan_cast_and_pack(zp.cpu, DEPTH_STENCIL, cfg) {
		cfg.depth_function = MALI_FUNC_ALWAYS;
		cfg.depth_source = MALI_DEPTH_SOURCE_FIXED_FUNCTION;
		cfg.depth_clamp_mode = MALI_DEPTH_CLAMP_MODE_0_1;
		cfg.front_compare_function = MALI_FUNC_ALWAYS;
		cfg.back_compare_function = MALI_FUNC_ALWAYS;
	}
	struct mn_ptr tlsp = mn_pool_alloc(&cb->pool, pan_size(LOCAL_STORAGE), 64);
	struct pan_tls_info ti = {0};
	GENX(pan_emit_tls)(&ti, tlsp.cpu);

	bool secondary = !is_ms && dev->blit_vs.info.vs.secondary_enable && dev->blit_vs.vary_spd_gpu != 0;
	cs_move64_to(b, cs_sr_reg64(b, IDVS, VERTEX_SRT), vs_rt.gpu | nr_tables);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, VERTEX_FAU), 0);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, VERTEX_POS_SPD), dev->blit_vs.spd_gpu);
	if (secondary)
		cs_move64_to(b, cs_sr_reg64(b, IDVS, VERTEX_VARY_SPD), dev->blit_vs.vary_spd_gpu);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, FRAGMENT_SRT), fs_rt.gpu | nr_tables);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, FRAGMENT_FAU), 0);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, FRAGMENT_SPD), fs->spd_gpu);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, TSD_0), tlsp.gpu);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, TILER_CTX), ps->tiler_gpu);
	cs_move32_to(b, cs_sr_reg32(b, IDVS, GLOBAL_ATTRIBUTE_OFFSET), 0);
	cs_move32_to(b, cs_sr_reg32(b, IDVS, INSTANCE_OFFSET), 0);
	cs_move32_to(b, cs_sr_reg32(b, IDVS, DCD2), 0);
	cs_move32_to(b, cs_sr_reg32(b, IDVS, VARY_SIZE),
	             secondary ? dev->blit_vs.info.varyings.formats.generic_size_B : 0);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, BLEND_DESC), bp.gpu | 1);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, ZSD), zp.gpu);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, OQ), 0);

	struct mali_scissor_packed sc;
	pan_pack(&sc, SCISSOR, cfg) {
		cfg.scissor_minimum_x = dx;
		cfg.scissor_minimum_y = dy;
		cfg.scissor_maximum_x = dx + dw - 1;
		cfg.scissor_maximum_y = dy + dh - 1;
	}
	uint64_t sc64 = 0; memcpy(&sc64, &sc, 8);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, SCISSOR_BOX), sc64);
	cs_move32_to(b, cs_sr_reg32(b, IDVS, LOW_DEPTH_CLAMP), fui(0.0f));
	cs_move32_to(b, cs_sr_reg32(b, IDVS, HIGH_DEPTH_CLAMP), fui(1.0f));

	struct mali_primitive_flags_packed pf;
	pan_pack(&pf, PRIMITIVE_FLAGS, cfg) {
		cfg.low_depth_cull = true; cfg.high_depth_cull = true;
		cfg.position_fifo_format = MALI_FIFO_FORMAT_BASIC;
	}
	cs_move32_to(b, cs_sr_reg32(b, IDVS, TILER_FLAGS), pf.opaque[0]);
	struct mali_dcd_flags_0_packed d0;
	pan_pack(&d0, DCD_FLAGS_0, cfg) {
		cfg.pixel_kill_operation = MALI_PIXEL_KILL_FORCE_EARLY;
		cfg.zs_update_operation = MALI_PIXEL_KILL_FORCE_EARLY;
		cfg.allow_forward_pixel_to_kill = true;
		cfg.allow_forward_pixel_to_be_killed = true;
		cfg.overdraw_alpha0 = true; cfg.overdraw_alpha1 = true;
	}
	struct mali_dcd_flags_1_packed d1;
	pan_pack(&d1, DCD_FLAGS_1, cfg) { cfg.sample_mask = 0xffff; cfg.render_target_mask = 0x1; }
	cs_move32_to(b, cs_sr_reg32(b, IDVS, DCD0), d0.opaque[0]);
	cs_move32_to(b, cs_sr_reg32(b, IDVS, DCD1), d1.opaque[0]);
	struct mali_primitive_size_packed psize;
	pan_pack(&psize, PRIMITIVE_SIZE, cfg) { cfg.fixed_sized = 1.0f; }
	uint64_t ps64 = 0; memcpy(&ps64, &psize, 8);
	cs_move64_to(b, cs_sr_reg64(b, IDVS, PRIMITIVE_SIZE), ps64);

	cs_move32_to(b, cs_sr_reg32(b, IDVS, INDEX_COUNT), 4);
	cs_move32_to(b, cs_sr_reg32(b, IDVS, INSTANCE_COUNT), 1);
	cs_move32_to(b, cs_sr_reg32(b, IDVS, INDEX_OFFSET), 0);
	cs_move32_to(b, cs_sr_reg32(b, IDVS, VERTEX_OFFSET), 0);
	cs_move32_to(b, cs_sr_reg32(b, IDVS, INDEX_BUFFER_SIZE), 0);

	struct mali_primitive_flags_packed fov;
	pan_pack_nodefaults(&fov, PRIMITIVE_FLAGS, cfg) {
		cfg.draw_mode = MALI_DRAW_MODE_TRIANGLE_STRIP;
		cfg.index_type = MALI_INDEX_TYPE_NONE;
		cfg.secondary_shader = secondary;
	}
	cs_run_idvs(b, fov.opaque[0], true,
	            cs_shader_res_sel(0, 0, 1, 0),
	            cs_shader_res_sel(2, 2, 2, 0), cs_undef());
	ps->draw_count = 1;
	mn_pass_end(cb);
	cb->stat_copies++;
	return 0;
}

int
hakios_metal_cb_blit(hakios_metal_cb *cb, hakios_metal_texture *from, unsigned from_level,
                     unsigned sx, unsigned sy, unsigned sw, unsigned sh,
                     hakios_metal_texture *to, unsigned to_level,
                     unsigned dx, unsigned dy, unsigned dw, unsigned dh, int linear)
{
	return hakios_metal_cb_blit_slice(cb, from, from_level, 0, sx, sy, sw, sh, to, to_level, 0, dx, dy, dw, dh, linear);
}

int
hakios_metal_cb_blit_slice(hakios_metal_cb *hcb, hakios_metal_texture *from, unsigned from_level, unsigned from_slice,
                     unsigned sx, unsigned sy, unsigned sw, unsigned sh,
                     hakios_metal_texture *to, unsigned to_level, unsigned to_slice,
                     unsigned dx, unsigned dy, unsigned dw, unsigned dh, int linear)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_texture *src = (struct mn_texture *)from;
	struct mn_texture *dst = (struct mn_texture *)to;
	if (!cb || !src || !dst || src->magic != MN_TEX_MAGIC || dst->magic != MN_TEX_MAGIC)
		return -1;
	mn_pass_end(cb);
	unsigned sw_lvl = MAX2(src->width >> from_level, 1u);
	unsigned sh_lvl = MAX2(src->height >> from_level, 1u);
	return mn_cb_blit_affine(cb, src, from_level, from_slice, -1, dst, to_level, to_slice, dx, dy, dw, dh,
	                         (float)sx / (float)sw_lvl, (float)sy / (float)sh_lvl,
	                         (float)sw / (float)sw_lvl, 0.0f,
	                         0.0f, (float)sh / (float)sh_lvl, linear, NULL);
}

int
hakios_metal_cb_blit_rotated(hakios_metal_cb *hcb, hakios_metal_texture *from, hakios_metal_texture *to, unsigned rot)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_texture *src = (struct mn_texture *)from;
	struct mn_texture *dst = (struct mn_texture *)to;
	if (!cb || !src || !dst || src->magic != MN_TEX_MAGIC || dst->magic != MN_TEX_MAGIC)
		return -1;
	mn_pass_end(cb);
	float u0 = 0, v0 = 0, dux = 1, dvx = 0, duy = 0, dvy = 1;
	switch (rot) {
	case 1: u0 = 0; v0 = 1; dux = 0;  dvx = -1; duy = 1;  dvy = 0;  break;
	case 2: u0 = 1; v0 = 1; dux = -1; dvx = 0;  duy = 0;  dvy = -1; break;
	case 3: u0 = 1; v0 = 0; dux = 0;  dvx = 1;  duy = -1; dvy = 0;  break;
	case 4: u0 = 1; v0 = 0; dux = -1; dvx = 0;  duy = 0;  dvy = 1;  break;
	case 5: u0 = 0; v0 = 1; dux = 1;  dvx = 0;  duy = 0;  dvy = -1; break;
	default: break;
	}
	return mn_cb_blit_affine(cb, src, 0, 0, -1, dst, 0, 0, 0, 0, dst->width, dst->height,
	                         u0, v0, dux, dvx, duy, dvy, 0, NULL);
}

/* A two-plane picture into TO, on the queue at once: what is committed to it afterwards sees TO as the picture is now. ROWS: 3x4,
 * from the samples as the planes' formats read them (Y, Cb, Cr, 1) to RGB. Its fence, or 0 */
uint32_t
hakios_metal_queue_ycbcr(hakios_metal_queue *hq, hakios_metal_texture *luma, hakios_metal_texture *chroma, unsigned chroma_w, unsigned chroma_h,
                         int packed, const float *rows, hakios_metal_texture *to)
{
	struct mn_queue *q = (struct mn_queue *)hq;
	struct mn_texture *y = (struct mn_texture *)luma, *c = (struct mn_texture *)chroma, *dst = (struct mn_texture *)to;
	if (!q || !y || !c || !dst || y->magic != MN_TEX_MAGIC || c->magic != MN_TEX_MAGIC || dst->magic != MN_TEX_MAGIC || !chroma_w || !chroma_h)
		return 0;
	struct mn_ycc ycc = { .fs = mn_get_ycc_fs(q->dev, packed != 0), .chroma = c };
	if (!ycc.fs)
		return 0;
	memcpy(ycc.ubo, rows, 12 * sizeof(float));
	ycc.ubo[12] = chroma_w - 1;
	ycc.ubo[13] = chroma_h - 1;
	hakios_metal_cb *hcb = hakios_metal_cb_new(hq);
	uint32_t fence = 0;
	if (hcb && mn_cb_blit_affine((struct mn_cb *)hcb, y, 0, 0, -1, dst, 0, 0, 0, 0, dst->width, dst->height, 0, 0, 1, 0, 0, 1, 0, &ycc) == 0) {
		hakios_metal_cb_commit(hcb, NULL, NULL);
		fence = hakios_metal_cb_fence(hcb);
	}
	/* (hakios_metal_cb_free would wait for the GPU; the queue's own thread holds it until it is done) */
	if (hcb)
		mn_cb_release((struct mn_cb *)hcb);
	return fence;
}

int
hakios_metal_cb_generate_mipmaps(hakios_metal_cb *cb, hakios_metal_texture *texture)
{
	struct mn_texture *t = (struct mn_texture *)texture;
	if (!cb || !t || t->magic != MN_TEX_MAGIC || t->levels <= 1)
		return 0;
	for (unsigned l = 1; l < t->levels; l++) {
		unsigned sw = MAX2(t->width >> (l - 1), 1u);
		unsigned sh = MAX2(t->height >> (l - 1), 1u);
		unsigned dw = MAX2(t->width >> l, 1u);
		unsigned dh = MAX2(t->height >> l, 1u);
		const bool deep = t->type == 7;
		const unsigned slices = deep ? MAX2(t->depth >> l, 1u) : MAX2(t->depth, 1u);
		for (unsigned s = 0; s < slices; s++) {
			if (!deep) {
				if (hakios_metal_cb_blit_slice(cb, texture, l - 1, s, 0, 0, sw, sh, texture, l, s, 0, 0, dw, dh, 1) != 0)
					return -1;
				continue;
			}
			mn_pass_end((struct mn_cb *)cb);
			if (mn_cb_blit_affine((struct mn_cb *)cb, t, l - 1, 0, ((float)s + 0.5f) / (float)slices, t, l, s, 0, 0, dw, dh,
			                      0, 0, 1, 0, 0, 1, 1, NULL) != 0)
				return -1;
		}
	}
	return 0;
}

/* ---------- Compute Dispatch (direct CSF RUN_COMPUTE) ---------- */
/* The part of a grid one job runs: where it starts, and the whole grid it is a part of */
struct mn_grid_part {
	unsigned thread_base[3], group_base[3];
	unsigned all_groups[3], all_threads[3];
};

static int
mn_dispatch_part(hakios_metal_cb *hcb, hakios_metal_kernel *hk, const struct mn_grid_part *part,
                          const unsigned groups[3], const unsigned threads[3],
                          hakios_metal_buffer *const *bufs, const uint64_t *offs, unsigned nbuf,
                          hakios_metal_texture *const *texs, unsigned ntex,
                          hakios_metal_sampler *const *samps, unsigned nsamp)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_kernel *k = (struct mn_kernel *)hk;
	if (!cb || !k || !k->cs || !groups || !threads) return -1;
	if (!groups[0] || !groups[1] || !groups[2]) return 0;

	const uint64_t t0 = mn_encode_begin(cb);
	mn_pass_end(cb);
	mn_cb_ensure_cs(cb);

	struct cs_builder *b = &cb->cs;
	struct mn_draw_sysval_ctx sv = {
		.num_wg = { part->all_groups[0], part->all_groups[1], part->all_groups[2] },
		.wg_size = { threads[0], threads[1], threads[2] },
		.thread_base = { part->thread_base[0], part->thread_base[1], part->thread_base[2] },
		.group_base = { part->group_base[0], part->group_base[1], part->group_base[2] },
		.grid = { part->all_threads[0], part->all_threads[1], part->all_threads[2] },
		.bufs = bufs, .offs = offs, .nbuf = nbuf,
		.texs = texs, .ntex = ntex,
	};
	uint64_t srt = 0, fau = 0;
	mn_emit_stage_bindings(cb, k->cs, NULL, bufs, offs, nbuf, texs, ntex, samps, nsamp, &sv, &srt, &fau);

	uint32_t wls_size = k->cs->pan_info.wls_size;
	if (k->cs->air_info.has_threadgroup_arg) {
		unsigned at = k->cs->air_info.threadgroup_arg_base;
		unsigned args = MAX2(k->cs->air_info.num_threadgroup_args, 1u);
		for (unsigned i = 0; i < args && i < 8; i++)
			at += (cb->tg_len[i] + 15u) / 16u * 16u;
		if (at > wls_size) wls_size = at;
	}
	uint64_t tsd_gpu = k->cs->tls_gpu;
	if (wls_size > 0) {
		struct mn_device *dev = cb->dev;
		struct pan_compute_dim ldim = { threads[0], threads[1], threads[2] };
		struct pan_compute_dim gdim = { groups[0], groups[1], groups[2] };
		unsigned cores = pan_query_core_id_range(&dev->kdev->props);
		if (!cores) cores = 16;
		struct pan_tls_info tinfo = {0};
		if (k->cs->pan_info.tls_size && dev->tls_bo) {
			tinfo.tls.size = k->cs->pan_info.tls_size;
			tinfo.tls.ptr = dev->tls_bo->gpu;
		}
		tinfo.wls.size = wls_size;
		tinfo.wls.instances = pan_calc_wls_instances(&ldim, &dev->kdev->props, &gdim);
		unsigned total_wls = pan_calc_total_wls_size(tinfo.wls.size, tinfo.wls.instances, cores);
		size_t alloc_sz = ALIGN_POT(total_wls, dev->page_size);
		pthread_mutex_lock(&dev->static_lock);
		if (!dev->wls_bo || dev->wls_bo_bytes < alloc_sz) {
			struct mn_bo *wbo = mn_bo_alloc(dev, alloc_sz, PAN_KMOD_BO_FLAG_NO_MMAP, false);
			if (wbo) {
				dev->wls_bo = wbo;
				dev->wls_bo_bytes = wbo->size;
			}
		}
		if (dev->wls_bo) {
			tinfo.wls.ptr = dev->wls_bo->gpu;
			mn_cb_keep_bo(cb, dev->wls_bo);
		}
		pthread_mutex_unlock(&dev->static_lock);
		struct mn_ptr tp = mn_pool_alloc(&cb->pool, pan_size(LOCAL_STORAGE), 64);
		GENX(pan_emit_tls)(&tinfo, tp.cpu);
		tsd_gpu = tp.gpu;
	}

	cs_set_state_imm32(b, MALI_CS_SET_STATE_TYPE_SB_SEL_ENDPOINT, MN_SB_COMPUTE);
	cs_move64_to(b, cs_sr_reg64(b, COMPUTE, SRT_0), srt);
	cs_move64_to(b, cs_sr_reg64(b, COMPUTE, FAU_0), fau);
	cs_move64_to(b, cs_sr_reg64(b, COMPUTE, SPD_0), k->cs->spd_gpu);
	cs_move64_to(b, cs_sr_reg64(b, COMPUTE, TSD_0), tsd_gpu);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, GLOBAL_ATTRIBUTE_OFFSET), 0);

	struct mali_compute_size_workgroup_packed wgs;
	pan_pack(&wgs, COMPUTE_SIZE_WORKGROUP, cfg) {
		cfg.workgroup_size_x = threads[0];
		cfg.workgroup_size_y = threads[1];
		cfg.workgroup_size_z = threads[2];
		cfg.allow_merging_workgroups = false;
	}
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, WG_SIZE), wgs.opaque[0]);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_OFFSET_X), 0);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_OFFSET_Y), 0);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_OFFSET_Z), 0);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_SIZE_X), groups[0]);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_SIZE_Y), groups[1]);
	cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_SIZE_Z), groups[2]);

	cs_run_compute(b, 16, MALI_TASK_AXIS_X, cs_shader_res_sel(0, 0, 0, 0));
	cs_wait_slot(b, MN_SB_COMPUTE);
	mn_cs_see_writes(b);

	cb->stat_dispatches++;
	mn_encode_end(cb, t0);
	return 0;
}

int
hakios_metal_cb_dispatch2(hakios_metal_cb *cb, hakios_metal_kernel *k,
                          const unsigned groups[3], const unsigned threads[3],
                          hakios_metal_buffer *const *bufs, const uint64_t *offs, unsigned nbuf,
                          hakios_metal_texture *const *texs, unsigned ntex,
                          hakios_metal_sampler *const *samps, unsigned nsamp)
{
	if (!groups || !threads) return -1;
	struct mn_grid_part part = {
		.all_groups = { groups[0], groups[1], groups[2] },
		.all_threads = { groups[0] * threads[0], groups[1] * threads[1], groups[2] * threads[2] },
	};
	return mn_dispatch_part(cb, k, &part, groups, threads, bufs, offs, nbuf, texs, ntex, samps, nsamp);
}

/* GRID threads in threadgroups of THREADS: the groups at the end of an axis the size does not divide are smaller. One job
 * has one group size, so each axis is cut into its whole groups and its last, and every combination that is not empty is
 * a job; the kernel sees the grid it was given (mn_lower_grid_base) and its own group's size in threads_per_threadgroup. */
int
hakios_metal_cb_dispatch_threads(hakios_metal_cb *cb, hakios_metal_kernel *k,
                                 const unsigned grid[3], const unsigned threads[3],
                                 hakios_metal_buffer *const *bufs, const uint64_t *offs, unsigned nbuf,
                                 hakios_metal_texture *const *texs, unsigned ntex,
                                 hakios_metal_sampler *const *samps, unsigned nsamp)
{
	if (!grid || !threads || !threads[0] || !threads[1] || !threads[2]) return -1;
	struct mn_grid_part part = {
		.all_groups = { DIV_ROUND_UP(grid[0], threads[0]), DIV_ROUND_UP(grid[1], threads[1]),
		                DIV_ROUND_UP(grid[2], threads[2]) },
		.all_threads = { grid[0], grid[1], grid[2] },
	};
	for (unsigned cut = 0; cut < 8; cut++) {
		unsigned groups[3], size[3];
		for (unsigned a = 0; a < 3; a++) {
			const unsigned whole = grid[a] / threads[a], rest = grid[a] % threads[a];
			const bool last = (cut >> a) & 1;
			groups[a] = last ? (rest != 0) : whole;
			size[a] = last ? rest : threads[a];
			part.group_base[a] = last ? whole : 0;
			part.thread_base[a] = last ? whole * threads[a] : 0;
		}
		if (!groups[0] || !groups[1] || !groups[2])
			continue;
		if (mn_dispatch_part(cb, k, &part, groups, size, bufs, offs, nbuf, texs, ntex, samps, nsamp) != 0)
			return -1;
	}
	return 0;
}

int hakios_metal_cb_dispatch(hakios_metal_cb *cb, hakios_metal_kernel *k,
                             const unsigned g[3], const unsigned t[3],
                             hakios_metal_buffer *const *b, const uint64_t *o, unsigned n)
{
	return hakios_metal_cb_dispatch2(cb, k, g, t, b, o, n, NULL, 0, NULL, 0);
}

int hakios_metal_cb_dispatch_indirect(hakios_metal_cb *hcb, hakios_metal_kernel *hk,
                                      hakios_metal_buffer *args, uint64_t off, const unsigned threads[3],
                                      hakios_metal_buffer *const *bufs, const uint64_t *offs, unsigned nbuf,
                                      hakios_metal_texture *const *texs, unsigned ntex,
                                      hakios_metal_sampler *const *samps, unsigned nsamp)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_kernel *k = (struct mn_kernel *)hk;
	struct mn_buffer *ab = (struct mn_buffer *)args;
	if (!cb || !k || !k->cs || !ab || !threads || off + 12 > ab->length) return -1;

	/* Fast path: GPU-side indirect compute dispatch when no dynamic WLS sizing needed */
	uint32_t wls_size = k->cs->pan_info.wls_size;
	if (wls_size == 0 && !k->cs->air_info.has_threadgroup_arg) {
		const uint64_t t0 = mn_encode_begin(cb);
		mn_pass_end(cb);
		mn_cb_ensure_cs(cb);
		mn_cb_mark_clean(cb, ab);
		struct cs_builder *b = &cb->cs;
		struct mn_draw_sysval_ctx sv = {
			.num_wg = { 1, 1, 1 },
			.wg_size = { threads[0], threads[1], threads[2] },
			.grid = { threads[0], threads[1], threads[2] },
			.bufs = bufs, .offs = offs, .nbuf = nbuf,
			.texs = texs, .ntex = ntex,
		};
		uint64_t srt = 0, fau = 0;
		mn_emit_stage_bindings(cb, k->cs, NULL, bufs, offs, nbuf, texs, ntex, samps, nsamp, &sv, &srt, &fau);
		cs_set_state_imm32(b, MALI_CS_SET_STATE_TYPE_SB_SEL_ENDPOINT, MN_SB_COMPUTE);
		cs_move64_to(b, cs_sr_reg64(b, COMPUTE, SRT_0), srt);
		cs_move64_to(b, cs_sr_reg64(b, COMPUTE, FAU_0), fau);
		cs_move64_to(b, cs_sr_reg64(b, COMPUTE, SPD_0), k->cs->spd_gpu);
		cs_move64_to(b, cs_sr_reg64(b, COMPUTE, TSD_0), k->cs->tls_gpu);
		cs_move32_to(b, cs_sr_reg32(b, COMPUTE, GLOBAL_ATTRIBUTE_OFFSET), 0);
		struct mali_compute_size_workgroup_packed wgs;
		pan_pack(&wgs, COMPUTE_SIZE_WORKGROUP, cfg) {
			cfg.workgroup_size_x = threads[0];
			cfg.workgroup_size_y = threads[1];
			cfg.workgroup_size_z = threads[2];
			cfg.allow_merging_workgroups = false;
		}
		cs_move32_to(b, cs_sr_reg32(b, COMPUTE, WG_SIZE), wgs.opaque[0]);
		cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_OFFSET_X), 0);
		cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_OFFSET_Y), 0);
		cs_move32_to(b, cs_sr_reg32(b, COMPUTE, JOB_OFFSET_Z), 0);
		cs_move64_to(b, cs_reg64(b, 86), ab->bo->gpu + off);
		cs_load_to(b, cs_sr_reg_tuple(b, COMPUTE, JOB_SIZE_X, 3), cs_reg64(b, 86), 0x7, 0);
		cs_wait_slot(b, MN_SB_LS);
		cs_run_compute(b, 16, MALI_TASK_AXIS_X, cs_shader_res_sel(0, 0, 0, 0));
		cs_wait_slot(b, MN_SB_COMPUTE);
		mn_cs_see_writes(b);
		cb->stat_dispatches++;
		mn_encode_end(cb, t0);
		return 0;
	}
	const uint32_t *g = (const uint32_t *)((const uint8_t *)(ab->client ? ab->client : ab->bo->cpu) + off);
	return hakios_metal_cb_dispatch2(hcb, hk, g, threads, bufs, offs, nbuf, texs, ntex, samps, nsamp);
}

/* ---------- Queue & Completion Worker ---------- */
static void mn_queue_destroy(struct mn_queue *q);
static void mn_cb_release(struct mn_cb *cb);

/* CB's entry at the ring's end (submit_lock held); the GPU sees it with the insert pointer (mn_ring_kick) */
static void
mn_ring_put(struct mn_queue *q, struct mn_cb *cb)
{
	const uint32_t ring_sz = 64 * 1024;
	uint32_t roff = (uint32_t)(q->ring_insert & (ring_sz - 1));
	if (roff + 256 > ring_sz) {
		memset((uint8_t *)q->ring_bo->cpu + roff, 0, ring_sz - roff);
		q->ring_insert += ring_sz - roff;
		roff = 0;
	}
	cb->ring_at = q->ring_insert;
	uint8_t *entry = (uint8_t *)q->ring_bo->cpu + roff;
	struct cs_buffer rbuf = {
		.cpu = (uint64_t *)entry,
		.gpu = q->ring_bo->gpu + roff,
		.capacity = 256 / sizeof(uint64_t),
	};
	struct cs_builder_conf rconf = {
		.nr_registers = 96,
		.nr_kernel_registers = 0,
		.alloc_buffer = mn_ring_alloc_fail,
	};
	struct cs_builder rb;
	cs_builder_init(&rb, &rconf, rbuf);
	struct cs_index addr64 = cs_reg64(&rb, 92);
	struct cs_index val64  = cs_reg64(&rb, 94);
	struct cs_index val32  = cs_reg32(&rb, 94);

	cs_req_res(&rb, CS_COMPUTE_RES | CS_TILER_RES | CS_IDVS_RES | CS_FRAG_RES);
	cs_set_state_imm32(&rb, MALI_CS_SET_STATE_TYPE_SB_SEL_OTHER, MN_SB_LS);

	cs_move64_to(&rb, addr64, q->heap_ctx_va);
	cs_heap_set(&rb, addr64);

	cs_move32_to(&rb, val32, 0);
	cs_flush_caches(&rb, MALI_CS_FLUSH_MODE_CLEAN_AND_INVALIDATE,
	                MALI_CS_FLUSH_MODE_CLEAN_AND_INVALIDATE,
	                MALI_CS_OTHER_FLUSH_MODE_INVALIDATE, val32,
	                cs_defer(0, MN_SB_LS));
	cs_wait_slot(&rb, MN_SB_LS);

	cs_move64_to(&rb, addr64, cb->cs_root_gpu);
	cs_move32_to(&rb, val32, cb->cs_root_size);
	cs_call(&rb, addr64, val32);

	cs_wait_slots(&rb, BITFIELD_MASK(8));
	cs_move32_to(&rb, val32, 0);
	cs_flush_caches(&rb, MALI_CS_FLUSH_MODE_CLEAN, MALI_CS_FLUSH_MODE_CLEAN,
	                MALI_CS_OTHER_FLUSH_MODE_NONE, val32,
	                cs_defer(0, MN_SB_LS));
	cs_wait_slot(&rb, MN_SB_LS);

	cs_move64_to(&rb, addr64, q->sync_bo->gpu);
	cs_move64_to(&rb, val64, 1);
	cs_sync64_add(&rb, true, MALI_CS_SYNC_SCOPE_SYSTEM, val64, addr64,
	              cs_defer(0, MN_SB_DEFERRED));
	cs_error_barrier(&rb);
	cs_end(&rb);

	uint32_t rsz = cs_root_chunk_size(&rb);
	uint32_t rpadded = ALIGN_POT(rsz, 64);
	cs_builder_fini(&rb);
	if (rpadded > rsz)
		memset(entry + rsz, 0, rpadded - rsz);

	q->ring_insert += rpadded;
}

static void
mn_ring_kick(struct mn_queue *q)
{
	mn_gpu_wmb();
	volatile uint64_t *cs_insert = (volatile uint64_t *)(q->user_io + q->dev->page_size);
	*cs_insert = q->ring_insert;
	mn_gpu_wmb();
	kbase_kmod_csf_queue_kick(q->dev->kdev, q->ring_bo->gpu);
}

static void
mn_queue_heap_desc(struct mn_queue *q)
{
	pan_cast_and_pack(q->heap_desc_bo->cpu, TILER_HEAP, cfg) {
		cfg.size = q->heap_chunk_size;
		cfg.base = q->first_chunk_va;
		cfg.bottom = q->first_chunk_va + 64;
		cfg.top = q->first_chunk_va + q->heap_chunk_size;
	}
}

/*
 * The kernel stopped the queue's group: a fault or a hang of its own, or a GPU reset for somebody else's (zuma_kbase.c,
 * kb_gpu_reset: a kick answers ECONNRESET then, EIO otherwise). Without this every later buffer of the queue failed, for good.
 * The group, the ring and the heap are made again and everything not done goes back on the ring, in order. HEAD, the oldest, too,
 * if it had begun (its tiler contexts as they were packed; 2026-12-22: dropped instead, SpringBoard's icons stayed blank), unless
 * it is to blame: the kernel says so, or it was there at three resets. On the wait thread.
 * Returns 0: HEAD runs again; 2: dropped, at fault; 3: no queue any more.
 */
static int
mn_queue_recover(struct mn_queue *q, struct mn_cb *head)
{
	struct mn_device *dev = q->dev;
	int ret;

	pthread_mutex_lock(&q->submit_lock);
	struct kbase_ioctl_cs_queue_kick kick = { .buffer_gpu_addr = q->ring_bo->gpu };
	errno = 0;
	const bool innocent = ioctl(dev->kdev->fd, KBASE_IOCTL_CS_QUEUE_KICK, &kick) != 0 && errno == ECONNRESET;
	const uint64_t extract = *(volatile uint64_t *)(q->user_io + 2 * dev->page_size);
	const bool begun = extract > head->ring_at;
	const bool drop = head->replays >= 2 || (begun && !innocent);

	kbase_kmod_csf_queue_term(dev->kdev, q->ring_bo->gpu, q->user_io);
	q->user_io = NULL;
	kbase_kmod_csf_group_destroy(dev->kdev, q->group_handle);
	kbase_kmod_csf_tiler_heap_destroy(dev->kdev, q->heap_ctx_va);
	q->heap_ctx_va = 0;
	for (unsigned i = 0; i < 4; i++)                /* (what is still told of the old group: read before its number is used again) */
		kbase_kmod_csf_wait_event(dev->kdev, 0);
	kbase_kmod_csf_group_clear_error(dev->kdev, q->group_handle);

	memset(q->ring_bo->cpu, 0, 64 * 1024);
	q->ring_insert = 0;
	if (kbase_kmod_csf_group_create_prio(dev->kdev, 1, false, 0, &q->group_handle) == 0) {
		q->user_io = kbase_kmod_csf_queue_bind(dev->kdev, q->group_handle, 0, q->ring_bo->gpu, 64 * 1024);
		if (q->user_io && kbase_kmod_csf_tiler_heap_create(dev->kdev, q->heap_chunk_size, 2, 128, 65535, 0,
		                                                  &q->heap_ctx_va, &q->first_chunk_va))
			q->heap_ctx_va = 0;
	}
	if (!q->user_io || !q->heap_ctx_va) {
		mn_fail("queue lost and not made again");
		q->lost = true;
		pthread_mutex_unlock(&q->submit_lock);
		return 3;
	}
	mn_queue_heap_desc(q);
	if (drop) {
		*q->sync_cell = head->fence_seqno;
		ret = 2;
	} else {
		for (struct mn_tiler_keep *t = head->tilers; t; t = t->before)
			t->desc = t->packed;
		*q->sync_cell = head->fence_seqno - 1;
		head->replays++;
		mn_ring_put(q, head);
		ret = 0;
	}
	unsigned again = 0;
	pthread_mutex_lock(&q->wait_lock);
	for (struct mn_cb *cb = q->wait_head; cb; cb = cb->wait_next) {
		if (cb->fence_seqno) {
			mn_ring_put(q, cb);
			again++;
		}
	}
	pthread_mutex_unlock(&q->wait_lock);
	if (q->ring_insert)
		mn_ring_kick(q);
	pthread_mutex_unlock(&q->submit_lock);
	fprintf(stderr, "HakiosMetal-native: queue made again after %s; the oldest buffer %s, %u others put back\n",
	        innocent ? "a GPU reset" : "its own fault", ret == 0 ? begun ? "runs again from its start" : "had not begun" : "is dropped", again);
	return ret;
}

bool
mn_pass_times_on(void)
{
	static _Atomic uint64_t looked;
	static atomic_bool on;
	const uint64_t now = mn_now_ns();

	if (now - atomic_load(&looked) > 2000000000ull) {
		atomic_store(&looked, now);
		atomic_store(&on, access("/private/var/tmp/hakios-metal-passtime", F_OK) == 0);
	}
	return atomic_load(&on);
}

/* a finished command buffer's stamps into the device's table (from its last pass to its first) */
static void
mn_pass_times_take(struct mn_device *dev, struct mn_cb *cb)
{
	uint64_t next = 0;

	pthread_mutex_lock(&dev->pass_lock);
	for (struct mn_pass_time *p = cb->times; p; p = p->before) {
		struct mn_pass_time c = *p;
		unsigned i;

		if (!c.t[0] || c.t[3] < c.t[0])
			continue;
		for (i = 0; i < ARRAY_SIZE(dev->pass_top) - 1; i++) {
			if (!dev->pass_top[i].n || (dev->pass_top[i].w == c.w && dev->pass_top[i].h == c.h &&
			    dev->pass_top[i].fmt == c.fmt && dev->pass_top[i].samples == c.samples && !strcmp(dev->pass_top[i].how, c.how)))
				break;
		}
		dev->pass_top[i].w = c.w;
		dev->pass_top[i].h = c.h;
		dev->pass_top[i].fmt = c.fmt;
		dev->pass_top[i].samples = c.samples;
		strlcpy(dev->pass_top[i].how, c.how, sizeof(dev->pass_top[i].how));
		dev->pass_top[i].n++;
		dev->pass_top[i].draws += c.draws;
		dev->pass_top[i].area += c.area;
		dev->pass_top[i].tile += c.t[1] - c.t[0];
		dev->pass_top[i].frag += c.t[2] - c.t[1];
		dev->pass_top[i].flush += c.t[3] - c.t[2];
		if (next > c.t[3])
			dev->pass_top[i].gap += next - c.t[3];
		next = c.t[0];
	}
	pthread_mutex_unlock(&dev->pass_lock);
}

static void *
mn_queue_wait_thread(void *arg)
{
	struct mn_queue *q = arg;
	for (;;) {
		pthread_mutex_lock(&q->wait_lock);
		while (!q->wait_head && !q->stopping)
			pthread_cond_wait(&q->wait_cond, &q->wait_lock);
		if (q->stopping && !q->wait_head) {
			pthread_mutex_unlock(&q->wait_lock);
			break;
		}
		struct mn_cb *cb = q->wait_head;
		q->wait_head = cb->wait_next;
		if (!q->wait_head)
			q->wait_tail = NULL;
		pthread_mutex_unlock(&q->wait_lock);

		/* Wait for GPU fence */
		bool failed = false; /* told in the status only below, when nothing here needs the buffer any more */
		if (cb->fence_seqno) {
			uint64_t deadline = mn_now_ns() + 30000000000ull; /* (the kernel stops what hangs: a last resort) */
			while (*q->sync_cell < cb->fence_seqno) {
				if (kbase_kmod_csf_group_has_error(q->dev->kdev, q->group_handle)) {
					const int how = q->lost ? 3 : mn_queue_recover(q, cb);

					if (how == 0) {
						deadline = mn_now_ns() + 30000000000ull;
						continue;
					}
					snprintf(cb->error, sizeof(cb->error), "GPU queue group error");
					failed = true;
					break;
				}
				if (mn_now_ns() > deadline) {
					snprintf(cb->error, sizeof(cb->error), "GPU timeout");
					failed = true;
					break;
				}
				kbase_kmod_csf_wait_event(q->dev->kdev, 50000000ll);
			}
			atomic_store(&q->seqno_done, *q->sync_cell);
		}

		cb->done_ns = mn_now_ns();

		/* Shadow IOSurface write-backs MUST run BEFORE callbacks (HANDOFF §25) */
		for (unsigned i = 0; i < cb->shadow_wb_count; i++)
			mn_texture_sync_out(cb->shadow_writebacks[i]);

		/* Invalidate CPU-cached buffers that GPU may have written */
		for (unsigned i = 0; i < cb->clean_buf_count; i++) {
			struct mn_buffer *mb = cb->clean_bufs[i];
			if (mb->cached && mb->bo->cpu)
				mn_bo_inval(mb->bo, mb->bo->cpu, (size_t)mb->length);
			if (mb->client && mb->bo->cpu && mb->client != mb->bo->cpu && atomic_load(&mb->gpu_wrote))
				memcpy(mb->client, mb->bo->cpu, (size_t)mb->length);
			if (atomic_fetch_sub(&mb->inflight, 1) == 1)
				atomic_store(&mb->gpu_wrote, 0);
		}

		/* Release IOSurface busy marks AFTER GPU fence + shadow writebacks so display & IOSurfaceLock wake */
		if (cb->busy_marked) {
			mn_cb_surface_busy_ioctl(cb, -1);
			cb->busy_marked = false;
		}

		atomic_fetch_add(&q->dev->stat_cbs, 1);
		atomic_fetch_add(&q->dev->stat_draws, cb->stat_draws);
		atomic_fetch_add(&q->dev->stat_hidden, cb->stat_hidden);
		atomic_fetch_add(&q->dev->stat_passes, cb->stat_passes);
		atomic_fetch_add(&q->dev->stat_encode_ns, cb->encode_ns);
		if (cb->done_ns > cb->commit_ns)
			atomic_fetch_add(&q->dev->stat_gpu_ns, cb->done_ns - cb->commit_ns);
		if (cb->times && !failed)
			mn_pass_times_take(q->dev, cb);
		mn_stats_maybe_report(q->dev);

		void (*fn)(hakios_metal_cb *, void *) = cb->callback;
		void *ctx = cb->callback_ctx;

		pthread_mutex_lock(&cb->state_lock);
		if (failed)
			atomic_store(&cb->status, HAKIOS_METAL_ERROR);
		else if (atomic_load(&cb->status) != HAKIOS_METAL_ERROR)
			atomic_store(&cb->status, HAKIOS_METAL_COMPLETED);
		pthread_mutex_unlock(&cb->state_lock);

		/* (may free the buffer and, with the last reference to it, the queue: this thread still holds the first, and
		 * hakios_metal_queue_free leaves the second to it) */
		if (fn)
			fn((hakios_metal_cb *)cb, ctx);

		pthread_mutex_lock(&cb->state_lock);
		cb->called = true;
		pthread_cond_broadcast(&cb->state_cond);
		pthread_mutex_unlock(&cb->state_lock);
		mn_cb_release(cb);
	}
	if (q->free_on_exit) {
		pthread_detach(pthread_self());
		mn_queue_destroy(q);
	}
	return NULL;
}

hakios_metal_queue *
hakios_metal_queue_new(hakios_metal_device *d)
{
	struct mn_device *dev = (struct mn_device *)d;
	if (!dev) return NULL;

	struct mn_queue *q = calloc(1, sizeof(*q));
	q->dev = dev;
	q->heap_chunk_size = 2 * 1024 * 1024;
	pthread_mutex_init(&q->submit_lock, NULL);
	pthread_mutex_init(&q->wait_lock, NULL);
	pthread_mutex_init(&q->pool_lock, NULL);
	pthread_cond_init(&q->wait_cond, NULL);

	if (kbase_kmod_csf_group_create_prio(dev->kdev, 1, false, 0, &q->group_handle)) {
		mn_fail("queue_new: csf_group_create failed");
		free(q);
		return NULL;
	}

	const uint32_t ring_sz = 64 * 1024;
	q->ring_bo = mn_bo_alloc(dev, ring_sz, 0, false);
	if (!q->ring_bo) goto fail;
	memset(q->ring_bo->cpu, 0, ring_sz);

	q->user_io = kbase_kmod_csf_queue_bind(dev->kdev, q->group_handle, 0, q->ring_bo->gpu, ring_sz);
	if (!q->user_io) goto fail;

	if (kbase_kmod_csf_tiler_heap_create(dev->kdev, q->heap_chunk_size, 2, 128, 65535, 0,
	                                     &q->heap_ctx_va, &q->first_chunk_va))
		goto fail;

	q->heap_desc_bo = mn_bo_alloc(dev, pan_size(TILER_HEAP), 0, false);
	if (!q->heap_desc_bo) goto fail;
	mn_queue_heap_desc(q);

	q->tmp_geom_bo = mn_bo_alloc(dev, 64 * 1024, PAN_KMOD_BO_FLAG_NO_MMAP, false);
	q->sync_bo = mn_bo_alloc(dev, 4096, PAN_KMOD_BO_FLAG_GPU_UNCACHED, false);
	if (!q->tmp_geom_bo || !q->sync_bo) goto fail;
	memset(q->sync_bo->cpu, 0, 4096);
	q->sync_cell = (volatile uint64_t *)q->sync_bo->cpu;

	pthread_create(&q->wait_thread, NULL, mn_queue_wait_thread, q);
	return (hakios_metal_queue *)q;

fail:
	if (q->user_io) kbase_kmod_csf_queue_term(dev->kdev, q->ring_bo->gpu, q->user_io);
	if (q->heap_ctx_va) kbase_kmod_csf_tiler_heap_destroy(dev->kdev, q->heap_ctx_va);
	kbase_kmod_csf_group_destroy(dev->kdev, q->group_handle);
	mn_bo_unref(q->sync_bo);
	mn_bo_unref(q->tmp_geom_bo);
	mn_bo_unref(q->heap_desc_bo);
	mn_bo_unref(q->ring_bo);
	free(q);
	return NULL;
}

void
hakios_metal_queue_free(hakios_metal_queue *hq)
{
	struct mn_queue *q = (struct mn_queue *)hq;
	if (!q) return;
	bool self = pthread_equal(pthread_self(), q->wait_thread);
	pthread_mutex_lock(&q->wait_lock);
	q->stopping = true;
	q->free_on_exit = self;
	pthread_cond_broadcast(&q->wait_cond);
	pthread_mutex_unlock(&q->wait_lock);
	if (self)
		return;
	pthread_join(q->wait_thread, NULL);
	mn_queue_destroy(q);
}

static void
mn_queue_destroy(struct mn_queue *q)
{
	if (q->lost) goto memory;
	/* the queue first: the group takes its user pages' mapping with it, and unmapping them after that hits whatever has
	 * the address by then, or a gap (EXC_GUARD, the process is killed) */
	kbase_kmod_csf_queue_term(q->dev->kdev, q->ring_bo->gpu, q->user_io);
	kbase_kmod_csf_group_destroy(q->dev->kdev, q->group_handle);
	kbase_kmod_csf_tiler_heap_destroy(q->dev->kdev, q->heap_ctx_va);
memory:
	while (q->free_chunks) {
		struct mn_pool_chunk *n = q->free_chunks->next;
		mn_bo_unref(q->free_chunks->bo);
		free(q->free_chunks);
		q->free_chunks = n;
	}
	pthread_mutex_destroy(&q->pool_lock);
	mn_bo_unref(q->sync_bo);
	mn_bo_unref(q->tmp_geom_bo);
	mn_bo_unref(q->heap_desc_bo);
	mn_bo_unref(q->ring_bo);
	free(q);
}

void hakios_metal_queue_set_deferred(hakios_metal_queue *q, int on) { (void)q; (void)on; }

int
hakios_metal_queue_fence_passed(hakios_metal_queue *hq, uint32_t fence)
{
	struct mn_queue *q = (struct mn_queue *)hq;
	return (q && *q->sync_cell >= fence) ? 1 : 0;
}

/* ---------- Command Buffer lifecycle & Commit ---------- */
hakios_metal_cb *
hakios_metal_cb_new(hakios_metal_queue *hq)
{
	struct mn_queue *q = (struct mn_queue *)hq;
	if (!q) return NULL;
	struct mn_cb *cb = calloc(1, sizeof(*cb));
	cb->queue = q;
	cb->dev = q->dev;
	mn_pool_init(&cb->pool, q->dev, 0, 256 * 1024);
	/* Pop a recycled 256 KB pool chunk from this queue if available */
	pthread_mutex_lock(&q->pool_lock);
	if (q->free_chunks) {
		struct mn_pool_chunk *c = q->free_chunks;
		q->free_chunks = c->next;
		q->free_chunk_count--;
		c->next = NULL;
		c->pos = 0;
		cb->pool.head = c;
	}
	pthread_mutex_unlock(&q->pool_lock);
	cb->kept_bos = cb->kept_bos_inline;
	cb->kept_bo_cap = ARRAY_SIZE(cb->kept_bos_inline);
	cb->clean_bufs = cb->clean_bufs_inline;
	cb->clean_buf_cap = ARRAY_SIZE(cb->clean_bufs_inline);
	cb->shadow_writebacks = cb->shadow_wb_inline;
	cb->shadow_wb_cap = ARRAY_SIZE(cb->shadow_wb_inline);
	pthread_mutex_init(&cb->state_lock, NULL);
	pthread_cond_init(&cb->state_cond, NULL);
	atomic_store(&cb->status, HAKIOS_METAL_NOT_ENQUEUED);
	atomic_store(&cb->refcnt, 1);
	return (hakios_metal_cb *)cb;
}

void
hakios_metal_cb_free(hakios_metal_cb *hcb)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	if (!cb) return;
	int st = atomic_load(&cb->status);
	if (st == HAKIOS_METAL_COMMITTED || st == HAKIOS_METAL_SCHEDULED)
		hakios_metal_cb_wait(hcb);
	mn_cb_release(cb);
}

static void
mn_cb_release(struct mn_cb *cb)
{
	if (atomic_fetch_sub(&cb->refcnt, 1) > 1)
		return;
	if (cb->busy_marked) {
		mn_cb_surface_busy_ioctl(cb, -1);
		cb->busy_marked = false;
	}

	if (cb->cs_started)
		cs_builder_fini(&cb->cs);
	for (unsigned i = 0; i < cb->kept_bo_count; i++)
		mn_bo_unref(cb->kept_bos[i]);
	if (cb->kept_bos != cb->kept_bos_inline)
		free(cb->kept_bos);
	for (unsigned i = 0; i < cb->clean_buf_count; i++)
		mn_buffer_unref(cb->clean_bufs[i]);
	for (unsigned i = 0; i < cb->held_count; i++) {
		mn_buffer_unref(cb->held[i].b);
		mn_texture_unref(cb->held[i].t);
	}
	free(cb->held);
	free(cb->late);
	for (unsigned i = 0; i < cb->staging_count; i++)
		mn_texture_unref(cb->staging[i]);
	free(cb->staging);
	if (cb->clean_bufs != cb->clean_bufs_inline)
		free(cb->clean_bufs);
	for (unsigned i = 0; i < cb->shadow_wb_count; i++)
		mn_texture_unref(cb->shadow_writebacks[i]);
	if (cb->shadow_writebacks != cb->shadow_wb_inline)
		free(cb->shadow_writebacks);
	for (unsigned i = 0; i < cb->sync_tex_count; i++)
		mn_texture_unref(cb->sync_texs[i]);
	free(cb->sync_texs);
	/* Recycle standard 256 KB pool chunks directly back to the queue */
	struct mn_queue *q = cb->queue;
	struct mn_pool_chunk *c = cb->pool.head;
	cb->pool.head = NULL;
	while (c) {
		struct mn_pool_chunk *n = c->next;
		if (q && c->bo && c->bo->size == 256 * 1024 && q->free_chunk_count < 8) {
			pthread_mutex_lock(&q->pool_lock);
			if (q->free_chunk_count < 8) {
				c->pos = 0;
				c->next = q->free_chunks;
				q->free_chunks = c;
				q->free_chunk_count++;
				c = NULL;
			}
			pthread_mutex_unlock(&q->pool_lock);
		}
		if (c) {
			mn_bo_unref(c->bo);
			free(c);
		}
		c = n;
	}
	pthread_mutex_destroy(&cb->state_lock);
	pthread_cond_destroy(&cb->state_cond);
	free(cb);
}

void
hakios_metal_cb_commit(hakios_metal_cb *hcb, void (*callback)(hakios_metal_cb *, void *), void *context)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	if (!cb) return;
	struct mn_queue *q = cb->queue;

	cb->callback = callback;
	cb->callback_ctx = context;
	cb->commit_ns = mn_now_ns();

	if (atomic_load(&cb->status) == HAKIOS_METAL_ERROR) {
		atomic_fetch_add(&cb->refcnt, 1);
		if (callback) callback(hcb, context);
		pthread_mutex_lock(&cb->state_lock);
		cb->called = true;
		pthread_cond_broadcast(&cb->state_cond);
		pthread_mutex_unlock(&cb->state_lock);
		mn_cb_release(cb);
		return;
	}

	/* Close any active render pass */
	mn_pass_end(cb);

	if (cb->cs_started) {
		cs_end(&cb->cs);
		cb->cs_root_size = cs_root_chunk_size(&cb->cs);
		cs_builder_fini(&cb->cs);
		cb->cs_started = false;
	}

	if (cb->sync_tex_count) {
		const uint64_t st0 = mn_now_ns();
		uint64_t bytes = 0;
		for (unsigned i = 0; i < cb->sync_tex_count; i++) {
			struct mn_texture *t = cb->sync_texs[i];
			mn_texture_sync_in(t);
			bytes += t->bytes_per_row * t->height;
			for (unsigned k = 0; k < ARRAY_SIZE(cb->dev->stat_sync_top); k++) {
				__typeof__(cb->dev->stat_sync_top[0]) *e = &cb->dev->stat_sync_top[k];
				if (e->n == 0) {
					e->w = t->width, e->h = t->height, e->fmt = t->pixel_format, e->origin = t->origin;
					e->host = t->parent_buf ? 1u + t->parent_buf->host : 0;
				}
				if (e->w == t->width && e->h == t->height && e->fmt == t->pixel_format && e->origin == t->origin) {
					e->n++;
					break;
				}
			}
		}
		atomic_fetch_add(&cb->dev->stat_sync_n, cb->sync_tex_count);
		atomic_fetch_add(&cb->dev->stat_sync_bytes, bytes);
		atomic_fetch_add(&cb->dev->stat_sync_ns, mn_now_ns() - st0);
	}

	for (unsigned i = 0; i < cb->late_count; i++)
		memcpy(cb->late[i].dst, cb->late[i].src, cb->late[i].bytes);

	/* Sync client buffers & clean CPU-cached buffers once before kick */
	if (cb->clean_buf_count) {
		uint64_t ct0 = mn_now_ns();
		uint64_t bytes = 0;
		for (unsigned i = 0; i < cb->clean_buf_count; i++) {
			struct mn_buffer *b = cb->clean_bufs[i];
			mn_buffer_client_in(b);
			atomic_fetch_add(&b->inflight, 1);
			if (b->cached && b->bo->cpu) {
				mn_bo_clean(b->bo, b->bo->cpu, (size_t)b->length);
				bytes += b->length;
			}
		}
		atomic_fetch_add(&cb->dev->stat_clean_bytes, bytes);
		atomic_fetch_add(&cb->dev->stat_clean_ns, mn_now_ns() - ct0);
	}

	atomic_store(&cb->status, HAKIOS_METAL_COMMITTED);

	/* Mark written IOSurfaces busy BEFORE kicking GPU / returning to caller so display swap waits for Mali */
	if (cb->cs_root_size > 0 && cb->busy_surf_count > 0) {
		mn_cb_surface_busy_ioctl(cb, +1);
		cb->busy_marked = true;
	}

	/* Submit to kbase ring if we recorded GPU commands. The lock is held until the buffer is in the wait thread's list: a queue
	 * made again puts that list back on the ring */
	pthread_mutex_lock(&q->submit_lock);
	if (cb->cs_root_size > 0) {
		mn_ring_put(q, cb);
		cb->fence_seqno = atomic_fetch_add(&q->seqno_submit, 1) + 1;
		mn_ring_kick(q);
	}

	atomic_store(&cb->status, HAKIOS_METAL_SCHEDULED);

	/* Enqueue onto completion thread */
	atomic_fetch_add(&cb->refcnt, 1);
	pthread_mutex_lock(&q->wait_lock);
	cb->wait_next = NULL;
	if (q->wait_tail) q->wait_tail->wait_next = cb;
	else q->wait_head = cb;
	q->wait_tail = cb;
	pthread_cond_signal(&q->wait_cond);
	pthread_mutex_unlock(&q->wait_lock);
	pthread_mutex_unlock(&q->submit_lock);
}

void
hakios_metal_cb_wait(hakios_metal_cb *hcb)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	if (!cb) return;
	int st = atomic_load(&cb->status);
	bool over = st == HAKIOS_METAL_COMPLETED || st == HAKIOS_METAL_ERROR;
	/* out of the callback itself, or never committed: nothing to wait for */
	if (over && (pthread_equal(pthread_self(), cb->queue->wait_thread) || cb->commit_ns == 0))
		return;
	pthread_mutex_lock(&cb->state_lock);
	while (!cb->called) {
		pthread_cond_wait(&cb->state_cond, &cb->state_lock);
	}
	pthread_mutex_unlock(&cb->state_lock);
}

void hakios_metal_cb_wait_scheduled(hakios_metal_cb *cb) { (void)cb; }
uint32_t hakios_metal_cb_fence(hakios_metal_cb *cb) { return cb ? (uint32_t)((struct mn_cb *)cb)->fence_seqno : 0; }
enum hakios_metal_status hakios_metal_cb_status(hakios_metal_cb *cb) {
	return cb ? (enum hakios_metal_status)atomic_load(&((struct mn_cb *)cb)->status) : HAKIOS_METAL_ERROR;
}
const char *hakios_metal_cb_error(hakios_metal_cb *cb) { return cb ? ((struct mn_cb *)cb)->error : ""; }
int64_t hakios_metal_cb_gpu_nanoseconds(hakios_metal_cb *hcb) {
	struct mn_cb *cb = (struct mn_cb *)hcb;
	return (cb && cb->done_ns > cb->commit_ns) ? (int64_t)(cb->done_ns - cb->commit_ns) : 0;
}

int
hakios_metal_cb_refuse(hakios_metal_cb *hcb, const char *why)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	if (!cb) return -1;
	if (cb->skip_refused) {
		cb->skipped_count++;
		snprintf(cb->last_skipped, sizeof(cb->last_skipped), "%s", why ? why : "");
		return -1;
	}
	snprintf(cb->error, sizeof(cb->error), "%s", why ? why : "refused");
	atomic_store(&cb->status, HAKIOS_METAL_ERROR);
	return -1;
}

void
hakios_metal_cb_fail(hakios_metal_cb *hcb, const char *why)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	if (!cb) return;
	snprintf(cb->error, sizeof(cb->error), "%s", why ? why : "failed");
	atomic_store(&cb->status, HAKIOS_METAL_ERROR);
}

void hakios_metal_cb_skip_refused(hakios_metal_cb *cb, int on) { if (cb) ((struct mn_cb *)cb)->skip_refused = on != 0; }
unsigned hakios_metal_cb_skipped(hakios_metal_cb *hcb, const char **last) {
	struct mn_cb *cb = (struct mn_cb *)hcb;
	if (!cb) return 0;
	if (last) *last = cb->last_skipped;
	return cb->skipped_count;
}
void hakios_metal_cb_counts(hakios_metal_cb *hcb, unsigned *p, unsigned *d, unsigned *ds, unsigned *cp, unsigned *cl) {
	struct mn_cb *cb = (struct mn_cb *)hcb;
	if (p) *p = cb ? cb->stat_passes : 0;
	if (d) *d = cb ? cb->stat_draws : 0;
	if (ds) *ds = cb ? cb->stat_dispatches : 0;
	if (cp) *cp = cb ? cb->stat_copies : 0;
	if (cl) *cl = cb ? cb->stat_clears : 0;
}
void hakios_metal_cb_set_threadgroup_length(hakios_metal_cb *cb, unsigned len) {
	if (cb) ((struct mn_cb *)cb)->tg_len[0] = len;
}
void hakios_metal_cb_set_threadgroup_length_at(hakios_metal_cb *cb, unsigned idx, unsigned len) {
	if (cb && idx < 8) ((struct mn_cb *)cb)->tg_len[idx] = len;
}
int
hakios_metal_cb_append(hakios_metal_cb *hcb, hakios_metal_cb *hother)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_cb *other = (struct mn_cb *)hother;
	if (!cb || !other) return -1;
	mn_pass_end(other);
	if (!other->cs_started)
		return 0;
	cs_end(&other->cs);
	uint32_t sz = cs_root_chunk_size(&other->cs);
	cs_builder_fini(&other->cs);
	other->cs_started = false;
	if (!sz)
		return 0;

	/* Transfer kept BOs, clean buffers, shadow writebacks, and pool chunks */
	for (unsigned i = 0; i < other->kept_bo_count; i++)
		mn_cb_keep_bo(cb, other->kept_bos[i]);
	for (unsigned i = 0; i < other->clean_buf_count; i++)
		mn_cb_mark_clean(cb, other->clean_bufs[i]);
	for (unsigned i = 0; i < other->staging_count; i++) {
		if (mn_cb_keep_staging(cb, other->staging[i]))
			mn_texture_ref(other->staging[i]);
	}
	for (unsigned i = 0; i < other->late_count; i++) {
		for (unsigned k = 0; k < other->late[i].bytes; k += 4)
			mn_cb_late(cb, other->late[i].dst + k / 4, other->late[i].src + k);
	}
	for (unsigned i = 0; i < other->shadow_wb_count; i++)
		mn_cb_mark_shadow_wb(cb, other->shadow_writebacks[i]);
	for (unsigned i = 0; i < other->sync_tex_count; i++)
		mn_cb_mark_sync(cb, other->sync_texs[i]);
	for (unsigned i = 0; i < other->busy_surf_count; i++)
		mn_cb_mark_busy_surf_id(cb, other->busy_surfs[i]);
	for (struct mn_pool_chunk *c = other->pool.head; c; c = c->next)
		mn_cb_keep_bo(cb, c->bo);

	mn_pass_end(cb);
	mn_cb_ensure_cs(cb);
	struct cs_builder *b = &cb->cs;
	cs_move64_to(b, cs_reg64(b, 92), other->cs_root_gpu);
	cs_move32_to(b, cs_reg32(b, 94), sz);
	cs_call(b, cs_reg64(b, 92), cs_reg32(b, 94));
	cb->stat_passes += other->stat_passes;
	cb->stat_draws += other->stat_draws;
	cb->stat_hidden += other->stat_hidden;
	cb->stat_dispatches += other->stat_dispatches;
	cb->stat_copies += other->stat_copies;
	cb->stat_clears += other->stat_clears;
	return 0;
}

int
hakios_metal_cb_sample_timestamp(hakios_metal_cb *hcb, hakios_metal_buffer *dst, uint64_t offset)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_buffer *b = (struct mn_buffer *)dst;
	if (!cb || !b || !b->bo || offset + 8 > b->length) return -1;
	mn_cb_ensure_cs(cb);
	mn_cb_mark_clean(cb, b);
	struct cs_builder *cs = &cb->cs;
	cs_move64_to(cs, cs_reg64(cs, 90), b->bo->gpu + offset);
	cs_store_state(cs, cs_reg64(cs, 90), 0, MALI_CS_STATE_TIMESTAMP, cs_defer(0, MN_SB_LS));
	cs_wait_slot(cs, MN_SB_LS);
	return 0;
}

int
hakios_metal_cb_signal_event(hakios_metal_cb *hcb, hakios_metal_buffer *sync_buf, uint64_t offset, uint64_t value)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_buffer *b = (struct mn_buffer *)sync_buf;
	if (!cb || !b || !b->bo || offset + 8 > b->length) return -1;
	mn_pass_end(cb);
	mn_cb_ensure_cs(cb);
	mn_cb_mark_clean(cb, b);
	struct cs_builder *cs = &cb->cs;
	cs_wait_slots(cs, BITFIELD_MASK(8));
	cs_move64_to(cs, cs_reg64(cs, 90), b->bo->gpu + offset);
	cs_move64_to(cs, cs_reg64(cs, 92), value);
	cs_sync64_set(cs, true, MALI_CS_SYNC_SCOPE_SYSTEM, cs_reg64(cs, 92), cs_reg64(cs, 90),
	              cs_defer(0, MN_SB_DEFERRED));
	return 0;
}

int
hakios_metal_cb_wait_event(hakios_metal_cb *hcb, hakios_metal_buffer *sync_buf, uint64_t offset, uint64_t value)
{
	struct mn_cb *cb = (struct mn_cb *)hcb;
	struct mn_buffer *b = (struct mn_buffer *)sync_buf;
	if (!cb || !b || !b->bo || offset + 8 > b->length) return -1;
	mn_pass_end(cb);
	mn_cb_ensure_cs(cb);
	mn_cb_mark_clean(cb, b);
	struct cs_builder *cs = &cb->cs;
	cs_move64_to(cs, cs_reg64(cs, 90), b->bo->gpu + offset);
	cs_move64_to(cs, cs_reg64(cs, 92), value);
	cs_sync64_wait(cs, false, MALI_CS_CONDITION_GEQUAL, cs_reg64(cs, 92), cs_reg64(cs, 90));
	return 0;
}

/* Adreno GMEM/profiling stubs */
void hakios_metal_cb_set_profile(hakios_metal_cb *cb, int on) { (void)cb; (void)on; }
int hakios_metal_cb_pass_time(hakios_metal_cb *cb, unsigned i, unsigned *k, unsigned *w, unsigned *h, unsigned *d, double *us) {
	(void)cb; (void)i; (void)k; (void)w; (void)h; (void)d; (void)us; return -1;
}
unsigned hakios_metal_cb_binned_passes(hakios_metal_cb *cb) { (void)cb; return 0; }
void hakios_metal_cb_set_gmem(hakios_metal_cb *cb, int on) { (void)cb; (void)on; }
void hakios_metal_cb_set_gmem_off(hakios_metal_cb *cb, unsigned bits) { (void)cb; (void)bits; }
void hakios_metal_cb_set_gmem_tuned(hakios_metal_cb *cb, int on) { (void)cb; (void)on; }
void hakios_metal_cb_set_gmem_min_draws(hakios_metal_cb *cb, unsigned d) { (void)cb; (void)d; }
void hakios_metal_cb_set_gmem_binning(hakios_metal_cb *cb, int on) { (void)cb; (void)on; }
void hakios_metal_cb_set_null_fs_textures(hakios_metal_cb *cb, int on) { (void)cb; (void)on; }
void hakios_metal_cb_set_profile_draws(hakios_metal_cb *cb, int on) { (void)cb; (void)on; }
int hakios_metal_cb_draw_time(hakios_metal_cb *cb, unsigned i, const char **n, double *us) { (void)cb; (void)i; (void)n; (void)us; return -1; }
int hakios_metal_cb_draw_place(hakios_metal_cb *cb, unsigned i, unsigned *p, unsigned a[4]) { (void)cb; (void)i; (void)p; (void)a; return -1; }
void hakios_metal_cb_gmem_counts(hakios_metal_cb *cb, unsigned *p, unsigned *t) { (void)cb; if (p) *p = 0; if (t) *t = 0; }
int hakios_metal_cb_pass_attachments(hakios_metal_cb *cb, unsigned i, unsigned *a, unsigned *t) { (void)cb; (void)i; (void)a; (void)t; return -1; }
int hakios_metal_cb_pass_tiles(hakios_metal_cb *cb, unsigned i) { (void)cb; (void)i; return -1; }
const char *hakios_metal_cb_gmem_refusal(hakios_metal_cb *cb) { (void)cb; return ""; }
const char *hakios_metal_cb_pass_sysmem_why(hakios_metal_cb *cb, unsigned i) { (void)cb; (void)i; return ""; }
void hakios_metal_cb_set_statics_exclude(hakios_metal_cb *cb, uint32_t b) { (void)cb; (void)b; }

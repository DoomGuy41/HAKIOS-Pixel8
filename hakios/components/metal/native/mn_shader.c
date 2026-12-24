/*
 * mn_shader.c: AIR -> NIR -> Valhall v11 compiler, disk cache, baked
 * SHADER_PROGRAM / BLEND / ATTRIBUTE descriptors, libraries, programs, kernels,
 * and precompiled internal GPU shaders (blit, preload, copy, fill).
 */
#include "mn_internal.h"
#include "compiler/air/air_module.h"
#include "util/half_float.h"

/* ---------- Metallib ---------- */
struct hakios_metal_library {
	void *mem;
	void *data;
	struct air_metallib lib;
};

static uint32_t
mn_be32(const uint8_t *p)
{
	return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

hakios_metal_library *
hakios_metal_library_open(const void *data, size_t size)
{
	if (!data || !size) {
		mn_fail("library_open: empty");
		return NULL;
	}
	struct hakios_metal_library *l = calloc(1, sizeof(*l));
	l->data = malloc(size);
	if (!l->data) {
		free(l);
		return NULL;
	}
	memcpy(l->data, data, size);
	l->mem = ralloc_context(NULL);

	const char *err = NULL;
	bool ok = false;
	const uint8_t *b = l->data;
	if (size > 8 && mn_be32(b) == 0xcafebabeu) {
		unsigned n = mn_be32(b + 4);
		for (unsigned i = 0; i < n && !ok; i++) {
			if (8 + (size_t)(i + 1) * 20 > size) break;
			uint32_t off = mn_be32(b + 8 + i * 20 + 8);
			uint32_t len = mn_be32(b + 8 + i * 20 + 12);
			if ((size_t)off + len <= size)
				ok = air_metallib_parse(l->mem, b + off, len, &l->lib, &err);
		}
	} else {
		ok = air_metallib_parse(l->mem, l->data, size, &l->lib, &err);
	}
	if (!ok) {
		mn_fail("library_open: %s", err ? err : "unreadable");
		ralloc_free(l->mem);
		free(l->data);
		free(l);
		return NULL;
	}
	return l;
}

void
hakios_metal_library_free(hakios_metal_library *l)
{
	if (!l) return;
	ralloc_free(l->mem);
	free(l->data);
	free(l);
}

unsigned hakios_metal_library_count(hakios_metal_library *l) { return l ? l->lib.num_functions : 0; }
const char *hakios_metal_library_name(hakios_metal_library *l, unsigned i) {
	return (l && i < l->lib.num_functions) ? l->lib.functions[i].name : NULL;
}
int hakios_metal_library_type(hakios_metal_library *l, unsigned i) {
	return (l && i < l->lib.num_functions) ? l->lib.functions[i].type : -1;
}

/* ---------- Reflection & Argument Buffer Layout ---------- */
int
hakios_metal_argument_buffer_layout(const void *bitcode, size_t size, unsigned set,
                                    unsigned *ids, unsigned *offsets, unsigned max)
{
	const char *err = NULL;
	void *mem = ralloc_context(NULL);
	struct air_to_nir_options opts = { .interface_only = true };
	struct air_shader_info info;
	memset(&info, 0, sizeof(info));
	const nir_shader_compiler_options *no =
		pan_get_nir_shader_compiler_options(11, MESA_SHADER_FRAGMENT, false);
	if (!air_to_nir(mem, bitcode, size, NULL, &opts, no, &info, &err)) {
		mn_fail("argument_buffer_layout: %s", err ? err : "not found");
		ralloc_free(mem);
		return -1;
	}
	unsigned n = 0;
	for (unsigned i = 0; i < info.num_resources; i++) {
		const struct air_resource *r = &info.resources[i];
		if (r->argbuf_set == set && !r->argbuf_whole) {   /* (a set's number as it is; ~0: not in a set) */
			if (n < max) {
				if (ids) ids[n] = r->argbuf_id;
				if (offsets) offsets[n] = r->argbuf_offset;
			}
			n++;
		}
	}
	ralloc_free(mem);
	return n ? (int)n : -1;
}

int
hakios_metal_function_reflection(const void *bitcode, size_t size, char *out, size_t outSize)
{
	const char *err = NULL, *text = NULL;
	void *mem = ralloc_context(NULL);
	if (air_module_reflection(mem, bitcode, size, &text, &err) < 0 || !text) {
		mn_fail("function_reflection: %s", err ? err : "failed");
		ralloc_free(mem);
		return -1;
	}
	size_t len = strlen(text);
	if (out && outSize) {
		size_t cp = len < outSize - 1 ? len : outSize - 1;
		memcpy(out, text, cp);
		out[cp] = 0;
	}
	ralloc_free(mem);
	return (int)len;
}

static unsigned
mn_air_uint(const struct air_md *n, unsigned op)
{
	uint64_t v = 0;
	return n && op < n->num_ops && n->ops[op] && n->ops[op]->kind == AIR_MD_VALUE &&
	       air_const_uint(n->ops[op]->value, &v) ? (unsigned)v : 0;
}

static const char *
mn_air_str(const struct air_md *n, unsigned op)
{
	const char *s = n && op < n->num_ops && n->ops[op] ? air_md_string(n->ops[op]) : NULL;
	return s ? s : "";
}

/* the MTLDataType of an AIR type descriptor: !{!"air.vector_type", size, alignment, name, element, count} and its like */
static unsigned
mn_air_data_type(const struct air_md *t)
{
	/* the vectors of a scalar follow it, two to four long */
	static const struct { const char *name; unsigned type; } scalars[] = {
		{ "air.float_type", 3 }, { "air.half_type", 16 }, { "air.int_type", 29 }, { "air.uint_type", 33 },
		{ "air.short_type", 37 }, { "air.ushort_type", 41 }, { "air.char_type", 45 }, { "air.uchar_type", 49 },
		{ "air.bool_type", 53 }, { "air.long_type", 81 }, { "air.ulong_type", 85 }, { "air.bfloat_type", 121 },
	};
	const char *k = t && t->kind == AIR_MD_NODE ? mn_air_str(t, 0) : "";
	for (unsigned i = 0; i < ARRAY_SIZE(scalars); i++) {
		if (!strcmp(k, scalars[i].name))
			return scalars[i].type;
	}
	if (!strcmp(k, "air.vector_type") && t->num_ops >= 6) {
		unsigned e = mn_air_data_type(t->ops[4]), n = mn_air_uint(t, 5);
		return e && n >= 1 && n <= 4 ? e + n - 1 : 0;
	}
	if (!strcmp(k, "air.matrix_type") && t->num_ops >= 7) {
		unsigned e = mn_air_data_type(t->ops[4]), c = mn_air_uint(t, 5), r = mn_air_uint(t, 6);
		if (c < 2 || c > 4 || r < 2 || r > 4)
			return 0;
		return e == 3 ? 7 + (c - 2) * 3 + r - 2 : e == 16 ? 20 + (c - 2) * 3 + r - 2 : 0;
	}
	if (!strcmp(k, "air.struct_type")) return 1;
	if (!strcmp(k, "air.sampler_type")) return 59;
	if (!strcmp(k, "air.pointer_type")) return 60;
	if (!strncmp(k, "air.texture", 11) || !strncmp(k, "air.depth", 9)) return 58;
	return 0;
}

static void
mn_air_stitching_type(const struct air_md *st, struct hakios_metal_stitching_type *out)
{
	/* !{!"air.stitching_type", TYPE, the traits' functions...}, or null: void */
	const struct air_md *t = st && st->kind == AIR_MD_NODE && st->num_ops >= 2 ? st->ops[1] : NULL;
	out->data_type = mn_air_data_type(t);
	if (out->data_type == 60 && t->num_ops >= 5) {
		t = t->ops[4];
		out->element_type = mn_air_data_type(t);
		out->size = mn_air_uint(t, 1);
		out->alignment = mn_air_uint(t, 2);
	}
	if (t && mn_air_data_type(t) == 1)
		snprintf(out->type_name, sizeof(out->type_name), "%s", mn_air_str(t, 4));
}

int
hakios_metal_stitching_signature(const void *bitcode, size_t size, struct hakios_metal_stitching_type *sig, unsigned max)
{
	const char *err = NULL;
	void *mem = ralloc_context(NULL);
	struct air_module *m = air_module_read(mem, bitcode, size, &err);
	const struct air_md *info = NULL;
	int count = -1;

	memset(sig, 0, max * sizeof(*sig));
	/* !air.visible = !{!{FUNCTION, returns, inputs, ..., !{!"air.stitching_info", returned, arguments...}}} */
	for (unsigned i = 0; m && i < m->num_named_md; i++) {
		if (strcmp(m->named_md[i].name, "air.visible") || m->named_md[i].num_ops == 0)
			continue;
		const struct air_md *f = m->named_md[i].ops[0];
		for (unsigned k = 0; f && k < f->num_ops; k++) {
			if (f->ops[k] && f->ops[k]->kind == AIR_MD_NODE && !strcmp(mn_air_str(f->ops[k], 0), "air.stitching_info"))
				info = f->ops[k];
		}
	}
	if (info && info->num_ops >= 2 && max > 0) {
		mn_air_stitching_type(info->ops[1], &sig[0]);
		count = 0;
		for (unsigned k = 2; k < info->num_ops && (unsigned)count + 1 < max; k++) {
			const struct air_md *a = info->ops[k];
			if (!a || a->kind != AIR_MD_NODE || strcmp(mn_air_str(a, 0), "air.stitching_argument"))
				continue;
			count++;
			mn_air_stitching_type(a->num_ops > 1 ? a->ops[1] : NULL, &sig[count]);
			snprintf(sig[count].name, sizeof(sig[count].name), "%s", mn_air_str(a, 2));
		}
	} else {
		mn_fail("stitching_signature: %s", err ? err : "the function has none");
	}
	ralloc_free(mem);
	return count;
}

/* ---------- NIR resource slot compaction & Valhall table lowering ---------- */
static int
mn_assign_slot(struct mn_bind *b, unsigned *n, unsigned max, unsigned metal, bool write)
{
	for (unsigned i = 0; i < *n; i++) {
		if (b[i].metal == metal) {
			b[i].write |= write;
			return (int)b[i].slot;
		}
	}
	/* Reserve slot 15 of UBOs for MN_UBO_SYSVALS */
	unsigned limit = (b == NULL) ? 0 : max - 1;
	if (*n >= limit)
		return -1;
	b[*n] = (struct mn_bind){ .metal = metal, .slot = *n, .write = write };
	return (int)(*n)++;
}

struct mn_remap_ctx {
	struct mn_stage *st;
	bool img_array;         /* the images have the slots their Metal indices have, from img_first on */
	unsigned img_first;
	char why[200];
};

/* An array of images read or written at an index of the shader's own computing (VariableBlurrer::downsample's 17 levels):
 * every image from the first the shader has to the last gets a slot, in order, so that the index only moves by the first */
static void
mn_remap_image_array(nir_shader *nir, struct mn_remap_ctx *r)
{
	unsigned lo = ~0u, hi = 0;
	bool dynamic = false;

	nir_foreach_function_impl(impl, nir) {
		nir_foreach_block(blk, impl) {
			nir_foreach_instr(instr, blk) {
				if (instr->type != nir_instr_type_intrinsic)
					continue;
				nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
				switch (in->intrinsic) {
				case nir_intrinsic_image_load:
				case nir_intrinsic_image_store:
				case nir_intrinsic_image_atomic:
				case nir_intrinsic_image_atomic_swap:
					dynamic |= !nir_src_is_const(in->src[0]);
					break;
				default:
					break;
				}
			}
		}
	}
	if (!dynamic)
		return;
	for (unsigned i = 0; i < 8 * sizeof(nir->info.images_used); i++) {
		if (BITSET_TEST(nir->info.images_used, i)) {
			lo = MIN2(lo, i);
			hi = i;
		}
	}
	if (lo > hi || hi - lo + 1 > MN_MAX_IMG)
		return;                 /* (mn_remap_intr refuses it) */
	for (unsigned i = lo; i <= hi; i++)
		r->st->img[i - lo] = (struct mn_bind){ .metal = i, .slot = i - lo, .write = true };
	r->st->n_img = hi - lo + 1;
	r->img_array = true;
	r->img_first = lo;
}

/* dispatchThreads: with a grid that does not divide into its threadgroups runs as up to eight jobs, one per combination of
 * whole and cut groups (hakios_metal_cb_dispatch_threads): the hardware counts threads and groups from the job's own
 * first, so where the job starts in the grid is added here. Both are 0 for every other dispatch. */
static bool
mn_lower_grid_base(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
	(void)data;
	const bool thread = in->intrinsic == nir_intrinsic_load_global_invocation_id;

	if (!thread && in->intrinsic != nir_intrinsic_load_workgroup_id)
		return false;
	b->cursor = nir_after_instr(&in->instr);
	nir_def *base = thread ? nir_load_base_global_invocation_id(b, 32) : nir_load_base_workgroup_id(b, 32);
	nir_def *sum = nir_iadd(b, &in->def, nir_u2uN(b, base, in->def.bit_size));
	nir_def_rewrite_uses_after(&in->def, sum);
	return true;
}

/*
 * What Mesa's image lowering does not take, made what it does: pan_nir_lower_image stores 32-bit values only (its assert
 * is off in this build, and the halves of a texture<half, write> were stored as if they were floats: garbage), and the
 * size of an image is its descriptor's, level 0's, whatever level was asked for.
 */
static bool
mn_lower_image_intr(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
	(void)data;
	if (in->intrinsic == nir_intrinsic_image_store && in->src[3].ssa->bit_size == 16) {
		nir_alu_type base = nir_alu_type_get_base_type(nir_intrinsic_src_type(in));
		b->cursor = nir_before_instr(&in->instr);
		nir_def *v = in->src[3].ssa;
		v = base == nir_type_int ? nir_i2i32(b, v) : base == nir_type_uint ? nir_u2u32(b, v) : nir_f2f32(b, v);
		nir_src_rewrite(&in->src[3], v);
		nir_intrinsic_set_src_type(in, base | 32);
		return true;
	}
	if (in->intrinsic == nir_intrinsic_image_size &&
	    !(nir_src_is_const(in->src[1]) && nir_src_as_uint(in->src[1]) == 0)) {
		unsigned n = in->def.num_components - (nir_intrinsic_image_array(in) ? 1 : 0);
		nir_def *lod = in->src[1].ssa, *c[4];
		b->cursor = nir_after_instr(&in->instr);
		for (unsigned i = 0; i < in->def.num_components; i++) {
			c[i] = nir_channel(b, &in->def, i);
			if (i < n)
				c[i] = nir_umax_imm(b, nir_ushr(b, c[i], lod), 1);
		}
		nir_def *v = nir_vec(b, c, in->def.num_components);
		nir_def_rewrite_uses_after(&in->def, v);
		b->cursor = nir_before_instr(&in->instr);
		nir_src_rewrite(&in->src[1], nir_imm_int(b, 0));
		return true;
	}
	return false;
}

static bool
mn_remap_intr(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
	struct mn_remap_ctx *r = data;
	struct mn_stage *st = r->st;
	int src = -1, kind = -1;
	bool write = false;
	switch (in->intrinsic) {
	case nir_intrinsic_load_ubo:
		src = 0; kind = 0; break;
	case nir_intrinsic_load_ssbo:
	case nir_intrinsic_get_ssbo_size:
		src = 0; kind = 1; break;
	case nir_intrinsic_ssbo_atomic:
	case nir_intrinsic_ssbo_atomic_swap:
		src = 0; kind = 1; write = true; break;
	case nir_intrinsic_store_ssbo:
		src = 1; kind = 1; write = true; break;
	case nir_intrinsic_image_load:
	case nir_intrinsic_image_size:
	case nir_intrinsic_image_samples:
	case nir_intrinsic_image_levels:
		src = 0; kind = 2; break;
	case nir_intrinsic_image_store:
	case nir_intrinsic_image_atomic:
	case nir_intrinsic_image_atomic_swap:
		src = 0; kind = 2; write = true; break;
	default:
		return false;
	}
	if (!nir_src_is_const(in->src[src])) {
		if (r->img_array && kind == 2 && in->intrinsic != nir_intrinsic_image_size &&
		    in->intrinsic != nir_intrinsic_image_samples) {
			b->cursor = nir_before_instr(&in->instr);
			nir_src_rewrite(&in->src[src], nir_iadd_imm(b, in->src[src].ssa, -(int64_t)r->img_first));
			return true;
		}
		if (!r->why[0])
			snprintf(r->why, sizeof(r->why), "dynamic buffer/image index not supported");
		return false;
	}
	unsigned metal = nir_src_as_uint(in->src[src]);
	int slot = -1;
	if (kind == 0) {
		slot = mn_assign_slot(st->ubo, &st->n_ubo, MN_MAX_SLOTS, metal, false);
		if (slot >= 0 && st->air_info.threadgroup_bases_ubo &&
		    metal == st->air_info.threadgroup_bases_ubo - 1)
			st->tg_slot = slot;
	} else if (kind == 1) {
		slot = mn_assign_slot(st->ssbo, &st->n_ssbo, MN_MAX_SLOTS, metal, write);
	} else {
		slot = mn_assign_slot(st->img, &st->n_img, MN_MAX_IMG, metal, write);
	}
	if (slot < 0) {
		if (!r->why[0])
			snprintf(r->why, sizeof(r->why), "exceeded %u slots", (kind == 2 ? MN_MAX_IMG : MN_MAX_SLOTS) - 1);
		return false;
	}
	b->cursor = nir_before_instr(&in->instr);
	nir_src_rewrite(&in->src[src], nir_imm_int(b, slot));
	return true;
}

static bool
mn_lower_res_instr(nir_builder *b, nir_instr *instr, void *data)
{
	(void)data;
	if (instr->type == nir_instr_type_tex) {
		nir_tex_instr *tex = nir_instr_as_tex(instr);
		b->cursor = nir_before_instr(&tex->instr);
		nir_def *toff = nir_steal_tex_src(tex, nir_tex_src_texture_offset);
		nir_def *soff = nir_steal_tex_src(tex, nir_tex_src_sampler_offset);
		if (toff) {
			toff = pan_nir_res_handle(b, MN_TABLE_TEXTURE, tex->texture_index, toff);
			nir_tex_instr_add_src(tex, nir_tex_src_texture_offset, toff);
		} else {
			tex->texture_index = pan_res_handle(MN_TABLE_TEXTURE, tex->texture_index);
		}
		if (!nir_tex_instr_need_sampler(tex)) {
			tex->sampler_index = pan_res_handle(MN_TABLE_SAMPLER, 0);
		} else if (soff) {
			soff = pan_nir_res_handle(b, MN_TABLE_SAMPLER, tex->sampler_index, soff);
			nir_tex_instr_add_src(tex, nir_tex_src_sampler_offset, soff);
		} else {
			tex->sampler_index = pan_res_handle(MN_TABLE_SAMPLER, tex->sampler_index);
		}
		return true;
	}
	if (instr->type == nir_instr_type_intrinsic) {
		nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
		b->cursor = nir_before_instr(&in->instr);
		switch (in->intrinsic) {
		case nir_intrinsic_image_load:
		case nir_intrinsic_image_store:
		case nir_intrinsic_image_atomic:
		case nir_intrinsic_image_atomic_swap:
		case nir_intrinsic_image_size:
		case nir_intrinsic_image_samples:
			nir_src_rewrite(&in->src[0], pan_nir_res_handle(b, MN_TABLE_IMAGE, 0, in->src[0].ssa));
			return true;
		case nir_intrinsic_load_input:
		case nir_intrinsic_load_interpolated_input:
			if (b->shader->info.stage == MESA_SHADER_VERTEX ||
			    b->shader->info.stage == MESA_SHADER_FRAGMENT) {
				nir_intrinsic_set_base(in, pan_res_handle(MN_TABLE_ATTRIBUTE, nir_intrinsic_base(in)));
				return true;
			}
			return false;
		case nir_intrinsic_load_ubo:
			nir_src_rewrite(&in->src[0], pan_nir_res_handle(b, MN_TABLE_UBO, 0, in->src[0].ssa));
			return true;
		case nir_intrinsic_load_ssbo:
		case nir_intrinsic_store_ssbo:
		case nir_intrinsic_ssbo_atomic:
		case nir_intrinsic_ssbo_atomic_swap: {
			int idx = (in->intrinsic == nir_intrinsic_store_ssbo) ? 1 : 0;
			nir_src_rewrite(&in->src[idx], pan_nir_res_handle(b, MN_TABLE_SSBO, 0, in->src[idx].ssa));
			return true;
		}
		default:
			return false;
		}
	}
	return false;
}

static unsigned
mn_add_sysval(struct mn_sysvals *sv, uint32_t kind, uint32_t param)
{
	for (unsigned i = 0; i < sv->count; i++) {
		if (sv->entries[i].kind == kind && sv->entries[i].param == param)
			return i;
	}
	unsigned id = sv->count;
	if (id < MN_MAX_SYSVALS) {
		sv->entries[id].kind = kind;
		sv->entries[id].param = param;
		sv->count++;
	}
	return id;
}

static bool
mn_lower_sysval_instr(nir_builder *b, nir_instr *instr, void *data)
{
	struct mn_sysvals *sv = data;
	uint32_t kind = ~0u, param = 0;
	unsigned off = 0;
	nir_def *old = NULL;

	if (instr->type == nir_instr_type_intrinsic) {
		nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
		old = &in->def;
		switch (in->intrinsic) {
		case nir_intrinsic_load_viewport_scale:
			kind = MN_SV_VIEWPORT_SCALE; break;
		case nir_intrinsic_load_viewport_offset:
			kind = MN_SV_VIEWPORT_OFFSET; break;
		case nir_intrinsic_load_raw_vertex_offset:
			kind = MN_SV_VERTEX_INSTANCE_OFFSETS; off = 0; break;
		case nir_intrinsic_load_base_vertex:
			kind = MN_SV_VERTEX_INSTANCE_OFFSETS; off = 4; break;
		case nir_intrinsic_load_base_instance:
			kind = MN_SV_VERTEX_INSTANCE_OFFSETS; off = 8; break;
		case nir_intrinsic_load_blend_const_color_rgba:
			kind = MN_SV_BLEND_CONSTANTS; break;
		case nir_intrinsic_load_sample_positions_pan:
			kind = MN_SV_SAMPLE_POSITIONS; break;
		case nir_intrinsic_load_multisampled_pan:
			kind = MN_SV_MULTISAMPLED; break;
		case nir_intrinsic_load_num_workgroups:
			kind = MN_SV_NUM_WORKGROUPS; break;
		case nir_intrinsic_load_workgroup_size:
			kind = MN_SV_WORKGROUP_SIZE; break;
		case nir_intrinsic_load_base_global_invocation_id:
			kind = MN_SV_THREAD_BASE; break;
		case nir_intrinsic_load_base_workgroup_id:
			kind = MN_SV_GROUP_BASE; break;
		case nir_intrinsic_load_global_size:
			kind = MN_SV_GRID_THREADS; break;
		case nir_intrinsic_get_ssbo_size:
			kind = MN_SV_SSBO_SIZE;
			param = nir_src_is_const(in->src[0]) ? nir_src_as_uint(in->src[0]) : 0;
			break;
		case nir_intrinsic_load_rt_conversion_pan: {
			unsigned sz = nir_alu_type_get_type_size(nir_intrinsic_src_type(in));
			unsigned rt = nir_intrinsic_base(in);
			kind = MN_SV_RT_CONVERSION;
			param = rt | (sz << 4);
			break;
		}
		case nir_intrinsic_image_size: {
			bool arr = nir_intrinsic_image_array(in);
			unsigned dim = nir_intrinsic_dest_components(in) - (arr ? 1 : 0);
			uint32_t idx = nir_src_is_const(in->src[0]) ? (nir_src_as_uint(in->src[0]) & 0xff) : 0;
			kind = MN_SV_IMG_SIZE;
			param = idx | (dim << 8) | ((arr ? 1u : 0u) << 16);
			break;
		}
		case nir_intrinsic_image_samples: {
			uint32_t idx = nir_src_is_const(in->src[0]) ? (nir_src_as_uint(in->src[0]) & 0xff) : 0;
			kind = MN_SV_IMG_SAMPLES;
			param = idx;
			break;
		}
		case nir_intrinsic_load_layer_id:
			kind = MN_SV_LAYER_VIEW; off = 0; break;
		case nir_intrinsic_load_view_index:
			kind = MN_SV_LAYER_VIEW; off = 4; break;
		case nir_intrinsic_load_draw_id:
			kind = MN_SV_LAYER_VIEW;
			off = (b->shader->info.stage == MESA_SHADER_FRAGMENT) ? 12 : 8;
			break;
		default:
			return false;
		}
	} else if (instr->type == nir_instr_type_tex) {
		nir_tex_instr *tex = nir_instr_as_tex(instr);
		if (tex->op != nir_texop_txs)
			return false;
		old = &tex->def;
		unsigned dim = nir_tex_instr_dest_size(tex) - (tex->is_array ? 1 : 0);
		kind = MN_SV_TEX_SIZE;
		param = (tex->texture_index & 0xffu) | (dim << 8) | ((tex->is_array ? 1u : 0u) << 16);
	} else {
		return false;
	}

	unsigned id = mn_add_sysval(sv, kind, param);
	unsigned ubo_off = id * 16u + off;
	b->cursor = nir_after_instr(instr);
	nir_def *val = nir_load_ubo(
		b, old->num_components, old->bit_size,
		nir_imm_int(b, pan_res_handle(MN_TABLE_UBO, MN_UBO_SYSVALS)),
		nir_imm_int(b, ubo_off),
		.align_mul = old->bit_size / 8, .align_offset = 0,
		.range_base = ubo_off, .range = old->bit_size / 8);
	nir_def_rewrite_uses(old, val);
	return true;
}

static unsigned
mn_type_size_vec4(const struct glsl_type *type, bool bindless)
{
	(void)bindless;
	return glsl_count_attribute_slots(type, false);
}

static void
mn_upload_stage_descs(struct mn_device *dev, struct mn_stage *st, const void *bin, size_t bin_sz)
{
	if (!bin_sz)
		return;
	pthread_mutex_lock(&dev->static_lock);
	struct mn_ptr code = mn_pool_alloc(&dev->exec_pool, bin_sz, 128);
	memcpy(code.cpu, bin, bin_sz);
	st->bin_gpu = code.gpu;
	st->bin_size = (uint32_t)bin_sz;

	/* Primary SHADER_PROGRAM */
	struct mn_ptr spd = mn_pool_alloc(&dev->static_pool, pan_size(SHADER_PROGRAM), 64);
	pan_cast_and_pack(spd.cpu, SHADER_PROGRAM, cfg) {
		cfg.stage = pan_shader_stage(&st->pan_info);
		if (cfg.stage == MALI_SHADER_STAGE_FRAGMENT) {
			cfg.fragment_coverage_bitmask_type = MALI_COVERAGE_BITMASK_TYPE_GL;
			cfg.requires_helper_threads = st->pan_info.contains_barrier;
		} else if (cfg.stage == MALI_SHADER_STAGE_VERTEX) {
			cfg.vertex_warp_limit = MALI_WARP_LIMIT_HALF;
		}
		cfg.register_allocation = pan_register_allocation(st->pan_info.work_reg_count);
		cfg.binary = st->bin_gpu;
		cfg.preload.r48_r63 = (st->pan_info.preload >> 48);
		cfg.flush_to_zero_mode = MALI_FLUSH_TO_ZERO_MODE_PRESERVE_SUBNORMALS;
	}
	st->spd_gpu = spd.gpu;

	if (st->stage == MESA_SHADER_VERTEX) {
		/* Triangles variant (no_psiz_offset) */
		struct mn_ptr spd_tri = mn_pool_alloc(&dev->static_pool, pan_size(SHADER_PROGRAM), 64);
		pan_cast_and_pack(spd_tri.cpu, SHADER_PROGRAM, cfg) {
			cfg.stage = MALI_SHADER_STAGE_VERTEX;
			cfg.vertex_warp_limit = MALI_WARP_LIMIT_HALF;
			cfg.register_allocation = pan_register_allocation(st->pan_info.work_reg_count);
			cfg.binary = st->bin_gpu + st->pan_info.vs.no_psiz_offset;
			cfg.preload.r48_r63 = (st->pan_info.preload >> 48);
			cfg.flush_to_zero_mode = MALI_FLUSH_TO_ZERO_MODE_PRESERVE_SUBNORMALS;
		}
		st->spd_tri_gpu = spd_tri.gpu;

		if (st->pan_info.vs.secondary_enable) {
			struct mn_ptr spd_v = mn_pool_alloc(&dev->static_pool, pan_size(SHADER_PROGRAM), 64);
			pan_cast_and_pack(spd_v.cpu, SHADER_PROGRAM, cfg) {
				cfg.stage = MALI_SHADER_STAGE_VERTEX;
				cfg.vertex_warp_limit = MALI_WARP_LIMIT_FULL;
				cfg.register_allocation = pan_register_allocation(st->pan_info.vs.secondary_work_reg_count);
				cfg.binary = st->bin_gpu + st->pan_info.vs.secondary_offset;
				cfg.preload.r48_r63 = (st->pan_info.vs.secondary_preload >> 48);
				cfg.flush_to_zero_mode = MALI_FLUSH_TO_ZERO_MODE_PRESERVE_SUBNORMALS;
			}
			st->spd_vary_gpu = spd_v.gpu;
		}
	}

	/* LOCAL_STORAGE descriptor (TLS / WLS) */
	struct pan_tls_info tls_info = {0};
	if (st->pan_info.tls_size) {
		unsigned tpc = pan_query_thread_tls_alloc(&dev->kdev->props);
		unsigned cores = pan_query_core_id_range(&dev->kdev->props);
		if (!tpc) tpc = 2048;
		if (!cores) cores = 16;
		size_t tls_sz = pan_get_total_stack_size(st->pan_info.tls_size, tpc, cores);
		tls_sz = ALIGN_POT(tls_sz, dev->page_size);
		if (!dev->tls_bo || dev->tls_bo_bytes < tls_sz) {
			struct mn_bo *tbo = mn_bo_alloc(dev, tls_sz, PAN_KMOD_BO_FLAG_NO_MMAP, false);
			if (tbo) {
				/* Keep old BO alive for any in-flight draws; leak-free on device close */
				dev->tls_bo = tbo;
				dev->tls_bo_bytes = tbo->size;
			}
		}
		if (dev->tls_bo) {
			tls_info.tls.ptr = dev->tls_bo->gpu;
			tls_info.tls.size = st->pan_info.tls_size;
		}
	}
	struct mn_ptr tls_p = mn_pool_alloc(&dev->static_pool, pan_size(LOCAL_STORAGE), 64);
	GENX(pan_emit_tls)(&tls_info, tls_p.cpu);
	st->tls_gpu = tls_p.gpu;
	pthread_mutex_unlock(&dev->static_lock);
}

static enum mali_wrap_mode
mn_air_wrap(enum air_sampler_address a)
{
	switch (a) {
	case AIR_SAMPLER_CLAMP_TO_EDGE: return MALI_WRAP_MODE_CLAMP_TO_EDGE;
	case AIR_SAMPLER_REPEAT: return MALI_WRAP_MODE_REPEAT;
	case AIR_SAMPLER_MIRRORED_REPEAT: return MALI_WRAP_MODE_MIRRORED_REPEAT;
	case AIR_SAMPLER_CLAMP_TO_ZERO:
	case AIR_SAMPLER_CLAMP_TO_BORDER:
	default: return MALI_WRAP_MODE_CLAMP_TO_BORDER;
	}
}

static void
mn_pack_air_sampler(const struct air_sampler_state *as, struct mali_sampler_packed *out)
{
	pan_pack(out, SAMPLER, cfg) {
		cfg.magnify_nearest = (as->mag_filter == AIR_SAMPLER_NEAREST);
		cfg.minify_nearest = (as->min_filter == AIR_SAMPLER_NEAREST);
		cfg.mipmap_mode = (as->mip_filter == AIR_SAMPLER_MIP_LINEAR) ? MALI_MIPMAP_MODE_TRILINEAR
		                : (as->mip_filter == AIR_SAMPLER_MIP_NEAREST) ? MALI_MIPMAP_MODE_NEAREST
		                                                              : MALI_MIPMAP_MODE_NONE;
		cfg.normalized_coordinates = !as->pixel_coord;
		cfg.wrap_mode_s = mn_air_wrap(as->address[0]);
		cfg.wrap_mode_t = mn_air_wrap(as->address[1]);
		cfg.wrap_mode_r = mn_air_wrap(as->address[2]);
		float lmin = _mesa_half_to_float(as->lod_min);
		float lmax = _mesa_half_to_float(as->lod_max);
		cfg.minimum_lod = (uint16_t)(CLAMP(lmin, 0.0f, 32.0f) * 256.0f);
		cfg.maximum_lod = (uint16_t)(CLAMP(lmax, 0.0f, 32.0f) * 256.0f);
		cfg.maximum_anisotropy = as->max_anisotropy ? as->max_anisotropy : 1;
		cfg.compare_function = MALI_FUNC_ALWAYS;
		if (as->address[0] != AIR_SAMPLER_CLAMP_TO_ZERO && as->border_color == 1) {
			cfg.border_color_a = 0x3f800000u;
		} else if (as->address[0] != AIR_SAMPLER_CLAMP_TO_ZERO && as->border_color == 2) {
			cfg.border_color_r = 0x3f800000u;
			cfg.border_color_g = 0x3f800000u;
			cfg.border_color_b = 0x3f800000u;
			cfg.border_color_a = 0x3f800000u;
		}
	}
}

/* Preprocess + lower IO + remap resource slots (before varying collection & postprocess) */
static bool mn_lower_tess_instr(nir_builder *b, nir_instr *instr, void *data);

/* A constant table of the shader's own (load_constant): the compiler appends nir->constant_data to the program, and
 * load_constant_base_ptr is where that is. It has nothing for load_constant itself. */
static bool
mn_lower_load_constant(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
	(void)data;
	if (in->intrinsic != nir_intrinsic_load_constant)
		return false;
	b->cursor = nir_before_instr(&in->instr);
	nir_def *off = nir_iadd_imm(b, in->src[0].ssa, nir_intrinsic_base(in));
	nir_def *at = nir_iadd(b, nir_load_constant_base_ptr(b, 1, 64), nir_u2u64(b, off));
	nir_def *v = nir_load_global_constant(b, in->def.num_components, in->def.bit_size, at,
					      .access = ACCESS_CAN_REORDER | ACCESS_NON_WRITEABLE,
					      .align_mul = nir_intrinsic_align_mul(in),
					      .align_offset = nir_intrinsic_align_offset(in));
	nir_def_replace(&in->def, v);
	return true;
}

bool
mn_prepare_nir_stage(struct mn_device *dev, nir_shader *nir, struct mn_stage *st)
{
	st->stage = nir->info.stage;

	/* Bake inline constexpr samplers and count textures/samplers from AIR metadata */
	for (unsigned i = 0; i < st->air_info.num_resources; i++) {
		const struct air_resource *res = &st->air_info.resources[i];
		if (res->kind == AIR_RESOURCE_TEXTURE) {
			if (res->index + 1 > st->n_tex) st->n_tex = res->index + 1;
		} else if (res->kind == AIR_RESOURCE_SAMPLER) {
			if (res->index + 1 > st->n_samp) st->n_samp = res->index + 1;
			if (res->inline_sampler && res->index < 32) {
				st->inline_samp_mask |= (1u << res->index);
				mn_pack_air_sampler(&res->sampler, &st->inline_samp_desc[res->index]);
			}
		}
	}

	/* Also scan NIR tex instructions (for internal shaders without AIR metadata) */
	nir_foreach_function_impl(impl, nir) {
		nir_foreach_block(blk, impl) {
			nir_foreach_instr(instr, blk) {
				if (instr->type == nir_instr_type_tex) {
					nir_tex_instr *tex = nir_instr_as_tex(instr);
					if (tex->texture_index + 1 > st->n_tex)
						st->n_tex = tex->texture_index + 1;
					if (nir_tex_instr_need_sampler(tex) && tex->sampler_index + 1 > st->n_samp)
						st->n_samp = tex->sampler_index + 1;
				}
			}
		}
	}

	/* Compact Metal buffer/image slots to 0..14 */
	struct mn_remap_ctx rctx = { .st = st };
	NIR_PASS(_, nir, nir_shader_intrinsics_pass, mn_lower_image_intr, nir_metadata_control_flow, NULL);
	mn_remap_image_array(nir, &rctx);
	NIR_PASS(_, nir, nir_shader_intrinsics_pass, mn_remap_intr, nir_metadata_control_flow, &rctx);
	if (rctx.why[0]) {
		mn_fail("%s", rctx.why);
		return false;
	}
	for (unsigned i = 0; i < st->air_info.num_resources; i++) {
		const struct air_resource *res = &st->air_info.resources[i];
		for (unsigned k = 0; res->level_of_plus1 && k < st->n_img; k++) {
			if (st->img[k].metal == res->index) {
				st->img[k].level_of_plus1 = res->level_of_plus1;
				st->img[k].level = res->level;
			}
		}
	}

	/* Vertex inputs MUST keep driver_location = Metal [[attribute(n)]] index!
	 * Only assign output locations for VS, and in+out for FS. */
	if (nir->info.stage == MESA_SHADER_VERTEX) {
		nir_foreach_shader_in_variable(var, nir) {
			if (var->data.location >= VERT_ATTRIB_GENERIC0)
				var->data.driver_location = var->data.location - VERT_ATTRIB_GENERIC0;
		}
		nir_assign_io_var_locations(nir, nir_var_shader_out);
	} else if (nir->info.stage == MESA_SHADER_FRAGMENT) {
		nir_assign_io_var_locations(nir, nir_var_shader_in);
		nir_assign_io_var_locations(nir, nir_var_shader_out);
	}
	nir_shader_gather_info(nir, nir_shader_get_entrypoint(nir));
	st->inputs_mask = (uint32_t)nir->info.inputs_read;
	st->outputs_mask = nir->info.outputs_written;
	st->writes_psiz = (nir->info.outputs_written & BITFIELD64_BIT(VARYING_SLOT_PSIZ)) != 0;
	st->has_fbfetch = (nir->info.stage == MESA_SHADER_FRAGMENT && nir->info.fs.uses_fbfetch_output);

	if (nir->info.stage == MESA_SHADER_TESS_EVAL) {
		nir->info.stage = MESA_SHADER_VERTEX;
		st->stage = MESA_SHADER_VERTEX;
	}
	if (nir->info.stage == MESA_SHADER_VERTEX) {
		NIR_PASS(_, nir, nir_shader_instructions_pass, mn_lower_tess_instr,
		         nir_metadata_control_flow, &st->sysvals);
	}
	/* Scalarize cross-word 16-bit/8-bit ALU vector swizzles before Panfrost
	 * re-vectorizes valid Valhall pairs (fixes bi_alu_src_index assert in
	 * renderDisparity / correctGTC / MPSCNNPooling). */
	NIR_PASS(_, nir, nir_lower_alu_to_scalar, NULL, NULL);
	NIR_PASS(_, nir, nir_shader_intrinsics_pass, mn_lower_load_constant, nir_metadata_control_flow, NULL);
	/*
	 * Metal's [[position]] is the pixel's centre; the compiler's own lowering gives the pixel's whole number and leaves the
	 * half to its caller. Without it CoreAnimation's paths covered each row half a pixel off, and where two pieces of an
	 * edge met, up to half a row was missing: hairlines beside SVG, canvas and icons (2026-12-22).
	 */
	if (nir->info.stage == MESA_SHADER_FRAGMENT && !nir->info.internal) {
		NIR_PASS(_, nir, nir_lower_system_values);
		NIR_PASS(_, nir, nir_lower_wpos_center);
	}
	pan_preprocess_nir(nir, dev->gpu_id);
	if (!nir->info.io_lowered && nir->info.stage != MESA_SHADER_COMPUTE) {
		NIR_PASS(_, nir, nir_lower_indirect_derefs_to_if_else_trees,
		         nir_var_shader_in | nir_var_shader_out, UINT32_MAX);
		NIR_PASS(_, nir, nir_lower_io, nir_var_shader_in | nir_var_shader_out,
		         mn_type_size_vec4, nir_lower_io_use_interpolated_input_intrinsics);
		NIR_PASS(_, nir, nir_opt_constant_folding);
	}

	/* Lower Valhall resource table handles */
	NIR_PASS(_, nir, nir_shader_instructions_pass, mn_lower_res_instr, nir_metadata_control_flow, NULL);
	return true;
}

/* ---------- On-disk Valhall shader binary cache ---------- */
#define MN_SHCACHE_MAGIC 0x4d4e5343u /* 'MNSC' */
#define MN_SHCACHE_VER   9u

struct mn_stage_disk {
	uint32_t stage;
	struct pan_shader_info pan_info;
	struct mn_sysvals sysvals;
	struct mn_bind ubo[MN_MAX_SLOTS];
	struct mn_bind ssbo[MN_MAX_SLOTS];
	struct mn_bind img[MN_MAX_IMG];
	uint32_t n_ubo, n_ssbo, n_img;
	int32_t tg_slot;
	uint32_t n_tex, n_samp;
	uint32_t inline_samp_mask;
	struct mali_sampler_packed inline_samp_desc[32];
	uint32_t inputs_mask;
	uint64_t outputs_mask;
	uint8_t writes_psiz;
	uint8_t has_fbfetch;
	char name[160];
	/* air_shader_info scalars */
	uint32_t num_resources;
	uint32_t num_runtime_addresses;
	uint32_t runtime_address_bindings[8];
	uint8_t has_threadgroup_arg;
	uint32_t threadgroup_arg_base;
	uint32_t num_threadgroup_args;
	uint32_t threadgroup_bytes;
	uint32_t threadgroup_bases_ubo;
	uint32_t bin_size;
};

struct mn_prog_cache_hdr {
	uint32_t magic;
	uint32_t ver;
	uint32_t kind; /* 1 = graphics (vs+fs), 2 = compute (cs) */
	uint32_t local[3];
	uint8_t local_variable;
	uint8_t pad[3];
};

static void
mn_shcache_path(struct mn_device *dev, const uint8_t hash[32], char *out, size_t out_sz)
{
	char hex[33];
	static const char hd[] = "0123456789abcdef";
	for (int i = 0; i < 16; i++) {
		hex[i * 2]     = hd[hash[i] >> 4];
		hex[i * 2 + 1] = hd[hash[i] & 0xf];
	}
	hex[32] = 0;
	snprintf(out, out_sz, "%s/mn-sh/%s.bin", dev->cache_dir, hex);
}

static void
mn_hash_constants(struct mesa_blake3 *ctx, const hakios_metal_constant *c, unsigned nc)
{
	_mesa_blake3_update(ctx, &nc, sizeof(nc));
	/* field by field: the structure has four bytes of padding, whatever the stack held. Hashed whole, a function with constants
	 * had a new key at each launch and each use: compiled again every time, and one more file (2026-12-22) */
	for (unsigned i = 0; c && i < nc; i++) {
		const uint64_t v[5] = { c[i].index, c[i].bits, c[i].more[0], c[i].more[1], c[i].more[2] };
		_mesa_blake3_update(ctx, v, sizeof(v));
	}
}

static void
mn_hash_linked(struct mesa_blake3 *ctx, const hakios_metal_linked *l, unsigned nl)
{
	_mesa_blake3_update(ctx, &nl, sizeof(nl));
	for (unsigned i = 0; i < nl; i++) {
		size_t nlen = l[i].name ? strlen(l[i].name) : 0;
		_mesa_blake3_update(ctx, &nlen, sizeof(nlen));
		if (nlen) _mesa_blake3_update(ctx, l[i].name, nlen);
		_mesa_blake3_update(ctx, &l[i].size, sizeof(l[i].size));
		if (l[i].size && l[i].bitcode) _mesa_blake3_update(ctx, l[i].bitcode, l[i].size);
	}
}

static bool
mn_stage_write_disk(FILE *fp, const struct mn_stage *st, const void *bin, size_t bin_sz)
{
	struct mn_stage_disk d = {0};
	d.stage = (uint32_t)st->stage;
	d.pan_info = st->pan_info;
	d.sysvals = st->sysvals;
	memcpy(d.ubo, st->ubo, sizeof(d.ubo));
	memcpy(d.ssbo, st->ssbo, sizeof(d.ssbo));
	memcpy(d.img, st->img, sizeof(d.img));
	d.n_ubo = st->n_ubo; d.n_ssbo = st->n_ssbo; d.n_img = st->n_img;
	d.tg_slot = st->tg_slot;
	d.n_tex = st->n_tex; d.n_samp = st->n_samp;
	d.inline_samp_mask = st->inline_samp_mask;
	memcpy(d.inline_samp_desc, st->inline_samp_desc, sizeof(d.inline_samp_desc));
	d.inputs_mask = st->inputs_mask;
	d.outputs_mask = st->outputs_mask;
	d.writes_psiz = st->writes_psiz ? 1 : 0;
	d.has_fbfetch = st->has_fbfetch ? 1 : 0;
	memcpy(d.name, st->name, sizeof(d.name));
	d.num_resources = st->air_info.num_resources;
	d.num_runtime_addresses = st->air_info.num_runtime_addresses;
	memcpy(d.runtime_address_bindings, st->air_info.runtime_address_bindings,
	       sizeof(d.runtime_address_bindings));
	d.has_threadgroup_arg = st->air_info.has_threadgroup_arg ? 1 : 0;
	d.threadgroup_arg_base = st->air_info.threadgroup_arg_base;
	d.num_threadgroup_args = st->air_info.num_threadgroup_args;
	d.threadgroup_bytes = st->air_info.threadgroup_bytes;
	d.threadgroup_bases_ubo = st->air_info.threadgroup_bases_ubo;
	d.bin_size = (uint32_t)bin_sz;

	if (fwrite(&d, sizeof(d), 1, fp) != 1) return false;
	if (d.num_resources && st->air_info.resources) {
		if (fwrite(st->air_info.resources, sizeof(struct air_resource), d.num_resources, fp) != d.num_resources)
			return false;
	}
	if (bin_sz && fwrite(bin, 1, bin_sz, fp) != bin_sz) return false;
	return true;
}

static bool
mn_stage_read_disk(struct mn_device *dev, FILE *fp, struct mn_stage *st)
{
	struct mn_stage_disk d;
	if (fread(&d, sizeof(d), 1, fp) != 1) return false;
	if (d.bin_size == 0 || d.bin_size > 8 * 1024 * 1024 || d.num_resources > 256) return false;

	st->stage = (mesa_shader_stage)d.stage;
	st->pan_info = d.pan_info;
	st->sysvals = d.sysvals;
	memcpy(st->ubo, d.ubo, sizeof(st->ubo));
	memcpy(st->ssbo, d.ssbo, sizeof(st->ssbo));
	memcpy(st->img, d.img, sizeof(st->img));
	st->n_ubo = d.n_ubo; st->n_ssbo = d.n_ssbo; st->n_img = d.n_img;
	st->tg_slot = d.tg_slot;
	st->n_tex = d.n_tex; st->n_samp = d.n_samp;
	st->inline_samp_mask = d.inline_samp_mask;
	memcpy(st->inline_samp_desc, d.inline_samp_desc, sizeof(st->inline_samp_desc));
	st->inputs_mask = d.inputs_mask;
	st->outputs_mask = d.outputs_mask;
	st->writes_psiz = d.writes_psiz != 0;
	st->has_fbfetch = d.has_fbfetch != 0;
	memcpy(st->name, d.name, sizeof(st->name));

	st->air_mem = ralloc_context(NULL);
	st->air_info.num_resources = d.num_resources;
	st->air_info.num_runtime_addresses = d.num_runtime_addresses;
	memcpy(st->air_info.runtime_address_bindings, d.runtime_address_bindings,
	       sizeof(st->air_info.runtime_address_bindings));
	st->air_info.has_threadgroup_arg = d.has_threadgroup_arg != 0;
	st->air_info.threadgroup_arg_base = d.threadgroup_arg_base;
	st->air_info.num_threadgroup_args = d.num_threadgroup_args;
	st->air_info.threadgroup_bytes = d.threadgroup_bytes;
	st->air_info.threadgroup_bases_ubo = d.threadgroup_bases_ubo;
	if (d.num_resources) {
		st->air_info.resources = rzalloc_array(st->air_mem, struct air_resource, d.num_resources);
		if (fread(st->air_info.resources, sizeof(struct air_resource), d.num_resources, fp) != d.num_resources)
			return false;
		for (unsigned i = 0; i < d.num_resources; i++)
			st->air_info.resources[i].type_name = NULL;
	}

	void *bin = malloc(d.bin_size);
	if (!bin) return false;
	if (fread(bin, 1, d.bin_size, fp) != d.bin_size) {
		free(bin);
		return false;
	}
	mn_upload_stage_descs(dev, st, bin, d.bin_size);
	free(bin);
	return true;
}

/* Check /private/var/db/hakios-metal-cache/bad-shaders.txt (known Panfrost compiler crashers) */
static bool
mn_is_bad_shader(const char *name)
{
	if (!name || !name[0]) return false;
	FILE *fp = fopen("/private/var/db/hakios-metal-cache/bad-shaders.txt", "r");
	if (!fp) return false;
	char line[256];
	bool bad = false;
	while (fgets(line, sizeof(line), fp)) {
		size_t n = strlen(line);
		while (n && (line[n - 1] == '\n' || line[n - 1] == '\r' || line[n - 1] == ' '))
			line[--n] = 0;
		if (n && strcmp(line, name) == 0) {
			bad = true;
			break;
		}
	}
	fclose(fp);
	return bad;
}

static bool
mn_lower_tess_instr(nir_builder *b, nir_instr *instr, void *data)
{
	if (instr->type != nir_instr_type_intrinsic)
		return false;
	nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
	struct mn_sysvals *sv = data;
	nir_def *old = &in->def;

	if (in->intrinsic == nir_intrinsic_load_primitive_id &&
	    b->shader->info.stage == MESA_SHADER_VERTEX) {
		unsigned id = mn_add_sysval(sv, MN_SV_TESS_INFO, 0);
		unsigned ubo_off = id * 16u;
		b->cursor = nir_after_instr(instr);
		nir_def *ti = nir_load_ubo(
			b, 4, 32,
			nir_imm_int(b, MN_UBO_SYSVALS),
			nir_imm_int(b, ubo_off),
			.align_mul = 4, .align_offset = 0,
			.range_base = ubo_off, .range = 16);
		nir_def *vpp = nir_umax(b, nir_channel(b, ti, 1), nir_imm_int(b, 1));
		nir_def *pstart = nir_channel(b, ti, 3);
		nir_def *vid = nir_load_vertex_id(b);
		nir_def *pid = nir_iadd(b, pstart, nir_udiv(b, vid, vpp));
		nir_def_rewrite_uses(old, pid);
		nir_instr_remove(instr);
		return true;
	}
	if (in->intrinsic == nir_intrinsic_load_tess_coord ||
	    in->intrinsic == nir_intrinsic_load_tess_coord_xy) {
		unsigned id = mn_add_sysval(sv, MN_SV_TESS_INFO, 0);
		unsigned ubo_off = id * 16u;
		b->cursor = nir_after_instr(instr);
		nir_def *ti = nir_load_ubo(
			b, 4, 32,
			nir_imm_int(b, MN_UBO_SYSVALS),
			nir_imm_int(b, ubo_off),
			.align_mul = 4, .align_offset = 0,
			.range_base = ubo_off, .range = 16);
		nir_def *segs = nir_umax(b, nir_channel(b, ti, 0), nir_imm_int(b, 1));
		nir_def *vpp = nir_umax(b, nir_channel(b, ti, 1), nir_imm_int(b, 1));
		nir_def *is_tri = nir_ine_imm(b, nir_channel(b, ti, 2), 0);
		nir_def *vid = nir_load_vertex_id(b);
		nir_def *lv = nir_umod(b, vid, vpp);
		nir_def *fsegs = nir_u2f32(b, segs);

		/* Quad: 6 verts per cell (0,0)-(1,0)-(0,1), (1,0)-(1,1)-(0,1) */
		nir_def *qcell = nir_udiv_imm(b, lv, 6);
		nir_def *qcor = nir_umod_imm(b, lv, 6);
		nir_def *qcx = nir_umod(b, qcell, segs);
		nir_def *qcy = nir_udiv(b, qcell, segs);
		nir_def *qdx = nir_b2i32(b, nir_ior(b,
			nir_ieq_imm(b, qcor, 1),
			nir_ior(b, nir_ieq_imm(b, qcor, 3), nir_ieq_imm(b, qcor, 4))));
		nir_def *qdy = nir_b2i32(b, nir_ior(b,
			nir_ieq_imm(b, qcor, 2),
			nir_ior(b, nir_ieq_imm(b, qcor, 4), nir_ieq_imm(b, qcor, 5))));
		nir_def *qu = nir_fdiv(b, nir_u2f32(b, nir_iadd(b, qcx, qdx)), fsegs);
		nir_def *qv = nir_fdiv(b, nir_u2f32(b, nir_iadd(b, qcy, qdy)), fsegs);

		/* Triangle: segs*segs sub-triangles, 3 verts each */
		nir_def *tcell = nir_udiv_imm(b, lv, 3);
		nir_def *tcor = nir_umod_imm(b, lv, 3);
		nir_def *tcx = nir_umod(b, tcell, segs);
		nir_def *tcy = nir_udiv(b, tcell, segs);
		nir_def *upper = nir_uge(b, nir_iadd(b, tcx, tcy), segs);
		nir_def *sx = nir_isub(b, segs, tcx);
		nir_def *sy = nir_isub(b, segs, tcy);
		nir_def *ux_lo = nir_iadd(b, tcx, nir_b2i32(b, nir_ieq_imm(b, tcor, 1)));
		nir_def *uy_lo = nir_iadd(b, tcy, nir_b2i32(b, nir_ieq_imm(b, tcor, 2)));
		nir_def *ux_hi = nir_isub(b, sx, nir_b2i32(b, nir_ieq_imm(b, tcor, 0)));
		nir_def *uy_hi = nir_isub(b, sy, nir_b2i32(b, nir_ieq_imm(b, tcor, 1)));
		nir_def *tu = nir_fdiv(b, nir_u2f32(b, nir_bcsel(b, upper, ux_hi, ux_lo)), fsegs);
		nir_def *tv = nir_fdiv(b, nir_u2f32(b, nir_bcsel(b, upper, uy_hi, uy_lo)), fsegs);
		nir_def *tw = nir_fsub(b, nir_imm_float(b, 1.0f), nir_fadd(b, tu, tv));

		nir_def *u = nir_bcsel(b, is_tri, tu, qu);
		nir_def *v = nir_bcsel(b, is_tri, tv, qv);
		nir_def *w = nir_bcsel(b, is_tri, tw, nir_imm_float(b, 0.0f));
		nir_def *tc = nir_vec3(b, u, v, w);
		if (old->num_components == 2)
			tc = nir_trim_vector(b, tc, 2);
		nir_def_rewrite_uses(old, tc);
		nir_instr_remove(instr);
		return true;
	}
	return false;
}

/* Postprocess + sysvals + Valhall compile + upload */
bool
mn_finish_nir_stage_bin(struct mn_device *dev, nir_shader *nir, struct mn_stage *st,
                        const struct pan_varying_layout *vary_layout, bool skip_vp,
                        struct util_dynarray *keep_bin)
{
	if (mn_is_bad_shader(st->name)) {
		mn_fail("bad-shaders.txt: refusing %s", st->name);
		return false;
	}
	extern _Thread_local const char *mn_compiling_shader;
	mn_compiling_shader = st->name;
	struct pan_varying_layout local_vary = {0};
	if (nir->info.stage == MESA_SHADER_VERTEX && !vary_layout) {
		pan_varying_collect_formats(&local_vary, nir, dev->gpu_id);
		pan_build_varying_layout_compact(&local_vary, nir, dev->gpu_id);
		vary_layout = &local_vary;
	}

	struct pan_compile_inputs in = {
		.gpu_id = dev->gpu_id,
		.gpu_variant = dev->gpu_variant,
		.is_blit = nir->info.internal && nir->info.stage == MESA_SHADER_FRAGMENT,
		.no_idvs = nir->info.internal && nir->info.stage == MESA_SHADER_FRAGMENT,
		.skip_viewport_transform = skip_vp,
		.varying_layout = vary_layout,
		.robust_descriptors = true,
	};
	pan_postprocess_nir(nir, &in, &st->pan_info);

	if (nir->info.stage == MESA_SHADER_VERTEX) {
		NIR_PASS(_, nir, nir_inline_sysval,
		         nir_intrinsic_load_noperspective_varyings_pan, 0);
	}

	/* Lower sysvals into MN_UBO_SYSVALS (slot 15), pushed into FAU */
	NIR_PASS(_, nir, nir_shader_instructions_pass, mn_lower_sysval_instr,
	         nir_metadata_control_flow, &st->sysvals);

	unsigned min_ubos = st->sysvals.count ? (MN_UBO_SYSVALS + 1) : st->n_ubo;
	/*
	 * At least one: bi_pick_blend_constants marks UBO 1 (the Gallium driver's system values, always there) in an array of
	 * num_ubos + 1, so a fragment shader with no buffer at all wrote a bit past the end of a 4608-byte allocation, into
	 * whatever the heap had next: malloc's free-list checksum aborts, and deaths with no reason of their own.
	 */
	min_ubos = MAX2(min_ubos, 1u);
	if (nir->info.num_ubos < min_ubos)
		nir->info.num_ubos = min_ubos;

	in.fau.pushable_ubos = (nir->info.internal ? 0u : BITFIELD_MASK(MIN2(MAX2(st->n_ubo, 1u), MN_UBO_SYSVALS))) |
	                       (st->sysvals.count ? BITFIELD_BIT(MN_UBO_SYSVALS) : 0u);
	in.fau.promote_immediates = !nir->info.internal;

	struct util_dynarray bin = UTIL_DYNARRAY_INIT;
	pan_shader_compile(nir, &in, &bin, &st->pan_info);
	if (!bin.size && nir->info.internal && nir->info.stage == MESA_SHADER_FRAGMENT) {
		/* no fragment function (depth, stencil only): no code, and the draw names no fragment shader (spd_gpu 0) */
		mn_compiling_shader = NULL;
		return true;
	}
	if (!bin.size) {
		util_dynarray_fini(&bin);
		mn_fail("pan_shader_compile produced empty binary for %s", st->name);
		return false;
	}

	mn_upload_stage_descs(dev, st, bin.data, bin.size);
	mn_compiling_shader = NULL;
	if (keep_bin) {
		*keep_bin = bin;
	} else {
		util_dynarray_fini(&bin);
	}
	return true;
}

bool
mn_finish_nir_stage(struct mn_device *dev, nir_shader *nir, struct mn_stage *st,
                    const struct pan_varying_layout *vary_layout, bool skip_vp)
{
	return mn_finish_nir_stage_bin(dev, nir, st, vary_layout, skip_vp, NULL);
}

/* Compile a standalone NIR shader through our Valhall v11 pipeline */
static bool
mn_compile_nir_stage(struct mn_device *dev, nir_shader *nir, struct mn_stage *st,
                     const struct pan_varying_layout *vary_layout, bool skip_vp)
{
	if (!mn_prepare_nir_stage(dev, nir, st))
		return false;
	return mn_finish_nir_stage(dev, nir, st, vary_layout, skip_vp);
}

/* below: fragment stages of this many instruction words may be specialised (the plug-in's hm_spec_words asks from 4096 on) */
#define MN_SPEC_WORDS 1024

static unsigned
mn_air_constants(void *mem, const void *bitcode, size_t size, const hakios_metal_constant *constants, unsigned nconst,
                 struct air_constant_value **out)
{
	struct air_constant_value *vals = NULL;
	unsigned nvals = air_module_function_constants(mem, bitcode, size, &vals);
	for (unsigned i = 0; i < nconst; i++) {
		for (unsigned k = 0; k < nvals; k++) {
			if (vals[k].index == constants[i].index) {
				vals[k].bits = constants[i].bits;
				memcpy(vals[k].more, constants[i].more, sizeof(vals[k].more));
				vals[k].supplied = true;
			}
		}
	}
	*out = vals;
	return nvals;
}

static void
mn_nir_simplify(nir_shader *s)
{
	const nir_opt_peephole_select_options sel = { .limit = 8, .indirect_load_ok = true };
	bool more;
	unsigned rounds = 0;
	do {
		more = false;
		NIR_PASS(more, s, nir_lower_vars_to_ssa);
		NIR_PASS(more, s, nir_opt_copy_prop);
		NIR_PASS(more, s, nir_opt_remove_phis);
		NIR_PASS(more, s, nir_opt_dce);
		NIR_PASS(more, s, nir_opt_dead_cf);
		NIR_PASS(more, s, nir_opt_cse);
		NIR_PASS(more, s, nir_opt_if, nir_opt_if_optimize_phi_true_false);
		NIR_PASS(more, s, nir_opt_peephole_select, &sel);
		NIR_PASS(more, s, nir_opt_constant_folding);
		NIR_PASS(more, s, nir_opt_algebraic);
		NIR_PASS(more, s, nir_opt_undef);
		NIR_PASS(more, s, nir_opt_dead_write_vars);
		NIR_PASS(more, s, nir_opt_loop_unroll);
	} while (more && ++rounds < 32);
}

static nir_shader *
mn_air_to_nir(struct mn_device *dev, struct mn_stage *st, mesa_shader_stage stage,
              const void *bitcode, size_t size,
              const hakios_metal_constant *constants, unsigned nconst,
              const hakios_metal_linked *linked, unsigned nlinked)
{
	st->air_mem = ralloc_context(NULL);
	struct air_constant_value *vals = NULL;
	unsigned nvals = mn_air_constants(st->air_mem, bitcode, size, constants, nconst, &vals);
	struct air_stitch_function *lfns = NULL;
	if (nlinked) {
		lfns = rzalloc_array(st->air_mem, struct air_stitch_function, nlinked);
		for (unsigned i = 0; i < nlinked; i++) {
			lfns[i].name = linked[i].name;
			lfns[i].bitcode = linked[i].bitcode;
			lfns[i].size = linked[i].size;
		}
	}
	struct air_to_nir_options opts = {
		.constants = vals,
		.num_constants = nvals,
		.linked = lfns,
		.num_linked = nlinked,
	};
	const nir_shader_compiler_options *no =
		pan_get_nir_shader_compiler_options(dev->arch, stage, false);
	const char *err = NULL;
	nir_shader *s = air_to_nir(st->air_mem, bitcode, size, NULL, &opts, no, &st->air_info, &err);
	if (!s) {
		mn_fail("air_to_nir: %s", err ? err : "failed");
		return NULL;
	}
	if (s->info.name)
		snprintf(st->name, sizeof(st->name), "%s", s->info.name);

	/* Demote duplicate built-in outputs (e.g. QuartzCore point_size_per + point_size_lin) */
	bool demoted = false;
	nir_foreach_shader_out_variable(var, s) {
		if (stage == MESA_SHADER_VERTEX && var->data.location >= VARYING_SLOT_VAR0) continue;
		nir_foreach_shader_out_variable(later, s) {
			if (later == var) break;
			if (later->data.mode == nir_var_shader_out && later->data.location == var->data.location &&
			    later->data.index == var->data.index) {
				later->data.mode = nir_var_shader_temp;
				demoted = true;
			}
		}
	}
	/*
	 * A vertex function that returns nothing (transform feedback: it only writes buffers): the hardware still takes a
	 * position from it, so one that is outside of every view.
	 */
	if (stage == MESA_SHADER_VERTEX && !nir_find_variable_with_location(s, nir_var_shader_out, VARYING_SLOT_POS)) {
		nir_variable *pos = nir_variable_create(s, nir_var_shader_out, glsl_vec4_type(), "mn_no_position");
		nir_builder pb = nir_builder_at(nir_after_impl(nir_shader_get_entrypoint(s)));

		pos->data.location = VARYING_SLOT_POS;
		nir_store_var(&pb, pos, nir_imm_vec4(&pb, -3.0f, -3.0f, -3.0f, 1.0f), 0xf);
	}
	if (demoted) {
		nir_fixup_deref_modes(s);
		NIR_PASS(_, s, nir_lower_vars_to_ssa);
		NIR_PASS(_, s, nir_remove_dead_variables, nir_var_shader_temp, NULL);
	}

	/* Standard AIR -> NIR optimization loop */
	NIR_PASS(_, s, nir_lower_system_values);
	if (stage == MESA_SHADER_COMPUTE) {
		NIR_PASS(_, s, nir_shader_intrinsics_pass, mn_lower_grid_base, nir_metadata_control_flow, NULL);
		NIR_PASS(_, s, nir_lower_compute_system_values, NULL);
	}
	if (s->scratch_size)
		NIR_PASS(_, s, nir_lower_scratch_to_var);
	mn_nir_simplify(s);

	return s;
}

/* Match FS input varying slots to VS output slots by Metal varying name (air_info.varyings) */
static void
mn_link_varyings_by_name(const struct mn_stage *vs_st, const struct mn_stage *fs_st, nir_shader *fs)
{
	uint64_t taken = 0;
	for (unsigned i = 0; i < vs_st->air_info.num_varyings; i++) {
		unsigned s = vs_st->air_info.varyings[i].slot;
		if (s >= VARYING_SLOT_VAR0 && s < VARYING_SLOT_VAR0 + 32)
			taken |= 1ull << (s - VARYING_SLOT_VAR0);
	}
	unsigned spare = 31;
	nir_foreach_shader_in_variable(var, fs) {
		if (var->data.location < VARYING_SLOT_VAR0)
			continue;
		const char *name = NULL;
		for (unsigned i = 0; i < fs_st->air_info.num_varyings; i++) {
			if (fs_st->air_info.varyings[i].slot == (unsigned)var->data.location) {
				name = fs_st->air_info.varyings[i].name;
				break;
			}
		}
		if (!name)
			continue;
		int to = -1;
		for (unsigned i = 0; name && i < vs_st->air_info.num_varyings; i++) {
			if (vs_st->air_info.varyings[i].name &&
			    strcmp(vs_st->air_info.varyings[i].name, name) == 0) {
				to = (int)vs_st->air_info.varyings[i].slot;
				break;
			}
		}
		if (to < 0) {
			while (spare > 0 && (taken & (1ull << spare)))
				spare--;
			to = VARYING_SLOT_VAR0 + (int)spare;
			taken |= 1ull << spare;
		}
		var->data.location = to;
	}
}

static void
mn_stage_free(struct mn_stage *st)
{
	if (!st) return;
	if (st->air_mem)
		ralloc_free(st->air_mem);
	free(st);
}

/* ---------- Render Program (baked SHADER_PROGRAM + BLEND + ATTRIBUTE) ---------- */
void mn_program_ref(struct mn_program *p) { if (p) atomic_fetch_add(&p->refcnt, 1); }
void mn_program_unref(struct mn_program *p) {
	if (!p) return;
	if (atomic_fetch_sub(&p->refcnt, 1) > 1) return;
	if (p->base)
		mn_program_unref(p->base);
	else
		mn_stage_free(p->vs);
	mn_stage_free(p->vs_iface);
	mn_stage_free(p->fs);
	free(p);
}

static enum pipe_blend_func
mn_blend_op(unsigned op)
{
	switch (op) {
	case 0: return PIPE_BLEND_ADD;
	case 1: return PIPE_BLEND_SUBTRACT;
	case 2: return PIPE_BLEND_REVERSE_SUBTRACT;
	case 3: return PIPE_BLEND_MIN;
	case 4: return PIPE_BLEND_MAX;
	default: return PIPE_BLEND_ADD;
	}
}

static enum pipe_blendfactor
mn_blend_factor(unsigned f)
{
	switch (f) {
	case 0:  return PIPE_BLENDFACTOR_ZERO;
	case 1:  return PIPE_BLENDFACTOR_ONE;
	case 2:  return PIPE_BLENDFACTOR_SRC_COLOR;
	case 3:  return PIPE_BLENDFACTOR_INV_SRC_COLOR;
	case 4:  return PIPE_BLENDFACTOR_SRC_ALPHA;
	case 5:  return PIPE_BLENDFACTOR_INV_SRC_ALPHA;
	case 6:  return PIPE_BLENDFACTOR_DST_COLOR;
	case 7:  return PIPE_BLENDFACTOR_INV_DST_COLOR;
	case 8:  return PIPE_BLENDFACTOR_DST_ALPHA;
	case 9:  return PIPE_BLENDFACTOR_INV_DST_ALPHA;
	case 10: return PIPE_BLENDFACTOR_SRC_ALPHA_SATURATE;
	case 11: return PIPE_BLENDFACTOR_CONST_COLOR;
	case 12: return PIPE_BLENDFACTOR_INV_CONST_COLOR;
	case 13: return PIPE_BLENDFACTOR_CONST_ALPHA;
	case 14: return PIPE_BLENDFACTOR_INV_CONST_ALPHA;
	case 15: return PIPE_BLENDFACTOR_SRC1_COLOR;
	case 16: return PIPE_BLENDFACTOR_INV_SRC1_COLOR;
	case 17: return PIPE_BLENDFACTOR_SRC1_ALPHA;
	case 18: return PIPE_BLENDFACTOR_INV_SRC1_ALPHA;
	default: return PIPE_BLENDFACTOR_ONE;
	}
}

static unsigned
mn_color_mask(unsigned mtl_mask)
{
	/* Metal: Red=8, Green=4, Blue=2, Alpha=1 -> Pipe/Mali: R=1, G=2, B=4, A=8 */
	unsigned m = 0;
	if (mtl_mask & 8) m |= 1;
	if (mtl_mask & 4) m |= 2;
	if (mtl_mask & 2) m |= 4;
	if (mtl_mask & 1) m |= 8;
	return m;
}

static bool
mn_blend_factor_uses_const(unsigned f)
{
	return f == 11 || f == 12 || f == 13 || f == 14;
}

void
mn_program_bake_blends(struct mn_program *p, const struct pan_fb_info *fb,
                       struct mn_pool *dyn_pool, const float blend_color[4],
                       uint64_t *out_blend_gpu)
{
	unsigned rt_count = MAX2(fb->rt_count, 1);
	bool uses_const = false;
	for (unsigned i = 0; i < rt_count; i++) {
		const struct mn_blend_cfg *bc = &p->blend[i];
		if (bc->enabled && (mn_blend_factor_uses_const(bc->src_rgb) ||
		                    mn_blend_factor_uses_const(bc->dst_rgb) ||
		                    mn_blend_factor_uses_const(bc->src_alpha) ||
		                    mn_blend_factor_uses_const(bc->dst_alpha))) {
			uses_const = true;
			break;
		}
	}

	bool same = !uses_const && !p->blend_dirty && p->blend_desc_gpu && p->baked_rt_count == rt_count;
	for (unsigned i = 0; same && i < rt_count; i++) {
		enum pipe_format f = fb->rts[i].view ? fb->rts[i].view->format : PIPE_FORMAT_NONE;
		if (p->baked_rt_fmts[i] != f)
			same = false;
	}
	if (same) {
		*out_blend_gpu = p->blend_desc_gpu;
		return;
	}

	struct mn_ptr ptr;
	if (uses_const && dyn_pool) {
		ptr = mn_pool_alloc(dyn_pool, rt_count * pan_size(BLEND), 64);
	} else {
		struct mn_device *dev = p->dev;
		pthread_mutex_lock(&dev->static_lock);
		ptr = mn_pool_alloc(&dev->static_pool, rt_count * pan_size(BLEND), 64);
		pthread_mutex_unlock(&dev->static_lock);
	}

	struct mali_blend_packed *out = ptr.cpu;
	for (unsigned i = 0; i < rt_count; i++) {
		enum pipe_format fmt = fb->rts[i].view ? fb->rts[i].view->format : PIPE_FORMAT_NONE;
		if (!uses_const)
			p->baked_rt_fmts[i] = fmt;
		const struct mn_blend_cfg *bc = &p->blend[i];
		unsigned cmask = mn_color_mask(bc->write_mask);
		if (fmt != PIPE_FORMAT_NONE) {
			/* (a mask with every channel the format has is a whole write: red alone on R32Float) */
			const unsigned has = util_format_colormask(util_format_description(fmt));

			cmask = (cmask & has) == 0 ? 0 : (cmask & has) == has ? 0xf : cmask;
		}
		if (fmt == PIPE_FORMAT_NONE || cmask == 0) {
			pan_pack(&out[i], BLEND, cfg) {
				cfg.enable = false;
				cfg.internal.mode = MALI_BLEND_MODE_OFF;
			}
			continue;
		}
		bool is_int = util_format_is_pure_integer(fmt);
		bool is_srgb = util_format_is_srgb(fmt);
		struct pan_blend_equation eq = {
			.blend_enable = bc->enabled && !is_int,
			.color_mask = cmask,
			.is_float = util_format_is_float(fmt),
			.rgb_func = mn_blend_op(bc->rgb_op),
			.rgb_src_factor = mn_blend_factor(bc->src_rgb),
			.rgb_dst_factor = mn_blend_factor(bc->dst_rgb),
			.alpha_func = mn_blend_op(bc->alpha_op),
			.alpha_src_factor = mn_blend_factor(bc->src_alpha),
			.alpha_dst_factor = mn_blend_factor(bc->dst_alpha),
		};
		uint64_t bsh_gpu = 0;
		struct mn_device *dev = p->dev;
		/*
		 * The hardware blends (and masks) only the formats it has a tile buffer format for. The others are raw bits to it:
		 * R32Float, in which CoreGraphics adds up a path's coverage -- blended by the hardware nothing was added, and every
		 * path of Safari's canvas, SVG and dashed borders was missing (2026-12-22). They take a blend shader.
		 */
		const bool raw = !is_int && GENX(pan_blendable_format_from_pipe_format)(fmt)->internal == 0;
		if ((eq.blend_enable && (raw || !pan_blend_can_fixed_function(dev->arch, eq, false))) || (raw && cmask != 0xf)) {
			struct pan_blend_state bstate = {0};
			bstate.rt_count = rt_count;
			if (blend_color) memcpy(bstate.constants, blend_color, 16);
			bstate.rts[i].format = fmt;
			bstate.rts[i].nr_samples = MAX2(fb->nr_samples, 1u);
			bstate.rts[i].equation = eq;
			nir_alu_type s0t = nir_type_float32, s1t = nir_type_float32;
			if (p->fs && p->fs->pan_info.bifrost.blend[i].type)
				s0t = p->fs->pan_info.bifrost.blend[i].type;
			nir_shader *bnir = GENX(pan_blend_create_shader)(&bstate, s0t, s1t, i);
			if (bnir) {
				struct pan_compile_inputs bin_in = {
					.gpu_id = dev->gpu_id,
					.gpu_variant = dev->gpu_variant,
					.is_blend = true,
				};
				struct util_dynarray bbin = UTIL_DYNARRAY_INIT;
				struct pan_shader_info binfo = {0};
				pan_preprocess_nir(bnir, dev->gpu_id);
				pan_postprocess_nir(bnir, &bin_in, &binfo);
				pan_shader_compile(bnir, &bin_in, &bbin, &binfo);
				ralloc_free(bnir);
				if (bbin.size) {
					pthread_mutex_lock(&dev->static_lock);
					struct mn_ptr bp = mn_pool_alloc(&dev->exec_pool, bbin.size, 128);
					pthread_mutex_unlock(&dev->static_lock);
					if (bp.cpu) {
						memcpy(bp.cpu, bbin.data, bbin.size);
						bsh_gpu = bp.gpu;
					}
				}
				util_dynarray_fini(&bbin);
			}
		}

		pan_pack(&out[i], BLEND, cfg) {
			bool reads_dest = eq.blend_enable || (cmask != 0xf) ||
			                  (p->fs && (((p->fs->pan_info.fs.outputs_read >> FRAG_RESULT_DATA0) & (1u << i)) ||
			                             p->fs->has_fbfetch));
			cfg.enable = true;
			cfg.srgb = is_srgb;
			cfg.load_destination = reads_dest;
			cfg.round_to_fb_precision = !is_int;
			if (bsh_gpu) {
				cfg.internal.mode = MALI_BLEND_MODE_SHADER;
				cfg.internal.shader.pc = (uint32_t)bsh_gpu;
			} else {
				cfg.internal.mode = (eq.blend_enable || cmask != 0xf)
				                    ? MALI_BLEND_MODE_FIXED_FUNCTION
				                    : MALI_BLEND_MODE_OPAQUE;
				cfg.internal.fixed_function.num_comps = 4;
				cfg.internal.fixed_function.conversion.memory_format =
					GENX(pan_dithered_format_from_pipe_format)(fmt, false);
				if (cfg.internal.mode == MALI_BLEND_MODE_FIXED_FUNCTION &&
				    (cfg.internal.fixed_function.conversion.memory_format & 0xff) ==
				        MALI_RGB_COMPONENT_ORDER_RGB1) {
					cfg.internal.fixed_function.conversion.memory_format &= ~0xff;
					cfg.internal.fixed_function.conversion.memory_format |=
						MALI_RGB_COMPONENT_ORDER_RGBA;
				}
				cfg.internal.fixed_function.conversion.raw = is_int;
				cfg.internal.fixed_function.rt = i;
				if (uses_const && blend_color) {
					bool alpha_c = (bc->src_rgb == 13 || bc->src_rgb == 14 ||
					                bc->dst_rgb == 13 || bc->dst_rgb == 14) &&
					               !(bc->src_rgb == 11 || bc->src_rgb == 12 ||
					                 bc->dst_rgb == 11 || bc->dst_rgb == 12);
					float cv = alpha_c ? blend_color[3] : blend_color[0];
					cfg.blend_constant = pan_pack_blend_constant(fmt, cv);
				}
				pan_blend_to_fixed_function_equation(eq, &cfg.equation);
			}
		}
	}
	if (!uses_const) {
		p->blend_desc_gpu = ptr.gpu;
		p->baked_rt_count = rt_count;
		p->blend_dirty = false;
	}
	*out_blend_gpu = ptr.gpu;
}

void
mn_program_bake_vattrs(struct mn_program *p)
{
	if (!p->vattr_dirty && p->vattr_desc_gpu)
		return;
	unsigned count = 0;
	for (unsigned i = 0; i < MN_MAX_VATTR; i++) {
		if (p->vattr[i].set)
			count = i + 1;
	}
	p->vattr_count = count;
	p->vattr_dirty = false;
	if (!count) {
		p->vattr_desc_gpu = 0;
		return;
	}
	struct mn_device *dev = p->dev;
	pthread_mutex_lock(&dev->static_lock);
	struct mn_ptr ptr = mn_pool_alloc(&dev->static_pool, count * pan_size(ATTRIBUTE), 64);
	pthread_mutex_unlock(&dev->static_lock);

	struct mali_attribute_packed *out = ptr.cpu;
	memset(out, 0, count * pan_size(ATTRIBUTE));
	for (unsigned i = 0; i < count; i++) {
		if (!p->vattr[i].set) continue;
		enum pipe_format pf = mn_vertex_format(p->vattr[i].format);
		if (pf == PIPE_FORMAT_NONE) continue;
		unsigned bidx = p->vattr[i].buffer_index;
		unsigned stride = (bidx < MN_MAX_VBUF && p->vlayout[bidx].set) ? p->vlayout[bidx].stride : 0;
		bool per_inst = (bidx < MN_MAX_VBUF && p->vlayout[bidx].set && p->vlayout[bidx].step_function == 2);
		pan_pack(&out[i], ATTRIBUTE, cfg) {
			cfg.buffer_index = bidx;
			cfg.offset = p->vattr[i].offset;
			cfg.format = GENX(pan_format_from_pipe_format)(pf)->hw;
			cfg.table = MN_TABLE_ATTRIBUTE_BUFFER;
			cfg.stride = stride;
			if (per_inst) {
				cfg.frequency = MALI_ATTRIBUTE_FREQUENCY_INSTANCE;
				cfg.attribute_type = MALI_ATTRIBUTE_TYPE_1D_POT_DIVISOR;
				cfg.divisor_r = 0;
			} else {
				cfg.frequency = MALI_ATTRIBUTE_FREQUENCY_VERTEX;
				cfg.attribute_type = MALI_ATTRIBUTE_TYPE_1D;
				cfg.offset_enable = true;
			}
		}
	}
	p->vattr_desc_gpu = ptr.gpu;
}

/*
 * While /private/var/tmp/mn-dump exists, what every program is made from is kept in /private/var/tmp/mnd-PID-N.bin, for
 * tools/mesa/pan/mn_replay.c to make it again on the PC under an address checker: a header (magic, vertex and fragment
 * sizes, their constants' counts, linked functions, color format, samples), then each part as it was given.
 */
static void
mn_dump_program(const void *vs_bc, size_t vs_sz, const hakios_metal_constant *vs_c, unsigned vs_nc,
                const void *fs_bc, size_t fs_sz, const hakios_metal_constant *fs_c, unsigned fs_nc,
                const hakios_metal_linked *linked, unsigned nlinked, unsigned color_fmt, unsigned samples)
{
	static _Atomic unsigned count;
	char path[96];
	if (access("/private/var/tmp/mn-dump", F_OK) != 0)
		return;
	snprintf(path, sizeof(path), "/private/var/tmp/mnd-%d-%u.bin", (int)getpid(), atomic_fetch_add(&count, 1));
	FILE *fp = fopen(path, "wb");
	if (!fp)
		return;
	const uint32_t head[8] = { 0x4d4e4431u, (uint32_t)vs_sz, (uint32_t)fs_sz, vs_nc, fs_nc, nlinked, color_fmt, samples };
	fwrite(head, sizeof(head), 1, fp);
	fwrite(vs_bc, 1, vs_sz, fp);
	if (fs_sz) fwrite(fs_bc, 1, fs_sz, fp);
	if (vs_nc) fwrite(vs_c, sizeof(*vs_c), vs_nc, fp);
	if (fs_nc) fwrite(fs_c, sizeof(*fs_c), fs_nc, fp);
	for (unsigned i = 0; i < nlinked; i++) {
		const uint32_t l[2] = { (uint32_t)strlen(linked[i].name), (uint32_t)linked[i].size };
		fwrite(l, sizeof(l), 1, fp);
		fwrite(linked[i].name, 1, l[0], fp);
		fwrite(linked[i].bitcode, 1, l[1], fp);
	}
	fclose(fp);
}

static struct mn_program *mn_program_of_stages(struct mn_device *dev, struct mn_stage *vs_st, struct mn_stage *fs_st, unsigned color_fmt, unsigned samples);
static struct mn_stage *mn_vertex_interface(struct mn_device *dev, const void *bitcode, size_t size, const hakios_metal_constant *constants, unsigned nconst);

static hakios_metal_program *
mn_program_create(const void *vs_bc, size_t vs_sz, const hakios_metal_constant *vs_c, unsigned vs_nc,
                  const void *fs_bc, size_t fs_sz, const hakios_metal_constant *fs_c, unsigned fs_nc,
                  const hakios_metal_linked *linked, unsigned nlinked,
                  unsigned color_fmt, unsigned samples)
{
	struct mn_device *dev = (struct mn_device *)hakios_metal_open();
	if (!dev) return NULL;
	if (!vs_bc || !vs_sz) {
		mn_fail("program_new: missing vertex bitcode");
		return NULL;
	}
	mn_dump_program(vs_bc, vs_sz, vs_c, vs_nc, fs_bc, fs_sz, fs_c, fs_nc, linked, nlinked, color_fmt, samples);

	/* Check on-disk shader cache before running AIR -> NIR -> Valhall */
	uint8_t cache_hash[32];
	char cache_path[320] = {0};
	bool cache_enabled = (dev->cache_dir[0] != 0);
	{
		struct mesa_blake3 h;
		_mesa_blake3_init(&h);
		uint32_t tag[3] = { MN_SHCACHE_MAGIC, MN_SHCACHE_VER, 1u };
		_mesa_blake3_update(&h, tag, sizeof(tag));
		_mesa_blake3_update(&h, &dev->gpu_id, sizeof(dev->gpu_id));
		_mesa_blake3_update(&h, &vs_sz, sizeof(vs_sz));
		_mesa_blake3_update(&h, vs_bc, vs_sz);
		mn_hash_constants(&h, vs_c, vs_nc);
		_mesa_blake3_update(&h, &fs_sz, sizeof(fs_sz));
		if (fs_bc && fs_sz) _mesa_blake3_update(&h, fs_bc, fs_sz);
		mn_hash_constants(&h, fs_c, fs_nc);
		mn_hash_linked(&h, linked, nlinked);
		_mesa_blake3_final(&h, cache_hash);
		mn_shcache_path(dev, cache_hash, cache_path, sizeof(cache_path));
	}

	struct mn_stage *vs_st = calloc(1, sizeof(*vs_st));
	struct mn_stage *fs_st = calloc(1, sizeof(*fs_st));
	vs_st->tg_slot = -1;
	fs_st->tg_slot = -1;
	bool cache_hit = false;

	if (cache_enabled) {
		FILE *fp = fopen(cache_path, "rb");
		if (fp) {
			struct mn_prog_cache_hdr hdr;
			if (fread(&hdr, sizeof(hdr), 1, fp) == 1 &&
			    hdr.magic == MN_SHCACHE_MAGIC && hdr.ver == MN_SHCACHE_VER && hdr.kind == 1 &&
			    mn_stage_read_disk(dev, fp, vs_st) &&
			    mn_stage_read_disk(dev, fp, fs_st)) {
				cache_hit = true;
			}
			fclose(fp);
		}
	}

	if (!cache_hit) {
		if (vs_st->air_mem) { ralloc_free(vs_st->air_mem); vs_st->air_mem = NULL; }
		if (fs_st->air_mem) { ralloc_free(fs_st->air_mem); fs_st->air_mem = NULL; }
		memset(vs_st, 0, sizeof(*vs_st)); vs_st->tg_slot = -1;
		memset(fs_st, 0, sizeof(*fs_st)); fs_st->tg_slot = -1;

		nir_shader *vs_nir = mn_air_to_nir(dev, vs_st, MESA_SHADER_VERTEX, vs_bc, vs_sz, vs_c, vs_nc, linked, nlinked);
		if (!vs_nir) {
			mn_stage_free(vs_st);
			mn_stage_free(fs_st);
			return NULL;
		}
		nir_shader *fs_nir = NULL;
		if (fs_bc && fs_sz) {
			fs_nir = mn_air_to_nir(dev, fs_st, MESA_SHADER_FRAGMENT, fs_bc, fs_sz, fs_c, fs_nc, linked, nlinked);
			if (!fs_nir) {
				ralloc_free(vs_nir);
				mn_stage_free(vs_st);
				mn_stage_free(fs_st);
				return NULL;
			}
		} else {
			/* Depth-only pass: empty fragment shader */
			const nir_shader_compiler_options *no =
				pan_get_nir_shader_compiler_options(dev->arch, MESA_SHADER_FRAGMENT, false);
			nir_builder fb = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, no, "mn_empty_fs");
			fs_nir = fb.shader;
		}

		mn_link_varyings_by_name(vs_st, fs_st, fs_nir);

		/* Prepare both stages (preprocess + lower IO) BEFORE collecting varying layout! */
		bool ok_vs = mn_prepare_nir_stage(dev, vs_nir, vs_st);
		bool ok_fs = ok_vs && mn_prepare_nir_stage(dev, fs_nir, fs_st);

		struct util_dynarray vs_bin = UTIL_DYNARRAY_INIT, fs_bin = UTIL_DYNARRAY_INIT;
		struct pan_varying_layout vary = {0};
		if (ok_fs) {
			pan_varying_collect_formats(&vary, vs_nir, dev->gpu_id);
			pan_build_varying_layout_compact(&vary, vs_nir, dev->gpu_id);
			ok_vs = mn_finish_nir_stage_bin(dev, vs_nir, vs_st, &vary, false, cache_enabled ? &vs_bin : NULL);
			ok_fs = ok_vs && mn_finish_nir_stage_bin(dev, fs_nir, fs_st, &vary, false, cache_enabled ? &fs_bin : NULL);
		}
		ralloc_free(vs_nir);
		ralloc_free(fs_nir);

		if (!ok_vs || !ok_fs) {
			util_dynarray_fini(&vs_bin);
			util_dynarray_fini(&fs_bin);
			mn_stage_free(vs_st);
			mn_stage_free(fs_st);
			return NULL;
		}

		if (cache_enabled && vs_bin.size && fs_bin.size) {
			char sdir[300], tmp_path[350];
			snprintf(sdir, sizeof(sdir), "%s/mn-sh", dev->cache_dir);
			mkdir(sdir, 0777);
			snprintf(tmp_path, sizeof(tmp_path), "%s.%d.tmp", cache_path, (int)getpid());
			FILE *fp = fopen(tmp_path, "wb");
			if (fp) {
				struct mn_prog_cache_hdr hdr = {
					.magic = MN_SHCACHE_MAGIC, .ver = MN_SHCACHE_VER, .kind = 1,
				};
				bool w = fwrite(&hdr, sizeof(hdr), 1, fp) == 1 &&
				         mn_stage_write_disk(fp, vs_st, vs_bin.data, vs_bin.size) &&
				         mn_stage_write_disk(fp, fs_st, fs_bin.data, fs_bin.size);
				fclose(fp);
				if (w) rename(tmp_path, cache_path);
				else unlink(tmp_path);
			}
		}
		util_dynarray_fini(&vs_bin);
		util_dynarray_fini(&fs_bin);
	}

	struct mn_program *p = mn_program_of_stages(dev, vs_st, fs_st, color_fmt, samples);

	memcpy(p->key, cache_hash, sizeof(p->key));
	if (fs_st->bin_size / 4 >= MN_SPEC_WORDS)
		p->vs_iface = mn_vertex_interface(dev, vs_bc, vs_sz, vs_c, vs_nc);
	return (hakios_metal_program *)p;
}

/* a program of two stages compiled for each other */
static struct mn_program *
mn_program_of_stages(struct mn_device *dev, struct mn_stage *vs_st, struct mn_stage *fs_st, unsigned color_fmt, unsigned samples)
{
	struct mn_program *p = calloc(1, sizeof(*p));
	p->dev = dev;
	p->vs = vs_st;
	p->fs = fs_st;
	p->color_format = color_fmt;
	p->samples = samples == 2 ? 4 : (samples ? samples : 1);
	for (unsigned i = 0; i < MN_MAX_RTS; i++) {
		p->blend[i].write_mask = 0xf;
	}
	p->blend_dirty = true;
	p->vattr_dirty = true;

	/* Bake FS varying ATTRIBUTE descriptors ONCE (table 61 = hardware varying heap) */
	const struct pan_varying_layout *fs_fmt = &fs_st->pan_info.varyings.formats;
	const struct pan_varying_layout *vs_fmt = &vs_st->pan_info.varyings.formats;
	if (fs_fmt->count) {
		pthread_mutex_lock(&dev->static_lock);
		struct mn_ptr vp = mn_pool_alloc(&dev->static_pool, fs_fmt->count * pan_size(ATTRIBUTE), 64);
		pthread_mutex_unlock(&dev->static_lock);
		struct mali_attribute_packed *descs = vp.cpu;
		memset(descs, 0, fs_fmt->count * pan_size(ATTRIBUTE));
		for (uint32_t i = 0; i < fs_fmt->count; i++) {
			const struct pan_varying_slot *fsl = pan_varying_layout_slot_at(fs_fmt, i);
			if (!fsl || fsl->section != PAN_VARYING_SECTION_GENERIC)
				continue;
			unsigned off = 0;
			enum pipe_format pf = PIPE_FORMAT_NONE;
			const struct pan_varying_slot *vsl = pan_varying_layout_find_slot(vs_fmt, fsl->location);
			if (vsl) {
				off = vsl->offset;
				nir_alu_type base_t = nir_alu_type_get_base_type(fsl->alu_type);
				nir_alu_type bits = nir_alu_type_get_type_size(vsl->alu_type);
				pf = pan_varying_format(base_t | bits, vsl->ncomps);
			}
			if (pf == PIPE_FORMAT_NONE)
				pf = PIPE_FORMAT_R32G32B32A32_FLOAT;
			pan_pack(&descs[i], ATTRIBUTE, cfg) {
				cfg.attribute_type = MALI_ATTRIBUTE_TYPE_VERTEX_PACKET;
				cfg.offset_enable = false;
				cfg.format = GENX(pan_format_from_pipe_format)(pf)->hw;
				cfg.table = 61;
				cfg.frequency = MALI_ATTRIBUTE_FREQUENCY_VERTEX;
				cfg.offset = 1024 + off;
				cfg.buffer_index = 0;
				cfg.attribute_stride = vs_fmt->generic_size_B;
				cfg.packet_stride = vs_fmt->generic_size_B + 16;
			}
		}
		p->fs_vary_desc_gpu = vp.gpu;
		p->fs_vary_count = fs_fmt->count;
	}

	snprintf(p->name, sizeof(p->name), "%s+%s", vs_st->name, fs_st->name);
	atomic_store(&p->refcnt, 1);
	return p;
}

hakios_metal_program *
hakios_metal_program_new(hakios_metal_library *vs_lib, const char *vs,
                         hakios_metal_library *fs_lib, const char *fs, unsigned color_fmt)
{
	if (!vs_lib || !vs) return NULL;
	const void *vbc = NULL, *fbc = NULL;
	size_t vsz = 0, fsz = 0;
	for (unsigned i = 0; i < vs_lib->lib.num_functions; i++) {
		if (strcmp(vs_lib->lib.functions[i].name, vs) == 0) {
			vbc = vs_lib->lib.functions[i].bitcode;
			vsz = vs_lib->lib.functions[i].bitcode_size;
			break;
		}
	}
	if (fs_lib && fs) {
		for (unsigned i = 0; i < fs_lib->lib.num_functions; i++) {
			if (strcmp(fs_lib->lib.functions[i].name, fs) == 0) {
				fbc = fs_lib->lib.functions[i].bitcode;
				fsz = fs_lib->lib.functions[i].bitcode_size;
				break;
			}
		}
	}
	return mn_program_create(vbc, vsz, NULL, 0, fbc, fsz, NULL, 0, NULL, 0, color_fmt, 1);
}

hakios_metal_program *
hakios_metal_program_new_bitcode(const void *vs_bc, size_t vs_sz, const void *fs_bc, size_t fs_sz, unsigned color_fmt)
{
	return mn_program_create(vs_bc, vs_sz, NULL, 0, fs_bc, fs_sz, NULL, 0, NULL, 0, color_fmt, 1);
}

hakios_metal_program *
hakios_metal_program_new_bitcode_constants(const void *vs_bc, size_t vs_sz,
                                           const hakios_metal_constant *vs_c, unsigned vs_nc,
                                           const void *fs_bc, size_t fs_sz,
                                           const hakios_metal_constant *fs_c, unsigned fs_nc,
                                           unsigned color_fmt)
{
	return mn_program_create(vs_bc, vs_sz, vs_c, vs_nc, fs_bc, fs_sz, fs_c, fs_nc, NULL, 0, color_fmt, 1);
}

hakios_metal_program *
hakios_metal_program_new_bitcode_linked(const void *vs_bc, size_t vs_sz,
                                        const hakios_metal_constant *vs_c, unsigned vs_nc,
                                        const void *fs_bc, size_t fs_sz,
                                        const hakios_metal_constant *fs_c, unsigned fs_nc,
                                        const hakios_metal_linked *linked, unsigned nlinked,
                                        unsigned color_fmt)
{
	return mn_program_create(vs_bc, vs_sz, vs_c, vs_nc, fs_bc, fs_sz, fs_c, fs_nc, linked, nlinked, color_fmt, 1);
}

hakios_metal_program *
hakios_metal_program_new_bitcode_samples(const void *vs_bc, size_t vs_sz,
                                         const hakios_metal_constant *vs_c, unsigned vs_nc,
                                         const void *fs_bc, size_t fs_sz,
                                         const hakios_metal_constant *fs_c, unsigned fs_nc,
                                         const hakios_metal_linked *linked, unsigned nlinked,
                                         unsigned color_fmt, unsigned samples)
{
	return mn_program_create(vs_bc, vs_sz, vs_c, vs_nc, fs_bc, fs_sz, fs_c, fs_nc, linked, nlinked, color_fmt, samples);
}

/* ---------- Specialisations of a big fragment stage on what its settings buffer holds ---------- */
/*
 * CoreAnimation draws with one fragment function that can do everything (VfxXgh+A2Xghfc: 30 814 instructions, one thread a slot)
 * and says in a small constant buffer which of it a draw wants: some tens of instructions. The plug-in (hakiosProgramFor:) asks
 * which bytes of that buffer the function's control flow depends on, and for a program compiled for what they hold; the other
 * bytes (colours, sizes) stay reads. Stubs from 2026-12-20 to -23: every frame was drawn by the whole function.
 */
static struct {
	_Atomic unsigned masks, made, read, refused;
	_Atomic uint64_t mask_ns, made_ns, instrs, base_instrs;
	char why[256];
} mn_spec;

/* (a line of the stats file) */
void
mn_spec_report(FILE *f)
{
	const unsigned made = atomic_load(&mn_spec.made), masks = atomic_load(&mn_spec.masks);

	fprintf(f, "big fragment stages: %u asked for their choosing bytes (%.0f ms each); %u specialisations compiled (%.1f ms each, %.0f instructions of "
	        "%.0f), %u from the disk, %u refused%s%s\n", masks, masks ? (double)atomic_load(&mn_spec.mask_ns) / 1e6 / masks : 0.0, made,
	        made ? (double)atomic_load(&mn_spec.made_ns) / 1e6 / made : 0.0, made ? (double)atomic_load(&mn_spec.instrs) / made : 0.0,
	        made ? (double)atomic_load(&mn_spec.base_instrs) / made : 0.0, atomic_load(&mn_spec.read), atomic_load(&mn_spec.refused),
	        mn_spec.why[0] ? ": " : "", mn_spec.why);
}

struct mn_known {
	unsigned binding;
	const uint8_t *bytes, *fold;    /* FOLD: which are known (NULL: all) */
	size_t length;
};

/* the varyings of a vertex function with their names (a program from the disk cache has none) */
static struct mn_stage *
mn_vertex_interface(struct mn_device *dev, const void *bitcode, size_t size, const hakios_metal_constant *constants, unsigned nconst)
{
	struct mn_stage *st = calloc(1, sizeof(*st));
	const char *err = NULL;

	st->air_mem = ralloc_context(NULL);
	struct air_to_nir_options opts = { .interface_only = true };
	struct air_constant_value *vals = NULL;
	opts.num_constants = mn_air_constants(st->air_mem, bitcode, size, constants, nconst, &vals);
	opts.constants = vals;
	if (!air_to_nir(st->air_mem, bitcode, size, NULL, &opts, pan_get_nir_shader_compiler_options(dev->arch, MESA_SHADER_VERTEX, false),
	                &st->air_info, &err)) {
		mn_stage_free(st);
		return NULL;
	}
	return st;
}

/*
 * The front end's NIR of the functions specialised, translated once each (0.15-1 s) and never freed: a specialisation starts from
 * a copy. A thread that asks for one another thread is translating waits for it.
 */
struct mn_kept_nir {
	uint8_t key[32];
	nir_shader *nir;                /* NULL: being translated, or (failed) refused */
	bool failed;
	struct air_shader_info info;
	char name[160];
};
static pthread_mutex_t mn_kept_nir_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t mn_kept_nir_cond = PTHREAD_COND_INITIALIZER;
static struct mn_kept_nir mn_kept_nirs[24];
static unsigned mn_kept_nir_count;

static nir_shader *
mn_kept_nir_copy(struct mn_device *dev, struct mn_stage *st, const void *bc, size_t sz, const hakios_metal_constant *c, unsigned nc)
{
	struct mn_kept_nir *k = NULL;
	struct mesa_blake3 h;
	uint8_t key[32];

	_mesa_blake3_init(&h);
	_mesa_blake3_update(&h, bc, sz);
	mn_hash_constants(&h, c, nc);
	_mesa_blake3_final(&h, key);

	pthread_mutex_lock(&mn_kept_nir_lock);
	for (unsigned i = 0; i < mn_kept_nir_count && !k; i++) {
		if (memcmp(mn_kept_nirs[i].key, key, sizeof(key)) == 0)
			k = &mn_kept_nirs[i];
	}
	if (!k && mn_kept_nir_count == ARRAY_SIZE(mn_kept_nirs)) {
		pthread_mutex_unlock(&mn_kept_nir_lock);
		mn_fail("specialise: %u functions kept already", mn_kept_nir_count);
		return NULL;
	}
	if (!k) {
		struct mn_stage *first = calloc(1, sizeof(*first));

		k = &mn_kept_nirs[mn_kept_nir_count++];
		memcpy(k->key, key, sizeof(key));
		pthread_mutex_unlock(&mn_kept_nir_lock);
		nir_shader *nir = mn_air_to_nir(dev, first, MESA_SHADER_FRAGMENT, bc, sz, c, nc, NULL, 0);
		pthread_mutex_lock(&mn_kept_nir_lock);
		if (nir) {
			k->info = first->air_info;      /* (it points into the context, which stays) */
			memcpy(k->name, first->name, sizeof(k->name));
			first->air_mem = NULL;
			k->nir = nir;
		} else {
			k->failed = true;
		}
		mn_stage_free(first);
		pthread_cond_broadcast(&mn_kept_nir_cond);
	}
	while (!k->nir && !k->failed)
		pthread_cond_wait(&mn_kept_nir_cond, &mn_kept_nir_lock);
	pthread_mutex_unlock(&mn_kept_nir_lock);
	if (k->failed) {
		mn_fail("specialise: the front end refused the function");
		return NULL;
	}
	st->air_mem = ralloc_context(NULL);
	st->air_info = k->info;
	memcpy(st->name, k->name, sizeof(st->name));
	return nir_shader_clone(st->air_mem, k->nir);
}

/* a read of the known buffer at a constant place, all of its bytes known: those bytes */
static bool
mn_fold_known(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
	const struct mn_known *known = data;

	if (in->intrinsic != nir_intrinsic_load_ubo || !nir_src_is_const(in->src[0]) || !nir_src_is_const(in->src[1]) ||
	    nir_src_as_uint(in->src[0]) != known->binding)
		return false;
	const unsigned bits = in->def.bit_size, comps = in->def.num_components;
	const uint64_t at = nir_src_as_uint(in->src[1]), n = (uint64_t)comps * (bits / 8);
	if (bits % 8 != 0 || at + n > known->length)
		return false;
	for (uint64_t i = at; known->fold && i < at + n; i++) {
		if (!known->fold[i])
			return false;
	}
	nir_const_value values[NIR_MAX_VEC_COMPONENTS];
	for (unsigned c = 0; c < comps; c++) {
		uint64_t v = 0;

		memcpy(&v, known->bytes + at + c * (bits / 8), bits / 8);
		values[c] = nir_const_value_for_raw_uint(v, bits);
	}
	b->cursor = nir_before_instr(&in->instr);
	nir_def_replace(&in->def, nir_build_imm(b, comps, bits, values));
	return true;
}

/* DEF, once, onto the list of what decides */
static void
mn_want(nir_src *src, BITSET_WORD *seen, nir_def **work, unsigned *n)
{
	if (!BITSET_TEST(seen, src->ssa->index)) {
		BITSET_SET(seen, src->ssa->index);
		work[(*n)++] = src->ssa;
	}
}

int
hakios_metal_function_control_bytes(const void *fs_bc, size_t fs_sz, const hakios_metal_constant *fs_c, unsigned fs_nc,
                                    unsigned binding, size_t length, uint8_t *mask)
{
	struct mn_device *dev = (struct mn_device *)hakios_metal_open();

	if (!dev || !fs_bc || !fs_sz || !mask) {
		mn_fail("control bytes: the function's bitcode and room for the mask are needed");
		return -1;
	}
	struct mn_stage *st = calloc(1, sizeof(*st));
	const uint64_t t0 = mn_now_ns();
	nir_shader *nir = mn_kept_nir_copy(dev, st, fs_bc, fs_sz, fs_c, fs_nc);

	atomic_fetch_add(&mn_spec.masks, 1);
	atomic_fetch_add(&mn_spec.mask_ns, mn_now_ns() - t0);
	if (!nir) {
		atomic_fetch_add(&mn_spec.refused, 1);
		snprintf(mn_spec.why, sizeof(mn_spec.why), "%s", hakios_metal_error());
		mn_stage_free(st);
		return -1;
	}
	memset(mask, 0, length);
	nir_foreach_function_impl(impl, nir) {
		nir_index_ssa_defs(impl);
		BITSET_WORD *seen = calloc(BITSET_WORDS(impl->ssa_alloc) + 1, sizeof(BITSET_WORD));
		nir_def **work = calloc(impl->ssa_alloc + 1, sizeof(*work));
		unsigned n = 0;

		/* what a branch, a loop's end or a memory access's address is decided by */
		nir_foreach_block(block, impl) {
			nir_if *branch = nir_block_get_following_if(block);

			if (branch)
				mn_want(&branch->condition, seen, work, &n);
			nir_foreach_instr(instr, block) {
				if (instr->type != nir_instr_type_intrinsic)
					continue;
				nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
				switch (in->intrinsic) {
				case nir_intrinsic_load_ubo:
				case nir_intrinsic_load_ssbo:
					mn_want(&in->src[0], seen, work, &n);
					mn_want(&in->src[1], seen, work, &n);
					break;
				case nir_intrinsic_store_ssbo:
					mn_want(&in->src[1], seen, work, &n);
					mn_want(&in->src[2], seen, work, &n);
					break;
				case nir_intrinsic_load_global:
				case nir_intrinsic_load_scratch:
					mn_want(&in->src[0], seen, work, &n);
					break;
				case nir_intrinsic_store_global:
				case nir_intrinsic_store_scratch:
					mn_want(&in->src[1], seen, work, &n);
					break;
				default:
					break;
				}
			}
		}
		/* back through the arithmetic and the phis to the buffer's reads */
		while (n) {
			nir_def *def = work[--n];
			nir_instr *from = nir_def_instr(def);

			if (from->type == nir_instr_type_alu) {
				nir_alu_instr *alu = nir_instr_as_alu(from);

				for (unsigned i = 0; i < nir_op_infos[alu->op].num_inputs; i++)
					mn_want(&alu->src[i].src, seen, work, &n);
			} else if (from->type == nir_instr_type_phi) {
				nir_foreach_phi_src(ps, nir_instr_as_phi(from))
					mn_want(&ps->src, seen, work, &n);
			} else if (from->type == nir_instr_type_intrinsic) {
				nir_intrinsic_instr *in = nir_instr_as_intrinsic(from);

				if (in->intrinsic != nir_intrinsic_load_ubo || !nir_src_is_const(in->src[0]) || nir_src_as_uint(in->src[0]) != binding ||
				    !nir_src_is_const(in->src[1]))
					continue;
				const uint64_t at = nir_src_as_uint(in->src[1]);
				for (uint64_t i = at; i < at + (uint64_t)in->def.num_components * (in->def.bit_size / 8) && i < length; i++)
					mask[i] = 1;
			}
		}
		free(seen);
		free(work);
	}
	mn_stage_free(st);
	return 0;
}

/* a specialisation's file in the disk cache: the base's key, the binding, which bytes are known and what they hold */
static void
mn_spec_path(struct mn_device *dev, const struct mn_program *base, const struct mn_known *known, char *out, size_t size)
{
	struct mesa_blake3 h;
	uint8_t key[32];
	const uint32_t tag[5] = { MN_SHCACHE_MAGIC, MN_SHCACHE_VER, 3u, known->binding, (uint32_t)known->length };

	out[0] = 0;
	if (!dev->cache_dir[0])
		return;
	_mesa_blake3_init(&h);
	_mesa_blake3_update(&h, tag, sizeof(tag));
	_mesa_blake3_update(&h, &dev->gpu_id, sizeof(dev->gpu_id));
	_mesa_blake3_update(&h, base->key, sizeof(base->key));
	for (size_t i = 0; i < known->length; i++) {
		const uint8_t v[2] = { !known->fold || known->fold[i], !known->fold || known->fold[i] ? known->bytes[i] : 0 };

		_mesa_blake3_update(&h, v, sizeof(v));
	}
	_mesa_blake3_final(&h, key);
	mn_shcache_path(dev, key, out, size);
}

static hakios_metal_program *
mn_program_specialize(struct mn_program *base, const void *fs_bc, size_t fs_sz, const hakios_metal_constant *fs_c, unsigned fs_nc,
                      const struct mn_known *known, bool cached_only)
{
	char path[320];

	if (!base || !base->vs_iface || !fs_bc || !fs_sz || !known->bytes) {
		if (!cached_only)
			mn_fail("specialise: the program cannot be");
		return NULL;
	}
	struct mn_device *dev = base->dev;
	struct mn_stage *fs = calloc(1, sizeof(*fs));
	bool have = false;

	fs->tg_slot = -1;
	mn_spec_path(dev, base, known, path, sizeof(path));
	if (path[0]) {
		FILE *fp = fopen(path, "rb");
		if (fp) {
			struct mn_prog_cache_hdr hdr;

			have = fread(&hdr, sizeof(hdr), 1, fp) == 1 && hdr.magic == MN_SHCACHE_MAGIC && hdr.ver == MN_SHCACHE_VER && hdr.kind == 3 &&
			       mn_stage_read_disk(dev, fp, fs);
			fclose(fp);
		}
	}
	if (!have) {
		if (fs->air_mem)
			ralloc_free(fs->air_mem);
		memset(fs, 0, sizeof(*fs));
		fs->tg_slot = -1;
		if (cached_only) {
			mn_stage_free(fs);
			return NULL;
		}
		nir_shader *nir = mn_kept_nir_copy(dev, fs, fs_bc, fs_sz, fs_c, fs_nc);
		if (!nir) {
			mn_stage_free(fs);
			return NULL;
		}
		/* the known reads, until nothing more folds (a value read may decide the place of another), and what they rule out */
		for (bool more = true; more;) {
			nir_opt_copy_prop(nir);
			more = nir_opt_constant_folding(nir);
			more = nir_shader_intrinsics_pass(nir, mn_fold_known, nir_metadata_control_flow, (void *)known) || more;
		}
		for (bool more = true; more;) {
			more = nir_opt_dead_cf(nir);
			more = nir_opt_dce(nir) || more;
			more = nir_opt_copy_prop(nir) || more;
			more = nir_opt_constant_folding(nir) || more;
		}
		NIR_PASS(_, nir, nir_remove_dead_variables, nir_var_shader_temp | nir_var_function_temp, NULL);
		mn_nir_simplify(nir);
		mn_link_varyings_by_name(base->vs_iface, fs, nir);

		struct util_dynarray bin = UTIL_DYNARRAY_INIT;
		if (!mn_prepare_nir_stage(dev, nir, fs) ||
		    !mn_finish_nir_stage_bin(dev, nir, fs, &base->vs->pan_info.varyings.formats, false, path[0] ? &bin : NULL)) {
			util_dynarray_fini(&bin);
			mn_stage_free(fs);
			return NULL;
		}
		ralloc_free(nir);
		if (path[0] && bin.size) {
			char dir[300], tmp[350];

			snprintf(dir, sizeof(dir), "%s/mn-sh", dev->cache_dir);
			mkdir(dir, 0777);
			snprintf(tmp, sizeof(tmp), "%s.%d.tmp", path, (int)getpid());
			FILE *fp = fopen(tmp, "wb");
			if (fp) {
				struct mn_prog_cache_hdr hdr = { .magic = MN_SHCACHE_MAGIC, .ver = MN_SHCACHE_VER, .kind = 3 };
				bool w = fwrite(&hdr, sizeof(hdr), 1, fp) == 1 && mn_stage_write_disk(fp, fs, bin.data, bin.size);

				w = fclose(fp) == 0 && w;
				if (w)
					rename(tmp, path);
				else
					unlink(tmp);
			}
		}
		util_dynarray_fini(&bin);
	}

	struct mn_program *p = mn_program_of_stages(dev, base->vs, fs, base->color_format, base->samples);

	mn_program_ref(base);
	p->base = base;
	/* the pipeline's own state, which the base was given after it was made */
	p->no_raster = base->no_raster;
	p->alpha_to_coverage = base->alpha_to_coverage;
	memcpy(p->vattr, base->vattr, sizeof(p->vattr));
	memcpy(p->vlayout, base->vlayout, sizeof(p->vlayout));
	memcpy(p->blend, base->blend, sizeof(p->blend));
	return (hakios_metal_program *)p;
}

hakios_metal_program *
hakios_metal_program_specialize_part(hakios_metal_program *base, const void *fs_bc, size_t fs_sz, const hakios_metal_constant *fs_c,
                                     unsigned fs_nc, unsigned binding, const void *bytes, const uint8_t *fold, size_t length)
{
	const struct mn_known known = { binding, bytes, fold, length };
	const uint64_t t0 = mn_now_ns();
	struct mn_program *p = (struct mn_program *)mn_program_specialize((struct mn_program *)base, fs_bc, fs_sz, fs_c, fs_nc, &known, false);

	if (p) {
		atomic_fetch_add(&mn_spec.made, 1);
		atomic_fetch_add(&mn_spec.made_ns, mn_now_ns() - t0);
		atomic_fetch_add(&mn_spec.instrs, p->fs->pan_info.stats.valhall.instrs);
		atomic_fetch_add(&mn_spec.base_instrs, p->base->fs->pan_info.stats.valhall.instrs);
	} else {
		atomic_fetch_add(&mn_spec.refused, 1);
		snprintf(mn_spec.why, sizeof(mn_spec.why), "%s", hakios_metal_error());
	}
	return (hakios_metal_program *)p;
}

hakios_metal_program *
hakios_metal_program_specialize(hakios_metal_program *base, const void *fs_bc, size_t fs_sz, const hakios_metal_constant *fs_c,
                                unsigned fs_nc, unsigned binding, const void *bytes, size_t length)
{
	return hakios_metal_program_specialize_part(base, fs_bc, fs_sz, fs_c, fs_nc, binding, bytes, NULL, length);
}

hakios_metal_program *
hakios_metal_program_specialize_cached(hakios_metal_program *base, const void *fs_bc, size_t fs_sz, const hakios_metal_constant *fs_c,
                                       unsigned fs_nc, unsigned binding, const void *bytes, const uint8_t *fold, size_t length)
{
	const struct mn_known known = { binding, bytes, fold, length };

	hakios_metal_program *p = mn_program_specialize((struct mn_program *)base, fs_bc, fs_sz, fs_c, fs_nc, &known, true);

	if (p)
		atomic_fetch_add(&mn_spec.read, 1);
	return p;
}

void hakios_metal_program_free(hakios_metal_program *p) { mn_program_unref((struct mn_program *)p); }
const char *hakios_metal_program_name(hakios_metal_program *p) { return p ? ((struct mn_program *)p)->name : ""; }
void hakios_metal_program_cost(hakios_metal_program *p, char *out, size_t size) {
	struct mn_program *x = (struct mn_program *)p;
	if (!x || !x->fs) { snprintf(out, size, "-"); return; }
	const struct valhall_stats *v = &x->fs->pan_info.stats.valhall;
	snprintf(out, size, "%u instrs, cycles %.1f (alu %.1f, varying %.1f, texture %.1f, memory %.1f), %u threads, %u loops, %u:%u spills, "
	    "%u registers%s", v->instrs, v->cycles, v->alu, v->v, v->t, v->ls, v->threads, v->loops, v->spills, v->fills, v->registers_used,
	    x->fs->pan_info.fs.sample_shading ? ", for every sample" : "");
}
unsigned hakios_metal_program_stage_words(hakios_metal_program *p, unsigned stage) {
	struct mn_program *x = (struct mn_program *)p;
	if (!x) return 0;
	struct mn_stage *st = stage == 0 ? x->vs : x->fs;
	return st ? st->bin_size / 4 : 0;
}

unsigned
hakios_metal_program_resource_count(hakios_metal_program *p, unsigned stage)
{
	struct mn_program *x = (struct mn_program *)p;
	if (!x) return 0;
	struct mn_stage *st = stage == 0 ? x->vs : x->fs;
	return st ? st->air_info.num_resources : 0;
}

int
hakios_metal_program_resource(hakios_metal_program *p, unsigned stage, unsigned i,
                              unsigned *kind, unsigned *index, unsigned *size_bytes)
{
	struct mn_program *x = (struct mn_program *)p;
	if (!x) return -1;
	struct mn_stage *st = stage == 0 ? x->vs : x->fs;
	if (!st || i >= st->air_info.num_resources) return -1;
	if (kind) *kind = (unsigned)st->air_info.resources[i].kind;
	if (index) *index = st->air_info.resources[i].index;
	if (size_bytes) *size_bytes = st->air_info.resources[i].size;
	return 0;
}

int
hakios_metal_program_set_vertex_attribute(hakios_metal_program *p, unsigned index,
                                          unsigned format, unsigned offset, unsigned buffer_index)
{
	struct mn_program *x = (struct mn_program *)p;
	if (!x || index >= MN_MAX_VATTR) return -1;
	x->vattr[index] = (struct mn_vattr){
		.set = (format != 0),
		.format = format,
		.offset = offset,
		.buffer_index = buffer_index,
	};
	x->vattr_dirty = true;
	return 0;
}

int
hakios_metal_program_set_vertex_layout(hakios_metal_program *p, unsigned buffer_index,
                                       unsigned stride, unsigned step_function, unsigned step_rate)
{
	struct mn_program *x = (struct mn_program *)p;
	if (!x || buffer_index >= MN_MAX_VBUF) return -1;
	x->vlayout[buffer_index] = (struct mn_vlayout){
		.set = true,
		.stride = stride,
		.step_function = step_function,
		.step_rate = step_rate,
	};
	x->vattr_dirty = true;
	return 0;
}

int
hakios_metal_program_set_blend_at(hakios_metal_program *p, unsigned index, int enabled,
                                  unsigned rgb_op, unsigned alpha_op, unsigned src_rgb, unsigned dst_rgb,
                                  unsigned src_alpha, unsigned dst_alpha, unsigned write_mask)
{
	struct mn_program *x = (struct mn_program *)p;
	if (!x || index >= MN_MAX_RTS) return -1;
	x->blend[index] = (struct mn_blend_cfg){
		.enabled = enabled, .rgb_op = rgb_op, .alpha_op = alpha_op,
		.src_rgb = src_rgb, .dst_rgb = dst_rgb, .src_alpha = src_alpha, .dst_alpha = dst_alpha,
		.write_mask = write_mask,
	};
	x->blend_dirty = true;
	return 0;
}

void
hakios_metal_program_set_blend(hakios_metal_program *p, int enabled, unsigned rgb_op, unsigned alpha_op,
                               unsigned src_rgb, unsigned dst_rgb, unsigned src_alpha, unsigned dst_alpha,
                               unsigned write_mask)
{
	hakios_metal_program_set_blend_at(p, 0, enabled, rgb_op, alpha_op, src_rgb, dst_rgb, src_alpha, dst_alpha, write_mask);
}

int
hakios_metal_program_set_samples(hakios_metal_program *p, unsigned samples)
{
	struct mn_program *x = (struct mn_program *)p;
	if (!x || (samples != 1 && samples != 2 && samples != 4)) return -1;
	x->samples = samples == 2 ? 4 : samples;
	return 0;
}

void
hakios_metal_program_set_raster(hakios_metal_program *p, int on, int alpha_to_coverage)
{
	struct mn_program *x = (struct mn_program *)p;

	if (x) {
		x->no_raster = !on;
		x->alpha_to_coverage = alpha_to_coverage != 0;
	}
}

unsigned
hakios_metal_program_color_writes(hakios_metal_program *p)
{
	struct mn_program *x = (struct mn_program *)p;
	if (!x || !x->fs) return 0;
	unsigned mask = 0;
	for (unsigned i = 0; i < MN_MAX_RTS; i++) {
		if ((x->fs->outputs_mask & BITFIELD64_BIT(FRAG_RESULT_DATA0 + i)) && x->blend[i].write_mask)
			mask |= (1u << i);
	}
	return mask;
}

/* ---------- Compute Kernel ---------- */
void mn_kernel_ref(struct mn_kernel *k) { if (k) atomic_fetch_add(&k->refcnt, 1); }
void mn_kernel_unref(struct mn_kernel *k) {
	if (!k) return;
	if (atomic_fetch_sub(&k->refcnt, 1) > 1) return;
	mn_stage_free(k->cs);
	free(k);
}

/* The kernels made last, by their cache key: VideoToolbox makes the same dozens anew for each picture it converts, CoreImage
 * for each thumbnail. A kernel is never written to once made; each holder has a reference. */
#define MN_KERNELS_KEPT 128
static pthread_mutex_t mn_kept_lock = PTHREAD_MUTEX_INITIALIZER;
static struct { uint8_t key[32]; struct mn_kernel *k; uint64_t used; } mn_kept[MN_KERNELS_KEPT];
static uint64_t mn_kept_tick;

static struct mn_kernel *
mn_kept_find(const uint8_t key[32])
{
	struct mn_kernel *k = NULL;
	pthread_mutex_lock(&mn_kept_lock);
	for (unsigned i = 0; i < MN_KERNELS_KEPT; i++) {
		if (mn_kept[i].k && memcmp(mn_kept[i].key, key, 32) == 0) {
			k = mn_kept[i].k;
			mn_kept[i].used = ++mn_kept_tick;
			mn_kernel_ref(k);
			break;
		}
	}
	pthread_mutex_unlock(&mn_kept_lock);
	return k;
}

static void
mn_kept_add(const uint8_t key[32], struct mn_kernel *k)
{
	struct mn_kernel *out;
	unsigned at = 0;
	pthread_mutex_lock(&mn_kept_lock);
	for (unsigned i = 0; i < MN_KERNELS_KEPT; i++) {
		if (!mn_kept[i].k) { at = i; break; }
		if (mn_kept[i].used < mn_kept[at].used) at = i;
	}
	out = mn_kept[at].k;
	memcpy(mn_kept[at].key, key, 32);
	mn_kept[at].k = k;
	mn_kept[at].used = ++mn_kept_tick;
	mn_kernel_ref(k);
	pthread_mutex_unlock(&mn_kept_lock);
	mn_kernel_unref(out);
}

hakios_metal_kernel *
hakios_metal_kernel_compile_bitcode_stage_in(const void *bitcode, size_t size,
                                             const hakios_metal_constant *constants, unsigned count,
                                             const hakios_metal_stage_in *stage_in)
{
	(void)stage_in;
	struct mn_device *dev = (struct mn_device *)hakios_metal_open();
	if (!dev || !bitcode || !size) return NULL;

	uint8_t cache_hash[32];
	char cache_path[320] = {0};
	bool cache_enabled = (dev->cache_dir[0] != 0);
	if (cache_enabled) {
		struct mesa_blake3 h;
		_mesa_blake3_init(&h);
		uint32_t tag[3] = { MN_SHCACHE_MAGIC, MN_SHCACHE_VER, 2u };
		_mesa_blake3_update(&h, tag, sizeof(tag));
		_mesa_blake3_update(&h, &dev->gpu_id, sizeof(dev->gpu_id));
		_mesa_blake3_update(&h, &size, sizeof(size));
		_mesa_blake3_update(&h, bitcode, size);
		mn_hash_constants(&h, constants, count);
		_mesa_blake3_final(&h, cache_hash);
		mn_shcache_path(dev, cache_hash, cache_path, sizeof(cache_path));
		struct mn_kernel *had = mn_kept_find(cache_hash);
		if (had) return (hakios_metal_kernel *)had;
	}

	struct mn_stage *cs_st = calloc(1, sizeof(*cs_st));
	cs_st->tg_slot = -1;
	unsigned local[3] = { 0, 0, 0 };
	bool var_local = true;
	bool cache_hit = false;

	if (cache_enabled) {
		FILE *fp = fopen(cache_path, "rb");
		if (fp) {
			struct mn_prog_cache_hdr hdr;
			if (fread(&hdr, sizeof(hdr), 1, fp) == 1 &&
			    hdr.magic == MN_SHCACHE_MAGIC && hdr.ver == MN_SHCACHE_VER && hdr.kind == 2 &&
			    mn_stage_read_disk(dev, fp, cs_st)) {
				memcpy(local, hdr.local, sizeof(local));
				var_local = hdr.local_variable != 0;
				cache_hit = true;
			}
			fclose(fp);
		}
	}

	if (!cache_hit) {
		if (cs_st->air_mem) { ralloc_free(cs_st->air_mem); cs_st->air_mem = NULL; }
		memset(cs_st, 0, sizeof(*cs_st)); cs_st->tg_slot = -1;

		nir_shader *s = mn_air_to_nir(dev, cs_st, MESA_SHADER_COMPUTE, bitcode, size, constants, count, NULL, 0);
		if (!s) {
			mn_stage_free(cs_st);
			return NULL;
		}
		local[0] = s->info.workgroup_size[0];
		local[1] = s->info.workgroup_size[1];
		local[2] = s->info.workgroup_size[2];
		var_local = s->info.workgroup_size_variable || (!local[0] && !local[1] && !local[2]);
		struct util_dynarray cs_bin = UTIL_DYNARRAY_INIT;
		bool ok = mn_prepare_nir_stage(dev, s, cs_st) &&
		          mn_finish_nir_stage_bin(dev, s, cs_st, NULL, false, cache_enabled ? &cs_bin : NULL);
		ralloc_free(s);
		if (!ok) {
			util_dynarray_fini(&cs_bin);
			mn_stage_free(cs_st);
			return NULL;
		}
		if (cache_enabled && cs_bin.size) {
			char sdir[300], tmp_path[350];
			snprintf(sdir, sizeof(sdir), "%s/mn-sh", dev->cache_dir);
			mkdir(sdir, 0777);
			snprintf(tmp_path, sizeof(tmp_path), "%s.%d.tmp", cache_path, (int)getpid());
			FILE *fp = fopen(tmp_path, "wb");
			if (fp) {
				struct mn_prog_cache_hdr hdr = {
					.magic = MN_SHCACHE_MAGIC, .ver = MN_SHCACHE_VER, .kind = 2,
					.local = { local[0], local[1], local[2] },
					.local_variable = var_local ? 1 : 0,
				};
				bool w = fwrite(&hdr, sizeof(hdr), 1, fp) == 1 &&
				         mn_stage_write_disk(fp, cs_st, cs_bin.data, cs_bin.size);
				fclose(fp);
				if (w) rename(tmp_path, cache_path);
				else unlink(tmp_path);
			}
		}
		util_dynarray_fini(&cs_bin);
	}
	struct mn_kernel *k = calloc(1, sizeof(*k));
	k->dev = dev;
	k->cs = cs_st;
	memcpy(k->local, local, sizeof(local));
	k->local_variable = var_local;
	atomic_store(&k->refcnt, 1);
	if (cache_enabled) mn_kept_add(cache_hash, k);
	return (hakios_metal_kernel *)k;
}

hakios_metal_kernel *
hakios_metal_kernel_compile_bitcode_constants(const void *bitcode, size_t size,
                                              const hakios_metal_constant *constants, unsigned count)
{
	return hakios_metal_kernel_compile_bitcode_stage_in(bitcode, size, constants, count, NULL);
}

hakios_metal_kernel *
hakios_metal_kernel_compile_bitcode(const void *bitcode, size_t size)
{
	return hakios_metal_kernel_compile_bitcode_stage_in(bitcode, size, NULL, 0, NULL);
}

hakios_metal_kernel *
hakios_metal_kernel_compile(hakios_metal_library *library, const char *function)
{
	if (!library || !function) return NULL;
	for (unsigned i = 0; i < library->lib.num_functions; i++) {
		if (strcmp(library->lib.functions[i].name, function) == 0) {
			return hakios_metal_kernel_compile_bitcode(
				library->lib.functions[i].bitcode, library->lib.functions[i].bitcode_size);
		}
	}
	mn_fail("kernel_compile: function %s not found", function);
	return NULL;
}

void hakios_metal_kernel_free(hakios_metal_kernel *k) { mn_kernel_unref((struct mn_kernel *)k); }
const char *hakios_metal_kernel_name(hakios_metal_kernel *k) { return (k && ((struct mn_kernel *)k)->cs) ? ((struct mn_kernel *)k)->cs->name : ""; }
unsigned hakios_metal_kernel_resource_count(hakios_metal_kernel *k) {
	struct mn_kernel *x = (struct mn_kernel *)k;
	return (x && x->cs) ? x->cs->air_info.num_resources : 0;
}
int hakios_metal_kernel_resource(hakios_metal_kernel *k, unsigned i, unsigned *kind, unsigned *index, unsigned *size_bytes) {
	struct mn_kernel *x = (struct mn_kernel *)k;
	if (!x || !x->cs || i >= x->cs->air_info.num_resources) return -1;
	if (kind) *kind = (unsigned)x->cs->air_info.resources[i].kind;
	if (index) *index = x->cs->air_info.resources[i].index;
	if (size_bytes) *size_bytes = x->cs->air_info.resources[i].size;
	return 0;
}
int hakios_metal_kernel_resource_texture(hakios_metal_kernel *k, unsigned i, unsigned *tex_type, unsigned *elem, unsigned *access) {
	struct mn_kernel *x = (struct mn_kernel *)k;
	if (!x || !x->cs || i >= x->cs->air_info.num_resources) return -1;
	const struct air_resource *r = &x->cs->air_info.resources[i];
	if (r->kind != AIR_RESOURCE_TEXTURE && r->kind != AIR_RESOURCE_IMAGE && r->kind != AIR_RESOURCE_SAMPLER)
		return -1;
	if (tex_type) *tex_type = 2; /* 2D default */
	if (elem) *elem = 0;
	if (access) *access = (r->read ? 1u : 0u) | (r->write ? 2u : 0u);
	return 0;
}
void hakios_metal_kernel_threadgroup_size(hakios_metal_kernel *k, unsigned size[3]) {
	struct mn_kernel *x = (struct mn_kernel *)k;
	if (!size) return;
	if (!x || x->local_variable) { size[0] = size[1] = size[2] = 0; }
	else { memcpy(size, x->local, 3 * sizeof(unsigned)); }
}
unsigned hakios_metal_kernel_max_threads(hakios_metal_kernel *k) { (void)k; return 1024; }
unsigned hakios_metal_kernel_execution_width(hakios_metal_kernel *k) { (void)k; return 16; }
unsigned hakios_metal_kernel_threadgroup_memory(hakios_metal_kernel *k) {
	struct mn_kernel *x = (struct mn_kernel *)k;
	return (x && x->cs) ? x->cs->pan_info.wls_size : 0;
}

/* ---------- Precompiled internal GPU shaders (preload, blit, fill, copy) ---------- */
static void
mn_compile_internal(struct mn_device *dev, nir_shader *nir, struct mn_internal_shader *out,
                    const struct pan_varying_layout *vary, bool skip_vp)
{
	struct mn_stage st = { .tg_slot = -1 };
	if (mn_compile_nir_stage(dev, nir, &st, vary, skip_vp)) {
		out->spd_gpu = (nir->info.stage == MESA_SHADER_VERTEX) ? st.spd_tri_gpu : st.spd_gpu;
		out->bin_gpu = st.bin_gpu;
		out->info = st.pan_info;
		out->valid = true;
	}
	ralloc_free(nir);
}

/*
 * Rows of memory copied, or filled with a value, by the GPU: 64 threads a group along a row, a row of groups for each row.
 * UBO 0: the source's and the destination's address; bytes between rows of each, elements in a row, the value.
 */
struct mn_internal_shader *
mn_get_copy_cs(struct mn_device *dev, bool fill, unsigned element)
{
	static const unsigned bytes[3] = { 16, 4, 1 };
	struct mn_internal_shader *slot = fill ? &dev->fill_cs[element] : &dev->copy_cs[element];
	pthread_mutex_lock(&dev->static_lock);
	const bool have = slot->valid;
	pthread_mutex_unlock(&dev->static_lock);
	if (have)
		return slot;

	const unsigned size = bytes[element], comps = size == 16 ? 4 : 1, bits = size == 1 ? 8 : 32;
	nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE,
		pan_get_nir_shader_compiler_options(dev->arch, MESA_SHADER_COMPUTE, false), "mn_%s_%u", fill ? "fill" : "copy", size);
	b.shader->info.internal = true;
	b.shader->info.workgroup_size[0] = MN_COPY_GROUP;
	b.shader->info.workgroup_size[1] = b.shader->info.workgroup_size[2] = 1;
	nir_def *at = nir_load_ubo(&b, 4, 32, nir_imm_int(&b, 0), nir_imm_int(&b, 0), .align_mul = 16, .range = 16);
	nir_def *how = nir_load_ubo(&b, 4, 32, nir_imm_int(&b, 0), nir_imm_int(&b, 16), .align_mul = 16, .range = 16);
	nir_def *group = nir_u2u32(&b, nir_load_workgroup_id(&b)), *in = nir_u2u32(&b, nir_load_local_invocation_id(&b));
	nir_def *x = nir_iadd(&b, nir_imul_imm(&b, nir_channel(&b, group, 0), MN_COPY_GROUP), nir_channel(&b, in, 0));
	nir_def *y = nir_channel(&b, group, 1);
	nir_push_if(&b, nir_ult(&b, x, nir_channel(&b, how, 2)));
	nir_def *along = nir_umul_2x32_64(&b, x, nir_imm_int(&b, size)), *v;
	if (fill) {
		v = nir_u2uN(&b, nir_channel(&b, how, 3), bits);
		if (comps == 4)
			v = nir_replicate(&b, v, 4);
	} else {
		nir_def *from = nir_pack_64_2x32(&b, nir_channels(&b, at, 0x3));
		from = nir_iadd(&b, nir_iadd(&b, from, along), nir_umul_2x32_64(&b, y, nir_channel(&b, how, 0)));
		v = nir_load_global(&b, comps, bits, from, .align_mul = size);
	}
	nir_def *to = nir_pack_64_2x32(&b, nir_channels(&b, at, 0xc));
	to = nir_iadd(&b, nir_iadd(&b, to, along), nir_umul_2x32_64(&b, y, nir_channel(&b, how, 1)));
	nir_store_global(&b, v, to, .align_mul = size, .write_mask = BITFIELD_MASK(comps));
	nir_pop_if(&b, NULL);

	struct mn_internal_shader made = {0};
	mn_compile_internal(dev, b.shader, &made, NULL, false);
	if (!made.valid)
		return NULL;
	pthread_mutex_lock(&dev->static_lock);
	if (!slot->valid)
		*slot = made;
	pthread_mutex_unlock(&dev->static_lock);
	return slot;
}

/*
 * A picture of two planes (luma; chroma at half the size) as RGB. Texture 0 the luma, 1 the chroma; PACKED: both as RGB10A2, a
 * sample in each of R, G and B. UBO 0: three rows of (Y, Cb, Cr, 1) to R, G, B; the chroma's last column and row.
 */
struct mn_internal_shader *
mn_get_ycc_fs(struct mn_device *dev, bool packed)
{
	struct mn_internal_shader *slot = &dev->ycc_fs[packed];
	pthread_mutex_lock(&dev->static_lock);
	const bool have = slot->valid;
	pthread_mutex_unlock(&dev->static_lock);
	if (have)
		return slot;

	nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT,
		pan_get_nir_shader_compiler_options(dev->arch, MESA_SHADER_FRAGMENT, false), "mn_ycc_%s", packed ? "packed" : "planes");
	b.shader->info.internal = true;
	nir_variable *out = nir_variable_create(b.shader, nir_var_shader_out, glsl_vec4_type(), "c0");
	out->data.location = FRAG_RESULT_DATA0;
	nir_def *row[4];
	for (unsigned i = 0; i < 4; i++)
		row[i] = nir_load_ubo(&b, 4, 32, nir_imm_int(&b, 0), nir_imm_int(&b, i * 16), .align_mul = 16, .range = 64);
	nir_def *at = nir_u2u32(&b, nir_load_pixel_coord(&b));
	nir_def *half = nir_umin(&b, nir_ushr_imm(&b, at, 1), nir_channels(&b, row[3], 0x3));
	nir_def *sample[3];
	for (unsigned i = 0; i < (packed ? 3 : 2); i++) {
		/* the sample's place in its row; three to a word (x / 3, exact below 65536) */
		nir_def *x = nir_channel(&b, i ? half : at, 0), *y = nir_channel(&b, i ? half : at, 1), *in = NULL;
		if (packed) {
			if (i)
				x = nir_iadd_imm(&b, nir_ishl_imm(&b, x, 1), i - 1);
			nir_def *word = nir_ushr_imm(&b, nir_imul_imm(&b, x, 43691), 17);
			in = nir_isub(&b, x, nir_imul_imm(&b, word, 3));
			x = word;
		}
		nir_tex_instr *tex = nir_tex_instr_create(b.shader, 2);
		tex->op = nir_texop_txf;
		tex->sampler_dim = GLSL_SAMPLER_DIM_2D;
		tex->dest_type = nir_type_float32;
		tex->coord_components = 2;
		tex->texture_index = i ? 1 : 0;
		tex->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, nir_vec2(&b, x, y));
		tex->src[1] = nir_tex_src_for_ssa(nir_tex_src_lod, nir_imm_int(&b, 0));
		nir_def_init(&tex->instr, &tex->def, 4, 32);
		nir_builder_instr_insert(&b, &tex->instr);
		if (packed) {
			sample[i] = nir_bcsel(&b, nir_ieq_imm(&b, in, 0), nir_channel(&b, &tex->def, 0),
			                      nir_bcsel(&b, nir_ieq_imm(&b, in, 1), nir_channel(&b, &tex->def, 1), nir_channel(&b, &tex->def, 2)));
		} else {
			sample[i] = nir_channel(&b, &tex->def, 0);
			if (i)
				sample[2] = nir_channel(&b, &tex->def, 1);
		}
	}
	nir_def *rgb[3];
	for (unsigned i = 0; i < 3; i++)
		rgb[i] = nir_ffma(&b, sample[0], nir_channel(&b, row[i], 0),
		                  nir_ffma(&b, sample[1], nir_channel(&b, row[i], 1),
		                           nir_ffma(&b, sample[2], nir_channel(&b, row[i], 2), nir_channel(&b, row[i], 3))));
	nir_store_var(&b, out, nir_vec4(&b, rgb[0], rgb[1], rgb[2], nir_imm_float(&b, 1.0f)), 0xf);

	struct mn_internal_shader made = {0};
	mn_compile_internal(dev, b.shader, &made, NULL, false);
	if (!made.valid)
		return NULL;
	pthread_mutex_lock(&dev->static_lock);
	if (!slot->valid)
		*slot = made;
	pthread_mutex_unlock(&dev->static_lock);
	return slot;
}

struct mn_internal_shader *
mn_get_preload_fs(struct mn_device *dev, uint8_t rt_mask, uint8_t uints, uint8_t sints, bool load_z, bool load_s, bool ms)
{
	if (!ms && !load_z && !load_s && !uints && !sints && rt_mask >= 1 && rt_mask <= 3)
		return dev->preload_fs[rt_mask].valid ? &dev->preload_fs[rt_mask] : NULL;
	uint32_t key = (uint32_t)rt_mask | ((uint32_t)load_z << 8) | ((uint32_t)load_s << 9) | ((uint32_t)ms << 10) |
	               ((uint32_t)uints << 11) | ((uint32_t)sints << 19);
	pthread_mutex_lock(&dev->static_lock);
	for (unsigned i = 0; i < dev->preload_ext_cnt; i++) {
		if (dev->preload_ext[i].key == key) {
			struct mn_internal_shader *r = dev->preload_ext[i].sh.valid ? &dev->preload_ext[i].sh : NULL;
			pthread_mutex_unlock(&dev->static_lock);
			return r;
		}
	}
	if (dev->preload_ext_cnt >= ARRAY_SIZE(dev->preload_ext)) {
		pthread_mutex_unlock(&dev->static_lock);
		return NULL;
	}
	pthread_mutex_unlock(&dev->static_lock);

	const nir_shader_compiler_options *opts =
		pan_get_nir_shader_compiler_options(dev->arch, MESA_SHADER_FRAGMENT, false);
	nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, opts, "mn_preload_ext");
	b.shader->info.internal = true;
	/* one sample's texel for each sample: a multisampled target keeps its samples */
	nir_def *at = nir_u2u32(&b, nir_load_pixel_coord(&b));
	nir_def *sample = ms ? nir_load_sample_id(&b) : NULL;
	if (ms) {
		b.shader->info.fs.uses_sample_shading = true;
		BITSET_SET(b.shader->info.system_values_read, SYSTEM_VALUE_SAMPLE_ID);
	}
	for (unsigned i = 0; i < 10; i++) {
		static const char *const names[] = { "c0", "c1", "c2", "c3", "c4", "c5", "c6", "c7", "z", "s" };
		const bool z = i == 8, st = i == 9;
		const bool u = i < 8 && (uints >> i & 1), n = i < 8 && (sints >> i & 1);
		if (z ? !load_z : st ? !load_s : !(rt_mask & (1u << i))) continue;
		nir_variable *out = nir_variable_create(b.shader, nir_var_shader_out,
			z ? glsl_float_type() : st ? glsl_uint_type() : u ? glsl_uvec4_type() : n ? glsl_ivec4_type() : glsl_vec4_type(), names[i]);
		out->data.location = z ? FRAG_RESULT_DEPTH : st ? FRAG_RESULT_STENCIL : FRAG_RESULT_DATA0 + i;
		nir_tex_instr *tex = nir_tex_instr_create(b.shader, 2);
		tex->op = ms ? nir_texop_txf_ms : nir_texop_txf;
		tex->sampler_dim = ms ? GLSL_SAMPLER_DIM_MS : GLSL_SAMPLER_DIM_2D;
		tex->dest_type = st || u ? nir_type_uint32 : n ? nir_type_int32 : nir_type_float32;
		tex->coord_components = 2;
		tex->texture_index = i;
		tex->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, at);
		tex->src[1] = ms ? nir_tex_src_for_ssa(nir_tex_src_ms_index, sample)
		                 : nir_tex_src_for_ssa(nir_tex_src_lod, nir_imm_int(&b, 0));
		nir_def_init(&tex->instr, &tex->def, 4, 32);
		nir_builder_instr_insert(&b, &tex->instr);
		nir_store_var(&b, out, z || st ? nir_channel(&b, &tex->def, 0) : &tex->def, z || st ? 0x1 : 0xf);
	}
	struct mn_internal_shader made = {0};
	mn_compile_internal(dev, b.shader, &made, NULL, false);
	struct mn_internal_shader *r = NULL;
	pthread_mutex_lock(&dev->static_lock);
	if (made.valid && dev->preload_ext_cnt < ARRAY_SIZE(dev->preload_ext)) {
		const unsigned slot = dev->preload_ext_cnt++;
		dev->preload_ext[slot].key = key;
		dev->preload_ext[slot].sh = made;
		r = &dev->preload_ext[slot].sh;
	}
	pthread_mutex_unlock(&dev->static_lock);
	return r;
}

void
mn_device_init_internals(struct mn_device *dev)
{
	if (dev->internals_ready)
		return;

	/* 1. Pre-frame preload fragment shaders (MTLLoadActionLoad): mask 1=RT0, 2=RT1, 3=RT0+RT1 */
	for (unsigned mask = 1; mask <= 3; mask++) {
		const nir_shader_compiler_options *opts =
			pan_get_nir_shader_compiler_options(dev->arch, MESA_SHADER_FRAGMENT, false);
		char sname[32];
		snprintf(sname, sizeof(sname), "mn_preload_m%u", mask);
		nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, opts, "%s", sname);
		b.shader->info.internal = true;
		nir_def *pc = nir_fadd_imm(&b, nir_u2f32(&b, nir_u2u32(&b, nir_load_pixel_coord(&b))), 0.5f);
		for (unsigned rt = 0; rt < 2; rt++) {
			if (!(mask & (1u << rt)))
				continue;
			char vname[8];
			snprintf(vname, sizeof(vname), "c%u", rt);
			nir_variable *out_col = nir_variable_create(b.shader, nir_var_shader_out, glsl_vec4_type(), vname);
			out_col->data.location = FRAG_RESULT_DATA0 + rt;
			nir_tex_instr *tex = nir_tex_instr_create(b.shader, 2);
			tex->op = nir_texop_txl;
			tex->sampler_dim = GLSL_SAMPLER_DIM_2D;
			tex->dest_type = nir_type_float32;
			tex->coord_components = 2;
			tex->texture_index = rt;
			tex->sampler_index = 0;
			tex->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, pc);
			tex->src[1] = nir_tex_src_for_ssa(nir_tex_src_lod, nir_imm_float(&b, 0.0f));
			nir_def_init(&tex->instr, &tex->def, 4, 32);
			nir_builder_instr_insert(&b, &tex->instr);
			nir_store_var(&b, out_col, &tex->def, 0xf);
		}
		mn_compile_internal(dev, b.shader, &dev->preload_fs[mask], NULL, false);
	}

	/* 2. Blit VS + FS (fullscreen quad from vertex_id 0..3; UBO 0:
	 *    [0..15]  float4 dst_rect (dx, dy, dw, dh)
	 *    [16..31] float4 uv_o_dx  (u0, v0, du_dx, dv_dx)
	 *    [32..47] float4 uv_dy_ld (du_dy, dv_dy, lod, 0) */
	{
		const nir_shader_compiler_options *vopts =
			pan_get_nir_shader_compiler_options(dev->arch, MESA_SHADER_VERTEX, false);
		const nir_shader_compiler_options *fopts =
			pan_get_nir_shader_compiler_options(dev->arch, MESA_SHADER_FRAGMENT, false);

		nir_builder vb = nir_builder_init_simple_shader(MESA_SHADER_VERTEX, vopts, "mn_blit_vs");
		vb.shader->info.internal = true;
		nir_variable *vpos = nir_variable_create(vb.shader, nir_var_shader_out, glsl_vec4_type(), "pos");
		vpos->data.location = VARYING_SLOT_POS;
		nir_variable *vuv = nir_variable_create(vb.shader, nir_var_shader_out, glsl_vec4_type(), "uv");
		vuv->data.location = VARYING_SLOT_VAR0;

		nir_def *vid = nir_load_vertex_id(&vb);
		nir_def *bx = nir_i2f32(&vb, nir_iand_imm(&vb, vid, 1));
		nir_def *by = nir_i2f32(&vb, nir_iand_imm(&vb, nir_ushr_imm(&vb, vid, 1), 1));
		nir_def *drect = nir_load_ubo(&vb, 4, 32, nir_imm_int(&vb, 0), nir_imm_int(&vb, 0),
		                              .align_mul = 16, .range = 16);
		nir_def *uv0dx = nir_load_ubo(&vb, 4, 32, nir_imm_int(&vb, 0), nir_imm_int(&vb, 16),
		                              .align_mul = 16, .range = 16);
		nir_def *uvdyl = nir_load_ubo(&vb, 4, 32, nir_imm_int(&vb, 0), nir_imm_int(&vb, 32),
		                              .align_mul = 16, .range = 16);
		nir_def *px = nir_ffma(&vb, bx, nir_channel(&vb, drect, 2), nir_channel(&vb, drect, 0));
		nir_def *py = nir_ffma(&vb, by, nir_channel(&vb, drect, 3), nir_channel(&vb, drect, 1));
		nir_def *ux = nir_ffma(&vb, by, nir_channel(&vb, uvdyl, 0),
		                       nir_ffma(&vb, bx, nir_channel(&vb, uv0dx, 2), nir_channel(&vb, uv0dx, 0)));
		nir_def *uy = nir_ffma(&vb, by, nir_channel(&vb, uvdyl, 1),
		                       nir_ffma(&vb, bx, nir_channel(&vb, uv0dx, 3), nir_channel(&vb, uv0dx, 1)));
		nir_def *slod = nir_channel(&vb, uvdyl, 2);
		nir_store_var(&vb, vpos, nir_vec4(&vb, px, py, nir_imm_float(&vb, 0.5f), nir_imm_float(&vb, 1.0f)), 0xf);
		nir_store_var(&vb, vuv, nir_vec4(&vb, ux, uy, slod, nir_channel(&vb, uvdyl, 3)), 0xf);

		nir_builder fb = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, fopts, "mn_blit_fs");
		fb.shader->info.internal = true;
		nir_variable *fuv = nir_variable_create(fb.shader, nir_var_shader_in, glsl_vec4_type(), "uv");
		fuv->data.location = VARYING_SLOT_VAR0;
		nir_variable *fout = nir_variable_create(fb.shader, nir_var_shader_out, glsl_vec4_type(), "c0");
		fout->data.location = FRAG_RESULT_DATA0;
		nir_def *coord3 = nir_load_var(&fb, fuv);
		nir_def *coord = nir_trim_vector(&fb, coord3, 2);
		nir_def *lod = nir_channel(&fb, coord3, 2);
		nir_tex_instr *tex = nir_tex_instr_create(fb.shader, 2);
		tex->op = nir_texop_txl;
		tex->sampler_dim = GLSL_SAMPLER_DIM_2D;
		tex->dest_type = nir_type_float32;
		tex->coord_components = 2;
		tex->texture_index = 0;
		tex->sampler_index = 0;
		tex->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, coord);
		tex->src[1] = nir_tex_src_for_ssa(nir_tex_src_lod, lod);
		nir_def_init(&tex->instr, &tex->def, 4, 32);
		nir_builder_instr_insert(&fb, &tex->instr);
		nir_store_var(&fb, fout, &tex->def, 0xf);

		/* ... and from between two planes of a 3D texture */
		nir_builder db = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, fopts, "mn_blit_fs_3d");
		db.shader->info.internal = true;
		nir_variable *duv = nir_variable_create(db.shader, nir_var_shader_in, glsl_vec4_type(), "uv");
		duv->data.location = VARYING_SLOT_VAR0;
		nir_variable *dout = nir_variable_create(db.shader, nir_var_shader_out, glsl_vec4_type(), "c0");
		dout->data.location = FRAG_RESULT_DATA0;
		nir_def *at4 = nir_load_var(&db, duv);
		nir_tex_instr *dt = nir_tex_instr_create(db.shader, 2);
		dt->op = nir_texop_txl;
		dt->sampler_dim = GLSL_SAMPLER_DIM_3D;
		dt->dest_type = nir_type_float32;
		dt->coord_components = 3;
		dt->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, nir_vec3(&db, nir_channel(&db, at4, 0), nir_channel(&db, at4, 1), nir_channel(&db, at4, 3)));
		dt->src[1] = nir_tex_src_for_ssa(nir_tex_src_lod, nir_channel(&db, at4, 2));
		nir_def_init(&dt->instr, &dt->def, 4, 32);
		nir_builder_instr_insert(&db, &dt->instr);
		nir_store_var(&db, dout, &dt->def, 0xf);

		/* 3. MSAA 4x resolve FS (uses pixel_coord, averages 4 samples via txf_ms) */
		nir_builder msb = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, fopts, "mn_blit_fs_ms4");
		msb.shader->info.internal = true;
		nir_variable *msout = nir_variable_create(msb.shader, nir_var_shader_out, glsl_vec4_type(), "c0");
		msout->data.location = FRAG_RESULT_DATA0;
		nir_def *mspc = nir_u2u32(&msb, nir_load_pixel_coord(&msb));
		nir_def *sum = NULL;
		for (unsigned s = 0; s < 4; s++) {
			nir_tex_instr *mt = nir_tex_instr_create(msb.shader, 3);
			mt->op = nir_texop_txf_ms;
			mt->sampler_dim = GLSL_SAMPLER_DIM_MS;
			mt->dest_type = nir_type_float32;
			mt->coord_components = 2;
			mt->texture_index = 0;
			mt->sampler_index = 0;
			mt->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, mspc);
			mt->src[1] = nir_tex_src_for_ssa(nir_tex_src_ms_index, nir_imm_int(&msb, s));
			mt->src[2] = nir_tex_src_for_ssa(nir_tex_src_lod, nir_imm_int(&msb, 0));
			nir_def_init(&mt->instr, &mt->def, 4, 32);
			nir_builder_instr_insert(&msb, &mt->instr);
			sum = sum ? nir_fadd(&msb, sum, &mt->def) : &mt->def;
		}
		nir_store_var(&msb, msout, nir_fmul_imm(&msb, sum, 0.25f), 0xf);
		mn_compile_internal(dev, msb.shader, &dev->blit_fs_ms, NULL, false);

		struct mn_stage vs_st = { .tg_slot = -1 }, fs_st = { .tg_slot = -1 };
		if (mn_prepare_nir_stage(dev, vb.shader, &vs_st) &&
		    mn_prepare_nir_stage(dev, fb.shader, &fs_st)) {
			struct pan_varying_layout vary = {0};
			pan_varying_collect_formats(&vary, vb.shader, dev->gpu_id);
			pan_build_varying_layout_compact(&vary, vb.shader, dev->gpu_id);
			if (mn_finish_nir_stage(dev, vb.shader, &vs_st, &vary, true)) {
				dev->blit_vs.spd_gpu = vs_st.spd_tri_gpu;
				dev->blit_vs.vary_spd_gpu = vs_st.spd_vary_gpu;
				dev->blit_vs.bin_gpu = vs_st.bin_gpu;
				dev->blit_vs.info = vs_st.pan_info;
				dev->blit_vs.valid = true;
			}
			struct mn_stage deep_st = { .tg_slot = -1 };
			if (mn_prepare_nir_stage(dev, db.shader, &deep_st) && mn_finish_nir_stage(dev, db.shader, &deep_st, &vary, false)) {
				dev->blit_fs_3d.spd_gpu = deep_st.spd_gpu;
				dev->blit_fs_3d.bin_gpu = deep_st.bin_gpu;
				dev->blit_fs_3d.info = deep_st.pan_info;
				dev->blit_fs_3d.valid = true;
			}
			if (mn_finish_nir_stage(dev, fb.shader, &fs_st, &vary, false)) {
				dev->blit_fs_rgba.spd_gpu = fs_st.spd_gpu;
				dev->blit_fs_rgba.bin_gpu = fs_st.bin_gpu;
				dev->blit_fs_rgba.info = fs_st.pan_info;
				dev->blit_fs_rgba.valid = true;

				const struct pan_varying_layout *fs_fmt = &fs_st.pan_info.varyings.formats;
				const struct pan_varying_layout *vs_fmt = &vs_st.pan_info.varyings.formats;
				if (fs_fmt->count) {
					pthread_mutex_lock(&dev->static_lock);
					struct mn_ptr vp = mn_pool_alloc(&dev->static_pool,
					                                 fs_fmt->count * pan_size(ATTRIBUTE), 64);
					pthread_mutex_unlock(&dev->static_lock);
					struct mali_attribute_packed *descs = vp.cpu;
					memset(descs, 0, fs_fmt->count * pan_size(ATTRIBUTE));
					for (uint32_t i = 0; i < fs_fmt->count; i++) {
						const struct pan_varying_slot *fsl = pan_varying_layout_slot_at(fs_fmt, i);
						if (!fsl || fsl->section != PAN_VARYING_SECTION_GENERIC)
							continue;
						unsigned off = 0;
						enum pipe_format pf = PIPE_FORMAT_NONE;
						const struct pan_varying_slot *vsl = pan_varying_layout_find_slot(vs_fmt, fsl->location);
						if (vsl) {
							off = vsl->offset;
							nir_alu_type base_t = nir_alu_type_get_base_type(fsl->alu_type);
							nir_alu_type bits = nir_alu_type_get_type_size(vsl->alu_type);
							pf = pan_varying_format(base_t | bits, vsl->ncomps);
						}
						pan_pack(&descs[i], ATTRIBUTE, cfg) {
							cfg.attribute_type = MALI_ATTRIBUTE_TYPE_VERTEX_PACKET;
							cfg.offset_enable = false;
							cfg.format = GENX(pan_format_from_pipe_format)(pf)->hw;
							cfg.table = 61;
							cfg.frequency = MALI_ATTRIBUTE_FREQUENCY_VERTEX;
							cfg.offset = 1024 + off;
							cfg.buffer_index = 0;
							cfg.attribute_stride = vs_fmt->generic_size_B;
							cfg.packet_stride = vs_fmt->generic_size_B + 16;
						}
					}
					dev->blit_fs_vary_gpu = vp.gpu;
					dev->blit_fs_vary_cnt = fs_fmt->count;
				}
			}
		}
		ralloc_free(vb.shader);
		ralloc_free(fb.shader);
		ralloc_free(db.shader);
	}

	dev->internals_ready = true;
}

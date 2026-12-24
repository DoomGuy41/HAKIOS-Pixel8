#!/usr/bin/env python3
# HakiOS's changes to the Mesa copy (components/metal/plugin/tools/mk-mesa-pan.sh runs this after each rsync of the
# user's tree, which stays untouched). Idempotent. Mesa's own rule for its sources: code only, no comments there, so the
# reasons are here:
#  1. kbase_kmod_bo_import_host refuses CSF GPUs outside Windows (Linux kbase has no user-buffer import for them); the
#     HakiOS kernel (zuma_kbase.c mem_import) imports user memory at the same GPU address, so Darwin is let through.
#  2. panfrost_resource_from_host_ptr: a linear Gallium texture over memory the process already has (an IOSurface's
#     pixels), the way panfrost_resource_from_handle wraps a dma-buf: the Metal plug-in draws into IOSurfaces in place.
#  3. bifrost's find_all_dominated_predecessors (loop body of a header, for spill costs and the SSA spiller) swept
#     every block num_blocks-1 times, per loop header: cubic. CoreAnimation's uber fragment shader (thousands of
#     blocks) spent 40 s (PC) / 90 s (phone) there. Same set, computed by walking predecessors back from the header
#     through blocks it dominates.
#  4. panfrost's shader disk cache keys itself on the ELF build-id note, which a Mach-O does not have (it asserts).
#     On Apple the image's LC_UUID (ld derives it from the contents, so each rebuild gets a new one) stands in for
#     it; the cache is built (-Dshader-cache=enabled in mk-mesa-pan.sh) so that CoreAnimation's pipelines, ~1-3 s
#     each on the phone, are compiled once and not at every boot. But the plug-in links Mesa in, so every build of the
#     plug-in alone (hm_gallium.c, HakiosMetalCA.m) got a new UUID and threw the whole cache away: the glass shader's
#     17 s at the first boot of every test build (2026-12-11). Now HAKIOS_MESA_ID, when the plug-in sets it (a hash of
#     the Mesa archives it links, components/metal/gallium/build.sh), comes first: the cache lasts until Mesa changes.
#  5. panfrost_update_state_3d sizes the batch's spill stack only when a shader was bound (PAN_DIRTY_TLS_SIZE);
#     a variant picked at draw time (panfrost_update_active_prim) can spill more than the bound one, and then its
#     spills go to a stack of 0 bytes at address 0 (GPU faults at 0 with CoreAnimation's uber shader, which spills).
#     The size is now taken at every draw.
#  6. panfrost_resource_from_buffer: a linear Gallium texture aliasing an existing Gallium buffer's panfrost_bo at
#     (offset, stride), so Metal buffer-backed textures share the buffer's GPU memory directly with zero staging
#     copies (hm_sync_in) and zero CPU readbacks (hm_sync_out). Also initializes bo->lock in
#     panfrost_resource_from_host_ptr.
#  7. kbase_kmod_kcpu_queue_create: cache ENOTTY so panfrost does not retry the unsupported ioctl and spam mesa.log
#     on every fence export.
#  8. pan_device.h / pan_bo.c: raise MAX_BO_CACHE_BUCKET from 22 (4 MB) to 26 (64 MB) so 3x Retina full-screen targets
#     (6.5-27.5 MB) occupy distinct buckets instead of colliding in one 4 MB bucket; in panfrost_bo_cache_fetch skip
#     busy BOs (continue instead of break) and pick the smallest fitting idle BO without handing a huge BO to a small
#     request; keep BOs warm for 10 s, amortize stale eviction to 8 BOs per put, and cap total cached BO bytes at 48 MB
#     (were 30 s and 160 MB: backboardd held 140 MB of freed BOs on the wallpaper picker, 2026-12-18; the per-frame
#     reuse the cache is for happens within a second).
#  9. panfrost_create_shader_state / panfrost_shader_compile: defer pan_preprocess_nir and IO lowering on non-separate
#     fragment shaders when the disk cache is enabled (computing noperspective_varyings directly from NIR variables and
#     running preprocessing in panfrost_shader_compile only on a disk-cache miss, matching compute shaders). Eliminates
#     2.4-3.9 s x 6 (~17 s) of redundant NIR preprocessing on CoreAnimation's uber shader on every warm boot.
# 10. kbase_kmod_bo_alloc: skip redundant userspace write-combined memset(0) on Darwin because BoardKbaseMem.cpp's
#     kbm_alloc already zeroes and flushes every newly allocated page in the kernel before MEM_ALLOC returns.
# 11. pan_context.h / pan_context.c / pan_shader.c: add dedicated compile_shaders / compile_descs pools guarded by
#     compile_pool_lock so panfrost_shader_get runs disk-cache lookup and Valhall compilation completely unlocked and
#     only locks the compile pools for the ~10 us upload (allowing Metal pipeline creation and linking to run off the
#     device lock without ever stalling frame submission); defer non-separate VS compilation to panfrost_link_shader and
#     compile both FS and VS (with fs->noperspective_varyings) at link time so uber_vertex is never compiled twice or
#     recompiled synchronously on the submit thread; explicitly zero shader keys with memset/memcpy so no union padding
#     bytes ever perturb variant matching or disk-cache keys.
#     (Patch #4 also waits for disk_cache_put on binaries >= 4 KB so duplicate cold compiles immediately hit cache.)
# 12. Panthor on Darwin (zuma_panthor.c, the same /dev/mali0): panthor_kmod_bo_import_host wraps user memory (an
#     IOSurface's pixels) as a BO with HakiOS's PT_HAKIOS_IMPORT ('d' 0xE2, pt_drm.h), private sync like a BO of
#     its own; panfrost_resource_from_host_ptr picks it or kbase's by the device. Darwin has no sync files: a Gallium
#     fence is a copy of the context's syncobj (SYNCOBJ_TRANSFER) instead of an export/import round trip, and
#     fence_server_sync waits on the CPU (the Metal plug-in never calls it).
#     A NO_MMAP BO (an import) is never unmapped by pan_kmod_bo_munmap when the backend has no bo_munmap (panthor):
#     its CPU address is the caller's memory; unmapping it left a hole malloc's deferred reclaim died on (EXC_GUARD).
import sys, re, os

src = sys.argv[1]

# 13. PAN_BO_WB_MMAP (pan_bo.h/.c, pan_resource.c): a Gallium buffer made with PIPE_RESOURCE_FLAG_DRV_PRIV gets a
#     CPU-cacheable mapping (PAN_KMOD_BO_FLAG_WB_MMAP -> BASE_MEM_CACHED_CPU; zuma_kbase.c honors it). Only the Metal
#     plug-in sets that flag, for MTLBuffers; it cleans them before each submit and invalidates the ones the GPU wrote
#     after it (hm_command.c.inc hm_cache_*). CPU reads of write-combined memory (UBO 0's pushed words, uploads,
#     readbacks) were a large share of backboardd's time (2026-12-17). Panfrost's own BOs stay write-combined; the BO
#     cache matches flags, so the two kinds never mix.
# 14. kbase_publish (pan_csf.c): on Darwin always KBASE_IOCTL_CS_QUEUE_KICK. With the stream active it wrote the
#     queue's doorbell word in the user I/O page instead, which zuma_kbase.c can only see by polling: its service thread
#     woke every millisecond while groups were resident, for good on a home screen with a ticking Clock icon, and each
#     submit waited up to 1 ms for the poll. The kick costs one ioctl per submit; the poll is gone (2026-12-17).
# 15. panfrost_screen_bo_cache_bytes (pan_screen.c): the bytes Mesa's BO cache holds, for the Metal plug-in's stats
#     line ("memory MB"): backboardd had 1 GB of GPU memory mapped and the caches' share was not known (2026-12-18).
def patch(path, fn):
    p = os.path.join(src, path)
    s = open(p).read()
    t = fn(s)
    if t != s:
        open(p, 'w').write(t)

def kmod(s):
    old = "#ifndef _WIN32\n   if (kbase_dev->is_csf) {\n      errno = ENOTSUP;"
    new = "#if !defined(_WIN32) && !defined(__APPLE__)\n   if (kbase_dev->is_csf) {\n      errno = ENOTSUP;"
    if new in s:
        return s
    assert old in s, "kbase_kmod_bo_import_host: the CSF refusal moved"
    return s.replace(old, new, 1)

FN = r'''
struct pipe_resource *
panfrost_resource_from_host_ptr(struct pipe_screen *pscreen,
                                const struct pipe_resource *templat,
                                void *ptr, uint64_t size, unsigned offset,
                                unsigned stride)
{
   struct panfrost_device *dev = pan_device(pscreen);
   struct panfrost_resource *rsc = CALLOC_STRUCT(panfrost_resource);
   if (!rsc)
      return NULL;

   struct pipe_resource *prsc = &rsc->base;
   *prsc = *templat;
   pipe_reference_init(&prsc->reference, 1);
   util_range_init(&rsc->valid_buffer_range);
   prsc->screen = pscreen;
   rsc->modifier = DRM_FORMAT_MOD_LINEAR;

   struct pan_image_layout_constraints explicit_layout = {
      .offset_B = offset,
      .wsi_row_pitch_B = stride,
      .strict = true,
   };
   struct pan_image_props iprops = {
      .modifier = DRM_FORMAT_MOD_LINEAR,
      .format = templat->format,
      .dim = panfrost_translate_texture_dimension(templat->target),
      .extent_px = {
         .width = prsc->width0,
         .height = prsc->height0,
         .depth = prsc->depth0,
      },
      .array_size = prsc->array_size,
      .nr_samples = MAX2(prsc->nr_samples, 1),
      .nr_slices = 1,
   };

   if (!panfrost_resource_init_image(pscreen, rsc, &iprops, 0,
                                     &explicit_layout)) {
      panfrost_resource_destroy(pscreen, &rsc->base);
      errno = EDOM;
      return NULL;
   }

   struct pan_kmod_bo *kmod_bo =
      panfrost_device_is_kbase(dev)
         ? kbase_kmod_bo_import_host(dev->kmod.dev, ptr, size)
         : panthor_kmod_bo_import_host(dev->kmod.dev, ptr, size);
   if (!kmod_bo) {
      panfrost_resource_destroy(pscreen, &rsc->base);
      return NULL;
   }

   pthread_mutex_lock(&dev->bo_map_lock);
   struct panfrost_bo *bo = pan_lookup_bo(dev, pan_kmod_bo_handle(kmod_bo));
   bo->dev = dev;
   bo->kmod_bo = kmod_bo;

   struct pan_kmod_vm_op vm_op = {
      .type = PAN_KMOD_VM_OP_TYPE_MAP,
      .va = {
         .start = PAN_KMOD_VM_MAP_AUTO_VA,
         .size = kmod_bo->size,
      },
      .map = {
         .bo = kmod_bo,
         .bo_offset = 0,
      },
   };
   int ret = pan_kmod_vm_bind(dev->kmod.vm, PAN_KMOD_VM_OP_MODE_IMMEDIATE,
                              &vm_op, 1);
   if (ret) {
      pthread_mutex_unlock(&dev->bo_map_lock);
      pan_kmod_bo_put(kmod_bo);
      panfrost_resource_destroy(pscreen, &rsc->base);
      return NULL;
   }
   bo->ptr.gpu = vm_op.va.start + ((uintptr_t)ptr & 4095);
   bo->ptr.cpu = ptr;
   bo->flags = PAN_BO_SHARED;
   bo->label = "host pointer";
   simple_mtx_init(&bo->lock, mtx_plain);
   p_atomic_set(&bo->refcnt, 1);
   pthread_mutex_unlock(&dev->bo_map_lock);

   rsc->bo = bo;
   rsc->plane.base = bo->ptr.gpu;
   rsc->modifier_constant = true;
   BITSET_SET(rsc->valid.data, 0);
   panfrost_resource_set_damage_region(pscreen, &rsc->base, 0, NULL);
   return prsc;
}
'''

FN_BUF = r'''
struct pipe_resource *
panfrost_resource_from_buffer(struct pipe_screen *pscreen,
                              const struct pipe_resource *templat,
                              struct pipe_resource *buf, unsigned offset,
                              unsigned stride)
{
   struct panfrost_resource *src = pan_resource(buf);
   if (!src || !src->bo)
      return NULL;

   struct panfrost_resource *rsc = CALLOC_STRUCT(panfrost_resource);
   if (!rsc)
      return NULL;

   struct pipe_resource *prsc = &rsc->base;
   *prsc = *templat;
   pipe_reference_init(&prsc->reference, 1);
   util_range_init(&rsc->valid_buffer_range);
   prsc->screen = pscreen;
   rsc->modifier = DRM_FORMAT_MOD_LINEAR;

   struct pan_image_layout_constraints explicit_layout = {
      .offset_B = offset,
      .wsi_row_pitch_B = stride,
      .strict = true,
   };
   struct pan_image_props iprops = {
      .modifier = DRM_FORMAT_MOD_LINEAR,
      .format = templat->format,
      .dim = panfrost_translate_texture_dimension(templat->target),
      .extent_px = {
         .width = prsc->width0,
         .height = prsc->height0,
         .depth = prsc->depth0,
      },
      .array_size = prsc->array_size,
      .nr_samples = MAX2(prsc->nr_samples, 1),
      .nr_slices = 1,
   };

   if (!panfrost_resource_init_image(pscreen, rsc, &iprops, 0,
                                     &explicit_layout) ||
       (uint64_t)offset + rsc->plane.layout.data_size_B >
          panfrost_bo_size(src->bo)) {
      panfrost_resource_destroy(pscreen, &rsc->base);
      errno = EDOM;
      return NULL;
   }

   panfrost_bo_reference(src->bo);
   rsc->bo = src->bo;
   rsc->plane.base = src->bo->ptr.gpu;
   rsc->modifier_constant = true;
   BITSET_SET(rsc->valid.data, 0);
   panfrost_resource_set_damage_region(pscreen, &rsc->base, 0, NULL);
   return prsc;
}
'''

def res_c(s):
    if 'panfrost_resource_from_host_ptr' not in s:
        s = s.replace('#include "pan_bo.h"\n', '#include "pan_bo.h"\n#include "kmod/kbase_kmod.h"\n#include "kmod/panthor_kmod.h"\n#include <errno.h>\n', 1)
        s = s + FN
    elif 'simple_mtx_init(&bo->lock, mtx_plain);' not in s[s.index('panfrost_resource_from_host_ptr'):]:
        idx = s.index('panfrost_resource_from_host_ptr')
        s = s[:idx] + s[idx:].replace('   bo->label = "host pointer";\n   p_atomic_set(&bo->refcnt, 1);\n',
                                      '   bo->label = "host pointer";\n   simple_mtx_init(&bo->lock, mtx_plain);\n   p_atomic_set(&bo->refcnt, 1);\n', 1)
    if 'panfrost_resource_from_buffer' not in s:
        s = s + FN_BUF
    return s

DECL = '''
struct pipe_resource *
panfrost_resource_from_host_ptr(struct pipe_screen *pscreen,
                                const struct pipe_resource *templat,
                                void *ptr, uint64_t size, unsigned offset,
                                unsigned stride);
'''

DECL_BUF = '''
struct pipe_resource *
panfrost_resource_from_buffer(struct pipe_screen *pscreen,
                              const struct pipe_resource *templat,
                              struct pipe_resource *buf, unsigned offset,
                              unsigned stride);
'''

def res_h(s):
    if 'panfrost_resource_from_host_ptr' not in s:
        i = s.rindex('#endif')
        s = s[:i] + DECL + '\n' + s[i:]
    if 'panfrost_resource_from_buffer' not in s:
        i = s.rindex('#endif')
        s = s[:i] + DECL_BUF + '\n' + s[i:]
    return s

LOOP_OLD = '''   /* If the CFG was one long chain, we would require |blocks|-1 iters to
    * propagate the in_loop info all the way through.
    */
   for (uint32_t iter = 0; iter < ctx->num_blocks - 1; ++iter) {
      bi_foreach_block(ctx, block) {
         bi_foreach_successor(block, succ) {
            if ((succ == b || BITSET_TEST(out, succ->index)) &&
                BITSET_TEST(dominators, block->index)) {
               BITSET_SET(out, block->index);
               break;
            }
         }
      }
   }
'''
LOOP_NEW = '''   bi_block **stack = malloc(sizeof(bi_block *) * (ctx->num_blocks + 1));
   unsigned n = 0;
   stack[n++] = b;
   while (n) {
      bi_block *cur = stack[--n];
      bi_foreach_predecessor(cur, pred) {
         bi_block *p = *pred;
         if (BITSET_TEST(dominators, p->index) && !BITSET_TEST(out, p->index)) {
            BITSET_SET(out, p->index);
            stack[n++] = p;
         }
      }
   }
   free(stack);
'''

CACHE_OLD = '''#ifdef ENABLE_SHADER_CACHE
   const char *renderer = screen->base.get_name(&screen->base);

   const struct build_id_note *note =
      build_id_find_nhdr_for_addr(panfrost_disk_cache_init);
   assert(note && build_id_length(note) == BUILD_ID_EXPECTED_HASH_LENGTH); /* sha1 */

   const uint8_t *id_sha1 = build_id_data(note);
   assert(id_sha1);

   char timestamp[BLAKE3_HEX_LEN];
   _mesa_sha1_format(timestamp, id_sha1);
'''
CACHE_NEW = '''#ifdef ENABLE_SHADER_CACHE
   const char *renderer = screen->base.get_name(&screen->base);

#ifdef __APPLE__
   char timestamp[BLAKE3_HEX_LEN];
   const char *fixed_id = getenv("HAKIOS_MESA_ID");
   if (fixed_id && fixed_id[0] && strlen(fixed_id) < sizeof(timestamp)) {
      snprintf(timestamp, sizeof(timestamp), "%s", fixed_id);
   } else {
   Dl_info info;
   const void *self = (const void *)panfrost_disk_cache_init;
#if __has_feature(ptrauth_calls)
   self = ptrauth_strip(self, ptrauth_key_function_pointer);
#endif
   if (!dladdr(self, &info) || info.dli_fbase == NULL)
      return;
   const struct mach_header_64 *mh = info.dli_fbase;
   const uint8_t *lc = (const uint8_t *)(mh + 1);
   const struct uuid_command *uc = NULL;
   for (uint32_t i = 0; i < mh->ncmds; i++) {
      const struct load_command *c = (const struct load_command *)lc;
      if (c->cmd == LC_UUID) {
         uc = (const struct uuid_command *)c;
         break;
      }
      lc += c->cmdsize;
   }
   if (uc == NULL)
      return;
   for (unsigned i = 0; i < 16; i++)
      snprintf(timestamp + 2 * i, 3, "%02x", uc->uuid[i]);
   }
#else
   const struct build_id_note *note =
      build_id_find_nhdr_for_addr(panfrost_disk_cache_init);
   assert(note && build_id_length(note) == BUILD_ID_EXPECTED_HASH_LENGTH); /* sha1 */

   const uint8_t *id_sha1 = build_id_data(note);
   assert(id_sha1);

   char timestamp[BLAKE3_HEX_LEN];
   _mesa_sha1_format(timestamp, id_sha1);
#endif
'''
CACHE_INC = '''#include "util/mesa-blake3.h"
'''
CACHE_INC_NEW = '''#include "util/mesa-blake3.h"
#ifdef __APPLE__
#include <dlfcn.h>
#include <mach-o/loader.h>
#if __has_feature(ptrauth_calls)
#include <ptrauth.h>
#endif
#endif
'''

CACHE_NEW_V1 = CACHE_NEW.replace('''   const char *fixed_id = getenv("HAKIOS_MESA_ID");
   if (fixed_id && fixed_id[0] && strlen(fixed_id) < sizeof(timestamp)) {
      snprintf(timestamp, sizeof(timestamp), "%s", fixed_id);
   } else {
''', '', 1).replace('''      snprintf(timestamp + 2 * i, 3, "%02x", uc->uuid[i]);
   }
''', '''      snprintf(timestamp + 2 * i, 3, "%02x", uc->uuid[i]);
''', 1)

def cache(s):
    if 'HAKIOS_MESA_ID' not in s:
        if 'LC_UUID' in s:
            s = s.replace(CACHE_NEW_V1, CACHE_NEW, 1)
        else:
            s = s.replace(CACHE_INC, CACHE_INC_NEW, 1)
            s = s.replace(CACHE_OLD, CACHE_NEW, 1)
    old_put = '   disk_cache_put(cache, cache_key, blob.data, blob.size, NULL);\n   blob_finish(&blob);\n'
    new_put = '   disk_cache_put(cache, cache_key, blob.data, blob.size, NULL);\n   if (binary->binary.size >= 4096)\n      disk_cache_wait_for_idle(cache);\n   blob_finish(&blob);\n'
    if 'disk_cache_wait_for_idle(cache);' not in s:
        assert old_put in s, "pan_disk_cache.c disk_cache_put moved"
        s = s.replace(old_put, new_put, 1)
    return s

def tls(s):
    return s.replace('''   if (dirty & PAN_DIRTY_TLS_SIZE)
      panfrost_batch_adjust_stack_size(batch);
''', '''   panfrost_batch_adjust_stack_size(batch);
''', 1)

def loops(s):
    return s.replace(LOOP_OLD, LOOP_NEW, 1)

def kcpu(s):
    old = '''int
kbase_kmod_kcpu_queue_create(struct pan_kmod_dev *dev)
{
   struct kbase_ioctl_kcpu_queue_new create = {0};

   if (ioctl(dev->fd, KBASE_IOCTL_KCPU_QUEUE_CREATE, &create)) {
      mesa_loge("kbase: KCPU queue creation failed: %s", strerror(errno));
      return -1;
   }

   return create.id;
}'''
    new = '''int
kbase_kmod_kcpu_queue_create(struct pan_kmod_dev *dev)
{
   static bool no_kcpu;
   if (no_kcpu)
      return -1;

   struct kbase_ioctl_kcpu_queue_new create = {0};

   if (ioctl(dev->fd, KBASE_IOCTL_KCPU_QUEUE_CREATE, &create)) {
      if (errno == ENOTTY)
         no_kcpu = true;
      else
         mesa_loge("kbase: KCPU queue creation failed: %s", strerror(errno));
      return -1;
   }

   return create.id;
}'''
    if 'static bool no_kcpu;' in s:
        return s
    assert old in s, "kbase_kmod_kcpu_queue_create moved"
    return s.replace(old, new, 1)

def kmod_no_zero(s):
    old = '   if (commit_pages && !(kmod_flags & PAN_KMOD_BO_FLAG_NO_ZERO)) {\n'
    new = '#ifndef __APPLE__\n   if (commit_pages && !(kmod_flags & PAN_KMOD_BO_FLAG_NO_ZERO)) {\n'
    end_old = '         if (pan_kmod_ioctl(dev->fd, KBASE_IOCTL_MEM_SYNC, &sync_req))\n            mesa_loge("kbase: KBASE_IOCTL_MEM_SYNC failed: %s",\n                      strerror(errno));\n      }\n   }\n'
    end_new = '         if (pan_kmod_ioctl(dev->fd, KBASE_IOCTL_MEM_SYNC, &sync_req))\n            mesa_loge("kbase: KBASE_IOCTL_MEM_SYNC failed: %s",\n                      strerror(errno));\n      }\n   }\n#endif\n'
    if new in s:
        return s
    assert old in s and end_old in s, "kbase_kmod_bo_alloc zero loop moved"
    s = s.replace(old, new, 1)
    s = s.replace(end_old, end_new, 1)
    return s

def bo_cache_dev_h(s):
    if 'size_t total_size;' in s and '#define MAX_BO_CACHE_BUCKET (26)' in s:
        return s
    s = s.replace('#define MAX_BO_CACHE_BUCKET (22) /* 2^22 = 4MB */',
                  '#define MAX_BO_CACHE_BUCKET (26)', 1)
    old = '      struct list_head lru;\n'
    new = '      struct list_head lru;\n      size_t total_size;\n'
    assert old in s, "pan_device.h bo_cache.lru moved"
    s = s.replace(old, new, 1)
    return s

BO_FETCH_OLD = '''static struct panfrost_bo *
panfrost_bo_cache_fetch(struct panfrost_device *dev, size_t size,
                        uint32_t flags, const char *label, bool dontwait)
{
   pthread_mutex_lock(&dev->bo_cache.lock);
   struct list_head *bucket = pan_bucket(dev, size);
   struct panfrost_bo *bo = NULL;

   /* Iterate the bucket looking for something suitable */
   list_for_each_entry_safe(struct panfrost_bo, entry, bucket, bucket_link) {
      if (panfrost_bo_size(entry) < size || entry->flags != flags)
         continue;

      /* If the oldest BO in the cache is busy, likely so is
       * everything newer, so bail. */
      if (!panfrost_bo_wait(entry, dontwait ? 0 : INT64_MAX, true))
         break;

      /* This one works, splice it out of the cache */
      list_del(&entry->bucket_link);
      list_del(&entry->lru_link);

      if (!pan_kmod_bo_make_unevictable(entry->kmod_bo)) {
         panfrost_bo_free(entry);
         continue;
      }
      /* Let's go! */
      bo = entry;
      break;
   }
   pthread_mutex_unlock(&dev->bo_cache.lock);

   return bo;
}'''

BO_FETCH_NEW = '''static struct panfrost_bo *
panfrost_bo_cache_fetch(struct panfrost_device *dev, size_t size,
                        uint32_t flags, const char *label, bool dontwait)
{
   pthread_mutex_lock(&dev->bo_cache.lock);
   struct list_head *bucket = pan_bucket(dev, size);
   struct panfrost_bo *bo = NULL;

   for (;;) {
      struct panfrost_bo *best = NULL;
      size_t best_sz = 0;
      unsigned scanned = 0;

      list_for_each_entry_safe(struct panfrost_bo, entry, bucket, bucket_link) {
         size_t esz = panfrost_bo_size(entry);
         if (esz < size || entry->flags != flags)
            continue;
         if (esz > size * 2 && esz > (2u << 20))
            continue;
         if (best && esz >= best_sz)
            continue;
         if (++scanned > 32 && best)
            break;

         if (!panfrost_bo_wait(entry, dontwait ? 0 : INT64_MAX, true)) {
            if (!dontwait)
               break;
            continue;
         }

         best = entry;
         best_sz = esz;
         if (esz == size)
            break;
      }

      if (!best)
         break;

      list_del(&best->bucket_link);
      list_del(&best->lru_link);
      dev->bo_cache.total_size -= best_sz;

      if (!pan_kmod_bo_make_unevictable(best->kmod_bo)) {
         panfrost_bo_free(best);
         continue;
      }
      bo = best;
      break;
   }
   pthread_mutex_unlock(&dev->bo_cache.lock);

   return bo;
}'''

BO_EVICT_NEW = '''static void
panfrost_bo_cache_evict_stale_bos(struct panfrost_device *dev)
{
   struct timespec time;
   unsigned stale_evicted = 0;
   const size_t max_bytes = 48ull << 20;

   clock_gettime(CLOCK_MONOTONIC, &time);
   list_for_each_entry_safe(struct panfrost_bo, entry, &dev->bo_cache.lru,
                            lru_link) {
      bool over_cap = dev->bo_cache.total_size > max_bytes;
      bool stale = (time.tv_sec - entry->last_used > 10);
      if (!over_cap && (!stale || stale_evicted >= 8))
         break;

      size_t esz = panfrost_bo_size(entry);
      list_del(&entry->bucket_link);
      list_del(&entry->lru_link);
      dev->bo_cache.total_size -= esz;
      panfrost_bo_free(entry);
      if (stale)
         stale_evicted++;
   }
}'''

def bo_cache_c(s):
    if BO_FETCH_OLD in s:
        s = s.replace(BO_FETCH_OLD, BO_FETCH_NEW, 1)
    if 'const size_t max_bytes = 48ull << 20;' not in s:
        m = re.search(r'static void\npanfrost_bo_cache_evict_stale_bos\(struct panfrost_device \*dev\)\n\{.*?\n\}', s, re.S)
        assert m, "panfrost_bo_cache_evict_stale_bos moved"
        s = s[:m.start()] + BO_EVICT_NEW + s[m.end():]
    if 'dev->bo_cache.total_size += panfrost_bo_size(bo);' not in s:
        old_put = '   list_addtail(&bo->lru_link, &dev->bo_cache.lru);\n'
        new_put = '   list_addtail(&bo->lru_link, &dev->bo_cache.lru);\n   dev->bo_cache.total_size += panfrost_bo_size(bo);\n'
        assert old_put in s, "panfrost_bo_cache_put lru_link moved"
        s = s.replace(old_put, new_put, 1)
    if 'dev->bo_cache.total_size = 0;' not in s:
        old_all = '   pthread_mutex_unlock(&dev->bo_cache.lock);\n}\n\nint\npanfrost_bo_mmap'
        new_all = '   dev->bo_cache.total_size = 0;\n   pthread_mutex_unlock(&dev->bo_cache.lock);\n}\n\nint\npanfrost_bo_mmap'
        assert old_all in s, "panfrost_bo_cache_evict_all moved"
        s = s.replace(old_all, new_all, 1)
    return s

def compile_pools_h(s):
    if 'compile_pool_lock' in s:
        return s
    old = '   struct panfrost_pool descs, shaders;\n'
    new = '   struct panfrost_pool descs, shaders;\n   simple_mtx_t compile_pool_lock;\n   struct panfrost_pool compile_descs, compile_shaders;\n'
    assert old in s, "pan_context.h pools moved"
    return s.replace(old, new, 1)

def compile_pools_c(s):
    if 'compile_pool_lock' in s:
        return s
    old_d = '   panfrost_pool_cleanup(&panfrost->descs);\n   panfrost_pool_cleanup(&panfrost->shaders);\n'
    new_d = ('   panfrost_pool_cleanup(&panfrost->descs);\n'
             '   panfrost_pool_cleanup(&panfrost->shaders);\n'
             '   panfrost_pool_cleanup(&panfrost->compile_descs);\n'
             '   panfrost_pool_cleanup(&panfrost->compile_shaders);\n'
             '   simple_mtx_destroy(&panfrost->compile_pool_lock);\n')
    assert old_d in s, "pan_context.c destroy moved"
    s = s.replace(old_d, new_d, 1)
    old_i = '''   if (panfrost_pool_init(&ctx->descs, ctx, dev, 0, 4096, "Descriptors", true,
                          false) ||

       panfrost_pool_init(&ctx->shaders, ctx, dev, PAN_BO_EXECUTE, 4096,
                          "Shaders", true, false)) {
      goto failed;
   }'''
    new_i = '''   simple_mtx_init(&ctx->compile_pool_lock, mtx_plain);
   if (panfrost_pool_init(&ctx->descs, ctx, dev, 0, 4096, "Descriptors", true,
                          false) ||

       panfrost_pool_init(&ctx->shaders, ctx, dev, PAN_BO_EXECUTE, 4096,
                          "Shaders", true, false) ||
       panfrost_pool_init(&ctx->compile_descs, ctx, dev, 0, 4096,
                          "Compile Descriptors", true, false) ||
       panfrost_pool_init(&ctx->compile_shaders, ctx, dev, PAN_BO_EXECUTE, 4096,
                          "Compile Shaders", true, false)) {
      goto failed;
   }'''
    assert old_i in s, "pan_context.c init moved"
    s = s.replace(old_i, new_i, 1)
    return s

def shader_concurrent_and_link(s):
    if 'compile_pool_lock' in s:
        return s
    old_get_sig = '''static void
panfrost_shader_get(struct pipe_screen *pscreen,
                    struct panfrost_pool *shader_pool,
                    struct panfrost_pool *desc_pool,
                    struct panfrost_uncompiled_shader *uncompiled,
                    struct util_debug_callback *dbg,
                    struct panfrost_compiled_shader *state,
                    unsigned req_local_mem)'''
    new_get_sig = '''static void
panfrost_shader_get(struct pipe_screen *pscreen,
                    struct panfrost_pool *shader_pool,
                    struct panfrost_pool *desc_pool,
                    simple_mtx_t *pool_lock,
                    struct panfrost_uncompiled_shader *uncompiled,
                    struct util_debug_callback *dbg,
                    struct panfrost_compiled_shader *state,
                    unsigned req_local_mem)'''
    old_get_up = '''   if (res.binary.size) {
      state->bin = panfrost_pool_take_ref(
         shader_pool,
         pan_pool_upload_aligned(&shader_pool->base, res.binary.data,
                                 res.binary.size, 128));
   }

   util_dynarray_fini(&res.binary);

   /* Don't upload RSD for fragment shaders since they need draw-time
    * merging for e.g. depth/stencil/alpha. RSDs are replaced by simpler
    * shader program descriptors on Valhall, which can be preuploaded even
    * for fragment shaders. */
   bool upload =
      !(uncompiled->nir->info.stage == MESA_SHADER_FRAGMENT && dev->arch <= 7);
   screen->vtbl.prepare_shader(state, desc_pool, upload);'''
    new_get_up = '''   bool upload =
      !(uncompiled->nir->info.stage == MESA_SHADER_FRAGMENT && dev->arch <= 7);
   if (pool_lock)
      simple_mtx_lock(pool_lock);
   if (res.binary.size) {
      state->bin = panfrost_pool_take_ref(
         shader_pool,
         pan_pool_upload_aligned(&shader_pool->base, res.binary.data,
                                 res.binary.size, 128));
   }
   screen->vtbl.prepare_shader(state, desc_pool, upload);
   if (pool_lock)
      simple_mtx_unlock(pool_lock);

   util_dynarray_fini(&res.binary);'''
    old_nv = '''   *prog = (struct panfrost_compiled_shader){
      .key = *key,
      .stream_output = uncompiled->stream_output,
   };

   panfrost_shader_get(ctx->base.screen, &ctx->shaders, &ctx->descs, uncompiled,
                       &ctx->base.debug, prog, 0);'''
    new_nv = '''   memset(prog, 0, sizeof(*prog));
   memcpy(&prog->key, key, sizeof(*key));
   prog->stream_output = uncompiled->stream_output;

   panfrost_shader_get(ctx->base.screen, &ctx->compile_shaders,
                       &ctx->compile_descs, &ctx->compile_pool_lock, uncompiled,
                       &ctx->base.debug, prog, 0);'''
    old_upd_key = '''   struct panfrost_shader_key key = {0};
   panfrost_build_key(ctx, &key, uncompiled);'''
    new_upd_key = '''   struct panfrost_shader_key key;
   memset(&key, 0, sizeof(key));
   panfrost_build_key(ctx, &key, uncompiled);'''
    old_def_key = '''static struct panfrost_shader_key
panfrost_default_shader_key(struct panfrost_uncompiled_shader *so)
{
   struct panfrost_shader_key key = {0};'''
    new_def_key = '''static struct panfrost_shader_key
panfrost_default_shader_key(struct panfrost_uncompiled_shader *so)
{
   struct panfrost_shader_key key;
   memset(&key, 0, sizeof(key));'''
    old_xfb = '''      panfrost_shader_get(ctx->base.screen, &ctx->shaders, &ctx->descs, so,
                          &ctx->base.debug, so->xfb, 0);'''
    new_xfb = '''      panfrost_shader_get(ctx->base.screen, &ctx->compile_shaders,
                          &ctx->compile_descs, &ctx->compile_pool_lock, so,
                          &ctx->base.debug, so->xfb, 0);'''
    old_defer_pre = '''   if (nir->info.stage == MESA_SHADER_FRAGMENT && !nir->info.separate_shader)
      return so;'''
    new_defer_pre = '''   if ((nir->info.stage == MESA_SHADER_FRAGMENT ||
        nir->info.stage == MESA_SHADER_VERTEX) &&
       !nir->info.separate_shader)
      return so;'''
    old_link = '''static void
panfrost_link_shader(struct pipe_context *pctx, void** handles)
{
   struct panfrost_context *ctx = pan_context(pctx);
   struct panfrost_uncompiled_shader *vs = handles[MESA_SHADER_VERTEX];
   struct panfrost_uncompiled_shader *fs = handles[MESA_SHADER_FRAGMENT];

   if (!fs || fs->nir->info.separate_shader)
      return;

   /* We only handle VS and FS for now, it's not clear how varying layout will
    * fit when more shader types are supported.  So assert those are the only
    * shaders present.
    */
   for (unsigned i = 0; i < MESA_SHADER_MESH_STAGES; i++) {
      if (i != MESA_SHADER_VERTEX && i != MESA_SHADER_FRAGMENT)
         assert(handles[i] == NULL);
   }

   /* Only copy the varying layout if we have a VS, sometimes we don't have one
    * (e.g. fixed-function VS), in those cases we just compile a default FS.
    */
   if (vs)
      fs->vs_varying_layout = vs->vs_varying_layout;

   simple_mtx_lock(&fs->lock);

   struct panfrost_shader_key key = panfrost_default_shader_key(fs);
   panfrost_new_variant_locked(ctx, fs, &key);

   simple_mtx_unlock(&fs->lock);
}'''
    new_link = '''static void
panfrost_link_shader(struct pipe_context *pctx, void** handles)
{
   struct panfrost_context *ctx = pan_context(pctx);
   struct panfrost_uncompiled_shader *vs = handles[MESA_SHADER_VERTEX];
   struct panfrost_uncompiled_shader *fs = handles[MESA_SHADER_FRAGMENT];

   for (unsigned i = 0; i < MESA_SHADER_MESH_STAGES; i++) {
      if (i != MESA_SHADER_VERTEX && i != MESA_SHADER_FRAGMENT)
         assert(handles[i] == NULL);
   }

   if (fs && !fs->nir->info.separate_shader) {
      if (vs)
         fs->vs_varying_layout = vs->vs_varying_layout;

      simple_mtx_lock(&fs->lock);
      struct panfrost_shader_key key = panfrost_default_shader_key(fs);
      bool have_fs = false;
      util_dynarray_foreach(&fs->variants, struct panfrost_compiled_shader, so) {
         if (memcmp(&key, &so->key, sizeof(key)) == 0) {
            have_fs = true;
            break;
         }
      }
      if (!have_fs)
         panfrost_new_variant_locked(ctx, fs, &key);
      simple_mtx_unlock(&fs->lock);
   }

   if (vs && !vs->nir->info.separate_shader) {
      simple_mtx_lock(&vs->lock);
      struct panfrost_shader_key vkey;
      memset(&vkey, 0, sizeof(vkey));
      vkey.vs.noperspective_varyings = fs ? fs->noperspective_varyings : 0;
      bool have_vs = false;
      util_dynarray_foreach(&vs->variants, struct panfrost_compiled_shader, so) {
         if (memcmp(&vkey, &so->key, sizeof(vkey)) == 0) {
            have_vs = true;
            break;
         }
      }
      if (!have_vs)
         panfrost_new_variant_locked(ctx, vs, &vkey);
      simple_mtx_unlock(&vs->lock);
   }
}'''
    old_cs = '''   panfrost_shader_get(pctx->screen, &ctx->shaders, &ctx->descs, so,
                       &ctx->base.debug, v, cso->static_shared_mem);'''
    new_cs = '''   panfrost_shader_get(pctx->screen, &ctx->compile_shaders,
                       &ctx->compile_descs, &ctx->compile_pool_lock, so,
                       &ctx->base.debug, v, cso->static_shared_mem);'''
    for name, o in [('sig', old_get_sig), ('up', old_get_up), ('nv', old_nv),
                    ('upd', old_upd_key), ('def', old_def_key), ('xfb', old_xfb),
                    ('defer', old_defer_pre), ('link', old_link), ('cs', old_cs)]:
        assert o in s, f"pan_shader.c chunk {name} moved"
    s = s.replace(old_get_sig, new_get_sig, 1)
    s = s.replace(old_get_up, new_get_up, 1)
    s = s.replace(old_nv, new_nv, 1)
    s = s.replace(old_upd_key, new_upd_key, 1)
    s = s.replace(old_def_key, new_def_key, 1)
    s = s.replace(old_xfb, new_xfb, 1)
    s = s.replace(old_defer_pre, new_defer_pre, 1)
    s = s.replace(old_link, new_link, 1)
    s = s.replace(old_cs, new_cs, 1)
    return s

def defer_fs_preprocess(s):
    if 'pan_screen(pctx->screen)->disk_cache != NULL' in s:
        return s
    old1 = '''static void
panfrost_shader_compile('''
    new1 = '''static unsigned glsl_type_size(const struct glsl_type *type, bool bindless);

static void
panfrost_shader_compile('''
    old2 = '''   if (mesa_shader_stage_is_compute(s->info.stage)) {
      pan_preprocess_nir(s, panfrost_device_gpu_id(dev));
   }'''
    new2 = '''   if (mesa_shader_stage_is_compute(s->info.stage)) {
      pan_preprocess_nir(s, panfrost_device_gpu_id(dev));
   } else if (s->info.stage == MESA_SHADER_FRAGMENT && !s->info.io_lowered) {
      pan_preprocess_nir(s, panfrost_device_gpu_id(dev));
      if (!s->info.io_lowered) {
         NIR_PASS(_, s, nir_lower_indirect_derefs_to_if_else_trees,
                  nir_var_shader_in | nir_var_shader_out, UINT32_MAX);
         NIR_PASS(_, s, nir_lower_io, nir_var_shader_in | nir_var_shader_out,
                  glsl_type_size, nir_lower_io_use_interpolated_input_intrinsics);
         NIR_PASS(_, s, nir_opt_constant_folding);
      }
      NIR_PASS(_, s, nir_shader_intrinsics_pass,
               lower_sample_mask_writes, nir_metadata_control_flow, NULL);
   }'''
    old3 = '''   /* Then run the suite of lowering and optimization, including I/O lowering */
   pan_preprocess_nir(nir, panfrost_device_gpu_id(dev));'''
    new3 = '''   if (nir->info.stage == MESA_SHADER_FRAGMENT && !nir->info.separate_shader &&
       !nir->info.fs.accesses_pixel_local_storage && !nir->xfb_info &&
       !(nir->info.outputs_written & BITFIELD_BIT(FRAG_RESULT_COLOR)) &&
       !nir->info.io_lowered && pan_screen(pctx->screen)->disk_cache != NULL) {
      so->noperspective_varyings =
         pan_nir_collect_noperspective_varyings_fs(nir);
      return so;
   }

   /* Then run the suite of lowering and optimization, including I/O lowering */
   pan_preprocess_nir(nir, panfrost_device_gpu_id(dev));'''
    assert old1 in s and old2 in s and old3 in s, "pan_shader.c moved"
    s = s.replace(old1, new1, 1)
    s = s.replace(old2, new2, 1)
    s = s.replace(old3, new3, 1)
    return s

def kbase_reaper_h(s):
    if 'reaper_thread' in s:
        return s
    s = s.replace('#include <stdint.h>\n', '#include <stdint.h>\n#include <pthread.h>\n', 1)
    old_st = '   struct panfrost_kbase_deferred_bo *deferred;\n   unsigned deferred_count, deferred_cap;\n'
    new_st = ('   struct panfrost_kbase_deferred_bo *deferred;\n'
              '   unsigned deferred_count, deferred_cap;\n'
              '   pthread_mutex_t reaper_mtx;\n'
              '   pthread_cond_t reaper_cond;\n'
              '   pthread_t reaper_thread;\n'
              '   bool reaper_started, reaper_stop, reaper_wake;\n')
    old_fn = 'void panfrost_kbase_reap(struct panfrost_device *dev, bool wait);\n'
    new_fn = ('void panfrost_kbase_reap(struct panfrost_device *dev, bool wait);\n'
              'void panfrost_kbase_reap_async(struct panfrost_device *dev);\n')
    assert old_st in s and old_fn in s, "pan_kbase.h moved"
    s = s.replace(old_st, new_st, 1)
    s = s.replace(old_fn, new_fn, 1)
    return s

KBASE_REAPER_FN = '''static bool kbase_sync_done(struct panfrost_device *dev, const struct panfrost_kbase_bo_sync *sync);

static void *
kbase_reaper_main(void *arg)
{
   struct panfrost_device *dev = arg;
   struct panfrost_kbase_dev *kb = dev->kbase;
#ifdef __APPLE__
   pthread_setname_np("panfrost-reaper");
   pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
#endif
   for (;;) {
      pthread_mutex_lock(&kb->reaper_mtx);
      bool stop = kb->reaper_stop;
      kb->reaper_wake = false;
      pthread_mutex_unlock(&kb->reaper_mtx);
      if (stop)
         break;

      struct pan_kmod_bo *done[64];
      unsigned ndone = 0;
      unsigned rem = 0;

      simple_mtx_lock(&kb->deferred_lock);
      for (unsigned i = 0; i < kb->deferred_count && ndone < ARRAY_SIZE(done);) {
         struct panfrost_kbase_deferred_bo *d = &kb->deferred[i];
         if (kbase_sync_done(dev, &d->sync)) {
            done[ndone++] = d->bo;
            *d = kb->deferred[--kb->deferred_count];
         } else {
            i++;
         }
      }
      rem = kb->deferred_count;
      simple_mtx_unlock(&kb->deferred_lock);

      for (unsigned i = 0; i < ndone; i++)
         pan_kmod_bo_put(done[i]);

      if (ndone == ARRAY_SIZE(done))
         continue;

      pthread_mutex_lock(&kb->reaper_mtx);
      if (!kb->reaper_stop && !kb->reaper_wake) {
         if (rem == 0) {
            pthread_cond_wait(&kb->reaper_cond, &kb->reaper_mtx);
         } else {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_nsec += 10000000;
            if (ts.tv_nsec >= 1000000000) {
               ts.tv_sec += 1;
               ts.tv_nsec -= 1000000000;
            }
            pthread_cond_timedwait(&kb->reaper_cond, &kb->reaper_mtx, &ts);
         }
      }
      pthread_mutex_unlock(&kb->reaper_mtx);
   }
   return NULL;
}

'''

def kbase_reaper_c(s):
    if 'kbase_reaper_main' in s:
        return s
    old_inc = '#include <unistd.h>\n'
    new_inc = '#include <unistd.h>\n#include <time.h>\n#ifdef __APPLE__\n#include <pthread/qos.h>\n#endif\n'
    assert old_inc in s, "pan_kbase.c include moved"
    s = s.replace(old_inc, new_inc, 1)
    old_init_hdr = 'int\npanfrost_kbase_dev_init(struct panfrost_device *dev)\n{'
    assert old_init_hdr in s, "pan_kbase.c init hdr moved"
    s = s.replace(old_init_hdr, KBASE_REAPER_FN + old_init_hdr, 1)
    old_init_tail = '   kb->stats_start = os_time_get_nano();\n   dev->kbase = kb;\n   return 0;'
    new_init_tail = ('   kb->stats_start = os_time_get_nano();\n'
                     '   pthread_mutex_init(&kb->reaper_mtx, NULL);\n'
                     '   pthread_cond_init(&kb->reaper_cond, NULL);\n'
                     '   dev->kbase = kb;\n'
                     '   if (pthread_create(&kb->reaper_thread, NULL, kbase_reaper_main, dev) == 0)\n'
                     '      kb->reaper_started = true;\n'
                     '   return 0;')
    old_fini = '   panfrost_kbase_reap(dev, true);\n   free(kb->deferred);\n'
    new_fini = ('   if (kb->reaper_started) {\n'
                '      pthread_mutex_lock(&kb->reaper_mtx);\n'
                '      kb->reaper_stop = true;\n'
                '      pthread_cond_broadcast(&kb->reaper_cond);\n'
                '      pthread_mutex_unlock(&kb->reaper_mtx);\n'
                '      pthread_join(kb->reaper_thread, NULL);\n'
                '      kb->reaper_started = false;\n'
                '   }\n'
                '   pthread_cond_destroy(&kb->reaper_cond);\n'
                '   pthread_mutex_destroy(&kb->reaper_mtx);\n'
                '   panfrost_kbase_reap(dev, true);\n'
                '   free(kb->deferred);\n')
    old_defer = '''void
panfrost_kbase_defer_put(struct panfrost_device *dev, struct pan_kmod_bo *bo,
                         const struct panfrost_kbase_bo_sync *sync)
{
   struct panfrost_kbase_dev *kb = dev->kbase;

   if (kbase_sync_done(dev, sync)) {
      pan_kmod_bo_put(bo);
      panfrost_kbase_reap(dev, false);
      return;
   }

   simple_mtx_lock(&kb->deferred_lock);
   if (kb->deferred_count == kb->deferred_cap) {
      unsigned cap = MAX2(64, kb->deferred_cap * 2);
      struct panfrost_kbase_deferred_bo *arr =
         realloc(kb->deferred, cap * sizeof(*arr));

      if (!arr) {
         simple_mtx_unlock(&kb->deferred_lock);
         kbase_sync_wait(dev, sync);
         pan_kmod_bo_put(bo);
         return;
      }
      kb->deferred = arr;
      kb->deferred_cap = cap;
   }
   kb->deferred[kb->deferred_count++] = (struct panfrost_kbase_deferred_bo){
      .bo = bo,
      .sync = *sync,
   };
   simple_mtx_unlock(&kb->deferred_lock);
}'''
    new_defer = '''void
panfrost_kbase_reap_async(struct panfrost_device *dev)
{
   struct panfrost_kbase_dev *kb = dev->kbase;
   if (!kb)
      return;
   if (!kb->reaper_started) {
      panfrost_kbase_reap(dev, false);
      return;
   }
   if (p_atomic_read(&kb->deferred_count) == 0)
      return;
   pthread_mutex_lock(&kb->reaper_mtx);
   kb->reaper_wake = true;
   pthread_cond_signal(&kb->reaper_cond);
   pthread_mutex_unlock(&kb->reaper_mtx);
}

void
panfrost_kbase_defer_put(struct panfrost_device *dev, struct pan_kmod_bo *bo,
                         const struct panfrost_kbase_bo_sync *sync)
{
   struct panfrost_kbase_dev *kb = dev->kbase;

   if (!kb->reaper_started && kbase_sync_done(dev, sync)) {
      pan_kmod_bo_put(bo);
      panfrost_kbase_reap(dev, false);
      return;
   }

   simple_mtx_lock(&kb->deferred_lock);
   if (kb->deferred_count == kb->deferred_cap) {
      unsigned cap = MAX2(64, kb->deferred_cap * 2);
      struct panfrost_kbase_deferred_bo *arr =
         realloc(kb->deferred, cap * sizeof(*arr));

      if (!arr) {
         simple_mtx_unlock(&kb->deferred_lock);
         kbase_sync_wait(dev, sync);
         pan_kmod_bo_put(bo);
         return;
      }
      kb->deferred = arr;
      kb->deferred_cap = cap;
   }
   kb->deferred[kb->deferred_count++] = (struct panfrost_kbase_deferred_bo){
      .bo = bo,
      .sync = *sync,
   };
   simple_mtx_unlock(&kb->deferred_lock);

   if (kb->reaper_started) {
      pthread_mutex_lock(&kb->reaper_mtx);
      kb->reaper_wake = true;
      pthread_cond_signal(&kb->reaper_cond);
      pthread_mutex_unlock(&kb->reaper_mtx);
   }
}'''
    for nm, o in [('init_tail', old_init_tail), ('fini', old_fini), ('defer', old_defer)]:
        assert o in s, f"pan_kbase.c chunk {nm} moved"
    s = s.replace(old_init_tail, new_init_tail, 1)
    s = s.replace(old_fini, new_fini, 1)
    s = s.replace(old_defer, new_defer, 1)
    return s

def csf_reap_async(s):
    if 'panfrost_kbase_reap_async(dev);' in s:
        return s
    old = '   panfrost_kbase_reap(dev, false);\n'
    new = '   panfrost_kbase_reap_async(dev);\n'
    assert old in s, "pan_csf.c panfrost_kbase_reap moved"
    return s.replace(old, new, 1)

def job_no_empty_flush(s):
    if 'PAN_KB_REASON(ctx, ctx->batch, FLUSH);' in s:
        return s
    old = '''   struct panfrost_batch *batch = panfrost_get_batch_for_fbo(ctx);
   if (!batch)
      return;

   PAN_KB_REASON(ctx, batch, FLUSH);
   panfrost_batch_submit(ctx, batch);'''
    new = '''   if (ctx->batch) {
      PAN_KB_REASON(ctx, ctx->batch, FLUSH);
      panfrost_batch_submit(ctx, ctx->batch);
   }'''
    assert old in s, "pan_job.c panfrost_flush_all_batches moved"
    return s.replace(old, new, 1)

def res_invalidate(s):
    if 'if (!panfrost_any_batch_writes_rsrc(ctx, rsrc))' in s:
        return s
    old = '''static void
panfrost_invalidate_resource(struct pipe_context *pctx,
                             struct pipe_resource *prsrc)
{
   struct panfrost_context *ctx = pan_context(pctx);
   struct panfrost_batch *batch = panfrost_get_batch_for_fbo(ctx);
   struct panfrost_resource *rsrc = pan_resource(prsrc);

   if (!batch) {
      mesa_loge("panfrost_invalidate_resource failed");
      return;
   }

   rsrc->constant_stencil = true;

   /* Handle the glInvalidateFramebuffer case */
   if (batch->key.zsbuf.texture == prsrc)
      batch->resolve &= ~PIPE_CLEAR_DEPTHSTENCIL;

   for (unsigned i = 0; i < batch->key.nr_cbufs; ++i) {
      struct pipe_surface *surf = &batch->key.cbufs[i];

      if (surf->texture == prsrc)
         batch->resolve &= ~(PIPE_CLEAR_COLOR0 << i);
   }
}'''
    new = '''static void
panfrost_invalidate_resource(struct pipe_context *pctx,
                             struct pipe_resource *prsrc)
{
   struct panfrost_context *ctx = pan_context(pctx);
   struct panfrost_batch *batch = ctx->batch;
   struct panfrost_resource *rsrc = pan_resource(prsrc);

   rsrc->constant_stencil = true;

   if (batch) {
      if (batch->key.zsbuf.texture == prsrc)
         batch->resolve &= ~PIPE_CLEAR_DEPTHSTENCIL;

      for (unsigned i = 0; i < batch->key.nr_cbufs; ++i) {
         struct pipe_surface *surf = &batch->key.cbufs[i];

         if (surf->texture == prsrc)
            batch->resolve &= ~(PIPE_CLEAR_COLOR0 << i);
      }
   }

   if (!panfrost_any_batch_writes_rsrc(ctx, rsrc))
      BITSET_ZERO(rsrc->valid.data);
}'''
    assert old in s, "pan_resource.c panfrost_invalidate_resource moved"
    return s.replace(old, new, 1)

PT_IMPORT = r"""
#ifdef __APPLE__
struct panthor_hakios_import {
   uint64_t address, size;
   uint32_t flags, handle;
   uint64_t out_size;
};
#define DRM_IOCTL_PANTHOR_HAKIOS_IMPORT                                        \
   DRM_IOWR(0xE2, struct panthor_hakios_import)

struct pan_kmod_bo *
panthor_kmod_bo_import_host(struct pan_kmod_dev *dev, void *host_ptr,
                            uint64_t size)
{
   struct panthor_kmod_bo *bo = pan_kmod_dev_alloc(dev, sizeof(*bo));
   if (!bo)
      return NULL;

   struct panthor_hakios_import req = {
      .address = (uintptr_t)host_ptr,
      .size = size,
   };

   if (pan_kmod_ioctl(dev->fd, DRM_IOCTL_PANTHOR_HAKIOS_IMPORT, &req)) {
      mesa_loge("panthor: host memory import failed (err=%d)", errno);
      pan_kmod_dev_free(dev, bo);
      return NULL;
   }

   if (drmSyncobjCreate(dev->fd, DRM_SYNCOBJ_CREATE_SIGNALED,
                        &bo->sync.handle)) {
      mesa_loge("drmSyncobjCreate() failed (err=%d)", errno);
      drmCloseBufferHandle(dev->fd, req.handle);
      pan_kmod_dev_free(dev, bo);
      return NULL;
   }

   bo->sync.read_point = bo->sync.write_point = 0;
   pan_kmod_bo_init(&bo->base, dev, NULL, req.out_size,
                    PAN_KMOD_BO_FLAG_NO_MMAP, req.handle);
   return &bo->base;
}
#endif
"""

PT_IMPORT_H = """
#ifdef __APPLE__
struct pan_kmod_bo *panthor_kmod_bo_import_host(struct pan_kmod_dev *dev,
                                               void *host_ptr,
                                               uint64_t size);
#endif
"""

def panthor_import(s):
    if 'panthor_kmod_bo_import_host' in s:
        return s
    return s + PT_IMPORT

def panthor_import_h(s):
    if 'panthor_kmod_bo_import_host' in s:
        return s
    old = 'uint32_t panthor_kmod_get_flush_id(const struct pan_kmod_dev *dev);\n'
    assert old in s, "panthor_kmod.h moved"
    return s.replace(old, old + PT_IMPORT_H, 1)

FENCE_OLD = r"""   ret = drmSyncobjExportSyncFile(panfrost_device_fd(dev), ctx->syncobj, &fd);
   if (ret || fd == -1) {
      mesa_loge("export failed\n");"""

FENCE_NEW = r"""#ifdef __APPLE__
   {
      struct pipe_fence_handle *f = calloc(1, sizeof(*f));
      if (!f)
         return NULL;

      f->kbase_fd = -1;
      if (drmSyncobjCreate(panfrost_device_fd(dev), 0, &f->syncobj)) {
         free(f);
         return NULL;
      }
      if (drmSyncobjTransfer(panfrost_device_fd(dev), f->syncobj, 0,
                             ctx->syncobj, 0, 0)) {
         mesa_loge("fence syncobj copy failed\n");
         drmSyncobjDestroy(panfrost_device_fd(dev), f->syncobj);
         free(f);
         return NULL;
      }
      pipe_reference_init(&f->reference, 1);
      return f;
   }
#endif

"""

def fence_copy(s):
    if 'fence syncobj copy failed' in s:
        return s
    assert FENCE_OLD in s, "panfrost_fence_create moved"
    return s.replace(FENCE_OLD, FENCE_NEW + FENCE_OLD, 1)

SYNC_OLD = """   ret = drmSyncobjExportSyncFile(panfrost_device_fd(dev), f->syncobj, &fd);
   assert(!ret);

   sync_accumulate("panfrost", &ctx->in_sync_fd, fd);"""

SYNC_NEW = """#ifdef __APPLE__
   drmSyncobjWait(panfrost_device_fd(dev), &f->syncobj, 1, INT64_MAX,
                  DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL, NULL);
   return;
#endif

"""

def fence_server_sync(s):
    if SYNC_NEW in s:
        return s
    assert SYNC_OLD in s, "panfrost_fence_server_sync moved"
    return s.replace(SYNC_OLD, SYNC_NEW + SYNC_OLD, 1)


MUNMAP_OLD = """   if (bo->dev->ops->bo_munmap)
      return bo->dev->ops->bo_munmap(bo, host_addr, size);

   return os_munmap(host_addr, size);
"""
MUNMAP_NEW = """   if (bo->dev->ops->bo_munmap)
      return bo->dev->ops->bo_munmap(bo, host_addr, size);

   if (bo->flags & PAN_KMOD_BO_FLAG_NO_MMAP)
      return 0;

   return os_munmap(host_addr, size);
"""


def host_no_munmap(s):
    if MUNMAP_NEW in s:
        return s
    assert MUNMAP_OLD in s, "pan_kmod_bo_munmap moved"
    return s.replace(MUNMAP_OLD, MUNMAP_NEW, 1)


def wb_mmap_h(s):
    if 'PAN_BO_WB_MMAP' in s:
        return s
    old = '#define PAN_BO_SHAREABLE (1 << 5)\n'
    assert old in s, 'pan_bo.h moved'
    return s.replace(old, old + '\n#define PAN_BO_WB_MMAP (1 << 6)\n', 1)


def wb_mmap_bo(s):
    if 'PAN_BO_WB_MMAP' in s:
        return s
    old = ('   if (flags & PAN_BO_INVISIBLE)\n'
           '      kmod_bo_flags |= PAN_KMOD_BO_FLAG_NO_MMAP;\n')
    assert old in s, 'to_kmod_bo_flags moved'
    return s.replace(old, old + '   if (flags & PAN_BO_WB_MMAP)\n'
                     '      kmod_bo_flags |= PAN_KMOD_BO_FLAG_WB_MMAP;\n', 1)


def wb_mmap_res(s):
    if 'PAN_BO_WB_MMAP' in s:
        return s
    old = ('      if (template->bind & PIPE_BIND_SHARED)\n'
           '         flags |= PAN_BO_SHAREABLE;\n')
    assert old in s, 'panfrost_resource_create_with_modifier moved'
    return s.replace(old, old + '\n      if (template->flags & PIPE_RESOURCE_FLAG_DRV_PRIV)\n'
                     '         flags |= PAN_BO_WB_MMAP;\n', 1)

KICK_OLD = ('   if (*active) {\n'
            '      *(volatile uint32_t *)ctx->csf.kbase.user_io = 1;\n'
            '      kbase_gpu_wmb();\n'
            '      if (*active)\n'
            '         return 0;\n'
            '   }\n')
KICK_NEW = ('#ifndef __APPLE__\n' + KICK_OLD + '#else\n   (void)active;\n#endif\n')


BO_CACHE_BYTES = """
size_t
panfrost_screen_bo_cache_bytes(struct pipe_screen *pscreen)
{
   struct panfrost_device *dev = pan_device(pscreen);
   pthread_mutex_lock(&dev->bo_cache.lock);
   size_t n = dev->bo_cache.total_size;
   pthread_mutex_unlock(&dev->bo_cache.lock);
   return n;
}
"""

def bo_cache_bytes(s):
    if 'panfrost_screen_bo_cache_bytes' in s:
        return s
    return s.rstrip('\n') + '\n' + BO_CACHE_BYTES

def always_kick(s):
    if KICK_NEW in s:
        return s
    assert KICK_OLD in s, 'kbase_publish moved'
    return s.replace(KICK_OLD, KICK_NEW, 1)


def push_blend_no_assert(s):
    # (the native Metal driver has its system values in UBO 15 and lowers blend constants itself: UBO 1 is not pushable)
    return s.replace('   assert(ctx->inputs->fau.pushable_ubos & BITFIELD_BIT(sysval_ubo));\n', '', 1)


# 16. pan_emit_rts (pan_desc.c): each colour target's place in the tile buffer counts the samples of the VIEW, as
#     pan_cbuf_bytes_per_pixel does, not the image's. With the resolve at the tiles' write (view of 4 samples over an image of 1)
#     the second target lay over three quarters of the first: wrong colours, or tile fault 0x69 and a hung GPU.
def rt_offset_view_samples(s):
    return s.replace('            pan_image_view_get_nr_samples(fb->rts[i].view);\n', '            fb->rts[i].view->nr_samples;\n', 1)


patch('src/panfrost/compiler/bifrost/bi_opt_push_ubo.c', push_blend_no_assert)
patch('src/panfrost/lib/pan_desc.c', rt_offset_view_samples)
patch('src/panfrost/lib/kmod/kbase_kmod.c', kmod)
patch('src/panfrost/lib/kmod/kbase_kmod.c', kcpu)
patch('src/panfrost/lib/kmod/kbase_kmod.c', kmod_no_zero)
patch('src/panfrost/compiler/bifrost/bifrost_compile.c', loops)
patch('src/gallium/drivers/panfrost/pan_disk_cache.c', cache)
patch('src/gallium/drivers/panfrost/pan_cmdstream.c', tls)
patch('src/gallium/drivers/panfrost/pan_resource.c', res_c)
patch('src/gallium/drivers/panfrost/pan_resource.h', res_h)
patch('src/gallium/drivers/panfrost/pan_device.h', bo_cache_dev_h)
patch('src/gallium/drivers/panfrost/pan_bo.c', bo_cache_c)
patch('src/gallium/drivers/panfrost/pan_context.h', compile_pools_h)
patch('src/gallium/drivers/panfrost/pan_context.c', compile_pools_c)
patch('src/gallium/drivers/panfrost/pan_shader.c', defer_fs_preprocess)
patch('src/gallium/drivers/panfrost/pan_shader.c', shader_concurrent_and_link)
patch('src/panfrost/lib/kmod/panthor_kmod.c', panthor_import)
patch('src/panfrost/lib/kmod/panthor_kmod.h', panthor_import_h)
patch('src/panfrost/lib/kmod/pan_kmod.h', host_no_munmap)
patch('src/gallium/drivers/panfrost/pan_fence.c', fence_copy)
patch('src/gallium/drivers/panfrost/pan_context.c', fence_server_sync)
patch('src/gallium/drivers/panfrost/pan_bo.h', wb_mmap_h)
patch('src/gallium/drivers/panfrost/pan_bo.c', wb_mmap_bo)
patch('src/gallium/drivers/panfrost/pan_resource.c', wb_mmap_res)
patch('src/gallium/drivers/panfrost/pan_csf.c', always_kick)
patch('src/gallium/drivers/panfrost/pan_screen.c', bo_cache_bytes)
print("mesa-hakios.py: applied")

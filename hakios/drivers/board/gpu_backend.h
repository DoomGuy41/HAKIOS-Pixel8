/*
 * gpu_backend.h: another GPU behind the kernel's GPU service (iokit/Kernel/BoardGPU.cpp, "HakiosGPU").
 *
 * The service calls the hakios_gpu_* functions of bsd/dev/board/adreno.c. A board whose GPU is not an Adreno
 * registers its own here (hakios_gpu_backend_set); adreno.c's functions then pass every call on to it, and the
 * service -- buffers, address allocation, submission, fences, surfaces -- works unchanged over it. The meanings are
 * adreno.c's: addresses are the GPU's, `map` enters one 4 KB page and `mapped` makes a batch of them visible,
 * `submit` runs command buffers in order (an address and a count of 32-bit words each) and returns the submission's
 * number, `done` says whether that number has finished.
 *
 * The Pixel 8's Mali-G715 is the first such backend (bsd/dev/board/zuma_gpu.c, boot-arg zgpu_service=1).
 */
#ifndef HAKIOS_GPU_BACKEND_H
#define HAKIOS_GPU_BACKEND_H

#include <stdbool.h>
#include <stdint.h>

struct hakios_gpu_backend {
	const char *name;
	bool (*ready)(void);
	bool (*parameter)(uint32_t which, uint64_t *value);
	uint64_t (*address)(uint64_t size);
	void (*address_free)(uint64_t address, uint64_t size);
	void (*space)(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most, uint64_t *lost,
	    uint32_t *refused);
	bool (*map)(uint64_t address, uint64_t phys, bool read_only);
	void (*mapped)(void);
	bool (*unmap)(uint64_t address, uint64_t size);
	void (*to_memory)(void *start, uint64_t size);
	uint32_t (*submit)(const uint64_t *addresses, const uint32_t *words, uint32_t count);
	bool (*done)(uint32_t fence);
	uint32_t (*last)(void);
	void (*worked)(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7]);
	void (*ib)(uint64_t ib[2]);
	void (*report)(const char *why);
	bool (*recover)(void);
	void (*stop)(void);
};

extern const struct hakios_gpu_backend *hakios_gpu_backend;
void hakios_gpu_backend_set(const struct hakios_gpu_backend *backend);

/* Mali parameters (GET_PARAM numbers of ours, above msm's): what a Mali driver in user space needs to know */
#define HAKIOS_GPU_PARAM_MALI_GPU_ID            0x100   /* GPU_ID register */
#define HAKIOS_GPU_PARAM_MALI_SHADER_PRESENT    0x101
#define HAKIOS_GPU_PARAM_MALI_TILER_PRESENT     0x102
#define HAKIOS_GPU_PARAM_MALI_L2_PRESENT        0x103
#define HAKIOS_GPU_PARAM_MALI_CSF_VERSION       0x104   /* the firmware's global interface version */
#define HAKIOS_GPU_PARAM_MALI_TILER_FEATURES    0x105
#define HAKIOS_GPU_PARAM_MALI_MEM_FEATURES      0x106
#define HAKIOS_GPU_PARAM_MALI_MMU_FEATURES      0x107
#define HAKIOS_GPU_PARAM_MALI_THREAD_FEATURES   0x108
#define HAKIOS_GPU_PARAM_MALI_TEXTURE_FEATURES0 0x109   /* ..0x10c: TEXTURE_FEATURES_0..3 */
#define HAKIOS_GPU_PARAM_MALI_TILER_HEAP_VA     0x110   /* the kernel's tiler heap: chunk list start (0: none) */

#endif /* HAKIOS_GPU_BACKEND_H */

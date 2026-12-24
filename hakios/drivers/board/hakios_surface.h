/* A surface's memory for the drivers written in C (iokit/Kernel/MiniIOSurface.cpp) */
#ifndef HAKIOS_SURFACE_H
#define HAKIOS_SURFACE_H

#include <stdbool.h>
#include <stdint.h>

struct hakios_surface {
	void *held;
	uintptr_t address;              /* its pixels in the kernel */
	uint32_t size;
	uint32_t planes;                /* 0: one picture without planes, described by the first of these */
	uint32_t offset[4], stride[4], height[4];
	bool read_only;
};

__BEGIN_DECLS
/* Surface ID held, with where its memory is, until MiniIOSurfaceMemoryDrop() */
bool MiniIOSurfaceMemoryCopy(uint32_t id, struct hakios_surface *out);
/* Whether ID still names the surface held in S (IDs are used again) */
bool MiniIOSurfaceMemorySame(const struct hakios_surface *s, uint32_t id);
void MiniIOSurfaceMemoryDrop(struct hakios_surface *s);
/* something other than a processor has written it: a new seed */
void MiniIOSurfaceWritten(const struct hakios_surface *s);
void MiniIOSurfaceGPUBusy(uint32_t id, int32_t delta);
__END_DECLS

#endif /* HAKIOS_SURFACE_H */

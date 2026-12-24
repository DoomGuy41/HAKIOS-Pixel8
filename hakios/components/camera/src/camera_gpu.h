/* The moving picture by the GPU: camera_gpu.m */
#ifndef CAMERA_GPU_H
#define CAMERA_GPU_H

#include <IOSurface/IOSurfaceRef.h>
#include "camera_isp.h"

/*
 * The frame at BUFFER (its header first; BUFFER on a page's start, BYTES long, its memory whole pages) drawn into
 * SURFACE's two planes, and waited for. False, and camera_gpu_problem() says why: not drawn, the processor's to do.
 * From one thread at a time.
 */
bool camera_gpu_nv12(const struct isp *isp, const struct hakios_camera_frame *f, const void *buffer, size_t bytes, IOSurfaceRef surface,
    uint32_t width, uint32_t height, bool video_range);
const char *camera_gpu_problem(void);
/* BUFFER is about to be freed */
void camera_gpu_forget(const void *buffer);

#endif

/*
 * hakios_kbase.h: what /dev/mali0 (board/zuma_kbase.c) adds to Linux kbase's uAPI (mali_kbase_ioctl.h), for the user
 * side's shim (components/mali/kbshim.c). Darwin's ioctl() cannot return a positive value and Darwin cannot mmap a
 * character device, so three of kbase's calls go through ioctls of their own:
 * - GET_GPUPROPS returns the size of the properties in a field;
 * - mmap(fd, handle) is MMAP: the kernel maps the region into the caller and gives the address (for a SAME_VA region it
 *   is also the GPU address, as on Linux);
 * - munmap of such an address is MUNMAP (ENOENT: not the device's, the shim calls munmap() itself).
 * The handles are kbase's in 4 KB units (cookies, GPU addresses), whatever the CPU's page size: the shim turns mmap's
 * offset (handle >> 12 times the page size, Mesa's KBASE_MMAP_HANDLE) back into it.
 */
#pragma once
#include <stdint.h>
#include <sys/ioccom.h>

struct kb_hakios_props {
	uint64_t buffer;                /* user memory for the properties, or 0 to ask the size */
	uint32_t size;                  /* its size */
	uint32_t flags;
	uint32_t out_size;              /* the size of all of them */
	uint32_t padding;
};

struct kb_hakios_mmap {
	uint64_t handle;                /* kbase handle (4 KB units) */
	uint64_t length;                /* bytes */
	uint32_t prot;                  /* PROT_* */
	uint32_t padding;
	uint64_t out_address;
};

struct kb_hakios_munmap {
	uint64_t address;
	uint64_t length;
};

/*
 * An IOSurface the GPU is drawing into, by its ID: delta +1 when a command buffer that writes it is committed, -1 when
 * the GPU has finished it. The display waits for none to be outstanding before it shows the surface
 * (MiniIOSurfaceWaitGPU), as it waits for the Adreno's submissions (MiniIOSurfaceDrawn).
 */
struct kb_hakios_surface_busy {
	uint32_t surface;
	int32_t delta;
};

/* (KBASE_IOCTL_TYPE 0x80; numbers kbase has not used) */
#define KB_HAKIOS_GET_GPUPROPS  _IOWR(0x80, 0xE0, struct kb_hakios_props)
#define KB_HAKIOS_MMAP          _IOWR(0x80, 0xE1, struct kb_hakios_mmap)
#define KB_HAKIOS_MUNMAP        _IOW(0x80, 0xE2, struct kb_hakios_munmap)
#define KB_HAKIOS_SURFACE_BUSY  _IOW(0x80, 0xE3, struct kb_hakios_surface_busy)

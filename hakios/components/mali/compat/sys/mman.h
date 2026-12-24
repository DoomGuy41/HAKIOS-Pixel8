/* sys/mman.h for the iOS build of Mesa: Darwin's, with mmap and munmap going through the /dev/mali0 shim
 * (components/mali/kbshim.c), which maps the device's regions with its ioctls and leaves everything else to Darwin. */
#pragma once
#include_next <sys/mman.h>
#include <stddef.h>
#include <sys/types.h>
void *hakios_kb_mmap(void *addr, size_t len, int prot, int flags, int fd, off_t off);
int hakios_kb_munmap(void *addr, size_t len);
#define mmap hakios_kb_mmap
#define munmap hakios_kb_munmap

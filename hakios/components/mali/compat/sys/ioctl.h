/* sys/ioctl.h for the iOS build of Mesa: Darwin's, with ioctl going through the /dev/mali0 shim (kbshim.c): kbase's
 * GET_GPUPROPS returns a size, which Darwin's ioctl cannot. */
#pragma once
#include_next <sys/ioctl.h>
int hakios_kb_ioctl(int fd, unsigned long req, ...);
#define ioctl(...) hakios_kb_ioctl(__VA_ARGS__)

/* sys/eventfd.h for the iOS build of Mesa (from WinOnP8 win/umd/compat): eventfd() fails there (p8posix.c). */
#pragma once
#include <stdint.h>
#define EFD_CLOEXEC 0
#define EFD_NONBLOCK 0
#define EFD_SEMAPHORE 1
typedef uint64_t eventfd_t;
#ifdef __cplusplus
extern "C" {
#endif
int eventfd(unsigned int initval, int flags);
int eventfd_read(int fd, eventfd_t *v);
int eventfd_write(int fd, eventfd_t v);
#ifdef __cplusplus
}
#endif

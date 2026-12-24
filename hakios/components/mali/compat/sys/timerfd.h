/* sys/timerfd.h for the iOS build of Mesa (from WinOnP8 win/umd/compat): timerfd_* fail there (p8posix.c). */
#pragma once
#include <time.h>
#define TFD_CLOEXEC 0
#define TFD_NONBLOCK 0
#define TFD_TIMER_ABSTIME 1
struct itimerspec { struct timespec it_interval, it_value; };
#ifdef __cplusplus
extern "C" {
#endif
int timerfd_create(int clockid, int flags);
int timerfd_settime(int fd, int flags, const struct itimerspec *n, struct itimerspec *o);
#ifdef __cplusplus
}
#endif

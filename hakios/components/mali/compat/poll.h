/* poll.h for the iOS build of Mesa: Darwin's, plus ppoll (Linux), which the kbase kmod and Gallium panfrost call with a
 * NULL signal mask. */
#pragma once
#include_next <poll.h>
#include <signal.h>
#include <time.h>
static inline int ppoll(struct pollfd *fds, nfds_t n, const struct timespec *timeout, const sigset_t *mask)
{
	int ms = -1;

	(void)mask;
	if (timeout != NULL) {
		long long t = (long long)timeout->tv_sec * 1000 + (timeout->tv_nsec + 999999) / 1000000;
		ms = t > 0x7fffffff ? 0x7fffffff : (int)t;
	}
	return poll(fds, n, ms);
}

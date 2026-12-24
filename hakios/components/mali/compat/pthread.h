/* pthread.h for the iOS build of Mesa: Darwin's, plus sched_setscheduler (Linux), which panfrost_kmod.c tries for its
 * counters thread (best effort there: a failure is only logged). */
#pragma once
#include_next <pthread.h>
#include <errno.h>
#include <sched.h>
#ifndef SCHED_FIFO
#define SCHED_FIFO 4
#endif
static inline int sched_setscheduler(int pid, int policy, const struct sched_param *param)
{
	(void)pid; (void)policy; (void)param;
	errno = EPERM;
	return -1;
}

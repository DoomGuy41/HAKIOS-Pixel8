#ifndef SHIBA_CAL_LINUX_IO_H_
#define SHIBA_CAL_LINUX_IO_H_
#include <linux/types.h>
static inline u32 readl (const volatile void *a) { return *(const volatile u32 *)a; }
static inline void writel (u32 v, volatile void *a) { __asm__ volatile ("dsb st" ::: "memory"); *(volatile u32 *)a = v; }
#endif

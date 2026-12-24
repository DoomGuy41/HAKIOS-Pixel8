/* linux/dma-heap.h for the iOS build of Mesa (from WinOnP8 win/umd/compat): constants only, dma-heaps do not exist there. */
#pragma once
#include <linux/types.h>
#include <sys/ioccom.h>
#define DMA_HEAP_VALID_FD_FLAGS 0
#define DMA_HEAP_VALID_HEAP_FLAGS 0ULL
struct dma_heap_allocation_data { __u64 len; __u32 fd; __u32 fd_flags; __u64 heap_flags; };
#define DMA_HEAP_IOC_MAGIC 'H'
#define DMA_HEAP_IOCTL_ALLOC _IOWR(DMA_HEAP_IOC_MAGIC, 0x0, struct dma_heap_allocation_data)

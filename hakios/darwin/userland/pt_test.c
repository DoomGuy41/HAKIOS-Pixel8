/*
 * pt_test: /dev/mali0's panthor uAPI (drivers/board/zuma_panthor.c, boot-arg zgpu_panthor=1) as Mesa's panthor
 * backend uses it: VERSION, DEV_QUERY, VM_CREATE, BO_CREATE + mmap (PT_HAKIOS_MMAP), VM_BIND, GROUP_CREATE,
 * TILER_HEAP_CREATE, GROUP_SUBMIT of a stream that stores two words, sync objects (binary and timeline), an async
 * VM_BIND waiting on a submit, and N submissions in a row (timing).
 *
 *   pt_test        the checks
 *   pt_test N      also N submissions, waited one by one, then N in a row
 *   pt_test --once FLAG [N]   (rc.jobs) only if FLAG is not there, made first: a panic cannot come back every boot;
 *                  waits up to 90 s for /dev/mali0
 */
#include <errno.h>
#include <fcntl.h>
#include <mach/mach_time.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include "../../drivers/board/pt_drm.h"

static int fd, fails;

#define CHECK(what, cond) do { if (cond) { printf("  ok   %s\n", what); } else { printf("  FAIL %s (errno %d)\n", what, errno); fails++; } } while (0)

static int
io(unsigned long req, void *arg)
{
	int r;
	do {
		r = ioctl(fd, req, arg);
	} while (r < 0 && errno == EINTR);
	return r;
}

static uint32_t
syncobj(int signaled)
{
	struct drm_syncobj_create c = { .flags = signaled ? DRM_SYNCOBJ_CREATE_SIGNALED : 0 };
	return io(DRM_IOCTL_SYNCOBJ_CREATE, &c) == 0 ? c.handle : 0;
}

static int
wait_point(uint32_t h, uint64_t point, int64_t ns)
{
	struct drm_syncobj_timeline_wait w = {
		.handles = (uintptr_t)&h, .points = (uintptr_t)&point, .count_handles = 1, .timeout_nsec = ns,
		.flags = DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL,
	};
	return io(DRM_IOCTL_SYNCOBJ_TIMELINE_WAIT, &w);
}

static uint64_t
now_us(void)
{
	static mach_timebase_info_data_t tb;
	if (tb.denom == 0) {
		mach_timebase_info(&tb);
	}
	return mach_absolute_time() * tb.numer / tb.denom / 1000;
}

struct bo { uint32_t handle; uint64_t size, va; void *cpu; };

static int
bo_new(struct bo *b, uint64_t size, uint64_t va)
{
	struct drm_panthor_bo_create c = { .size = size };
	struct drm_panthor_bo_mmap_offset o;
	struct pt_hakios_mmap m;
	struct drm_panthor_vm_bind_op op;
	struct drm_panthor_vm_bind vb;

	if (io(DRM_IOCTL_PANTHOR_BO_CREATE, &c)) {
		return -1;
	}
	o = (struct drm_panthor_bo_mmap_offset){ .handle = c.handle };
	if (io(DRM_IOCTL_PANTHOR_BO_MMAP_OFFSET, &o)) {
		return -1;
	}
	m = (struct pt_hakios_mmap){ .offset = o.offset, .length = c.size, .prot = 3 };
	if (io(PT_HAKIOS_MMAP, &m)) {
		return -1;
	}
	op = (struct drm_panthor_vm_bind_op){
		.flags = DRM_PANTHOR_VM_BIND_OP_TYPE_MAP | DRM_PANTHOR_VM_BIND_OP_MAP_NOEXEC, .bo_handle = c.handle,
		.va = va, .size = c.size,
	};
	vb = (struct drm_panthor_vm_bind){ .vm_id = 1, .ops = { .stride = sizeof(op), .count = 1, .array = (uintptr_t)&op } };
	if (io(DRM_IOCTL_PANTHOR_VM_BIND, &vb)) {
		return -1;
	}
	*b = (struct bo){ .handle = c.handle, .size = c.size, .va = va, .cpu = (void *)(uintptr_t)m.out_address };
	return 0;
}

/* a stream at s that writes v0 to target and v1 to target + 8 (STORE_MULTIPLE, then an L2/LSC clean), as Mesa does:
 * SYNC_SET64 is not a valid instruction on this G715 (CS fatal 0x49, data 0x34 = its opcode) */
static uint32_t
stream_store(uint64_t *s, uint64_t target, uint64_t v0, uint64_t v1)
{
	uint32_t n = 0;
	s[n++] = (1ull << 56) | (0ull << 48) | target;                  /* MOVE48 r0:r1, target */
	s[n++] = (1ull << 56) | (2ull << 48) | (v0 & 0xFFFFFFFFFFFFull); /* MOVE48 r2:r3, v0 */
	s[n++] = (1ull << 56) | (4ull << 48) | (v1 & 0xFFFFFFFFFFFFull); /* MOVE48 r4:r5, v1 */
	s[n++] = (2ull << 56) | (6ull << 48);                            /* MOVE32 r6, 0 (flush ID) */
	s[n++] = (21ull << 56) | (2ull << 48) | (0ull << 40) | (3ull << 16) | 0;  /* STORE_MULTIPLE r2-r3 -> [r0 + 0] */
	s[n++] = (21ull << 56) | (4ull << 48) | (0ull << 40) | (3ull << 16) | 8;  /* STORE_MULTIPLE r4-r5 -> [r0 + 8] */
	s[n++] = (3ull << 56) | (0xFFull << 16);                          /* WAIT all */
	s[n++] = (36ull << 56) | (6ull << 40) | 0x11;                     /* FLUSH_CACHE2 L2 + LSC clean, signal 0 */
	s[n++] = (3ull << 56) | (1ull << 16);                             /* WAIT sb 0 */
	return n * 8;
}

int
main(int argc, char **argv)
{
	int tries = 1;
	if (argc > 2 && strcmp(argv[1], "--once") == 0) {
		int f = open(argv[2], O_WRONLY | O_CREAT | O_EXCL, 0644);
		if (f < 0) {
			printf("pt_test: %s is there: ran already\n", argv[2]);
			return 0;
		}
		fsync(f);
		close(f);
		argc -= 2;
		argv += 2;
		tries = 90;
	}
	int n = argc > 1 ? atoi(argv[1]) : 0;
	char name[32] = "";
	struct drm_version v = { .name = (uintptr_t)name, .name_len = sizeof(name) - 1 };
	struct drm_panthor_gpu_info gi;
	struct drm_panthor_csif_info ci;
	struct bo cs, data;

	while ((fd = open("/dev/mali0", O_RDWR)) < 0 && --tries > 0) {
		sleep(1);
	}
	if (tries > 1) {
		sleep(20);                              /* (once the system's own GPU work has started) */
	}
	if (fd < 0) {
		printf("pt_test: /dev/mali0: %s\n", strerror(errno));
		return 1;
	}
	if (io(DRM_IOCTL_VERSION, &v)) {
		printf("pt_test: DRM_IOCTL_VERSION refused (errno %d): the kernel is not running zgpu_panthor=1\n", errno);
		return 1;
	}
	printf("pt_test: %s %d.%d\n", name, v.version_major, v.version_minor);
	struct drm_panthor_dev_query q = { .type = DRM_PANTHOR_DEV_QUERY_GPU_INFO, .size = sizeof(gi), .pointer = (uintptr_t)&gi };
	CHECK("GPU_INFO", io(DRM_IOCTL_PANTHOR_DEV_QUERY, &q) == 0);
	printf("       gpu_id %#x shader_present %#llx mmu_features %#x coherency %u\n", gi.gpu_id,
	    (unsigned long long)gi.shader_present, gi.mmu_features, gi.selected_coherency);
	q = (struct drm_panthor_dev_query){ .type = DRM_PANTHOR_DEV_QUERY_CSIF_INFO, .size = sizeof(ci), .pointer = (uintptr_t)&ci };
	CHECK("CSIF_INFO", io(DRM_IOCTL_PANTHOR_DEV_QUERY, &q) == 0);
	printf("       %u CSG slots, %u CS each, %u registers, %u scoreboards\n", ci.csg_slot_count, ci.cs_slot_count,
	    ci.cs_reg_count, ci.scoreboard_slot_count);
	struct drm_panthor_vm_create vc = { .user_va_range = 1ull << 47 };
	CHECK("VM_CREATE", io(DRM_IOCTL_PANTHOR_VM_CREATE, &vc) == 0 && vc.id == 1);
	CHECK("BO + mmap + VM_BIND (stream)", bo_new(&cs, 64 << 10, 0x10000000) == 0);
	CHECK("BO + mmap + VM_BIND (data)", bo_new(&data, 16 << 10, 0x20000000) == 0);
	if (fails) {
		return 1;
	}
	struct drm_panthor_queue_create qc[2] = { { .priority = 1, .ringbuf_size = 64 << 10 }, { .priority = 1, .ringbuf_size = 4096 } };
	struct drm_panthor_group_create gc = {
		.queues = { .stride = sizeof(qc[0]), .count = 2, .array = (uintptr_t)qc },
		.max_compute_cores = (uint8_t)__builtin_popcountll(gi.shader_present),
		.max_fragment_cores = (uint8_t)__builtin_popcountll(gi.shader_present), .max_tiler_cores = 1, .priority = 1,
		.compute_core_mask = gi.shader_present, .fragment_core_mask = gi.shader_present, .tiler_core_mask = 1, .vm_id = 1,
	};
	CHECK("GROUP_CREATE (2 queues)", io(DRM_IOCTL_PANTHOR_GROUP_CREATE, &gc) == 0);
	struct drm_panthor_tiler_heap_create th = { .vm_id = 1, .initial_chunk_count = 5, .chunk_size = 2 << 20, .max_chunks = 64,
		.target_in_flight = 65535 };
	CHECK("TILER_HEAP_CREATE", io(DRM_IOCTL_PANTHOR_TILER_HEAP_CREATE, &th) == 0 && th.tiler_heap_ctx_gpu_va >= (1ull << 47));

	/* 1: one job, a binary syncobj signaled by it */
	uint32_t done = syncobj(0), vm = syncobj(1);
	volatile uint64_t *d = data.cpu;
	d[0] = d[1] = 0;
	uint32_t sz = stream_store(cs.cpu, data.va, 0x1234, 0x5678);
	struct drm_panthor_sync_op so[2] = { { .flags = DRM_PANTHOR_SYNC_OP_SIGNAL | DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_SYNCOBJ, .handle = done } };
	struct drm_panthor_queue_submit qs = { .queue_index = 0, .stream_addr = cs.va, .stream_size = sz,
		.syncs = { .stride = sizeof(so[0]), .count = 1, .array = (uintptr_t)so } };
	struct drm_panthor_group_submit gs = { .group_handle = gc.group_handle,
		.queue_submits = { .stride = sizeof(qs), .count = 1, .array = (uintptr_t)&qs } };
	uint64_t t0 = now_us();
	CHECK("GROUP_SUBMIT", io(DRM_IOCTL_PANTHOR_GROUP_SUBMIT, &gs) == 0);
	struct drm_syncobj_wait w = { .handles = (uintptr_t)&done, .count_handles = 1, .timeout_nsec = 2000000000,
		.flags = DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL };
	int wr = io(DRM_IOCTL_SYNCOBJ_WAIT, &w);
	uint64_t t1 = now_us();
	CHECK("SYNCOBJ_WAIT (job 1)", wr == 0);
	printf("       %llu us, words %#llx %#llx\n", (unsigned long long)(t1 - t0), (unsigned long long)d[0], (unsigned long long)d[1]);
	CHECK("the GPU stored both words", d[0] == 0x1234 && d[1] == 0x5678);
	struct drm_panthor_group_get_state gst = { .group_handle = gc.group_handle };
	CHECK("GROUP_GET_STATE: no fault", io(DRM_IOCTL_PANTHOR_GROUP_GET_STATE, &gst) == 0 && gst.state == 0);

	/* 2: queue 1 waits on queue 0 (timeline point 1 of vm), signals point 2; then a transfer to a binary one */
	d[0] = d[1] = 0;
	sz = stream_store((uint64_t *)cs.cpu + 64, data.va, 0xA1, 0xA2);
	uint32_t sz2 = stream_store((uint64_t *)cs.cpu + 128, data.va + 16, 0xB1, 0xB2);
	struct drm_panthor_sync_op s0[1] = { { .flags = DRM_PANTHOR_SYNC_OP_SIGNAL | DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ, .handle = vm, .timeline_value = 1 } };
	struct drm_panthor_sync_op s1[2] = {
		{ .flags = DRM_PANTHOR_SYNC_OP_WAIT | DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ, .handle = vm, .timeline_value = 1 },
		{ .flags = DRM_PANTHOR_SYNC_OP_SIGNAL | DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ, .handle = vm, .timeline_value = 2 },
	};
	struct drm_panthor_queue_submit q2[2] = {
		{ .queue_index = 0, .stream_addr = cs.va + 512, .stream_size = sz, .syncs = { .stride = sizeof(s0[0]), .count = 1, .array = (uintptr_t)s0 } },
		{ .queue_index = 1, .stream_addr = cs.va + 1024, .stream_size = sz2, .syncs = { .stride = sizeof(s1[0]), .count = 2, .array = (uintptr_t)s1 } },
	};
	gs.queue_submits = (struct drm_panthor_obj_array){ .stride = sizeof(q2[0]), .count = 2, .array = (uintptr_t)q2 };
	CHECK("GROUP_SUBMIT (2 queues, a dependency)", io(DRM_IOCTL_PANTHOR_GROUP_SUBMIT, &gs) == 0);
	uint32_t bin = syncobj(0);
	struct drm_syncobj_transfer tr = { .src_handle = vm, .src_point = 2, .dst_handle = bin };
	CHECK("SYNCOBJ_TRANSFER point 2 -> binary", io(DRM_IOCTL_SYNCOBJ_TRANSFER, &tr) == 0);
	w.handles = (uintptr_t)&bin;
	CHECK("SYNCOBJ_WAIT (binary from the timeline)", io(DRM_IOCTL_SYNCOBJ_WAIT, &w) == 0);
	CHECK("both queues stored", d[0] == 0xA1 && d[1] == 0xA2 && d[2] == 0xB1 && d[3] == 0xB2);
	uint64_t pt = 0;
	struct drm_syncobj_timeline_array qa = { .handles = (uintptr_t)&vm, .points = (uintptr_t)&pt, .count_handles = 1 };
	CHECK("SYNCOBJ_QUERY = 2", io(DRM_IOCTL_SYNCOBJ_QUERY, &qa) == 0 && pt == 2);
	CHECK("TIMELINE_WAIT point 3 not submitted: EINVAL", wait_point(vm, 3, 0) < 0 && errno == EINVAL);

	/* 3: an async unmap waiting on point 3, signaled by the CPU; then the data BO comes back */
	struct drm_panthor_sync_op bs[2] = {
		{ .flags = DRM_PANTHOR_SYNC_OP_WAIT | DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ, .handle = vm, .timeline_value = 2 },
		{ .flags = DRM_PANTHOR_SYNC_OP_SIGNAL | DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ, .handle = vm, .timeline_value = 3 },
	};
	struct drm_panthor_vm_bind_op uo = { .flags = DRM_PANTHOR_VM_BIND_OP_TYPE_UNMAP, .va = 0x30000000, .size = 16 << 10,
		.syncs = { .stride = sizeof(bs[0]), .count = 2, .array = (uintptr_t)bs } };
	struct drm_panthor_vm_bind vb = { .vm_id = 1, .flags = DRM_PANTHOR_VM_BIND_ASYNC,
		.ops = { .stride = sizeof(uo), .count = 1, .array = (uintptr_t)&uo } };
	CHECK("VM_BIND async (unmap after point 2)", io(DRM_IOCTL_PANTHOR_VM_BIND, &vb) == 0);
	CHECK("TIMELINE_WAIT point 3", wait_point(vm, 3, 1000000000) == 0);

	/* 4: timing */
	if (n > 0) {
		uint64_t sum = 0, worst = 0;
		so[0].handle = done;
		qs.stream_size = stream_store(cs.cpu, data.va, 1, 2);
		gs.queue_submits = (struct drm_panthor_obj_array){ .stride = sizeof(qs), .count = 1, .array = (uintptr_t)&qs };
		w.handles = (uintptr_t)&done;
		for (int i = 0; i < n; i++) {
			uint64_t a = now_us();
			if (io(DRM_IOCTL_PANTHOR_GROUP_SUBMIT, &gs) || io(DRM_IOCTL_SYNCOBJ_WAIT, &w)) {
				printf("  FAIL submission %d (errno %d)\n", i, errno);
				fails++;
				break;
			}
			uint64_t e = now_us() - a;
			sum += e;
			worst = e > worst ? e : worst;
		}
		printf("       %d submit+wait: %llu us average, %llu us worst\n", n, (unsigned long long)(sum / n), (unsigned long long)worst);
		uint64_t a = now_us();
		for (int i = 0; i < n; i++) {
			if (io(DRM_IOCTL_PANTHOR_GROUP_SUBMIT, &gs)) {
				printf("  FAIL submission %d in a row (errno %d)\n", i, errno);
				fails++;
				break;
			}
		}
		wr = io(DRM_IOCTL_SYNCOBJ_WAIT, &w);
		printf("       %d in a row then one wait: %llu us (%s)\n", n, (unsigned long long)(now_us() - a), wr == 0 ? "ok" : "FAIL");
		fails += wr != 0;
	}
	struct drm_panthor_tiler_heap_destroy thd = { .handle = th.handle };
	CHECK("TILER_HEAP_DESTROY", io(DRM_IOCTL_PANTHOR_TILER_HEAP_DESTROY, &thd) == 0);
	struct drm_panthor_group_destroy gd = { .group_handle = gc.group_handle };
	CHECK("GROUP_DESTROY", io(DRM_IOCTL_PANTHOR_GROUP_DESTROY, &gd) == 0);
	struct pt_hakios_munmap mu = { .address = (uintptr_t)cs.cpu };
	CHECK("munmap", io(PT_HAKIOS_MUNMAP, &mu) == 0);
	struct drm_gem_close gcl = { .handle = cs.handle };
	CHECK("GEM_CLOSE", io(DRM_IOCTL_GEM_CLOSE, &gcl) == 0);
	close(fd);
	printf("pt_test: %s\n", fails ? "FAIL" : "PASS");
	return fails != 0;
}

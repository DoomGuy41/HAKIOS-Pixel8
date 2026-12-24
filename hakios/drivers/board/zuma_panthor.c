/*
 * zuma_panthor.c: Linux panthor's DRM uAPI (1.5) on /dev/mali0, for Mesa's panthor backend (src/panfrost/lib/kmod/
 * panthor_kmod.c, Gallium's pan_csf.c), over zuma_kbase.c's core: the same groups, CSG slots, scheduler, address
 * spaces, tiler heaps, interrupts and service thread. Included at the end of zuma_kbase.c.
 *
 * Boot-arg zgpu_panthor=1 lets a context be panthor's: the first ioctl on an open decides, DRM_IOCTL_VERSION making it
 * panthor's (the userland shim's drmGetVersion), anything else kbase's. Both kinds live side by side.
 *
 * The difference from the kbase device is who owns the rings and the synchronisation (as Linux's panthor_sched.c):
 * - Buffer objects are handles (kbm memory), mapped into the GPU by VM_BIND where the program asks (Mesa allocates the
 *   addresses in [32 MB, 2^47)) and into the task by PT_HAKIOS_MMAP (Darwin cannot mmap a device; the shim's mmap).
 *   The kernel's own objects (rings, sync words, tiler heap contexts and chunks) sit at 0xC000_0000_0000 and up.
 * - Each queue has a ring in the low pool written by the kernel only: per job a CALL of the program's stream between
 *   a cache flush and a SYNC_ADD64 of the queue's sequence word (panthor's queue_run_job sequence).
 * - Fences are (queue, sequence number) pairs, done when the queue's word reaches the number; the service thread reads
 *   the words on each pass (interrupts, and every millisecond while a group is busy) and wakes the waiters. Sync
 *   objects hold a fence (binary) or a chain of (point, fence) (timeline). A job whose waits are not done yet (other
 *   queues, VM_BIND operations) stays in its queue's list until they are: the service thread puts it on the ring.
 * - VM_BIND with ASYNC: operations wait their sync objects in the service thread, then change the page tables.
 */

#define PT_VERSION_MINOR        5
#define PT_KZONE_VA             0xC00000000000ull       /* the kernel's objects in a panthor context */
#define PT_USER_VA_END          (1ull << 47)
#define PT_MAX_BO_SIZE          (2ull << 30)
#define PT_JOB_BYTES            128                     /* panthor's 11 instructions, padded to 2 cache lines */
#define PT_MAX_SYNCS            256
#define PT_MAX_OPS              1024

struct pt_queue;
struct pt_fence {
	uint32_t ref;
	uint8_t done, err;
	uint32_t nchild;
	struct pt_fence **child;        /* a fence made of others: done when they all are */
	struct pt_queue *q;             /* a job's: its queue (while not done) and number */
	uint64_t seqno;
	struct pt_fence *qnext;
};
struct pt_point {
	struct pt_point *next;
	uint64_t point;
	struct pt_fence *f;             /* NULL: signaled */
};
struct pt_syncobj {
	uint8_t bin_valid;              /* binary: a fence was given (NULL f: signaled) */
	struct pt_fence *f;
	struct pt_point *chain;         /* timeline: points not known signaled, ascending */
	uint64_t signaled, last;        /* timeline: every point <= signaled is; the highest point given */
};
struct pt_bo {
	uint32_t ref;                   /* the handle and each GPU mapping */
	struct kbm *m;
	uint64_t size;
	uint32_t flags;
	uint8_t import, unmapping;
	uint32_t cpu_maps;
	uint64_t cpu_va;
};
struct pt_map {
	struct pt_map *next;
	uint64_t va, size, off;
	struct pt_bo *bo;
};
struct pt_job {
	struct pt_job *next;
	uint32_t nwait;
	struct pt_fence **wait;
	struct pt_fence *f;
	uint64_t addr;
	uint32_t size, flush;
};
struct pt_queue {
	struct pt_group *pg;
	uint32_t csi;
	uint64_t ring_pa, ring_va;
	uint32_t ring_size;
	uint64_t insert;                /* bytes written so far */
	uint64_t seq_submit;
	struct pt_fence *pend, *pend_tail;      /* not done, in order (each holds a reference for this list) */
	struct pt_job *jobs, *jobs_tail;        /* not on the ring yet */
};
struct pt_group {
	struct kb_group *gr;
	uint32_t nq;
	uint64_t sync_pa, sync_va;      /* a pool page: queue i's 64-bit word at 64 * i */
	uint8_t dead;
	struct pt_queue q[KB_MAX_CS];
};
struct pt_bind {
	struct pt_bind *next;
	uint32_t flags;
	struct pt_bo *bo;
	uint64_t off, va, size;
	uint32_t nwait;
	struct pt_fence **wait;
	struct pt_fence *f;
};
struct pt_ctx {
	struct pt_bo **bo;
	uint32_t nbo;
	struct pt_syncobj **so;
	uint32_t nso;
	uint8_t vm;
	struct pt_map *maps;
	struct pt_bind *binds, *binds_tail;
	uint64_t n_submit, n_deferred, n_bind;
};
struct pt_reap_node {
	struct pt_reap_node *next;
	struct kbm *m;
};

static struct pt_reap_node *pt_reaps;
static uint32_t pt_wake;                /* (an event: fences done) */
static uint64_t pt_n_submit, pt_n_deferred, pt_n_wait, pt_n_bind;

/* ---- memory the kernel frees outside kb.lock ---- */
static void
pt_reap_add(struct kbm *m)
{
	struct pt_reap_node *n = kalloc_type(struct pt_reap_node, Z_WAITOK | Z_ZERO);
	n->m = m;
	n->next = pt_reaps;
	pt_reaps = n;
}

static void
pt_reap(void)
{
	struct pt_reap_node *n;

	lck_mtx_lock(kb.lock);
	n = pt_reaps;
	pt_reaps = NULL;
	lck_mtx_unlock(kb.lock);
	while (n != NULL) {
		struct pt_reap_node *next = n->next;
		kbm_free(n->m);
		kfree_type(struct pt_reap_node, n);
		n = next;
	}
}

/* ---- handles: index + 1 ---- */
static uint32_t
pt_handle_new(void ***arr, uint32_t *n, void *obj)
{
	for (uint32_t i = 0; i < *n; i++) {
		if ((*arr)[i] == NULL) {
			(*arr)[i] = obj;
			return i + 1;
		}
	}
	uint32_t nn = *n ? *n * 2 : 64;
	if (nn > (1u << 20)) {
		return 0;
	}
	void **na = kalloc_type(void *, nn, Z_WAITOK | Z_ZERO);
	if (na == NULL) {
		return 0;
	}
	if (*n) {
		bcopy(*arr, na, *n * sizeof(void *));
		kfree_type(void *, *n, *arr);
	}
	uint32_t h = *n + 1;
	na[*n] = obj;
	*arr = na;
	*n = nn;
	return h;
}

static struct pt_bo *
pt_bo_of(struct pt_ctx *p, uint32_t h)
{
	return h != 0 && h <= p->nbo ? p->bo[h - 1] : NULL;
}

static struct pt_syncobj *
pt_so_of(struct pt_ctx *p, uint32_t h)
{
	return h != 0 && h <= p->nso ? p->so[h - 1] : NULL;
}

static void
pt_bo_put(struct pt_bo *bo)
{
	if (bo != NULL && --bo->ref == 0) {
		pt_reap_add(bo->m);
		kfree_type(struct pt_bo, bo);
	}
}

/* ---- fences ---- */
static struct pt_fence *
pt_fence_new(void)
{
	struct pt_fence *f = kalloc_type(struct pt_fence, Z_WAITOK | Z_ZERO);
	f->ref = 1;
	return f;
}

static struct pt_fence *
pt_fence_get(struct pt_fence *f)
{
	if (f != NULL) {
		f->ref++;
	}
	return f;
}

static void
pt_fence_put(struct pt_fence *f)
{
	if (f == NULL || --f->ref != 0) {
		return;
	}
	for (uint32_t i = 0; i < f->nchild; i++) {
		pt_fence_put(f->child[i]);
	}
	if (f->nchild) {
		kfree_type(struct pt_fence *, f->nchild, f->child);
	}
	kfree_type(struct pt_fence, f);
}

static bool
pt_fence_done(struct pt_fence *f)
{
	if (f == NULL || f->done) {
		return true;
	}
	if (f->nchild == 0) {
		return false;
	}
	for (uint32_t i = 0; i < f->nchild; i++) {
		if (!pt_fence_done(f->child[i])) {
			return false;
		}
	}
	for (uint32_t i = 0; i < f->nchild; i++) {
		pt_fence_put(f->child[i]);
	}
	kfree_type(struct pt_fence *, f->nchild, f->child);
	f->child = NULL;
	f->nchild = 0;
	f->done = 1;
	return true;
}

/* one fence for all of fs[0..n) not done yet (NULL: all are); takes no references from fs */
static struct pt_fence *
pt_fence_all(struct pt_fence **fs, uint32_t n)
{
	uint32_t k = 0, j = 0;
	struct pt_fence *one = NULL, *f;

	for (uint32_t i = 0; i < n; i++) {
		if (!pt_fence_done(fs[i])) {
			k++;
			one = fs[i];
		}
	}
	if (k <= 1) {
		return pt_fence_get(one);
	}
	f = pt_fence_new();
	f->child = kalloc_type(struct pt_fence *, k, Z_WAITOK | Z_ZERO);
	f->nchild = k;
	for (uint32_t i = 0; i < n; i++) {
		if (!pt_fence_done(fs[i])) {
			f->child[j++] = pt_fence_get(fs[i]);
		}
	}
	return f;
}

/* ---- sync objects ---- */
static void
pt_tl_gc(struct pt_syncobj *s)
{
	while (s->chain != NULL && pt_fence_done(s->chain->f)) {
		struct pt_point *n = s->chain;
		s->signaled = MAX(s->signaled, n->point);
		s->chain = n->next;
		pt_fence_put(n->f);
		kfree_type(struct pt_point, n);
	}
	if (s->chain == NULL) {
		s->signaled = s->last;
	}
}

static void
pt_tl_add(struct pt_syncobj *s, uint64_t point, struct pt_fence *f)
{
	struct pt_point *n = kalloc_type(struct pt_point, Z_WAITOK | Z_ZERO), **pp;

	n->point = point;
	n->f = pt_fence_get(f);
	for (pp = &s->chain; *pp != NULL && (*pp)->point <= point; pp = &(*pp)->next) {
	}
	n->next = *pp;
	*pp = n;
	if (point >= s->last) {
		s->last = point;
		pt_fence_put(s->f);
		s->f = pt_fence_get(f);
		s->bin_valid = 1;
	}
	pt_tl_gc(s);
}

static void
pt_bin_set(struct pt_syncobj *s, struct pt_fence *f)
{
	pt_fence_put(s->f);
	s->f = pt_fence_get(f);
	s->bin_valid = 1;
}

static void
pt_so_free(struct pt_syncobj *s)
{
	while (s->chain != NULL) {
		struct pt_point *n = s->chain;
		s->chain = n->next;
		pt_fence_put(n->f);
		kfree_type(struct pt_point, n);
	}
	pt_fence_put(s->f);
	kfree_type(struct pt_syncobj, s);
}

/* the fence of (handle, point): *out NULL if it is signaled already */
static int
pt_sync_fence(struct pt_ctx *p, uint32_t h, uint64_t point, struct pt_fence **out)
{
	struct pt_syncobj *s = pt_so_of(p, h);
	struct pt_fence *fs[64];
	uint32_t n = 0;

	*out = NULL;
	if (s == NULL) {
		return ENOENT;
	}
	if (point == 0) {
		if (!s->bin_valid) {
			return EINVAL;
		}
		*out = pt_fence_done(s->f) ? NULL : pt_fence_get(s->f);
		return 0;
	}
	pt_tl_gc(s);
	if (point <= s->signaled) {
		return 0;
	}
	if (point > s->last) {
		return EINVAL;
	}
	for (struct pt_point *c = s->chain; c != NULL && c->point <= point; c = c->next) {
		if (!pt_fence_done(c->f)) {
			if (n == 64) {
				struct pt_fence *all = pt_fence_all(fs, n);
				for (uint32_t i = 0; i < n; i++) {
					pt_fence_put(fs[i]);
				}
				fs[0] = all;
				n = 1;
			}
			fs[n++] = pt_fence_get(c->f);
		}
	}
	*out = pt_fence_all(fs, n);
	for (uint32_t i = 0; i < n; i++) {
		pt_fence_put(fs[i]);
	}
	return 0;
}

/* 1 signaled, 0 not yet, or -errno */
static int
pt_sync_state(struct pt_ctx *p, uint32_t h, uint64_t point, uint32_t flags)
{
	struct pt_syncobj *s = pt_so_of(p, h);
	bool later = (flags & (DRM_SYNCOBJ_WAIT_FLAGS_WAIT_FOR_SUBMIT | DRM_SYNCOBJ_WAIT_FLAGS_WAIT_AVAILABLE)) != 0;

	if (s == NULL) {
		return -ENOENT;
	}
	if (point == 0) {
		if (!s->bin_valid) {
			return later ? 0 : -EINVAL;
		}
		return (flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_AVAILABLE) || pt_fence_done(s->f);
	}
	pt_tl_gc(s);
	if (point <= s->signaled) {
		return 1;
	}
	if (point > s->last) {
		return later ? 0 : -EINVAL;
	}
	if (flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_AVAILABLE) {
		return 1;
	}
	for (struct pt_point *c = s->chain; c != NULL && c->point <= point; c = c->next) {
		if (!pt_fence_done(c->f)) {
			return 0;
		}
	}
	return 1;
}

static void
pt_signal_op(struct pt_ctx *p, uint32_t h, uint64_t point, struct pt_fence *f)
{
	struct pt_syncobj *s = pt_so_of(p, h);

	if (s == NULL) {
		return;
	}
	if (point == 0) {
		pt_bin_set(s, f);
	} else {
		pt_tl_add(s, point, f);
	}
}

/* ---- arrays from the program ---- */
static int
pt_copyin_array(const struct drm_panthor_obj_array *a, size_t elem, uint32_t max, void **out)
{
	uint8_t *b;

	*out = NULL;
	if (a->count == 0) {
		return 0;
	}
	if (a->count > max || a->stride == 0 || a->array == 0) {
		return EINVAL;
	}
	b = kalloc_data((size_t)a->count * elem, Z_WAITOK | Z_ZERO);
	if (b == NULL) {
		return ENOMEM;
	}
	for (uint32_t i = 0; i < a->count; i++) {
		if (copyin((user_addr_t)(a->array + (uint64_t)i * a->stride), b + (size_t)i * elem, MIN((size_t)a->stride, elem))) {
			kfree_data(b, (size_t)a->count * elem);
			return EFAULT;
		}
	}
	*out = b;
	return 0;
}

/* a sync-op list's waits as fences (only those not done) and its signals left in place */
static int
pt_sync_ops(struct pt_ctx *p, const struct drm_panthor_obj_array *a, struct drm_panthor_sync_op **ops_out,
    uint32_t *nops, struct pt_fence ***waits, uint32_t *nwait)
{
	struct drm_panthor_sync_op *ops;
	int r = pt_copyin_array(a, sizeof(*ops), PT_MAX_SYNCS, (void **)&ops);
	uint32_t n = a->count, k = 0;
	struct pt_fence **w = NULL;

	*ops_out = NULL;
	*nops = 0;
	*waits = NULL;
	*nwait = 0;
	if (r) {
		return r;
	}
	for (uint32_t i = 0; i < n; i++) {
		uint32_t type = ops[i].flags & DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_MASK;
		if (type > DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ ||
		    (ops[i].flags & ~(DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_MASK | DRM_PANTHOR_SYNC_OP_SIGNAL)) ||
		    pt_so_of(p, ops[i].handle) == NULL) {
			kfree_data(ops, (size_t)n * sizeof(*ops));
			return EINVAL;
		}
		if (type == DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_SYNCOBJ) {
			ops[i].timeline_value = 0;
		}
	}
	for (uint32_t i = 0; i < n; i++) {
		struct pt_fence *f;
		if (ops[i].flags & DRM_PANTHOR_SYNC_OP_SIGNAL) {
			continue;
		}
		r = pt_sync_fence(p, ops[i].handle, ops[i].timeline_value, &f);
		if (r) {
			break;
		}
		if (f == NULL) {
			continue;
		}
		if (w == NULL) {
			w = kalloc_type(struct pt_fence *, n, Z_WAITOK | Z_ZERO);
		}
		w[k++] = f;
	}
	if (r) {
		for (uint32_t i = 0; i < k; i++) {
			pt_fence_put(w[i]);
		}
		if (w != NULL) {
			kfree_type(struct pt_fence *, n, w);
		}
		kfree_data(ops, (size_t)n * sizeof(*ops));
		return r;
	}
	*ops_out = ops;
	*nops = n;
	if (k) {                                        /* (exactly k long: pt_waits_free frees that many) */
		struct pt_fence **w2 = kalloc_type(struct pt_fence *, k, Z_WAITOK | Z_ZERO);
		bcopy(w, w2, k * sizeof(*w));
		*waits = w2;
		*nwait = k;
	}
	if (w != NULL) {
		kfree_type(struct pt_fence *, n, w);
	}
	return 0;
}

static void
pt_signal_ops(struct pt_ctx *p, struct drm_panthor_sync_op *ops, uint32_t n, struct pt_fence *f)
{
	for (uint32_t i = 0; i < n; i++) {
		if (ops[i].flags & DRM_PANTHOR_SYNC_OP_SIGNAL) {
			pt_signal_op(p, ops[i].handle, ops[i].timeline_value, f);
		}
	}
}

static bool
pt_waits_done(struct pt_fence **w, uint32_t n, struct pt_queue *self)
{
	for (uint32_t i = 0; i < n; i++) {
		if (w[i] != NULL && !pt_fence_done(w[i]) && !(self != NULL && w[i]->q == self)) {
			return false;
		}
	}
	return true;
}

static void
pt_waits_free(struct pt_fence **w, uint32_t n, uint32_t alloc)
{
	for (uint32_t i = 0; i < n; i++) {
		pt_fence_put(w[i]);
	}
	if (w != NULL) {
		kfree_type(struct pt_fence *, alloc, w);
	}
}

/* ---- page tables ---- */
static int
pt_map_phys(struct kb_ctx *c, uint64_t pa, uint64_t va, uint64_t size, int attr, bool ro)
{
	int err = 0;

	lck_mtx_lock(c->pt_lock);
	for (uint64_t off = 0; off < size; off += 4096) {
		volatile uint64_t *e = ctx_leaf(c, va + off, true);
		if (e == NULL) {
			err = ENOMEM;
			break;
		}
		*e = pte_leaf(pa + off, attr, ro, 0);
	}
	lck_mtx_unlock(c->pt_lock);
	mb();
	kb_flush_as(ctx_as(c), va, va + size);
	return err;
}

static uint64_t
pt_kva(struct kb_ctx *c, uint64_t size)
{
	uint64_t va = c->kzone_next;
	c->kzone_next += (size + 0xFFFF) & ~0xFFFFull;
	return va;
}

/* drop [va, va + size) from the VM's mappings and the page tables */
static void
pt_vm_unmap(struct kb_ctx *c, uint64_t va, uint64_t size)
{
	struct pt_ctx *p = c->pt;
	struct pt_map **pp = &p->maps, *m;
	uint64_t end = va + size;
	bool any = false;

	while ((m = *pp) != NULL) {
		uint64_t ms = m->va, me = m->va + m->size;
		if (me <= va || ms >= end) {
			pp = &m->next;
			continue;
		}
		any = true;
		if (ms >= va && me <= end) {                    /* all of it */
			*pp = m->next;
			pt_bo_put(m->bo);
			kfree_type(struct pt_map, m);
			continue;
		}
		if (ms < va && me > end) {                      /* the middle: two left */
			struct pt_map *t = kalloc_type(struct pt_map, Z_WAITOK | Z_ZERO);
			t->va = end;
			t->size = me - end;
			t->off = m->off + (end - ms);
			t->bo = m->bo;
			m->bo->ref++;
			t->next = m->next;
			m->next = t;
			m->size = va - ms;
			pp = &t->next;
			continue;
		}
		if (ms < va) {                                  /* its end */
			m->size = va - ms;
		} else {                                        /* its start */
			m->off += end - ms;
			m->size = me - end;
			m->va = end;
		}
		pp = &m->next;
	}
	if (any) {
		ctx_unmap_pt(c, va, size);
		mb();
		kb_flush_as(ctx_as(c), va, end);
	}
}

static int
pt_vm_map(struct kb_ctx *c, struct pt_bo *bo, uint64_t off, uint64_t va, uint64_t size, uint32_t flags)
{
	struct pt_map *m;
	int attr = (flags & DRM_PANTHOR_VM_BIND_OP_MAP_UNCACHED) ? PTE_ATTR_NC : PTE_ATTR_CACHED, r;

	pt_vm_unmap(c, va, size);
	r = ctx_map_pt_off(c, bo->m, off, va, size, attr, (flags & DRM_PANTHOR_VM_BIND_OP_MAP_READONLY) != 0);
	if (r) {
		ctx_unmap_pt(c, va, size);
		return r;
	}
	m = kalloc_type(struct pt_map, Z_WAITOK | Z_ZERO);
	m->va = va;
	m->size = size;
	m->off = off;
	m->bo = bo;
	bo->ref++;
	m->next = c->pt->maps;
	c->pt->maps = m;
	mb();
	kb_flush_as(ctx_as(c), va, va + size);
	return 0;
}

static int
pt_bind_check(struct pt_ctx *p, const struct drm_panthor_vm_bind_op *op, struct pt_bo **bo_out)
{
	uint32_t type = op->flags & DRM_PANTHOR_VM_BIND_OP_TYPE_MASK;

	*bo_out = NULL;
	if (type == DRM_PANTHOR_VM_BIND_OP_TYPE_SYNC_ONLY) {
		return 0;
	}
	if ((op->va | op->size) & 4095 || op->size == 0 || op->va + op->size > PT_USER_VA_END || op->va + op->size < op->va) {
		return EINVAL;
	}
	if (type == DRM_PANTHOR_VM_BIND_OP_TYPE_UNMAP) {
		return 0;
	}
	if (type != DRM_PANTHOR_VM_BIND_OP_TYPE_MAP || (op->flags & DRM_PANTHOR_VM_BIND_OP_MAP_SPARSE)) {
		return EINVAL;
	}
	struct pt_bo *bo = pt_bo_of(p, op->bo_handle);
	if (bo == NULL || (op->bo_offset & 4095) || op->bo_offset + op->size > bo->size || op->bo_offset + op->size < op->bo_offset) {
		return EINVAL;
	}
	*bo_out = bo;
	return 0;
}

static void
pt_bind_exec(struct kb_ctx *c, struct pt_bind *b)
{
	uint32_t type = b->flags & DRM_PANTHOR_VM_BIND_OP_TYPE_MASK;

	if (type == DRM_PANTHOR_VM_BIND_OP_TYPE_MAP) {
		int r = pt_vm_map(c, b->bo, b->off, b->va, b->size, b->flags);
		if (r) {
			printf("zpanthor: %s[%d]: map of %#llx+%#llx failed (%d)\n", c->name, c->pid, b->va, b->size, r);
		}
	} else if (type == DRM_PANTHOR_VM_BIND_OP_TYPE_UNMAP) {
		pt_vm_unmap(c, b->va, b->size);
	}
	pt_n_bind++;
}

/* the VM's deferred operations whose waits are done, in order */
static bool
pt_binds_run(struct kb_ctx *c)
{
	struct pt_ctx *p = c->pt;
	bool any = false;

	while (p->binds != NULL && pt_waits_done(p->binds->wait, p->binds->nwait, NULL)) {
		struct pt_bind *b = p->binds;
		p->binds = b->next;
		if (p->binds == NULL) {
			p->binds_tail = NULL;
		}
		pt_bind_exec(c, b);
		b->f->done = 1;
		pt_fence_put(b->f);
		pt_waits_free(b->wait, b->nwait, b->nwait);
		pt_bo_put(b->bo);
		kfree_type(struct pt_bind, b);
		any = true;
	}
	return any;
}

/* ---- queues ---- */
static volatile uint8_t *
pt_io(struct pt_queue *q, uint32_t which)                       /* 1: input page, 2: output page */
{
	struct kb_group *gr = q->pg->gr;
	return (volatile uint8_t *)pool_kva(gr->io_pa + which * gr->ctx->page) + gr->q[q->csi].io_off;
}

static uint64_t
pt_seq_done(struct pt_queue *q)
{
	return *(volatile uint64_t *)((volatile uint8_t *)pool_kva(q->pg->sync_pa) + 64 * q->csi);
}

/* a job on the ring (panthor_sched.c queue_run_job) */
static void
pt_ring_job(struct pt_queue *q, struct pt_job *j)
{
	uint64_t addr_reg = 92, val_reg = 94;
	uint64_t sync_va = q->pg->sync_va + 64 * q->csi;
	uint64_t in[PT_JOB_BYTES / 8];
	volatile uint64_t *ring;
	uint32_t pos = (uint32_t)(q->insert & (q->ring_size - 1));

	bzero(in, sizeof(in));
	in[0] = (2ull << 56) | (val_reg << 48) | j->flush;                                     /* MOV32 r94, latest flush */
	in[1] = (36ull << 56) | (val_reg << 40) | 0x233;                                       /* FLUSH_CACHE2 clean+inv all */
	in[2] = (1ull << 56) | (addr_reg << 48) | (j->addr & 0xFFFFFFFFFFFFull);                /* MOV48 r92, stream */
	in[3] = (2ull << 56) | (val_reg << 48) | j->size;                                      /* MOV32 r94, size */
	in[4] = (3ull << 56) | (1ull << 16);                                                   /* WAIT the flush */
	in[5] = j->size ? (32ull << 56) | (addr_reg << 40) | (val_reg << 32) : 0;             /* CALL (or NOP) */
	in[6] = (1ull << 56) | (addr_reg << 48) | sync_va;                                     /* MOV48 r92, sync word */
	in[7] = (1ull << 56) | (val_reg << 48) | 1;                                            /* MOV48 r94, 1 */
	in[8] = (3ull << 56) | (0xFFull << 16);                                                /* WAIT all scoreboards */
	in[9] = (51ull << 56) | (addr_reg << 40) | (val_reg << 32) | 1;                        /* SYNC_ADD64 system, propagate */
	in[10] = 47ull << 56;                                                                  /* ERROR_BARRIER */
	ring = (volatile uint64_t *)((volatile uint8_t *)pool_kva(q->ring_pa) + pos);
	for (uint32_t i = 0; i < PT_JOB_BYTES / 8; i++) {
		ring[i] = in[i];
	}
	q->insert += PT_JOB_BYTES;
}

static void
pt_kick(struct kb_group *gr)
{
	uint64_t now = mach_absolute_time();
	int r = 0;

	gr->last_kick = now;
	gr->runnable = 1;
	gr->sync_blocked = 0;
	gr->kicks++;
	kb.n_kick++;
	group_busy(gr);
	if (gr->slot < 0) {
		if (!gr->wait_since) {
			gr->wait_since = now;
		}
		r = group_resident(gr, now);
	}
	if (r == 0 && gr->slot >= 0) {
		doorbell((uint32_t)gr->slot + 1);
		if (!gr->logged) {
			gr->logged = 1;
			printf("zpanthor: %s[%d]: group %u started in slot %d, AS %d\n", gr->ctx->name, gr->ctx->pid, gr->id, gr->slot,
			    gr->as);
		}
	}
	thread_wakeup((event_t)&kb.irq_job);
}

/* put the queue's ready jobs on its ring; true if any went */
static bool
pt_queue_push(struct pt_queue *q)
{
	bool any = false;

	while (q->jobs != NULL && !q->pg->dead) {
		struct pt_job *j = q->jobs;
		uint64_t extract = *(volatile uint64_t *)pt_io(q, 2);
		if (q->insert - extract + PT_JOB_BYTES > q->ring_size || !pt_waits_done(j->wait, j->nwait, q)) {
			break;
		}
		pt_ring_job(q, j);
		q->jobs = j->next;
		if (q->jobs == NULL) {
			q->jobs_tail = NULL;
		}
		pt_waits_free(j->wait, j->nwait, j->nwait);
		pt_fence_put(j->f);
		kfree_type(struct pt_job, j);
		any = true;
	}
	if (any) {
		mb();
		*(volatile uint64_t *)pt_io(q, 1) = q->insert;          /* CS_INSERT */
		mb();
	}
	return any;
}

/* the queue's fences up to its sequence word: done; err: all of them, and the jobs not on the ring dropped */
static bool
pt_queue_retire(struct pt_queue *q, bool err)
{
	uint64_t seq = err ? UINT64_MAX : pt_seq_done(q);
	bool any = false;

	while (q->pend != NULL && q->pend->seqno <= seq) {
		struct pt_fence *f = q->pend;
		q->pend = f->qnext;
		if (q->pend == NULL) {
			q->pend_tail = NULL;
		}
		f->done = 1;
		f->err = err;
		f->q = NULL;
		f->qnext = NULL;
		pt_fence_put(f);
		any = true;
	}
	if (err) {
		while (q->jobs != NULL) {
			struct pt_job *j = q->jobs;
			q->jobs = j->next;
			pt_waits_free(j->wait, j->nwait, j->nwait);
			pt_fence_put(j->f);
			kfree_type(struct pt_job, j);
		}
		q->jobs_tail = NULL;
	}
	return any;
}

static void
pt_group_free(struct kb_ctx *c, struct kb_group *gr)
{
	struct pt_group *pg = gr->pt;

	if (pg == NULL) {
		return;
	}
	group_evict(gr, 0);                             /* (off the GPU before its ring goes) */
	for (uint32_t i = 0; i < pg->nq; i++) {
		struct pt_queue *q = &pg->q[i];
		pt_queue_retire(q, true);
		if (q->ring_pa != 0) {
			ctx_unmap_pt(c, q->ring_va, q->ring_size);
			pp_free(q->ring_pa, q->ring_size / 4096);
		}
	}
	if (pg->sync_pa != 0) {
		ctx_unmap_pt(c, pg->sync_va, 4096);
		pp_free(pg->sync_pa, 1);
	}
	mb();
	kb_flush_as(ctx_as(c), PT_KZONE_VA, c->kzone_next);
	gr->pt = NULL;
	kfree_type(struct pt_group, pg);
	thread_wakeup((event_t)&pt_wake);
}

/* ---- the service thread's part (kb_service, under kb.lock) ---- */
static void
pt_service(void)
{
	bool woke = false;

	for (int m = 1; m <= KB_MAX_CTX; m++) {
		struct kb_ctx *c = kb.ctx[m];
		if (c == NULL || c->pt == NULL) {
			continue;
		}
		for (uint32_t h = 0; h < KB_CTX_GROUPS; h++) {
			struct kb_group *gr = c->grp[h];
			struct pt_group *pg = gr != NULL ? gr->pt : NULL;
			if (pg == NULL) {
				continue;
			}
			if (gr->fatal && !pg->dead) {
				pg->dead = 1;
				printf("zpanthor: %s[%d]: group %u lost (queues %#x)\n", c->name, c->pid, gr->id, gr->fatal_queues);
			}
			for (uint32_t i = 0; i < pg->nq; i++) {
				woke |= pt_queue_retire(&pg->q[i], pg->dead);
			}
		}
		woke |= pt_binds_run(c);
		for (uint32_t h = 0; h < KB_CTX_GROUPS; h++) {
			struct kb_group *gr = c->grp[h];
			struct pt_group *pg = gr != NULL ? gr->pt : NULL;
			bool pushed = false;
			if (pg == NULL || pg->dead) {
				continue;
			}
			for (uint32_t i = 0; i < pg->nq; i++) {
				pushed |= pt_queue_push(&pg->q[i]);
			}
			if (pushed) {
				pt_kick(gr);
			}
		}
	}
	if (woke) {
		thread_wakeup((event_t)&pt_wake);
	}
}

/* every 10 s with the kernel's report (kb_thread, kb.lock held): a panthor context with work outstanding -- jobs not
 * done, jobs waiting to go on the ring, VM binds waiting -- and what the first of each waits on */
static void
pt_fence_str(struct pt_fence *f, char *b, size_t n)
{
	if (f == NULL) {
		snprintf(b, n, "-");
	} else if (f->done) {
		snprintf(b, n, "done%s", f->err ? "(err)" : "");
	} else if (f->q != NULL) {
		snprintf(b, n, "g%u/q%u#%llu(at %llu)", f->q->pg->gr->id, f->q->csi, f->seqno, pt_seq_done(f->q));
	} else if (f->nchild != 0) {
		uint32_t left = 0;
		for (uint32_t i = 0; i < f->nchild; i++) {
			left += !pt_fence_done(f->child[i]);
		}
		snprintf(b, n, "all-of-%u(%u left)", f->nchild, left);
	} else {
		snprintf(b, n, "unsignaled");
	}
}

static void
pt_report_locked(void)
{
	char a[64], b[64];

	for (int m = 1; m <= KB_MAX_CTX; m++) {
		struct kb_ctx *c = kb.ctx[m];
		struct pt_ctx *p = c != NULL ? c->pt : NULL;
		bool head = false;
		if (p == NULL) {
			continue;
		}
		for (uint32_t h = 0; h < KB_CTX_GROUPS; h++) {
			struct kb_group *gr = c->grp[h];
			struct pt_group *pg = gr != NULL ? gr->pt : NULL;
			if (pg == NULL) {
				continue;
			}
			for (uint32_t i = 0; i < pg->nq; i++) {
				struct pt_queue *q = &pg->q[i];
				uint32_t nj = 0;
				if (q->pend == NULL && q->jobs == NULL) {
					continue;
				}
				if (!head) {
					head = true;
					printf("zpanthor: %s[%d]: %llu submits (%llu deferred), %llu binds, binds waiting: %s\n", c->name, c->pid,
					    p->n_submit, p->n_deferred, p->n_bind, p->binds != NULL ? "yes" : "no");
				}
				for (struct pt_job *j = q->jobs; j != NULL; j = j->next) {
					nj++;
				}
				pt_fence_str(q->jobs != NULL && q->jobs->nwait ? q->jobs->wait[0] : NULL, a, sizeof(a));
				pt_fence_str(q->jobs != NULL && q->jobs->nwait > 1 ? q->jobs->wait[1] : NULL, b, sizeof(b));
				printf("zpanthor:   group %u slot %d queue %u: seq %llu submitted, %llu done, ring %llu bytes in; %u jobs held, "
				    "the first waits on %u: %s %s\n", gr->id, gr->slot, i, q->seq_submit, pt_seq_done(q), q->insert, nj,
				    q->jobs != NULL ? q->jobs->nwait : 0, a, b);
				if (gr->slot >= 0) {
					volatile uint32_t *cout = cs_out((uint32_t)gr->slot, q->csi);
					uint64_t ext = *(volatile uint64_t *)(pt_io(q, 2));
					printf("zpanthor:     CS extract %llu, status wait %#x blocked %#x, cmd %#llx, sync %#llx:%#x\n", ext,
					    cout[CSO_STATUS_WAIT], cout[0x60 / 4], *(volatile uint64_t *)(cout + 0x40 / 4),
					    *(volatile uint64_t *)(cout + 0x50 / 4), cout[0x58 / 4]);
				}
			}
		}
		if (p->binds != NULL) {
			pt_fence_str(p->binds->nwait ? p->binds->wait[0] : NULL, a, sizeof(a));
			printf("zpanthor: %s[%d]: first VM bind (flags %#x va %#llx) waits on %u: %s\n", c->name, c->pid, p->binds->flags,
			    p->binds->va, p->binds->nwait, a);
		}
	}
}

/* ---- the ioctls ---- */
static int
pt_dev_query(struct drm_panthor_dev_query *q)
{
	union {
		struct drm_panthor_gpu_info gpu;
		struct drm_panthor_csif_info csif;
		struct drm_panthor_timestamp_info ts;
		struct drm_panthor_group_priorities_info prio;
	} u;
	uint32_t size;

	bzero(&u, sizeof(u));
	switch (q->type) {
	case DRM_PANTHOR_DEV_QUERY_GPU_INFO:
		size = sizeof(u.gpu);
		u.gpu.gpu_id = g.gpu_id;
		u.gpu.gpu_rev = 0;
		u.gpu.csf_id = rd(g.regs, 0x1C);
		u.gpu.l2_features = rd(g.regs, 0x4);
		u.gpu.core_features = rd(g.regs, 0x8);
		u.gpu.tiler_features = rd(g.regs, 0xC);
		u.gpu.mem_features = rd(g.regs, 0x10);
		u.gpu.mmu_features = rd(g.regs, 0x14);
		u.gpu.as_present = g.as_present;
		u.gpu.max_threads = rd(g.regs, 0xA0);
		u.gpu.thread_max_workgroup_size = rd(g.regs, 0xA4);
		u.gpu.thread_max_barrier_size = rd(g.regs, 0xA8);
		u.gpu.thread_features = rd(g.regs, 0xAC);
		for (int i = 0; i < 4; i++) {
			u.gpu.texture_features[i] = rd(g.regs, 0xB0 + 4 * i);
		}
		u.gpu.coherency_features = rd(g.regs, 0x300);
		u.gpu.selected_coherency = rd(g.regs, GPU_COHERENCY_EN);
		u.gpu.shader_present = g.shader_present;
		u.gpu.l2_present = rd64(0x120);
		u.gpu.tiler_present = rd64(0x110);
		u.gpu.gpu_features = rd64(0x60);
		break;
	case DRM_PANTHOR_DEV_QUERY_CSIF_INFO: {
		uint32_t sf = *(const uint32_t *)(g.shared + FW_GROUP_CTRL + FW_STREAM_CTRL);
		uint32_t regs = (sf & 0xFF) + 1, sb = (sf >> 8) & 0xFF;
		size = sizeof(u.csif);
		u.csif.csg_slot_count = kb.nslots;
		u.csif.cs_slot_count = g.nstreams;
		u.csif.cs_reg_count = (regs == 96 || regs == 128) ? regs : ((g.gpu_id >> 28) >= 12 ? 128 : 96);
		u.csif.scoreboard_slot_count = (sb >= 1 && sb <= 16) ? sb : 8;
		u.csif.unpreserved_cs_reg_count = 4;
		break;
	}
	case DRM_PANTHOR_DEV_QUERY_TIMESTAMP_INFO:
		size = sizeof(u.ts);
		u.ts.timestamp_frequency = gPEClockFrequencyInfo.timebase_frequency_hz;
		u.ts.current_timestamp = rd64(0x98);
		u.ts.timestamp_offset = rd64(0x88);
		break;
	case DRM_PANTHOR_DEV_QUERY_GROUP_PRIORITIES_INFO:
		size = sizeof(u.prio);
		u.prio.allowed_mask = 0xF;
		break;
	default:
		return EINVAL;
	}
	if (q->pointer == 0) {
		q->size = size;
		return 0;
	}
	if (copyout(&u, (user_addr_t)q->pointer, MIN(q->size, size))) {
		return EFAULT;
	}
	q->size = MIN(q->size, size);
	return 0;
}

static int
pt_version(struct drm_version *v)
{
	static const char name[] = "panthor", date[] = "20230801", desc[] = "HakiOS panthor on zuma";
	struct { uint64_t *len, ptr; const char *s; } f[3] = {
		{ &v->name_len, v->name, name }, { &v->date_len, v->date, date }, { &v->desc_len, v->desc, desc },
	};

	v->version_major = 1;
	v->version_minor = PT_VERSION_MINOR;
	v->version_patchlevel = 0;
	for (int i = 0; i < 3; i++) {
		uint64_t n = strlen(f[i].s);
		if (f[i].ptr != 0 && *f[i].len != 0 && copyout(f[i].s, (user_addr_t)f[i].ptr, MIN(n, *f[i].len))) {
			return EFAULT;
		}
		*f[i].len = n;
	}
	return 0;
}

static int
pt_bo_create(struct kb_ctx *c, struct drm_panthor_bo_create *a)
{
	uint64_t size = (a->size + c->page - 1) & ~(c->page - 1);
	struct kbm *m;
	struct pt_bo *bo;
	uint32_t h;

	if (a->size == 0 || size > PT_MAX_BO_SIZE || (a->flags & ~(DRM_PANTHOR_BO_NO_MMAP | DRM_PANTHOR_BO_WB_MMAP))) {
		return EINVAL;
	}
	m = kbm_alloc(size);                            /* (outside kb.lock: zeroing takes a while) */
	if (m == NULL) {
		printf("zpanthor: %s[%d]: no memory for %llu KB\n", c->name, c->pid, size >> 10);
		return ENOMEM;
	}
	bo = kalloc_type(struct pt_bo, Z_WAITOK | Z_ZERO);
	bo->ref = 1;
	bo->m = m;
	bo->size = size;
	bo->flags = a->flags;
	lck_mtx_lock(kb.lock);
	h = pt_handle_new((void ***)&c->pt->bo, &c->pt->nbo, bo);
	lck_mtx_unlock(kb.lock);
	if (h == 0) {
		kfree_type(struct pt_bo, bo);
		kbm_free(m);
		return ENOMEM;
	}
	a->size = size;
	a->handle = h;
	return 0;
}

static int
pt_import(struct kb_ctx *c, struct pt_hakios_import *a)
{
	uint64_t start = a->address & ~4095ull, end = (a->address + a->size + 4095) & ~4095ull;
	struct kbm *m;
	struct pt_bo *bo;
	uint32_t h;

	if (a->size == 0 || end - start > PT_MAX_BO_SIZE) {
		return EINVAL;
	}
	m = kbm_import_user(c->task, start, end - start);
	if (m == NULL) {
		printf("zpanthor: %s[%d]: import of %#llx+%#llx refused: its pages could not be wired\n", c->name, c->pid, start,
		    end - start);
		return EFAULT;
	}
	kbm_sync(m, 0, end - start, 1);
	bo = kalloc_type(struct pt_bo, Z_WAITOK | Z_ZERO);
	bo->ref = 1;
	bo->m = m;
	bo->size = end - start;
	bo->import = 1;
	bo->flags = DRM_PANTHOR_BO_NO_MMAP;
	lck_mtx_lock(kb.lock);
	h = pt_handle_new((void ***)&c->pt->bo, &c->pt->nbo, bo);
	lck_mtx_unlock(kb.lock);
	if (h == 0) {
		kfree_type(struct pt_bo, bo);
		kbm_free(m);
		return ENOMEM;
	}
	a->handle = h;
	a->out_size = end - start;
	return 0;
}

static int
pt_mmap(struct kb_ctx *c, struct pt_hakios_mmap *a)
{
	struct pt_bo *bo;
	uint64_t va;

	lck_mtx_lock(kb.lock);
	bo = pt_bo_of(c->pt, (uint32_t)(a->offset >> PT_BO_MMAP_SHIFT));
	if (bo == NULL || (a->offset & ((1ull << PT_BO_MMAP_SHIFT) - 1)) || a->length > bo->size || bo->import ||
	    bo->unmapping) {
		lck_mtx_unlock(kb.lock);
		return EINVAL;
	}
	if (bo->cpu_maps != 0) {
		bo->cpu_maps++;
		a->out_address = bo->cpu_va;
		lck_mtx_unlock(kb.lock);
		return 0;
	}
	bo->ref++;
	bo->unmapping = 1;
	lck_mtx_unlock(kb.lock);
	va = kbm_map_task(bo->m, c->task, false);
	lck_mtx_lock(kb.lock);
	bo->unmapping = 0;
	if (va != 0) {
		bo->cpu_va = va;
		bo->cpu_maps = 1;
	}
	pt_bo_put(bo);
	lck_mtx_unlock(kb.lock);
	if (va == 0) {
		return ENOMEM;
	}
	a->out_address = va;
	return 0;
}

static int
pt_munmap(struct kb_ctx *c, uint64_t address)
{
	struct pt_bo *bo = NULL;

	lck_mtx_lock(kb.lock);
	for (uint32_t i = 0; i < c->pt->nbo; i++) {
		struct pt_bo *b = c->pt->bo[i];
		if (b != NULL && b->cpu_maps != 0 && b->cpu_va == address && !b->unmapping) {
			bo = b;
			break;
		}
	}
	if (bo == NULL) {
		lck_mtx_unlock(kb.lock);
		return ENOENT;
	}
	if (--bo->cpu_maps != 0) {
		lck_mtx_unlock(kb.lock);
		return 0;
	}
	bo->ref++;
	bo->unmapping = 1;
	lck_mtx_unlock(kb.lock);
	kbm_unmap_task(bo->m);
	lck_mtx_lock(kb.lock);
	bo->unmapping = 0;
	bo->cpu_va = 0;
	pt_bo_put(bo);
	lck_mtx_unlock(kb.lock);
	return 0;
}

static int
pt_vm_bind(struct kb_ctx *c, struct drm_panthor_vm_bind *a)
{
	struct pt_ctx *p = c->pt;
	struct drm_panthor_vm_bind_op *ops;
	bool async = (a->flags & DRM_PANTHOR_VM_BIND_ASYNC) != 0;
	int r;

	if (a->vm_id != 1 || !p->vm || (a->flags & ~DRM_PANTHOR_VM_BIND_ASYNC)) {
		return EINVAL;
	}
	r = pt_copyin_array(&a->ops, sizeof(*ops), PT_MAX_OPS, (void **)&ops);
	if (r) {
		return r;
	}
	for (uint32_t i = 0; i < a->ops.count && r == 0; i++) {
		struct drm_panthor_vm_bind_op *op = &ops[i];
		struct drm_panthor_sync_op *sops;
		struct pt_fence **w;
		uint32_t nsops, nw;
		struct pt_bo *bo;

		r = pt_bind_check(p, op, &bo);
		if (r == 0 && !async && op->syncs.count != 0) {
			r = EINVAL;
		}
		if (r == 0 && (op->flags & DRM_PANTHOR_VM_BIND_OP_TYPE_MASK) == DRM_PANTHOR_VM_BIND_OP_TYPE_SYNC_ONLY &&
		    (!async || op->syncs.count == 0)) {
			r = EINVAL;
		}
		if (r) {
			break;
		}
		if (!async) {
			struct pt_bind b = { .flags = op->flags, .bo = bo, .off = op->bo_offset, .va = op->va, .size = op->size };
			pt_bind_exec(c, &b);
			continue;
		}
		r = pt_sync_ops(p, &op->syncs, &sops, &nsops, &w, &nw);
		if (r) {
			break;
		}
		struct pt_bind *b = kalloc_type(struct pt_bind, Z_WAITOK | Z_ZERO);
		b->flags = op->flags;
		b->bo = bo;
		if (bo != NULL) {
			bo->ref++;
		}
		b->off = op->bo_offset;
		b->va = op->va;
		b->size = op->size;
		b->wait = w;
		b->nwait = nw;
		b->f = pt_fence_new();
		pt_signal_ops(p, sops, nsops, b->f);
		if (sops != NULL) {
			kfree_data(sops, (size_t)nsops * sizeof(*sops));
		}
		if (p->binds_tail != NULL) {
			p->binds_tail->next = b;
		} else {
			p->binds = b;
		}
		p->binds_tail = b;
	}
	kfree_data(ops, (size_t)a->ops.count * sizeof(*ops));
	if (async && pt_binds_run(c)) {
		thread_wakeup((event_t)&pt_wake);
	}
	if (async && p->binds != NULL) {
		thread_wakeup((event_t)&kb.irq_job);
	}
	return r;
}

static int
pt_group_create(struct kb_ctx *c, struct drm_panthor_group_create *a)
{
	struct drm_panthor_queue_create *qs;
	struct kb_group *gr;
	struct pt_group *pg;
	uint8_t h;
	uint32_t uid, n = a->queues.count;
	int r;

	if (a->vm_id != 1 || !c->pt->vm || n == 0 || n > g.nstreams || n > KB_MAX_CS || a->priority > 3) {
		return EINVAL;
	}
	r = pt_copyin_array(&a->queues, sizeof(*qs), KB_MAX_CS, (void **)&qs);
	if (r) {
		return r;
	}
	for (uint32_t i = 0; i < n; i++) {
		uint32_t rs = qs[i].ringbuf_size;
		if (rs < 4096 || rs > (1u << 20) || (rs & (rs - 1)) || qs[i].priority > 15) {
			kfree_data(qs, n * sizeof(*qs));
			return EINVAL;
		}
	}
	r = group_create(c, a->tiler_core_mask, a->fragment_core_mask, a->compute_core_mask, n, a->priority,
	    a->max_tiler_cores, a->max_fragment_cores, a->max_compute_cores, 0, &h, &uid);
	if (r) {
		kfree_data(qs, n * sizeof(*qs));
		return r;
	}
	gr = c->grp[h];
	pg = kalloc_type(struct pt_group, Z_WAITOK | Z_ZERO);
	pg->gr = gr;
	pg->nq = n;
	gr->pt = pg;
	gr->io_pa = pp_alloc((uint32_t)(3 * c->page / 4096));
	pg->sync_pa = pp_alloc(1);
	if (gr->io_pa == 0 || pg->sync_pa == 0) {
		r = ENOMEM;
		goto fail;
	}
	pg->sync_va = pt_kva(c, 4096);
	if ((r = pt_map_phys(c, pg->sync_pa, pg->sync_va, 4096, PTE_ATTR_NC, false)) != 0) {
		goto fail;
	}
	for (uint32_t i = 0; i < n; i++) {
		struct pt_queue *q = &pg->q[i];
		q->pg = pg;
		q->csi = i;
		q->ring_size = qs[i].ringbuf_size;
		q->ring_pa = pp_alloc(q->ring_size / 4096);
		if (q->ring_pa == 0) {
			r = ENOMEM;
			goto fail;
		}
		q->ring_va = pt_kva(c, q->ring_size);
		if ((r = pt_map_phys(c, q->ring_pa, q->ring_va, q->ring_size, PTE_ATTR_NC, true)) != 0) {
			goto fail;
		}
		gr->q[i].ring_va = q->ring_va;
		gr->q[i].ring_size = q->ring_size;
		gr->q[i].priority = qs[i].priority;
		gr->q[i].io_off = i * 0x10;
		gr->q[i].bound = 1;
	}
	kfree_data(qs, n * sizeof(*qs));
	a->group_handle = (uint32_t)h + 1;
	return 0;
fail:
	kfree_data(qs, n * sizeof(*qs));
	pt_group_free(c, gr);
	group_free(gr);
	return r;
}

static struct kb_group *
pt_group_of(struct kb_ctx *c, uint32_t handle)
{
	struct kb_group *gr = handle != 0 && handle <= KB_CTX_GROUPS ? c->grp[handle - 1] : NULL;
	return gr != NULL && gr->pt != NULL ? gr : NULL;
}

static int
pt_group_submit(struct kb_ctx *c, struct drm_panthor_group_submit *a)
{
	struct pt_ctx *p = c->pt;
	struct kb_group *gr = pt_group_of(c, a->group_handle);
	struct drm_panthor_queue_submit *qs;
	bool pushed = false;
	int r;

	if (gr == NULL) {
		return EINVAL;
	}
	if (gr->pt->dead) {
		return ECANCELED;
	}
	r = pt_copyin_array(&a->queue_submits, sizeof(*qs), 64, (void **)&qs);
	if (r) {
		return r;
	}
	for (uint32_t i = 0; i < a->queue_submits.count && r == 0; i++) {
		struct drm_panthor_queue_submit *s = &qs[i];
		struct drm_panthor_sync_op *sops;
		struct pt_fence **w;
		uint32_t nsops, nw;
		struct pt_queue *q;
		struct pt_job *j;

		if (s->queue_index >= gr->pt->nq || (s->stream_addr & 7) || (s->stream_size & 7) ||
		    (s->stream_size != 0 && (s->stream_addr == 0 || s->stream_addr >= PT_USER_VA_END))) {
			r = EINVAL;
			break;
		}
		q = &gr->pt->q[s->queue_index];
		r = pt_sync_ops(p, &s->syncs, &sops, &nsops, &w, &nw);
		if (r) {
			break;
		}
		j = kalloc_type(struct pt_job, Z_WAITOK | Z_ZERO);
		j->addr = s->stream_addr;
		j->size = s->stream_size;
		j->flush = s->latest_flush;
		j->nwait = nw;
		j->wait = w;
		j->f = pt_fence_new();
		j->f->q = q;
		j->f->seqno = ++q->seq_submit;
		/* the queue's list holds one reference, the job another */
		pt_fence_get(j->f);
		if (q->pend_tail != NULL) {
			q->pend_tail->qnext = j->f;
		} else {
			q->pend = j->f;
		}
		q->pend_tail = j->f;
		pt_signal_ops(p, sops, nsops, j->f);
		if (sops != NULL) {
			kfree_data(sops, (size_t)nsops * sizeof(*sops));
		}
		if (q->jobs_tail != NULL) {
			q->jobs_tail->next = j;
		} else {
			q->jobs = j;
		}
		q->jobs_tail = j;
		p->n_submit++;
		pt_n_submit++;
		if (pt_queue_push(q)) {
			pushed = true;
		} else {
			p->n_deferred++;
			pt_n_deferred++;
		}
	}
	kfree_data(qs, a->queue_submits.count * sizeof(*qs));
	if (pushed) {
		pt_kick(gr);
	} else {
		thread_wakeup((event_t)&kb.irq_job);
	}
	return r;
}

static int
pt_syncobj_wait(struct kb_ctx *c, uint64_t handles, uint64_t points, uint32_t count, int64_t timeout, uint32_t flags,
    uint32_t *first)
{
	uint32_t *h = NULL;
	uint64_t *pts = NULL, deadline = 0;
	int r = 0;

	if (count == 0 || count > PT_MAX_SYNCS) {
		return EINVAL;
	}
	h = kalloc_data(count * sizeof(*h), Z_WAITOK | Z_ZERO);
	pts = kalloc_data(count * sizeof(*pts), Z_WAITOK | Z_ZERO);
	if (copyin((user_addr_t)handles, h, count * sizeof(*h)) ||
	    (points != 0 && copyin((user_addr_t)points, pts, count * sizeof(*pts)))) {
		r = EFAULT;
		goto out;
	}
	if (timeout > 0 && timeout != INT64_MAX) {
		nanoseconds_to_deadline((uint64_t)timeout, &deadline);
	}
	pt_n_wait++;
	lck_mtx_lock(kb.lock);
	for (;;) {
		uint32_t ndone = 0;
		int fi = -1;
		for (uint32_t i = 0; i < count; i++) {
			int st = pt_sync_state(c->pt, h[i], pts[i], flags);
			if (st < 0) {
				r = -st;
				break;
			}
			if (st) {
				ndone++;
				if (fi < 0) {
					fi = (int)i;
				}
			}
		}
		if (r) {
			break;
		}
		if ((flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL) ? ndone == count : ndone > 0) {
			*first = fi < 0 ? 0 : (uint32_t)fi;
			break;
		}
		if (timeout <= 0 || (deadline != 0 && mach_absolute_time() >= deadline)) {
			r = ETIMEDOUT;
			break;
		}
		if (deadline != 0) {
			assert_wait_deadline((event_t)&pt_wake, THREAD_ABORTSAFE, deadline);
		} else {
			assert_wait((event_t)&pt_wake, THREAD_ABORTSAFE);
		}
		lck_mtx_unlock(kb.lock);
		wait_result_t wr = thread_block(THREAD_CONTINUE_NULL);
		lck_mtx_lock(kb.lock);
		if (wr == THREAD_INTERRUPTED) {
			r = EINTR;
			break;
		}
	}
	lck_mtx_unlock(kb.lock);
out:
	kfree_data(h, count * sizeof(*h));
	kfree_data(pts, count * sizeof(*pts));
	return r;
}

/* SYNCOBJ_RESET / SIGNAL / TIMELINE_SIGNAL / QUERY: the handles (and points) */
static int
pt_syncobj_many(struct kb_ctx *c, u_long cmd, uint64_t handles, uint64_t points, uint32_t count, uint32_t flags)
{
	uint32_t *h;
	uint64_t *pts;
	int r = 0;

	if (count == 0 || count > PT_MAX_SYNCS) {
		return EINVAL;
	}
	h = kalloc_data(count * sizeof(*h), Z_WAITOK | Z_ZERO);
	pts = kalloc_data(count * sizeof(*pts), Z_WAITOK | Z_ZERO);
	if (copyin((user_addr_t)handles, h, count * sizeof(*h)) ||
	    (points != 0 && cmd != DRM_IOCTL_SYNCOBJ_QUERY && copyin((user_addr_t)points, pts, count * sizeof(*pts)))) {
		r = EFAULT;
		goto out;
	}
	lck_mtx_lock(kb.lock);
	for (uint32_t i = 0; i < count && r == 0; i++) {
		if (pt_so_of(c->pt, h[i]) == NULL) {
			r = ENOENT;
		}
	}
	for (uint32_t i = 0; i < count && r == 0; i++) {
		struct pt_syncobj *s = pt_so_of(c->pt, h[i]);
		switch (cmd) {
		case DRM_IOCTL_SYNCOBJ_RESET:
			pt_fence_put(s->f);
			s->f = NULL;
			s->bin_valid = 0;
			break;
		case DRM_IOCTL_SYNCOBJ_SIGNAL:
			pt_bin_set(s, NULL);
			break;
		case DRM_IOCTL_SYNCOBJ_TIMELINE_SIGNAL:
			if (pts[i] == 0) {
				pt_bin_set(s, NULL);
			} else {
				pt_tl_add(s, pts[i], NULL);
			}
			break;
		case DRM_IOCTL_SYNCOBJ_QUERY:
			pt_tl_gc(s);
			pts[i] = (flags & DRM_SYNCOBJ_QUERY_FLAGS_LAST_SUBMITTED) ? s->last : s->signaled;
			break;
		}
	}
	lck_mtx_unlock(kb.lock);
	if (r == 0 && cmd == DRM_IOCTL_SYNCOBJ_QUERY && copyout(pts, (user_addr_t)points, count * sizeof(*pts))) {
		r = EFAULT;
	}
	if (r == 0 && cmd != DRM_IOCTL_SYNCOBJ_QUERY && cmd != DRM_IOCTL_SYNCOBJ_RESET) {
		thread_wakeup((event_t)&pt_wake);
		thread_wakeup((event_t)&kb.irq_job);
	}
out:
	kfree_data(h, count * sizeof(*h));
	kfree_data(pts, count * sizeof(*pts));
	return r;
}

static int
pt_ioctl_locked(struct kb_ctx *c, u_long cmd, caddr_t data)
{
	struct pt_ctx *p = c->pt;

	switch (cmd) {
	case DRM_IOCTL_PANTHOR_DEV_QUERY:
		return pt_dev_query((void *)data);
	case DRM_IOCTL_PANTHOR_VM_CREATE: {
		struct drm_panthor_vm_create *a = (void *)data;
		if (p->vm || a->flags != 0 || a->user_va_range > PT_USER_VA_END) {
			return p->vm ? EBUSY : EINVAL;
		}
		p->vm = 1;
		a->id = 1;
		return 0;
	}
	case DRM_IOCTL_PANTHOR_VM_DESTROY:
		if (((struct drm_panthor_vm_destroy *)(void *)data)->id != 1 || !p->vm) {
			return EINVAL;
		}
		p->vm = 0;
		return 0;
	case DRM_IOCTL_PANTHOR_VM_GET_STATE: {
		struct drm_panthor_vm_get_state *a = (void *)data;
		if (a->vm_id != 1 || !p->vm) {
			return EINVAL;
		}
		a->state = 0;
		return 0;
	}
	case DRM_IOCTL_PANTHOR_VM_BIND:
		return pt_vm_bind(c, (void *)data);
	case DRM_IOCTL_PANTHOR_BO_MMAP_OFFSET: {
		struct drm_panthor_bo_mmap_offset *a = (void *)data;
		struct pt_bo *bo = pt_bo_of(p, a->handle);
		if (bo == NULL || bo->import) {
			return EINVAL;
		}
		a->offset = (uint64_t)a->handle << PT_BO_MMAP_SHIFT;
		return 0;
	}
	case DRM_IOCTL_PANTHOR_BO_QUERY_INFO: {
		struct drm_panthor_bo_query_info *a = (void *)data;
		struct pt_bo *bo = pt_bo_of(p, a->handle);
		if (bo == NULL) {
			return EINVAL;
		}
		a->extra_flags = 0;
		a->create_flags = bo->flags;
		return 0;
	}
	case DRM_IOCTL_PANTHOR_BO_SET_LABEL:
		return 0;
	case DRM_IOCTL_PANTHOR_SET_USER_MMIO_OFFSET:
		return 0;
	case DRM_IOCTL_PANTHOR_BO_SYNC:
		return 0;
	case DRM_IOCTL_GEM_CLOSE: {
		uint32_t h = ((struct drm_gem_close *)(void *)data)->handle;
		struct pt_bo *bo = pt_bo_of(p, h);
		if (bo == NULL) {
			return EINVAL;
		}
		p->bo[h - 1] = NULL;
		pt_bo_put(bo);
		return 0;
	}
	case DRM_IOCTL_PANTHOR_GROUP_CREATE:
		return pt_group_create(c, (void *)data);
	case DRM_IOCTL_PANTHOR_GROUP_DESTROY: {
		struct kb_group *gr = pt_group_of(c, ((struct drm_panthor_group_destroy *)(void *)data)->group_handle);
		if (gr == NULL) {
			return EINVAL;
		}
		pt_group_free(c, gr);
		group_free(gr);
		return 0;
	}
	case DRM_IOCTL_PANTHOR_GROUP_SUBMIT:
		return pt_group_submit(c, (void *)data);
	case DRM_IOCTL_PANTHOR_GROUP_GET_STATE: {
		struct drm_panthor_group_get_state *a = (void *)data;
		struct kb_group *gr = pt_group_of(c, a->group_handle);
		if (gr == NULL) {
			return EINVAL;
		}
		a->state = gr->fatal ? DRM_PANTHOR_GROUP_STATE_FATAL_FAULT : 0;
		a->fatal_queues = gr->fatal_queues;
		return 0;
	}
	case DRM_IOCTL_PANTHOR_TILER_HEAP_CREATE: {
		struct drm_panthor_tiler_heap_create *a = (void *)data;
		uint64_t va, first;
		int r;
		if (a->vm_id != 1 || !p->vm) {
			return EINVAL;
		}
		r = heap_init(c, a->chunk_size, a->initial_chunk_count, a->max_chunks, &va, &first);
		if (r) {
			return r;
		}
		for (uint32_t i = 0; i < KB_MAX_HEAPS; i++) {
			if (c->heap[i].heap_va == va) {
				a->handle = i + 1;
			}
		}
		a->tiler_heap_ctx_gpu_va = va;
		a->first_heap_chunk_gpu_va = first;
		return 0;
	}
	case DRM_IOCTL_PANTHOR_TILER_HEAP_DESTROY: {
		uint32_t h = ((struct drm_panthor_tiler_heap_destroy *)(void *)data)->handle;
		if (h == 0 || h > KB_MAX_HEAPS || c->heap[h - 1].heap_va <= 1) {
			return EINVAL;
		}
		return heap_term(c, c->heap[h - 1].heap_va);
	}
	case DRM_IOCTL_SYNCOBJ_CREATE: {
		struct drm_syncobj_create *a = (void *)data;
		struct pt_syncobj *s;
		if (a->flags & ~DRM_SYNCOBJ_CREATE_SIGNALED) {
			return EINVAL;
		}
		s = kalloc_type(struct pt_syncobj, Z_WAITOK | Z_ZERO);
		s->bin_valid = (a->flags & DRM_SYNCOBJ_CREATE_SIGNALED) != 0;
		a->handle = pt_handle_new((void ***)&p->so, &p->nso, s);
		if (a->handle == 0) {
			kfree_type(struct pt_syncobj, s);
			return ENOMEM;
		}
		return 0;
	}
	case DRM_IOCTL_SYNCOBJ_DESTROY: {
		uint32_t h = ((struct drm_syncobj_destroy *)(void *)data)->handle;
		struct pt_syncobj *s = pt_so_of(p, h);
		if (s == NULL) {
			return EINVAL;
		}
		p->so[h - 1] = NULL;
		pt_so_free(s);
		return 0;
	}
	case DRM_IOCTL_SYNCOBJ_TRANSFER: {
		struct drm_syncobj_transfer *a = (void *)data;
		struct pt_syncobj *d = pt_so_of(p, a->dst_handle);
		struct pt_fence *f;
		int r;
		if (d == NULL) {
			return ENOENT;
		}
		r = pt_sync_fence(p, a->src_handle, a->src_point, &f);
		if (r) {
			return r;
		}
		if (a->dst_point == 0) {
			pt_bin_set(d, f);
		} else {
			pt_tl_add(d, a->dst_point, f);
		}
		pt_fence_put(f);
		thread_wakeup((event_t)&pt_wake);
		return 0;
	}
	default:
		return ENOTTY;
	}
}

static int
pt_ioctl(struct kb_ctx *c, u_long cmd, caddr_t data)
{
	int r;

	switch (cmd) {
	case DRM_IOCTL_VERSION:
		return pt_version((void *)data);
	case DRM_IOCTL_PANTHOR_BO_CREATE:
		return pt_bo_create(c, (void *)data);
	case PT_HAKIOS_IMPORT:
		return pt_import(c, (void *)data);
	case PT_HAKIOS_MMAP:
		return pt_mmap(c, (void *)data);
	case PT_HAKIOS_MUNMAP:
		r = pt_munmap(c, ((struct pt_hakios_munmap *)(void *)data)->address);
		pt_reap();
		return r;
	case DRM_IOCTL_SYNCOBJ_WAIT: {
		struct drm_syncobj_wait *a = (void *)data;
		return pt_syncobj_wait(c, a->handles, 0, a->count_handles, a->timeout_nsec, a->flags, &a->first_signaled);
	}
	case DRM_IOCTL_SYNCOBJ_TIMELINE_WAIT: {
		struct drm_syncobj_timeline_wait *a = (void *)data;
		return pt_syncobj_wait(c, a->handles, a->points, a->count_handles, a->timeout_nsec, a->flags,
		           &a->first_signaled);
	}
	case DRM_IOCTL_SYNCOBJ_RESET:
	case DRM_IOCTL_SYNCOBJ_SIGNAL: {
		struct drm_syncobj_array *a = (void *)data;
		return pt_syncobj_many(c, cmd, a->handles, 0, a->count_handles, 0);
	}
	case DRM_IOCTL_SYNCOBJ_TIMELINE_SIGNAL:
	case DRM_IOCTL_SYNCOBJ_QUERY: {
		struct drm_syncobj_timeline_array *a = (void *)data;
		return pt_syncobj_many(c, cmd, a->handles, a->points, a->count_handles, a->flags);
	}
	case DRM_IOCTL_SYNCOBJ_HANDLE_TO_FD:
	case DRM_IOCTL_SYNCOBJ_FD_TO_HANDLE:
		return ENOTSUP;
	default:
		break;
	}
	lck_mtx_lock(kb.lock);
	r = pt_ioctl_locked(c, cmd, data);
	lck_mtx_unlock(kb.lock);
	pt_reap();
	return r;
}

/* a context becomes panthor's (kb.lock held) */
static int
pt_open_locked(struct kb_ctx *c)
{
	c->pt = kalloc_type(struct pt_ctx, Z_WAITOK | Z_ZERO);
	if (c->pt == NULL) {
		return ENOMEM;
	}
	c->kzone_next = PT_KZONE_VA;
	c->checked = 1;
	printf("zpanthor: %s[%d]: context %d is panthor's\n", c->name, c->pid, c->minor);
	return 0;
}

/* the context's panthor state goes (kb.lock held; before its groups are freed) */
static void
pt_close_locked(struct kb_ctx *c)
{
	struct pt_ctx *p = c->pt;

	if (p == NULL) {
		return;
	}
	for (uint32_t h = 0; h < KB_CTX_GROUPS; h++) {
		if (c->grp[h] != NULL) {
			pt_group_free(c, c->grp[h]);
		}
	}
	while (p->binds != NULL) {
		struct pt_bind *b = p->binds;
		p->binds = b->next;
		b->f->done = 1;
		pt_fence_put(b->f);
		pt_waits_free(b->wait, b->nwait, b->nwait);
		pt_bo_put(b->bo);
		kfree_type(struct pt_bind, b);
	}
	while (p->maps != NULL) {
		struct pt_map *m = p->maps;
		p->maps = m->next;
		pt_bo_put(m->bo);
		kfree_type(struct pt_map, m);
	}
	for (uint32_t i = 0; i < p->nbo; i++) {
		if (p->bo[i] != NULL) {
			pt_bo_put(p->bo[i]);
		}
	}
	for (uint32_t i = 0; i < p->nso; i++) {
		if (p->so[i] != NULL) {
			pt_so_free(p->so[i]);
		}
	}
	if (p->nbo) {
		kfree_type(void *, p->nbo, p->bo);
	}
	if (p->nso) {
		kfree_type(void *, p->nso, p->so);
	}
	printf("zpanthor: %s[%d]: closed (%llu jobs, %llu waited for others)\n", c->name, c->pid, p->n_submit, p->n_deferred);
	kfree_type(struct pt_ctx, p);
	c->pt = NULL;
	thread_wakeup((event_t)&pt_wake);
}

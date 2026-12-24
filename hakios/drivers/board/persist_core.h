/*
 * persist_core.h: the small files of one directory of Google's "persist" partition, read only (F2FS or ext4 with 4 KB blocks,
 * Google mounts it as either). The phone's factory calibration of its sensors lies there (zuma_usf.c). No kernel call in here:
 * tools/check/persist.c runs it on a PC over an image.
 * Left out: F2FS' data written after its last checkpoint and not in it yet (calibration is years old), compression, encryption.
 */
#ifndef PERSIST_CORE_H
#define PERSIST_CORE_H

#define PC_BLOCK        4096u
#define PC_FILE_MAX     8192u           /* a longer file is left out */

struct pc {
	int (*read)(uint64_t block, uint8_t *to);       /* one block; 0: read */
	void (*file)(const char *name, const uint8_t *text, uint32_t bytes);
	uint32_t blocks;                                /* of the partition */
	uint32_t files;
	/* F2FS */
	uint32_t nat, nat_blocks, bitmap_bytes, entries;
	uint8_t bitmap[PC_BLOCK], journal[PC_BLOCK];    /* journal: { node, version, inode, block } of 13 bytes each */
	/* ext4 */
	uint32_t per_group, inode_bytes, group_bytes, first;
	uint8_t node[PC_BLOCK], dir[PC_BLOCK], entry[PC_BLOCK], work[PC_BLOCK], text[PC_FILE_MAX];
};

static inline uint32_t pc16(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8; }
static inline uint32_t pc32(const uint8_t *p) { return pc16(p) | pc16(p + 2) << 16; }

static int
pc_block(struct pc *c, uint64_t block, uint8_t *to)
{
	return block == 0 || block >= c->blocks ? -1 : c->read(block, to);
}

/* the path's next name; its length, 0 at the end */
static uint32_t
pc_name(const char **path, const char **name)
{
	uint32_t n = 0;

	while (**path == '/') {
		(*path)++;
	}
	*name = *path;
	for (; **path != 0 && **path != '/'; (*path)++) {
		n++;
	}
	return n;
}

static bool
pc_same(const uint8_t *a, const char *b, uint32_t n)
{
	for (uint32_t i = 0; i < n; i++) {
		if (a[i] != (uint8_t)b[i]) {
			return false;
		}
	}
	return true;
}

/* ".reg" at its end, and a name that fits */
static bool
pc_wanted(const uint8_t *name, uint32_t n, char out[64])
{
	if (n < 5 || n > 63 || !pc_same(name + n - 4, ".reg", 4)) {
		return false;
	}
	for (uint32_t i = 0; i < n; i++) {
		out[i] = (char)name[i];
	}
	out[n] = 0;
	return true;
}

/* ---- F2FS ---- */

static int
f2_node(struct pc *c, uint32_t id, uint8_t *to)
{
	const uint32_t b = id / 455;
	uint32_t at = 0;

	for (uint32_t i = 0; i < c->entries && at == 0; i++) {
		if (pc32(c->journal + 13 * i) == id) {
			at = pc32(c->journal + 13 * i + 9);
		}
	}
	if (at == 0) {
		uint32_t where = c->nat + (b / 512) * 1024 + b % 512;

		if (id == 0 || b / 8 >= c->bitmap_bytes || b / 512 * 1024 + 1024 > c->nat_blocks) {
			return -1;
		}
		if (c->bitmap[b / 8] & 0x80 >> (b % 8)) {
			where += 512;
		}
		if (pc_block(c, where, c->work) != 0) {
			return -1;
		}
		at = pc32(c->work + 9 * (id % 455) + 5);
	}
	/* (a node says at its end which it is) */
	return at + 1 < 2 || pc_block(c, at, to) != 0 || pc32(to + PC_BLOCK - 24) != id ? -1 : 0;
}

/* where an inode's own words begin, and how many of them are its own to use */
static bool
f2_words(const uint8_t *i, uint32_t *from, uint32_t *count)
{
	const uint32_t flags = i[3], extra = flags & 0x20 ? pc16(i + 360) : 0, attr = !(flags & 1) ? 0 :
	    extra >= 4 && pc16(i + 362) != 0 ? pc16(i + 362) : 50;

	if (extra % 4 != 0 || extra / 4 + attr >= 900 || (i[2] & 0x04) != 0) {
		return false;                   /* (encrypted) */
	}
	*from = 360 + extra;
	*count = 923 - extra / 4 - attr;
	return true;
}

/* the entries of one table: a bit each, 11 bytes each, 8 bytes of name each. PATH's: its inode; else each wanted file's to FILE */
static uint32_t
f2_table(struct pc *c, const uint8_t *bits, const uint8_t *e, const uint8_t *names, uint32_t n, const char *want, uint32_t want_n);

static void
f2_file(struct pc *c, const uint8_t *name, uint32_t name_n, uint32_t id)
{
	uint32_t from, count, size;
	const uint8_t *i = c->entry;
	char as[64];

	if (!pc_wanted(name, name_n, as) || f2_node(c, id, c->entry) != 0 || (pc16(i) & 0xf000) != 0x8000 || !f2_words(i, &from, &count) ||
	    pc32(i + 20) != 0 || (size = pc32(i + 16)) == 0 || size > PC_FILE_MAX) {
		return;
	}
	if (i[3] & 2) {
		if (size > 4 * count - 4) {
			return;
		}
		for (uint32_t k = 0; k < size; k++) {
			c->text[k] = i[from + 4 + k];
		}
	} else {
		for (uint32_t k = 0; k * PC_BLOCK < size; k++) {
			if (pc_block(c, pc32(i + from + 4 * k), c->text + k * PC_BLOCK) != 0) {
				return;
			}
		}
	}
	c->files++;
	c->file(as, c->text, size);
}

static uint32_t
f2_table(struct pc *c, const uint8_t *bits, const uint8_t *e, const uint8_t *names, uint32_t n, const char *want, uint32_t want_n)
{
	for (uint32_t k = 0; k < n;) {
		const uint8_t *d = e + 11 * k;
		const uint32_t len = pc16(d + 8);

		if (!(bits[k / 8] & 1 << (k % 8)) || len == 0 || len > 8 * (n - k)) {
			k++;
			continue;
		}
		if (want == NULL) {
			f2_file(c, names + 8 * k, len, pc32(d + 4));
		} else if (len == want_n && pc_same(names + 8 * k, want, len)) {
			return pc32(d + 4);
		}
		k += (len + 7) / 8;
	}
	return 0;
}

/* the directory in c->node: WANT's inode, or with none each file */
static uint32_t
f2_dir(struct pc *c, const char *want, uint32_t want_n)
{
	uint32_t from, count, found = 0;
	const uint8_t *i = c->node;

	if ((pc16(i) & 0xf000) != 0x4000 || !f2_words(i, &from, &count)) {
		return 0;
	}
	if (i[3] & 4) {
		const uint32_t room = 4 * count - 4, n = room * 8 / 153, names = room - 8 * n, e = names - 11 * n;

		return f2_table(c, i + from + 4, i + from + 4 + e, i + from + 4 + names, n, want, want_n);
	}
	for (uint32_t k = 0; k < count && found == 0; k++) {
		const uint32_t at = pc32(i + from + 4 * k);

		if (at + 1 >= 2 && pc_block(c, at, c->dir) == 0) {
			found = f2_table(c, c->dir, c->dir + 30, c->dir + 2384, 214, want, want_n);
		}
	}
	return found;
}

/* a checkpoint's version, 0: not a whole one (its first and last block say the same) */
static uint64_t
f2_checkpoint(struct pc *c, uint32_t at)
{
	uint64_t v;

	if (pc_block(c, at, c->node) != 0) {
		return 0;
	}
	v = pc32(c->node) | (uint64_t)pc32(c->node + 4) << 32;
	const uint32_t n = pc32(c->node + 136);

	if (n < 2 || n > 512 || pc_block(c, at + n - 1, c->dir) != 0 || (pc32(c->dir) | (uint64_t)pc32(c->dir + 4) << 32) != v) {
		return 0;
	}
	return v;
}

static int
f2_open(struct pc *c)
{
	const uint8_t *s = c->work + 1024, *p = c->node;
	const uint32_t cp = pc32(s + 76), payload = pc32(s + 1668);

	if (pc32(s + 16) != 12 || pc32(s + 20) != 9) {
		return -2;
	}
	c->nat = pc32(s + 84);
	c->nat_blocks = pc32(s + 60) * 512;
	const uint64_t a = f2_checkpoint(c, cp), b = f2_checkpoint(c, cp + 512);
	const uint32_t at = b > a ? cp + 512 : cp;

	if ((a == 0 && b == 0) || f2_checkpoint(c, at) == 0) {
		return -3;
	}
	const uint32_t flags = pc32(p + 132), total = pc32(p + 136), sum = pc32(p + 140), nat = pc32(p + 160);
	const uint32_t from = 192 + (flags & 0x400 ? 4 : payload != 0 ? 0 : pc32(p + 156));

	if (nat > PC_BLOCK || from > PC_BLOCK || from + nat > PC_BLOCK) {
		return -4;
	}
	c->bitmap_bytes = nat;
	for (uint32_t i = 0; i < nat; i++) {
		c->bitmap[i] = p[from + i];
	}
	/* the newest places are in the checkpoint: packed together, or behind the summary of the hot data */
	const uint32_t hot = flags & 4 ? sum : total - (flags & 1 ? 7 : 4), off = flags & 4 ? 0 : 3584;

	if (hot >= total || pc_block(c, at + hot, c->dir) != 0 || pc16(c->dir + off) > 38) {
		return -5;
	}
	c->entries = pc16(c->dir + off);
	for (uint32_t i = 0; i < 13 * c->entries; i++) {
		c->journal[i] = c->dir[off + 2 + i];
	}
	return f2_node(c, pc32(s + 96), c->node) != 0 ? -6 : 0;
}

/* ---- ext4 ---- */

static int
e4_inode(struct pc *c, uint32_t id, uint8_t *to)
{
	const uint32_t g = (id - 1) / c->per_group, i = (id - 1) % c->per_group, d = g * c->group_bytes, at = i * c->inode_bytes;

	if (id == 0 || pc_block(c, 1 + d / PC_BLOCK, c->work) != 0) {
		return -1;
	}
	const uint32_t table = pc32(c->work + d % PC_BLOCK + 8);

	if (pc_block(c, (uint64_t)table + at / PC_BLOCK, c->work) != 0) {
		return -1;
	}
	for (uint32_t k = 0; k < c->inode_bytes; k++) {
		to[k] = c->work[at % PC_BLOCK + k];
	}
	return 0;
}

/* block K of the file whose inode is I (extents, no deeper than one block of them), into TO */
static int
e4_read(struct pc *c, const uint8_t *i, uint32_t k, uint8_t *to)
{
	const uint8_t *n = i + 40;
	uint32_t room = 4;

	if (!(pc32(i + 32) & 0x80000)) {
		return -1;
	}
	for (int depth = 0; depth < 3; depth++) {
		const uint32_t count = pc16(n + 2);
		uint32_t next = 0;

		if (pc16(n) != 0xf30a || count > room) {
			return -1;
		}
		for (uint32_t e = 0; e < count; e++) {
			const uint8_t *x = n + 12 + 12 * e;

			if (pc16(n + 6) != 0) {
				next = pc32(x) <= k ? pc32(x + 4) : next;
			} else if (k >= pc32(x) && k - pc32(x) < pc16(x + 4) && pc16(x + 4) <= 32768 && pc16(x + 6) == 0) {
				return pc_block(c, (uint64_t)pc32(x + 8) + k - pc32(x), to);
			}
		}
		if (next == 0 || pc_block(c, next, c->work) != 0) {
			return -1;
		}
		n = c->work;
		room = 340;
	}
	return -1;
}

static void
e4_file(struct pc *c, const uint8_t *name, uint32_t name_n, uint32_t id)
{
	const uint8_t *i = c->entry;
	uint32_t size;
	char as[64];

	if (!pc_wanted(name, name_n, as) || e4_inode(c, id, c->entry) != 0 || (pc16(i) & 0xf000) != 0x8000 || pc32(i + 108) != 0 ||
	    (size = pc32(i + 4)) == 0 || size > PC_FILE_MAX) {
		return;
	}
	for (uint32_t k = 0; k * PC_BLOCK < size; k++) {
		if (e4_read(c, i, k, c->text + k * PC_BLOCK) != 0) {
			return;
		}
	}
	c->files++;
	c->file(as, c->text, size);
}

static uint32_t
e4_dir(struct pc *c, const char *want, uint32_t want_n)
{
	const uint32_t size = pc32(c->node + 4);

	if ((pc16(c->node) & 0xf000) != 0x4000) {
		return 0;
	}
	for (uint32_t k = 0; k < size / PC_BLOCK && k < 256; k++) {
		if (e4_read(c, c->node, k, c->dir) != 0) {
			continue;
		}
		for (uint32_t p = 0; p + 8 <= PC_BLOCK;) {
			const uint8_t *d = c->dir + p;
			const uint32_t id = pc32(d), step = pc16(d + 4), len = d[6];

			if (step < 8 || step > PC_BLOCK - p || len + 8 > step) {
				break;
			}
			if (id != 0 && want == NULL) {
				e4_file(c, d + 8, len, id);
			} else if (id != 0 && len == want_n && pc_same(d + 8, want, len)) {
				return id;
			}
			p += step;
		}
	}
	return 0;
}

static int
e4_open(struct pc *c)
{
	const uint8_t *s = c->work + 1024;
	const uint32_t need = pc32(s + 96);

	c->per_group = pc32(s + 40);
	c->inode_bytes = pc16(s + 88);
	c->group_bytes = need & 0x80 ? pc16(s + 254) : 32;
	if (pc32(s + 24) != 2 || c->per_group == 0 || c->inode_bytes < 128 || c->inode_bytes > 1024 || PC_BLOCK % c->inode_bytes != 0 ||
	    c->group_bytes < 32 || c->group_bytes > 64 || PC_BLOCK % c->group_bytes != 0 || (need & 0x10) != 0) {
		return -12;
	}
	return e4_inode(c, 2, c->node) != 0 ? -13 : 0;
}

/* Each *.reg file of the directory PATH to c->file. 0: the directory was there */
static int
persist_files(struct pc *c, const char *path)
{
	const char *name;
	uint32_t n, id;
	int e;
	bool f2;

	if (c->read(0, c->work) != 0) {
		return -1;
	}
	f2 = pc32(c->work + 1024) == 0xf2f52010;
	if (!f2 && pc16(c->work + 1024 + 56) != 0xef53) {
		return -11;
	}
	if ((e = f2 ? f2_open(c) : e4_open(c)) != 0) {
		return e;
	}
	while ((n = pc_name(&path, &name)) != 0) {
		id = f2 ? f2_dir(c, name, n) : e4_dir(c, name, n);
		if (id == 0 || (f2 ? f2_node(c, id, c->node) : e4_inode(c, id, c->node)) != 0) {
			return -20;
		}
	}
	(void)(f2 ? f2_dir(c, NULL, 0) : e4_dir(c, NULL, 0));
	return 0;
}
#endif

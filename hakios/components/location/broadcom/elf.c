/*
 * A loader for Android arm64 ELF programs and libraries on Darwin, just enough for Broadcom's GNSS software
 * (hgnss.c). The segments are copied into anonymous memory, the symbols are looked for in our table (bionic.c) and then
 * in the libraries loaded before, and the thread register is changed in the code: Android's is TPIDR_EL0, which XNU keeps
 * for itself, Darwin's is TPIDRRO_EL0. What the code reads through it is the stack guard at +0x28 (one of Darwin's own
 * slots, which does not change during a call) and, through R_AARCH64_TLSDESC, thread-local variables, which get a block
 * of their own.
 */
#include "elf64.h"
#include <errno.h>
#include <fcntl.h>
#include <libkern/OSCacheControl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "hgnss.h"

#define PAGE            0x4000ull
#define MOST_IMAGES     4

static struct image images[MOST_IMAGES];
static int image_count;

/* ---- a name nobody provides: said when it is called, not before ---- */
struct thunk { uint32_t code[4]; uint64_t name, target; };
static struct thunk *thunks;
static int thunk_count;

__attribute__((noreturn)) static void
missing(const char *name)
{
	say("call of %s, which is not provided\n", name);
	abort();
}

static uint64_t
thunk_for(const char *name)
{
	if (thunks == NULL) {
		thunks = mmap(NULL, 4 * PAGE, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
	}
	struct thunk *t = &thunks[thunk_count++];
	t->code[0] = 0x58000080;        /* ldr x0, name */
	t->code[1] = 0x580000b0;        /* ldr x16, target */
	t->code[2] = 0xd61f0200;        /* br x16 */
	t->name = (uint64_t)name;
	t->target = (uint64_t)&missing;
	return (uint64_t)t;
}

void
elf_finish(void)
{
	if (thunks != NULL) {
		sys_icache_invalidate(thunks, 4 * PAGE);
		mprotect(thunks, 4 * PAGE, PROT_READ | PROT_EXEC);
	}
}

/* ---- thread-local variables ---- */
static pthread_key_t tls_keys[MOST_IMAGES];

__attribute__((used)) uint64_t
hgnss_tls_address(uint64_t *descriptor)
{
	struct image *m = &images[descriptor[1] >> 32];
	uint8_t *block = pthread_getspecific(tls_keys[m - images]);

	if (block == NULL) {
		if (posix_memalign((void **)&block, 64, m->tls_size + 64) != 0) {
			abort();
		}
		bzero(block, m->tls_size + 64);
		memcpy(block, (void *)(m->base + m->tls_image), m->tls_file);
		pthread_setspecific(tls_keys[m - images], block);
	}
	uint64_t tp;
	__asm__("mrs %0, TPIDRRO_EL0" : "=r"(tp));
	return (uint64_t)block + (uint32_t)descriptor[1] - tp;
}

/* called as a TLS descriptor's resolver: x0 in and out, every other register kept */
__attribute__((naked)) static void
tls_resolver(void)
{
	__asm__(
	    "stp x29, x30, [sp, #-16]!\n mov x29, sp\n sub sp, sp, #656\n"
	    "stp x1, x2, [sp]\n stp x3, x4, [sp, #16]\n stp x5, x6, [sp, #32]\n stp x7, x8, [sp, #48]\n"
	    "stp x9, x10, [sp, #64]\n stp x11, x12, [sp, #80]\n stp x13, x14, [sp, #96]\n stp x15, x16, [sp, #112]\n str x17, [sp, #128]\n"
	    "stp q0, q1, [sp, #144]\n stp q2, q3, [sp, #176]\n stp q4, q5, [sp, #208]\n stp q6, q7, [sp, #240]\n"
	    "stp q16, q17, [sp, #272]\n stp q18, q19, [sp, #304]\n stp q20, q21, [sp, #336]\n stp q22, q23, [sp, #368]\n"
	    "stp q24, q25, [sp, #400]\n stp q26, q27, [sp, #432]\n stp q28, q29, [sp, #464]\n stp q30, q31, [sp, #496]\n"
	    "bl _hgnss_tls_address\n"
	    "ldp x1, x2, [sp]\n ldp x3, x4, [sp, #16]\n ldp x5, x6, [sp, #32]\n ldp x7, x8, [sp, #48]\n"
	    "ldp x9, x10, [sp, #64]\n ldp x11, x12, [sp, #80]\n ldp x13, x14, [sp, #96]\n ldp x15, x16, [sp, #112]\n ldr x17, [sp, #128]\n"
	    "ldp q0, q1, [sp, #144]\n ldp q2, q3, [sp, #176]\n ldp q4, q5, [sp, #208]\n ldp q6, q7, [sp, #240]\n"
	    "ldp q16, q17, [sp, #272]\n ldp q18, q19, [sp, #304]\n ldp q20, q21, [sp, #336]\n ldp q22, q23, [sp, #368]\n"
	    "ldp q24, q25, [sp, #400]\n ldp q26, q27, [sp, #432]\n ldp q28, q29, [sp, #464]\n ldp q30, q31, [sp, #496]\n"
	    "mov sp, x29\n ldp x29, x30, [sp], #16\n ret\n");
}

/* ---- symbols ---- */
uint64_t
elf_symbol(struct image *m, const char *name)
{
	for (uint32_t i = 1; i < m->symbol_count; i++) {
		const Elf64_Sym *s = &m->symbols[i];

		if (s->st_shndx != SHN_UNDEF && ELF64_ST_BIND(s->st_info) != STB_LOCAL && strcmp(m->strings + s->st_name, name) == 0) {
			return m->base + s->st_value;
		}
	}
	return 0;
}

static uint64_t
resolve(struct image *m, uint32_t index)
{
	const Elf64_Sym *s = &m->symbols[index];
	const char *name = m->strings + s->st_name;
	uint64_t address;

	if (index == 0) {
		return 0;
	}
	if ((address = (uint64_t)bionic_symbol(name)) != 0) {
		return address;         /* (malloc and free are ours for everybody) */
	}
	if (s->st_shndx != SHN_UNDEF) {
		return m->base + s->st_value;
	}
	for (int i = 0; i < image_count; i++) {
		if (&images[i] != m && (address = elf_symbol(&images[i], name)) != 0) {
			return address;
		}
	}
	if (ELF64_ST_BIND(s->st_info) == STB_WEAK) {
		return 0;
	}
	trace("%s wants %s: not provided\n", m->name, name);
	return thunk_for(name);
}

static int
relocate(struct image *m, uint64_t offset, uint64_t info, int64_t addend)
{
	uint64_t *where = (uint64_t *)(m->base + offset);

	switch (ELF64_R_TYPE(info)) {
	case 1027:      /* RELATIVE */
		*where = m->base + (uint64_t)addend;
		return 0;
	case 257:       /* ABS64 */
	case 1025:      /* GLOB_DAT */
	case 1026: {    /* JUMP_SLOT */
		uint64_t a = resolve(m, (uint32_t)ELF64_R_SYM(info));

		*where = a != 0 ? a + (uint64_t)addend : 0;
		return 0;
	}
	case 1031: {    /* TLSDESC */
		uint32_t symbol = (uint32_t)ELF64_R_SYM(info);
		uint64_t value = (symbol != 0 ? m->symbols[symbol].st_value : 0) + (uint64_t)addend;

		where[0] = (uint64_t)&tls_resolver;
		where[1] = ((uint64_t)(m - images) << 32) | (uint32_t)value;
		return 0;
	}
	default:
		say("%s: relocation type %llu at %#llx\n", m->name, (unsigned long long)ELF64_R_TYPE(info), offset);
		return -1;
	}
}

static int64_t
sleb(const uint8_t **p)
{
	int64_t v = 0;
	int shift = 0;
	uint8_t b;

	do {
		b = *(*p)++;
		v |= (int64_t)(b & 0x7f) << shift;
		shift += 7;
	} while (b & 0x80);
	return shift < 64 && (b & 0x40) ? v | -(1ll << shift) : v;
}

/* Android's packed relocations ("APS2") */
static int
packed(struct image *m, const uint8_t *p)
{
	if (memcmp(p, "APS2", 4) != 0) {
		return -1;
	}
	p += 4;
	int64_t left = sleb(&p), offset = sleb(&p), addend = 0;

	while (left > 0) {
		int64_t size = sleb(&p), flags = sleb(&p), offset_delta = 0, info = 0;

		if (flags & 2) {
			offset_delta = sleb(&p);
		}
		if (flags & 1) {
			info = sleb(&p);
		}
		if ((flags & 8) && (flags & 4)) {
			addend += sleb(&p);
		} else if (!(flags & 8)) {
			addend = 0;
		}
		for (int64_t i = 0; i < size; i++) {
			offset += (flags & 2) ? offset_delta : sleb(&p);
			if (!(flags & 1)) {
				info = sleb(&p);
			}
			if ((flags & 8) && !(flags & 4)) {
				addend += sleb(&p);
			}
			if (relocate(m, (uint64_t)offset, (uint64_t)info, (flags & 8) ? addend : 0) != 0) {
				return -1;
			}
		}
		left -= size;
	}
	return 0;
}

struct image *
elf_load(const char *path)
{
	int fd = open(path, O_RDONLY);
	struct stat st;

	if (fd < 0 || fstat(fd, &st) != 0 || image_count == MOST_IMAGES) {
		say("%s: %s\n", path, strerror(errno));
		return NULL;
	}
	const uint8_t *file = mmap(NULL, (size_t)st.st_size, PROT_READ, MAP_PRIVATE, fd, 0);
	close(fd);
	const Elf64_Ehdr *eh = (const void *)file;
	if (file == MAP_FAILED || memcmp(eh->e_ident, "\177ELF\2\1", 6) != 0 || eh->e_machine != 183) {
		say("%s: not an arm64 ELF file\n", path);
		return NULL;
	}
	const Elf64_Phdr *ph = (const void *)(file + eh->e_phoff);
	struct image *m = &images[image_count];
	uint64_t top = 0;
	const Elf64_Dyn *dynamic = NULL;

	m->name = strrchr(path, '/') ? strdup(strrchr(path, '/') + 1) : strdup(path);
	for (int i = 0; i < eh->e_phnum; i++) {
		if (ph[i].p_type == PT_LOAD && ph[i].p_vaddr + ph[i].p_memsz > top) {
			top = ph[i].p_vaddr + ph[i].p_memsz;
		}
	}
	top = (top + PAGE - 1) & ~(PAGE - 1);
	m->base = (uint64_t)mmap(NULL, top, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
	m->size = top;
	for (int i = 0; i < eh->e_phnum; i++) {
		if (ph[i].p_type == PT_LOAD) {
			memcpy((void *)(m->base + ph[i].p_vaddr), file + ph[i].p_offset, ph[i].p_filesz);
		} else if (ph[i].p_type == PT_DYNAMIC) {
			dynamic = (const void *)(m->base + ph[i].p_vaddr);
		} else if (ph[i].p_type == PT_TLS) {
			m->tls_image = ph[i].p_vaddr;
			m->tls_file = ph[i].p_filesz;
			m->tls_size = ph[i].p_memsz;
			pthread_key_create(&tls_keys[image_count], free);
		}
	}
	image_count++;

	uint64_t rela = 0, rela_size = 0, relr = 0, relr_size = 0, jump = 0, jump_size = 0, android = 0, gnu_hash = 0, hash = 0;
	for (const Elf64_Dyn *d = dynamic; d != NULL && d->d_tag != DT_NULL; d++) {
		uint64_t v = d->d_un.d_val;

		switch (d->d_tag) {
		case DT_SYMTAB: m->symbols = (const void *)(m->base + v); break;
		case DT_STRTAB: m->strings = (const void *)(m->base + v); break;
		case DT_RELA: rela = v; break;
		case DT_RELASZ: rela_size = v; break;
		case DT_JMPREL: jump = v; break;
		case DT_PLTRELSZ: jump_size = v; break;
		case DT_INIT_ARRAY: m->init = (const void *)(m->base + v); break;
		case DT_INIT_ARRAYSZ: m->init_count = v / 8; break;
		case DT_HASH: hash = v; break;
		case 0x6ffffef5: gnu_hash = v; break;
		case 0x24: case 0x6fffe000: relr = v; break;
		case 0x23: case 0x6fffe001: relr_size = v; break;
		case 0x60000011: android = v; break;
		}
	}
	/* how many symbols: up to the string table when it follows, as the linker lays them out; else by the hash */
	if (hash != 0) {
		m->symbol_count = ((const uint32_t *)(m->base + hash))[1];
	} else if (gnu_hash != 0) {
		const uint32_t *h = (const void *)(m->base + gnu_hash);
		const uint32_t *buckets = h + 4 + h[2] * 2, *chain = buckets + h[0];
		uint32_t last = 0;

		for (uint32_t i = 0; i < h[0]; i++) {
			last = buckets[i] > last ? buckets[i] : last;
		}
		if (last >= h[1]) {
			while (!(chain[last - h[1]] & 1)) {
				last++;
			}
			last++;
		} else {
			last = h[1];
		}
		m->symbol_count = last;
	}
	uint64_t *where = NULL;
	for (uint64_t i = 0; i < relr_size / 8; i++) {
		uint64_t e = ((const uint64_t *)(m->base + relr))[i];

		if (!(e & 1)) {
			where = (uint64_t *)(m->base + e);
			*where++ += m->base;
		} else {
			for (int b = 0; b < 63; b++) {
				if ((e >> (b + 1)) & 1) {
					where[b] += m->base;
				}
			}
			where += 63;
		}
	}
	if (android != 0 && packed(m, (const void *)(m->base + android)) != 0) {
		say("%s: its packed relocations are not understood\n", path);
		return NULL;
	}
	for (int k = 0; k < 2; k++) {
		const Elf64_Rela *r = (const void *)(m->base + (k ? jump : rela));

		for (uint64_t i = 0; i < (k ? jump_size : rela_size) / sizeof(*r); i++) {
			if (relocate(m, r[i].r_offset, r[i].r_info, r[i].r_addend) != 0) {
				return NULL;
			}
		}
	}
	unsigned changed = 0;
	for (int i = 0; i < eh->e_phnum; i++) {
		if (ph[i].p_type == PT_LOAD && (ph[i].p_flags & PF_X)) {
			uint32_t *code = (uint32_t *)(m->base + ph[i].p_vaddr);
			uint64_t from = (uint64_t)code & ~(PAGE - 1), to = ((uint64_t)code + ph[i].p_memsz + PAGE - 1) & ~(PAGE - 1);

			for (uint64_t k = 0; k < ph[i].p_filesz / 4; k++) {
				if ((code[k] & ~31u) == 0xd53bd040) {   /* mrs x, TPIDR_EL0 */
					code[k] |= 0x20;                /* TPIDRRO_EL0 */
					changed++;
				}
			}
			sys_icache_invalidate((void *)from, to - from);
			if (mprotect((void *)from, to - from, PROT_READ | PROT_EXEC) != 0) {
				say("%s: its code may not run: %s\n", path, strerror(errno));
				return NULL;
			}
		}
	}
	m->entry = eh->e_entry != 0 ? m->base + eh->e_entry : 0;
	munmap((void *)(uintptr_t)file, (size_t)st.st_size);
	trace("%s at %#llx, %u symbols, %u reads of the thread register changed\n", m->name, m->base, m->symbol_count, changed);
	return m;
}

void
elf_start(struct image *m)
{
	for (uint64_t i = 0; i < m->init_count; i++) {
		if (m->init[i] != NULL && m->init[i] != (void (*)(int, char **, char **)) -1) {
			m->init[i](0, NULL, NULL);
		}
	}
}

/* where an address is, for a crash's report */
const char *
elf_where(uint64_t address, uint64_t *offset)
{
	for (int i = 0; i < image_count; i++) {
		if (address - images[i].base < images[i].size) {
			*offset = address - images[i].base;
			return images[i].name;
		}
	}
	return NULL;
}

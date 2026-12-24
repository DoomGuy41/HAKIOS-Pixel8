/* hgnss: Broadcom's Android GNSS software on Darwin. elf.c loads it, bionic.c is its libc, hgnss.c the program. */
#ifndef HGNSS_H
#define HGNSS_H

#include <stdint.h>

struct image {
	const char *name;
	uint64_t base, size, entry;
	const struct elf64_sym *symbols;
	const char *strings;
	uint32_t symbol_count;
	void (**init)(int, char **, char **);
	uint64_t init_count;
	uint64_t tls_image, tls_file, tls_size;
};

struct image *elf_load(const char *path);
void elf_finish(void);
void elf_start(struct image *m);
uint64_t elf_symbol(struct image *m, const char *name);
const char *elf_where(uint64_t address, uint64_t *offset);

void *bionic_symbol(const char *name);

extern int tracing;                     /* HGNSS_TRACE=1 */
extern const char *root;                /* where /vendor and /data are kept */
extern int program_argc;
extern char **program_argv;
void say(const char *format, ...) __attribute__((format(printf, 1, 2)));
#define trace(...) do { if (tracing) say(__VA_ARGS__); } while (0)

#endif

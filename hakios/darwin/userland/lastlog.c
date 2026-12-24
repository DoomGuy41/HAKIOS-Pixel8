/*
 * lastlog [-p]: how the last boot ended. The kernel's messages of the last boot stay in memory over a crash or a watchdog's reset;
 * this boot's kernel keeps a copy (kern.hakios.lastlog: struct { sig, start, size }, then the text). Run at each start (rc.jobs):
 * unless that boot ended in a restart or a shutdown somebody asked for, its last 256 KB go to /private/var/root/lastlog/TIME.txt
 * (the newest 8 kept). -p: the end is printed, whatever it was. (After a restart into fastboot there is none: that clears memory.)
 *
 * The front of the zone, SIZE bytes, is this boot's UEFI and loader; behind it is the last boot's kernel, then the bootloader's own log.
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

#define ZONE 0x200000
#define DIRECTORY "/private/var/root/lastlog"
#define KEPT 8

static int
newest_first(const void *a, const void *b)
{
	return strcmp(*(char *const *)b, *(char *const *)a);
}

int
main(int argc, char **argv)
{
	static uint8_t zone[ZONE];
	size_t size = sizeof(zone), from, end, begin, stop = 0, tagged = 0;
	const char *text = (const char *)zone + 12, *names[256];
	uint32_t header[3];
	double longest = 0;
	int print = argc > 1 && strcmp(argv[1], "-p") == 0, n = 0, fd;
	char path[128];
	DIR *d;

	if (sysctlbyname("kern.hakios.lastlog", zone, &size, NULL, 0) != 0) {
		printf("lastlog: %s\n", strerror(errno));
		return 1;
	}
	memcpy(header, zone, sizeof(header));
	size = sizeof(zone) - 12 - 0x1000;      /* (the last page: the kernel's crumbs) */
	if (header[0] != 0x43474244 || header[2] > size) {
		printf("lastlog: memory was cleared: nothing of the last boot\n");
		return 0;
	}
	from = header[2];
	for (end = size; end > from && text[end - 1] == 0; end--) {
	}
	/*
	 * The bootloader writes its own log right behind the last boot's: some hundred lines without this kernel's tags. The end is
	 * where the last such block begins (the text may have gone round behind it), or else after the last line with a tag.
	 */
	for (size_t i = from, last = 0, untagged = 0; i + 24 < end; i++) {
		if (text[i] != '\n') {
			continue;
		}
		if (memcmp(text + i + 1, "xnu: ", 5) == 0 || memcmp(text + i + 1, "ldr: ", 5) == 0) {
			last = i + 1;
			untagged = 0;
			tagged = last;
		} else if (++untagged == 40 && last != 0) {
			stop = last;
		}
	}
	if (stop == 0) {
		stop = tagged;
	}
	while (stop < end && text[stop] != '\n') {
		stop++;
	}
	end = stop > from ? stop + 1 : from;
	begin = end - from > 262144 ? end - 262144 : from;
	for (size_t i = begin; i + 24 < end; i++) {
		if (memcmp(text + i, "\nxnu: [", 7) == 0 || memcmp(text + i, "\nldr: [", 7) == 0) {
			longest = strtod(text + i + 7, NULL);
		}
	}
	if (end - begin < 1000 || longest == 0) {               /* (no line of this kernel: fastboot or Linux ran in between) */
		printf("lastlog: nothing of the last boot (%zu bytes)\n", end - begin);
		return 0;
	}
	if (print) {
		fwrite(text + begin, 1, end - begin, stdout);
		return 0;
	}
	for (size_t i = end - begin > 8192 ? end - 8192 : begin; i + 28 < end; i++) {
		if (memcmp(text + i, "hakios-reboot: SYSTEM_", 22) == 0) {
			printf("lastlog: the last boot ended as asked, at %.0f s\n", longest);
			return 0;
		}
	}
	mkdir(DIRECTORY, 0700);
	snprintf(path, sizeof(path), DIRECTORY "/%010ld.txt", (long)time(NULL));
	fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0600);
	if (fd < 0 || write(fd, text + begin, end - begin) != (ssize_t)(end - begin)) {
		printf("lastlog: %s: %s\n", path, strerror(errno));
		return 1;
	}
	close(fd);
	printf("lastlog: THE LAST BOOT DID NOT END AS ASKED (%.0f s): %s\n", longest, path);
	if ((d = opendir(DIRECTORY)) != NULL) {
		for (struct dirent *e; (e = readdir(d)) != NULL && n < 256;) {
			if (e->d_name[0] != '.') {
				names[n++] = strdup(e->d_name);
			}
		}
		closedir(d);
		qsort(names, (size_t)n, sizeof(names[0]), newest_first);
		for (int i = KEPT; i < n; i++) {
			snprintf(path, sizeof(path), DIRECTORY "/%s", names[i]);
			unlink(path);
		}
	}
	return 0;
}

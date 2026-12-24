/*
 * tweakset: says to the kernel which programs get the tweak loader (sysctl kern.exec_tweaks, bsd/kern/kern_exec.c).
 * Nothing in TweakInject: nothing, and no program carries it. Otherwise "apps" (every application) and the names the
 * tweaks' property lists give under Filter > Executables, for the daemons. rc.jobs runs it at boot, and dpkg after each
 * run (etc/dpkg/dpkg.cfg.d/hakios of the prefix: post-invoke), so a tweak is there at the program's next start.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dirent.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

#define TWEAKS "/private/var/jb/usr/lib/TweakInject"

/* programs a tweak must not get into: without them there is no way back in */
static const char *const never[] = { "launchd", "dropbear", "sh", "dpkg", "apt-get", "tweakset", "init", "trustd", "securityd" };

static char conf[2048] = "apps";

static void
add(const char *name)
{
	char word[200], line[2100];

	for (unsigned i = 0; i < sizeof(never) / sizeof(never[0]); i++) {
		if (strcmp(never[i], name) == 0) {
			return;
		}
	}
	snprintf(word, sizeof(word), " %s ", name);
	snprintf(line, sizeof(line), "%s ", conf);
	if (name[0] == 0 || strpbrk(name, " ;/") != NULL || strstr(line, word) != NULL ||
	    strlen(conf) + strlen(name) + 2 > sizeof(conf)) {
		return;
	}
	strlcat(conf, " ", sizeof(conf));
	strlcat(conf, name, sizeof(conf));
}

static void
executables_of(const char *path)
{
	static UInt8 bytes[65536];
	int fd = open(path, O_RDONLY);
	ssize_t n = fd >= 0 ? read(fd, bytes, sizeof(bytes)) : -1;
	CFDataRef data;
	CFTypeRef list, filter, names;

	if (fd >= 0) {
		close(fd);
	}
	if (n <= 0 || (data = CFDataCreate(NULL, bytes, n)) == NULL) {
		return;
	}
	list = CFPropertyListCreateWithData(NULL, data, kCFPropertyListImmutable, NULL, NULL);
	CFRelease(data);
	if (list == NULL || CFGetTypeID(list) != CFDictionaryGetTypeID() ||
	    (filter = CFDictionaryGetValue(list, CFSTR("Filter"))) == NULL || CFGetTypeID(filter) != CFDictionaryGetTypeID() ||
	    (names = CFDictionaryGetValue(filter, CFSTR("Executables"))) == NULL || CFGetTypeID(names) != CFArrayGetTypeID()) {
		return;
	}
	for (CFIndex i = 0; i < CFArrayGetCount(names); i++) {
		CFTypeRef one = CFArrayGetValueAtIndex(names, i);
		char name[180];

		if (CFGetTypeID(one) == CFStringGetTypeID() && CFStringGetCString(one, name, sizeof(name), kCFStringEncodingUTF8)) {
			add(name);
		}
	}
}

int
main(void)
{
	DIR *dir = opendir(TWEAKS);
	struct dirent *entry;
	int tweaks = 0, settings = 0;

	while (dir != NULL && (entry = readdir(dir)) != NULL) {
		size_t length = strlen(entry->d_name);
		char path[1200];

		if (strcmp(entry->d_name, "PreferenceLoader.plist") == 0) {
			settings = 1;           /* (for Settings alone, and on nearly every phone with tweaks) */
		} else if (length > 6 && strcmp(entry->d_name + length - 6, ".plist") == 0) {
			snprintf(path, sizeof(path), TWEAKS "/%s", entry->d_name);
			executables_of(path);
			tweaks++;
		}
	}
	if (tweaks == 0) {
		strlcpy(conf, settings ? "Preferences" : "", sizeof(conf));     /* no other program pays for looking */
	}
	if (sysctlbyname("kern.exec_tweaks", NULL, NULL, conf, strlen(conf) + 1) != 0) {
		perror("tweakset: kern.exec_tweaks");
		return 0;               /* (dpkg must not fail for this) */
	}
	return 0;
}

/*
 * sileo_setup: the package manager (Sileo on the rootless Procursus bootstrap, with ElleKit), put on the phone by the phone itself.
 *
 * A line of rc.jobs, at every boot. Where /var/jb is finished (its prep.sh is there) it only runs that. Otherwise, once the phone has
 * a network: the files of etc/jb.list from their own servers, each held against its SHA-256; the bootstrap unpacked (zstd_decompress.c, then iOS'
 * libarchive, which has no zstd of its own) beside its place and then moved there; the packages by the bootstrap's own dpkg. Interrupted, it starts again at the
 * next boot with what is fetched already. /private/var/hakios/no-sileo: nothing is done. Log: /private/var/hakios/sileo_setup.log.
 */
#import <Foundation/Foundation.h>
#include <CommonCrypto/CommonDigest.h>
#include <removefile.h>
#include <spawn.h>
#include <stdio.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#include "zstd_decompress.h"         /* the zstd project's small decoder (doc/educational_decoder, v1.5.7) */

#define KEEP    @"/private/var/hakios/jb"
#define NEW     @"/private/var/hakios/jb-new"
#define JB      @"/private/var/jb"
#define PREP    "/private/var/jb/prep.sh"

/* libarchive's (no header of it in the SDK) */
struct archive; struct archive_entry;
extern struct archive *archive_read_new(void), *archive_write_disk_new(void);
extern int archive_read_support_filter_all(struct archive *), archive_read_support_format_all(struct archive *);
extern int archive_read_open_memory(struct archive *, const void *, size_t), archive_read_free(struct archive *);
extern int archive_read_next_header(struct archive *, struct archive_entry **);
extern int archive_read_extract2(struct archive *, struct archive_entry *, struct archive *);
extern int archive_write_disk_set_options(struct archive *, int), archive_write_free(struct archive *), archive_write_close(struct archive *);
extern const char *archive_error_string(struct archive *), *archive_entry_pathname(struct archive_entry *), *archive_entry_hardlink(struct archive_entry *);
extern void archive_entry_set_pathname(struct archive_entry *, const char *), archive_entry_set_hardlink(struct archive_entry *, const char *);

#define say(...) (printf(__VA_ARGS__), printf("\n"), fflush(stdout))
extern char **environ;

static int
run(NSArray<NSString *> *words)
{
	const char *argv[40] = { NULL };
	pid_t pid;
	int status = -1;

	for (NSUInteger i = 0; i < words.count && i < 39; i++) {
		argv[i] = words[i].UTF8String;
	}
	if (posix_spawn(&pid, argv[0], NULL, NULL, (char **)(uintptr_t)argv, environ) != 0 || waitpid(pid, &status, 0) != pid) {
		say("%s did not start", argv[0]);
		return -1;
	}
	return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
}

static bool
is(NSString *path, NSString *sum)
{
	NSData *data = [NSData dataWithContentsOfFile:path options:NSDataReadingMappedIfSafe error:nil];
	unsigned char digest[CC_SHA256_DIGEST_LENGTH];
	NSMutableString *hex = [NSMutableString string];

	if (data == nil) {
		return false;
	}
	CC_SHA256(data.bytes, (CC_LONG)data.length, digest);
	for (int i = 0; i < CC_SHA256_DIGEST_LENGTH; i++) {
		[hex appendFormat:@"%02x", digest[i]];
	}
	return [hex isEqualToString:sum];
}

/* waits for the network, for as long as it takes */
static bool
fetch(NSURLSession *session, NSString *url, NSString *path)
{
	dispatch_semaphore_t done = dispatch_semaphore_create(0);
	__block bool ok = false;
	__block NSString *why = nil;

	[[session downloadTaskWithURL:[NSURL URLWithString:url] completionHandler:^(NSURL *file, NSURLResponse *response, NSError *error) {
		const long status = [response isKindOfClass:[NSHTTPURLResponse class]] ? ((NSHTTPURLResponse *)response).statusCode : 0;

		if (file != nil && status == 200) {
			[NSFileManager.defaultManager removeItemAtPath:path error:nil];
			ok = [NSFileManager.defaultManager moveItemAtPath:file.path toPath:path error:nil];
		}
		why = ok ? nil : error != nil ? error.localizedDescription : [NSString stringWithFormat:@"answer %ld", status];
		dispatch_semaphore_signal(done);
	}] resume];
	dispatch_semaphore_wait(done, DISPATCH_TIME_FOREVER);
	if (!ok) {
		say("%s: %s", url.UTF8String, why.UTF8String);
	}
	return ok;
}

/* the bootstrap's var/jb, as INTO */
static bool
unpack(NSString *from, NSString *into)
{
	struct archive *a = archive_read_new(), *disk = archive_write_disk_new();
	struct archive_entry *entry;
	int e, n = 0;
	NSData *packed = [NSData dataWithContentsOfFile:from options:NSDataReadingMappedIfSafe error:nil];
	const size_t size = ZSTD_get_decompressed_size(packed.bytes, packed.length), room = size + 1 < 2 ? 256u << 20 : size;
	void *tar = malloc(room);
	const size_t got = tar != NULL ? ZSTD_decompress(tar, room, packed.bytes, packed.length) : 0;

	archive_read_support_filter_all(a);
	archive_read_support_format_all(a);
	archive_write_disk_set_options(disk, 0x1 | 0x2 | 0x4 | 0x10);   /* owner, permissions with the set-ID bits, time, unlink */
	if ((e = archive_read_open_memory(a, tar, got)) == 0) {
		while ((e = archive_read_next_header(a, &entry)) == 0) {
			NSString *(^there)(const char *) = ^NSString *(const char *path) {
				const char *in = path != NULL ? strstr(path, "var/jb/") : NULL;
				return in == NULL || strstr(in, "..") != NULL ? nil : [into stringByAppendingFormat:@"/%s", in + 7];
			};
			NSString *path = there(archive_entry_pathname(entry));

			if (path == nil) {
				continue;
			}
			archive_entry_set_pathname(entry, path.fileSystemRepresentation);
			if (archive_entry_hardlink(entry) != NULL) {
				archive_entry_set_hardlink(entry, there(archive_entry_hardlink(entry)).fileSystemRepresentation);
			}
			if ((e = archive_read_extract2(a, entry, disk)) < -20) {        /* (worse than a warning) */
				break;
			}
			n++;
		}
	}
	if (e != 1) {
		say("%s: %s, after %d files", from.UTF8String, archive_error_string(a) ?: archive_error_string(disk) ?: "?", n);
	}
	archive_write_close(disk);
	archive_write_free(disk);
	archive_read_free(a);
	free(tar);
	return e == 1 && n > 1000;
}

/*
 * dpkg's list of what is installed. DROP: libkrw0, libdimentio0 and shshd leave it (they need a plug-in into the kernel of a jailbroken
 * phone that nothing provides here, and apt installs nothing while one dependency is unmet). And always: no dependency on "firmware",
 * which usr/libexec/firmware writes straight into this list and Sileo's own index does not know: it called itself broken.
 */
static void
status(NSString *prefix, bool drop)
{
	NSString *path = [prefix stringByAppendingString:@"/Library/dpkg/status"], *info = [prefix stringByAppendingString:@"/Library/dpkg/info/"];
	NSString *text = [NSString stringWithContentsOfFile:path encoding:NSUTF8StringEncoding error:nil];
	NSMutableArray *kept = [NSMutableArray array];
	NSFileManager *files = NSFileManager.defaultManager;

	for (NSString *record in [text componentsSeparatedByString:@"\n\n"]) {
		NSMutableArray *lines = [NSMutableArray array];
		NSString *name = @"";

		for (NSString *line in [record componentsSeparatedByString:@"\n"]) {
			if ([line hasPrefix:@"Package: "]) {
				name = [line substringFromIndex:9];
			}
			if ([line hasPrefix:@"Depends: "]) {
				NSArray *all = [[line substringFromIndex:9] componentsSeparatedByString:@", "];
				NSArray *left = [all filteredArrayUsingPredicate:[NSPredicate predicateWithBlock:^BOOL(NSString *one, id _) {
					return ![one isEqualToString:@"firmware"] && ![one hasPrefix:@"firmware "] && ![one hasPrefix:@"firmware("];
				}]];
				if (left.count != 0) {
					[lines addObject:[@"Depends: " stringByAppendingString:[left componentsJoinedByString:@", "]]];
				}
				continue;
			}
			[lines addObject:line];
		}
		if (drop && [@[ @"shshd", @"libkrw0", @"libdimentio0" ] containsObject:name]) {
			NSString *list = [NSString stringWithContentsOfFile:[info stringByAppendingFormat:@"%@.list", name] encoding:NSUTF8StringEncoding error:nil];
			for (NSString *file in [list componentsSeparatedByString:@"\n"]) {
				NSString *at = [file hasPrefix:@"/var/jb/"] ? [prefix stringByAppendingString:[file substringFromIndex:7]] : nil;
				struct stat st;
				if (at != nil && lstat(at.fileSystemRepresentation, &st) == 0 && !S_ISDIR(st.st_mode)) {
					unlink(at.fileSystemRepresentation);
				}
			}
			for (NSString *file in [files contentsOfDirectoryAtPath:info error:nil]) {
				if ([file hasPrefix:[name stringByAppendingString:@"."]]) {
					[files removeItemAtPath:[info stringByAppendingString:file] error:nil];
				}
			}
			continue;
		}
		[kept addObject:[lines componentsJoinedByString:@"\n"]];
	}
	if (text != nil && kept.count > 10) {
		[[kept componentsJoinedByString:@"\n\n"] writeToFile:path atomically:YES encoding:NSUTF8StringEncoding error:nil];
		chmod(path.fileSystemRepresentation, 0644);
	}
}

static void
put(NSString *path, NSString *text)
{
	[NSFileManager.defaultManager createDirectoryAtPath:path.stringByDeletingLastPathComponent withIntermediateDirectories:YES attributes:nil error:nil];
	[text writeToFile:path atomically:YES encoding:NSUTF8StringEncoding error:nil];
	chmod(path.fileSystemRepresentation, 0644);
}

static bool
set_up(void)
{
	NSFileManager *files = NSFileManager.defaultManager;
	NSString *list = [NSString stringWithContentsOfFile:@"/hakios/etc/jb.list" encoding:NSUTF8StringEncoding error:nil];
	NSURLSessionConfiguration *how = [NSURLSessionConfiguration ephemeralSessionConfiguration];
	NSMutableArray *packages = [NSMutableArray array];
	NSString *bootstrap = nil;

	how.waitsForConnectivity = YES;
	how.timeoutIntervalForResource = 7 * 86400;
	NSURLSession *session = [NSURLSession sessionWithConfiguration:how];
	[files createDirectoryAtPath:KEEP withIntermediateDirectories:YES attributes:nil error:nil];
	for (NSString *line in [list componentsSeparatedByString:@"\n"]) {
		NSArray *word = [line componentsSeparatedByString:@" "];

		if (word.count != 3 || [line hasPrefix:@"#"]) {
			continue;
		}
		NSString *path = [KEEP stringByAppendingFormat:@"/%@", word[1]];
		for (int try = 0; !is(path, word[0]); try++) {
			if (try == 5) {
				say("%s could not be fetched", [word[1] UTF8String]);
				break;
			}
			if (try > 0) {
				sleep(20u << try);
			}
			if (fetch(session, word[2], path) && !is(path, word[0])) {
				say("%s is not the file it should be", [word[1] UTF8String]);
				[files removeItemAtPath:path error:nil];
			}
		}
		if (!is(path, word[0])) {
			if (bootstrap == nil || [word[1] isEqualToString:@"sileo.deb"]) {
				return false;
			}
			continue;       /* (the others are not needed for Sileo to work) */
		}
		if (bootstrap == nil) {
			bootstrap = path;
		} else {
			[packages addObject:path];
		}
	}
	if (bootstrap == nil) {
		return false;
	}
	say("fetched: the bootstrap and %lu packages", (unsigned long)packages.count);
	removefile(NEW.fileSystemRepresentation, NULL, REMOVEFILE_RECURSIVE);
	[files createDirectoryAtPath:NEW withIntermediateDirectories:YES attributes:nil error:nil];
	if (!unpack(bootstrap, NEW)) {
		return false;
	}
	status(NEW, true);
	put(NEW @"/etc/apt/sources.list.d/procursus.sources",
	    @"Types: deb\nURIs: https://apt.procurs.us\nSuites: iphoneos-arm64-rootless/1800\nComponents: main\n");
	/* (apt asks the system's trust store and gets nothing: the bootstrap's own certificates) */
	put(NEW @"/etc/apt/apt.conf.d/10hakios.conf", @"Acquire::https::CaInfo \"/var/jb/etc/ssl/certs/cacert.pem\";\n");
	/* (after every dpkg run: which programs get the tweak loader, tweakset.c) */
	put(NEW @"/etc/dpkg/dpkg.cfg.d/hakios", @"post-invoke=/hakios/bin/tweakset\n");
	unlink([NEW @"/prep_bootstrap.sh" fileSystemRepresentation]);
	for (NSString *folder in @[ @"/var/mobile/Library/Caches", @"/var/mobile/Library/Preferences", @"/var/mobile/Documents", @"/var/lib/apt/sileolists/partial" ]) {
		[files createDirectoryAtPath:[NEW stringByAppendingString:folder] withIntermediateDirectories:YES attributes:nil error:nil];
	}
	removefile(JB.fileSystemRepresentation, NULL, REMOVEFILE_RECURSIVE);    /* (without prep.sh: an attempt that was cut off) */
	if (rename(NEW.fileSystemRepresentation, JB.fileSystemRepresentation) != 0) {
		perror("jb");
		return false;
	}
	setenv("PATH", "/var/jb/usr/local/sbin:/var/jb/usr/local/bin:/var/jb/usr/sbin:/var/jb/usr/bin:/var/jb/sbin:/var/jb/bin:/usr/sbin:/usr/bin:/sbin:/bin", 1);
	setenv("DEBIAN_FRONTEND", "noninteractive", 1);
	setenv("HOME", "/var/root", 1);
	[files createDirectoryAtPath:@"/private/var/mobile/tmp" withIntermediateDirectories:YES attributes:nil error:nil];
	run(@[ @"/var/jb/usr/bin/chown", @"-R", @"501:501", @"/var/jb/var/mobile", @"/var/jb/var/lib/apt/sileolists", @"/var/mobile/tmp" ]);
	say("firmware: %d", run(@[ @"/var/jb/usr/libexec/firmware" ]));
	say("packages: %d", run([@[ @"/var/jb/usr/bin/dpkg", @"--force-confold", @"-i" ] arrayByAddingObjectsFromArray:packages]));
	status(JB, false);
	if (access("/private/var/jb/Applications/Sileo.app/Sileo", X_OK) != 0) {
		say("no Sileo after all");
		return false;
	}
	/* (without a first update, apt calls what it is asked for "not authenticated") */
	say("apt-get update: %d", run(@[ @"/var/jb/usr/bin/apt-get", @"-q", @"update" ]));
	if (![files copyItemAtPath:@"/hakios/etc/jb-prep.sh" toPath:@PREP error:nil]) {
		return false;
	}
	chmod(PREP, 0755);
	removefile(KEEP.fileSystemRepresentation, NULL, REMOVEFILE_RECURSIVE);
	sync();
	return true;
}

int
main(void)
{
	@autoreleasepool {
		if (access("/private/var/hakios/no-sileo", F_OK) == 0) {
			return 0;
		}
		if (access(PREP, F_OK) != 0) {
			mkdir("/private/var/hakios", 0755);
			freopen("/private/var/hakios/sileo_setup.log", "w", stdout);
			dup2(1, 2);
			umask(022);
			if (!set_up()) {
				say("not finished: again at the next boot");
				return 1;
			}
			run(@[ @"/hakios/bin/tweakset" ]);
			say("done");
		}
	}
	execl("/private/var/jb/bin/sh", "sh", PREP, NULL);
	return 1;
}

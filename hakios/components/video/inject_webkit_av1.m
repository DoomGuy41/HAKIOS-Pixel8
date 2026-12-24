/*
 * Safari's media process (com.apple.WebKit.GPU): streaming sites are not told of AV1.
 *
 * AV1 is decoded by Apple's software here (inject_videocodecd.c, create_av1), so files, pictures and programs have it. A site that
 * streams (MediaSource: YouTube) takes the first codec it is promised, and AV1 would cost it more than a whole core where VP9, HEVC
 * and H.264 are the video block's work. MediaSource.isTypeSupported() ends in +[AVStreamDataParser canParseExtendedMIMEType:], which
 * plain files do not ask.
 */
#import <Foundation/Foundation.h>
#import <dlfcn.h>
#import <objc/runtime.h>

static BOOL (*original)(id, SEL, NSString *);

static BOOL
can_parse(id self, SEL selector, NSString *type)
{
	if ([type rangeOfString:@"av01" options:NSCaseInsensitiveSearch].location != NSNotFound ||
	    [type rangeOfString:@"dav1" options:NSCaseInsensitiveSearch].location != NSNotFound) {
		return NO;
	}
	return original(self, selector, type);
}

__attribute__((constructor)) static void
start(void)
{
	if (strcmp(getprogname(), "com.apple.WebKit.GPU") != 0) {
		return;
	}
	dlopen("/System/Library/Frameworks/AVFoundation.framework/AVFoundation", RTLD_LAZY);
	Method method = class_getClassMethod(objc_getClass("AVStreamDataParser"), sel_registerName("canParseExtendedMIMEType:"));

	if (method != NULL) {
		original = (BOOL (*)(id, SEL, NSString *))method_getImplementation(method);
		method_setImplementation(method, (IMP)can_parse);
	}
}

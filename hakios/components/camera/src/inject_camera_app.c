/*
 * libhakios-camapp.dylib: Camera.app's preview given a size (iOS 26/27; etc/inject.conf names Camera).
 *
 * The preview is an AVSpatialOverCaptureVideoPreviewLayer whose one sublayer shows the session's image queue
 * (contents a CASlotProxy). AVFoundation sizes that sublayer from the over-capture geometry: the wide camera's
 * frame within the ultra wide's, from their base zoom factors -- and there is one camera here, whose camera
 * information has no base zoom factor (cameracaptured's preview stitcher reads it as 0 too). The size came out
 * 0x0 at the layer's centre (a layer dump on com.hakios.layers, logs/041316-run.log in hakios-sm7325): the frames
 * reached the image queue about 8 a second, cameracaptured and the window server did their work, and the preview
 * was black. A sublayer of the preview layer given an empty or NaN size takes the preview layer's bounds instead:
 * the picture fills the preview, as AVLayerVideoGravityResizeAspectFill would with one camera.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <fcntl.h>
#include <math.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/log.h>
#include <ptrauth.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

typedef struct { double x, y, w, h; } rect;

static void
say(const char *format, ...)
{
	char line[300];
	va_list ap;
	int fd;

	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	os_log(OS_LOG_DEFAULT, "%{public}s", line);     /* (the application's sandbox keeps the console from it) */
	fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) {
		write(fd, line, strlen(line));
		close(fd);
	}
}

static Class preview_class;

static bool
usable(rect r)
{
	return isfinite(r.x) && isfinite(r.y) && isfinite(r.w) && isfinite(r.h) && r.w > 0 && r.h > 0;
}

static void (*original_set_bounds)(id, SEL, rect);
static void (*original_set_frame)(id, SEL, rect);

static bool
is_preview(id layer)
{
	for (Class c = object_getClass(layer); c != Nil; c = class_getSuperclass(c)) {
		if (c == preview_class) {
			return true;
		}
	}
	return false;
}

static bool
fix(id self, rect *r, const char *what)
{
	static int told;
	id super;
	rect bounds;

	if (usable(*r) || preview_class == Nil) {
		return false;
	}
	super = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("superlayer"));
	if (super == nil || !is_preview(super)) {
		return false;
	}
	bounds = ((rect (*)(id, SEL))objc_msgSend)(super, sel_registerName("bounds"));
	if (!usable(bounds)) {
		return false;
	}
	if (!told) {
		told = 1;
		say("hakios: Camera: the preview's picture layer was given %s %g,%g %gx%g: the preview layer's %gx%g instead\n", what,
		    r->x, r->y, r->w, r->h, bounds.w, bounds.h);
	}
	*r = bounds;
	return true;
}

static void
set_bounds(id self, SEL sel, rect r)
{
	(void)fix(self, &r, "bounds");
	original_set_bounds(self, sel, r);
}

static void
set_frame(id self, SEL sel, rect r)
{
	(void)fix(self, &r, "frame");
	original_set_frame(self, sel, r);
}

/*
 * And where AVFoundation gives the sublayer no size at all (it stays at its first, 0x0), at the preview layer's
 * layout: each sublayer without a usable size gets the preview layer's bounds, centred.
 */
typedef void (*layout_fn)(id, SEL);
static layout_fn original_layouts[2];
static Class layout_classes[2];

static void
fix_sublayers(id self)
{
	static int told;
	rect bounds = ((rect (*)(id, SEL))objc_msgSend)(self, sel_registerName("bounds"));
	id sublayers = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("sublayers"));
	long count = sublayers != nil ? ((long (*)(id, SEL))objc_msgSend)(sublayers, sel_registerName("count")) : 0;

	if (!usable(bounds)) {
		return;
	}
	for (long i = 0; i < count; i++) {
		id sub = ((id (*)(id, SEL, long))objc_msgSend)(sublayers, sel_registerName("objectAtIndex:"), i);
		rect b = ((rect (*)(id, SEL))objc_msgSend)(sub, sel_registerName("bounds"));
		struct { double x, y; } centre = { bounds.x + bounds.w / 2, bounds.y + bounds.h / 2 };

		if (usable(b)) {
			continue;
		}
		if (told < 3) {
			told++;
			say("hakios: Camera: the preview's sublayer %s had bounds %g,%g %gx%g at layout: the preview's %gx%g instead\n",
			    object_getClassName(sub), b.x, b.y, b.w, b.h, bounds.w, bounds.h);
		}
		original_set_bounds(sub, sel_registerName("setBounds:"), (rect){ 0, 0, bounds.w, bounds.h });
		((void (*)(id, SEL, typeof(centre)))objc_msgSend)(sub, sel_registerName("setPosition:"), centre);
	}
}

static void
layout_0(id self, SEL sel)
{
	original_layouts[0](self, sel);
	fix_sublayers(self);
}

static void
layout_1(id self, SEL sel)
{
	original_layouts[1](self, sel);
	fix_sublayers(self);
}

typedef void (*add_fn)(id, SEL, id);
typedef void (*insert_fn)(id, SEL, id, unsigned);
static add_fn original_add;
static insert_fn original_insert;

static void
add_sublayer(id self, SEL sel, id layer)
{
	original_add(self, sel, layer);
	fix_sublayers(self);
}

static void
insert_sublayer(id self, SEL sel, id layer, unsigned index)
{
	original_insert(self, sel, layer, index);
	fix_sublayers(self);
}

static void
hook_layout(void)
{
	static const char *const names[2] = { "AVCaptureVideoPreviewLayer", "AVSpatialOverCaptureVideoPreviewLayer" };
	static const IMP with[2] = { (IMP)layout_0, (IMP)layout_1 };
	SEL layout = sel_registerName("layoutSublayers");

	for (int i = 0; i < 2; i++) {
		Class c = objc_getClass(names[i]);
		Method m = c != Nil ? class_getInstanceMethod(c, layout) : NULL;

		if (m == NULL) {
			continue;
		}
		/* (a method of its own, or one it inherits: the latter is added to the class, not replaced in CALayer) */
		if (class_addMethod(c, layout, with[i], method_getTypeEncoding(m))) {
			original_layouts[i] = (layout_fn)method_getImplementation(m);
		} else {
			original_layouts[i] = (layout_fn)method_setImplementation(m, with[i]);
		}
		layout_classes[i] = c;
	}
	{
		Class c = objc_getClass("AVCaptureVideoPreviewLayer");
		SEL add = sel_registerName("addSublayer:"), insert = sel_registerName("insertSublayer:atIndex:");
		Method a = c != Nil ? class_getInstanceMethod(c, add) : NULL, n = c != Nil ? class_getInstanceMethod(c, insert) : NULL;

		if (a != NULL) {
			original_add = (add_fn)method_getImplementation(a);
			if (!class_addMethod(c, add, (IMP)add_sublayer, method_getTypeEncoding(a))) {
				original_add = (add_fn)method_setImplementation(a, (IMP)add_sublayer);
			}
		}
		if (n != NULL) {
			original_insert = (insert_fn)method_getImplementation(n);
			if (!class_addMethod(c, insert, (IMP)insert_sublayer, method_getTypeEncoding(n))) {
				original_insert = (insert_fn)method_setImplementation(n, (IMP)insert_sublayer);
			}
		}
	}
}

/*
 * What this phone's cameras can do. Camera.app asks AVFCapture's AVGestalt, a table by model, and lays out its modes and
 * chooses its formats from the answers: an iPhone 15 Pro records video in 10-bit HDR unless told otherwise, for which there
 * is no format here -- "Attempting to configure a mode with out a preset or device format!", video mode ran on the
 * photograph's 4032x3024 pictures, 18 MB each, until the memory was gone. The questions below are answered for the
 * hardware there is (TECHNICAL.md 87.6), the others from the table.
 *
 * Interposing the functions does not reach CameraUI (both are in the shared cache), so the table's own two dictionaries are
 * put right, once made. They have no name to ask for: each function's first ADRP and LDR into x0 load its dictionary.
 */
extern bool AVGestaltGetBoolAnswer(CFStringRef question);
extern long AVGestaltGetIntegerAnswerWithDefault(CFStringRef question, long otherwise);

static const struct { CFStringRef name; bool number; int value; } here[] = {
	/* no 10-bit pictures from the stream */
	{ CFSTR("AVGQCameraHDR10BitVideoCaptureMaxFPS"), true, 0 },
	/* no ProRes encoder, no raw pictures handed out */
	{ CFSTR("AVGQDeviceSupportsProResVideo"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsLinearDNG"), false, 0 },
	/* no depth: portraits, portrait light, cinematic video */
	{ CFSTR("AVGQDeviceSupportsCinematicVideo"), false, 0 },
	{ CFSTR("AVGQRearFacingCameraSupportsCinematicVideo"), false, 0 },
	{ CFSTR("AVGQFrontFacingCameraSupportsCinematicVideo"), false, 0 },
	{ CFSTR("AVGQRearFacingCameraPortraitModeCapability"), false, 0 },
	{ CFSTR("AVGQFrontFacingCameraPortraitModeCapability"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsSingleCameraPortrait"), false, 0 },
	{ CFSTR("AVGQFrontFacingCameraSingleCameraPortrait"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsBravoPortrait"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsWideBravoPortrait"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsWideBravoPortraitNightMode"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsFrontPortrait"), false, 0 },
	{ CFSTR("AVGQRearFacingCameraTimeOfFlightCameraCapability"), false, 0 },
	{ CFSTR("AVGQPearlCameraCapability"), false, 0 },
	/* one camera at a time, each by itself */
	{ CFSTR("AVGQDeviceHasAggregateCamera"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsBravoCamera"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsWideBravoCamera"), false, 0 },
	{ CFSTR("AVGQRearFacingTelephotoCameraCapability"), false, 0 },
	{ CFSTR("AVGQRearFacingCameraSuperWideCameraCapability"), false, 1 },
	{ CFSTR("AVGQDeviceSupportsSuperWideAutoMacro"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsSpatialOverCapture"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsZoomPictureInPicture"), false, 0 },
	/* several exposures made into one picture */
	{ CFSTR("AVGQRearFacingLowLightCameraCapability"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsFrontFacingCameraNightMode"), false, 0 },
	{ CFSTR("AVGQDeviceSupportsTimelapseNightMode"), false, 0 },
	/* 30 pictures a second at most: no slow motion, no 60 */
	{ CFSTR("AVGQRearFacingCameraHFRCapability"), false, 0 },
	{ CFSTR("AVGQFrontFacingCameraHFRCapability"), false, 0 },
	{ CFSTR("AVGQRearFacingCameraVideoCapture720pMaxFPS"), true, 30 },
	{ CFSTR("AVGQRearFacingCameraVideoCapture1080pMaxFPS"), true, 30 },
	{ CFSTR("AVGQRearFacingCameraVideoCapture4kMaxFPS"), true, 30 },
	{ CFSTR("AVGQFrontFacingCameraVideoCapture720pMaxFPS"), true, 30 },
	{ CFSTR("AVGQFrontFacingCameraVideoCapture1080pMaxFPS"), true, 30 },
	{ CFSTR("AVGQFrontFacingCameraVideoCapture4kMaxFPS"), true, 30 },
	{ CFSTR("AVGQRearFacingCamera60fpsVideoCaptureCapability"), false, 0 },
	/* Action mode */
	{ CFSTR("AVGQDeviceSupportsExtendedEnhancedCinematicVideoStabilization"), false, 0 },
};

static id
table_of(const void *function)
{
	const uint32_t *code = ptrauth_strip(function, ptrauth_key_function_pointer);
	Class dictionary = objc_getClass("NSMutableDictionary");

	for (int i = 0; i < 24; i++) {
		uint32_t adrp = code[i], ldr = code[i + 1];
		int64_t pages = (int64_t)(((uint64_t)(adrp >> 5 & 0x7ffff) << 2 | (adrp >> 29 & 3)) << 43) >> 43;

		/* ADRP xN; LDR x0, [xN, #offset] */
		if ((adrp & 0x9f000000) == 0x90000000 && (ldr & 0xffc0001f) == 0xf9400000 && (ldr >> 5 & 31) == (adrp & 31)) {
			id table = *(id *)(((uintptr_t)&code[i] & ~0xfffUL) + (uintptr_t)(pages << 12) + (ldr >> 10 & 0xfff) * 8);

			return table != nil && dictionary != Nil && ((BOOL (*)(id, SEL, Class))objc_msgSend)(table,
			    sel_registerName("isKindOfClass:"), dictionary) ? table : nil;
		}
	}
	return nil;
}

static void
abilities(void)
{
	/* (the first question makes the table) */
	bool cinematic = AVGestaltGetBoolAnswer(CFSTR("AVGQDeviceSupportsCinematicVideo"));
	id bools = table_of((const void *)AVGestaltGetBoolAnswer), numbers = table_of((const void *)AVGestaltGetIntegerAnswerWithDefault);

	if (bools == nil || numbers == nil || bools == numbers) {
		say("hakios: Camera: AVGestalt's table is not where it was: the iPhone's modes stay\n");
		return;
	}
	for (size_t i = 0; i < sizeof(here) / sizeof(here[0]); i++) {
		CFNumberRef value = CFNumberCreate(NULL, kCFNumberIntType, &here[i].value);

		CFDictionarySetValue((CFMutableDictionaryRef)(here[i].number ? numbers : bools), here[i].name, value);
		CFRelease(value);
	}
	say("hakios: Camera: this phone's cameras' abilities given (cinematic video %d, now %d; 10-bit video up to %ld a second)\n", cinematic,
	    AVGestaltGetBoolAnswer(CFSTR("AVGQDeviceSupportsCinematicVideo")),
	    AVGestaltGetIntegerAnswerWithDefault(CFSTR("AVGQCameraHDR10BitVideoCaptureMaxFPS"), -1));
}

__attribute__((constructor))
static void
camera_app_init(void)
{
	const char *name = getprogname();
	Class layer = objc_getClass("CALayer");
	Method bounds, frame;

	if (name == NULL || strcmp(name, "Camera") != 0 || layer == Nil) {
		return;
	}
	abilities();
	preview_class = objc_getClass("AVCaptureVideoPreviewLayer");
	bounds = class_getInstanceMethod(layer, sel_registerName("setBounds:"));
	frame = class_getInstanceMethod(layer, sel_registerName("setFrame:"));
	if (preview_class == Nil || bounds == NULL || frame == NULL) {
		say("hakios: Camera: no AVCaptureVideoPreviewLayer or CALayer setters here: the preview is left alone\n");
		return;
	}
	original_set_bounds = (void (*)(id, SEL, rect))method_setImplementation(bounds, (IMP)set_bounds);
	original_set_frame = (void (*)(id, SEL, rect))method_setImplementation(frame, (IMP)set_frame);
	hook_layout();
	say("hakios: Camera: a sublayer of the preview layer without a size takes the preview's\n");
}

/*
 * libhakios-capture.dylib: inside cameracaptured, iOS 27's camera daemon, the flashlight.
 *
 * iOS 27 has no mediaserverd: the capture stack (CMCapture) runs in cameracaptured, and so does the
 * flashlight's server (com.apple.coremedia.flashlight). Control Center's button and AVFlashlight reach
 * it through FigFlashlightRemote; the server makes a FigFlashlightLocal for each client, which asks
 * the capture stack's device vendor (+[BWFigCaptureDeviceVendor sharedCaptureDeviceVendor]) for the
 * back camera's device and stream and sets the stream's "TorchLevel" (0 to 1). There is no camera of
 * Apple's here: no vendor, no device, and the flashlight is never available.
 *
 * Where the kernel has a flashlight (boot-arg torch=3, bsd/dev/board/torch.c: /dev/hakios-torch takes a
 * level of 0 to 1000), each FigFlashlightLocal is given a device and a stream of ours
 * (-_createDeviceAndStream), whose "TorchLevel" goes to the kernel; it says it is available
 * (-isAvailable, and in the "FlashlightAvailable" notification a client is sent as it connects),
 * and the capture stack's thermal monitor does not take the level down
 * (-[FigCaptureThermalMonitor maxTorchLevel] 1, -[FigFlashlightLocal isOverheated] NO): the kernel's
 * driver guards the light itself -- Android's current at most, a time limit, the module's fault and
 * temperature flags, the PMIC's and the battery's temperature. Everything else of FigFlashlightLocal is
 * Apple's: the levels, the notifications its clients get, the power-off.
 *
 * iOS 26 (26.6.2, 23G90) has no FigFlashlightLocal: its flashlight is iOS 16.5's, C functions over a CMBaseObject
 * (FigFlashlightCreate, flashlight_setupDevice, ...). They ask the vendor for everything, the availability too, so there
 * the vendor is what they are given (shared_vendor below): ours, where iOS has none, and to these functions only.
 *
 * Methods are found by name and checked by their type encoding; a build where they differ is left
 * alone and says so. Where there is no /dev/hakios-torch nothing is changed. Messages the capture stack
 * sends our device or stream that they do not have are answered with 0 and named once in the log.
 *
 * The camera (only where the kernel has one: cam=5, /dev/hakios-camera): the capture stack's device vendor
 * is made with the create function of our capture device (components/camera/src/camera_device.c, its formats N104's
 * with HAKIOS_IOS27) in place of the one iOS looks for among the iPhones' ISP drivers in IOKit
 * (FigCaptureGetCaptureDeviceCreateFunction, which finds none here and fails after 8 s): the factory
 * +[BWFigCaptureDeviceVendor sharedCaptureDeviceVendorWithDefaultDeviceCreateFunction:] is given it when it
 * is given none. What the capture graph asks of hardware this phone has none of is refused or passed by,
 * as on 16.5 (see each below): video stabilization, the microphone of a capture session, the photograph's
 * SIS bracket and noise reduction -- and on iOS 27 its unified bracketing (NRF), its HDR and its packed 10-bit
 * buffers, which leave the photograph the pipeline 16.5 had; and the software HEVC encoder is registered for HEIC
 * photographs.
 *
 * (iOS 16.5 did all this in mediaserverd, by the addresses of the code it replaced:
 * userland/userland/src/inject_media.c.)
 */
#include <os/log.h>
#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <ptrauth.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "live_frames.h"

static int torch = -1;                  /* /dev/hakios-torch */
static Class device_class, stream_class;
static Ivar device_ivar, stream_ivar;
static unsigned level_said;

static void
say(const char *format, ...) __printflike(1, 2);
static bool replace_class_method(const char *class_name, const char *selector, const char *types, IMP with, IMP *original);

static void
say(const char *format, ...)
{
	char line[256];
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 1) {
		n = (int)sizeof(line) - 1;
	}
	if (n > 0) {
		write(2, line, (size_t)n);
		os_log(OS_LOG_DEFAULT, "%{public}s", line);         /* (launchd gives stderr to nobody on iOS 26) */
	}
}

/* a method's type encoding without the offsets ("B16@0:8" -> "B@:") */
static bool
types_are(Method m, const char *want)
{
	const char *t = m ? method_getTypeEncoding(m) : NULL;
	char out[48];
	size_t n = 0;

	if (t == NULL) {
		return false;
	}
	for (; *t != '\0' && n + 2 < sizeof(out); t++) {
		if (*t == '{') {                /* a structure by its braces only: "^{opaqueCMSampleBuffer=}" -> "^{}" */
			int depth = 1;

			out[n++] = '{';
			while (depth > 0 && t[1] != '\0') {
				t++;
				depth += *t == '{' ? 1 : *t == '}' ? -1 : 0;
			}
			out[n++] = '}';
		} else if (*t < '0' || *t > '9') {
			out[n++] = *t;
		}
	}
	out[n] = '\0';
	return strcmp(out, want) == 0;
}

static void
torch_set(uint32_t level)
{
	ssize_t written = write(torch, &level, sizeof(level));

	if (written != (ssize_t)sizeof(level) || level_said < 40) {
		level_said++;
		say("hakios: cameracaptured: the flashlight at %u of 1000%s\n", level,
		    written == (ssize_t)sizeof(level) ? "" : " (NOT TAKEN by /dev/hakios-torch)");
	}
}

/* ---- our device and stream ------------------------------------------------------------------------ */

/* the stream's -supportedProperties: none of the optional ones FigFlashlightLocal sets up */
static id
stream_properties(__unused id self, __unused SEL selector)
{
	static CFDictionaryRef none;

	if (none == NULL) {
		none = CFDictionaryCreate(NULL, NULL, NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	}
	return (id)none;
}

/* the stream's -setProperty:value: -- "TorchLevel", 0 to 1, as thousandths to the kernel */
static int
stream_set(__unused id self, __unused SEL selector, id key, id value)
{
	float level = 0;

	if (key != NULL && CFGetTypeID((CFTypeRef)key) == CFStringGetTypeID() && CFEqual((CFTypeRef)key, CFSTR("TorchLevel"))) {
		if (value != NULL && CFGetTypeID((CFTypeRef)value) == CFNumberGetTypeID()) {
			CFNumberGetValue((CFNumberRef)value, kCFNumberFloatType, &level);
		}
		level = level < 0 ? 0 : level > 1 ? 1 : level;
		torch_set((uint32_t)(level * 1000 + 0.5f));
	}
	return 0;
}

/* anything else asked of our device or stream: 0, and its name once */
static long
answer_zero(id self, SEL selector)
{
	static char said[16][96];
	static unsigned count;
	static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
	const char *name = sel_getName(selector);
	bool known = false;

	pthread_mutex_lock(&lock);
	for (unsigned i = 0; i < count && !known; i++) {
		known = strncmp(said[i], name, sizeof(said[i]) - 1) == 0;
	}
	if (!known && count < 16) {
		strlcpy(said[count++], name, sizeof(said[0]));
		say("hakios: cameracaptured: the flashlight's %s was asked -%s: answered 0\n", class_getName(object_getClass(self)), name);
	}
	pthread_mutex_unlock(&lock);
	return 0;
}

/* +resolveInstanceMethod: of our classes: every selector they lack answers 0 (answer_zero) */
static BOOL
resolve(Class cls, __unused SEL cmd, SEL selector)
{
	return class_addMethod(cls, selector, (IMP)answer_zero, "q@:");
}

static Class
make_class(const char *name, bool stream)
{
	Class made = objc_allocateClassPair(objc_getClass("NSObject"), name, 0);

	if (made == NULL) {
		return objc_getClass(name);
	}
	if (stream) {
		class_addMethod(made, sel_registerName("supportedProperties"), (IMP)stream_properties, "@@:");
		class_addMethod(made, sel_registerName("setProperty:value:"), (IMP)stream_set, "i@:@@");
	}
	class_addMethod(object_getClass((id)made), sel_registerName("resolveInstanceMethod:"), (IMP)resolve, "B@::");
	objc_registerClassPair(made);
	return made;
}

/* ---- FigFlashlightLocal --------------------------------------------------------------------------- */

typedef int (*int_fn)(id, SEL);
static int_fn original_create;

/* -[FigFlashlightLocal _createDeviceAndStream]: ours, set where Apple's would be */
static int
create_device_and_stream(id self, SEL selector)
{
	id device, stream;

	if (torch < 0) {
		return original_create(self, selector);
	}
	device = class_createInstance(device_class, 0);
	stream = class_createInstance(stream_class, 0);
	/*
	 * Retained there as Apple's own would be: object_setIvar() stores without retaining where the runtime
	 * does not know the ivar to be strong -- it did not here -- and the release below then freed our stream
	 * under FigFlashlightLocal: cameracaptured died in objc_msgSend at its first message to it (far 0x10, the
	 * freed object's class zeroed).
	 */
	object_setIvarWithStrongDefault(self, device_ivar, device);
	object_setIvarWithStrongDefault(self, stream_ivar, stream);
	((void (*)(id, SEL))objc_msgSend)(device, sel_registerName("release"));
	((void (*)(id, SEL))objc_msgSend)(stream, sel_registerName("release"));
	say("hakios: cameracaptured: a flashlight client gets the kernel's flashlight\n");
	return 0;
}

static BOOL
is_available(__unused id self, __unused SEL selector)
{
	return YES;
}

/*
 * What a client is told of the flashlight's availability, as it connects (-[FigFlashlightLocal notifyForCurrentState])
 * and as the capture devices come and go (-_handleDeviceAvailabilityChangedNotification:): not -isAvailable, which
 * answers a client that asks, but -[BWFigCaptureDeviceVendor isActiveDefaultDeviceAvailableToFlashlight:] of the
 * camera's device vendor -- none without the camera (cam=5), and a message to nil is NO. SpringBoard, which takes the
 * flashlight's state from what it is told, was told "not available", and the lock screen's flashlight button stayed
 * off (29.11: "FlashlightAvailable = 0" to SpringBoard while -isAvailable said yes). The flashlight is the kernel's: in
 * that notification it is available, as -isAvailable says; the others go as Apple's code posts them.
 */
typedef void (*post_fn)(id, SEL, CFStringRef, id);
static post_fn original_post;

static void
post_notification(id self, SEL selector, CFStringRef name, id value)
{
	if (name != NULL && CFStringCompare(name, CFSTR("FlashlightAvailable"), 0) == kCFCompareEqualTo) {
		value = (id)kCFBooleanTrue;
	}
	original_post(self, selector, name, value);
}

static BOOL
is_overheated(__unused id self, __unused SEL selector)
{
	return NO;
}

static float
max_torch_level(__unused id self, __unused SEL selector)
{
	return 1.0f;
}

static bool
replace(const char *class_name, const char *selector, const char *types, IMP with, IMP *original)
{
	Class cls = objc_getClass(class_name);
	Method m = cls ? class_getInstanceMethod(cls, sel_registerName(selector)) : NULL;

	if (!types_are(m, types)) {
		say("hakios: cameracaptured: no -[%s %s] of type %s: left alone\n", class_name, selector, types);
		return false;
	}
	if (original != NULL) {
		*original = method_getImplementation(m);
	}
	method_setImplementation(m, with);
	return true;
}

static void
flashlight_init(void)
{
	Class local = objc_getClass("FigFlashlightLocal");
	IMP was;

	device_ivar = local ? class_getInstanceVariable(local, "_device") : NULL;
	stream_ivar = local ? class_getInstanceVariable(local, "_stream") : NULL;
	if (device_ivar == NULL || stream_ivar == NULL) {
		say("hakios: cameracaptured: FigFlashlightLocal has no _device and _stream: the flashlight is left alone\n");
		return;
	}
	device_class = make_class("HakiosFlashlightDevice", false);
	stream_class = make_class("HakiosFlashlightStream", true);
	if (!replace("FigFlashlightLocal", "_createDeviceAndStream", "i@:", (IMP)create_device_and_stream, &was)) {
		return;
	}
	original_create = (int_fn)was;
	replace("FigFlashlightLocal", "isAvailable", "B@:", (IMP)is_available, NULL);
	{
		IMP was = NULL;

		if (replace("FigFlashlightLocal", "_postNotification:withValue:", "v@:^{}@", (IMP)post_notification, &was)) {
			original_post = (post_fn)was;
		}
	}
	replace("FigFlashlightLocal", "isOverheated", "B@:", (IMP)is_overheated, NULL);
	replace("FigCaptureThermalMonitor", "maxTorchLevel", "f@:", (IMP)max_torch_level, NULL);
	say("hakios: cameracaptured: the flashlight is the kernel's (/dev/hakios-torch)\n");
}

/* ---- iOS 26: FigFlashlight's functions ------------------------------------------------------------- */

extern const void *_dyld_get_shared_cache_range(size_t *length);

#define CACHE_BASE              0x180000000UL   /* where the cache was built to be, before the slide */
#define SHARED_VENDOR_23G90     0x1ae961b44UL   /* +[BWFigCaptureDeviceVendor sharedCaptureDeviceVendor], unslid */

/* The functions that ask for the vendor (unslid, 23G90; iOS puts the seldom used ones apart) */
static const struct { uintptr_t from, to; } flashlight_code[] = {
	{ 0x1aead75e4UL, 0x1aead8894UL },       /* FigFlashlightCreate and its blocks ... flashlight_createDeviceAndStream */
	{ 0x1ae9887c4UL, 0x1ae98904cUL },       /* the block of flashlight_videoDeviceAvailabilityListener */
	{ 0x1ae98a110UL, 0x1ae98a2f0UL },       /* flashlight_teardownDevice */
};

typedef id (*shared_vendor_fn)(Class, SEL);
static shared_vendor_fn original_shared_vendor;
static uintptr_t cache_slide;
static id flashlight_vendor;

/* +[BWFigCaptureDeviceVendor sharedCaptureDeviceVendor]: nil with no camera driver to make a device with */
static id
shared_vendor(Class self, SEL selector)
{
	uintptr_t caller = (uintptr_t)__builtin_extract_return_addr(__builtin_return_address(0)) - cache_slide;

	/* (first: with a camera there is a vendor of iOS's too, and the light is still the kernel's own) */
	for (size_t i = 0; i < sizeof(flashlight_code) / sizeof(flashlight_code[0]); i++) {
		if (caller >= flashlight_code[i].from && caller < flashlight_code[i].to) {
			return flashlight_vendor;
		}
	}
	return original_shared_vendor(self, selector);
}

/* the vendor's: one client, one device, available for as long as the kernel's driver has a light to give */
static BOOL
vendor_available(__unused id self, __unused SEL selector, __unused id device)
{
	uint32_t level;

	return read(torch, &level, sizeof(level)) == (ssize_t)sizeof(level);
}

static int
vendor_register(__unused id self, __unused SEL selector, __unused int pid, __unused id description, __unused int priority,
    __unused BOOL steal, __unused BOOL share, __unused int type, __unused id handler)
{
	return 1;
}

static id
vendor_copy_device(__unused id self, __unused SEL selector, __unused int client, __unused BOOL inform, int *error)
{
	if (error != NULL) {
		*error = 0;
	}
	return class_createInstance(device_class, 0);
}

static id
vendor_copy_stream(__unused id self, __unused SEL selector, __unused id device, __unused int position, __unused int type,
    int *error)
{
	if (error != NULL) {
		*error = 0;
	}
	return class_createInstance(stream_class, 0);
}

static void
vendor_take_back(__unused id self, __unused SEL selector, __unused id device, __unused int client, __unused BOOL inform,
    __unused BOOL invalidate)
{
	torch_set(0);
}

static void
flashlight_init_26(void)
{
	Class vendor_class = make_class("HakiosFlashlightVendor", false);
	size_t length = 0;
	Method m = class_getClassMethod(objc_getClass("BWFigCaptureDeviceVendor"), sel_registerName("sharedCaptureDeviceVendor"));

	cache_slide = (uintptr_t)_dyld_get_shared_cache_range(&length) - CACHE_BASE;
	if (m == NULL || (uintptr_t)ptrauth_strip((void *)method_getImplementation(m), ptrauth_key_function_pointer) - cache_slide !=
	    SHARED_VENDOR_23G90) {
		say("hakios: cameracaptured: neither FigFlashlightLocal nor iOS 26.6.2's capture stack: the flashlight is left alone\n");
		return;
	}
	device_class = make_class("HakiosFlashlightDevice", false);
	stream_class = make_class("HakiosFlashlightStream", true);
	class_addMethod(vendor_class, sel_registerName("isActiveDefaultDeviceAvailableToFlashlight:"), (IMP)vendor_available, "B@:@");
	class_addMethod(vendor_class, sel_registerName("registerClientWithPID:clientDescription:clientPriority:"
	    "canStealFromClientsWithSamePriority:deviceSharingWithOtherClientsAllowed:clientType:deviceAvailabilityChangedHandler:"),
	    (IMP)vendor_register, "i@:i@iBBi@?");
	class_addMethod(vendor_class, sel_registerName("copyDeviceForClient:informClientWhenDeviceAvailableAgain:error:"),
	    (IMP)vendor_copy_device, "@@:iB^i");
	class_addMethod(vendor_class, sel_registerName("copyStreamWithoutControlFromDevice:position:deviceType:error:"),
	    (IMP)vendor_copy_stream, "@@:@ii^i");
	class_addMethod(vendor_class, sel_registerName("takeBackDevice:forClient:informClientWhenDeviceAvailableAgain:"
	    "prefersDeviceInvalidatedImmediately:"), (IMP)vendor_take_back, "v@:@iBB");
	flashlight_vendor = class_createInstance(vendor_class, 0);
	original_shared_vendor = (shared_vendor_fn)method_getImplementation(m);  /* (before ours can be asked) */
	if (!replace_class_method("BWFigCaptureDeviceVendor", "sharedCaptureDeviceVendor", "@@:", (IMP)shared_vendor, NULL)) {
		return;
	}
	replace("FigCaptureThermalMonitor", "maxTorchLevel", "f@:", (IMP)max_torch_level, NULL);
	say("hakios: cameracaptured: the flashlight is the kernel's (/dev/hakios-torch), iOS 26's FigFlashlight\n");
}

/* ---- the camera ----------------------------------------------------------------------------------- */

static bool camera;                     /* /dev/hakios-camera is there */
extern OSStatus hakios_camera_device_create(CFAllocatorRef allocator, CFDictionaryRef options, void **out);

typedef id (*factory_fn)(Class, SEL, void *);
static factory_fn original_factory;

/* +[BWFigCaptureDeviceVendor sharedCaptureDeviceVendorWithDefaultDeviceCreateFunction:]: ours where none is given */
static id
vendor_factory(Class self, SEL selector, void *create)
{
	static bool said;

	if (create == NULL && camera) {
		create = (void *)hakios_camera_device_create;
		if (!said) {
			said = true;
			say("hakios: cameracaptured: the camera's device vendor is made with our capture device (camera_device.c)\n");
		}
	}
	return original_factory(self, selector, create);
}

/*
 * Video stabilization, of which this hardware has none: the capture graph's VIS pipeline needs the ISP's
 * processing session, and without it the graph is torn down -- the preview too. 0 is "none", in the
 * method the stack computes it by and in the type the application's configuration brings.
 */
static int
no_stabilization(__unused id self, __unused SEL selector)
{
	return 0;
}

/*
 * The microphone, which the capture stack has none of here: a session's audio source node's start comes
 * back with 'nope' (the HAL's "no such thing"), and the graph took that for the whole session's error.
 * That one error is swallowed: the node gives no sound and the rest -- the preview, the photograph -- runs.
 */
#define ERROR_NO_SUCH_THING     1852797029      /* 'nope' */

typedef BOOL (*start_fn)(id, SEL, id *);
static start_fn original_audio_start;

static BOOL
audio_source_start(id self, SEL selector, id *error)
{
	BOOL started = original_audio_start(self, selector, error);
	id made = error != NULL ? *error : NULL;
	static bool said;

	if (started || made == NULL || ((long (*)(id, SEL))objc_msgSend)(made, sel_registerName("code")) != ERROR_NO_SUCH_THING) {
		return started;
	}
	*error = NULL;
	if (!said) {
		said = true;
		say("hakios: cameracaptured: no capture audio on this phone: the session's audio source gives nothing\n");
	}
	return YES;
}

/* A photograph's quality prioritization, "speed" at the most: one frame, no SIS bracket nothing here fuses */
typedef int (*int_getter)(id, SEL);
static int_getter original_quality;

static int
quality_prioritization(id self, SEL selector)
{
	int asked = original_quality(self, selector);

	return asked > 1 ? 1 : asked;
}

/*
 * A photograph's noise reduction and fusion scheme, 2 at the most: N104's plist says 4 (unified bracketing), and
 * the graph had FigCaptureStillImageUnifiedBracketingSinkPipeline make its BWUBNode, whose processor coordinator
 * is NRF's: NRF's DenoiseFusePipeline needs kernels with imageblock inputs (adjustEvmPyramidColor), which a GPU
 * without tile shaders has no way to run, so the coordinator failed when the graph went live, and every
 * photograph with it (-16808, "Processor coordinator setup previously failed"; logs/235342-run.log in
 * hakios-sm7325). Scheme 2 is what iOS 16.5 had for this phone (D22's plist): FigCaptureStillImageSinkPipeline,
 * whose noise reduction is BWGNRNode -- passed by below, as it was there.
 */
static int_getter original_scheme;

static int
fusion_scheme(id self, SEL selector)
{
	int asked = original_scheme(self, selector);
	static bool said;

	if (asked > 2 && !said) {
		said = true;
		say("hakios: cameracaptured: a photograph's noise reduction and fusion scheme %d taken as 2 (GNR, as on 16.5)\n",
		    asked);
	}
	return asked > 2 ? 2 : asked;
}

typedef void (*int_setter)(id, SEL, int);
static int_setter original_set_scheme;

static void
set_fusion_scheme(id self, SEL selector, int asked)
{
	static bool said;

	if (asked > 2 && !said) {
		said = true;
		say("hakios: cameracaptured: a photograph's noise reduction and fusion scheme %d taken as 2 (GNR, as on 16.5)\n", asked);
	}
	original_set_scheme(self, selector, asked > 2 ? 2 : asked);
}

/*
 * iOS 26 on the iPhone 15 Pro (D83): AVCaptureSession.plist promises processing of the sensor's raw pictures (Deep
 * Fusion, SoftISP, night mode, ProRAW), depth and more. The graph then asks the camera's streams for a raw still image
 * output, which this ISP does not have, and -[BWMultiStreamCameraSourceNode _updateOutputRequirements] gives up with
 * -12780: no preview at all. The list is read without those promises, at any depth (formats have variants).
 */
static const char *const not_here[] = {
	"SushiRawSupported", "ConfigureForSoftISPSupport", "softISPSupported", "SISSupported", "ConfigureForSISSupport",
	"DeepFusionSupported", "DigitalFlashSupported", "DigitalFlashRawNightModeSupported", "DigitalFlashDetectedObjectTypes",
	"ConfigureForDigitalFlashSupport", "WideDigitalFlashAvailableShallowDepthOfFieldEffectsEnabled", "SWFRSupported",
	"SWFRVersion", "LearnedNRSupported", "HDRSupported", "UsesPacked10BitFirmwareStillImageOutputPixelFormat",
	"InternalDemosaicedRawPixelFormat", "SupportedDemosaicedRawPixelFormat", "TemporalNoiseReductionRawEnabled",
	"LowLightVideoCaptureSupported", "HighPhotoQualitySupported", "HighResStillImageDimensions",
	"quadraQSubProcessingSupported", "singleFrameHighlightRecoverySupported", "DeepZoomSupported",
	"DeferredPhotoProcessingSupported", "ResponsiveShutterSupported", "ZeroShutterLagSupported",
	"ZeroShutterLagWithDepthSupported", "ZeroShutterLagRequiresUserInitiatedCaptureRequestTime",
	"ConfigureForNonDisruptiveFullBinSIFRSwitching", "ColorConstancyVersion", "RedEyeReductionVersion",
	"GreenGhostMitigationVersion", "ConfigureForGreenGhostMitigationVersion", "VideoGreenGhostMitigationSupported",
	"VideoGreenGhostMitigationUsesLightSourceMaskAndKeypointDescriptorData", "GainMapSupported",
	"SemanticRenderingSupported", "SemanticRenderingVersion", "SemanticDevelopmentVersion",
	"SupportedSemanticSegmentationMatteURNs", "PortraitAutoSuggestSupported", "CaptureTimePhotoCurationSupported",
	"SpatialOverCaptureSupported", "ConfigureForSpatialOverCaptureSupport", "StereoPhotoCaptureSupported",
	"ConfigureForStereoPhotoCaptureSupport", "StereoVideoCaptureSupported", "CinematicVideoSupported",
	"CinematicFramingSupportedForContinuityCapture", "CinematicFramingCaptureStreamFormat",
	"SupplementalTimeOfFlightCameraSupported", "ConfigureForSupplementalTimeOfFlightCameraSupport",
	"SupportedDepthDataFormats", "ConfigureForDepthDataDelivery", "DepthDataDeliveryConfigurations",
	"StudioAndContourPreviewRenderingSupported", "StagePreviewRenderingSupported", "VideoSTFSupported",
	"VideoSTFMetadataEnabled", "DCProcessorVersion", "BackgroundBlurSupported", "StudioLightingSupported",
	"BackgroundReplacementSupported", "ReactionEffectsSupported", "LensSmudgeDetectionSupported",
	"livePhotoVitalityScoringSupported", "realtimeFSDNetSupported", "ProResSupported", "AppleLogSupportedForProRes",
	"10BitVideoHDRSupportedForProRes", "initialMemoryPoolSizeDistributionsMB",
};

static CFTypeRef copy_without(CFTypeRef from, unsigned *dropped);

struct copy_state {
	CFMutableDictionaryRef to;
	unsigned *dropped;
};

static void
copy_entry(const void *key, const void *value, void *context)
{
	struct copy_state *state = context;
	char name[96];
	CFTypeRef copy;

	if (CFGetTypeID(key) == CFStringGetTypeID() && CFStringGetCString(key, name, sizeof(name), kCFStringEncodingUTF8)) {
		for (size_t i = 0; i < sizeof(not_here) / sizeof(not_here[0]); i++) {
			if (strcmp(name, not_here[i]) == 0) {
				(*state->dropped)++;
				return;
			}
		}
		if (strcmp(name, "stillImageNoiseReductionAndFusionScheme") == 0) {
			int two = 2;

			copy = CFNumberCreate(NULL, kCFNumberIntType, &two);
			CFDictionarySetValue(state->to, key, copy);
			CFRelease(copy);
			return;
		}
	}
	copy = copy_without(value, state->dropped);
	CFDictionarySetValue(state->to, key, copy);
	CFRelease(copy);
}

static CFTypeRef
copy_without(CFTypeRef from, unsigned *dropped)
{
	if (CFGetTypeID(from) == CFDictionaryGetTypeID()) {
		struct copy_state state = {
			CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks), dropped,
		};

		CFDictionaryApplyFunction(from, copy_entry, &state);
		return state.to;
	}
	if (CFGetTypeID(from) == CFArrayGetTypeID()) {
		CFIndex count = CFArrayGetCount(from);
		CFMutableArrayRef to = CFArrayCreateMutable(NULL, count, &kCFTypeArrayCallBacks);

		for (CFIndex i = 0; i < count; i++) {
			CFTypeRef copy = copy_without(CFArrayGetValueAtIndex(from, i), dropped);

			CFArrayAppendValue(to, copy);
			CFRelease(copy);
		}
		return to;
	}
	return CFRetain(from);
}

typedef id (*contents_fn)(id, SEL, id);
static contents_fn original_contents;

static id
contents_of_url(id self, SEL selector, id url)
{
	id read = original_contents(self, selector, url);
	CFStringRef name;
	CFTypeRef copy;
	unsigned dropped = 0;
	bool ours;

	if (read == NULL || url == NULL || (name = CFURLCopyLastPathComponent((CFURLRef)url)) == NULL) {
		return read;
	}
	ours = CFEqual(name, CFSTR("AVCaptureSession.plist"));
	CFRelease(name);
	if (!ours) {
		return read;
	}
	copy = copy_without((CFTypeRef)read, &dropped);
	say("hakios: cameracaptured: the capture list read without %u promises this ISP cannot keep\n", dropped);
	return (id)CFAutorelease(copy);
}

/*
 * N104's formats give their photographs as packed 10-bit buffers ('pf20', "UsesPacked10BitFirmwareStillImage
 * OutputPixelFormat"), which the camera's ISP here does not write (camera_device.c: 420f, 420v, BGRA): the
 * photograph's buffer stayed empty ("StillImage: 4224x2376 pf20 buffers are not for this ISP"). 8-bit stills.
 */
static BOOL
no_packed_stills(__unused id self, __unused SEL selector)
{
	static bool said;

	if (!said) {
		said = true;
		say("hakios: cameracaptured: a photograph's buffers are 8-bit, not packed 10-bit\n");
	}
	return NO;
}

/*
 * No HDR photographs: with scheme 2 the still image pipeline put a BWHDRNode before the noise reduction wherever
 * the format says HDR (N104's do), and the node's sample buffer processor is the iPhone's, which is not here:
 * -[BWHDRNode _setupSampleBufferProcessor] read through NULL when the graph went live, and cameracaptured died of
 * it at every start of the camera (SIGSEGV, far 8; logs/092322-run.log in hakios-sm7325). A bracket of exposures
 * has nothing to fuse it here anyway. (The pipeline's configuration takes it with a direct setter, -setHdrSupported:,
 * which the runtime does not see: the format's answer is where it comes from.)
 */
static BOOL
no_hdr(__unused id self, __unused SEL selector)
{
	static bool said;

	if (!said) {
		said = true;
		say("hakios: cameracaptured: no HDR photographs (no HDR processor here)\n");
	}
	return NO;
}

/* A photograph's noise reduction (BWGNRNode) is the iPhone's and never hands the picture back: passed by */
static void
gnr_render(id self, __unused SEL selector, void *sample_buffer, __unused id input)
{
	id output = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("output"));

	if (output != nil) {
		((void (*)(id, SEL, void *))objc_msgSend)(output, sel_registerName("emitSampleBuffer:"), sample_buffer);
	}
}

/* No sample buffer at all (the silent audio source's) is not passed on: nodes take it into arrays and abort */
typedef void (*emit_fn)(id, SEL, void *);
static emit_fn original_emit;

static void
emit_sample_buffer(id self, SEL selector, void *sample_buffer)
{
	if (sample_buffer != NULL) {
		original_emit(self, selector, sample_buffer);
	}
}

/* The portrait filters' prewarming: nobody takes a portrait here */
static void
no_prewarm(__unused id self, __unused SEL selector, __unused unsigned version, __unused BOOL styles)
{
}

/*
 * A picture the Preview Scaler failed to turn (while the graph is built anew) makes the preview's sink take the pictures
 * back that wait in its CAImageQueue: called before there is a queue, CoreAnimation reads through NULL and the daemon dies.
 */
static void (*sink_dropped)(id, SEL, id, id);
static Ivar sink_queue;

static void
dropped_before_a_queue(id self, SEL selector, id sample, id input)
{
	if (*(void **)((char *)self + ivar_getOffset(sink_queue)) == NULL) {
		say("hakios: cameracaptured: a picture dropped before the preview had its queue: passed by\n");
		return;
	}
	sink_dropped(self, selector, sample, input);
}

/*
 * The photograph's encoder: HEIC is HEVC, and VideoToolbox here has only the iPhone's hardware HEVC encoders.
 * Apple's software codec (VCPHEVC.videocodec) has an encoder its own registration leaves out; it is
 * registered here, as the codec registers its decoder.
 */
static void
register_hevc_encoder(void)
{
	void *codec = dlopen("/System/Library/VideoCodecs/VCPHEVC.videocodec", RTLD_NOW | RTLD_LOCAL);
	void *vt = dlopen("/System/Library/Frameworks/VideoToolbox.framework/VideoToolbox", RTLD_NOW | RTLD_GLOBAL);
	void *create = codec != NULL ? dlsym(codec, "HEVCVideoEncoder_CreateInstance") : NULL;
	int (*register_encoder)(uint32_t, CFDictionaryRef, void *) = vt != NULL ? dlsym(vt, "VTRegisterVideoEncoderWithInfo") : NULL;
	CFStringRef *id_key = vt != NULL ? dlsym(vt, "kVTVideoEncoderList_EncoderID") : NULL;
	CFStringRef *name_key = vt != NULL ? dlsym(vt, "kVTVideoEncoderList_EncoderName") : NULL;
	CFStringRef *hardware_key = vt != NULL ? dlsym(vt, "kVTVideoEncoderList_IsHardwareAccelerated") : NULL;

	if (create == NULL || register_encoder == NULL || id_key == NULL || name_key == NULL || hardware_key == NULL) {
		say("hakios: cameracaptured: no software HEVC encoder to register\n");
		return;
	}
	const void *keys[] = { *id_key, *name_key, *hardware_key };
	const void *values[] = { CFSTR("com.apple.videotoolbox.videoencoder.hevc.vcp"), CFSTR("HEVC (VCPHEVC, software)"),
		kCFBooleanFalse };
	CFDictionaryRef info = CFDictionaryCreate(NULL, keys, values, 3, &kCFTypeDictionaryKeyCallBacks,
	    &kCFTypeDictionaryValueCallBacks);
	int status = register_encoder('hvc1', info, create);

	CFRelease(info);
	say("hakios: cameracaptured: the software HEVC encoder registered for 'hvc1' (%d)\n", status);
}

static bool
replace_class_method(const char *class_name, const char *selector, const char *types, IMP with, IMP *original)
{
	Class cls = objc_getClass(class_name);
	Method m = cls ? class_getClassMethod(cls, sel_registerName(selector)) : NULL;

	if (!types_are(m, types)) {
		say("hakios: cameracaptured: no +[%s %s] of type %s: left alone\n", class_name, selector, types);
		return false;
	}
	if (original != NULL) {
		*original = method_getImplementation(m);
	}
	method_setImplementation(m, with);
	return true;
}

static void
camera_init(void)
{
	IMP was;

	if (!replace_class_method("BWFigCaptureDeviceVendor", "sharedCaptureDeviceVendorWithDefaultDeviceCreateFunction:",
	    "@@:^?", (IMP)vendor_factory, &was)) {
		say("hakios: cameracaptured: the camera is left alone\n");
		return;
	}
	original_factory = (factory_fn)was;
	replace("FigVideoCaptureConnectionConfiguration", "videoStabilizationMethod", "i@:", (IMP)no_stabilization, NULL);
	replace("FigVideoCaptureConnectionConfiguration", "videoStabilizationType", "i@:", (IMP)no_stabilization, NULL);
	if (replace("BWAudioSourceNode", "start:", "B@:^@", (IMP)audio_source_start, &was)) {
		original_audio_start = (start_fn)was;
	}
	if (replace("FigCaptureStillImageSettings", "qualityPrioritization", "i@:", (IMP)quality_prioritization, &was)) {
		original_quality = (int_getter)was;
	}
	if (objc_getClass("FigCaptureSourceAttributes") != NULL) {
		if (replace("FigCaptureSourceAttributes", "stillImageNoiseReductionAndFusionScheme", "i@:", (IMP)fusion_scheme, &was)) {
			original_scheme = (int_getter)was;
		}
	} else if (replace("FigCaptureBaseStillImageSinkPipelineConfiguration", "setNoiseReductionAndFusionScheme:", "v@:i",
	    (IMP)set_fusion_scheme, &was)) {
		original_set_scheme = (int_setter)was;          /* (iOS 26) */
	}
	if (objc_getClass("FigCaptureSourceAttributes") == NULL &&
	    replace_class_method("NSDictionary", "dictionaryWithContentsOfURL:", "@@:@", (IMP)contents_of_url, &was)) {
		original_contents = (contents_fn)was;           /* (iOS 26) */
	}
	replace("FigCaptureSourceVideoFormat", "usesPacked10BitFirmwareStillImageOutputPixelFormat", "B@:",
	    (IMP)no_packed_stills, NULL);
	replace("FigCaptureSourceVideoFormat", "isHDRSupported", "B@:", (IMP)no_hdr, NULL);
	/*
	 * The ultra-wide's straightening is the iPhone's image processor's: asked of every one of its outputs, and with none that
	 * does it on both the preview's and the film's the source node has no outputs left (_updateOutputIDs, -12780: 0.5x stayed
	 * black, 23.12). It is not asked for.
	 */
	replace("FigCaptureSourceConfiguration", "geometricDistortionCorrectionEnabled", "B@:", (IMP)no_hdr, NULL);
	sink_queue = class_getInstanceVariable(objc_getClass("BWImageQueueSinkNode"), "_imageQueue");
	if (sink_queue != NULL) {
		replace("BWImageQueueSinkNode", "handleDroppedSample:forInput:", "v@:@@", (IMP)dropped_before_a_queue, (IMP *)&sink_dropped);
	}
	replace("BWGNRNode", "renderSampleBuffer:forInput:", "v@:^{}@", (IMP)gnr_render, NULL);
	if (replace("BWNodeOutput", "emitSampleBuffer:", "v@:^{}", (IMP)emit_sample_buffer, &was)) {
		original_emit = (emit_fn)was;
	}
	replace_class_method("BWCoreImageFilterRenderer", "prewarmPortraitFilterVersion:semanticStyleFilters:", "v@:IB",
	    (IMP)no_prewarm, NULL);
	live_frames_init(replace, say);
	register_hevc_encoder();
	say("hakios: cameracaptured: the camera is the kernel's (/dev/hakios-camera)\n");
}

/* CMCapture may come after this library: the methods are replaced once its classes are there */
static void
image_added(__unused const struct mach_header *header, __unused intptr_t slide)
{
	static bool done;

	if (done || objc_getClass("BWFigCaptureDeviceVendor") == NULL) {
		return;
	}
	done = true;
	if (objc_getClass("FigFlashlightLocal") == NULL) {
		if (torch >= 0) {
			flashlight_init_26();
		}
		if (camera) {
			camera_init();
		}
		return;
	}
	if (torch >= 0) {
		flashlight_init();
	}
	if (camera) {
		camera_init();
	}
}

/*
 * The daemon keeps the list of cameras and their formats (VideoCaptureSourceInfo) in the preferences domain
 * com.apple.cameracapture.volatile, and asks the device again only for another build of iOS: a camera added here was not
 * seen (23.12, the ultra-wide). The domain is emptied, as the daemon itself does when the device cannot be made, once for each
 * build of this library.
 */
static void
forget_cameras(void)
{
	const CFStringRef domain = CFSTR("com.apple.cameracapture.volatile"), mark = CFSTR("HakiosCameras"), ours = CFSTR(__DATE__ " " __TIME__);
	CFPropertyListRef was = CFPreferencesCopyValue(mark, domain, kCFPreferencesCurrentUser, kCFPreferencesAnyHost);
	const bool same = was != NULL && CFEqual(was, ours);
	CFArrayRef keys;

	if (was != NULL) {
		CFRelease(was);
	}
	if (same) {
		return;
	}
	keys = CFPreferencesCopyKeyList(domain, kCFPreferencesCurrentUser, kCFPreferencesAnyHost);
	if (keys != NULL) {
		CFPreferencesSetMultiple(NULL, keys, domain, kCFPreferencesCurrentUser, kCFPreferencesAnyHost);
		CFRelease(keys);
	}
	CFPreferencesSetValue(mark, ours, domain, kCFPreferencesCurrentUser, kCFPreferencesAnyHost);
	(void)CFPreferencesSynchronize(domain, kCFPreferencesCurrentUser, kCFPreferencesAnyHost);
}

__attribute__((constructor)) static void
capture_init(void)
{
	torch = open("/dev/hakios-torch", O_RDWR);
	camera = access("/dev/hakios-camera", F_OK) == 0;
	if (torch < 0 && !camera) {
		return;                 /* neither a flashlight (torch=3) nor a camera (cam=5) in the kernel: Apple's code */
	}
	if (camera && strcmp(getprogname(), "cameracaptured") == 0) {
		forget_cameras();
	}
	_dyld_register_func_for_add_image(image_added);
}

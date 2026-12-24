/*
 * The phone's cameras as Darwin's capture stack wants them: a FigCaptureDevice with two FigCaptureStreams,
 * the wide camera as the back camera and the front one as the front camera, made for mediaserverd's
 * BWFigCaptureDeviceVendor in place of the device Apple's H10ISP.mediacapture makes of the iPhone's ISP
 * (part of libhakios-media.dylib; inject_media.c gives the vendor our device's create function when
 * the kernel has a camera: cam=5).
 *
 * Both are CoreMedia "derived objects" (CMDerivedObjectCreate): a table of functions for the base
 * class (properties) and one for the device or stream class, as H10ISP's are laid out in Darwin 16.5:
 *   device  RequestStreams, RelinquishStreams (and a processing session and Pearl calibration, not here)
 *   stream  Start, Stop, AddAttachmentsToSampleBuffer
 * A stream's frames go to the capture graph through the blocks it is given in its property
 * "VideoOutputHandlers" ({ output: { PixelBufferHandler: ^(CVPixelBufferRef, CMTime) } }), for the
 * outputs "VideoOutputConfigurations" describes (the graph's own buffer pools) and "VideoOutputsEnabled"
 * switches on. A frame: read from the kernel's /dev/hakios-camera (RAW10), made into a picture by
 * camera_isp.c (exposure, white balance kept to the sensor's reference lights, the colour matrix and
 * lens shading of the camera's own tuning, gamma, zoom), one pixel buffer for each output, with the
 * metadata the graph keeps its frame statistics and its zoom by. The kernel gives one sensor's frames
 * at a time: a stream that starts stops the other's frames and has the kernel change sensors.
 *
 * The formats the streams offer are named as the iPhone X's cameras' are in CMCapture's
 * D22/AVCaptureSession.plist (FigCaptureStreamFormats, by the sensor sizes and frame rates the plist
 * matches them by), so that their AVCaptureDevice formats and session presets resolve: the pictures
 * are scaled from the sensor's frames to whatever size is asked for.
 *
 * The shutter: StillImageCaptureNow asks for one frame of the whole sensor on the StillImage output
 * (the time machine's TimeMachineSuspendNow/ResumeNow are taken and ignored). Focus, where there is
 * a lens motor (the wide camera's): by contrast, continuous, and on the window a tap gives (af_frame()).
 *
 * Everything asked of the device and the streams that is not answered here is said in mediaserverd's
 * log ("hakios: camera: ..."), once per property.
 */
#include <os/log.h>
#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <IOSurface/IOSurfaceRef.h>
#include <ctype.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <mach/mach_time.h>
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "camera_isp.h"
#include "camera_gpu.h"
#include <sys/mman.h>

void hakios_camera_say(const char *format, ...) __attribute__((format(printf, 1, 2)));

void
hakios_camera_say(const char *format, ...)
{
	char line[400];
	va_list ap;
	int n = snprintf(line, sizeof(line), "hakios: camera: ");

	va_start(ap, format);
	n += vsnprintf(line + n, sizeof(line) - (size_t)n, format, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 2) {
		n = sizeof(line) - 2;
	}
	line[n++] = '\n';
	write(2, line, (size_t)n);
	os_log(OS_LOG_DEFAULT, "%{public}s", line);         /* (launchd gives stderr to nobody on iOS 26) */
}
#define say hakios_camera_say

/* ---- CoreMedia's derived objects, as Darwin 16.5 lays them out ---------------------------------------- */

typedef struct OpaqueCMBaseObject *CMBaseObjectRef;
typedef const void *CMBaseClassID;

struct base_class {
	uint64_t        version;
	uint64_t        storage_size;
	Boolean         (*equal)(CMBaseObjectRef, CMBaseObjectRef);
	OSStatus        (*invalidate)(CMBaseObjectRef);
	void            (*finalize)(CMBaseObjectRef);
	CFStringRef     (*copy_debug_description)(CMBaseObjectRef);
	OSStatus        (*copy_property)(CMBaseObjectRef, CFStringRef, CFAllocatorRef, void *);
	OSStatus        (*set_property)(CMBaseObjectRef, CFStringRef, CFTypeRef);
	OSStatus        (*notification_barrier)(CMBaseObjectRef);
	const void *    protocols;
	const void *    reserved;
};
struct device_class {
	uint64_t        version;                /* 3 */
	void *          processing_session_create;
	OSStatus        (*request_streams)(CMBaseObjectRef, CFArrayRef, CFDictionaryRef);
	OSStatus        (*relinquish_streams)(CMBaseObjectRef, CFArrayRef, CFDictionaryRef);
	void *          pearl_calibration;
};
struct stream_class {
	uint64_t        version;                /* 2 */
	OSStatus        (*start)(CMBaseObjectRef);
	OSStatus        (*stop)(CMBaseObjectRef);
	OSStatus        (*add_attachments)(CMBaseObjectRef, CMSampleBufferRef, CFDictionaryRef);
};
struct vtable {
	const void *    reserved;
	const struct base_class *base;
	const void *    derived;
};

#define ERR_PARAM               (-12780)
#define ERR_NOT_AVAILABLE       (-12783)
#define ERR_UNSUPPORTED         (-12782)

static OSStatus (*derived_create)(CFAllocatorRef, const struct vtable *, CMBaseClassID, CMBaseObjectRef *);
static void *(*derived_storage)(CMBaseObjectRef);
static CMBaseClassID (*device_class_id)(void);
static CMBaseClassID (*stream_class_id)(void);
static CFStringRef port_back;           /* kFigCapturePortType_BackFacingCamera */
static CFStringRef port_wide;           /* kFigCapturePortType_BackFacingSuperWideCamera (NULL: no ultra-wide on this iOS) */
static CFStringRef port_front;          /* kFigCapturePortType_FrontFacingCamera */

/*
 * The frames' metadata: what H10ISP's stream attaches to every frame (a dictionary under
 * kFigCaptureSampleBufferAttachmentKey_MetadataDictionary, through the stream's
 * AddAttachmentsToSampleBuffer when the graph defers it), and what the capture device keeps its frame
 * statistics of. -[BWFrameStatisticsByPortType updateWithFrameMetadata:updateFocusDistance:] counts
 * a frame only for a buffer that has it, and -[BWFigVideoCaptureDevice
 * _stillImageCaptureInProgressSubstateForFrameStatisticsByPortType:...] puts a standard photograph
 * off until more than four frames have been counted (then only while AFStatus is 2, a coarse focus
 * scan): without it the shutter's capture was put off on every frame (the retry in
 * _updateStateUsingVideoSampleBuffer:fromCaptureStream:), for ever, and StillImageCaptureNow never
 * came. The dictionary goes on the pixel buffer too, and mutable, as the ISP's does: FigImageControl_Focus
 * (the device's camera controls, on every frame once the sample buffer has metadata) reads it from
 * the pixel buffer with no check that it is there -- CFDictionaryGetValue(NULL, ...): mediaserverd
 * died of SIGSEGV -- and adds its own keys to it. The keys are CoreMedia's; the values come from the
 * frame's header and our ISP's levels, in Apple's units where they are known (the exposure in seconds,
 * gains with 256 for 1x); lux and SNR are rough.
 */
enum {
	MD_PORT, MD_PTS, MD_EXPOSURE, MD_AGC, MD_ISP_DGAIN, MD_SENSOR_DGAIN, MD_ISO_BASE, MD_FRAME_RATE, MD_LUX, MD_SNR,
	MD_AF_STATUS, MD_FOCUSING, MD_AE_STABLE, MD_AE_LOCKED, MD_AWB_STABLE, MD_AWB_LOCKED, MD_AF_LOCKED, MD_ZOOM, MD_KEYS
};
static const char *const md_names[MD_KEYS] = {
	"kFigCaptureStreamMetadata_PortType", "kFigCaptureSampleBufferAttachmentKey_OriginalPresentationTimeStamp",
	"kFigCaptureStreamMetadata_ExposureTime", "kFigCaptureStreamMetadata_AGC", "kFigCaptureStreamMetadata_ispDGain",
	"kFigCaptureStreamMetadata_sensorDGain", "kFigCaptureStreamMetadata_ISOBase", "kFigCaptureStreamMetadata_CurrentFrameRate",
	"kFigCaptureStreamMetadata_LuxLevel", "kFigCaptureStreamMetadata_NormalizedSNR", "kFigCaptureStreamMetadata_AFStatus",
	"kFigCaptureStreamMetadata_FocusingMethod", "kFigCaptureStreamMetadata_AEStable", "kFigCaptureStreamMetadata_AELocked",
	"kFigCaptureStreamMetadata_AWBStable", "kFigCaptureStreamMetadata_AWBLocked", "kFigCaptureStreamMetadata_AFLocked",
	"kFigCaptureStreamMetadata_ZoomFactor",
};
static CFStringRef md_key[MD_KEYS];
static CFStringRef md_attachment;       /* kFigCaptureSampleBufferAttachmentKey_MetadataDictionary */

static bool
find_functions(void)
{
	CFStringRef *port;

	derived_create = dlsym(RTLD_DEFAULT, "CMDerivedObjectCreate");
	derived_storage = dlsym(RTLD_DEFAULT, "CMBaseObjectGetDerivedStorage");
	device_class_id = dlsym(RTLD_DEFAULT, "FigCaptureDeviceGetClassID");
	stream_class_id = dlsym(RTLD_DEFAULT, "FigCaptureStreamGetClassID");
	port = dlsym(RTLD_DEFAULT, "kFigCapturePortType_BackFacingCamera");
	port_back = port != NULL ? *port : NULL;
	port = dlsym(RTLD_DEFAULT, "kFigCapturePortType_FrontFacingCamera");
	port_front = port != NULL ? *port : NULL;
	port = dlsym(RTLD_DEFAULT, "kFigCapturePortType_BackFacingSuperWideCamera");
	port_wide = port != NULL ? *port : NULL;
	port = dlsym(RTLD_DEFAULT, "kFigCaptureSampleBufferAttachmentKey_MetadataDictionary");
	md_attachment = port != NULL ? *port : NULL;
	for (int i = 0; i < MD_KEYS; i++) {
		port = dlsym(RTLD_DEFAULT, md_names[i]);
		md_key[i] = port != NULL ? *port : NULL;
		if (md_key[i] == NULL) {
			say("%s is not there: the frames' metadata go without it", md_names[i]);
		}
	}
	if (md_attachment == NULL || md_key[MD_PORT] == NULL) {
		say("kFigCaptureSampleBufferAttachmentKey_MetadataDictionary or the port's key is not there: frames without "
		    "metadata, and the shutter will wait for ever");
		md_attachment = NULL;
	}
	if (derived_create == NULL || derived_storage == NULL || device_class_id == NULL || stream_class_id == NULL || port_back == NULL ||
	    port_front == NULL) {
		say("CoreMedia's or CMCapture's functions are not there: no camera");
		return false;
	}
	return true;
}

/* ---- what is asked and not answered: said once per name ------------------------------------------- */

static CFMutableSetRef said_names;
static pthread_mutex_t said_lock = PTHREAD_MUTEX_INITIALIZER;

static void
say_value(const char *what, CFStringRef key, CFTypeRef value)
{
	char name[160] = "?", text[300] = "";

	CFStringGetCString(key, name, sizeof(name), kCFStringEncodingUTF8);
	if (value != NULL) {
		CFStringRef d = CFCopyDescription(value);

		CFStringGetCString(d, text, sizeof(text), kCFStringEncodingUTF8);
		CFRelease(d);
		for (char *c = text; *c; c++) {
			*c = *c == '\n' ? ' ' : *c;
		}
	}
	say("%s %s%s%s", what, name, value ? " = " : "", text);
}

static void
say_once(const char *what, CFStringRef key, CFTypeRef value)
{
	CFStringRef tag = CFStringCreateWithFormat(NULL, NULL, CFSTR("%s %@"), what, key);

	pthread_mutex_lock(&said_lock);
	if (said_names == NULL) {
		said_names = CFSetCreateMutable(NULL, 0, &kCFTypeSetCallBacks);
	}
	bool first = !CFSetContainsValue(said_names, tag);

	CFSetAddValue(said_names, tag);
	pthread_mutex_unlock(&said_lock);
	CFRelease(tag);
	if (first) {
		say_value(what, key, value);
	}
}

/* ---- numbers and dictionaries ---------------------------------------------------------------------- */

static CFNumberRef
number_i(int64_t v)
{
	return CFNumberCreate(NULL, kCFNumberSInt64Type, &v);
}

static CFNumberRef
number_f(double v)
{
	return CFNumberCreate(NULL, kCFNumberDoubleType, &v);
}

static void
put(CFMutableDictionaryRef d, const char *key, CFTypeRef value)
{
	CFStringRef k = CFStringCreateWithCString(NULL, key, kCFStringEncodingUTF8);

	CFDictionarySetValue(d, k, value);
	CFRelease(k);
	CFRelease(value);
}

static CFDictionaryRef
new_dict(void)
{
	return CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
}

static bool
key_is(CFStringRef key, const char *name)
{
	char buffer[128];

	return CFStringGetCString(key, buffer, sizeof(buffer), kCFStringEncodingUTF8) && strcmp(buffer, name) == 0;
}

/* ---- what the device and the stream say they have ---------------------------------------------------- */

/*
 * The capture stack asks only for the properties an object lists in its "SupportedPropertiesDictionary"
 * ({ name: { PropertyType, ReadWriteStatus } }). Listed here: what is answered, and what is taken
 * (and, for now, mostly not acted on) without failing the graph that sets it.
 */
struct prop {
	const char *name, *type, *access;
};

static const struct prop stream_props[] = {
	{ "PortType", "String", "ReadOnly" }, { "UniqueID", "String", "ReadOnly" }, { "NonLocalizedName", "String", "ReadOnly" },
#ifdef HAKIOS_IOS27
	{ "ModuleInfo", "Collection", "ReadOnly" },             /* (cameras[].module_sensor_id) */
#endif
	{ "SupportedFormatsArray", "Collection", "ReadOnly" }, { "FocalLength", "Number", "ReadOnly" },
	{ "LensFNumber", "Number", "ReadOnly" }, { "PixelSize", "Number", "ReadOnly" },
	{ "MaxZoomFactor", "Number", "ReadOnly" }, { "SupportedColorSpaces", "Collection", "ReadOnly" },
	{ "HasAutoFocusPositionSensor", "Boolean", "ReadOnly" }, { "Clock", "Clock", "ReadOnly" },
	{ "FormatIndex", "Number", "ReadWrite" }, { "MinimumFrameRate", "Number", "ReadWrite" }, { "MaximumFrameRate", "Number", "ReadWrite" },
	{ "MaximumAllowedFrameRate", "Number", "ReadWrite" }, { "VideoOutputConfigurations", "Collection", "ReadWrite" },
	{ "VideoOutputsEnabled", "Collection", "ReadWrite" }, { "VideoOutputHandlers", "Collection", "WriteOnly" },
	{ "DeferAdditionOfAttachments", "Boolean", "ReadWrite" }, { "TorchLevel", "Number", "ReadWrite" },
	{ "HighCurrentTorchEnabled", "Boolean", "ReadWrite" }, { "ColorSpace", "Number", "ReadWrite" }, { "ZoomFactor", "Number", "ReadWrite" },
	{ "ExposureBias", "Number", "ReadWrite" }, { "DeviceOrientation", "Number", "ReadWrite" }, { "FlashMode", "Number", "ReadWrite" },
	{ "StillImageCaptureNow", "Collection", "WriteOnly" }, { "LockAENow", "Boolean", "WriteOnly" }, { "UnlockAENow", "Boolean", "WriteOnly" },
	{ "LockAWBNow", "Boolean", "WriteOnly" }, { "UnlockAWBNow", "Boolean", "WriteOnly" }, { "MaxIntegrationTime", "Number", "ReadWrite" },
	{ "AEMaxGain", "Number", "ReadWrite" }, { "AEMinGain", "Number", "ReadWrite" }, { "FaceDetectionEnabled", "Boolean", "ReadWrite" },
	{ "VideoRecordingInProgress", "Boolean", "ReadWrite" }, { "MemoryPoolID", "Number", "ReadWrite" },
	{ "ChromaNoiseReductionEnabled", "Boolean", "ReadWrite" }, { "TemporalNoiseReductionEnabled", "Boolean", "ReadWrite" },
	{ "MultipleOutputSupportEnabled", "Boolean", "ReadWrite" }, { "VideoOutputsColorInfo", "Collection", "ReadWrite" },
	{ "RegionOfInterestForCameraControls", "Collection", "ReadWrite" }, { "AEMeteringMode", "Number", "ReadWrite" },
	{ "MaxFrameCoalescingDuration", "Number", "ReadWrite" }, { "LimitAERange", "Boolean", "ReadWrite" },
	{ "TimeMachineSuspendNow", "Boolean", "WriteOnly" }, { "TimeMachineResumeNow", "Boolean", "WriteOnly" },
	/* focus (the wide camera's lens motor; see af_frame()) */
	{ "AutoFocusNow", "Collection", "WriteOnly" }, { "ContinuousAutoFocusNow", "Collection", "WriteOnly" },
	{ "FocusNow", "Collection", "WriteOnly" }, { "PeakTrackingFocusNow", "Collection", "WriteOnly" },
	{ "LockAFNow", "Boolean", "WriteOnly" }, { "ManualFocusNow", "Collection", "WriteOnly" },
	{ "AFWindowParams", "Collection", "ReadWrite" }, { "AutoFocusMode", "Number", "ReadWrite" },
}, device_props[] = {
	{ "StreamArray", "Collection", "ReadOnly" }, { "Clock", "Clock", "ReadOnly" }, { "ClientIsActive", "Boolean", "ReadWrite" },
	{ "SupportedSynchronizedStreamsGroups", "Collection", "ReadOnly" }, { "MemoryPoolID", "Number", "ReadWrite" },
};

static CFDictionaryRef
supported(const struct prop *p, size_t n)
{
	CFMutableDictionaryRef all = (CFMutableDictionaryRef)new_dict();

	for (size_t i = 0; i < n; i++) {
		CFMutableDictionaryRef one = (CFMutableDictionaryRef)new_dict();

		put(one, "PropertyType", CFStringCreateWithCString(NULL, p[i].type, kCFStringEncodingUTF8));
		put(one, "ReadWriteStatus", CFStringCreateWithCString(NULL, p[i].access, kCFStringEncodingUTF8));
		put(all, p[i].name, one);
	}
	return all;
}

/*
 * A stream format as the plist's matches it (csu_resolveFormatIndexForNamedStreamFormat): the sensor's
 * size, the frame rate ("MaxFrameRate", compared exactly), SIFR ("SIFREnabled", iOS 26/27), the front-end
 * scaler's output where the plist's format is an FES one; and the crop the picture is taken from (0: all
 * of the sensor), which the scalers' and the still image's native sizes are as well.
 */
struct fmt {
	int             width, height, fps;
	bool            sifr;
	int             fes_width, fes_height, crop_width, crop_height;
	int             sifr_binning;   /* SIFRBinningFactor (0: not told, taken as 1) */
};
#define FORMATS 6

/* ---- the formats ----------------------------------------------------------------------------------- */

#define PF_420F         0x34323066      /* '420f' */
#define PF_420V         0x34323076      /* '420v' */
#define PF_BGRA         0x42475241      /* 'BGRA' */

static CFDictionaryRef
output_info(int width, int height)
{
	CFMutableDictionaryRef o = (CFMutableDictionaryRef)new_dict();
	CFNumberRef pf[3] = { number_i(PF_420F), number_i(PF_420V), number_i(PF_BGRA) };
	CFArrayRef pfs = CFArrayCreate(NULL, (const void **)pf, 3, &kCFTypeArrayCallBacks);

	for (int i = 0; i < 3; i++) {
		CFRelease(pf[i]);
	}
	put(o, "SupportedPixelFormats", pfs);
	put(o, "NativeWidth", number_i(width));
	put(o, "NativeHeight", number_i(height));
	put(o, "MaxDownscaleFactor", number_f(32));
	put(o, "MaxScaleFactor", number_f(1));
	put(o, "MinScaleFactor", number_f(1.0 / 32));
	put(o, "OutputWidthAlignmentRequirement", number_i(16));
	return o;
}

static CFDictionaryRef
format(const struct fmt *spec, bool binned, double fov)
{
	CFMutableDictionaryRef f = (CFMutableDictionaryRef)new_dict(), outputs = (CFMutableDictionaryRef)new_dict();
	CMVideoFormatDescriptionRef fd = NULL;
	int sensor_width = spec->width, sensor_height = spec->height, max_fps = spec->fps;
	int crop_width = spec->crop_width ? spec->crop_width : sensor_width;
	int crop_height = spec->crop_height ? spec->crop_height : sensor_height;
	int scaler_width = spec->fes_width ? spec->fes_width : crop_width;
	int scaler_height = spec->fes_height ? spec->fes_height : crop_height;

	CMVideoFormatDescriptionCreate(NULL, PF_420F, sensor_width, sensor_height, NULL, &fd);
	if (fd != NULL) {
		put(f, "FormatDescription", fd);
	}
	put(f, "VideoMinFrameRate", number_f(2));
	put(f, "VideoMaxFrameRate", number_f(max_fps));
	put(f, "VideoIsBinned", CFRetain(binned ? kCFBooleanTrue : kCFBooleanFalse));
	put(f, "VideoBinningFactorHorizontal", number_i(binned ? 2 : 1));
	put(f, "VideoBinningFactorVertical", number_i(binned ? 2 : 1));
	put(f, "VideoFieldOfView", number_f(fov));
	put(f, "VideoMinIntegrationTime", number_i(100));
	put(f, "VideoMaxIntegrationTime", number_i(1000000 / 15));
	put(f, "VideoRawBitDepth", number_i(10));
	put(f, "VideoMaxWidth", number_i(sensor_width));
	put(f, "VideoMaxHeight", number_i(sensor_height));
	put(f, "Experimental", CFRetain(kCFBooleanFalse));
	put(f, "SensorWidth", number_i(sensor_width));
	put(f, "SensorHeight", number_i(sensor_height));
	put(f, "ISOBase", number_f(32));
	put(f, "DefaultAEMaxGain", number_f(64));

	/*
	 * The sensor crop geometry the capture-graph builder reads off this format to resolve non-zero
	 * output dimensions (confirmed by a hook: -[FigCaptureSourceVideoFormat sensorCropDimensions] /
	 * postGDCCropDimensions] return these). Everything spans the full sensor: no GDC crop.
	 */
	put(f, "SensorCropWidth", number_i(crop_width));
	put(f, "SensorCropHeight", number_i(crop_height));
	put(f, "PreGDCSensorCropWidth", number_i(crop_width));
	put(f, "PreGDCSensorCropHeight", number_i(crop_height));
	put(f, "PostGDCCropWidth", number_i(crop_width));
	put(f, "PostGDCCropHeight", number_i(crop_height));
	put(f, "GeometricDistortionCorrectedNativeWidth", number_i(crop_width));
	put(f, "GeometricDistortionCorrectedNativeHeight", number_i(crop_height));
	/* (iOS 26/27: what the plist's format is matched on besides the sizes and the frame rate) */
	if (spec->sifr) {
		put(f, "SIFREnabled", CFRetain(kCFBooleanTrue));
	}
	if (spec->sifr_binning) {
		put(f, "SIFRBinningFactor", number_i(spec->sifr_binning));
	}
	if (spec->fes_width) {
		put(f, "FrontEndScalerOutputWidth", number_i(spec->fes_width));
		put(f, "FrontEndScalerOutputHeight", number_i(spec->fes_height));
	}

	put(outputs, "PrimaryScaler", output_info(scaler_width, scaler_height));
	put(outputs, "SecondaryScaler", output_info(scaler_width, scaler_height));
	put(outputs, "StillImage", output_info(crop_width, crop_height));
	put(f, "SupportedOutputs", outputs);
	return f;
}

/* ---- the stream ------------------------------------------------------------------------------------- */

#define HELD    3               /* the moving pictures kept from the pool after they are given (see deliver) */

struct output {
	const char *    name;
	CFDictionaryRef config;                 /* from VideoOutputConfigurations */
	bool            enabled;
	bool            switched;               /* the graph has said so itself (VideoOutputsEnabled): until then the moving picture is given */
	void *          handler;                /* a block: ^(CVPixelBufferRef, CMTime) */
	bool            said_shape;
	uint64_t        delivered, refused;
	CVPixelBufferRef held[HELD];            /* the pictures given last, kept from the pool (see deliver) */
	unsigned        held_next;
	bool            said_pool;
	bool            said_lock;
};

static void let_go(struct output *out);

#define OUTPUTS 3
static const char *const output_names[OUTPUTS] = { "PrimaryScaler", "SecondaryScaler", "StillImage" };

#define MAX_ZOOM        16              /* (the most the iPhone X's wide camera zooms digitally) */

/*
 * The device's cameras, a stream each, as the iPhone X's are in CMCapture's D22/AVCaptureSession.plist
 * (its devices' uniqueIDs, and the stream formats its formats and presets are matched to by sensor size
 * and frame rate). Which of the phone's sensors is the back camera and which the front one is the
 * board's (camera { } darwin-sensor and darwin-front), and so is whether a sensor's pictures are upside down:
 * the kernel says it in every frame's header. It gives one sensor's frames at a time; a stream's frames
 * start with its own sensor's (see worker()).
 */

static const struct camera {
	bool            front;          /* the front camera (else the back one) */
	const char      *name, *unique_id;
	double          focal_length, f_number, pixel_size, fov;
	struct fmt      formats[FORMATS];       /* those there are (width 0 after the last) */
	/*
	 * The camera module's sensor, as ModuleInfo's "sensorID" (0: not answered). cameracaptured looks it up
	 * in CMCapture.framework/<the identity's model>/CameraSetup.plist (TuningParameters, "0x0503") for the
	 * camera's tuning and its camera information. Without it the camera had no information at all: no
	 * BaseZoomFactor, read as 0, which the preview stitcher divides by, so the preview's crop was NaN, the
	 * Preview Scaler's picture 16x16 and every transfer -21774 (a dark preview).
	 */
	uint32_t        module_sensor_id;
	/*
	 * The zoom the camera's own picture is at, in the units the graph asks in (ZoomFactor). With the identity an
	 * iPhone 11, Camera.app sees a dual wide camera: 1.0 is the ultra-wide's picture, and its "1x" asks the wide
	 * camera for 2.0 -- which was taken as a digital zoom of 2 on the wide sensor: every picture, the photograph too,
	 * the middle quarter of the sensor, and the preview made the slow way, bilinearly between cells, at 9 a second
	 * (28.11). 0: 1.
	 */
	double          base_zoom;
	uint32_t        sensor;         /* the kernel's own (0: the board's back or front one) */
	float           bend[4];        /* the lens's barrel (struct isp) */
} cameras[] = {
#if defined(HAKIOS_IOS26_D83)
	/*
	 * iOS 26 as an iPhone 15 Pro (iPhone16,1): D83's, from CMCapture.framework/D83/AVCaptureSession.plist, in this order "Photo",
	 * "Video-FullSensor-FES-30" (1080p and 720p at 30, the High preset), "Video-30" (UHD), "Video-4by3-Low-Resolution" (640x480), and the
	 * front camera's "Photo-3088x2316".
	 * The second is the photograph's ("Photo"'s FESCompanionFormats, which name no crop: the first that fits is taken -- it was the
	 * film's, and photographs were 4224x2640, less wide than the preview).
	 */
	{ false, "Back Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:0", 6.86, 1.8, 1.22, 73.0,
	  { { 4224, 3024, 60, true, 0, 0, 4032, 3024 }, { 4224, 3024, 30, true, 2464, 1764, 4032, 3024 },
	    { 4224, 3024, 30, true, 2464, 1764, 4224, 2640 },
	    { 4224, 2640, 30, true, 0, 0, 4224, 2640, 2 }, { 4224, 3024, 60, true, 1440, 1080, 4032, 3024 } }, 0x0803, 2.0 },
	{ true, "Front Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:1", 2.69, 1.9, 1.0, 80.0,
	  { { 4032, 3024, 30, true, 0, 0, 4032, 3024 }, { 4032, 3024, 30, true, 2112, 1584, 4032, 3024 },
	    { 4032, 3024, 30, true, 2112, 1584, 4032, 2520 },
	    { 4032, 2528, 30, true, 0, 0, 4032, 2520 }, { 4032, 3024, 60, false, 1136, 852, 4032, 3024 },
	    { 4032, 3024, 30, true, 0, 0, 3088, 2316 } }, 0x0714, 1.0 },
	/*
	 * The ultra-wide, a camera of its own: no "Back Dual Wide Camera" (two streams in step), so Camera.app changes from one to
	 * the other for its 0.5x, as it does for slow motion (CAMZoomControlUtilities shouldEmulateWideDualCameraZoomForMode:).
	 */
	{ false, "Back Ultra Wide Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:5", 2.22, 2.2, 1.0, 108.0,
	  { { 4224, 3024, 60, true, 0, 0, 4032, 3024 }, { 4224, 3024, 30, true, 2464, 1764, 4032, 3024 },
	    { 4224, 3024, 30, true, 2464, 1764, 4224, 2640 },
	    { 4224, 2640, 30, true, 0, 0, 4224, 2640, 2 }, { 4224, 3024, 60, true, 1440, 1080, 4032, 3024 } }, 0x0633, 1.0, 3,
	  /* measured 23.12 on nine straight edges of a photograph (tools/cam/bend.py: 15 pixels of bow became 1); 0.988 keeps the
	   * top and bottom edges on the sensor */
	  { 0.988f, 0.2242f, -0.6843f, 0.3806f } },
#elif defined(HAKIOS_IOS27)
	/*
	 * Darwin 26/27: the identity is an iPhone 11 (iPhone12,1), so the formats are N104's, from
	 * CMCapture.framework/N104/AVCaptureSession.plist: "Photo", "Video-FullSensor-FES-30" (1080p and 720p at
	 * 30 and the High preset), "Video-60" (back) or "Video-30" (front: UHD). None of D22's would match.
	 */
	{ false, "Back Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:0", 4.25, 1.8, 1.4, 68.0,
	  { { 4224, 3168, 60, true, 0, 0, 4032, 3024 }, { 4224, 3168, 30, true, 2304, 1728, 4224, 2376 },
	    { 4224, 2384, 60, true, 0, 0, 4224, 2376 } }, 0x0503, 2.0 },  /* N104's DefaultSensorIDs; the ultra-wide's 0.5x */
	{ true, "Front Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:1", 2.71, 2.2, 1.0, 70.0,
	  { { 4032, 3024, 30, true, 0, 0, 4032, 3024 }, { 4032, 3024, 30, true, 2112, 1584, 4032, 2268 },
	    { 4032, 2272, 30, true, 0, 0, 4032, 2268 } }, 0x0514, 1.0 },
#else
	{ false, "Back Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:0", 4.0, 1.8, 1.22, 65.0,
	  { { 4032, 3024, 30 }, { 4224, 2376, 60 } } },        /* "Photo", "Video-60" */
	{ true, "Front Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:1", 2.87, 2.2, 1.0, 70.0,
	  { { 3088, 2320, 30 }, { 3840, 2160, 30 } } },        /* "Photo", "Video-30" */
#endif
};

/* the kernel's sensor whose frames a camera shows: the board's; a phone with no front camera gives the back one's */
static uint32_t
sensor_of(const struct camera *camera, const struct hakios_camera_frame *head)
{
	if (camera->sensor != 0) {
		return camera->sensor;
	}
	return camera->front && head->darwin_front != HAKIOS_CAMERA_NONE ? head->darwin_front : head->darwin_back;
}

struct stream {
	CFArrayRef      formats;
	CFDictionaryRef supported;
	CFDictionaryRef colour_info;    /* from VideoOutputsColorInfo */
	CFDictionaryRef metadata;       /* the last frame's (frame_metadata()), for a buffer that has none of its own */
	pthread_mutex_t metadata_lock;  /* (not `lock': AddAttachmentsToSampleBuffer may come while a frame is given out) */
	unsigned        stills_wanted;  /* photographs asked for by StillImageCaptureNow, not yet given */
	int             format_index;
	double          min_fps, max_fps;
	float           zoom;           /* ZoomFactor: the picture is the middle 1/zoom of the sensor each way */
	float           zoom_asked;     /* ...and the ZoomFactor itself, in the graph's units (cameras[].base_zoom) */
	const struct camera *camera;
	CFStringRef     port;
	bool            af_now;         /* a focus asked for (AutoFocusNow and the like): a search at the next frame */
	bool            af_locked;      /* LockAFNow: no search but one asked for */
	float           af_window[4];   /* AFWindowParams: where to focus, as fractions of the frame (x0, y0, x1, y1) */
	struct output   out[OUTPUTS];
	pthread_mutex_t lock;
	pthread_t       worker;
	/* (running and worker_started change only under run_lock, in the starts and stops: see stream_begin()) */
	bool            running;        /* the worker is to go on: false asks it to end */
	bool            worker_started; /* there is a worker to be joined */
	bool            worker_done;    /* the worker has ended, by itself or asked to: set by the worker alone, as it ends */
	volatile bool   graph_running;  /* the capture graph has started this stream: frames may be given out */
	int             torch;
	uint64_t        frames, stills_given;
	uint32_t        stills_pending;         /* photographs on their own queue, not made yet (still_queue) */
};

static struct stream *
stream_of(CMBaseObjectRef o)
{
	return derived_storage(o);
}

static int
output_index(CFStringRef name)
{
	for (int i = 0; i < OUTPUTS; i++) {
		if (key_is(name, output_names[i])) {
			return i;
		}
	}
	return -1;
}

static OSStatus
stream_copy_property(CMBaseObjectRef o, CFStringRef key, CFAllocatorRef allocator, void *out)
{
	struct stream *s = stream_of(o);
	CFTypeRef value = NULL;

	(void)allocator;
	if (key_is(key, "PortType")) {
		value = CFRetain(s->port);
	} else if (key_is(key, "ModuleInfo") && s->camera->module_sensor_id != 0) {
		CFMutableDictionaryRef info = (CFMutableDictionaryRef)new_dict();

		put(info, "sensorID", number_i(s->camera->module_sensor_id));
		/*
		 * With a sensor known, the motion processing (FigMotionProcessingUtilities) asks the module's lens,
		 * focus actuator and stabilisation integrator as well, and fails the stream's start without them
		 * ("lensIDcf && actuatorIDcf && integratorIDcf", -12783: the session never ran). The tuning's
		 * FocalLengthCharacterization knows lens 1 with actuator 1 on the back camera, and lens 1 with none
		 * (a fixed focus) on the front one.
		 */
		put(info, "ModuleLensID", number_i(1));
		put(info, "ModuleActuatorID", number_i(port_front != NULL && CFEqual(s->port, port_front) ? 0 : 1));
		put(info, "ModuleIntegratorID", number_i(1));
		value = info;
	} else if (key_is(key, "UniqueID") || key_is(key, "ModelID")) {
		value = CFStringCreateWithCString(NULL, s->camera->unique_id, kCFStringEncodingUTF8);
	} else if (key_is(key, "NonLocalizedName") || key_is(key, "LocalizedName")) {
		value = CFStringCreateWithCString(NULL, s->camera->name, kCFStringEncodingUTF8);
	} else if (key_is(key, "Manufacturer")) {
		value = CFRetain(CFSTR("Apple Inc."));
	} else if (key_is(key, "SupportedFormatsArray")) {
		value = CFRetain(s->formats);
	} else if (key_is(key, "FormatIndex")) {
		value = number_i(s->format_index);
	} else if (key_is(key, "MinimumFrameRate")) {
		value = number_f(s->min_fps);
	} else if (key_is(key, "MaximumFrameRate")) {
		value = number_f(s->max_fps);
	} else if (key_is(key, "Clock")) {
		value = CFRetain(CMClockGetHostTimeClock());
	} else if (key_is(key, "TorchLevel") || key_is(key, "ExposureBias")) {
		value = number_f(0);
	} else if (key_is(key, "VideoOutputConfigurations") || key_is(key, "VideoOutputsEnabled")) {
		/*
		 * ReadWrite, but the capture-graph builder READS these back while it builds the graph
		 * (BWMultiStreamCameraSourceNode's _updateOutputsStorage does a getProperty: for
		 * VideoOutputConfigurations, not IfSupported:), and a failed read tears the graph down. Return
		 * what each output holds now.
		 */
		bool configs = key_is(key, "VideoOutputConfigurations");
		CFMutableDictionaryRef d = (CFMutableDictionaryRef)new_dict();

		pthread_mutex_lock(&s->lock);
		for (int i = 0; i < OUTPUTS; i++) {
			CFStringRef name = CFStringCreateWithCString(NULL, output_names[i], kCFStringEncodingUTF8);

			if (configs) {
				if (s->out[i].config != NULL) {
					CFDictionarySetValue(d, name, s->out[i].config);
				}
			} else {
				CFDictionarySetValue(d, name, s->out[i].enabled ? kCFBooleanTrue : kCFBooleanFalse);
			}
			CFRelease(name);
		}
		pthread_mutex_unlock(&s->lock);
		value = d;
	} else if (key_is(key, "VideoOutputsColorInfo")) {
		/*
		 * ReadWrite, and the capture graph READS it before it starts the session:
		 * -[BWMultiStreamCameraSourceNode _verifyColorSpacePropertiesForAllOutputs] does a
		 * getProperty:error: for it, and an error there fails the session's transition to running
		 * and tears the whole graph down again. For each output whose colour space the node has set
		 * (0 is "unset"; 1 is sRGB, Rec. 709 primaries and transfer with the 601 matrix), the
		 * pixel buffer attachments of that colour space must equal this property's entry for the
		 * output, key for key. On iOS 26/27 the still image output always has one (sRGB, the iPhone
		 * 11's 12 MP format uses packed 10-bit stills), and with no entry for it every start of the
		 * session failed there (BWMultiStreamCameraSourceNode.m:15630, err -12780: some 160 tries a
		 * run, the preview black, no photograph): H10ISP gives an entry for every output, as here --
		 * the attachments this stream's buffers carry (see deliver()), its only colour space.
		 */
		CFMutableDictionaryRef all = (CFMutableDictionaryRef)new_dict();
		const void *keys[] = { kCVImageBufferColorPrimariesKey, kCVImageBufferYCbCrMatrixKey, kCVImageBufferTransferFunctionKey };
		const void *values[] = { kCVImageBufferColorPrimaries_ITU_R_709_2, kCVImageBufferYCbCrMatrix_ITU_R_601_4,
					 kCVImageBufferTransferFunction_ITU_R_709_2 };
		CFDictionaryRef one = CFDictionaryCreate(NULL, keys, values, 3, &kCFTypeDictionaryKeyCallBacks,
		    &kCFTypeDictionaryValueCallBacks);

		for (int i = 0; i < OUTPUTS; i++) {
			put(all, output_names[i], CFRetain(one));
		}
		put(all, "IntermediateTap", CFRetain(one));
		CFRelease(one);
		value = all;
	} else if (key_is(key, "SupportedPropertiesDictionary")) {
		value = CFRetain(s->supported);
	} else if (key_is(key, "FocalLength")) {
		value = number_f(s->camera->focal_length);     /* (the iPhone X's cameras', in millimetres) */
	} else if (key_is(key, "LensFNumber")) {
		value = number_f(s->camera->f_number);
	} else if (key_is(key, "PixelSize")) {
		/*
		 * The capture-graph builder REQUIRES this of the stream: -[BWFigVideoCaptureStream
		 * initWithCaptureStream:...] does a getProperty: (not IfSupported:) for it, and without it the
		 * init fails, so FigVideoCaptureSourcesActivateAndCreateDevices errors and the graph is never
		 * built. The sensor's pixel pitch in micrometres (the iPhone X cameras'); any value in
		 * (0, 100) is accepted.
		 */
		value = number_f(s->camera->pixel_size);
	} else if (key_is(key, "MaxZoomFactor")) {
		value = number_f(MAX_ZOOM);
	} else if (key_is(key, "ZoomFactor")) {
		value = number_f(s->zoom);
	} else if (key_is(key, "SupportedColorSpaces")) {
		CFNumberRef srgb = number_i(0);

		value = CFArrayCreate(NULL, (const void **)&srgb, 1, &kCFTypeArrayCallBacks);
		CFRelease(srgb);
	} else if (key_is(key, "ColorSpace") || key_is(key, "DeviceOrientation") || key_is(key, "FlashMode")) {
		value = number_i(0);
	} else if (key_is(key, "HasAutoFocusPositionSensor") || key_is(key, "HighCurrentTorchEnabled") ||
	    key_is(key, "DeferAdditionOfAttachments")) {
		value = CFRetain(kCFBooleanFalse);
	} else if (key_is(key, "AEMaxGain")) {
		/*
		 * Listed in the supported properties, so asked for with IfSupported: at the stream's start, where an
		 * error is a failure (iOS 26/27). The format's own limits: 64x the most gain, 1x the least, the
		 * longest exposure a fifteenth of a second, and the frame rate the format's.
		 */
		value = number_f(64);
	} else if (key_is(key, "AEMinGain")) {
		value = number_f(1);
	} else if (key_is(key, "MaxIntegrationTime")) {
		value = number_i(1000000 / 15);
	} else if (key_is(key, "MaximumAllowedFrameRate")) {
		value = number_f(s->max_fps);
	} else {
		say_once("stream: no answer for", key, NULL);
		return ERR_NOT_AVAILABLE;
	}
	*(CFTypeRef *)out = value;
	return 0;
}

static void torch_set(struct stream *s, CFTypeRef value);

static double
dict_number(CFDictionaryRef d, const char *name, double otherwise)
{
	CFStringRef k = CFStringCreateWithCString(NULL, name, kCFStringEncodingUTF8);
	CFTypeRef v = CFDictionaryGetValue(d, k);
	double n = otherwise;

	CFRelease(k);
	if (v != NULL && CFGetTypeID(v) == CFNumberGetTypeID()) {
		CFNumberGetValue(v, kCFNumberDoubleType, &n);
	}
	return n;
}

/* AFWindowParams: the first window, as fractions of the frame; none (or not one) is the middle */
static void
af_window(struct stream *s, CFTypeRef value)
{
	CFDictionaryRef w = NULL;
	double x0, y0, width, height;

	if (value != NULL && CFGetTypeID(value) == CFArrayGetTypeID() && CFArrayGetCount(value) > 0) {
		w = CFArrayGetValueAtIndex(value, 0);
	}
	if (w == NULL || CFGetTypeID(w) != CFDictionaryGetTypeID() || !((width = dict_number(w, "width", 0)) > 0) ||
	    !((height = dict_number(w, "height", 0)) > 0)) {
		s->af_window[0] = s->af_window[1] = 0.3f;
		s->af_window[2] = s->af_window[3] = 0.7f;
		return;
	}
	x0 = dict_number(w, "hStart", 0) / 1000;
	y0 = dict_number(w, "vStart", 0) / 1000;
	/* (at most the whole frame: isp_sharpness() takes fractions of it, and a NaN start is its left or top) */
	width = width > 1000 ? 1 : width / 1000;
	height = height > 1000 ? 1 : height / 1000;
	x0 = isnan(x0) ? 0 : x0;
	y0 = isnan(y0) ? 0 : y0;
	/* (at least a tenth of the frame each way, about the middle of what was asked) */
	if (width < 0.1) {
		x0 -= (0.1 - width) / 2;
		width = 0.1;
	}
	if (height < 0.1) {
		y0 -= (0.1 - height) / 2;
		height = 0.1;
	}
	x0 = x0 < 0 ? 0 : x0 + width > 1 ? 1 - width : x0;
	y0 = y0 < 0 ? 0 : y0 + height > 1 ? 1 - height : y0;
	s->af_window[0] = (float)x0;
	s->af_window[1] = (float)y0;
	s->af_window[2] = (float)(x0 + width);
	s->af_window[3] = (float)(y0 + height);
}

static OSStatus
stream_set_property(CMBaseObjectRef o, CFStringRef key, CFTypeRef value)
{
	struct stream *s = stream_of(o);

	if (key_is(key, "FormatIndex")) {
		int64_t i = 0;

		if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
			CFNumberGetValue(value, kCFNumberSInt64Type, &i);
		}
		if (i < 0 || i >= CFArrayGetCount(s->formats)) {
			return ERR_PARAM;
		}
		s->format_index = (int)i;
		say("stream: format %lld", (long long)i);
		return 0;
	}
	if (key_is(key, "ZoomFactor")) {
		/*
		 * The zoom: the camera's pictures -- moving and still alike -- made of the middle of the sensor
		 * (src/camera_isp.c, crop()), as the iPhone's ISP crops for it. Digital: no more detail than
		 * that part of the sensor has.
		 */
		double zoom = 1;

		if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
			CFNumberGetValue(value, kCFNumberDoubleType, &zoom);
		}
		/* (in the sensor's own terms: what the graph asked over the camera's base zoom, never less than the whole sensor;
		 * NaN: 1, not a NaN crop) */
		double base = s->camera->base_zoom > 0 ? s->camera->base_zoom : 1;

		s->zoom_asked = (float)zoom;
		zoom = zoom / base;
		zoom = !(zoom >= 1) ? 1 : zoom > MAX_ZOOM ? MAX_ZOOM : zoom;
		if (fabs(zoom - s->zoom) >= 0.25 || (zoom == 1) != (s->zoom == 1)) {
			say("stream: zoom %.2fx asked, %.2fx of the sensor", s->zoom_asked, zoom);
		}
		s->zoom = (float)zoom;
		return 0;
	}
	if (key_is(key, "MinimumFrameRate") || key_is(key, "MaximumFrameRate")) {
		double fps = 0;

		if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
			CFNumberGetValue(value, kCFNumberDoubleType, &fps);
		}
		*(key_is(key, "MinimumFrameRate") ? &s->min_fps : &s->max_fps) = fps;
		say_once("stream: set", key, value);
		return 0;
	}
	if (key_is(key, "VideoOutputConfigurations") || key_is(key, "VideoOutputsEnabled") || key_is(key, "VideoOutputHandlers")) {
		bool configs = key_is(key, "VideoOutputConfigurations"), enabled = key_is(key, "VideoOutputsEnabled");

		say_once("stream: set", key, value);
		if (value == NULL || CFGetTypeID(value) != CFDictionaryGetTypeID()) {
			return 0;
		}
		pthread_mutex_lock(&s->lock);
		CFIndex n = CFDictionaryGetCount(value);
		const void **keys = calloc((size_t)n + 1, sizeof(void *)), **values = calloc((size_t)n + 1, sizeof(void *));

		CFDictionaryGetKeysAndValues(value, keys, values);
		for (CFIndex i = 0; i < n; i++) {
			int k = CFGetTypeID(keys[i]) == CFStringGetTypeID() ? output_index(keys[i]) : -1;
			struct output *out;

			if (k < 0) {
				say_once("stream: an output not here:", keys[i], NULL);
				continue;
			}
			out = &s->out[k];
			if (configs) {
				if (out->config != NULL) {
					CFRelease(out->config);
				}
				let_go(out);
				out->config = CFGetTypeID(values[i]) == CFDictionaryGetTypeID() ? CFRetain(values[i]) : NULL;
			} else if (enabled) {
				int64_t on = 1;

				if (CFGetTypeID(values[i]) == CFBooleanGetTypeID()) {
					on = CFBooleanGetValue(values[i]);
				} else if (CFGetTypeID(values[i]) == CFNumberGetTypeID()) {
					CFNumberGetValue(values[i], kCFNumberSInt64Type, &on);
				}
				/*
				 * The graph's own gate: off as its source node stops, on as it starts, while the sensor runs on. A picture
				 * given between the two (the handlers are set as the next graph is built) took the mark of the new format
				 * with it before anything behind it listened: the configuration never came to life -- the preview blurred,
				 * the shutter dead, and after 10 s the daemon ended itself (from video back to photographs)
				 */
				if (out->enabled != (on != 0) || !out->switched) {
					say("stream: %s %s", out->name, on != 0 ? "on" : "off");
				}
				out->enabled = on != 0;
				out->switched = true;
			} else {
				CFTypeRef h = CFGetTypeID(values[i]) == CFDictionaryGetTypeID() ?
				    CFDictionaryGetValue(values[i], CFSTR("PixelBufferHandler")) : NULL;

				/*
				 * (the graph takes its handlers back with NSNull, as it stops and while frames still come: called as a
				 * block that was a jump to 0, and cameracaptured died at each change from photographs to video)
				 */
				if (out->handler != NULL) {
					CFRelease(out->handler);
				}
				out->handler = h != NULL && h != kCFNull ? (void *)CFRetain(h) : NULL;
			}
		}
		free(keys);
		free(values);
		pthread_mutex_unlock(&s->lock);
		return 0;
	}
	if (key_is(key, "StillImageCaptureNow")) {
		/*
		 * The shutter: the capture graph's still image coordinator asks for a photograph by writing
		 * this, with what it wants of it (how many pictures, the flash, the settings' number by which
		 * it will know the frames again). One frame of the sensor goes to the StillImage output for
		 * each ask.
		 */
		pthread_mutex_lock(&s->lock);
		s->stills_wanted++;
		pthread_mutex_unlock(&s->lock);
		say_once("stream: a photograph asked for", key, value);
		return 0;
	}
	if (key_is(key, "VideoOutputsColorInfo")) {
		pthread_mutex_lock(&s->lock);
		if (s->colour_info != NULL) {
			CFRelease(s->colour_info);
		}
		s->colour_info = value != NULL && CFGetTypeID(value) == CFDictionaryGetTypeID() ? CFRetain(value) : NULL;
		pthread_mutex_unlock(&s->lock);
		return 0;
	}
	if (key_is(key, "TorchLevel")) {
		torch_set(s, value);
		return 0;
	}
	if (key_is(key, "AutoFocusNow") || key_is(key, "ContinuousAutoFocusNow") || key_is(key, "FocusNow") ||
	    key_is(key, "PeakTrackingFocusNow") || key_is(key, "LockAFNow") || key_is(key, "ManualFocusNow") ||
	    key_is(key, "AFWindowParams") || key_is(key, "AutoFocusMode")) {
		/*
		 * Camera.app's tap: AutoFocusMode "AutoFocusModeWeightedSum", AFWindowParams an array of
		 * { hStart, vStart, width, height, weight } in thousandths of the frame (the first window is
		 * the one taken here; an empty value is the middle), then AutoFocusNow (true). LockAFNow
		 * keeps the lens where it is until focus is asked for again.
		 */
		if (!key_is(key, "AFWindowParams") || (value != NULL && CFGetTypeID(value) == CFArrayGetTypeID() &&
		    CFArrayGetCount(value) > 0)) {
			say_value("stream: focus:", key, value);        /* (an empty window, the middle: often, unsaid) */
		}
		if (key_is(key, "AFWindowParams")) {
			af_window(s, value);
		} else if (key_is(key, "LockAFNow")) {
			s->af_locked = true;
		} else if (key_is(key, "AutoFocusNow") || key_is(key, "ContinuousAutoFocusNow") || key_is(key, "FocusNow") ||
		    key_is(key, "PeakTrackingFocusNow")) {
			s->af_locked = false;
			s->af_now = true;
		}
		return 0;
	}
	say_once("stream: set (not used)", key, value);
	return 0;
}

/* the flashlight: TorchLevel (0 to 1) as thousandths to the kernel's /dev/hakios-torch (torch=3) */
static void
torch_set(struct stream *s, CFTypeRef value)
{
	float level = 0;
	uint32_t thousandths;

	if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
		CFNumberGetValue(value, kCFNumberFloatType, &level);
	}
	level = level < 0 ? 0 : level > 1 ? 1 : level;
	thousandths = (uint32_t)(level * 1000 + 0.5f);
	if (s->torch < 0) {
		s->torch = open("/dev/hakios-torch", O_WRONLY);
	}
	if (s->torch < 0 || write(s->torch, &thousandths, sizeof(thousandths)) != (ssize_t)sizeof(thousandths)) {
		say("the flashlight at %u of 1000 NOT TAKEN (no /dev/hakios-torch)", thousandths);
	} else {
		say("the flashlight at %u of 1000", thousandths);
	}
}

/* ---- the frames ------------------------------------------------------------------------------------- */

struct render_job {
	const struct isp *isp;
	const struct hakios_camera_frame *f;
	const uint8_t *raw;
	CVPixelBufferRef pb;
	uint8_t *unbent;                /* the photograph as the sensor saw it, to be straightened into pb (or NULL) */
	uint32_t format, width, height, pieces;
	bool still;                     /* the photograph: every pixel of the sensor (isp_render_still_nv12) */
	volatile uint32_t done;         /* pieces finished (see the wait after dispatch_apply_f) */
	volatile uint64_t busy;         /* the pieces' time, summed (against the job's own: how many cores it had) */
	volatile uint64_t cpu_ns;       /* ...and the processor time they had (the rest of `busy' was waiting for a core) */
};

static uint64_t render_wall, render_busy, render_cpu_ns;   /* (the moving picture's jobs since the last "timing:" line) */

static void
render_piece(void *context, size_t i)
{
	struct render_job *j = context;
	uint32_t rows = (j->height + j->pieces - 1) / j->pieces, first = (uint32_t)i * rows, end = first + rows;
	uint64_t t0 = mach_absolute_time(), c0 = clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID);

	first &= ~1u;
	end = i + 1 == j->pieces ? j->height : end & ~1u;
	if (j->format == PF_BGRA) {
		isp_render_bgra(j->isp, j->f, j->raw, CVPixelBufferGetBaseAddress(j->pb), CVPixelBufferGetBytesPerRow(j->pb), j->width,
		    j->height, first, end);
	} else if (j->still) {
		const bool here = j->unbent != NULL;

		isp_render_still_nv12(j->isp, j->f, j->raw, here ? j->unbent : CVPixelBufferGetBaseAddressOfPlane(j->pb, 0),
		    here ? j->width : CVPixelBufferGetBytesPerRowOfPlane(j->pb, 0),
		    here ? j->unbent + (size_t)j->width * j->height : CVPixelBufferGetBaseAddressOfPlane(j->pb, 1),
		    here ? j->width : CVPixelBufferGetBytesPerRowOfPlane(j->pb, 1), j->width, j->height, first, end, j->format == PF_420V);
	} else {
		isp_render_nv12(j->isp, j->f, j->raw, CVPixelBufferGetBaseAddressOfPlane(j->pb, 0), CVPixelBufferGetBytesPerRowOfPlane(j->pb, 0),
		    CVPixelBufferGetBaseAddressOfPlane(j->pb, 1), CVPixelBufferGetBytesPerRowOfPlane(j->pb, 1), j->width, j->height, first, end,
		    j->format == PF_420V);
	}
	__atomic_fetch_add(&j->busy, mach_absolute_time() - t0, __ATOMIC_RELAXED);
	__atomic_fetch_add(&j->cpu_ns, clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID) - c0, __ATOMIC_RELAXED);
	__atomic_fetch_add(&j->done, 1, __ATOMIC_RELEASE);
}

/* the photograph straightened, once every piece of it is there */
static void
unbend_piece(void *context, size_t i)
{
	struct render_job *j = context;
	const uint32_t rows = ((j->height + j->pieces - 1) / j->pieces + 1) & ~1u, first = (uint32_t)i * rows,
	    end = first + rows > j->height ? j->height : first + rows;

	if (first < end) {
		isp_unbend_nv12(j->isp, j->f, j->unbent, j->unbent + (size_t)j->width * j->height, j->width,
		    CVPixelBufferGetBaseAddressOfPlane(j->pb, 0), CVPixelBufferGetBytesPerRowOfPlane(j->pb, 0),
		    CVPixelBufferGetBaseAddressOfPlane(j->pb, 1), CVPixelBufferGetBytesPerRowOfPlane(j->pb, 1), j->width, j->height, first, end);
	}
}

static CVPixelBufferRef
output_buffer(struct output *out)
{
	CVPixelBufferPoolRef pool = NULL;
	CVPixelBufferRef pb = NULL;
	CFTypeRef value = out->config != NULL ? CFDictionaryGetValue(out->config, CFSTR("BufferPool")) : NULL;

	/*
	 * The graph makes the pool itself and hands it over in the output's configuration
	 * (kFigCaptureStreamVideoOutputConfigurationKey_BufferPool), sized and laid out as the node
	 * behind the output wants it (an IOSurface each, extra rows at the bottom where a scaler wants
	 * them, as few buffers as the node holds at once) -- there is nothing for this side to choose,
	 * and a buffer of our own making is not one the graph would take. The configuration carries no
	 * width or height: the pool's buffers have them.
	 */
	if (value != NULL && CFGetTypeID(value) == CVPixelBufferPoolGetTypeID()) {
		pool = (CVPixelBufferPoolRef)value;
	}
	if (pool == NULL) {
		if (!out->said_shape) {
			out->said_shape = true;
			say("%s: no pool of the graph's in the configuration: no pictures", out->name);
		}
		return NULL;
	}
	for (unsigned i = 0; CVPixelBufferPoolCreatePixelBuffer(NULL, pool, &pb) != kCVReturnSuccess && i < HELD; i++) {
		/* a pool that will not grow that far: the oldest picture kept is the one to have */
		unsigned oldest = (out->held_next + i) % HELD;

		if (out->held[oldest] != NULL) {
			CVPixelBufferRelease(out->held[oldest]);
			out->held[oldest] = NULL;
		}
		if (!out->said_pool) {
			out->said_pool = true;
			say("%s: the graph's pool will not grow by %u: fewer pictures kept", out->name, HELD);
		}
	}
	if (pb == NULL) {
		/*
		 * The preview pool holds one buffer (MinimumBufferCount 1): while the graph still has it,
		 * there is none to be had, and this frame is not given out. Said at most every 300th frame.
		 */
		if (out->refused++ % 300 == 0) {
			say("%s: the graph's pool has no buffer to spare (%llu frames so)", out->name,
			    (unsigned long long)out->refused);
		}
		return NULL;
	}
	return pb;
}

typedef void (^pixel_buffer_handler)(CVPixelBufferRef, CMTime);

static void
let_go(struct output *out)
{
	for (unsigned i = 0; i < HELD; i++) {
		if (out->held[i] != NULL) {
			CVPixelBufferRelease(out->held[i]);
			out->held[i] = NULL;
		}
	}
}

static void
md_put(CFMutableDictionaryRef m, int key, CFTypeRef value)
{
	if (md_key[key] != NULL && value != NULL) {
		CFDictionarySetValue(m, md_key[key], value);
	}
	if (value != NULL) {
		CFRelease(value);
	}
}

/* the frame's metadata, as H10ISP's stream gives them (see md_names) */
static CFDictionaryRef
frame_metadata(const struct isp *isp, const struct hakios_camera_frame *f, const struct isp_stats *st, CFStringRef port,
    const struct stream *st_of)
{
	CFMutableDictionaryRef m;
	double exposure = f->exposure_lines * (double)f->line_ns / 1e9, analog = f->gain_unity ? (double)f->gain / f->gain_unity : 1;
	double total = analog * isp->digital, fps = f->frame_lines && f->line_ns ? 1e9 / ((double)f->frame_lines * f->line_ns) : 30;
	/* (green's level for a second at 1x, a quarter of it: a room's 70 or so, daylight's tens of thousands) */
	double lux = exposure > 0 && total > 0 ? st->mean[1] / (exposure * total) / 4 : 0;

	if (md_attachment == NULL) {
		return NULL;
	}
	m = (CFMutableDictionaryRef)new_dict();
	md_put(m, MD_PORT, CFRetain(port));
	md_put(m, MD_PTS, CMTimeCopyAsDictionary(CMClockMakeHostTimeFromSystemUnits(f->time), NULL));
	md_put(m, MD_EXPOSURE, number_f(exposure));
	md_put(m, MD_AGC, number_i((int64_t)(analog * 256 + 0.5)));
	md_put(m, MD_ISP_DGAIN, number_i((int64_t)(isp->digital * 256 + 0.5)));
	md_put(m, MD_SENSOR_DGAIN, number_i(256));
	md_put(m, MD_ISO_BASE, number_f(32));
	md_put(m, MD_FRAME_RATE, number_f(fps));
	md_put(m, MD_LUX, number_i((int64_t)(lux + 0.5)));
	md_put(m, MD_SNR, number_f(40 - 10 * log10(total < 1 ? 1 : total)));
	md_put(m, MD_AF_STATUS, number_i(0));
	md_put(m, MD_FOCUSING, number_i(0));
	md_put(m, MD_AE_STABLE, CFRetain(kCFBooleanTrue));
	md_put(m, MD_AE_LOCKED, CFRetain(kCFBooleanFalse));
	md_put(m, MD_AWB_STABLE, CFRetain(kCFBooleanTrue));
	md_put(m, MD_AWB_LOCKED, CFRetain(kCFBooleanFalse));
	md_put(m, MD_AF_LOCKED, CFRetain(kCFBooleanFalse));
	/*
	 * The zoom the picture was made with: the source node takes it for what the ISP applied
	 * (-[BWMultiStreamCameraSourceNode _ispAppliedZoomFactorFromSampleBufferMetadataDictionary:outputIndex:])
	 * and would make up the rest of what was asked for itself; without it, a zoomed preview stood still.
	 */
	/* (in the units it asked in: the sensor's zoom times the camera's base, or what it asked when that was less) */
	{
		double base = st_of != NULL && st_of->camera->base_zoom > 0 ? st_of->camera->base_zoom : 1, asked = st_of != NULL ? st_of->zoom_asked : 0;
		double applied = isp->zoom * base;

		md_put(m, MD_ZOOM, number_f(asked > 0 && asked < applied ? asked : applied));
	}
	return m;
}

/* a locked buffer's planes, as render_piece() writes them: each there, with the rows and the bytes of a row drawn */
static bool
planes_drawable(CVPixelBufferRef pb, uint32_t pf, uint32_t width, uint32_t height)
{
	if (pf == PF_BGRA) {
		return CVPixelBufferGetBaseAddress(pb) != NULL && CVPixelBufferGetBytesPerRow(pb) >= 4 * (size_t)width;
	}
	return CVPixelBufferGetPlaneCount(pb) >= 2 && CVPixelBufferGetBaseAddressOfPlane(pb, 0) != NULL &&
	    CVPixelBufferGetBaseAddressOfPlane(pb, 1) != NULL && CVPixelBufferGetBytesPerRowOfPlane(pb, 0) >= width &&
	    CVPixelBufferGetBytesPerRowOfPlane(pb, 1) >= ((size_t)width + 1) / 2 * 2 && CVPixelBufferGetHeightOfPlane(pb, 0) >= height &&
	    CVPixelBufferGetHeightOfPlane(pb, 1) >= ((size_t)height + 1) / 2;
}

/* True: a picture went to the output (no buffer free, or one of a shape this does not draw: false) */
static bool
deliver(struct stream *s, struct output *out, const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw,
    CFDictionaryRef metadata, pthread_mutex_t *lock, dispatch_qos_class_t qos)
{
	CVPixelBufferRef pb = NULL;
	uint32_t pf, width, height;

	/*
	 * (LOCK: the stream's, taken here for the graph's pool and for its handler and nothing else, the picture made
	 * without it -- a photograph made on its own queue, the frames going on meanwhile; NULL: the caller holds it)
	 */
	if (lock != NULL) {
		pthread_mutex_lock(lock);
		pb = s->graph_running && out->handler != NULL && out->config != NULL ? output_buffer(out) : NULL;
		pthread_mutex_unlock(lock);
	} else {
		pb = output_buffer(out);
	}
	if (pb == NULL) {
		return false;
	}
	pf = CVPixelBufferGetPixelFormatType(pb);
	width = (uint32_t)CVPixelBufferGetWidth(pb);
	height = (uint32_t)CVPixelBufferGetHeight(pb);
	if (width == 0 || height == 0 || (pf != PF_420F && pf != PF_420V && pf != PF_BGRA)) {
		if (out->delivered == 0 && out->said_shape == false) {
			out->said_shape = true;
			say("%s: %ux%u %c%c%c%c buffers are not for this ISP", out->name, width, height, pf >> 24, pf >> 16 & 255,
			    pf >> 8 & 255, pf & 255);
		}
		CVPixelBufferRelease(pb);
		return false;
	}
	/*
	 * (the planes the pieces will write, there and as large as they are drawn: a buffer that cannot be locked,
	 * or whose planes are not, would have them write through a null or short plane -- it is let go, and the frame
	 * is not given to this output)
	 */
	uint64_t began = mach_absolute_time();
	bool still = strcmp(out->name, "StillImage") == 0;
	/* (the moving picture by the GPU; the frame is the worker's buffer, its header first) */
	bool drawn = !still && lock == NULL && (pf == PF_420F || pf == PF_420V) &&
	    camera_gpu_nv12(isp, f, f, f->header_bytes + (size_t)f->stride * f->height, CVPixelBufferGetIOSurface(pb), width, height,
	    pf == PF_420V);
	static unsigned told_gpu;

	if (!still && (drawn ? 1 : 2) != told_gpu) {
		told_gpu = drawn ? 1 : 2;
		say("%s: %ux%u by the %s%s%s", out->name, width, height, drawn ? "GPU" : "processor: ", drawn ? "" : camera_gpu_problem(), "");
	}
	if (drawn) {
		render_wall += mach_absolute_time() - began;
		goto given;
	}

	bool locked = CVPixelBufferLockBaseAddress(pb, 0) == kCVReturnSuccess;

	if (!locked || !planes_drawable(pb, pf, width, height)) {
		if (!out->said_lock) {
			out->said_lock = true;
			say("%s: a %ux%u buffer %s: frames not given to it", out->name, width, height,
			    locked ? "with a plane missing or too small" : "that cannot be locked");
		}
		if (locked) {
			CVPixelBufferUnlockBaseAddress(pb, 0);
		}
		CVPixelBufferRelease(pb);
		return false;
	}

	struct render_job job = { .isp = isp, .f = f, .raw = raw, .pb = pb, .format = pf, .width = width, .height = height, .pieces = 8,
	    .still = still && pf != PF_BGRA };

	job.unbent = job.still && isp->bend[0] > 0 && !(width & 1) && !(height & 1) ? malloc((size_t)width * height * 3 / 2) : NULL;

	began = mach_absolute_time();

	dispatch_apply_f(job.pieces, dispatch_get_global_queue(qos, 0), &job, render_piece);
	/*
	 * Under iOS 27 here the preview showed the picture in bands, the rest of each frame black, at 6.5 frames a second;
	 * with one piece the whole picture, at 0.9. The pieces now count themselves, each with a release as it ends and
	 * this thread with an acquire, and wait here if any is not done: with that the whole picture shows, at 8 a second
	 * (logs/085827-run.log in hakios-sm7325) -- and the wait was never needed, dispatch_apply_f came back with every
	 * piece done. What the bands were is then the order of the pieces' writes as the frame's next readers see them,
	 * the window server and the kernel's display reading the same pages; the release and acquire put them in order.
	 */
	for (unsigned waited = 0; __atomic_load_n(&job.done, __ATOMIC_ACQUIRE) < job.pieces && waited < 1000; waited++) {
		static int told;

		if (waited == 0 && !told) {
			told = 1;
			say("%s: dispatch_apply came back with %u of %u pieces done: the rest waited for", out->name,
			    __atomic_load_n(&job.done, __ATOMIC_ACQUIRE), job.pieces);
		}
		usleep(200);
	}
	if (job.unbent != NULL) {
		dispatch_apply_f(job.pieces, dispatch_get_global_queue(qos, 0), &job, unbend_piece);
		free(job.unbent);
	}
	if (!job.still) {
		render_wall += mach_absolute_time() - began;
		render_busy += __atomic_load_n(&job.busy, __ATOMIC_RELAXED);
		render_cpu_ns += __atomic_load_n(&job.cpu_ns, __ATOMIC_RELAXED);
	}
	if (job.still) {
		static mach_timebase_info_data_t tb;

		if (tb.denom == 0) {
			mach_timebase_info(&tb);
		}
		say("%s: %ux%u made of every pixel in %.0f ms", out->name, width, height,
		    (double)(mach_absolute_time() - began) * tb.numer / tb.denom / 1e6);
	}
	CVPixelBufferUnlockBaseAddress(pb, 0);
given:
	CVBufferSetAttachment(pb, kCVImageBufferYCbCrMatrixKey, kCVImageBufferYCbCrMatrix_ITU_R_601_4, kCVAttachmentMode_ShouldPropagate);
	CVBufferSetAttachment(pb, kCVImageBufferColorPrimariesKey, kCVImageBufferColorPrimaries_ITU_R_709_2, kCVAttachmentMode_ShouldPropagate);
	CVBufferSetAttachment(pb, kCVImageBufferTransferFunctionKey, kCVImageBufferTransferFunction_ITU_R_709_2,
	    kCVAttachmentMode_ShouldPropagate);

	if (metadata != NULL) {
		CFMutableDictionaryRef m = CFDictionaryCreateMutableCopy(NULL, 0, metadata);

		CVBufferSetAttachment(pb, md_attachment, m, kCVAttachmentMode_ShouldPropagate);
		CFRelease(m);
	}

	CMTime pts = CMClockMakeHostTimeFromSystemUnits(f->time);

	if (lock != NULL) {
		pthread_mutex_lock(lock);
		if (s->graph_running && out->handler != NULL) {
			((pixel_buffer_handler)out->handler)(pb, pts);
		}
		pthread_mutex_unlock(lock);
	} else {
		((pixel_buffer_handler)out->handler)(pb, pts);
	}
	/*
	 * The moving picture's buffers are kept for HELD frames after they are given. The preview's pool
	 * would otherwise hand a buffer straight back -- the graph lets go of it as soon as it has passed
	 * it on -- while it is still on its way to the screen (the preview sink, Camera.app's image queue,
	 * the window server copying it), and the next frame drawn into it showed as bands of two frames,
	 * torn across. Kept, they make the pool take others. (One kept was not enough.)
	 */
	if (strcmp(out->name, "StillImage") != 0) {
		if (out->held[out->held_next] != NULL) {
			CVPixelBufferRelease(out->held[out->held_next]);
		}
		out->held[out->held_next] = pb;
		out->held_next = (out->held_next + 1) % HELD;
	} else {
		CVPixelBufferRelease(pb);
	}
	if (out->delivered++ == 0) {
		say("%s: the first picture given (%ux%u %c%c%c%c)", out->name, width, height, pf >> 24, pf >> 16 & 255,
		    pf >> 8 & 255, pf & 255);
	}
	return true;
}

/*
 * A photograph made on a queue of its own: the whole sensor, every pixel demosaiced, 4224x2376 in some 225 ms -- made
 * on the frames' thread it held them up for that long, seven frames of the preview lost at every photograph, and its
 * pieces took the big cores from the preview's for the seconds after (28.11). Here the frame's raw words are copied and
 * the photograph made at utility QoS, the frames going on: 5 of some 92 frames lost in the 3 s after the shutter, where
 * at user-initiated (the photograph in 0.45-0.9 s rather than 1-2.9) it was 12 and 24; the stream's stop waits for it.
 * 23.12: user-initiated after all. The preview is the GPU's now, and at utility one photograph waited 10 s for its turn: the
 * lens was changed meanwhile, the stop gave up waiting and cameracaptured died.
 */
struct still_job {
	struct stream *s;
	struct output *out;
	struct isp isp;
	struct hakios_camera_frame f;
	uint8_t *raw;
	CFDictionaryRef metadata;
};

static void
still_work(void *context)
{
	struct still_job *j = context;

	deliver(j->s, j->out, &j->isp, &j->f, j->raw, j->metadata, &j->s->lock, QOS_CLASS_USER_INITIATED);
	say("the photograph is given (%llu so far)", (unsigned long long)__atomic_add_fetch(&j->s->stills_given, 1, __ATOMIC_RELAXED));
	free(j->raw);
	if (j->metadata != NULL) {
		CFRelease(j->metadata);
	}
	__atomic_sub_fetch(&j->s->stills_pending, 1, __ATOMIC_RELEASE);
	free(j);
}

/* (the frame's thread, holding the stream's lock: false if it could not be queued -- then made here, as before) */
static bool
still_queue(struct stream *s, struct output *out, const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw,
    CFDictionaryRef metadata)
{
	static dispatch_queue_t q;
	static dispatch_once_t once;
	size_t bytes = (size_t)f->stride * f->height;
	struct still_job *j = calloc(1, sizeof(*j));

	dispatch_once(&once, ^{
		q = dispatch_queue_create("hakios-camera-still", dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INITIATED, 0));
	});
	if (j == NULL || q == NULL || (j->raw = malloc(bytes)) == NULL) {
		free(j);
		return false;
	}
	memcpy(j->raw, raw, bytes);
	j->s = s;
	j->out = out;
	j->isp = *isp;
	j->f = *f;
	j->metadata = metadata != NULL ? CFRetain(metadata) : NULL;
	__atomic_add_fetch(&s->stills_pending, 1, __ATOMIC_ACQUIRE);
	dispatch_async_f(q, j, still_work);
	return true;
}

/*
 * The scene's light as the cameras' tuning measures it (Qualcomm's lux index, higher is darker): about
 * 46 a doubling of exposure times gain, 197 at a 33 ms exposure and 1x -- the black level's ranges in
 * the tuning of the wide camera pair lux indexes with gains, 195-200 with 1-1.1x and 380-385 with
 * 15.9-16x, at the longest exposure a frame at 30 a second allows.
 */
static float
lux_index(const struct isp *isp, const struct hakios_camera_frame *f)
{
	double exposure = f->exposure_lines * (double)f->line_ns / 1e9 * f->gain / f->gain_unity * isp->digital;

	return (float)(197 + 46 * log2(exposure > 1e-6 ? exposure / 0.0333 : 1e-6 / 0.0333));
}

/*
 * The light's colour temperature: where the white balance is on the line of the tuning's reference
 * lights; without them, guessed from how much more the blue is raised than the red, by what is typical of a phone's sensor --
 * blue's gain over red's about 0.8 in daylight (6500 K), 1.3 under a fluorescent tube (4000 K), 2 under
 * a filament lamp (2850 K) -- between those on the logarithm of the ratio, and no further.
 */
static float
colour_temperature(const struct isp *isp)
{
	static const float ratio[3] = { 0.8f, 1.3f, 2.0f }, kelvin[3] = { 6500, 4000, 2850 };
	float r = isp->wb[0] > 0 ? isp->wb[2] / isp->wb[0] : 1, cct = isp_cct(isp);

	if (cct > 0) {
		return cct;     /* (by the tuning's reference lights) */
	}

	if (r <= ratio[0]) {
		return kelvin[0];
	}
	for (int i = 1; i < 3; i++) {
		if (r <= ratio[i]) {
			float t = logf(r / ratio[i - 1]) / logf(ratio[i] / ratio[i - 1]);

			return kelvin[i - 1] + t * (kelvin[i] - kelvin[i - 1]);
		}
	}
	return kelvin[2];
}

/*
 * Focus, where the camera has a lens motor (the frames' focus is a position, not HAKIOS_CAMERA_NO_FOCUS:
 * the wide camera's): by contrast, as there is nothing else to go by -- the sensor's phase-detection
 * pixels are not read. A search climbs from where the lens is: a step of AF_STEP one way, on that way
 * while the middle of the picture gets sharper, back the other way if the first step was not, until
 * two steps in a row are less sharp than the sharpest (or the travel, AF_NEAR to AF_FAR, ends); then
 * around the sharpest in steps of AF_FINE, and there it stays. Each place is measured two frames after
 * the lens was told to go there (it settles in less than one). The lens is only ever moved a step at a
 * time: thrown across its travel it knocked, audibly, against its stop at 0. In focus, it stays until
 * the middle has been a good deal less sharp or quite differently lit for a second, and then until
 * the picture has kept still for a third of one: no searching while the phone is being moved.
 * A focus asked for (a tap: AutoFocusNow, on the window AFWindowParams gave) sweeps instead: the
 * lens is walked to the nearer end of its travel, then measured towards the other in steps of
 * AF_STEP until it is past the sharpest (two steps in a row well under it), then around the sharpest
 * -- it finds what was tapped however far out of focus it was, where the climb gave up on the flat
 * of the curve.
 */
enum { AF_WATCH, AF_STEADY, AF_CLIMB, AF_SWEEP, AF_FINE_SEARCH, AF_SETTLE };
#define AF_NEAR         16              /* (off the stop at 0) */
#define AF_FAR          768             /* (its module file's actuator region goes to 700; near 1023 the PM8008i's LDO5 said over-current) */
#define AF_STEP         48
#define AF_FINE         12
#define AF_DARK_STEP    64
#define AF_PLACES       ((AF_FAR - AF_NEAR) / AF_DARK_STEP + 1)

struct af {
	int             state;
	uint32_t        at, target;     /* where the lens was told to go; where it is going a step at a time */
	unsigned        wait;           /* frames before the next measurement */
	int             way;            /* +1 nearer, -1 further */
	bool            turned;
	unsigned        worse;          /* steps in a row less sharp than the sharpest */
	uint32_t        start, best, fine_to;
	float           best_sharpness;
	float           sharpness, level;       /* in focus: the middle's, to watch */
	float           light;          /* ... and the scene's own light, whatever the exposure makes of it */
	float           last_sharpness, last_level;
	unsigned        unlike, steady, steps;
	bool            now;            /* asked for: no waiting for the picture to keep still */
	bool            sweep;          /* ... and the whole travel measured */
	float           *one, *sum;     /* the window's blocks: this frame's, and all of this measurement's added up */
	uint32_t        blocks_w, blocks_h;
	float           own;            /* each frame's own steps, added up */
	unsigned        measured;
	float           sigma;          /* how far the noise may put the last measurement off */
	float           least;          /* the least sharp place of a search */
	uint32_t        good;           /* the last place that was found for certain: where a search in the dark that finds nothing goes */
	bool            found;
	unsigned        places;         /* a search in the dark: every place measured, in steps of AF_DARK_STEP over the whole travel */
	float           curve[AF_PLACES];
	bool            dark;
	uint64_t        begun;
	unsigned        tick;           /* (frames while watching: a measurement every 4th) */
};

static void
af_go(int device, struct af *af, uint32_t target)
{
	struct hakios_camera_command c = { .command = HAKIOS_CAMERA_FOCUS };

	af->target = target < AF_NEAR ? AF_NEAR : target > AF_FAR ? AF_FAR : target;
	c.a = af->at < af->target ? (af->target - af->at > AF_STEP ? af->at + AF_STEP : af->target) :
	    (af->at - af->target > AF_STEP ? af->at - AF_STEP : af->target);
	af->at = c.a;
	/*
	 * The lens settles in a few milliseconds; what is spoilt is the frame being exposed while it moved
	 * (written at a frame's end, the next one's exposure has begun): one frame let go by before a
	 * measurement, none on the way.
	 */
	af->wait = af->at == af->target ? 1 : 0;
	af->steps++;
	af->measured = 0;
	(void)write(device, &c, sizeof(c));
}

/* another frame of a measurement; true: it is whole, and here it is */
static bool
af_measure(struct af *af, const struct hakios_camera_frame *f, const uint8_t *raw, const float window[4], float *sharpness, float *level)
{
	const unsigned needed = f->gain >= 16 * f->gain_unity ? 3 : f->gain >= 6 * f->gain_unity ? 2 : 1;
	uint32_t w, h;
	float mean, all;

	if (af->one == NULL) {
		af->one = malloc(ISP_BLOCKS_W * ISP_BLOCKS_H * sizeof(float));
		af->sum = malloc(ISP_BLOCKS_W * ISP_BLOCKS_H * sizeof(float));
	}
	if (af->one == NULL || af->sum == NULL || !isp_blocks(f, raw, window, af->one, &w, &h)) {
		return false;
	}
	if (af->measured == 0 || w != af->blocks_w || h != af->blocks_h) {
		af->blocks_w = w;
		af->blocks_h = h;
		af->own = 0;
		af->measured = 0;
		memcpy(af->sum, af->one, (size_t)w * h * sizeof(float));
	} else {
		for (uint32_t i = 0; i < w * h; i++) {
			af->sum[i] += af->one[i];
		}
	}
	all = isp_steps(af->one, w, h, &mean);
	af->own += all;
	if (++af->measured < needed) {
		return false;
	}
	const float n = (float)af->measured;

	af->sigma = 0;
	if (af->measured > 1) {
		all = isp_steps(af->sum, w, h, &mean);
		all = (all - af->own) / (n * (n - 1));
		mean /= n;
	}
	const float light = mean > 0.5f ? mean * mean : 0.25f;

	if (af->measured > 1) {
		af->sigma = 2 * fmaxf(af->own / n - all, 0) / sqrtf((float)w * h * n * (n - 1) / 2) / light;
	}
	*sharpness = all / light;
	*level = mean;
	af->measured = 0;
	return true;
}

/* a search has ended: at the sharpest place, or -- nothing in the picture stood out from the noise -- at the last good one */
static void
af_decide(struct af *af)
{
	af->found = af->best_sharpness - af->least > 6 * af->sigma && af->best_sharpness > 0;
	if (af->found) {
		af->good = af->best;
	} else {
		af->best = af->good;
	}
}

/*
 * The dark's search is over: the curve smoothed over three places, its top put between places by the parabola through the
 * three about it. It counts when it stands 2 of the smoothed noise's sigmas over the curve's middle value.
 */
static void
af_dark_end(struct af *af)
{
	float smooth[AF_PLACES], sorted[AF_PLACES];
	int top = 0;
	char line[160];
	int at = 0;

	for (int i = 0; i < AF_PLACES; i++) {
		const float a = af->curve[i > 0 ? i - 1 : i], b = af->curve[i], c = af->curve[i < AF_PLACES - 1 ? i + 1 : i];

		smooth[i] = (a + 2 * b + c) / 4;
		top = smooth[i] > smooth[top] ? i : top;
		at += snprintf(line + at, sizeof(line) - (size_t)at, " %.4f", af->curve[i]);
		int j = i;
		for (; j > 0 && sorted[j - 1] > smooth[i]; j--) {
			sorted[j] = sorted[j - 1];
		}
		sorted[j] = smooth[i];
	}
	af->least = sorted[AF_PLACES / 2];
	af->best_sharpness = smooth[top];
	af->found = smooth[top] - af->least > 2 * 0.61f * af->sigma;     /* (0.61: what is left of the noise by 1 2 1) */
	if (af->found) {
		float off = 0;

		if (top > 0 && top < AF_PLACES - 1) {
			const float l = smooth[top - 1], m = smooth[top], h = smooth[top + 1], bend = l - 2 * m + h;

			off = bend < 0 ? (l - h) / (2 * bend) : 0;
			off = off < -0.5f ? -0.5f : off > 0.5f ? 0.5f : off;
		}
		af->good = (uint32_t)((float)AF_NEAR + ((float)top + off) * AF_DARK_STEP);
	}
	af->best = af->good;
	say("focus: in the dark, from %u in steps of %u:%s", AF_NEAR, AF_DARK_STEP, line);
}

static void
af_frame(int device, struct af *af, const struct hakios_camera_frame *f, const uint8_t *raw, const float window[4], bool locked)
{
	float level, sharpness;

	if (f->focus == HAKIOS_CAMERA_NO_FOCUS) {
		return;
	}
	if (af->at == 0 && af->target == 0) {
		af->at = af->target = f->focus;         /* (where the kernel put it) */
		af->good = af->good != 0 ? af->good : f->focus;
	}
	if (af->wait > 0) {
		af->wait--;
		return;
	}
	if (af->at != af->target) {
		af_go(device, af, af->target);          /* (the next step of a longer way) */
		return;
	}
	/*
	 * In focus and watching for the scene to change, every 4th frame is enough to see it (an eighth of a second):
	 * measuring every one took 3.8 ms of each frame on the phone, 28.11. A focus being looked for measures every frame.
	 */
	if (af->state == AF_WATCH && !af->now && (++af->tick & 3) != 0) {
		return;
	}
	if (!af_measure(af, f, raw, window, &sharpness, &level)) {
		return;
	}
	const float light = level / fmaxf((float)f->exposure_lines * (float)f->line_ns * ((float)f->gain / (float)f->gain_unity), 1);

	if (af->state >= AF_CLIMB && af->state <= AF_FINE_SEARCH && sharpness < af->least) {
		af->least = sharpness;
	}
	switch (af->state) {
	case AF_WATCH:
		/*
		 * (nothing found the last time, in the dark: again when the light changes or something shows). The light is the
		 * scene's, too: the exposure makes up for a lamp switched on before this sees it, and the picture stayed as blurred
		 * as the dark had left it (23.12)
		 */
		if (af->light <= 0) {
			af->light = light;
		}
		if (locked || (af->level > 0 && light < af->light * 2.5f && light > af->light * 0.4f && level > af->level * 0.7f - 0.5f && level < af->level * 1.4f + 0.5f && (af->found ?
		    sharpness > af->sharpness * 0.6f - 3 * af->sigma : sharpness < af->sharpness + 8 * af->sigma))) {
			af->unlike = 0;
			return;
		}
		/* half a second of it: a measurement comes every 4th frame, every 12th in the dark (30 of them were 4 to 12 s) */
		if (af->level > 0 && ++af->unlike < (af->sigma > 0 ? 3 : 4)) {
			return;
		}
		af->unlike = 0;
		af->state = AF_STEADY;
		af->steady = 0;
		af->last_sharpness = sharpness;
		af->last_level = level;
		return;
	case AF_STEADY:
		if (fabsf(sharpness - af->last_sharpness) < 0.15f * fabsf(af->last_sharpness) + 4 * af->sigma &&
		    fabsf(level - af->last_level) < 0.1f * af->last_level + 0.3f) {
			af->steady++;
		} else {
			af->steady = 0;
		}
		af->last_sharpness = sharpness;
		af->last_level = level;
		if (af->steady < 10 && !af->now) {
			return;
		}
		af->now = false;
		af->steps = 0;
		af->begun = mach_absolute_time();
		if (af->sigma > 0) {
			/*
			 * In the dark no single place can be trusted, so no climb: the whole travel, from the nearer end, then the
			 * top of the smoothed curve (af_dark_end)
			 */
			af->sweep = false;
			af->state = AF_SWEEP;
			af->dark = true;
			af->places = 0;
			af->way = af->at - AF_NEAR < AF_FAR - af->at ? 1 : -1;
			af_go(device, af, af->way > 0 ? AF_NEAR : AF_NEAR + (AF_PLACES - 1) * AF_DARK_STEP);
			return;
		}
		af->dark = false;
		if (af->sweep) {
			af->sweep = false;
			af->state = AF_SWEEP;
			af->best_sharpness = -1e9f;
			af->least = 1e9f;
			af->worse = 0;
			af->steps = 0;
			af->way = af->at - AF_NEAR < AF_FAR - af->at ? 1 : -1;
			af_go(device, af, af->way > 0 ? AF_NEAR : AF_FAR);     /* (walked there a step at a time) */
			return;
		}
		af->state = AF_CLIMB;
		af->best = af->start = af->at;
		af->best_sharpness = af->least = sharpness;
		af->way = af->at + AF_STEP > AF_FAR ? -1 : 1;
		af->turned = false;
		af->worse = 0;
		af->steps = 0;
		af_go(device, af, (uint32_t)((int)af->at + af->way * AF_STEP));
		return;
	case AF_CLIMB: {
		int next = (int)af->at + af->way * AF_STEP;
		bool end = next < AF_NEAR || next > AF_FAR;

		if (sharpness > af->best_sharpness * 1.02f + af->sigma) {
			af->best = af->at;
			af->best_sharpness = sharpness;
			af->worse = 0;
		} else {
			af->worse++;
		}
		if (af->worse < 2 && !end) {
			af_go(device, af, (uint32_t)next);
			return;
		}
		next = (int)af->best - af->way * AF_STEP;
		if (!af->turned && af->best == af->start && next >= AF_NEAR && next <= AF_FAR) {
			/* not sharper that way at all: the other way, from where it started */
			af->turned = true;
			af->way = -af->way;
			af->worse = 0;
			af_go(device, af, (uint32_t)next);
			return;
		}
		af->state = AF_FINE_SEARCH;
		af->fine_to = af->best + 2 * AF_FINE > AF_FAR ? AF_FAR : af->best + 2 * AF_FINE;
		af_go(device, af, af->best > 2 * AF_FINE + AF_NEAR ? af->best - 2 * AF_FINE : AF_NEAR);
		return;
	}
	case AF_SWEEP:
		if (af->dark) {
			af->curve[(af->at - AF_NEAR) / AF_DARK_STEP] = sharpness;
			if (++af->places < AF_PLACES) {
				af_go(device, af, (uint32_t)((int)af->at + af->way * AF_DARK_STEP));
				return;
			}
			af_dark_end(af);
			af->state = AF_SETTLE;
			af_go(device, af, af->best);
			return;
		}
		say("focus: sweep: %u %.4f", af->at, sharpness);
		if (sharpness > af->best_sharpness) {
			af->best = af->at;
			af->best_sharpness = sharpness;
			af->worse = 0;
		} else if (sharpness < af->best_sharpness * 0.85f - af->sigma) {
			af->worse++;
		}
		if (af->worse < 2 && (int)af->at + af->way * AF_STEP >= AF_NEAR && (int)af->at + af->way * AF_STEP <= AF_FAR) {
			af_go(device, af, (uint32_t)((int)af->at + af->way * AF_STEP));
			return;
		}
		af->state = AF_FINE_SEARCH;
		af->fine_to = af->best + 2 * AF_FINE > AF_FAR ? AF_FAR : af->best + 2 * AF_FINE;
		af_go(device, af, af->best > 2 * AF_FINE + AF_NEAR ? af->best - 2 * AF_FINE : AF_NEAR);
		return;
	case AF_FINE_SEARCH:
		if (sharpness > af->best_sharpness) {
			af->best = af->at;
			af->best_sharpness = sharpness;
		}
		if (af->at + AF_FINE <= af->fine_to) {
			af_go(device, af, af->at + AF_FINE);
			return;
		}
		af_decide(af);
		af->state = AF_SETTLE;
		af_go(device, af, af->best);
		return;
	case AF_SETTLE:
		af->state = AF_WATCH;
		af->sharpness = sharpness;
		af->level = level;
		af->light = light;
		af->unlike = 0;
		static mach_timebase_info_data_t tb;
		if (tb.denom == 0) mach_timebase_info(&tb);
		say("focus: the lens at %u after %u moves, %.1f s: %s (sharpness %.4f, the search's %.4f to %.4f, noise %.4f, light %.1f)", af->at,
		    af->steps, (double)(mach_absolute_time() - af->begun) * tb.numer / tb.denom / 1e9, af->found ? "found" : "NOTHING STANDS OUT, the last good place", sharpness, af->least, af->best_sharpness, af->sigma,
		    level);
		return;
	}
}

/* the sensor's colour tuning, when the image has one (fw/camera-<chip>.isp, components/camera/tools/camtuning.py: the chip in lower case) */
static void
load_tuning(struct isp *isp, const struct hakios_camera_frame *f)
{
	char chip[sizeof(f->chip) + 1] = "", path[96];

	for (size_t i = 0; i < sizeof(f->chip) && f->chip[i] != '\0'; i++) {
		chip[i] = (char)tolower((unsigned char)f->chip[i]);
	}
	snprintf(path, sizeof(path), "/hakios/fw/camera-%s.isp", chip);
	if (isp_load_tuning(isp, path)) {
		say("the %s's colour tuning from %s: %u colour matrices' lights, %u lens shadings'", f->chip, path,
		    isp->tuning->ccm.lights, isp->tuning->lsc.lights);
		/* the white balance begins at a room's light (the reference nearest 4600 K), not at 1/1/1: in the dark it is never measured, and that is green */
		const struct isp_tuning *t = isp->tuning;
		uint32_t at = 0;

		for (uint32_t i = 1; i < t->refs; i++) {
			at = fabsf(t->ref[i][2] - 4600) < fabsf(t->ref[at][2] - 4600) ? i : at;
		}
		if (t->refs > 0 && t->ref[at][0] > 0.1f && t->ref[at][1] > 0.1f) {
			isp->wb[0] = 1 / t->ref[at][0];
			isp->wb[2] = 1 / t->ref[at][1];
		}
	} else {
		say("no colour tuning for the %s (%s): no colour matrix, no lens shading", chip, path);
		isp_set_ccm(isp, (const float[9]){ 1, 0, 0, 0, 1, 0, 0, 0, 1 });
		isp->lsc.on = false;
	}
}

/* a frame's header as the one its buffer was sized by: whatever the buffer's size and the ISP's reading follow from */
static bool
same_shape(const struct hakios_camera_frame *f, const struct hakios_camera_frame *head)
{
	return f->header_bytes == head->header_bytes && f->sensor == head->sensor && f->format == head->format &&
	    f->width == head->width && f->height == head->height && f->stride == head->stride;
}

/*
 * The kernel's camera has had a fault (EIO): it stays off for the rest of the run (sys/board/camera.h), so no worker is
 * made again -- each would fail at once, at every RequestStreams -- and the graph's start is told so.
 */
static bool kernel_fault;

#define SURFACES 4

/* what a worker reads frames into: the kernel's DMA writes these itself (HAKIOS_CAMERA_SURFACES), nothing is copied */
struct surfaces {
	IOSurfaceRef    s[SURFACES];
	uint8_t         *at[SURFACES];          /* page 0: the header, as if it were before the frame's bytes in one buffer */
	unsigned        without;                /* frames in a row that came for the kernel's own buffers */
};

static void
surfaces_end(struct surfaces *u)
{
	for (int i = 0; i < SURFACES; i++) {
		if (u->s[i] != NULL) {
			camera_gpu_forget(u->at[i]);
			CFRelease(u->s[i]);
		}
	}
	memset(u, 0, sizeof(*u));
}

static bool
surfaces_begin(struct surfaces *u, size_t frame)
{
	const size_t bytes = (HAKIOS_CAMERA_SURFACE_HEADER + frame + 0x3fff) & ~(size_t)0x3fff;

	surfaces_end(u);
	for (int i = 0; i < SURFACES; i++) {
		int32_t row = 0x4000, rows = (int32_t)(bytes / 0x4000), one = 1, format = 'L008';
		CFMutableDictionaryRef d = (CFMutableDictionaryRef)new_dict();

		put(d, "IOSurfaceWidth", number_i(row));
		put(d, "IOSurfaceHeight", number_i(rows));
		put(d, "IOSurfaceBytesPerRow", number_i(row));
		put(d, "IOSurfaceBytesPerElement", number_i(one));
		put(d, "IOSurfaceAllocSize", number_i((int32_t)bytes));
		put(d, "IOSurfacePixelFormat", number_i(format));
		u->s[i] = IOSurfaceCreate(d);
		CFRelease(d);
		if (u->s[i] == NULL || ((uintptr_t)(u->at[i] = IOSurfaceGetBaseAddress(u->s[i])) & 0x3fff) != 0 || u->at[i] == NULL) {
			surfaces_end(u);
			return false;
		}
	}
	return true;
}

static void
surfaces_ask(int device, const struct surfaces *u)
{
	struct hakios_camera_command c = { .command = HAKIOS_CAMERA_SURFACES, .a = IOSurfaceGetID(u->s[0]), .b = IOSurfaceGetID(u->s[1]),
	    .c = IOSurfaceGetID(u->s[2]), .d = IOSurfaceGetID(u->s[3]) };

	(void)write(device, &c, sizeof(c));
}

/*
 * The next frame: its header, and *BUFFER where header and bytes are, one after the other. By surfaces the header alone is
 * read, written before the frame's bytes with how far they are from it. 0: a frame of the kernel's own, passed over.
 */
static ssize_t
next_frame(int device, struct surfaces *u, uint8_t **buffer, size_t bytes)
{
	struct hakios_camera_frame h;
	ssize_t n;

	if (u->s[0] == NULL) {
		return read(device, *buffer, bytes);
	}
	if ((n = read(device, &h, sizeof(h))) != (ssize_t)sizeof(h)) {
		return n < 0 ? n : -1;
	}
	if (h.surface < 1 || h.surface > SURFACES) {
		if (u->without++ % 30 == 0) {
			surfaces_ask(device, u);        /* (at the start, and when the sensor was started anew) */
		}
		return 0;
	}
	u->without = 0;
	*buffer = u->at[h.surface - 1];
	h.header_bytes = HAKIOS_CAMERA_SURFACE_HEADER;
	memcpy(*buffer, &h, sizeof(h));
	return (ssize_t)bytes;
}

static void *
worker(void *context)
{
	struct surfaces shared = { 0 };
	bool no_surfaces = false;
	unsigned quiet = 0;                     /* frames since the exposure was last changed */
	CMBaseObjectRef o = context;
	struct stream *s = stream_of(o);
	struct hakios_camera_frame head;
	struct isp isp;
	struct isp_stats st;
	uint8_t *buffer = NULL;
	size_t bytes = 0;
	uint32_t tuned_for = ~0u;
	bool switched = false;
	float lux = -1, cct = -1;
	static uint32_t good_places[4];      /* where each sensor's lens last found something (one worker runs at a time) */
	struct af af = { 0 };
	int device = open(HAKIOS_CAMERA_DEVICE, O_RDWR), failures = 0;

	pthread_setname_np("hakios-camera");
	/*
	 * The frames' pump, at the interface's QoS: as a plain thread (timeshare 31) it was the first to go without a core when
	 * a photograph's processing and the window server took all there were -- read() held up 190 ms, seven frames of the
	 * preview lost at a time (28.11); its pictures' pieces were the interface's already
	 */
	pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
	if (device < 0) {
		if (errno == EIO) {
			__atomic_store_n(&kernel_fault, true, __ATOMIC_RELEASE);
		}
		say("no %s (%s): no frames", HAKIOS_CAMERA_DEVICE, strerror(errno));
		/* (the next start takes this one back and makes a worker anew: not taken for one still running) */
		__atomic_store_n(&s->worker_done, true, __ATOMIC_RELEASE);
		return NULL;
	}
	isp_init(&isp);
	/* (the sensor said before the first read: the kernel would bring up the last one first, up to 1.7 s of a change of lens) */
	static uint8_t back, front;             /* the board's cameras, from the last header (one worker runs at a time) */

	if (back != 0) {
		const struct hakios_camera_frame board = { .darwin_back = back, .darwin_front = front };
		const struct hakios_camera_command c = { .command = HAKIOS_CAMERA_SENSOR, .a = sensor_of(s->camera, &board), .b = ~0u };

		(void)write(device, &c, sizeof(c));
	}
	/* (where a frame's time goes, said every 60 frames: the read, the statistics and exposure, the focus, each output) */
	mach_timebase_info_data_t tb;
	mach_timebase_info(&tb);
	uint64_t t_read = 0, t_stats = 0, t_af = 0, t_out[OUTPUTS] = { 0 }, n_out[OUTPUTS] = { 0 }, t_wait = 0, window_start = 0, window_frames = 0;
	uint64_t mark = mach_absolute_time();
	unsigned trace_frames = 0;
	uint64_t trace_from = 0, trace_cpu = 0, trace_busy = 0, trace_wall = 0;
	while (__atomic_load_n(&s->running, __ATOMIC_ACQUIRE) && failures < 5) {
		ssize_t n;

		if (buffer == NULL) {
			n = read(device, &head, sizeof(head));
			if (n != (ssize_t)sizeof(head)) {
				failures += n < 0 && errno == EAGAIN ? 0 : 1;
				if (n < 0 && errno == EIO) {
					say("the kernel's camera has had a fault: no frames");
					__atomic_store_n(&kernel_fault, true, __ATOMIC_RELEASE);
					break;
				}
				continue;
			}
			back = head.darwin_back;
			front = head.darwin_front;
			if (head.sensor != sensor_of(s->camera, &head)) {
				/* another camera's frames (the kernel's last sensor): changed, and the next ones are this one's */
				if (!switched) {
					struct hakios_camera_command c = { .command = HAKIOS_CAMERA_SENSOR, .a = sensor_of(s->camera, &head), .b = ~0u };

					switched = true;
					say("the kernel's frames are camera %u's: to %u, the %s", head.sensor, c.a, s->camera->name);
					(void)write(device, &c, sizeof(c));
				}
				continue;
			}
			/*
			 * (a header that no buffer is to be sized from, or whose frame the ISP would read past the end of: anything
			 * but RAW10, too small, or lines too short for their pixels -- any stride of at least the width was taken
			 * here, where RAW10 takes five bytes for four pixels)
			 */
			if (head.header_bytes < sizeof(head) || head.header_bytes > 4096 || !isp_frame_readable(&head) ||
			    (uint64_t)head.stride * head.height > (64u << 20)) {
				failures++;
				continue;
			}
			bytes = head.header_bytes + (size_t)head.stride * head.height;
			/* (whole pages of its own: the GPU reads it where it is) */
			if (!no_surfaces && surfaces_begin(&shared, (size_t)head.stride * head.height)) {
				head.header_bytes = HAKIOS_CAMERA_SURFACE_HEADER;
				bytes = head.header_bytes + (size_t)head.stride * head.height;
				buffer = shared.at[0];
				say("frames of %ux%u straight into surfaces (the %s)", head.width, head.height, s->camera->name);
				continue;
			}
			buffer = mmap(NULL, bytes, PROT_READ | PROT_WRITE, MAP_ANON | MAP_PRIVATE, -1, 0);
			if (buffer == MAP_FAILED) {
				buffer = NULL;
				say("no memory for a frame of %zu bytes", bytes);
				break;
			}
			say("frames of %ux%u from the kernel (the %s)", head.width, head.height, s->camera->name);
			continue;
		}
		uint64_t r0 = mach_absolute_time();
		n = next_frame(device, &shared, &buffer, bytes);
		if (n == 0 && shared.s[0] != NULL) {
			if (shared.without > 300) {
				say("no frame came into the surfaces: copied instead");
				surfaces_end(&shared);
				buffer = NULL;
				no_surfaces = true;
			}
			continue;
		}
		uint64_t r1 = mach_absolute_time();

		const struct hakios_camera_frame *f = (const void *)buffer;

		/*
		 * (each frame the shape the buffer was sized for: a sensor or mode changed meanwhile -- another opener's
		 * HAKIOS_CAMERA_SENSOR -- would have the ISP read past the buffer's end. Back to the header, sized anew.
		 * A smaller frame comes as a short read, its header whole: that is a change of shape too, not a failure --
		 * five of them in a row ended the frames for good)
		 */
		if (n >= (ssize_t)sizeof(head) && !same_shape(f, &head)) {
			say("the kernel's frames changed shape (%ux%u, camera %u): sized again", f->width, f->height, f->sensor);
			if (shared.s[0] != NULL) {
				surfaces_end(&shared);
			} else {
				camera_gpu_forget(buffer);
				munmap(buffer, bytes);
			}
			buffer = NULL;
			continue;
		}
		if (n != (ssize_t)bytes) {
			if (n < 0 && errno == EIO) {
				say("the kernel's camera has had a fault: no more frames");
				__atomic_store_n(&kernel_fault, true, __ATOMIC_RELEASE);
				break;
			}
			failures += n < 0 && errno == EAGAIN ? 0 : 1;
			continue;
		}
		failures = 0;

		const uint8_t *raw = buffer + f->header_bytes;
		struct hakios_camera_command c;

		if (window_start == 0) window_start = r0;
		t_wait += r0 - mark;
		t_read += r1 - r0;
		/* (nothing has changed for half a second: every third frame is enough to see that something does) */
		if (quiet < 15 || quiet % 3 == 0) {
			isp_measure(&isp, f, raw, &st);
		}
		isp_awb(&isp, &st);
		if (f->sensor != tuned_for) {
			tuned_for = f->sensor;
			load_tuning(&isp, f);
			isp.wb_found = 0;
		}
		/*
		 * Slowly, a second or so: the colour temperature is guessed from the white balance, the tuning it
		 * picks changes what the white balance sees, and the colour matrix makes every swing of it plain.
		 */
		lux = lux < 0 ? lux_index(&isp, f) : lux * 0.9f + lux_index(&isp, f) * 0.1f;
		cct = cct < 0 ? colour_temperature(&isp) : cct * 0.97f + colour_temperature(&isp) * 0.03f;
		isp_tune(&isp, lux, cct);
		isp.zoom = s->zoom;
		isp.turned = f->upside_down;
		memcpy(isp.bend, s->camera->bend, sizeof(isp.bend));
		/* (in the dark the exposure grows no longer than the slowest rate asked for allows: video asks for 30 a second) */
		if (s->min_fps > 2 && f->line_ns != 0) {
			uint32_t slowest = (uint32_t)(1e9 / (s->min_fps * f->line_ns) + 0.5);

			isp.max_frame_lines = slowest > f->frame_lines_min ? slowest : f->frame_lines_min;
			isp.max_frame_lines = isp.max_frame_lines > 2 * f->frame_lines_min ? 2 * f->frame_lines_min : isp.max_frame_lines;
		} else {
			isp.max_frame_lines = 0;
		}
		if ((quiet < 15 || quiet % 3 == 0) && isp_ae(&isp, f, &st, &c)) {
			(void)write(device, &c, sizeof(c));
			quiet = 0;
		} else {
			quiet++;
		}
		if (s->af_now) {
			s->af_now = false;
			/* (whatever it was doing: at once, from the next frame) */
			af.state = AF_STEADY;
			af.now = true;
			af.sweep = true;
		}
		uint64_t a0 = mach_absolute_time();
		t_stats += a0 - r1;
		/* (the window is on the picture iOS sees: on a sensor mounted the other way up, from its other corner) */
		const float *w = s->af_window;
		const float turned_window[4] = { 1 - w[2], 1 - w[3], 1 - w[0], 1 - w[1] };

		if (af.good == 0) {
			af.good = good_places[f->sensor & 3];
		}
		af_frame(device, &af, f, raw, f->upside_down ? turned_window : w, s->af_locked);
		if (af.found) {
			good_places[f->sensor & 3] = af.good;
		}
		t_af += mach_absolute_time() - a0;
		s->frames++;

		CFDictionaryRef metadata = frame_metadata(&isp, f, &st, s->port, s);

		/*
		 * Only once the graph has started the stream. Its PixelBufferHandler blocks hand the buffer
		 * to multiStreamCameraSourceNode_sendBufferToBufferServicingThread, which reaches into the
		 * source node's innards: called before the graph is started (or after it has been torn down)
		 * it walks a pointer that is not there yet and mediaserverd dies of SIGSEGV. The frames
		 * before that are read and thrown away, which is also what settles the exposure.
		 */
		if (metadata != NULL) {
			pthread_mutex_lock(&s->metadata_lock);
			if (s->metadata != NULL) {
				CFRelease(s->metadata);
			}
			s->metadata = CFRetain(metadata);
			pthread_mutex_unlock(&s->metadata_lock);
		}
		pthread_mutex_lock(&s->lock);
		uint64_t d_first = mach_absolute_time();
		for (int i = 0; s->graph_running && i < OUTPUTS; i++) {
			struct output *out = &s->out[i];

			/*
			 * The scalers' outputs are the moving picture and are given every frame. The still image
			 * output is the whole sensor (4032x3024) and is the photograph: a frame goes to it only
			 * when the graph has asked for one, which is not something to make thirty times a second.
			 */
			bool still = strcmp(out->name, "StillImage") == 0;

			if (out->handler == NULL || out->config == NULL || !(out->enabled || (i == 0 && !out->switched))) {
				continue;
			}
			if (still && s->stills_wanted == 0) {
				continue;
			}
			uint64_t d0 = mach_absolute_time();
			if (still && still_queue(s, out, &isp, f, raw, metadata)) {
				say("a photograph queued");
			} else if (still) {
				/* (a photograph is given only when it went: one asked for and dropped -- no buffer free -- is asked for still) */
				if (deliver(s, out, &isp, f, raw, metadata, NULL, QOS_CLASS_USER_INTERACTIVE)) {
					say("the photograph is given (%llu so far)", (unsigned long long)__atomic_add_fetch(&s->stills_given, 1,
					    __ATOMIC_RELAXED));
				} else {
					still = false;
				}
			} else {
				deliver(s, out, &isp, f, raw, metadata, NULL, QOS_CLASS_USER_INTERACTIVE);
			}
			t_out[i] += mach_absolute_time() - d0;
			n_out[i]++;
			if (still) {
				s->stills_wanted--;
				trace_frames = 90;
				trace_from = mach_absolute_time();
			}
		}
		pthread_mutex_unlock(&s->lock);
		if (metadata != NULL) {
			CFRelease(metadata);
		}
		mark = mach_absolute_time();
		/* (after a photograph, each frame said: where the next seconds' time goes) */
		if (trace_frames > 0) {
			double k1 = (double)tb.numer / tb.denom / 1e6;

			trace_frames--;
			say("after the photograph: frame %llu at %.1f ms: read %.1f, statistics and focus %.1f, pictures %.1f (processor %.1f, "
			    "%.1f cores)", (unsigned long long)f->sequence, (double)(mark - trace_from) * k1, (double)(r1 - r0) * k1,
			    (double)(d_first - r1) * k1, (double)(mark - d_first) * k1, (double)(render_cpu_ns - trace_cpu) / 1e6,
			    render_wall - trace_wall ? (double)(render_busy - trace_busy) / (render_wall - trace_wall) : 0.0);
		}
		trace_cpu = render_cpu_ns, trace_busy = render_busy, trace_wall = render_wall;
		if (++window_frames == 60) {
			double span = (double)(mark - window_start) * tb.numer / tb.denom / 1e9, k = (double)tb.numer / tb.denom / 1e6 / 60;

			say("timing: 60 frames in %.2f s (%.1f a second); a frame: waiting %.1f ms, read %.1f, statistics %.1f, focus %.1f; "
			    "pictures on %.1f cores (%.1f ms of processor a picture); %s %.1f ms x %llu, %s %.1f x %llu, %s %.1f x %llu", span,
			    60 / span, t_wait * k, t_read * k, t_stats * k, t_af * k, render_wall ? (double)render_busy / render_wall : 0.0,
			    n_out[0] ? render_cpu_ns / 1e6 / n_out[0] : 0.0,
			    output_names[0], n_out[0] ? t_out[0] * k * 60 / n_out[0] : 0.0, (unsigned long long)n_out[0], output_names[1],
			    n_out[1] ? t_out[1] * k * 60 / n_out[1] : 0.0, (unsigned long long)n_out[1], output_names[2],
			    n_out[2] ? t_out[2] * k * 60 / n_out[2] : 0.0, (unsigned long long)n_out[2]);
			window_frames = 0;
			window_start = mark;
			render_wall = render_busy = render_cpu_ns = 0;
			t_read = t_stats = t_af = t_wait = 0;
			for (int i = 0; i < OUTPUTS; i++) t_out[i] = n_out[i] = 0;
		}
		if (s->frames == 1 || s->frames % 300 == 0) {
			say("frame %llu: exposure %.1f ms, gain %.1fx, digital %.2fx, green %.0f above black; white balance R %.2f "
			    "B %.2f, lux index %.0f, about %.0f K", f->sequence, f->exposure_lines * (double)f->line_ns / 1e6,
			    (double)f->gain / f->gain_unity, isp.digital, st.mean[1], isp.wb[0], isp.wb[2], lux, cct);
		}
	}
	if (shared.s[0] == NULL && buffer != NULL) {
		camera_gpu_forget(buffer);
		munmap(buffer, bytes);
	}
	close(device);
	surfaces_end(&shared);
	free(af.one);
	free(af.sum);
	if (isp.tuning != NULL) {
		/* (isp_load_tuning()'s: else a start of the camera's -- a turn to the other one -- leaves a tuning behind each time) */
		free(isp.tuning->file);
		free(isp.tuning);
	}
	say("the frames stopped (%llu)", s->frames);
	/* (ended by itself -- faults, reads that kept failing -- or asked to: either way ended, so a start starts it again) */
	__atomic_store_n(&s->worker_done, true, __ATOMIC_RELEASE);
	return NULL;
}

/*
 * Reading frames from the kernel and giving them to the graph are two things: the first begins when
 * the capture graph reserves the stream (`graph` false, from the device's RequestStreams: the sensor
 * takes a moment to settle and the exposure longer), the second only when the graph starts the
 * stream itself (`graph` true, the FigCaptureStream start method).
 */
#define CAMERAS ((int)(sizeof(cameras) / sizeof(cameras[0])))
static CMBaseObjectRef all_streams[CAMERAS];    /* the device's, in cameras[]'s order */
/*
 * The starts and stops of both streams, one at a time, each whole: they come from the capture graph's threads,
 * the device's RequestStreams and the streams' finalizing, and a start stops the other stream's frames. Two at
 * once, each reading "running" before the other had written it, could make two workers of a stream (one of them
 * never joined, reading frames into a stream freed under it) or join one twice. The workers never take it: a stop
 * waits for its worker with it held. Also all_streams[] is changed only under it.
 */
static pthread_mutex_t run_lock = PTHREAD_MUTEX_INITIALIZER;
static void stream_stop_locked(CMBaseObjectRef o);

static OSStatus
stream_begin(CMBaseObjectRef o, bool graph)
{
	struct stream *s = stream_of(o);
	OSStatus status = 0;

	pthread_mutex_lock(&run_lock);
	if (graph) {
		pthread_mutex_lock(&s->lock);
		s->graph_running = true;
		pthread_mutex_unlock(&s->lock);
		say("stream: the graph starts the stream (format %d)", s->format_index);
	}
	if (s->worker_started && !__atomic_load_n(&s->worker_done, __ATOMIC_ACQUIRE)) {
		pthread_mutex_unlock(&run_lock);
		return 0;               /* (its frames are coming) */
	}
	if (__atomic_load_n(&kernel_fault, __ATOMIC_ACQUIRE)) {
		static bool said;

		if (s->worker_started) {
			pthread_join(s->worker, NULL);
			s->worker_started = false;
		}
		if (!said) {
			said = true;
			say("stream: the kernel's camera has had a fault: no frames for the rest of the run");
		}
		pthread_mutex_unlock(&run_lock);
		return ERR_NOT_AVAILABLE;
	}
	/* one camera at a time: the kernel gives one sensor's frames (the other stream's worker stopped first) */
	for (int i = 0; i < CAMERAS; i++) {
		struct stream *other = all_streams[i] != NULL && all_streams[i] != o ? stream_of(all_streams[i]) : NULL;

		if (other != NULL && other->worker_started && !__atomic_load_n(&other->worker_done, __ATOMIC_ACQUIRE)) {
			say("stream: the %s's frames stop for the %s's", other->camera->name, s->camera->name);
			stream_stop_locked(all_streams[i]);
		}
	}
	if (s->worker_started) {
		/* (a worker that ended by itself: taken back before the next is made) */
		pthread_join(s->worker, NULL);
		s->worker_started = false;
	}
	__atomic_store_n(&s->running, true, __ATOMIC_RELEASE);
	__atomic_store_n(&s->worker_done, false, __ATOMIC_RELEASE);
	s->frames = 0;
	say("stream: frames begin (format %d)", s->format_index);
	if (pthread_create(&s->worker, NULL, worker, o) != 0) {
		__atomic_store_n(&s->running, false, __ATOMIC_RELEASE);
		status = ERR_UNSUPPORTED;
	} else {
		s->worker_started = true;
	}
	pthread_mutex_unlock(&run_lock);
	return status;
}

static OSStatus
stream_start(CMBaseObjectRef o)
{
	return stream_begin(o, true);
}

/* a stop, with run_lock held (by a stop, or by a start stopping the other stream's frames) */
static void
stream_stop_locked(CMBaseObjectRef o)
{
	struct stream *s = stream_of(o);

	say("stream: stop (%llu frames, %llu pictures given)", (unsigned long long)s->frames,
	    (unsigned long long)s->out[0].delivered);
	/* (a photograph still being made gets its buffer and handler as it was asked for, at most three seconds' wait) */
	for (int waited = 0; __atomic_load_n(&s->stills_pending, __ATOMIC_ACQUIRE) != 0 && waited < 3000; waited++) {
		usleep(1000);
	}
	pthread_mutex_lock(&s->lock);
	s->graph_running = false;
	for (int i = 0; i < OUTPUTS; i++) {
		let_go(&s->out[i]);
	}
	pthread_mutex_unlock(&s->lock);
	__atomic_store_n(&s->running, false, __ATOMIC_RELEASE);
	if (s->worker_started) {
		pthread_join(s->worker, NULL);
		s->worker_started = false;
	}
}

static OSStatus
stream_stop(CMBaseObjectRef o)
{
	pthread_mutex_lock(&run_lock);
	stream_stop_locked(o);
	pthread_mutex_unlock(&run_lock);
	return 0;
}

static void
add_absent(const void *key, const void *value, void *context)
{
	if (!CFDictionaryContainsKey(context, key)) {
		CFDictionarySetValue(context, key, value);
	}
}

/*
 * The frame's metadata into the sample buffer the graph made of our pixel buffer: the pixel buffer's
 * own dictionary (deliver()), the same object, else the last frame's; whatever the graph has put in a
 * dictionary of the sample buffer's already stays as it is.
 */
static OSStatus
stream_add_attachments(CMBaseObjectRef o, CMSampleBufferRef sbuf, CFDictionaryRef options)
{
	struct stream *s = stream_of(o);
	static bool said;
	CVImageBufferRef image = sbuf != NULL ? CMSampleBufferGetImageBuffer(sbuf) : NULL;
	CFTypeRef ours = image != NULL && md_attachment != NULL ? CVBufferGetAttachment(image, md_attachment, NULL) : NULL, theirs;
	CFMutableDictionaryRef m;

	if (!said) {
		said = true;
		say("stream: AddAttachmentsToSampleBuffer (options %s): the frames' metadata %s", options ? "given" : "none",
		    md_attachment != NULL ? "attached" : "NOT THERE");
	}
	if (md_attachment == NULL || sbuf == NULL) {
		return 0;
	}
	if (ours != NULL && CFGetTypeID(ours) == CFDictionaryGetTypeID()) {
		CFRetain(ours);
	} else {
		pthread_mutex_lock(&s->metadata_lock);
		ours = s->metadata != NULL ? CFDictionaryCreateMutableCopy(NULL, 0, s->metadata) : NULL;
		pthread_mutex_unlock(&s->metadata_lock);
	}
	if (ours == NULL) {
		return 0;
	}
	theirs = CMGetAttachment(sbuf, md_attachment, NULL);
	if (theirs == ours) {
		CFRelease(ours);
		return 0;
	}
	if (theirs != NULL && CFGetTypeID(theirs) == CFDictionaryGetTypeID()) {
		m = CFDictionaryCreateMutableCopy(NULL, 0, theirs);
		CFDictionaryApplyFunction(ours, add_absent, m);
	} else {
		m = (CFMutableDictionaryRef)CFRetain(ours);
	}
	CMSetAttachment(sbuf, md_attachment, m, kCMAttachmentMode_ShouldPropagate);
	CFRelease(m);
	CFRelease(ours);
	return 0;
}

static OSStatus
stream_invalidate(CMBaseObjectRef o)
{
	(void)stream_stop(o);
	return 0;
}

static void
stream_finalize(CMBaseObjectRef o)
{
	struct stream *s = stream_of(o);

	/* (stopped and out of the streams' list in one go: the other stream's next start would look at it after it is freed) */
	pthread_mutex_lock(&run_lock);
	stream_stop_locked(o);
	for (int i = 0; i < CAMERAS; i++) {
		if (all_streams[i] == o) {
			all_streams[i] = NULL;
		}
	}
	pthread_mutex_unlock(&run_lock);
	for (int i = 0; i < OUTPUTS; i++) {
		if (s->out[i].config) {
			CFRelease(s->out[i].config);
		}
		if (s->out[i].handler) {
			CFRelease(s->out[i].handler);
		}
	}
	if (s->formats) {
		CFRelease(s->formats);
	}
	if (s->supported) {
		CFRelease(s->supported);
	}
	if (s->colour_info) {
		CFRelease(s->colour_info);
	}
	if (s->metadata) {
		CFRelease(s->metadata);
	}
	if (s->torch >= 0) {
		close(s->torch);
	}
}

static CFStringRef
stream_description(CMBaseObjectRef o)
{
	(void)o;
	return CFRetain(CFSTR("<HakiosCaptureStream: the wide camera>"));
}

static const struct base_class stream_base = {
	1, sizeof(struct stream), NULL, stream_invalidate, stream_finalize, stream_description, stream_copy_property, stream_set_property,
	NULL, NULL, NULL
};
static const struct stream_class stream_derived = { 2, stream_start, stream_stop, stream_add_attachments };
static const struct vtable stream_vtable = { NULL, &stream_base, &stream_derived };

static CMBaseObjectRef
stream_create(CFAllocatorRef allocator, const struct camera *camera, CFStringRef port)
{
	CMBaseObjectRef o = NULL;
	struct stream *s;

	if (derived_create(allocator, &stream_vtable, stream_class_id(), &o) != 0 || o == NULL) {
		say("the stream cannot be made");
		return NULL;
	}
	s = stream_of(o);
	memset(s, 0, sizeof(*s));
	pthread_mutex_init(&s->lock, NULL);
	pthread_mutex_init(&s->metadata_lock, NULL);
	s->torch = -1;
	s->min_fps = 2;
	s->zoom = 1;
	s->af_window[0] = s->af_window[1] = 0.3f;
	s->af_window[2] = s->af_window[3] = 0.7f;
	s->max_fps = 30;
	s->camera = camera;
	s->port = port;
	for (int i = 0; i < OUTPUTS; i++) {
		s->out[i].name = output_names[i];
	}

	CFDictionaryRef f[FORMATS];
	int n = 0;

	for (; n < FORMATS && camera->formats[n].width != 0; n++) {
		f[n] = format(&camera->formats[n], false, camera->fov);
	}
	s->formats = CFArrayCreate(NULL, (const void **)f, n, &kCFTypeArrayCallBacks);
	s->supported = supported(stream_props, sizeof(stream_props) / sizeof(stream_props[0]));
	for (int i = 0; i < n; i++) {
		CFRelease(f[i]);
	}
	return o;
}

/* ---- the device ------------------------------------------------------------------------------------- */

struct device {
	CFArrayRef      streams;
	CFDictionaryRef supported;
};

static OSStatus
device_copy_property(CMBaseObjectRef o, CFStringRef key, CFAllocatorRef allocator, void *out)
{
	struct device *d = derived_storage(o);
	CFTypeRef value = NULL;

	(void)allocator;
	if (key_is(key, "StreamArray")) {
		value = CFRetain(d->streams);
	} else if (key_is(key, "Clock")) {
		value = CFRetain(CMClockGetHostTimeClock());
	} else if (key_is(key, "SupportedPropertiesDictionary")) {
		value = CFRetain(d->supported);
	} else if (key_is(key, "SupportedSynchronizedStreamsGroups")) {
		value = CFArrayCreate(NULL, NULL, 0, &kCFTypeArrayCallBacks);
	} else if (key_is(key, "SupportedISPProcessionSessionTypes")) {
		/*
		 * (Apple's spelling.) iOS 26/27's -[BWFigCaptureDevice supportsISPProcessingSessionType:error:] asks,
		 * and an error but "not supported" fails the camera pipeline's configuration: there are none.
		 */
		value = CFArrayCreate(NULL, NULL, 0, &kCFTypeArrayCallBacks);
	} else {
		say_once("device: no answer for", key, NULL);
		return ERR_NOT_AVAILABLE;
	}
	*(CFTypeRef *)out = value;
	return 0;
}

static OSStatus
device_set_property(CMBaseObjectRef o, CFStringRef key, CFTypeRef value)
{
	(void)o;
	say_once("device: set (not used)", key, value);
	return 0;
}

static unsigned requests, relinquishes;

static OSStatus
device_request_streams(CMBaseObjectRef o, CFArrayRef streams, CFDictionaryRef options)
{
	(void)o;
	if (requests++ < 3) {
		say("device: streams asked for (%ld)%s", streams ? (long)CFArrayGetCount(streams) : 0L, options ? ", with options" : "");
		if (options != NULL) {
			say_once("device: the request's options", CFSTR("RequestStreams"), options);
		}
	}
	/*
	 * Requesting a stream is this device's cue to begin producing: mediaserverd's capture graph
	 * configures the stream (it installs the PrimaryScaler PixelBufferHandler) and then reserves the
	 * streams through here, but it never calls the FigCaptureStream start method, so start the stream's
	 * frame worker from the reservation. stream_start is idempotent (it no-ops when already running),
	 * and relinquish does not stop the worker, so the reservation thrash does not tear it down.
	 */
	if (streams != NULL) {
		CFIndex n = CFArrayGetCount(streams);

		for (CFIndex i = 0; i < n; i++) {
			CMBaseObjectRef st = (CMBaseObjectRef)CFArrayGetValueAtIndex(streams, i);

			if (st != NULL) {
				(void)stream_begin(st, false);
			}
		}
	}
	return 0;
}

static OSStatus
device_relinquish_streams(CMBaseObjectRef o, CFArrayRef streams, CFDictionaryRef options)
{
	(void)o;
	(void)options;
	if (relinquishes++ < 3) {
		say("device: streams given back (%ld)", streams ? (long)CFArrayGetCount(streams) : 0L);
	} else if (relinquishes % 1000 == 0) {
		say("device: streams given back %u times", relinquishes);
	}
	return 0;
}

static OSStatus
device_invalidate(CMBaseObjectRef o)
{
	(void)o;
	return 0;
}

static void
device_finalize(CMBaseObjectRef o)
{
	struct device *d = derived_storage(o);

	if (d->streams) {
		CFRelease(d->streams);
	}
	if (d->supported) {
		CFRelease(d->supported);
	}
}

static CFStringRef
device_description(CMBaseObjectRef o)
{
	(void)o;
	return CFRetain(CFSTR("<HakiosCaptureDevice: the back camera>"));
}

static const struct base_class device_base = {
	1, sizeof(struct device), NULL, device_invalidate, device_finalize, device_description, device_copy_property, device_set_property,
	NULL, NULL, NULL
};
static const struct device_class device_derived = { 3, NULL, device_request_streams, device_relinquish_streams, NULL };
static const struct vtable device_vtable = { NULL, &device_base, &device_derived };

/* The vendor's device create function (as H10ISPCaptureDeviceCreate is called). */
OSStatus hakios_camera_device_create(CFAllocatorRef allocator, CFDictionaryRef options, CMBaseObjectRef *out);

OSStatus
hakios_camera_device_create(CFAllocatorRef allocator, CFDictionaryRef options, CMBaseObjectRef *out)
{
	static bool found, usable;
	CMBaseObjectRef device = NULL, stream[CAMERAS];
	int count = 0;
	struct device *d;

	(void)options;
	if (!found) {
		found = true;
		usable = find_functions();
	}
	if (!usable || out == NULL) {
		return ERR_UNSUPPORTED;
	}
	for (; count < CAMERAS; count++) {
		const CFStringRef port = cameras[count].front ? port_front : cameras[count].sensor != 0 ? port_wide : port_back;

		if (port == NULL || (stream[count] = stream_create(allocator, &cameras[count], port)) == NULL) {
			break;
		}
	}
	if (count < 2 || derived_create(allocator, &device_vtable, device_class_id(), &device) != 0 || device == NULL) {
		while (count-- > 0) {
			CFRelease(stream[count]);
		}
		say("the device cannot be made");
		return ERR_UNSUPPORTED;
	}
	d = derived_storage(device);
	memset(d, 0, sizeof(*d));
	d->streams = CFArrayCreate(NULL, (const void **)stream, count, &kCFTypeArrayCallBacks);
	d->supported = supported(device_props, sizeof(device_props) / sizeof(device_props[0]));
	pthread_mutex_lock(&run_lock);
	for (int i = 0; i < count; i++) {
		all_streams[i] = stream[i];     /* (kept by the device's array) */
	}
	pthread_mutex_unlock(&run_lock);
	for (int i = 0; i < count; i++) {
		CFRelease(stream[i]);
	}
	*out = device;
	say("the device made: %d streams (back, front, ultra-wide)", count);
	return 0;
}

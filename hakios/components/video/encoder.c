/*
 * The Pixel 8's video encoder (/dev/hakios-mfc, zuma_mfc.c) as VideoToolbox's H.264 and HEVC encoder, in videocodecd. Apple's
 * (AVE) finds no device here and there is no software one, so without this nothing records, exports or calls with video.
 *
 * The interface was read from H264H9.videoencoder (26.6.2): like the decoders' (inject_videocodecd.c) a CMBaseObject whose table has
 * a second class of functions; properties come through the base class.
 *
 * The hardware is opened with the first picture, when its format is known. It takes NV12 or BGRA surfaces in place and gives each
 * back coded at once (no B pictures), so pictures leave in the order they came.
 */
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <IOSurface/IOSurfaceRef.h>
#include <VideoToolbox/VideoToolbox.h>
#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "../../drivers/board/hakios_mfc.h"
#include "cmbase.h"

typedef struct OpaqueVTVideoEncoder *Encoder;
typedef struct OpaqueVTVideoEncoderSession *Session;
typedef struct OpaqueVTVideoEncoderFrame *Frame;
typedef OSStatus (*Create)(FourCharCode codec, CFAllocatorRef allocator, Encoder *out);

extern CMBaseObjectRef VTVideoEncoderGetCMBaseObject(Encoder);
extern CMBaseClassID VTVideoEncoderGetClassID(void);
extern OSStatus VTRegisterVideoEncoderWithInfo(FourCharCode codec, CFDictionaryRef info, Create create);
extern OSStatus VTEncoderSessionSetPixelBufferAttributes(Session, CFDictionaryRef);
/* a block of the session's memory pool, with room for padded writes where a file's writer wants that */
extern OSStatus VTEncoderSessionCreateCMBlockBuffer(Session, size_t length, CMBlockBufferRef *out);
extern OSStatus VTEncoderSessionCreateVideoFormatDescription(Session, CMVideoCodecType, int32_t width, int32_t height, CFDictionaryRef extensions,
    CMVideoFormatDescriptionRef *);
extern OSStatus VTEncoderSessionEmitEncodedFrame(Session, Frame, OSStatus, uint32_t flags, CMSampleBufferRef);
extern const CFStringRef kVTVideoEncoder_IsHardwareAccelerated, kVTVideoEncoder_Rating, kVTVideoEncoder_Hide;

struct encoder_class {
	uintptr_t version;
	OSStatus (*start)(Encoder, Session, CMVideoDimensions, CFDictionaryRef);
	OSStatus (*encode)(Encoder, Frame, CVPixelBufferRef, CMTime at, CMTime duration, CFDictionaryRef options, uint32_t *info);
	OSStatus (*complete)(Encoder, CMTime until);
	OSStatus (*supported)(Encoder, CFDictionaryRef *);
	OSStatus (*set)(Encoder, CFDictionaryRef);
	void *serializable;
	OSStatus (*prepare)(Encoder);
	void *rest[12];
};

enum { PARAMETER = -12902, NOT_SUPPORTED = -12900, MALFUNCTION = -12912, NOT_NOW = -12915, DROPPED = 1u << 1 };

struct encoder {
	Session session;
	CMVideoDimensions size;
	FourCharCode codec;
	bool hevc, reopen;
	int device;
	uint32_t pixels, full_range, colour;            /* the stream's as it was opened */
	uint32_t stride[2];
	uint32_t bitrate, count;
	int32_t since_key;
	CMTime key_at, last_at;
	CFMutableDictionaryRef properties;
	CMVideoFormatDescriptionRef format;
	uint8_t *sets;                                  /* the parameter sets FORMAT was made from, Annex B */
	size_t sets_length;
	uint8_t *out;
	size_t out_size;
};

static os_log_t log_to;

/* ---- properties ---- */

/* what clients may set; what is not used here is a hint that changes nothing a decoder sees */
static const CFStringRef known[] = {
	CFSTR("AverageBitRate"), CFSTR("ConstantBitRate"), CFSTR("DataRateLimits"), CFSTR("Quality"), CFSTR("ExpectedFrameRate"),
	CFSTR("MaxKeyFrameInterval"), CFSTR("MaxKeyFrameIntervalDuration"), CFSTR("AllowTemporalCompression"), CFSTR("ProfileLevel"),
	CFSTR("H264EntropyMode"), CFSTR("MinAllowedFrameQP"), CFSTR("MaxAllowedFrameQP"), CFSTR("ColorPrimaries"),
	CFSTR("TransferFunction"), CFSTR("YCbCrMatrix"),
	CFSTR("AllowFrameReordering"), CFSTR("AllowOpenGOP"), CFSTR("RealTime"), CFSTR("MaxFrameDelayCount"), CFSTR("SourceFrameCount"),
	CFSTR("ExpectedDuration"), CFSTR("PrioritizeEncodingSpeedOverQuality"), CFSTR("MaximizePowerEfficiency"),
	CFSTR("MoreFramesBeforeStart"), CFSTR("MoreFramesAfterEnd"), CFSTR("ThrottleForBackground"), CFSTR("ClientPID"), CFSTR("Priority"),
	CFSTR("Usage"), CFSTR("MinimizeMemoryUsage"), CFSTR("InputQueueMaxCount"), CFSTR("MaximumRealTimeFrameRate"),
	CFSTR("PixelAspectRatio"), CFSTR("CleanAperture"), CFSTR("ICCProfile"), CFSTR("FieldCount"), CFSTR("FieldDetail"),
	CFSTR("ProgressiveScan"), CFSTR("AspectRatio16x9"),
	/* what low-latency rate control sets; every picture is of the base layer here */
	CFSTR("EncoderUsage"), CFSTR("FigThreadPriority"), CFSTR("CallerID"), CFSTR("NumberOfTemporalLayers"),
	CFSTR("MinNumberOfTemporalLayers"), CFSTR("CalculateMeanSquaredError"), CFSTR("AllowQpModulation"),
};
#define KNOWN   (sizeof(known) / sizeof(known[0]))

static struct encoder *
of(Encoder e)
{
	return CMBaseObjectGetDerivedStorage(VTVideoEncoderGetCMBaseObject(e));
}

static double
number_of(const struct encoder *e, CFStringRef key, double otherwise)
{
	CFTypeRef value = CFDictionaryGetValue(e->properties, key);

	if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
		CFNumberGetValue(value, kCFNumberDoubleType, &otherwise);
	} else if (value != NULL && CFGetTypeID(value) == CFBooleanGetTypeID()) {
		otherwise = CFBooleanGetValue(value);
	}
	return otherwise;
}

static OSStatus
property_set(CMBaseObjectRef object, CFStringRef key, CFTypeRef value)
{
	struct encoder *e = CMBaseObjectGetDerivedStorage(object);

	for (size_t i = 0; i < KNOWN; i++) {
		if (!CFEqual(known[i], key)) {
			continue;
		}
		if (value == NULL || value == kCFNull) {
			CFDictionaryRemoveValue(e->properties, key);
		} else {
			CFTypeRef old = CFDictionaryGetValue(e->properties, key);

			/* the bit rate can follow at once, the stream's shape cannot */
			if ((i >= 7 && i <= 14 && (old == NULL || !CFEqual(old, value))) || CFEqual(key, CFSTR("Quality"))) {
				e->reopen = true;
			}
			CFDictionarySetValue(e->properties, key, value);
		}
		return noErr;
	}
	return NOT_SUPPORTED;
}

static OSStatus
property_copy(CMBaseObjectRef object, CFStringRef key, CFAllocatorRef allocator, void *out)
{
	struct encoder *e = CMBaseObjectGetDerivedStorage(object);
	CFTypeRef value = CFDictionaryGetValue(e->properties, key);
	const int32_t zero = 0;

	(void)allocator;
	if (CFEqual(key, CFSTR("AllowFrameReordering"))) {
		value = kCFBooleanFalse;
	} else if (CFEqual(key, CFSTR("UsingHardwareAcceleratedVideoEncoder"))) {
		value = kCFBooleanTrue;
	} else if (value == NULL && CFEqual(key, CFSTR("NumberOfPendingFrames"))) {
		*(CFTypeRef *)out = CFNumberCreate(NULL, kCFNumberSInt32Type, &zero);
		return noErr;
	} else if (value == NULL && CFEqual(key, CFSTR("AllowTemporalCompression"))) {
		value = kCFBooleanTrue;
	}
	if (value == NULL) {
		*(CFTypeRef *)out = NULL;
		for (size_t i = 0; i < KNOWN; i++) {
			if (CFEqual(known[i], key)) {
				return noErr;
			}
		}
		return NOT_SUPPORTED;
	}
	*(CFTypeRef *)out = CFRetain(value);
	return noErr;
}

static OSStatus
supported(Encoder self, CFDictionaryRef *out)
{
	const void *keys[] = { kVTPropertyReadWriteStatusKey }, *values[] = { kVTPropertyReadWriteStatus_ReadWrite };
	CFDictionaryRef about = CFDictionaryCreate(NULL, keys, values, 1, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFMutableDictionaryRef all = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

	(void)self;
	for (size_t i = 0; i < KNOWN; i++) {
		CFDictionarySetValue(all, known[i], about);
	}
	CFRelease(about);
	*out = all;
	return noErr;
}

static void
set_each(const void *key, const void *value, void *object)
{
	(void)property_set(object, key, value);
}

static OSStatus
set_all(Encoder self, CFDictionaryRef properties)
{
	if (properties != NULL) {
		CFDictionaryApplyFunction(properties, set_each, VTVideoEncoderGetCMBaseObject(self));
	}
	return noErr;
}

/* ---- the stream ---- */

/* the least level for macroblocks (H.264) or luma samples (HEVC) per picture and second, and kbit/s */
static uint32_t
level_for(const struct encoder *e, double frame_rate, uint32_t bitrate)
{
	static const struct { uint32_t level; double picture, second, kbits; } h264[] = {
		{ 10, 99, 1485, 64 }, { 11, 396, 3000, 192 }, { 12, 396, 6000, 384 }, { 13, 396, 11880, 768 }, { 20, 396, 11880, 2000 },
		{ 21, 792, 19800, 4000 }, { 22, 1620, 20250, 4000 }, { 30, 1620, 40500, 10000 }, { 31, 3600, 108000, 14000 },
		{ 32, 5120, 216000, 20000 }, { 40, 8192, 245760, 20000 }, { 41, 8192, 245760, 50000 }, { 42, 8704, 522240, 50000 },
		{ 50, 22080, 589824, 135000 }, { 51, 36864, 983040, 240000 }, { 52, 36864, 2073600, 240000 },
	}, hevc[] = {
		{ 30, 552960, 16588800, 6000 }, { 31, 983040, 33177600, 10000 }, { 40, 2228224, 66846720, 12000 },
		{ 41, 2228224, 133693440, 20000 }, { 50, 8912896, 267386880, 25000 }, { 51, 8912896, 534773760, 40000 },
		{ 52, 8912896, 1069547520, 60000 }, { 60, 35651584, 1069547520, 60000 }, { 61, 35651584, 2139095040, 120000 },
	};
	const double picture = e->hevc ? (double)e->size.width * e->size.height :
	    (double)((e->size.width + 15) / 16) * ((e->size.height + 15) / 16);
	const size_t count = e->hevc ? sizeof(hevc) / sizeof(hevc[0]) : sizeof(h264) / sizeof(h264[0]);

	for (size_t i = 0; i < count; i++) {
		const double p = e->hevc ? hevc[i].picture : h264[i].picture, s = e->hevc ? hevc[i].second : h264[i].second;
		const double k = e->hevc ? hevc[i].kbits : h264[i].kbits;

		if (picture <= p && picture * frame_rate <= s && bitrate <= k * 1000) {
			return e->hevc ? hevc[i].level : h264[i].level;
		}
	}
	return e->hevc ? 61 : 52;
}

/* "H264_High_4_1", "H264_Main_AutoLevel": what is said there */
static void
profile_read(const struct encoder *e, uint32_t *profile, uint32_t *level)
{
	CFTypeRef value = CFDictionaryGetValue(e->properties, CFSTR("ProfileLevel"));
	char name[96] = "";
	size_t end;

	*profile = 2;
	if (value != NULL && CFGetTypeID(value) == CFStringGetTypeID()) {
		CFStringGetCString(value, name, sizeof(name), kCFStringEncodingUTF8);
	}
	if (strstr(name, "ConstrainedBaseline") != NULL) {
		*profile = 3;
	} else if (strstr(name, "Baseline") != NULL) {
		*profile = 0;
	} else if (strstr(name, "ConstrainedHigh") != NULL) {
		*profile = 5;
	} else if (strstr(name, "Main") != NULL || strstr(name, "Extended") != NULL) {
		*profile = 1;
	}
	value = CFDictionaryGetValue(e->properties, CFSTR("H264EntropyMode"));
	if (value != NULL && CFEqual(value, CFSTR("CAVLC")) && *profile != 0) {
		*profile = 3;                           /* the one way to have it here; every decoder of the other profiles takes it */
	}
	end = strlen(name);
	if (end > 4 && name[end - 4] == '_' && name[end - 2] == '_' && name[end - 3] >= '1' && name[end - 3] <= '6') {
		*level = (uint32_t)(name[end - 3] - '0') * 10 + (uint32_t)(name[end - 1] - '0');
	}
}

static uint32_t
colour_of(const struct encoder *e, CVPixelBufferRef picture)
{
	CFTypeRef p = CFDictionaryGetValue(e->properties, CFSTR("ColorPrimaries"));
	CFTypeRef t = CFDictionaryGetValue(e->properties, CFSTR("TransferFunction"));
	CFTypeRef m = CFDictionaryGetValue(e->properties, CFSTR("YCbCrMatrix"));
	int a, b, c;

	p = CFRetain(p != NULL ? p : kCFNull);
	t = CFRetain(t != NULL ? t : kCFNull);
	m = CFRetain(m != NULL ? m : kCFNull);
#define FROM_PICTURE(what, key) if (what == kCFNull) { CFTypeRef found = CVBufferCopyAttachment(picture, key, NULL); \
	if (found != NULL) { CFRelease(what); what = found; } }
	FROM_PICTURE(p, kCVImageBufferColorPrimariesKey)
	FROM_PICTURE(t, kCVImageBufferTransferFunctionKey)
	FROM_PICTURE(m, kCVImageBufferYCbCrMatrixKey)
	a = CFGetTypeID(p) == CFStringGetTypeID() ? CVColorPrimariesGetIntegerCodePointForString(p) : 2;
	b = CFGetTypeID(t) == CFStringGetTypeID() ? CVTransferFunctionGetIntegerCodePointForString(t) : 2;
	c = CFGetTypeID(m) == CFStringGetTypeID() ? CVYCbCrMatrixGetIntegerCodePointForString(m) : 2;
	CFRelease(p);
	CFRelease(t);
	CFRelease(m);
	if (e->pixels != HAKIOS_MFC_NV12 && c == 2) {
		c = 1;                                  /* the hardware converts, by this */
		a = a == 2 ? 1 : a;
		b = b == 2 ? 1 : b;
	}
	if ((a == 2 && b == 2 && c == 2) || ((a | b | c) & ~0xff) != 0) {
		return 0;
	}
	return (uint32_t)(a << 16 | b << 8 | c);
}

static uint32_t
bitrate_of(const struct encoder *e, double frame_rate)
{
	double rate = number_of(e, CFSTR("ConstantBitRate"), number_of(e, CFSTR("AverageBitRate"), 0));
	CFTypeRef limits = CFDictionaryGetValue(e->properties, CFSTR("DataRateLimits"));

	if (rate <= 0) {
		rate = (double)e->size.width * e->size.height * frame_rate * (e->hevc ? 0.06 : 0.1);
	}
	if (limits != NULL && CFGetTypeID(limits) == CFArrayGetTypeID()) {
		for (CFIndex i = 0; i + 1 < CFArrayGetCount(limits); i += 2) {
			CFTypeRef b = CFArrayGetValueAtIndex(limits, i), s = CFArrayGetValueAtIndex(limits, i + 1);
			double bytes = 0, seconds = 0;

			if (CFGetTypeID(b) == CFNumberGetTypeID() && CFGetTypeID(s) == CFNumberGetTypeID() &&
			    CFNumberGetValue(b, kCFNumberDoubleType, &bytes) && CFNumberGetValue(s, kCFNumberDoubleType, &seconds) &&
			    bytes > 0 && seconds > 0 && bytes * 8 / seconds < rate) {
				rate = bytes * 8 / seconds;
			}
		}
	}
	return rate < 16000 ? 16000 : rate > 400e6 ? 400000000 : (uint32_t)rate;
}

static OSStatus
stream_open(struct encoder *e, CVPixelBufferRef picture)
{
	const double frame_rate = number_of(e, CFSTR("ExpectedFrameRate"), 30);
	const double quality = number_of(e, CFSTR("Quality"), -1);
	const bool by_quality = quality >= 0 && CFDictionaryGetValue(e->properties, CFSTR("AverageBitRate")) == NULL &&
	    CFDictionaryGetValue(e->properties, CFSTR("ConstantBitRate")) == NULL;
	struct hakios_mfc_encoder c = {
		.codec = e->hevc ? HAKIOS_MFC_HEVC_ENC : HAKIOS_MFC_H264_ENC,
		.width = (uint32_t)e->size.width, .height = (uint32_t)e->size.height, .pixels = e->pixels, .full_range = e->full_range,
		.colour = e->colour = colour_of(e, picture),
		.rate = by_quality ? HAKIOS_MFC_FIXED_QP :
		    CFDictionaryGetValue(e->properties, CFSTR("ConstantBitRate")) != NULL ? HAKIOS_MFC_CBR : HAKIOS_MFC_VBR,
		.frame_rate = frame_rate < 1 ? 30 : frame_rate > 240 ? 240 : (uint32_t)(frame_rate + 0.5),
		.qp = by_quality ? (uint32_t)(46 - 32 * (quality > 1 ? 1 : quality)) : 26,
		.qp_least = (uint32_t)number_of(e, CFSTR("MinAllowedFrameQP"), 10), .qp_most = (uint32_t)number_of(e, CFSTR("MaxAllowedFrameQP"), 51),
		.conversion = 3, .luma_stride = e->stride[0], .chroma_stride = e->stride[1], .key_interval = 0,                      /* asked for one by one */
	};

	if (e->device > 0) {
		close(e->device);
	}
	c.bitrate = e->bitrate = bitrate_of(e, c.frame_rate);
	profile_read(e, &c.profile, &c.level);
	if (e->hevc) {
		c.profile = 0;
	}
	if (c.level == 0) {
		c.level = level_for(e, c.frame_rate, c.bitrate);
	}
	c.qp_most = c.qp_most > 51 ? 51 : c.qp_most;
	c.qp_least = c.qp_least > c.qp_most ? c.qp_most : c.qp_least;
	if ((e->device = open("/dev/hakios-mfc", O_RDWR | O_CLOEXEC)) < 0) {
		os_log(log_to, "encoder: no device: errno %d", errno);
		return NOT_NOW;
	}
	if (ioctl(e->device, HAKIOS_MFC_ENCODER, &c) != 0) {
		os_log(log_to, "encoder %dx%d refused: errno %d", e->size.width, e->size.height, errno);
		close(e->device);
		e->device = -1;
		return MALFUNCTION;
	}
	os_log(log_to, "encoder: %s %dx%d, pixels %u%s, colour %#x, profile %u level %u, %u bit/s, %u/s, rate control %u",
	    e->hevc ? "HEVC" : "H.264", e->size.width, e->size.height, e->pixels, e->full_range ? " full range" : "", e->colour, c.profile,
	    c.level, c.bitrate, c.frame_rate, c.rate);
	e->reopen = false;
	e->since_key = -1;
	e->last_at = kCMTimeInvalid;
	return noErr;
}

static OSStatus
start(Encoder self, Session session, CMVideoDimensions size, CFDictionaryRef specification)
{
	struct encoder *e = of(self);
	const FourCharCode formats[] = {
		kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange, kCVPixelFormatType_32BGRA,
	};
	const int32_t align = 64;
	const void *numbers[3];
	CFMutableDictionaryRef attributes;
	CFDictionaryRef empty;
	CFArrayRef list;
	CFNumberRef n;
	OSStatus error;

	(void)specification;
	if (size.width < 32 || size.height < 32 || size.width > 8192 || size.height > 8192 || (size.width | size.height) & 1) {
		return PARAMETER;
	}
	e->session = session;
	e->size = size;
	attributes = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	for (int i = 0; i < 3; i++) {
		numbers[i] = CFNumberCreate(NULL, kCFNumberSInt32Type, &formats[i]);
	}
	list = CFArrayCreate(NULL, numbers, 3, &kCFTypeArrayCallBacks);
	CFDictionarySetValue(attributes, kCVPixelBufferPixelFormatTypeKey, list);
	CFRelease(list);
	for (int i = 0; i < 3; i++) {
		CFRelease(numbers[i]);
	}
#define SET(key, value) n = CFNumberCreate(NULL, kCFNumberSInt32Type, &(value)); CFDictionarySetValue(attributes, key, n); CFRelease(n)
	SET(kCVPixelBufferWidthKey, size.width);
	SET(kCVPixelBufferHeightKey, size.height);
	SET(kCVPixelBufferBytesPerRowAlignmentKey, align);
	empty = CFDictionaryCreate(NULL, NULL, NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFDictionarySetValue(attributes, kCVPixelBufferIOSurfacePropertiesKey, empty);
	CFRelease(empty);
	error = VTEncoderSessionSetPixelBufferAttributes(session, attributes);
	CFRelease(attributes);
	return error;
}

/* ---- a picture ---- */

/* the next NAL unit at or after *AT: its place and length without start code; false at the end */
static bool
unit_next(const uint8_t *b, size_t length, size_t *at, const uint8_t **unit, size_t *size)
{
	size_t from = *at, to;

	while (from + 3 <= length && !(b[from] == 0 && b[from + 1] == 0 && b[from + 2] == 1)) {
		from++;
	}
	if (from + 3 >= length) {
		return false;
	}
	from += 3;
	to = from;
	while (to + 3 <= length && !(b[to] == 0 && b[to + 1] == 0 && b[to + 2] <= 1)) {
		to++;
	}
	if (to + 3 > length) {
		to = length;
	}
	*at = to;
	while (to > from && b[to - 1] == 0) {
		to--;                                   /* zeros between units are not theirs */
	}
	*unit = b + from;
	*size = to - from;
	return true;
}

/* the format description from the parameter sets at the head of a key frame */
static OSStatus
format_make(struct encoder *e, const uint8_t **sets, const size_t *sizes, size_t count)
{
	CMVideoFormatDescriptionRef plain = NULL;
	OSStatus error = e->hevc ? CMVideoFormatDescriptionCreateFromHEVCParameterSets(NULL, count, sets, sizes, 4, NULL, &plain) :
	    CMVideoFormatDescriptionCreateFromH264ParameterSets(NULL, count, sets, sizes, 4, &plain);

	if (error != noErr) {
		os_log(log_to, "encoder: parameter sets refused: %d", (int)error);
		return error;
	}
	if (e->format != NULL) {
		CFRelease(e->format);
		e->format = NULL;
	}
	error = VTEncoderSessionCreateVideoFormatDescription(e->session, e->codec, e->size.width, e->size.height,
	    CMFormatDescriptionGetExtensions(plain), &e->format);
	if (error != noErr) {
		os_log(log_to, "encoder: no format description: %d", (int)error);
	}
	CFRelease(plain);
	return error;
}

/* LENGTH bytes of Annex B in e->out as a sample */
static OSStatus
sample_make(struct encoder *e, size_t length, bool key, CMTime at, CMTime duration, CMSampleBufferRef *out)
{
	const uint8_t *sets[8], *unit;
	size_t sizes[8], count = 0, here = 0, size, total = 0, put = 0;
	const CMSampleTimingInfo timing = { duration, at, kCMTimeInvalid };
	CMBlockBufferRef block = NULL;
	CFMutableDictionaryRef about;
	OSStatus error = noErr;

	while (unit_next(e->out, length, &here, &unit, &size)) {
		const int type = size == 0 ? -1 : e->hevc ? unit[0] >> 1 & 63 : unit[0] & 31;

		if (type >= 0 && !(e->hevc ? type >= 32 && type <= 35 : type >= 7 && type <= 9)) {
			total += 4 + size;
		}
	}
	if (total == 0) {
		return MALFUNCTION;
	}
	if ((error = VTEncoderSessionCreateCMBlockBuffer(e->session, total, &block)) != noErr) {
		os_log(log_to, "encoder: no block of %zu bytes: %d", total, (int)error);
		return error;
	}
	here = 0;
	while (unit_next(e->out, length, &here, &unit, &size)) {
		const int type = size == 0 ? -1 : e->hevc ? unit[0] >> 1 & 63 : unit[0] & 31;

		if (e->hevc ? type >= 32 && type <= 34 : type == 7 || type == 8) {
			if (count < 8) {
				sets[count] = unit;
				sizes[count++] = size;
			}
		} else if (type >= 0 && type != (e->hevc ? 35 : 9)) {
			const uint8_t head[4] = { (uint8_t)(size >> 24), (uint8_t)(size >> 16), (uint8_t)(size >> 8), (uint8_t)size };

			if ((error = CMBlockBufferReplaceDataBytes(head, block, put, 4)) != noErr ||
			    (error = CMBlockBufferReplaceDataBytes(unit, block, put + 4, size)) != noErr) {
				CFRelease(block);
				return error;
			}
			put += 4 + size;
		}
	}
	if (count != 0) {
		const size_t span = (size_t)(sets[count - 1] + sizes[count - 1] - e->out);

		if (e->format == NULL || span != e->sets_length || memcmp(e->sets, e->out, span) != 0) {
			if ((error = format_make(e, sets, sizes, count)) != noErr) {
				CFRelease(block);
				return error;
			}
			free(e->sets);
			e->sets = malloc(span);
			e->sets_length = e->sets != NULL ? span : 0;
			if (e->sets != NULL) {
				memcpy(e->sets, e->out, span);
			}
		}
	}
	if (put != total || e->format == NULL) {
		CFRelease(block);
		return MALFUNCTION;
	}
	error = CMSampleBufferCreateReady(NULL, block, e->format, 1, 1, &timing, 1, &put, out);
	CFRelease(block);
	if (error != noErr) {
		return error;
	}
	about = (CFMutableDictionaryRef)CFArrayGetValueAtIndex(CMSampleBufferGetSampleAttachmentsArray(*out, true), 0);
	if (!key) {
		CFDictionarySetValue(about, kCMSampleAttachmentKey_NotSync, kCFBooleanTrue);
	}
	CFDictionarySetValue(about, kCMSampleAttachmentKey_DependsOnOthers, key ? kCFBooleanFalse : kCFBooleanTrue);
	return noErr;
}

static bool
key_due(const struct encoder *e, CMTime at, CFDictionaryRef options)
{
	const double interval = number_of(e, CFSTR("MaxKeyFrameInterval"), 0), seconds = number_of(e, CFSTR("MaxKeyFrameIntervalDuration"), 0);

	return e->since_key < 0 || number_of(e, CFSTR("AllowTemporalCompression"), 1) == 0 ||
	    (options != NULL && CFDictionaryGetValue(options, kVTEncodeFrameOptionKey_ForceKeyFrame) == kCFBooleanTrue) ||
	    (interval > 0 && e->since_key + 1 >= interval) ||
	    (seconds > 0 && CMTIME_IS_NUMERIC(at) && CMTIME_IS_NUMERIC(e->key_at) && CMTimeGetSeconds(CMTimeSubtract(at, e->key_at)) >= seconds);
}

static OSStatus
encode(Encoder self, Frame frame, CVPixelBufferRef picture, CMTime at, CMTime duration, CFDictionaryRef options, uint32_t *info)
{
	struct encoder *e = of(self);
	const FourCharCode format = CVPixelBufferGetPixelFormatType(picture);
	const uint32_t pixels = format == kCVPixelFormatType_32BGRA ? HAKIOS_MFC_BGRA : HAKIOS_MFC_NV12;
	const uint32_t full = format == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange;
	const uint32_t luma = (uint32_t)(pixels == HAKIOS_MFC_NV12 ? CVPixelBufferGetBytesPerRowOfPlane(picture, 0) : CVPixelBufferGetBytesPerRow(picture));
	const uint32_t chroma = pixels == HAKIOS_MFC_NV12 ? (uint32_t)CVPixelBufferGetBytesPerRowOfPlane(picture, 1) : 0;
	const size_t most = (size_t)e->size.width * (size_t)e->size.height * 3 / 2 + (256u << 10);
	IOSurfaceRef surface = CVPixelBufferGetIOSurface(picture);
	struct hakios_mfc_encode c = { .delta = 333, .tag = e->count++ };
	CMSampleBufferRef sample = NULL;
	OSStatus error = noErr;
	bool key = false;

	if (surface == NULL || (int32_t)CVPixelBufferGetWidth(picture) != e->size.width || (int32_t)CVPixelBufferGetHeight(picture) != e->size.height) {
		error = PARAMETER;
	} else if (e->out_size < most) {
		free(e->out);
		e->out = malloc(most);
		e->out_size = e->out != NULL ? most : 0;
		error = e->out != NULL ? noErr : kCMBlockBufferBlockAllocationFailedErr;
	}
	if (error == noErr && (e->device <= 0 || e->reopen || pixels != e->pixels || full != e->full_range || luma != e->stride[0] ||
	    chroma != e->stride[1])) {
		e->stride[0] = luma;
		e->stride[1] = chroma;
		e->pixels = pixels;
		e->full_range = full;
		error = stream_open(e, picture);
	}
	if (error == noErr) {
		const uint32_t bitrate = bitrate_of(e, number_of(e, CFSTR("ExpectedFrameRate"), 30));

		key = key_due(e, at, options);
		if (CMTIME_IS_NUMERIC(at) && CMTIME_IS_NUMERIC(e->last_at)) {
			const double delta = CMTimeGetSeconds(CMTimeSubtract(at, e->last_at)) * 10000;

			c.delta = delta < 1 ? 1 : delta > 10000 ? 10000 : (uint32_t)delta;
		}
		c.bitrate = bitrate != e->bitrate ? bitrate : 0;
		e->bitrate = bitrate;
		c.key = key;
		c.out = (uintptr_t)e->out;
		c.out_size = (uint32_t)e->out_size;
		c.surface = IOSurfaceGetID(surface);
		/* waits until the GPU has drawn it */
		CVPixelBufferLockBaseAddress(picture, kCVPixelBufferLock_ReadOnly);
		if (ioctl(e->device, HAKIOS_MFC_ENCODE, &c) != 0) {
			os_log(log_to, "encoder: picture %u: errno %d", c.tag, errno);
			error = MALFUNCTION;
		} else if (c.status == HAKIOS_MFC_REFUSED) {
			os_log(log_to, "encoder: picture %u refused: error %#x", c.tag, c.error);
			error = MALFUNCTION;
		}
		CVPixelBufferUnlockBaseAddress(picture, kCVPixelBufferLock_ReadOnly);
		e->reopen |= error != noErr;            /* begun again with the next */
	}
	if (error == noErr && c.length != 0) {
		key = c.type == 1 && key;
		error = sample_make(e, c.length, key, at, duration, &sample);
		e->last_at = at;
		e->since_key = key ? 0 : e->since_key + 1;
		if (key) {
			e->key_at = at;
		}
	}
	if (error != noErr) {
		os_log(log_to, "encoder: picture %u lost: %d", c.tag, (int)error);
	}
	(void)VTEncoderSessionEmitEncodedFrame(e->session, frame, error, (info != NULL ? *info : 0) | (error == noErr && sample == NULL ? DROPPED : 0),
	    sample);
	if (sample != NULL) {
		CFRelease(sample);
	}
	return noErr;
}

static OSStatus
complete(Encoder self, CMTime until)
{
	(void)self;
	(void)until;
	return noErr;
}

static OSStatus
prepare(Encoder self)
{
	(void)self;
	return noErr;
}

static void
finalize(CMBaseObjectRef object)
{
	struct encoder *e = CMBaseObjectGetDerivedStorage(object);

	if (e->device > 0) {
		close(e->device);
	}
	if (e->format != NULL) {
		CFRelease(e->format);
	}
	if (e->properties != NULL) {
		CFRelease(e->properties);
	}
	free(e->sets);
	free(e->out);
	bzero(e, sizeof(*e));
}

static CFStringRef
describe(CMBaseObjectRef object)
{
	return CFStringCreateWithFormat(NULL, NULL, CFSTR("<MFC encoder %p>"), object);
}

static const CMBaseClass base_class = {
	.version = 1, .derivedStorageSize = sizeof(struct encoder), .finalize = finalize, .copyDebugDescription = describe,
	.copyProperty = property_copy, .setProperty = property_set,
};
static const struct encoder_class functions = {
	.version = 1, .start = start, .encode = encode, .complete = complete, .supported = supported, .set = set_all, .prepare = prepare,
};
static const struct { CMBaseVTable base; const struct encoder_class *functions; } table = { { NULL, &base_class }, &functions };

static OSStatus
create(FourCharCode codec, CFAllocatorRef allocator, Encoder *out)
{
	CMBaseObjectRef object = NULL;
	OSStatus error = CMDerivedObjectCreate(allocator, &table.base, VTVideoEncoderGetClassID(), &object);

	*out = NULL;
	if (error == noErr) {
		struct encoder *e = CMBaseObjectGetDerivedStorage(object);

		bzero(e, sizeof(*e));
		e->codec = codec;
		e->hevc = codec == 'hvc1' || codec == 'hev1';
		e->properties = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
		e->key_at = e->last_at = kCMTimeInvalid;
		*out = (Encoder)object;
	}
	return error;
}

void
hakios_encoders_register(os_log_t log)
{
	const int32_t best = 1000;
	CFNumberRef rating = CFNumberCreate(NULL, kCFNumberSInt32Type, &best);
	CFMutableDictionaryRef about = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const struct { FourCharCode codec; CFStringRef name; bool hidden; } codecs[] = {
		/* the names Apple's plug-in lists in every process, which an app may ask for by name */
		{ 'avc1', CFSTR("com.apple.videotoolbox.videoencoder.h264"), false },
		{ 'hvc1', CFSTR("com.apple.videotoolbox.videoencoder.hevc"), false },
		{ 'avc1', CFSTR("com.apple.videotoolbox.videoencoder.ave.avc"), true },
		{ 'hvc1', CFSTR("com.apple.videotoolbox.videoencoder.ave.hevc"), true },
		{ 'avc1', CFSTR("com.apple.videotoolbox.videoencoder.h264.rtvc"), true },
		{ 'hvc1', CFSTR("com.apple.videotoolbox.videoencoder.hevc.rtvc"), true },
	};

	log_to = log;
	CFDictionarySetValue(about, kVTVideoEncoder_IsHardwareAccelerated, kCFBooleanTrue);
	CFDictionarySetValue(about, kVTVideoEncoder_Rating, rating);
	for (size_t i = 0; i < sizeof(codecs) / sizeof(codecs[0]); i++) {
		OSStatus error;

		/*
		 * The names clients ask Apple's hardware encoders by. A session with low-latency rate control (WebRTC, MediaRecorder)
		 * asks for .rtvc, which is VideoProcessing's wrapper: at the first picture it opens AVE's own ("...videoencoder.h264"),
		 * finds none (-12908) and codes nothing. It registers later and rated -1, so this one is taken in its place.
		 */
		CFDictionarySetValue(about, CFSTR("CMClassImplementationID"), codecs[i].name);
		CFDictionarySetValue(about, kVTVideoEncoder_Hide, codecs[i].hidden ? kCFBooleanTrue : kCFBooleanFalse);
		error = VTRegisterVideoEncoderWithInfo(codecs[i].codec, about, create);

		if (error != noErr) {
			os_log(log_to, "encoder %zu not registered: %d", i, (int)error);
		}
	}
	CFRelease(about);
	CFRelease(rating);
}

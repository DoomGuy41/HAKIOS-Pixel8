/*
 * live_frames.c: the frames a Live Photo keeps from before the photograph (cameracaptured, iOS 26).
 *
 * BWIrisStagingNode holds the last seconds of film, each frame as a JPEG that the iPhone's JPEG engine makes
 * (-[BWIntermediateJPEGCompressor newJPEGSampleBufferFromUncompressedSampleBuffer:]). There is no such engine here: CMPhoto
 * answered -16994 for every frame, nothing was ever kept, the film of a Live Photo failed (-16958), and every photograph first
 * waited a whole second for frames to be there (-waitUntilReadyToReceiveRequestsWithTimeout:).
 *
 * The frames are made HEVC pictures instead, each on its own, by the Pixel's video encoder (VideoToolbox, components/video), and
 * pictures again by its decoder where the film is written (-[BWPhotoDecompressor newUncompressedSampleBufferFromSampleBuffer:]).
 * A sample that is none of ours goes the way it always did.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <VideoToolbox/VideoToolbox.h>
#include <dlfcn.h>
#include <mach/mach_time.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <pthread.h>
#include <stdbool.h>
#include "live_frames.h"

typedef CMSampleBufferRef (*sample_fn)(id, SEL, CMSampleBufferRef);
typedef void (*dealloc_fn)(id, SEL);

static void (*say)(const char *format, ...);
static sample_fn was_decompressed;
static dealloc_fn compressor_gone, decompressor_gone;

static pthread_mutex_t in_lock = PTHREAD_MUTEX_INITIALIZER, out_lock = PTHREAD_MUTEX_INITIALIZER;

/* the encoder, and whose it is */
static struct {
	const void *owner;
	VTCompressionSessionRef session;
	int32_t width, height;
	uint64_t frames, bytes, ticks, failed;
} in;

/* the decoder */
static struct {
	const void *owner;
	VTDecompressionSessionRef session;
	CMFormatDescriptionRef of, picture;
	uint64_t frames, ticks, failed;
} out;

static void
encoded(void *context, __unused void *frame, OSStatus status, __unused VTEncodeInfoFlags flags, CMSampleBufferRef sample)
{
	(void)context;
	if (status == noErr && sample != NULL && frame != NULL && *(CMSampleBufferRef *)frame == NULL) {
		*(CMSampleBufferRef *)frame = (CMSampleBufferRef)CFRetain(sample);
	}
}

static void
decoded(__unused void *context, void *frame, OSStatus status, __unused VTDecodeInfoFlags flags, CVImageBufferRef image,
    __unused CMTime at, __unused CMTime duration)
{
	if (status == noErr && image != NULL && frame != NULL && *(CVImageBufferRef *)frame == NULL) {
		*(CVImageBufferRef *)frame = (CVImageBufferRef)CFRetain(image);
	}
}

static void
encoder_end(void)
{
	if (in.session != NULL) {
		VTCompressionSessionInvalidate(in.session);
		CFRelease(in.session);
		in.session = NULL;
	}
}

static void
set_number(VTSessionRef session, CFStringRef key, int32_t value)
{
	CFNumberRef n = CFNumberCreate(NULL, kCFNumberSInt32Type, &value);

	VTSessionSetProperty(session, key, n);
	CFRelease(n);
}

static bool
encoder_begin(int32_t width, int32_t height)
{
	if (in.session != NULL && in.width == width && in.height == height) {
		return true;
	}
	encoder_end();
	OSStatus err = VTCompressionSessionCreate(NULL, width, height, kCMVideoCodecType_HEVC, NULL, NULL, NULL, encoded, NULL, &in.session);
	if (err != noErr) {
		in.session = NULL;
		if (in.failed++ == 0) {
			say("hakios: live frames: no encoder of %dx%d: %d\n", width, height, (int)err);
		}
		return false;
	}
	in.width = width;
	in.height = height;
	VTSessionSetProperty(in.session, kVTCompressionPropertyKey_RealTime, kCFBooleanTrue);
	VTSessionSetProperty(in.session, kVTCompressionPropertyKey_AllowTemporalCompression, kCFBooleanFalse);
	VTSessionSetProperty(in.session, kVTCompressionPropertyKey_AllowFrameReordering, kCFBooleanFalse);
	set_number(in.session, kVTCompressionPropertyKey_ExpectedFrameRate, 30);
	/* (15 frames a second come: about 280 KB each, 25 of them kept) */
	set_number(in.session, kVTCompressionPropertyKey_AverageBitRate, width * height / 1000 * 1000 * 15);
	VTCompressionSessionPrepareToEncodeFrames(in.session);
	say("hakios: live frames: kept as HEVC pictures of %dx%d\n", width, height);
	return true;
}

/* the C functions of CMCapture that carry a sample's metadata and attached media over */
static void
take_over(CMSampleBufferRef from, CMSampleBufferRef to)
{
	static void (*media)(CMSampleBufferRef, CMSampleBufferRef);
	static CFStringRef *metadata;
	static bool looked;

	if (!looked) {
		looked = true;
		media = (void (*)(CMSampleBufferRef, CMSampleBufferRef))dlsym(RTLD_DEFAULT, "BWSampleBufferPropagateAttachedMedia");
		metadata = (CFStringRef *)dlsym(RTLD_DEFAULT, "kFigCaptureSampleBufferAttachmentKey_MetadataDictionary");
		if (media == NULL || metadata == NULL) {
			say("hakios: live frames: CMCapture's %s not found\n", media == NULL ? "attached media" : "metadata key");
		}
	}
	CMPropagateAttachments(from, to);
	CFTypeRef m = metadata != NULL ? CMGetAttachment(from, *metadata, NULL) : NULL;
	if (m != NULL && CFGetTypeID(m) == CFDictionaryGetTypeID()) {
		CFMutableDictionaryRef own = CFDictionaryCreateMutableCopy(NULL, 0, (CFDictionaryRef)m);
		CMSetAttachment(to, *metadata, own, kCMAttachmentMode_ShouldPropagate);
		CFRelease(own);
	}
	if (media != NULL) {
		media(from, to);
	}
}

static CMSampleBufferRef
compress(id self, __unused SEL selector, CMSampleBufferRef sample)
{
	CVImageBufferRef image = sample != NULL ? CMSampleBufferGetImageBuffer(sample) : NULL;
	CMSampleBufferRef hevc = NULL, made = NULL;
	CMSampleTimingInfo timing;

	if (image == NULL || CMSampleBufferGetSampleTimingInfo(sample, 0, &timing) != noErr) {
		return NULL;
	}
	pthread_mutex_lock(&in_lock);
	if (in.owner != (const void *)self) {
		encoder_end();
		in.owner = (const void *)self;
	}
	if (encoder_begin((int32_t)CVPixelBufferGetWidth(image), (int32_t)CVPixelBufferGetHeight(image))) {
		const uint64_t from = mach_absolute_time();
		OSStatus err = VTCompressionSessionEncodeFrame(in.session, image, timing.presentationTimeStamp, timing.duration, NULL, &hevc, NULL);

		if (err == noErr) {
			err = VTCompressionSessionCompleteFrames(in.session, kCMTimeInvalid);
		}
		in.ticks += mach_absolute_time() - from;
		if (hevc == NULL) {
			if (in.failed++ % 300 == 0) {
				say("hakios: live frames: a frame could not be kept: %d (%llu so far)\n", (int)err, in.failed);
			}
			encoder_end();
		}
	}
	if (hevc != NULL) {
		CMBlockBufferRef data = CMSampleBufferGetDataBuffer(hevc);
		const size_t size = CMSampleBufferGetTotalSampleSize(hevc);

		/* a sample of its own: the encoder's timing and attachments stay behind */
		if (CMSampleBufferCreate(NULL, data, true, NULL, NULL, CMSampleBufferGetFormatDescription(hevc), 1, 1, &timing, 1, &size, &made) == noErr) {
			take_over(sample, made);
		}
		in.bytes += size;
		if (++in.frames % 300 == 0) {
			mach_timebase_info_data_t tb;

			mach_timebase_info(&tb);
			say("hakios: live frames: %llu kept, %.1f ms and %llu KB each\n", in.frames,
			    (double)in.ticks * tb.numer / tb.denom / 1e6 / 300, in.bytes / 300 / 1024);
			in.ticks = in.bytes = 0;
		}
		CFRelease(hevc);
	}
	pthread_mutex_unlock(&in_lock);
	return made;
}

static void
decoder_end(void)
{
	if (out.session != NULL) {
		VTDecompressionSessionInvalidate(out.session);
		CFRelease(out.session);
		out.session = NULL;
	}
	if (out.of != NULL) {
		CFRelease(out.of);
		out.of = NULL;
	}
}

static bool
decoder_begin(CMFormatDescriptionRef of, id decompressor)
{
	if (out.session != NULL && out.of != NULL && (CFEqual(of, out.of) || VTDecompressionSessionCanAcceptFormatDescription(out.session, of))) {
		return true;
	}
	decoder_end();

	/* pictures as its own pool would have them */
	SEL pool_of = sel_registerName("outputPixelBufferPool");
	CVPixelBufferPoolRef pool = class_respondsToSelector(object_getClass(decompressor), pool_of) ?
	    ((CVPixelBufferPoolRef (*)(id, SEL))objc_msgSend)(decompressor, pool_of) : NULL;
	int32_t format = kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
	if (pool != NULL && CFGetTypeID(pool) == CVPixelBufferPoolGetTypeID()) {
		CFTypeRef f = CFDictionaryGetValue(CVPixelBufferPoolGetPixelBufferAttributes(pool), kCVPixelBufferPixelFormatTypeKey);

		if (f != NULL && CFGetTypeID(f) == CFNumberGetTypeID()) {
			CFNumberGetValue(f, kCFNumberSInt32Type, &format);
		}
	}
	CFNumberRef number = CFNumberCreate(NULL, kCFNumberSInt32Type, &format);
	CFDictionaryRef none = CFDictionaryCreate(NULL, NULL, NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const void *keys[] = { kCVPixelBufferPixelFormatTypeKey, kCVPixelBufferIOSurfacePropertiesKey }, *values[] = { number, none };
	CFDictionaryRef want = CFDictionaryCreate(NULL, keys, values, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const VTDecompressionOutputCallbackRecord call = { decoded, NULL };
	OSStatus err = VTDecompressionSessionCreate(NULL, of, NULL, want, &call, &out.session);

	CFRelease(want);
	CFRelease(none);
	CFRelease(number);
	if (err != noErr) {
		out.session = NULL;
		say("hakios: live frames: no decoder: %d\n", (int)err);
		return false;
	}
	out.of = (CMFormatDescriptionRef)CFRetain(of);
	say("hakios: live frames: pictures again as %c%c%c%c\n", format >> 24, format >> 16 & 0xff, format >> 8 & 0xff, format & 0xff);
	return true;
}

static CMSampleBufferRef
decompress(id self, SEL selector, CMSampleBufferRef sample)
{
	static OSStatus (*with_picture)(CMSampleBufferRef, CVImageBufferRef, CMFormatDescriptionRef *, CMSampleBufferRef *);
	CMFormatDescriptionRef of = sample != NULL ? CMSampleBufferGetFormatDescription(sample) : NULL;
	CVImageBufferRef image = NULL;
	CMSampleBufferRef made = NULL;

	if (of == NULL || CMFormatDescriptionGetMediaSubType(of) != kCMVideoCodecType_HEVC) {
		return was_decompressed(self, selector, sample);
	}
	pthread_mutex_lock(&out_lock);
	if (with_picture == NULL) {
		with_picture = (OSStatus (*)(CMSampleBufferRef, CVImageBufferRef, CMFormatDescriptionRef *, CMSampleBufferRef *))
		    dlsym(RTLD_DEFAULT, "BWCMSampleBufferCreateCopyWithNewPixelBuffer");
	}
	out.owner = (const void *)self;
	if (with_picture != NULL && decoder_begin(of, self)) {
		const uint64_t from = mach_absolute_time();
		OSStatus err = VTDecompressionSessionDecodeFrame(out.session, sample, 0, &image, NULL);

		VTDecompressionSessionWaitForAsynchronousFrames(out.session);
		out.ticks += mach_absolute_time() - from;
		if (image != NULL) {
			with_picture(sample, image, &out.picture, &made);
			CFRelease(image);
			if (++out.frames % 40 == 0) {
				mach_timebase_info_data_t tb;

				mach_timebase_info(&tb);
				say("hakios: live frames: 40 pictures again, %.1f ms each\n", (double)out.ticks * tb.numer / tb.denom / 1e6 / 40);
				out.ticks = 0;
			}
		} else if (out.failed++ % 30 == 0) {
			say("hakios: live frames: a frame did not become a picture again: %d (%llu so far)\n", (int)err, out.failed);
		}
	}
	pthread_mutex_unlock(&out_lock);
	return made;
}

static void
compressor_dealloc(id self, SEL selector)
{
	pthread_mutex_lock(&in_lock);
	if (in.owner == (const void *)self) {
		encoder_end();
		in.owner = NULL;
	}
	pthread_mutex_unlock(&in_lock);
	compressor_gone(self, selector);
}

static void
decompressor_dealloc(id self, SEL selector)
{
	pthread_mutex_lock(&out_lock);
	if (out.owner == (const void *)self) {
		decoder_end();
		if (out.picture != NULL) {
			CFRelease(out.picture);
			out.picture = NULL;
		}
		out.owner = NULL;
	}
	pthread_mutex_unlock(&out_lock);
	decompressor_gone(self, selector);
}

void
live_frames_init(replace_fn replace, void (*log)(const char *format, ...))
{
	IMP was;

	say = log;
	if (!replace("BWPhotoDecompressor", "newUncompressedSampleBufferFromSampleBuffer:", "^{}@:^{}", (IMP)decompress, &was)) {
		return;
	}
	was_decompressed = (sample_fn)was;
	if (replace("BWPhotoDecompressor", "dealloc", "v@:", (IMP)decompressor_dealloc, &was)) {
		decompressor_gone = (dealloc_fn)was;
	}
	if (replace("BWIntermediateJPEGCompressor", "dealloc", "v@:", (IMP)compressor_dealloc, &was)) {
		compressor_gone = (dealloc_fn)was;
		replace("BWIntermediateJPEGCompressor", "newJPEGSampleBufferFromUncompressedSampleBuffer:", "^{}@:^{}", (IMP)compress, NULL);
	}
}

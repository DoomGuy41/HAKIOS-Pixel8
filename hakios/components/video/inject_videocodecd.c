/*
 * The Pixel 8's video decoder (/dev/hakios-mfc, zuma_mfc.c) as a VideoToolbox decoder, in videocodecd: the process that
 * decodes for every other one. Apple's hardware decoder (AVD) finds none of its devices here, and what is left decodes in
 * software; this one is registered beside those as hardware with a higher rating, so it is asked first. A stream it cannot
 * take is refused in StartSession, and VideoToolbox goes on to the software.
 *
 * The plug-in interface was read from VCPMP4V.videodecoder and VideoToolbox (26.6.2): a CMBaseObject whose table has a
 * second class of functions, VTRegisterVideoDecoderWithInfo(codec, info, create).
 *
 * Pictures are decoded one by one in the order they come, straight into the session's IOSurfaces; VideoToolbox puts them in
 * the order they are shown. A picture later ones refer to is kept from the pool until the hardware lets go of it.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <IOSurface/IOSurfaceRef.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <os/log.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "../../drivers/board/hakios_mfc.h"
#include "cmbase.h"

typedef struct OpaqueVTVideoDecoder *Decoder;
typedef struct OpaqueVTVideoDecoderSession *Session;
typedef struct OpaqueVTVideoDecoderFrame *Frame;
typedef OSStatus (*Create)(FourCharCode codec, CFAllocatorRef allocator, Decoder *out);

extern CMBaseObjectRef VTVideoDecoderGetCMBaseObject(Decoder);
extern CMBaseClassID VTVideoDecoderGetClassID(void);
extern OSStatus VTRegisterVideoDecoderWithInfo(FourCharCode codec, CFDictionaryRef info, Create create);
extern OSStatus VTDecoderSessionSetPixelBufferAttributes(Session, CFDictionaryRef);
extern CVPixelBufferPoolRef VTDecoderSessionGetPixelBufferPool(Session);
extern OSStatus VTDecoderSessionEmitDecodedFrame(Session, Frame, OSStatus, uint32_t flags, CVImageBufferRef);
extern const CFStringRef kVTVideoDecoder_IsHardwareAccelerated, kVTVideoDecoderInfo_Rating;

struct decoder_class {
	uintptr_t version;
	OSStatus (*start)(Decoder, Session, CMVideoFormatDescriptionRef);
	OSStatus (*decode)(Decoder, Frame, CMSampleBufferRef, uint32_t flags, uint32_t *info);
	void *supported_properties, *set_properties, *serializable_properties;
	Boolean (*can_accept)(Decoder, CMFormatDescriptionRef);
	OSStatus (*finish)(Decoder);
	void *rest[4];
};

enum { BAD_DATA = -12909, UNSUPPORTED = -12910, MALFUNCTION = -12911, NOT_NOW = -12903, DROPPED = 1u << 1 };

struct decoder {
	Session session;
	CMVideoFormatDescriptionRef format;
	int device;
	FourCharCode codec;
	bool hevc, first, ready, hurt;          /* ready: the hardware has its buffers; hurt: it refused a picture */
	int length_bytes;
	uint32_t slots, used, given, count;
	CVPixelBufferRef held[HAKIOS_MFC_SLOTS];
	uint32_t surface[HAKIOS_MFC_SLOTS];     /* what the kernel has mapped there */
	uint8_t *sets;                          /* the parameter sets, Annex B */
	size_t sets_length;
	uint8_t *stream;
	size_t stream_size;
};

static os_log_t log_to;

static struct decoder *
of(Decoder d)
{
	return CMBaseObjectGetDerivedStorage(VTVideoDecoderGetCMBaseObject(d));
}

static void
let_go(struct decoder *d, uint32_t slots)
{
	for (uint32_t i = 0; i < HAKIOS_MFC_SLOTS; i++) {
		if (slots & (1u << i) && d->held[i] != NULL) {
			CVPixelBufferRelease(d->held[i]);
			d->held[i] = NULL;
		}
	}
}

static void
finalize(CMBaseObjectRef object)
{
	struct decoder *d = CMBaseObjectGetDerivedStorage(object);

	if (d->device > 0) {
		close(d->device);
	}
	let_go(d, ~0u);
	free(d->sets);
	free(d->stream);
	if (d->format != NULL) {
		CFRelease(d->format);
	}
	bzero(d, sizeof(*d));
}

static CFStringRef
describe(CMBaseObjectRef object)
{
	return CFStringCreateWithFormat(NULL, NULL, CFSTR("<hakios MFC decoder %p>"), object);
}

static bool
sets_add(struct decoder *d, const uint8_t *data, size_t length)
{
	uint8_t *more = realloc(d->sets, d->sets_length + 4 + length);

	if (more == NULL) {
		return false;
	}
	d->sets = more;
	memcpy(d->sets + d->sets_length, "\0\0\0\1", 4);
	memcpy(d->sets + d->sets_length + 4, data, length);
	d->sets_length += 4 + length;
	return true;
}

static OSStatus
sets_read(struct decoder *d, CMVideoFormatDescriptionRef format)
{
	size_t count = 1;

	d->sets_length = 0;
	for (size_t i = 0; i < count; i++) {
		const uint8_t *set;
		size_t length;
		OSStatus error = d->hevc ?
		    CMVideoFormatDescriptionGetHEVCParameterSetAtIndex(format, i, &set, &length, &count, &d->length_bytes) :
		    CMVideoFormatDescriptionGetH264ParameterSetAtIndex(format, i, &set, &length, &count, &d->length_bytes);

		if (error != noErr || count == 0 || !sets_add(d, set, length)) {
			return error != noErr ? error : UNSUPPORTED;
		}
	}
	return noErr;
}

static void
number(CFMutableDictionaryRef to, CFStringRef key, int32_t value)
{
	CFNumberRef n = CFNumberCreate(NULL, kCFNumberSInt32Type, &value);

	CFDictionarySetValue(to, key, n);
	CFRelease(n);
}

/* The hardware shown the stream's beginning: what it says of it goes to *H */
static OSStatus
header(struct decoder *d, const uint8_t *data, size_t length, struct hakios_mfc_header *h)
{
	*h = (struct hakios_mfc_header){
		.data = (uintptr_t)data, .length = (uint32_t)length,
		.codec = d->codec == 'vp09' ? HAKIOS_MFC_VP9 : d->hevc ? HAKIOS_MFC_HEVC : HAKIOS_MFC_H264,
	};
	if (d->device > 0) {
		close(d->device);
		let_go(d, ~0u);
		bzero(d->surface, sizeof(d->surface));
		d->used = 0;
	}
	d->ready = false;
	if ((d->device = open("/dev/hakios-mfc", O_RDWR | O_CLOEXEC)) < 0) {
		os_log(log_to, "no decoder: errno %d", errno);
		return NOT_NOW;
	}
	if (ioctl(d->device, HAKIOS_MFC_HEADER, h) != 0) {
		os_log(log_to, "the stream's header is refused: errno %d, error %#x", errno, h->error);
		return UNSUPPORTED;
	}
	/* (a picture that does not begin at the first sample: left to the software) */
	return h->crop_left != 0 || h->crop_top != 0 || h->crop_right >= h->coded_width || h->crop_bottom >= h->coded_height ?
	    UNSUPPORTED : noErr;
}

/* The session's pictures: WIDTH x HEIGHT shown, and room for LUMA and CHROMA bytes at the coded width's stride */
static OSStatus
pictures(struct decoder *d, uint32_t width, uint32_t height, uint32_t coded_width, uint32_t coded_height, uint32_t depth,
    bool full_range, uint32_t luma, uint32_t chroma)
{
	const uint32_t stride = (coded_width * (depth > 8 ? 2 : 1) + 63) & ~63u, rows = (coded_height + 15) & ~15u;
	CFMutableDictionaryRef attributes = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFDictionaryRef empty = CFDictionaryCreate(NULL, NULL, NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	uint32_t lines;
	OSStatus error;

	luma = stride * rows + 256 > luma ? stride * rows + 256 : luma;
	chroma = stride * rows / 2 + 256 > chroma ? stride * rows / 2 + 256 : chroma;
	lines = (luma + stride - 1) / stride;
	if (lines < 2 * ((chroma + stride - 1) / stride)) {
		lines = 2 * ((chroma + stride - 1) / stride);
	}
	lines = (lines + 1) & ~1u;
	number(attributes, kCVPixelBufferPixelFormatTypeKey, depth > 8 ?
	    (full_range ? kCVPixelFormatType_420YpCbCr10BiPlanarFullRange : kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange) :
	    (full_range ? kCVPixelFormatType_420YpCbCr8BiPlanarFullRange : kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange));
	number(attributes, kCVPixelBufferWidthKey, (int32_t)width);
	number(attributes, kCVPixelBufferHeightKey, (int32_t)height);
	number(attributes, kCVPixelBufferBytesPerRowAlignmentKey, 64);
	if (coded_width != width) {
		number(attributes, kCVPixelBufferExtendedPixelsRightKey, (int32_t)(coded_width - width));
	}
	number(attributes, kCVPixelBufferExtendedPixelsBottomKey, (int32_t)(lines - height));
	CFDictionarySetValue(attributes, kCVPixelBufferIOSurfacePropertiesKey, empty);
	error = VTDecoderSessionSetPixelBufferAttributes(d->session, attributes);
	CFRelease(attributes);
	CFRelease(empty);
	return error;
}

/* The hardware told how the pictures the pool really makes are laid out */
static OSStatus
buffers(struct decoder *d, const struct hakios_mfc_header *h)
{
	struct hakios_mfc_buffers b = { 0 };
	CVPixelBufferRef probe = NULL;
	OSStatus error = CVPixelBufferPoolCreatePixelBuffer(NULL, VTDecoderSessionGetPixelBufferPool(d->session), &probe);

	if (error != noErr) {
		os_log(log_to, "no picture buffer: %d", (int)error);
		return error;
	}
	b.luma_stride = (uint32_t)CVPixelBufferGetBytesPerRowOfPlane(probe, 0);
	b.chroma_stride = (uint32_t)CVPixelBufferGetBytesPerRowOfPlane(probe, 1);
	CVPixelBufferRelease(probe);
	d->slots = b.slots = h->pictures + 3 < HAKIOS_MFC_SLOTS ? h->pictures + 3 : HAKIOS_MFC_SLOTS;
	if (ioctl(d->device, HAKIOS_MFC_BUFFERS, &b) != 0) {
		os_log(log_to, "strides %u %u: buffers refused: errno %d, error %#x", b.luma_stride, b.chroma_stride, errno, b.error);
		return UNSUPPORTED;
	}
	d->ready = true;
	d->hurt = false;
	os_log(log_to, "codec %#x %ux%u %u bit, %u slots, strides %u %u", d->codec, h->coded_width, h->coded_height, h->depth, d->slots,
	    b.luma_stride, b.chroma_stride);
	return noErr;
}

/* VP9 says nothing before its first picture: size from the description, depth and range from its vpcC box */
static OSStatus
start_vp9(struct decoder *d, CMVideoFormatDescriptionRef format)
{
	const CMVideoDimensions size = CMVideoFormatDescriptionGetDimensions(format);
	CFDictionaryRef atoms = CMFormatDescriptionGetExtension(format, kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms);
	CFTypeRef box = atoms != NULL && CFGetTypeID(atoms) == CFDictionaryGetTypeID() ? CFDictionaryGetValue(atoms, CFSTR("vpcC")) : NULL;
	uint32_t depth = 8;
	bool full = false;

	if (box != NULL && CFGetTypeID(box) == CFArrayGetTypeID() && CFArrayGetCount(box) > 0) {
		box = CFArrayGetValueAtIndex(box, 0);
	}
	if (box != NULL && CFGetTypeID(box) == CFDataGetTypeID() && CFDataGetLength(box) >= 7) {
		const uint8_t *b = CFDataGetBytePtr(box);       /* version and flags, profile, level, depth:4 chroma:3 full range:1 */

		depth = b[6] >> 4;
		full = b[6] & 1;
		if ((b[6] >> 1 & 7) > 1) {
			return UNSUPPORTED;                     /* 4:2:0 alone */
		}
	}
	if (size.width < 16 || size.height < 16 || (depth != 8 && depth != 10)) {
		return UNSUPPORTED;
	}
	return pictures(d, (uint32_t)size.width, (uint32_t)size.height, ((uint32_t)size.width + 7) & ~7u,
	    (((uint32_t)size.height + 63) & ~63u) + 16, depth, full, 0, 0);
}

static OSStatus
start(Decoder self, Session session, CMVideoFormatDescriptionRef format)
{
	struct decoder *d = of(self);
	struct hakios_mfc_header h;
	OSStatus error;

	d->session = session;
	if (d->format != NULL) {
		CFRelease(d->format);
	}
	d->format = (CMVideoFormatDescriptionRef)CFRetain(format);
	d->codec = CMFormatDescriptionGetMediaSubType(format);
	d->hevc = d->codec == 'hvc1' || d->codec == 'hev1';
	d->first = true;
	d->ready = false;
	if (d->codec == 'vp09') {
		return start_vp9(d, format);
	}
	if ((error = sets_read(d, format)) != noErr || (error = header(d, d->sets, d->sets_length, &h)) != noErr ||
	    (error = pictures(d, h.coded_width - h.crop_right, h.coded_height - h.crop_bottom, h.coded_width, h.coded_height, h.depth,
	    CMFormatDescriptionGetExtension(format, kCMFormatDescriptionExtension_FullRangeVideo) == kCFBooleanTrue, h.luma_size,
	    h.chroma_size)) != noErr) {
		return error;
	}
	return buffers(d, &h);
}

static bool
room(struct decoder *d, size_t size)
{
	if (d->stream_size < size) {
		uint8_t *more = realloc(d->stream, size + size / 2);

		if (more == NULL) {
			return false;
		}
		d->stream = more;
		d->stream_size = size + size / 2;
	}
	return true;
}

/* a VP9 sample as it is */
static size_t
plain(struct decoder *d, CMSampleBufferRef sample)
{
	CMBlockBufferRef block = CMSampleBufferGetDataBuffer(sample);
	const size_t length = block != NULL ? CMBlockBufferGetDataLength(block) : 0;

	return length != 0 && room(d, length) && CMBlockBufferCopyDataBytes(block, 0, length, d->stream) == noErr ? length : 0;
}

/* the sample with a start code before each unit where its length was; its size, 0 when it is broken */
static size_t
annex_b(struct decoder *d, CMSampleBufferRef sample)
{
	CMBlockBufferRef block = CMSampleBufferGetDataBuffer(sample);
	const size_t length = block != NULL ? CMBlockBufferGetDataLength(block) : 0, before = d->first ? d->sets_length : 0;
	size_t from, to = before;
	uint8_t *raw;

	/* (lengths of 1 to 3 bytes grow to 4: no more than four times the sample; the sample itself is read into the end) */
	const size_t most = before + (d->length_bytes == 4 ? length : 4 * length);

	if (length == 0 || !room(d, most + length + 16)) {
		return 0;
	}
	memcpy(d->stream, d->sets, before);
	raw = d->length_bytes == 4 ? d->stream + before : d->stream + most;
	if (CMBlockBufferCopyDataBytes(block, 0, length, raw) != noErr) {
		return 0;
	}
	for (from = 0; from + (size_t)d->length_bytes <= length;) {
		size_t unit = 0;

		for (int i = 0; i < d->length_bytes; i++) {
			unit = unit << 8 | raw[from + (size_t)i];
		}
		from += (size_t)d->length_bytes;
		if (unit > length - from) {
			return 0;
		}
		memcpy(d->stream + to, "\0\0\0\1", 4);
		memmove(d->stream + to + 4, raw + from, unit);
		to += 4 + unit;
		from += unit;
	}
	return to > before ? to : 0;
}

/* A free slot for the buffer, the one that had its surface before if there is one; -1 none */
static int
slot_for(const struct decoder *d, uint32_t surface)
{
	int any = -1;

	for (uint32_t i = 0; i < d->slots; i++) {
		if (!((d->used | d->given) & (1u << i))) {
			if (d->surface[i] == surface) {
				return (int)i;
			}
			if (any < 0 || (d->surface[any] != 0 && d->surface[i] == 0)) {
				any = (int)i;
			}
		}
	}
	return any;
}

/* can decoding begin at this sample? */
static bool
begins(const struct decoder *d, CMSampleBufferRef sample)
{
	CFArrayRef all;

	if (d->codec == 'vp09') {
		return (d->stream[0] & 0xcc) == 0x80;   /* the frame marker, not a repeat, a key frame */
	}
	all = CMSampleBufferGetSampleAttachmentsArray(sample, false);
	return all == NULL || CFArrayGetCount(all) == 0 ||
	    CFDictionaryGetValue(CFArrayGetValueAtIndex(all, 0), kCMSampleAttachmentKey_NotSync) != kCFBooleanTrue;
}

static OSStatus
decode(Decoder self, Frame frame, CMSampleBufferRef sample, uint32_t flags, uint32_t *info)
{
	struct decoder *d = of(self);
	CVPixelBufferRef shown = NULL;
	OSStatus error = noErr;
	size_t length = d->codec == 'vp09' ? plain(d, sample) : annex_b(d, sample), at = 0;

	(void)flags;
	if (length == 0) {
		error = BAD_DATA;
	} else if (!d->ready || (d->hurt && d->codec == 'vp09' && begins(d, sample))) {
		const bool vp9 = d->codec == 'vp09';
		struct hakios_mfc_header h;

		if (!begins(d, sample)) {
			error = BAD_DATA;
		} else if ((error = header(d, vp9 ? d->stream : d->sets, vp9 ? length : d->sets_length, &h)) == noErr) {
			error = buffers(d, &h);
		}
	}
	d->given = 0;
	for (int turn = 0; error == noErr && turn < 4 && length - at > 4; turn++) {
		struct hakios_mfc_decode c = { .data = (uintptr_t)(d->stream + at), .length = (uint32_t)(length - at), .tag = d->count++ };
		CVPixelBufferRef buffer = NULL;
		int slot;

		if ((error = CVPixelBufferPoolCreatePixelBuffer(NULL, VTDecoderSessionGetPixelBufferPool(d->session), &buffer)) != noErr) {
			break;
		}
		c.surface = IOSurfaceGetID(CVPixelBufferGetIOSurface(buffer));
		if ((slot = slot_for(d, c.surface)) < 0) {
			CVPixelBufferRelease(buffer);
			error = MALFUNCTION;
			break;
		}
		c.slot = (uint32_t)slot;
		let_go(d, 1u << slot);
		d->held[slot] = buffer;
		d->surface[slot] = c.surface;
		d->given |= 1u << slot;
		if (ioctl(d->device, HAKIOS_MFC_DECODE, &c) != 0) {
			os_log(log_to, "picture %u: errno %d", c.tag, errno);
			error = MALFUNCTION;
			d->ready = false;               /* begun again at the next key frame */
			break;
		}
		d->first = false;
		d->used = c.used;
		if ((c.status & 0xff) == HAKIOS_MFC_REFUSED) {
			os_log(log_to, "picture %u refused: error %#x", c.tag, c.error);
			error = BAD_DATA;
			d->hurt = true;
			break;
		}
		if (c.shown_slot < d->slots && d->held[c.shown_slot] != NULL) {
			shown = CVPixelBufferRetain(d->held[c.shown_slot]);
		}
		if (shown != NULL || (c.error & 0xffff) != 0 || c.consumed == 0 || c.consumed >= length - at) {
			break;
		}
		at += c.consumed;               /* the other field, or a picture that is not shown before one that is */
	}
	d->given = 0;
	let_go(d, ~d->used);
	if (shown != NULL) {
		CVBufferSetAttachment(shown, kCVImageBufferChromaSubsamplingKey, kCVImageBufferChromaSubsampling_420, kCVAttachmentMode_ShouldPropagate);
	}
	VTDecoderSessionEmitDecodedFrame(d->session, frame, error, (info != NULL ? *info : 0) | (error == noErr && shown == NULL ? DROPPED : 0), shown);
	CVPixelBufferRelease(shown);
	return error;
}

static Boolean
can_accept(Decoder self, CMFormatDescriptionRef format)
{
	const struct decoder *d = of(self);

	return d->format != NULL && CFEqual(d->format, format);
}

static const CMBaseClass base_class = {
	.version = 1, .derivedStorageSize = sizeof(struct decoder), .finalize = finalize,
	.copyDebugDescription = describe,
};
static const struct decoder_class functions = { .version = 2, .start = start, .decode = decode, .can_accept = can_accept };
static const struct { CMBaseVTable base; const struct decoder_class *functions; } table = { { NULL, &base_class }, &functions };

/*
 * Apple's decoder registers itself where the kernel says there is an AppleAVD (MiniAppleAVD.cpp says so, for the other
 * processes to know of hardware decoding); there is no such device to open, so not in this process.
 */
static OSStatus
register_but_avd(FourCharCode codec, CFDictionaryRef info, Create maker)
{
	Dl_info from;

	if (strcmp(getprogname(), "videocodecd") == 0 && dladdr((const void *)maker, &from) != 0 && from.dli_fname != NULL &&
	    strstr(from.dli_fname, "AVD.videodecoder") != NULL) {
		return noErr;
	}
	return VTRegisterVideoDecoderWithInfo(codec, info, maker);
}
/* the same for Apple's encoder (H9.videoencoder, the kernel's AppleAVE2Driver): there is no device to open */
extern OSStatus VTRegisterVideoEncoderWithInfo(FourCharCode codec, CFDictionaryRef info, Create create);
static OSStatus
register_but_ave(FourCharCode codec, CFDictionaryRef info, Create maker)
{
	Dl_info from;

	if (dladdr((const void *)maker, &from) != 0 && from.dli_fname != NULL && strstr(from.dli_fname, "H9.videoencoder") != NULL) {
		return noErr;
	}
	return VTRegisterVideoEncoderWithInfo(codec, info, maker);
}
__attribute__((used, section("__DATA,__interpose"))) static const struct { const void *to, *from; } replaced[] = {
	{ (const void *)register_but_ave, (const void *)VTRegisterVideoEncoderWithInfo },
	{ (const void *)register_but_avd, (const void *)VTRegisterVideoDecoderWithInfo },
};

static OSStatus
create(FourCharCode codec, CFAllocatorRef allocator, Decoder *out)
{
	CMBaseObjectRef object = NULL;
	OSStatus error = CMDerivedObjectCreate(allocator, &table.base, VTVideoDecoderGetClassID(), &object);

	(void)codec;
	*out = error == noErr ? (Decoder)object : NULL;
	return error;
}

/*
 * AV1: Apple's own software decoder (dav1d) is in the system, registered for Apple's programs alone (VideoToolbox passes it over
 * unless the caller's specification has EnableAppleOnlySWAV1: vtFilterRegistryItemByCodecTypeAndVideoDecoderSpecification drops every
 * av01 decoder that is not marked as hardware). Offered here to all, so with that mark; the other processes have it from the kernel
 * (MiniAppleAVD.cpp). Streaming sites are not promised AV1 (inject_webkit_av1.m). Loaded with the first stream.
 */
static OSStatus
create_av1(FourCharCode codec, CFAllocatorRef allocator, Decoder *out)
{
	static Create apples;
	static dispatch_once_t once;

	dispatch_once(&once, ^{
		void *module = dlopen("/System/Library/VideoDecoders/AV1SW.videodecoder", RTLD_LAZY | RTLD_LOCAL);

		apples = module != NULL ? (Create)dlsym(module, "AV1Decoder_CreateInstance") : NULL;
		if (apples == NULL) {
			os_log(log_to, "AV1: %{public}s", dlerror());
		}
	});
	return apples != NULL ? apples(codec, allocator, out) : -12906 /* kVTCouldNotFindVideoDecoderErr */;
}

__attribute__((constructor)) static void
registered(void)
{
	const int32_t best = 1000;
	int there = open("/dev/hakios-mfc", O_RDWR | O_CLOEXEC);
	CFNumberRef rating;

	log_to = os_log_create("com.hakios.video", "mfc");
	if (there < 0) {
		os_log(log_to, "no /dev/hakios-mfc: errno %d", errno);
		return;
	}
	close(there);
	/*
	 * mediaplaybackd writes the films (AVAssetWriter, exports) and encodes in its own process; it leaves the decoding to
	 * videocodecd, and needs its list of decoders as it is. cameracaptured decodes in its own process too, and only the frames
	 * a Live Photo kept (components/camera/src/live_frames.c, HEVC): in Apple's software they took 60 ms each on one thread,
	 * and a change of camera after a Live Photo waited up to 3 s for its film (23.12).
	 */
	const bool camera = strcmp(getprogname(), "cameracaptured") == 0;

	if (!camera && strcmp(getprogname(), "videocodecd") != 0) {
		hakios_encoders_register(log_to);
		return;
	}
	rating = CFNumberCreate(NULL, kCFNumberSInt32Type, &best);
	const void *keys[] = { kVTVideoDecoder_IsHardwareAccelerated, kVTVideoDecoderInfo_Rating };
	const void *values[] = { kCFBooleanTrue, rating };
	CFDictionaryRef about = CFDictionaryCreate(NULL, keys, values, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const FourCharCode codecs[] = { 'avc1', 'avc3', 'hvc1', 'hev1', 'vp09' };

	for (size_t i = 0; i < sizeof(codecs) / sizeof(codecs[0]); i++) {
		if (camera && codecs[i] != 'hvc1' && codecs[i] != 'hev1') {
			continue;
		}
		OSStatus error = VTRegisterVideoDecoderWithInfo(codecs[i], about, create);

		if (error != noErr) {
			os_log(log_to, "codec %#x is not registered: %d", codecs[i], (int)error);
		}
	}
	OSStatus av1 = camera ? noErr : VTRegisterVideoDecoderWithInfo('av01', about, create_av1);

	if (av1 != noErr) {
		os_log(log_to, "AV1 is not registered: %d", (int)av1);
	}
	CFRelease(about);
	CFRelease(rating);
	hakios_encoders_register(log_to);
}

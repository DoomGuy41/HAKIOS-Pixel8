/*
 * libhakios-heic.dylib: HEIC pictures written as PNG, by the photo library's processes as JPEG.
 *
 * ImageIO makes a HEIC through CMPhoto and an HEVC encoder that cuts tiles and codes an alpha plane, the iPhone's hardware;
 * there is none here and the system's software HEVC encoder does neither (kVTCouldNotFindVideoEncoderErr, then
 * kCMBaseObjectError_UnsupportedOperation from CMPhotoCompressionSessionAddImage). CGImageDestinationFinalize said false
 * and left nothing: chronod's widget icons were 75 empty files, drawn again at every boot, and any application saving a
 * HEIC lost it. Every reader looks at the bytes, not at the name, so a PNG is written: lossless, with alpha, in 2 ms for an
 * icon. Sequences (public.heics, animated stickers) still fail as they did: IIOImageDestination sends that type down a path
 * of its own (handlePerFrameHEICSSaving), which crashes on another writer. public.avif works: its encoder is software.
 *
 * One reader does look: the photo library takes an edited picture only if it is JPEG, HEIC or HEIF (PHAssetChangeRequest
 * _validateImageURLForAssetMutation:), and refused every film saved with a filter for its PNG poster (PHPhotosErrorDomain 3303,
 * "an error occurred while saving this video", 2026-12-23). So Photos and the library's daemons write JPEG: photographs, no alpha.
 *
 * Interposing CGImageDestinationCreateWith* does not do it: the shared cache's libraries call each other directly. ImageIO
 * keeps one object per writer in a list (IIO_WriterHandler: a std::vector at 8), found by its first type:
 *   IIO_Writer: 0 vtable (signed), 8 the type (CFStringRef const *), 0x10 the type instead of 8's (HEICS and AVIF, which
 *   say HEIC at 8), 0x18 the OSType, 0x20 the most
 *   images, 0x28 flags, 0x2c listed; IIOGeneric_Writer (PNG's) adds 0x30, its plug-in
 * A HEIC writer has no 0x30, so it cannot be given PNG's class where it lies: ImageIO is asked for more PNG writers
 * (CreateWriter_PNG), which take the HEIC ones' type and places in the list.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <ImageIO/ImageIO.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

struct writer {
	uint64_t vtable;
	const CFStringRef *type;
	CFStringRef copied;
	uint32_t os_type;
	uint64_t capacity;
	uint32_t flags;
	uint8_t listed;
};

struct handler {
	uint64_t vtable;
	struct writer **begin, **end;
};

/* two private functions of 23G90's ImageIO, by their distance from an exported one, and only if their code is the one read */
#define CREATE_WITH_URL 0x1865bab1cULL
#define GET_HANDLER     0x1863de620ULL  /* IIO_WriterHandler::GetWriterHandler() */
#define CREATE_PNG      0x1863df2e0ULL  /* CreateWriter_PNG() */
#define CREATE_JPEG     0x1863df20cULL  /* CreateWriter_AppleJPEG() */
static const uint32_t get_handler_code[] = {
	0xf03351e8, 0xf9412508, 0xb100051f, 0x54000081, 0xf03351e8, 0xf9411100, 0xd65f03c0,
};
static const uint32_t create_png_code[] = {
	0xd503237f, 0xa9bd57f6, 0xa9014ff4, 0xa9027bfd, 0x910083fd,
	0xd2912fb3, 0xf2a43753, 0xf2c38813, 0xf2e021d3, 0x52800700,
};
static const uint32_t create_jpeg_code[] = {
	0xd503237f, 0xa9bd57f6, 0xa9014ff4, 0xa9027bfd, 0x910083fd,
	0xd28091b3, 0xf2b3da53, 0xf2c38813, 0xf2e021d3, 0x52800600,
};

static bool
photo_library(void)
{
	static const char *const names[] = { "Photos", "assetsd", "photolibraryd", "photoanalysisd" };

	for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		if (strcmp(getprogname(), names[i]) == 0) {
			return true;
		}
	}
	return false;
}

static void *
call(uint64_t at)
{
	void *result;

	/* (unsigned: an address that was worked out, not a function pointer) */
	__asm__ volatile("mov x8, %1\n\tblr x8\n\tmov %0, x0" : "=r"(result) : "r"(at) :
	    "x0", "x1", "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17",
	    "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7", "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23", "v24", "v25",
	    "v26", "v27", "v28", "v29", "v30", "v31", "lr", "memory", "cc");
	return result;
}

__attribute__((constructor)) static void
heic_as_png(void)
{
	uint64_t from = (uint64_t)(uintptr_t)CGImageDestinationCreateWithURL & 0x0000ffffffffffffULL;
	uint64_t get_handler = from - (CREATE_WITH_URL - GET_HANDLER), create_png = from - (CREATE_WITH_URL - CREATE_PNG);
	const uint64_t create_jpeg = from - (CREATE_WITH_URL - CREATE_JPEG);
	struct handler *h;
	uint64_t create = create_png;

	if (memcmp((const void *)(uintptr_t)get_handler, get_handler_code, sizeof(get_handler_code)) != 0 ||
	    memcmp((const void *)(uintptr_t)create_png, create_png_code, sizeof(create_png_code)) != 0) {
		return;
	}
	if (photo_library() && memcmp((const void *)(uintptr_t)create_jpeg, create_jpeg_code, sizeof(create_jpeg_code)) == 0) {
		create = create_jpeg;
	}
	h = call(get_handler);
	if (h == NULL || h->begin == NULL || h->end < h->begin || h->end - h->begin > 200) {
		return;
	}
	for (struct writer **w = h->begin; w < h->end; w++) {
		struct writer *heic = *w, *other;
		CFStringRef type = heic == NULL ? NULL : heic->copied != NULL ? heic->copied : heic->type != NULL ? *heic->type : NULL;

		if (type == NULL || !CFEqual(type, CFSTR("public.heic"))) {
			continue;
		}
		if ((other = call(create)) != NULL) {
			other->type = heic->type;
			other->copied = heic->copied;
			other->listed = heic->listed;
			*w = other;
		}
	}
}

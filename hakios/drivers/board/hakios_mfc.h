/*
 * /dev/hakios-mfc (zuma_mfc.c): the Pixel 8's video decoder and encoder for one stream per open of the device. In this order:
 * HEADER with the stream's parameter sets (or its first picture), BUFFERS, then DECODE per access unit; or ENCODER, then ENCODE
 * per picture. Shared with the plug-ins in darwin/userland (components/video).
 */
#ifndef HAKIOS_MFC_H
#define HAKIOS_MFC_H

#include <stdint.h>
#include <sys/ioccom.h>

#define HAKIOS_MFC_SLOTS        32

/* the hardware's numbers (mfc_regs.h, MFC_REG_CODEC_*) */
#define HAKIOS_MFC_H264         0
#define HAKIOS_MFC_MPEG4        3
#define HAKIOS_MFC_MPEG2        5
#define HAKIOS_MFC_HEVC         17
#define HAKIOS_MFC_VP9          18
#define HAKIOS_MFC_VP8          7
#define HAKIOS_MFC_H264_ENC     20
#define HAKIOS_MFC_HEVC_ENC     26

struct hakios_mfc_header {
	uint64_t data;                  /* Annex B for H.264 and HEVC */
	uint32_t length;
	uint32_t codec;
	/* back: */
	uint32_t coded_width, coded_height;
	uint32_t crop_left, crop_right, crop_top, crop_bottom;
	uint32_t depth;                 /* bits per sample: 8 or 10 (written as P010) */
	uint32_t pictures;              /* the least number of picture buffers the stream needs */
	uint32_t luma_size, chroma_size; /* bytes the hardware may write per plane, at the least stride */
	uint32_t error;                 /* the firmware's, when the call fails with EIO */
	uint32_t reserved;
};

struct hakios_mfc_buffers {
	uint32_t luma_stride, chroma_stride;    /* multiples of 64 */
	uint32_t slots;
	uint32_t error;
};

struct hakios_mfc_decode {
	uint64_t data;
	uint32_t length;
	uint32_t surface;               /* IOSurface ID of the picture's buffer: two planes, wide enough for the strides */
	uint32_t slot;                  /* where it goes: one that `used` of the last call left clear */
	uint32_t tag;                   /* comes back with the picture */
	/* back: */
	uint32_t shown_slot;            /* the slot of the picture that is ready, ~0 none */
	uint32_t shown_tag;
	uint32_t used;                  /* the slots later pictures still refer to */
	uint32_t consumed;              /* bytes: fewer than given when there is another picture (a second field) in them */
	uint32_t type;                  /* 1 I, 2 P, 3 B, 0 not coded */
	uint32_t error;                 /* the firmware's: a picture with errors is shown all the same */
	uint32_t microseconds;
	uint32_t status;
};

/* pictures to encode: the hardware's numbers (MFC_REG_PIXEL_FORMAT) */
#define HAKIOS_MFC_NV12         0
#define HAKIOS_MFC_RGB_FIRST    8       /* 8 to 13: the 8 bit RGB formats */
#define HAKIOS_MFC_BGRA         13      /* bytes B G R A */

enum { HAKIOS_MFC_VBR, HAKIOS_MFC_CBR, HAKIOS_MFC_FIXED_QP };

struct hakios_mfc_encoder {
	uint32_t codec, width, height;
	uint32_t pixels;
	uint32_t full_range;
	uint32_t colour;                /* primaries << 16 | transfer << 8 | matrix, as in H.264's table E; 0 not said */
	uint32_t profile, level;        /* H.264: 0 Baseline 1 Main 2 High 3 Constrained Baseline 5 Constrained High; level_idc */
	uint32_t rate, bitrate;         /* HAKIOS_MFC_VBR...; bits per second */
	uint32_t frame_rate;            /* pictures per second, what the rate control begins with */
	uint32_t qp, qp_least, qp_most;
	uint32_t key_interval;          /* pictures; 0 only when asked for */
	uint32_t error;
	uint32_t conversion;            /* RGB to YUV: 0 BT.601, 1 BT.709, 3 by `colour` */
	uint32_t luma_stride, chroma_stride;    /* of every picture, in bytes, multiples of 16; RGB has the first alone */
	uint32_t reserved;
};

struct hakios_mfc_encode {
	uint64_t out;                   /* Annex B; a key frame has its parameter sets before it */
	uint32_t out_size;
	uint32_t surface;               /* IOSurface ID */
	uint32_t key;                   /* a key frame, please */
	uint32_t delta;                 /* since the picture before, in 1/10000 s */
	uint32_t bitrate;               /* 0: as before */
	uint32_t tag;
	/* back: */
	uint32_t length;                /* bytes written to `out` */
	uint32_t type;                  /* 1 I, 2 P, 3 B, 0 not coded, 4 skipped */
	uint32_t error;
	uint32_t microseconds;
	uint32_t status;                /* HAKIOS_MFC_REFUSED: no picture */
	uint32_t reserved;
};

#define HAKIOS_MFC_HEADER       _IOWR('M', 1, struct hakios_mfc_header)
#define HAKIOS_MFC_BUFFERS      _IOWR('M', 2, struct hakios_mfc_buffers)
/* the low byte of a decode's status when the firmware refused the picture: an answer, not an errno, for `used` to reach the caller */
#define HAKIOS_MFC_REFUSED 32
#define HAKIOS_MFC_DECODE       _IOWR('M', 3, struct hakios_mfc_decode)
#define HAKIOS_MFC_ENCODER      _IOWR('M', 4, struct hakios_mfc_encoder)
#define HAKIOS_MFC_ENCODE       _IOWR('M', 5, struct hakios_mfc_encode)

#endif /* HAKIOS_MFC_H */

/*
 * zuma_audio.c: the Pixel 8's speaker, as the sink of /dev/hakios-audio (board/audio.c; sys/board/audio.h), and its
 * microphone, /dev/hakios-mic, over XNU's AoC driver (zuma_aoc.c; until 2026-12-18 over the EL2 monitor, whose
 * description follows).
 *
 * The phone's sound goes through Google's audio DSP, the AoC, and two cs35l41 amplifiers. The monitor (WinOnP8
 * win/monitor/audio.c, built with MON_AUDIO=1) brings them up at boot as it did for Windows: the AoC's firmware loaded
 * through the GSA and started by Trusty, the amplifiers set up with Linux's register sequence, then playback to
 * audio_playback1 (the speaker) with a capture running (the AoC plays only while one does). Here: what Darwin plays
 * (48 kHz, 16-bit stereo, as the AoC takes it) is given to the monitor's playback FIFO with HVC 0xC6000021 (a buffer's
 * physical address and length), 0xC6000020 says the state and how much is queued. The first write starts the streams;
 * the monitor feeds silence when nothing comes.
 *
 * The volume Darwin sets (hakios_audio_volume: decibels under the loudest, in eighths, or muted) is applied here, to
 * the samples, with a headroom on top (boot-arg zaudio_headroom=DB, default 6): the amplifiers run at the gain Linux
 * set (0 dB) and their speaker protection is not calibrated, so full scale is kept away from them.
 *
 * Boot-arg zaudio=0: no sink (default 1; nothing happens anyway where the monitor has no audio).
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/vm_param.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/board/audio.h>
#include <sys/conf.h>
#include <sys/kauth.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

extern void IOSleep(unsigned int milliseconds);
extern uint64_t kvtophys(vm_offset_t va);
extern bool hakios_audio_volume_in_sink(uint32_t *below, bool *muted, uint32_t *generation);   /* board/audio.c: the
                                                 * sink runs with the device's lock held: not hakios_audio_volume() */
void hakios_zuma_audio_init(void);

extern int zaoc_state(void);                     /* zuma_aoc.c */
extern uint32_t zaoc_write(const void *data, uint32_t bytes);
extern uint32_t zaoc_read(void *data, uint32_t bytes);
extern void zaoc_info(uint64_t r[8]);

#define HVC_AUDIO_INFO          0xC6000020ull
#define HVC_AUDIO_WRITE         0xC6000021ull
#define HVC_AUDIO_READ          0xC6000022ull
#define BUF_BYTES               16384u          /* one write's most: 4096 frames, 85 ms */
#define MIC_BUF_BYTES           19200u          /* 100 ms of stereo capture, kept as 100 ms of mono */

static int16_t *zab;                            /* the buffer the monitor reads (physically contiguous) */
static uint64_t zab_pa;
static uint32_t za_gain_q15 = 32767, za_gen, za_headroom_8 = 6 * 8;
static uint64_t za_frames, za_dropped, za_waits;
static int16_t *zmb;
static uint64_t zmb_pa;
static uint32_t zm_have, zm_pos, zm_opens;
static uint64_t zm_frames, zm_dropped;

/*
 * The calls the monitor's HVCs 0xC6000020-22 were, now answered by XNU's own AoC driver (zuma_aoc.c): r[1] is a
 * kernel address here (it was a physical one).
 */
static void
za_hvc(uint64_t r[8])
{
	int st = zaoc_state();

	if (r[0] == HVC_AUDIO_INFO) {
		zaoc_info(r);
		return;
	}
	if (st < 2 || st >= 0xE0) {
		r[0] = ~0ull;
		r[1] = (uint64_t)st;
		return;
	}
	r[0] = r[0] == HVC_AUDIO_WRITE ? zaoc_write((const void *)r[1], (uint32_t)r[2]) : zaoc_read((void *)r[1], (uint32_t)r[2]);
	r[1] = (uint64_t)st;
}

/* eighths of a decibel under full scale as a gain in 32768ths */
static uint32_t
gain_of(uint32_t below_8)
{
	uint64_t g = 1ull << 30;                /* Q30 */

	for (uint32_t i = 0; i < below_8 / 8 && g != 0; i++) {
		g = g * 58409 >> 16;            /* 10^(-1/20) = 0.891251 */
	}
	for (uint32_t i = 0; i < below_8 % 8; i++) {
		g = g * 64600 >> 16;            /* 10^(-1/160) = 0.985711 */
	}
	return (uint32_t)(g >> 15);
}

static void
volume_follow(void)
{
	uint32_t below, gen;
	bool muted;

	if (!hakios_audio_volume_in_sink(&below, &muted, &gen) || gen == za_gen) {
		if (za_gen == 0 && gen == 0) {
			za_gen = ~0u;
			za_gain_q15 = gain_of(za_headroom_8 + 12 * 8);  /* (no volume told yet: quiet) */
		}
		return;
	}
	za_gen = gen;
	za_gain_q15 = muted ? 0 : gain_of(below + za_headroom_8);
}

/* the sink: frames to the monitor, waiting (at most 200 ms) while its FIFO is full; what is taken is said */
static uint32_t
za_sink(const int16_t *frames, uint32_t count)
{
	uint32_t done = 0;
	int waited = 0;

	volume_follow();
	while (done < count) {
		uint32_t n = MIN(count - done, BUF_BYTES / 4), taken;
		uint64_t r[8] = { HVC_AUDIO_WRITE, (uint64_t)zab, 0, 0, 0, 0, 0, 0 };

		for (uint32_t i = 0; i < 2 * n; i++) {
			zab[i] = (int16_t)(((int32_t)frames[2 * done + i] * (int32_t)za_gain_q15) >> 15);
		}
		r[2] = (uint64_t)n * 4;
		za_hvc(r);
		if (r[0] == ~0ull) {
			break;                          /* (the monitor has no audio, or it failed: state in r[1]) */
		}
		taken = (uint32_t)r[0] / 4;
		done += taken;
		if (taken < n) {
			if (waited >= 40) {
				break;
			}
			waited++;
			za_waits++;
			IOSleep(5);                     /* the AoC takes 960 bytes every 5 ms */
		}
	}
	za_frames += done;
	za_dropped += count - done;
	{
		static uint32_t told;
		static uint64_t next_at = 48000 * 10;

		if (told < 3 || za_frames >= next_at) {
			uint64_t i[8] = { HVC_AUDIO_INFO, 0, 0, 0, 0, 0, 0, 0 };

			za_hvc(i);
			printf("zaudio: %u frames offered, %u taken (%llu in all, %llu dropped, %llu waits), gain %u/32768; AoC: "
			    "state %llu, %llu queued, %llu played, %llu silence\n", count, done, za_frames, za_dropped, za_waits,
			    za_gain_q15, i[1], i[2], i[3], i[4]);
			told++;
			if (za_frames >= next_at) {
				next_at = za_frames + 48000 * 10;
			}
		}
	}
	return done;
}

static uint32_t
zm_fill(void)
{
	uint64_t r[8] = { HVC_AUDIO_READ, (uint64_t)zmb, MIC_BUF_BYTES, 0, 0, 0, 0, 0 };
	uint32_t frames;

	za_hvc(r);
	if (r[0] == ~0ull || r[0] == 0 || r[0] > MIC_BUF_BYTES || (r[0] & 3) != 0) {
		return 0;
	}
	frames = (uint32_t)r[0] / 4;
	for (uint32_t i = 0; i < frames; i++) {
		zmb[i] = zmb[2 * i];
	}
	zm_have = frames;
	zm_pos = 0;
	zm_frames += frames;
	zm_dropped = r[7];
	if (hakios_audio_recording_mic()) {
		hakios_audio_record_fed(zmb, frames);
	}
	if (zm_frames == frames || zm_frames % (48000 * 10) < frames) {
		printf("zaudio: mic: %llu frames, %llu dropped before the guest\n", zm_frames, zm_dropped);
	}
	return frames;
}

static int
zm_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int error = 0;

	while (uio_resid(uio) >= 2) {
		if (zm_have == 0 && zm_fill() == 0) {
			break;
		}
		uint32_t bytes = MIN((user_ssize_t)(zm_have * 2), uio_resid(uio)) & ~1u;

		if ((error = uiomove((caddr_t)(zmb + zm_pos), (int)bytes, uio)) != 0) {
			break;
		}
		zm_pos += bytes / 2;
		zm_have -= bytes / 2;
	}
	return error;
}

static int
zm_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	if (zm_opens++ == 0) {
		uint64_t r[8] = { HVC_AUDIO_READ, (uint64_t)zmb, 0, 0, 0, 0, 0, 0 };

		zm_have = zm_pos = 0;
		za_hvc(r);
		printf("zaudio: mic: listening\n");
	}
	return 0;
}

static int
zm_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	if (zm_opens != 0) {
		zm_opens--;
	}
	return 0;
}

static const struct cdevsw zm_cdevsw = {
	.d_open = zm_open, .d_close = zm_close, .d_read = zm_read, .d_write = eno_rdwrt,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static void
zuma_mic_init(void)
{
	uint32_t enabled = 1;
	vm_offset_t va = 0;
	int major;

	(void)PE_parse_boot_argn("aocrec", &enabled, sizeof(enabled));
	if (!enabled) {
		return;
	}
	if (kmem_alloc_contig(kernel_map, &va, round_page(MIC_BUF_BYTES), 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("zaudio: no microphone buffer\n");
		return;
	}
	zmb = (int16_t *)va;
	zmb_pa = kvtophys(va);
	major = cdevsw_add(-1, &zm_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-mic") == NULL) {
		printf("zaudio: /dev/hakios-mic cannot be made\n");
		zmb = NULL;
		zmb_pa = 0;
		return;
	}
	printf("zaudio: /dev/hakios-mic: the built-in microphone (48 kHz S16 mono)\n");
}

void
hakios_zuma_audio_init(void)
{
	uint32_t on = 1, headroom = 6;
	vm_offset_t va = 0;
	uint64_t r[8] = { HVC_AUDIO_INFO, 0, 0, 0, 0, 0, 0, 0 };

	(void)PE_parse_boot_argn("zaudio", &on, sizeof(on));
	if (!on) {
		return;
	}
	if (PE_parse_boot_argn("zaudio_headroom", &headroom, sizeof(headroom)) && headroom <= 60) {
		za_headroom_8 = headroom * 8;
	}
	if (zaoc_state() == 0) {
		printf("zaudio: no AoC driver (zuma_aoc.c, zaoc=0): no speaker\n");
		return;
	}
	za_hvc(r);
	if (kmem_alloc_contig(kernel_map, &va, round_page(BUF_BYTES), 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("zaudio: no buffer\n");
		return;
	}
	zab = (int16_t *)va;
	zab_pa = kvtophys(va);
	hakios_audio_set_sink("the speaker (AoC, zuma_aoc.c)", za_sink);
	printf("zaudio: speaker ready: AoC state %llu, %llu of %llu bytes queued, headroom %u dB\n", r[1], r[2], r[5],
	    za_headroom_8 / 8);
	zuma_mic_init();
}

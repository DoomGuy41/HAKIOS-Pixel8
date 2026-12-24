/*
 * Where the kernel's drivers are started: one list, in the order they start.
 *
 * bsd_init() calls hakios_drivers_init() once, when /dev is there. Every driver's start function is
 * called from here and from nowhere else, whatever the board: a driver decides for itself whether it
 * has anything to do -- its boot argument asks for it, the board lists its feature
 * (hakios_board_has()), the SoC file says where its blocks are -- and returns at once if not. So the
 * list has no conditions but one: which touch controller's driver feeds /dev/hakios-touch, since a
 * board has one.
 *
 * A new driver is one more line here, after what it needs: the board first, then the processor, then
 * what a person touches and sees, then what talks to the other processors -- and a symbol of its own in
 * drivers/board/Kconfig, which the kernel's configuration chooses (Documentation/kconfig.md): a driver
 * not chosen is compiled all the same, and never started.
 */
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/board/apfs_check.h>
#include <sys/board/audio.h>
#include <sys/board/input.h>
#include <sys/board/sparse.h>
#include <sys/board/virtio_blk.h>

#include "board.h"
#include "kconfig.h"                    /* (the configuration: CONFIG_NAME 1 or 0, tools/gen_headers.py) */
#include "log.h"

extern void hakios_bt_uart_init(void);
extern void hakios_bt_wcn6750_init(void);
extern void hakios_scmi_perf_init(void);
extern void hakios_prof_start(void);            /* osfmk/arm64/prof.c */
extern void hakios_backlight_init(void);        /* bsd/dev/board/backlight.c */
extern void hakios_thermal_init(void);          /* bsd/dev/board/thermal.c */
extern void hakios_imu_init(void);              /* bsd/dev/board/imu.c */
extern void hakios_rtc_init(void);              /* bsd/dev/board/rtc.c */
extern void hakios_zuma_touch_init(void);
extern void hakios_zuma_ufs_init(void);
extern void hakios_fbshot_init(void);           /* bsd/dev/board/fbshot.c: /dev/fbshot, the screen for a screenshot */
extern void hakios_reboot_init(void);          /* bsd/dev/board/zuma_reboot.c: /dev/hakios-reboot (normal / fastboot) */
extern void hakios_zuma_display_init(void);  /* bsd/dev/board/zuma_display.c: the panel's refresh rate (boot-arg panel_hz=120) */
extern void hakios_zuma_buttons_init(void);  /* bsd/dev/board/zuma_buttons.c: power, volume up, volume down (boot-arg zbuttons=0: not) */
extern void hakios_zuma_aoc_init(void);      /* bsd/dev/board/zuma_aoc.c: the AoC, amplifiers and audio streams (boot-arg zaoc=0: not) */
extern void hakios_zuma_usf_init(void);      /* bsd/dev/board/zuma_usf.c: the AoC's sensor hub (boot-arg zusf=1) */
extern void hakios_zuma_audio_init(void);    /* bsd/dev/board/zuma_audio.c: the speaker and microphone devices over zuma_aoc.c (boot-arg zaudio=0: not) */
extern void hakios_zuma_usbdev_init(void);   /* bsd/dev/board/zuma_usbdev.c: the USB-C port in device mode (boot-arg zusb=1) */
extern void hakios_cputop_start(void);          /* bsd/dev/board/cputop.c */
extern void hakios_zuma_wdt_init(void);   /* bsd/dev/board/zuma_wdt.c */
extern void hakios_zuma_pd_init(void);    /* bsd/dev/board/zuma_pd.c */
extern void hakios_zuma_acpm_init(void);  /* bsd/dev/board/zuma_acpm.c: ACPM (clocks, temperatures), XNU's own since 2026-12-18 */
extern void hakios_zuma_battery_init(void);  /* bsd/dev/board/zuma_battery.c: the fuel gauge through the monitor (boot-arg zbattery=0: not) */
extern void hakios_zuma_gpu_init(void);        /* bsd/dev/board/zuma_gpu.c: the Pixel 8's Mali (boot-arg zgpu=1) */
extern void hakios_akita_wifi_early(void);     /* bsd/dev/board/zuma_wlan.c: the Pixel 8's BCM4398 driven by XNU (boot-arg wifi=8) */
extern void hakios_zuma_haptic_init(void);
extern void hakios_zuma_torch_init(void);
extern void hakios_zuma_mfc_init(void);      /* bsd/dev/board/zuma_mfc.c: the video decoder (boot-arg mfc=1) */
extern void zcam_fe_init(void);                /* bsd/dev/board/zuma_camera_fe.c: /dev/hakios-camera (boot-arg zcam=1) */
extern void hakios_zuma_nfc_init(void);      /* bsd/dev/board/zuma_nfc.c: the NFC controller (boot-arg nfc=1) */
extern void hakios_zuma_gnss_init(void);     /* bsd/dev/board/zuma_gnss.c: the satellite receiver (boot-arg gnss=1) */
extern void hakios_zuma_bt_init(void);

/* The touch screen: the driver of the controller this board has, if it lists one. */
static void
touch_controller_init(void)
{
	int32_t asked = 0;

	if (hakios_board_has(HAKIOS_HAS_TOUCH_FT3658U)) {
		if (CONFIG_TOUCH_FTS) {
			hakios_fts_init();
		} else {
			hakios_say("touch: this board's FocalTech FT3658U has no driver in this kernel (CONFIG_TOUCH_FTS)\n");
		}
	} else if (hakios_board_has(HAKIOS_HAS_TOUCH_FT5X06)) {
		if (CONFIG_TOUCH_FT5X06) {
			hakios_ft5x06_init();
		} else {
			hakios_say("touch: this board's FocalTech FT5x06-family touch screen has no driver in this kernel (CONFIG_TOUCH_FT5X06)\n");
		}
	} else if (hakios_board_has(HAKIOS_HAS_TOUCH_GOODIX)) {
		if (CONFIG_TOUCH_GOODIX) {
			hakios_goodix_init();
		} else {
			hakios_say("touch: this board's Goodix touch screen has no driver in this kernel (CONFIG_TOUCH_GOODIX)\n");
		}
	} else if (hakios_board()->name != NULL && strcmp(hakios_board()->name, "shiba") == 0) {
		hakios_zuma_touch_init();  /* the Pixel 8's GT9916 on Tensor G3's SPI (board/zuma_touch.c) */
	} else if (PE_parse_boot_argn("touchscreen", &asked, sizeof(asked)) && asked != 0) {
		/* boot-arg touchscreen=1 asks for the touch screen; read here only to say that this board has none */
		hakios_say("touch: touchscreen=%d, but this board's board.dts lists no touch controller (\"touch-...\")\n", asked);
	}
}

void
hakios_drivers_init(void)
{
	/* (a kernel made without some drivers says so first: a part that does nothing for that is not a fault) */
	if (KCONFIG_OFF[0] != 0) {
		hakios_say("kconfig: made of %s, without %s\n", KCONFIG_MADE_OF, KCONFIG_OFF);
	}
	/* what everything else reads */
	hakios_input_init();           /* /dev/hakios-touch: the queue every source of touches and keys feeds */
	if (CONFIG_IOKIT_HID_RESOURCE) {
		hakios_hid_init();     /* /dev/hakios-hid: the HID devices programs make (board/hid.c, MiniIOHIDResource.cpp) */
	}
	hakios_board_init();            /* which board this is and what it has, in the log (board/board.c) */

	/* the processor */
	hakios_zuma_acpm_init();  /* Pixel 8: the power manager's IPC (clocks, temperatures), used on first call */
	if (hakios_board()->name != NULL && strcmp(hakios_board()->name, "shiba") == 0) {
		hakios_zuma_pd_init();  /* bsd/dev/board/zuma_pd.c: the power domains nothing uses, off (camera, codecs, TPU) */
		hakios_zuma_wdt_init(); /* bsd/dev/board/zuma_wdt.c: the watchdogs, fed every 10 s (was the monitor's) */
	}
	if (CONFIG_QCOM_SCMI_PERF) {
		hakios_scmi_perf_init();  /* firmware performance levels and limits */
	}
	if (CONFIG_QCOM_CPUFREQ) {
		hakios_cpufreq_init();  /* boot-arg cpufreq=1: full speed; with it the memory's vote (ddr=) and cpuload=, membench= */
	}

	/* what a person touches and sees */
	if (CONFIG_VIRTIO_INPUT) {
		hakios_virtio_input_init();  /* boot-arg virtio_input=1: QEMU's pointer and keyboard */
	}
	if (hakios_board()->name != NULL && strcmp(hakios_board()->name, "shiba") == 0) {
		hakios_zuma_ufs_init();  /* the Pixel 8's UFS, read only, from the controller the UEFI left running (board/zuma_ufs.c) */
	}
	touch_controller_init();        /* boot-arg touchscreen=1: the touch screen, by the driver of the controller the board lists */
	if (CONFIG_PROFILER) {
		hakios_prof_start();  /* boot-arg hakios_prof=NAME: a sampling profiler */
	}
	if (CONFIG_QCOM_BUTTONS) {
		hakios_buttons_init();  /* boot-arg buttons=1: the power and volume keys */
	}
	if (CONFIG_QCOM_RTC) {
		hakios_rtc_init();  /* the PMIC's clock, read once for process 1: hw.rtc_seconds (rtc=0: not read) */
	}
	if (CONFIG_BATTERY_FROM_LOADER) {
		hakios_battery_init();  /* boot-arg battery=1: the charger's state, from the loader */
	}
	if (CONFIG_QCOM_UFS) {
		hakios_ufs_init();  /* the phone's storage, read only */
	}
	hakios_net_init();             /* en0, if something carries its frames */
	hakios_fbshot_init();          /* /dev/fbshot: what the panel shows */
	if (hakios_board()->name != NULL && strcmp(hakios_board()->name, "shiba") == 0) {
		{
			uint32_t wl = 0;

			if (PE_parse_boot_argn("wifi", &wl, sizeof(wl)) && wl != 0) {
				hakios_akita_wifi_early();  /* Pixel 8: XNU's own BCM4398 driver (pcie=5 wifi=8): en0 now, the radio later */
			}
		}
		hakios_zuma_gpu_init();   /* Pixel 8: the Mali GPU's bring-up (boot-arg zgpu=1) */
		hakios_reboot_init();     /* Pixel 8: a real restart, to boot_a or to fastboot */
		hakios_zuma_display_init(); /* Pixel 8: the panel at 120 Hz (boot-arg panel_hz) */
		hakios_zuma_buttons_init(); /* Pixel 8: the side and volume keys */
		hakios_zuma_aoc_init();     /* Pixel 8: the AoC and amplifiers, brought up in a thread (~3 s) */
		hakios_zuma_usf_init();
		hakios_zuma_gnss_init();
		hakios_zuma_nfc_init();
		zcam_fe_init();
		hakios_zuma_mfc_init();
		hakios_zuma_audio_init();   /* Pixel 8: /dev/hakios-audio's sink and /dev/hakios-mic, over zuma_aoc.c */
		hakios_zuma_battery_init(); /* Pixel 8: battery, charger and USB PD (MAX77759, XNU's own since 2026-12-17) */
		hakios_cputop_start();      /* boot-arg cputop=S: the processes that took the most CPU, every S seconds */
		hakios_zuma_usbdev_init();  /* Pixel 8: the USB-C port in device mode (boot-arg zusb=1) */
	}
	if (CONFIG_ADRENO_A6XX) {
		hakios_adreno_init();  /* boot-arg adreno=N: the GPU */
	}
	if (CONFIG_BACKLIGHT) {
		hakios_backlight_init();  /* boot-arg backlight=N: the panel's light, hw.backlight.* */
	}
	if (CONFIG_QCOM_THERMAL) {
		hakios_thermal_init();  /* boot-arg thermal=N: held back when hot, hw.thermal.* */
	}

	/* what talks to the other processors */
	if (CONFIG_WIFI_WCN6750) {
		hakios_wifi_init();  /* boot-arg wifi=1 */
	}
	if (CONFIG_AUDIO_DSP) {
		hakios_adsp_init();  /* boot-arg adsp=1: the audio DSP; sound, the microphones and the battery's details follow it */
	}
	if (CONFIG_MODEM_SM7325) {
		hakios_mpss_init();  /* boot-arg modem=1: the modem started and linked (board feature "modem-sm7325") */
	}

	/* sound, and the parts that are looked at or switched by hand */
	hakios_audio_init();           /* /dev/hakios-audio: what Darwin plays, to a sink */
	if (CONFIG_VIRTIO_SOUND) {
		hakios_virtio_sound_init();  /* boot-arg virtio_sound=1: QEMU's sound device */
	}
	if (CONFIG_SPEAKER_AMPS) {
		hakios_speaker_init();  /* boot-arg speaker_probe=N: a look at the speaker amplifiers */
	}
	if (CONFIG_HAPTIC) {
		if (hakios_board()->name != NULL && strcmp(hakios_board()->name, "shiba") == 0) {
			hakios_zuma_haptic_init();
		} else {
			hakios_haptic_init();  /* boot-arg haptic=N: the vibration motor */
		}
	}
	if (CONFIG_IMU_LSM6DSO) {
		hakios_imu_init();  /* boot-arg sensors=N: the motion sensor, the phone's orientation */
	}
	if (CONFIG_TORCH) {
		if (hakios_board()->name != NULL && strcmp(hakios_board()->name, "shiba") == 0) {
			hakios_zuma_torch_init();
		} else {
			hakios_torch_init();  /* boot-arg torch=N: the flashlight */
		}
	}
	if (CONFIG_CAMERA_SM7325) {
		hakios_camera_init();  /* boot-arg cam=N: the cameras */
	}
	if (CONFIG_BT_WCN_UART) {
		if (hakios_board()->name != NULL && strcmp(hakios_board()->name, "shiba") == 0) {
			hakios_zuma_bt_init();
		} else {
			hakios_bt_uart_init();  /* boot-arg bt=1: Bluetooth UART identification, after RPMh/SPMI users */
		}
	}
	if (CONFIG_BT_WCN6750) {
		hakios_bt_wcn6750_init();  /* boot-arg bt=N: a WCN6750 wired as redwood's, for bluetoothd */
	}

	/* storage that is not the phone's own */
	if (CONFIG_VIRTIO_BLK) {
		hakios_virtio_blk_init();  /* /dev/rvblk0: a disk image of the host (QEMU) */
	}
	if (CONFIG_SPARSE_IMAGE) {
		hakios_sparse_init();  /* /dev/rsp0: part of an image too big to hold */
	}
#if APFS
	if (CONFIG_APFS_CHECK) {
		hakios_apfs_check_init();  /* mounts and walks /dev/rvblk0 once userland has /private/var up */
	}
#endif
}

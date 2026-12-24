# features.sh: the boot-args of the flashed image (build.sh boot): which drivers run and how.
# zc2=1: idle cores 1-8 power down (PSCI CPU_SUSPEND C2, osfmk/arm64/psci_smp.c; A715 61 -> 15 mW, X3 29 -> ~5 mW idle, 2026-12-18).
# zdisp_sleep=1: screen off = DCS display off + sleep in (the panel and its TE stop), sleep out at wake (2026-12-17).
# gov_hint_pct=60: while the interface moves the CPU clusters are held at 60 % of their top at least (was 100 %: every
# animation held X3 at 2.9 GHz and the memory bus at its top, the SoC at 90 C, 2026-12-17); cputop=30: CPU time per process in the log.
# metal_all=1: every process draws with the GPU (Metal), as on an iPhone (SpringBoard first, 2026-12-17); without it RenderBox and
# CoreGraphics drew its icons, widgets and gradients on the CPU in RGBAf16 (~49 CPU-seconds at every boot, 2026-12-17).
# autounlock=0: boot to the Lock Screen and wait for the swipe, as an iPhone does (libhakios-sb forcing the unlock
# 10 s after SpringBoard starts left the home screen's icon content hidden until an app was opened, 2026-12-17).
# cs_relax_platform_task_ports=1: ad-hoc tools (hstack, a thread sampler) may read platform processes (task_read_for_pid);
# ad-hoc binaries are not platform binaries in the task, so task_conversion_eval refused the ports.
# syssleep=1: powerd may put the system to sleep (screen locked): cores off, the boot one waits for the power button
# (2026-12-18).
# haptic_pcm=1: the motor plays iOS's own waveform (0: canned clicks and waves that follow its strength).
# zpps=2: the 27 W charge pump is only looked at; 1 charges with it (needs a PPS charger to 11 V 2.25 A, and someone present the first time).
# thid_should_crash=0: a platform program may set an exception handler of the old kind; iOS 26 kills it otherwise, and ElleKit
# (the hooking engine of tweaks) sets one in SpringBoard and the daemons (2026-12-24).
FEATURES="zgpu=1 apfs_cheap=0 var_apfs=1 fb_fps=1 zgpu_kbase=1 zgpu_panthor=1 backlight=2 fb_fit=0 metal=1 panel_hz=120 fb_hz=120 fbscale=3 zusb=3 haptic=5 torch=3 aocrec=1 bt=2 pcie=5 wifi=8 wifi_4398=1 wifi_noagg=0 park_small=0 cs_relax_platform_task_ports=1 autounlock=0 metal_all=1 cputop=30 gov_hint_pct=60 zdisp_sleep=1 zc2=1 syssleep=1 ufs_h8=1 wifi_msi=2 wifi_l1ss=1 zusf=1 gnss=1 nfc=1 zcam=1 mfc=1 zpps=2 haptic_pcm=1 haptic_gain=100 thid_should_crash=0"
# ... and what every boot of this board has: the log in Linux's ramoops area, the system image's partition, all nine cores; the
# drivers of other boards off
BASE="ramoops=0xfd3ff000 debug=0x8 root_apfs=zufs_darwinfull ignition_level=1 cpus=9 touchscreen=1 gpu=0 cpufreq=0 buttons=0 wifi=0 sound=0 battery=0 adsp=0 battmgr=0 speaker_probe=0 cam=0 touch_lat=0 launchd_unsecure_cache=1"

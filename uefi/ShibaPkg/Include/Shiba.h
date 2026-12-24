/** @file
  Pixel 8 (shiba, Tensor G3 "zuma") platform constants for the UEFI port.

  Every value comes from the phone: the live device tree (hwinfo/live/fdt.dts), Linux's /proc/iomem
  (hwinfo/live/iomem.txt), Google's display driver (cal_9865) and the probe/dpu register dumps
  (docs/WINDOWS.md "Display as ABL leaves it").

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#ifndef SHIBA_H_
#define SHIBA_H_

#include <Uefi/UefiBaseType.h>

//
// Debug log: ramoops console zone (DT ramoops_mem@fd3ff000, console-size 0x200000, ecc 0). Linux shows it after a
// reset in /sys/fs/pstore/console-ramoops-0. Header: signature 'DBGC', start, size, then the text.
//
#define SHIBA_RAMOOPS_BASE      0xFD3FF000ULL
#define SHIBA_RAMOOPS_SIZE      0x00400000ULL
#define SHIBA_RAMOOPS_CON_SIZE  0x00200000U
#define SHIBA_RAMOOPS_SIG       0x43474244U

//
// Display: ABL's framebuffer and DECON0 (probe/dpu dump 2026-11-17). Window 5, DMA channel L0, 1080x2400,
// format BGRA8888 = memory bytes B,G,R,A (EFI PixelBlueGreenRedReserved8BitPerColor).
//
//
// HakiOS: the XNUP payload (kernel, small root image, boot arguments), copied here by the boot shim from the P8FW
// type 8 blob; HakiOS' loader is built with -DPAYLOAD_BASE/-DPAYLOAD_MAX_SIZE to match. 0xEB000000-0xF5FFFFFF is
// free DRAM (after cp_rmem, before cp_msi_rmem).
//
#define SHIBA_HAKIOS_PAYLOAD_BASE  0xEB000000ULL
#define SHIBA_HAKIOS_PAYLOAD_SIZE  0x0B000000ULL

#define SHIBA_FB_BASE           0xFAC00000ULL
#define SHIBA_FB_WIDTH          1080
#define SHIBA_FB_HEIGHT         2400
#define SHIBA_FB_SIZE           0x00A00000ULL     // 1080 * 2400 * 4 = 0x9E3400, rounded up to 2 MB
// Scan-out buffers of p8gpu.sys (GPU_DISPLAY), reserved right after the GOP framebuffer: the frame the GOP uses plus
// two more. The DPU DMA takes a 32-bit physical address (SysMMU bypassed), and at run time Windows could not always
// find two 10 MB contiguous blocks below 4 GB (display start failed after many driver reinstalls, 2026-12-09).
#define SHIBA_SCANOUT_SIZE      (3 * SHIBA_FB_SIZE)   // fac00000-fc9fffff
#define SHIBA_DECON0_BASE       0x19470000ULL
#define DECON_FRAME_COUNT       0x0004
#define DECON_TRIG_CON          0x0030
#define DECON_TRIG_HW_EN        (1U << 0)
#define DECON_TRIG_HW_MASK      (1U << 4)
#define DECON_SHD_REG_UP_REQ    0x0050
#define DECON_SHD_UP_GLOBAL     (1U << 31)
#define DECON_SHD_UP_CMP        (1U << 20)
#define DECON_SHD_UP_WINS       0x3FFFU           // SHD_REG_UP_REQ_FOR_DECON: every window (the panel stays on ABL's logo without it)

//
// Watchdogs armed by ABL (~105 s). WTCON = 0 stops them (FINDINGS "Linux bring-up").
//
#define SHIBA_WDT0_WTCON        0x10060000ULL
#define SHIBA_WDT1_WTCON        0x10070000ULL

//
// GICv3 (DT interrupt-controller@10400000).
//
#define SHIBA_GICD_BASE         0x10400000ULL
#define SHIBA_GICR_BASE         0x10440000ULL
#define SHIBA_GICR_SIZE         0x00200000ULL

//
// UEFI image placement. ABL loads the boot image "kernel" at 0x80080000; the shim copies the FD here.
//
#define SHIBA_FD_BASE           0x8C000000ULL
#define SHIBA_FD_SIZE           0x00700000ULL

//
// UFS DMA workspace (16 MB, reserved, Normal non-cacheable): request lists the UEFI hands over (page 0: UTMRL,
// page 1: UTRL; ShibaUfsHcDxe native mode), command descriptors and bounce buffers of Windows' p8ufs.sys, and its
// log ring (survives a warm reset). Taken from the RAM after the FD; declared in the DSDT UFS0 _CRS.
//
#define SHIBA_UFS_WS_BASE       0x8C700000ULL
#define SHIBA_UFS_WS_SIZE       0x01000000ULL

//
// Physical memory map. RAM = Linux's "System RAM" (iomem.txt) minus every reserved-memory node of the DT
// that firmware or other processors may use (ECT, secure log, modem, debug logs, ramoops) and minus the
// framebuffer and the FD. Secure regions are never mapped.
//
typedef enum {
  ShibaRam,               // conventional memory, write-back
  ShibaReservedWb,        // firmware data the OS must keep (ECT table), write-back
  ShibaReservedUc,        // ramoops log: reserved, mapped uncached so it survives a reset
  ShibaFramebuffer,       // GOP framebuffer: reserved, mapped non-cacheable
  ShibaFirmware,          // the FD itself: mapped write-back, left out of the memory map
  ShibaMmio               // device registers
} SHIBA_REGION_TYPE;

typedef struct {
  UINT64               Base;
  UINT64               Size;
  SHIBA_REGION_TYPE    Type;
} SHIBA_REGION;

/** Returns the platform region table (ShibaPlatformLib). */
CONST SHIBA_REGION *
ShibaGetRegions (
  OUT UINTN  *Count
  );

#endif

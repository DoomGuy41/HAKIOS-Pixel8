/** @file
  UFS host controller for the Pixel 8 (zuma, DT ufs@13200000, standard UFSHCI 3.0 registers at 0x13200000).

  ABL hands over with the UFS powered down (VCC off, REFCLK pin in GPIO mode, device in reset, link in Hibern8).
  The EL2 monitor (win/monitor) traps the UFSHCI register page and runs Google's vendor steps around controller
  enable, link startup, Hibern8 and power mode changes, so this driver and EDK2's UfsPassThruDxe stay generic.

  DMA: the DT marks the controller dma-coherent and ABL sets the UFS IO-coherency bits (sysreg_ufs 0x710 = 0x13),
  common buffers are kept non-cacheable anyway. The monitor sets PRDT entries up to 256 KB (vendor size 18, checked
  with an 8 MB read), so EDK2's stock UfsPassThruDxe is used; Map() still bounces unaligned or >4 GB buffers.

  Native mode (SHIBA_UFS_NATIVE=1, build with UFS_NATIVE=1; no EL2 monitor on the UFS): this driver runs Google's
  vendor steps itself through the EDKII_UFS_HC_PLATFORM_PROTOCOL callbacks (the same code the monitor ran on its
  traps: ufs-exynos.c host init, Google's CAL around link startup and power mode change), sets per request the
  zuma HCI_UTRL_NEXUS_TYPE bit at each doorbell, puts the request lists in the DMA workspace the OS driver takes
  over (SHIBA_UFS_WS_BASE, reserved memory, DSDT UFS0 _CRS) and switches the link to HS-G4 rate B, 2 lanes before
  the OS loader runs. Windows' p8ufs.sys then uses the running controller as it is (no controller reset, no CAL).

  SPDX-License-Identifier: BSD-2-Clause-Patent (GPL-2.0 when built with SHIBA_UFS_NATIVE: it links Google's CAL)
**/
#include <Uefi.h>
#include <Library/ArmLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/CacheMaintenanceLib.h>
#include <Library/DebugLib.h>
#include <Library/DxeServicesTableLib.h>
#include <Library/IoLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Protocol/DevicePath.h>
#include <Protocol/UfsHostController.h>
#include <Protocol/UfsHostControllerPlatform.h>
#include <Shiba.h>

#ifndef SHIBA_UFS_NATIVE
#define SHIBA_UFS_NATIVE  0
#endif

#if SHIBA_UFS_NATIVE
#include <Library/TimerLib.h>
#include <Library/UefiLib.h>
#include <linux/io.h>
#include <linux/types.h>
#include <linux/kernel.h>
// UIC error bits used by ufs-vs-regs.h's DFES_DEF_* (Linux include/ufs/ufshci.h; same list as win/monitor/monitor.c)
#define UIC_DATA_LINK_LAYER_ERROR_RX_BUF_OF     0x20
#define UIC_DATA_LINK_LAYER_ERROR_PA_INIT       0x2000
#define UIC_NETWORK_UNSUPPORTED_HEADER_TYPE     0x1
#define UIC_NETWORK_BAD_DEVICEID_ENC            0x2
#define UIC_NETWORK_LHDR_TRAP_PACKET_DROPPING   0x4
#define UIC_TRANSPORT_UNSUPPORTED_HEADER_TYPE   0x1
#define UIC_TRANSPORT_UNKNOWN_CPORTID           0x2
#define UIC_TRANSPORT_NO_CONNECTION_RX          0x4
#define UIC_TRANSPORT_BAD_TC                    0x10
#include "cal/ufs-vs-mmio.h"
#include "cal/ufs-cal-if.h"
#include "cal/ufs-vs-regs.h"
#endif

#define UFS_HCI_BASE  0x13200000ULL
#define UFS_HCI_SIZE  0x200

#pragma pack (1)
typedef struct {
  VENDOR_DEVICE_PATH          Vendor;
  EFI_DEVICE_PATH_PROTOCOL    End;
} UFS_HC_DEVICE_PATH;
#pragma pack ()

STATIC UFS_HC_DEVICE_PATH  mDevicePath = {
  {
    { HARDWARE_DEVICE_PATH, HW_VENDOR_DP, { sizeof (VENDOR_DEVICE_PATH), 0 } },
    { 0x5d1b6c0e, 0x3a0a, 0x4f1e, { 0x9a, 0x52, 0x8b, 0x5f, 0x3c, 0x1e, 0x7a, 0x30 } }
  },
  { END_DEVICE_PATH_TYPE, END_ENTIRE_DEVICE_PATH_SUBTYPE, { sizeof (EFI_DEVICE_PATH_PROTOCOL), 0 } }
};

/** DMA memory below 4 GB, where ABL's own UFS buffers live (the high bank's reach by the UFS DMA is untested). */
STATIC
VOID *
AllocLow (
  IN UINTN  Pages
  )
{
  EFI_PHYSICAL_ADDRESS  Address;

  Address = 0xFFFFFFFF;
  if (EFI_ERROR (gBS->AllocatePages (AllocateMaxAddress, EfiBootServicesData, Pages, &Address))) {
    return NULL;
  }

  return (VOID *)(UINTN)Address;
}

#if SHIBA_UFS_NATIVE
//
// Google's vendor steps (win/monitor/monitor.c pre_hce/post_hce/pre_link/post_link/uic_cmd, which ran them on its
// UFSHCI traps; ufs-exynos.c exynos_ufs_init_host + config_host + dev_hw_reset, ufs-cal-if.c).
//
#define UFS_MCLK_HZ                  178000000U      // "exynos-ufs: mclk: 178000000" (Linux boot log)
#define UNIP_PA_DBG_OPTION_SUITE_1   0x39A8          // ufs-exynos.c
#define DBG_SUITE1_ENABLE            0x90913C1C
#define UNIP_PA_DBG_OPTION_SUITE_2   0x39B4
#define DBG_SUITE2_ENABLE            0xE01C115F

STATIC VOID  CalUdelay (u32 Us) { MicroSecondDelay (Us); }

STATIC struct ufs_vs_handle  mVs = {
  (void *)0x13200000, (void *)0x13201100, (void *)0x132A0000, (void *)0x13280000,
  (void *)0x13204000, (void *)0x13208000, CalUdelay, 0
};
STATIC struct ufs_cal_param          mCal;
STATIC struct uic_pwr_mode           mPmd;
STATIC EDKII_UFS_HC_DRIVER_INTERFACE  *mUfsDrv;
STATIC UINTN                         mListsToPlace;

STATIC UINT32 StdRead (UINT32 Off) { return MmioRead32 (UFS_HCI_BASE + Off); }

STATIC
VOID
CallCal (
  IN enum ufs_cal_errno  (*Fn)(struct ufs_cal_param *),
  IN CONST CHAR8         *Name
  )
{
  enum ufs_cal_errno  R;

  hci_writel (&mVs, hci_readl (&mVs, HCI_FORCE_HCS) & ~(UNIPRO_MCLK_STOP_EN | MPHY_APBCLK_STOP_EN), HCI_FORCE_HCS);
  R = Fn (&mCal);
  hci_writel (&mVs, hci_readl (&mVs, HCI_FORCE_HCS) | MPHY_APBCLK_STOP_EN, HCI_FORCE_HCS);
  DEBUG ((DEBUG_INFO, "ShibaUfs: cal %a -> %d\n", Name, (INT32)R));
}

/** zuma's HCI_UTRL_NEXUS_TYPE: bit set for a SCSI command UPIU, clear for NOP/query (ufs-exynos.c
    exynos_ufs_set_nexus_t_xfer_req), written before the doorbell of each slot. */
STATIC
VOID
UfsSetNexus (
  IN UINT32  Doorbell
  )
{
  UINT64  Utrl;
  UINT64  Ucd;
  UINT32  Nexus;
  UINT32  Slot;

  Utrl  = StdRead (0x50) | LShiftU64 (StdRead (0x54), 32);
  Nexus = hci_readl (&mVs, HCI_UTRL_NEXUS_TYPE);
  for (Slot = 0; Slot < 32; Slot++) {
    if ((Doorbell & (1U << Slot)) == 0) {
      continue;
    }

    Ucd = (MmioRead32 ((UINTN)(Utrl + 32 * Slot + 16)) & ~0x7FU) | LShiftU64 (MmioRead32 ((UINTN)(Utrl + 32 * Slot + 20)), 32);
    if ((MmioRead32 ((UINTN)Ucd) & 0xFF) == 0x01) {
      Nexus |= 1U << Slot;
    } else {
      Nexus &= ~(1U << Slot);
    }
  }

  hci_writel (&mVs, Nexus, HCI_UTRL_NEXUS_TYPE);
}

STATIC
EFI_STATUS
Dme (
  IN UINT32  Opcode,
  IN UINT16  Attr,
  IN UINT16  Sel,
  IN UINT32  Value,
  OUT UINT32 *Out OPTIONAL
  )
{
  EDKII_UIC_COMMAND  Cmd;
  EFI_STATUS         Status;

  Cmd.Opcode = Opcode;
  Cmd.Arg1   = ((UINT32)Attr << 16) | Sel;
  Cmd.Arg2   = 0;
  Cmd.Arg3   = Value;
  Status     = mUfsDrv->UfsExecUicCommand (mUfsDrv, &Cmd);
  if (Out != NULL) {
    *Out = Cmd.Arg3;
  }

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "ShibaUfs: uic %x %x.%x = %x: %r\n", Opcode, Attr, Sel, Value, Status));
  }

  return Status;
}

STATIC
EFI_STATUS
EFIAPI
UfsPlatformCallback (
  IN     EFI_HANDLE                            ControllerHandle,
  IN     EDKII_UFS_HC_PLATFORM_CALLBACK_PHASE  CallbackPhase,
  IN OUT VOID                                  *CallbackData
  )
{
  UINT32  N;
  UINT32  Rx;
  UINT32  Gear;
  UINT32  Value;

  mUfsDrv = CallbackData;
  switch (CallbackPhase) {
    case EdkiiUfsHcPreHce:
      MmioWrite32 (0x10840000, (MmioRead32 (0x10840000) & ~0xF0U) | 0x10);   // gpp0-1 output
      MmioWrite32 (0x10840004, MmioRead32 (0x10840004) | 2);                 // ufs-vcc on
      MmioWrite32 (0x13060000, (MmioRead32 (0x13060000) & ~0xFFU) | 0x22);   // gph5-0/1 function 2
      MmioWrite32 (0x1306000C, (MmioRead32 (0x1306000C) & ~0xFU) | 0x2);     // REFCLK drive 2
      MicroSecondDelay (10000);
      hci_writel (&mVs, UFS_SW_RST_MASK, HCI_SW_RST);
      for (N = 0; N < 1000 && (hci_readl (&mVs, HCI_SW_RST) & UFS_SW_RST_MASK); N++) {
        MicroSecondDelay (1);
      }

      hci_writel (&mVs, hci_readl (&mVs, HCI_FORCE_HCS) & ~HCI_CORECLK_STOP_EN, HCI_FORCE_HCS);
      hci_writel (&mVs, hci_readl (&mVs, HCI_UFSHCI_V2P1_CTRL) | IA_TICK_SEL, HCI_UFSHCI_V2P1_CTRL);
      hci_writel (&mVs, (UFS_MCLK_HZ / 1000000) & CNT_VAL_1US_MASK, HCI_1US_TO_CNT_VAL);
      hci_writel (&mVs, 0xA, HCI_DATA_REORDER);
      // 256 KB PRDT entries for EDK2's UfsPassThru (one entry per 256 KB window of a contiguous buffer); p8ufs sets
      // 4 KB entries (size 12, as Linux) when it takes over.
      hci_writel (&mVs, PRDT_PREFECT_EN | PRDT_SET_SIZE (18), HCI_TXPRDT_ENTRY_SIZE);
      hci_writel (&mVs, PRDT_SET_SIZE (18), HCI_RXPRDT_ENTRY_SIZE);
      hci_writel (&mVs, 0xFFFFFFFF, HCI_UTRL_NEXUS_TYPE);
      hci_writel (&mVs, 0xFFFFFFFF, HCI_UTMRL_NEXUS_TYPE);
      hci_writel (&mVs, WLU_EN | BURST_LEN (3), HCI_AXIDMA_RWDATA_BURST_LEN);
      hci_writel (&mVs, hci_readl (&mVs, HCI_IOP_ACG_DISABLE) & ~HCI_IOP_ACG_DISABLE_EN, HCI_IOP_ACG_DISABLE);
      unipro_writel (&mVs, DBG_SUITE1_ENABLE, UNIP_PA_DBG_OPTION_SUITE_1);
      unipro_writel (&mVs, DBG_SUITE2_ENABLE, UNIP_PA_DBG_OPTION_SUITE_2);
      hci_writel (&mVs, 0, HCI_GPIO_OUT);
      MicroSecondDelay (5);
      hci_writel (&mVs, 1, HCI_GPIO_OUT);
      DEBUG ((DEBUG_INFO, "ShibaUfs: pre_hce done\n"));
      break;

    case EdkiiUfsHcPostHce:
      hci_writel (&mVs, hci_readl (&mVs, HCI_FORCE_HCS) | CLK_STOP_CTRL_EN_ALL, HCI_FORCE_HCS);
      hci_writel (&mVs, hci_readl (&mVs, HCI_CLKSTOP_CTRL) & ~CLK_STOP_ALL, HCI_CLKSTOP_CTRL);
      mCal.available_lane = (u8)unipro_readl (&mVs, UNIP_PA_AVAILRXDATALENS);
      hci_writel (&mVs, 0x22, 0x114);
      hci_writel (&mVs, 1, 0x110);
      DEBUG ((DEBUG_INFO, "ShibaUfs: post_hce lanes %u\n", mCal.available_lane));
      break;

    case EdkiiUfsHcPreLinkStartup:
      hci_writel (&mVs, DFES_ERR_EN | DFES_DEF_DL_ERRS, HCI_ERROR_EN_DL_LAYER);
      hci_writel (&mVs, DFES_ERR_EN | DFES_DEF_N_ERRS, HCI_ERROR_EN_N_LAYER);
      hci_writel (&mVs, DFES_ERR_EN | DFES_DEF_T_ERRS, HCI_ERROR_EN_T_LAYER);
      unipro_writel (&mVs, DBG_SUITE1_ENABLE, UNIP_PA_DBG_OPTION_SUITE_1);
      unipro_writel (&mVs, DBG_SUITE2_ENABLE, UNIP_PA_DBG_OPTION_SUITE_2);
      mCal.pmd = NULL;
      CallCal (ufs_cal_pre_link, "pre_link");
      // UfsControllerInit allocates the task management list then the transfer request list right after link
      // startup (UfsDeviceDetection makes no allocation): those two go to the workspace.
      mListsToPlace = 2;
      break;

    case EdkiiUfsHcPostLinkStartup:
      Rx   = unipro_readl (&mVs, UNIP_PA_CONNECTEDRXDATALANES);
      Gear = unipro_readl (&mVs, UNIP_PA_MAXRXHSGEAR);
      mCal.connected_tx_lane = (u8)Rx;
      mCal.connected_rx_lane = (u8)Rx;
      mCal.max_gear          = (u8)(Gear < 4 ? Gear : 4);    // DT ufs,pmd-attr-gear = 4
      CallCal (ufs_cal_post_link, "post_link");
      DEBUG ((DEBUG_INFO, "ShibaUfs: link up, hcs %x, rx lanes %u, max gear %u\n", StdRead (0x30), Rx, Gear));
      // No DesignWare CPort setup: Google's Linux driver (ufs-exynos.c) does none on zuma, and EDK2 ran without it.
      // (storufs's FeatureFlags bit 28 path did one right after link startup; both work.)
      Dme (0x01, 0x1587, 0, 0, &Value);
      DEBUG ((DEBUG_INFO, "ShibaUfs: PA_MaxRxHSGear %u\n", Value));
      break;

    default:
      break;
  }

  return EFI_SUCCESS;
}

/** HS-G4 rate B, 2 lanes: storufs's power mode change (monitor log 2026-11-27 22:00, "pmc mode 1 gear 4 lanes 2
    hcs 10f"): PA_ActiveRxDataLanes 0x1580 = 2, PA_ActiveTxDataLanes 0x1560 = 2, PA_RxGear 0x1583 = 4, PA_TxGear
    0x1568 = 4, PA_RxTermination 0x1584 = 1, PA_TxTermination 0x1569 = 1, PA_HSSeries 0x156A = 2, then CAL
    pre_pmc, PA_PWRMode 0x1571 = 0x11 (fast in both directions), wait for UIC power mode status, CAL post_pmc. */
STATIC
VOID
EFIAPI
UfsGoFast (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  STATIC BOOLEAN  Done;
  UINT32          N;
  UINT32          Hcs;

  gBS->CloseEvent (Event);
  if (Done || (mUfsDrv == NULL)) {
    return;
  }

  Done = TRUE;
  Dme (0x02, 0x1580, 0, 2, NULL);
  Dme (0x02, 0x1560, 0, 2, NULL);
  Dme (0x02, 0x1583, 0, 4, NULL);
  Dme (0x02, 0x1568, 0, 4, NULL);
  Dme (0x02, 0x1584, 0, 1, NULL);
  Dme (0x02, 0x1569, 0, 1, NULL);
  Dme (0x02, 0x156A, 0, 2, NULL);
  mPmd.mode      = 1;                   // FAST
  mPmd.gear      = 4;
  mPmd.lane      = 2;
  mPmd.hs_series = 2;
  mCal.pmd       = &mPmd;
  CallCal (ufs_cal_pre_pmc, "pre_pmc");
  MmioWrite32 (UFS_HCI_BASE + 0x20, 1U << 4);    // clear UPMS
  Dme (0x02, 0x1571, 0, 0x11, NULL);
  for (N = 0; N < 100000 && (StdRead (0x20) & (1U << 4)) == 0; N++) {
    MicroSecondDelay (1);
  }

  MmioWrite32 (UFS_HCI_BASE + 0x20, 1U << 4);
  CallCal (ufs_cal_post_pmc, "post_pmc");
  Hcs = StdRead (0x30);
  DEBUG ((DEBUG_INFO, "ShibaUfs: power mode change %a, hcs %x (UPMCRS %u)\n", N < 100000 ? "done" : "TIMEOUT", Hcs, (Hcs >> 8) & 7));
}
#endif

typedef struct {
  EDKII_UFS_HOST_CONTROLLER_OPERATION    Operation;
  VOID                                   *HostAddress;
  VOID                                   *Bounce;       // NULL when the caller's buffer is used directly
  UINTN                                  Bytes;
} UFS_MAPPING;

STATIC
EFI_STATUS
EFIAPI
UfsHcGetMmioBar (
  IN  EDKII_UFS_HOST_CONTROLLER_PROTOCOL  *This,
  OUT UINTN                               *MmioBar
  )
{
  *MmioBar = (UINTN)UFS_HCI_BASE;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
UfsHcAllocateBuffer (
  IN  EDKII_UFS_HOST_CONTROLLER_PROTOCOL  *This,
  IN  EFI_ALLOCATE_TYPE                   Type,
  IN  EFI_MEMORY_TYPE                     MemoryType,
  IN  UINTN                               Pages,
  OUT VOID                                **HostAddress,
  IN  UINT64                              Attributes
  )
{
 #if SHIBA_UFS_NATIVE
  // UfsPassThru's controller init allocates the task management list, then the transfer request list, right after
  // link startup (UfsControllerInit: UfsInitTaskManagementRequestList, UfsInitTransferRequestList). Both go to the
  // workspace (page 0: UTMRL, page 1: UTRL) so the OS driver finds them in memory it owns; p8ufs checks UTMRLBA and
  // UTRLBA against the workspace before using them.
  if ((mListsToPlace > 0) && (Pages == 1)) {
    *HostAddress = (VOID *)(UINTN)(SHIBA_UFS_WS_BASE + (2 - mListsToPlace) * EFI_PAGE_SIZE);
    mListsToPlace--;
    ZeroMem (*HostAddress, EFI_PAGE_SIZE);
    DEBUG ((DEBUG_INFO, "ShibaUfs: request list page at %p (workspace)\n", *HostAddress));
    return EFI_SUCCESS;
  }
 #endif
  *HostAddress = AllocLow (Pages);
  if (*HostAddress == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  // ABL drives the controller with caches off: keep the descriptors the controller polls uncached too.
  WriteBackInvalidateDataCacheRange (*HostAddress, EFI_PAGES_TO_SIZE (Pages));
  gDS->SetMemorySpaceAttributes ((EFI_PHYSICAL_ADDRESS)(UINTN)*HostAddress, EFI_PAGES_TO_SIZE (Pages), EFI_MEMORY_WC);  // Normal non-cacheable (UC = Device: no dc zva)
  DEBUG ((DEBUG_INFO, "ShibaUfs: common buffer %u pages at %p (uncached)\n", Pages, *HostAddress));

  ZeroMem (*HostAddress, EFI_PAGES_TO_SIZE (Pages));
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
UfsHcFreeBuffer (
  IN  EDKII_UFS_HOST_CONTROLLER_PROTOCOL  *This,
  IN  UINTN                               Pages,
  IN  VOID                                *HostAddress
  )
{
  if (((UINTN)HostAddress >= SHIBA_UFS_WS_BASE) && ((UINTN)HostAddress < SHIBA_UFS_WS_BASE + SHIBA_UFS_WS_SIZE)) {
    return EFI_SUCCESS;                 // workspace pages are not pool memory
  }

  gDS->SetMemorySpaceAttributes ((EFI_PHYSICAL_ADDRESS)(UINTN)HostAddress, EFI_PAGES_TO_SIZE (Pages), EFI_MEMORY_WB);
  gBS->FreePages ((EFI_PHYSICAL_ADDRESS)(UINTN)HostAddress, Pages);
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
UfsHcMap (
  IN     EDKII_UFS_HOST_CONTROLLER_PROTOCOL   *This,
  IN     EDKII_UFS_HOST_CONTROLLER_OPERATION  Operation,
  IN     VOID                                 *HostAddress,
  IN OUT UINTN                                *NumberOfBytes,
  OUT    EFI_PHYSICAL_ADDRESS                 *DeviceAddress,
  OUT    VOID                                 **Mapping
  )
{
  UFS_MAPPING  *Map;

  Map = AllocateZeroPool (sizeof (*Map));
  if (Map == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  Map->Operation   = Operation;
  Map->HostAddress = HostAddress;
  Map->Bytes       = *NumberOfBytes;

  if ((Operation != EdkiiUfsHcOperationBusMasterCommonBuffer) &&
      ((((UINTN)HostAddress & EFI_PAGE_MASK) != 0) || ((UINTN)HostAddress + Map->Bytes > SIZE_4GB)))
  {
    Map->Bounce = AllocLow (EFI_SIZE_TO_PAGES (Map->Bytes));
    if (Map->Bounce == NULL) {
      FreePool (Map);
      return EFI_OUT_OF_RESOURCES;
    }

    if (Operation == EdkiiUfsHcOperationBusMasterRead) {     // device reads memory: a disk write
      CopyMem (Map->Bounce, HostAddress, Map->Bytes);
    }
  }

  *DeviceAddress = (EFI_PHYSICAL_ADDRESS)(UINTN)((Map->Bounce != NULL) ? Map->Bounce : HostAddress);
  WriteBackInvalidateDataCacheRange ((VOID *)(UINTN)*DeviceAddress, Map->Bytes);
  *Mapping = Map;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
UfsHcUnmap (
  IN  EDKII_UFS_HOST_CONTROLLER_PROTOCOL  *This,
  IN  VOID                                *Mapping
  )
{
  UFS_MAPPING  *Map;
  VOID         *Device;

  Map    = Mapping;
  Device = (Map->Bounce != NULL) ? Map->Bounce : Map->HostAddress;
  InvalidateDataCacheRange (Device, Map->Bytes);
  if (Map->Bounce != NULL) {
    if (Map->Operation == EdkiiUfsHcOperationBusMasterWrite) {  // device wrote memory: a disk read
      CopyMem (Map->HostAddress, Map->Bounce, Map->Bytes);
    }

    gBS->FreePages ((EFI_PHYSICAL_ADDRESS)(UINTN)Map->Bounce, EFI_SIZE_TO_PAGES (Map->Bytes));
  }

  FreePool (Map);
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
UfsHcFlush (
  IN  EDKII_UFS_HOST_CONTROLLER_PROTOCOL  *This
  )
{
  ArmDataSynchronizationBarrier ();
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
UfsHcMmio (
  IN     BOOLEAN                                   IsWrite,
  IN     EDKII_UFS_HOST_CONTROLLER_PROTOCOL_WIDTH  Width,
  IN     UINT64                                    Offset,
  IN     UINTN                                     Count,
  IN OUT VOID                                      *Buffer
  )
{
  UINTN  Index;
  UINTN  Size;
  UINTN  Address;

  if ((Buffer == NULL) || (Width >= EfiUfsHcWidthMaximum)) {
    return EFI_INVALID_PARAMETER;
  }

  Size = (UINTN)1 << Width;
  if (Offset + Count * Size > UFS_HCI_SIZE) {
    return EFI_UNSUPPORTED;
  }

#if SHIBA_UFS_NATIVE
  if (IsWrite && (Width == EfiUfsHcWidthUint32) && (Offset == 0x58) && (Count == 1)) {
    UfsSetNexus (*(UINT32 *)Buffer);
  }
#endif

  for (Index = 0; Index < Count; Index++) {
    Address = (UINTN)(UFS_HCI_BASE + Offset + Index * Size);
    switch (Width) {
      case EfiUfsHcWidthUint8:
        if (IsWrite) {
          MmioWrite8 (Address, ((UINT8 *)Buffer)[Index]);
        } else {
          ((UINT8 *)Buffer)[Index] = MmioRead8 (Address);
        }

        break;
      case EfiUfsHcWidthUint16:
        if (IsWrite) {
          MmioWrite16 (Address, ((UINT16 *)Buffer)[Index]);
        } else {
          ((UINT16 *)Buffer)[Index] = MmioRead16 (Address);
        }

        break;
      case EfiUfsHcWidthUint32:
        if (IsWrite) {
          MmioWrite32 (Address, ((UINT32 *)Buffer)[Index]);
        } else {
          ((UINT32 *)Buffer)[Index] = MmioRead32 (Address);
        }

        break;
      default:
        if (IsWrite) {
          MmioWrite64 (Address, ((UINT64 *)Buffer)[Index]);
        } else {
          ((UINT64 *)Buffer)[Index] = MmioRead64 (Address);
        }

        break;
    }
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
UfsHcRead (
  IN     EDKII_UFS_HOST_CONTROLLER_PROTOCOL        *This,
  IN     EDKII_UFS_HOST_CONTROLLER_PROTOCOL_WIDTH  Width,
  IN     UINT64                                    Offset,
  IN     UINTN                                     Count,
  IN OUT VOID                                      *Buffer
  )
{
  return UfsHcMmio (FALSE, Width, Offset, Count, Buffer);
}

STATIC
EFI_STATUS
EFIAPI
UfsHcWrite (
  IN     EDKII_UFS_HOST_CONTROLLER_PROTOCOL        *This,
  IN     EDKII_UFS_HOST_CONTROLLER_PROTOCOL_WIDTH  Width,
  IN     UINT64                                    Offset,
  IN     UINTN                                     Count,
  IN OUT VOID                                      *Buffer
  )
{
  return UfsHcMmio (TRUE, Width, Offset, Count, Buffer);
}

STATIC EDKII_UFS_HOST_CONTROLLER_PROTOCOL  mUfsHc = {
  UfsHcGetMmioBar,
  UfsHcAllocateBuffer,
  UfsHcFreeBuffer,
  UfsHcMap,
  UfsHcUnmap,
  UfsHcFlush,
  UfsHcRead,
  UfsHcWrite
};

STATIC EDKII_UFS_HC_PLATFORM_PROTOCOL  mUfsPlatform = {
  3,                                    // Version
  NULL,                                 // OverrideHcInfo
#if SHIBA_UFS_NATIVE
  UfsPlatformCallback,                  // Google's vendor steps (native mode)
#else
  NULL,                                 // Callback: the EL2 monitor (win/monitor) does Google's vendor steps
#endif
  EdkiiUfsCardRefClkFreqObsolete,       // leave the device's reference clock attribute alone
  FALSE,                                // SkipHceReenable: ABL's state is not usable
  FALSE                                 // SkipLinkStartup
};

EFI_STATUS
EFIAPI
ShibaUfsHcDxeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS  Status;
  EFI_HANDLE  Handle;

 #if SHIBA_UFS_NATIVE
  {
    EFI_EVENT  Event;

    mCal.handle    = &mVs;
    mCal.mclk_rate = UFS_MCLK_HZ;
    mCal.tbl       = HOST_EMBD;
    mCal.board     = BRD_SMDK;
    mCal.evt_ver   = 0;
    ufs_cal_init (&mCal, 0);
    EfiCreateEventReadyToBootEx (TPL_CALLBACK, UfsGoFast, NULL, &Event);
    DEBUG ((DEBUG_INFO, "ShibaUfs: native mode, workspace %lx + %lx\n", (UINT64)SHIBA_UFS_WS_BASE, (UINT64)SHIBA_UFS_WS_SIZE));
  }
 #endif

  Status = gBS->InstallMultipleProtocolInterfaces (&ImageHandle, &gEdkiiUfsHcPlatformProtocolGuid, &mUfsPlatform, NULL);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Handle = NULL;
  Status = gBS->InstallMultipleProtocolInterfaces (
                  &Handle,
                  &gEdkiiUfsHostControllerProtocolGuid,
                  &mUfsHc,
                  &gEfiDevicePathProtocolGuid,
                  &mDevicePath,
                  NULL
                  );
  DEBUG ((DEBUG_INFO, "ShibaUfs: host controller at 0x%lx: %r\n", UFS_HCI_BASE, Status));
  return Status;
}

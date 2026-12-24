/** @file
  ArmPlatformLib for the Pixel 8: memory map, boot core, MP core info.

  ABL hands over at EL2 with the MMU off on CPU0 (MPIDR 0x81000000: MT bit set, cores in Aff1), DRAM trained.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#include <Library/ArmLib.h>
#include <Library/ArmPlatformLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/IoLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/PcdLib.h>
#include <Ppi/ArmMpCoreInfo.h>
#include <Shiba.h>

STATIC CONST SHIBA_REGION  mRegions[] = {
  // Peripherals (GIC, DPU, UFS, USB, PMU, watchdogs...)
  { 0x10000000ULL, 0x10000000ULL, ShibaMmio        },
  // Low DRAM bank (0x80000000-0x100000000)
  { 0x80000000ULL, 0x0B000000ULL, ShibaRam         },  // 80000000-8affffff (boot image, DTB: free after the copy)
  { 0x8B0D0000ULL, 0x00D30000ULL, ShibaRam         },  // after pkvm_guest_firmware, up to the EL2 monitor
                                                        // (8be00000-8bffffff: monitor, absent from the map)
  { SHIBA_FD_BASE, SHIBA_FD_SIZE, ShibaFirmware    },  // 8c000000-8c6fffff
  { SHIBA_UFS_WS_BASE, SHIBA_UFS_WS_SIZE, ShibaReservedUc },  // 8c700000-8d6fffff UFS DMA workspace
  { 0x8D700000ULL, 0x02900000ULL, ShibaRam         },  // after the UFS workspace, up to ect_binary
  { 0x90000000ULL, 0x00060000ULL, ShibaReservedWb  },  // ect_binary
  { 0x90060000ULL, 0x001A0000ULL, ShibaRam         },  // up to gsa
  { 0x90600000ULL, 0x00D00000ULL, ShibaRam         },  // 90600000-912fffff
  { 0x913A0000ULL, 0x00060000ULL, ShibaRam         },  // 913a0000-913fffff
  { 0x92400000ULL, 0x00C00000ULL, ShibaRam         },  // 92400000-92ffffff
  { 0x97400000ULL, 0x1EE00000ULL, ShibaRam         },  // 97400000-b61fffff (PcdSystemMemory: UEFI lives here)
  { 0xC0000000ULL, 0x03000000ULL, ShibaRam         },  // c0000000-c2ffffff
  { 0xC3090000ULL, 0x15070000ULL, ShibaRam         },  // after seclog_mem, up to the debug-snapshot logs
  { 0xDE020000ULL, 0x01FE0000ULL, ShibaRam         },  // after log_s2d_extract, up to sec_pt
  { 0xE3800000ULL, 0x04800000ULL, ShibaRam         },  // e3800000-e7ffffff, up to cp_rmem_1
  { 0xEA000000ULL, 0x00400000ULL, ShibaRam         },  // between cp_rmem_1 and cp_rmem
#if SHIBA_HAKIOS
  { SHIBA_HAKIOS_PAYLOAD_BASE, SHIBA_HAKIOS_PAYLOAD_SIZE, ShibaReservedWb },  // eb000000-f5ffffff: HakiOS payload
  { 0xF6000000ULL, 0x00200000ULL, ShibaRam         },  // f6000000-f61fffff, up to cp_msi_rmem
#else
  { 0xEB000000ULL, 0x0B200000ULL, ShibaRam         },  // after cp_rmem, up to cp_msi_rmem
#endif
  { 0xF6201000ULL, 0x025FF000ULL, ShibaRam         },  // after cp_msi_rmem, up to abl
  { 0xF9800000ULL, 0x01400000ULL, ShibaRam         },  // after abl, up to the framebuffer
  { SHIBA_FB_BASE, SHIBA_SCANOUT_SIZE, ShibaFramebuffer },  // fac00000-fc9fffff: GOP frame + 2 scan-out buffers
  { 0xFCA00000ULL, 0x009F0000ULL, ShibaRam         },  // up to dss_log_reserved (fd3f0000)
  { SHIBA_RAMOOPS_BASE, SHIBA_RAMOOPS_SIZE, ShibaReservedUc },
  { 0xFD900000ULL, 0x02700000ULL, ShibaRam         },  // fd900000-ffffffff
  // High DRAM bank
  { 0x880000000ULL, 0x180000000ULL, ShibaRam       },  // 880000000-9ffffffff (6 GB)
};

CONST SHIBA_REGION *
ShibaGetRegions (
  OUT UINTN  *Count
  )
{
  *Count = ARRAY_SIZE (mRegions);
  return mRegions;
}

RETURN_STATUS
ArmPlatformInitialize (
  IN UINTN  MpId
  )
{
  return RETURN_SUCCESS;
}

EFI_BOOT_MODE
ArmPlatformGetBootMode (
  VOID
  )
{
  return BOOT_WITH_FULL_CONFIGURATION;
}

VOID
ArmPlatformPeiBootAction (
  VOID
  )
{
}

VOID
ArmPlatformGetVirtualMemoryMap (
  OUT ARM_MEMORY_REGION_DESCRIPTOR  **VirtualMemoryMap
  )
{
  ARM_MEMORY_REGION_DESCRIPTOR  *Map;
  UINTN                         Index;

  Map = AllocatePages (EFI_SIZE_TO_PAGES (sizeof (*Map) * (ARRAY_SIZE (mRegions) + 1)));
  ASSERT (Map != NULL);
  if (Map == NULL) {
    *VirtualMemoryMap = NULL;
    return;
  }

  for (Index = 0; Index < ARRAY_SIZE (mRegions); Index++) {
    Map[Index].PhysicalBase = mRegions[Index].Base;
    Map[Index].VirtualBase  = mRegions[Index].Base;
    Map[Index].Length       = mRegions[Index].Size;
    switch (mRegions[Index].Type) {
      case ShibaMmio:
        Map[Index].Attributes = ARM_MEMORY_REGION_ATTRIBUTE_DEVICE;
        break;
      case ShibaReservedUc:
      case ShibaFramebuffer:
        Map[Index].Attributes = ARM_MEMORY_REGION_ATTRIBUTE_UNCACHED_UNBUFFERED;
        break;
      default:
        Map[Index].Attributes = ARM_MEMORY_REGION_ATTRIBUTE_WRITE_BACK;
        break;
    }
  }

  ZeroMem (&Map[Index], sizeof (Map[Index]));
  *VirtualMemoryMap = Map;
}

//
// Only the boot core is reported: UEFI runs on CPU0; Windows starts the others with PSCI CPU_ON (MADT).
//
STATIC ARM_CORE_INFO  mCoreInfo[] = {
  { 0x81000000ULL, 0, 0, 0, 0 },
};

STATIC
EFI_STATUS
EFIAPI
ShibaGetMpCoreInfo (
  OUT UINTN          *CoreCount,
  OUT ARM_CORE_INFO  **ArmCoreTable
  )
{
  *CoreCount    = ARRAY_SIZE (mCoreInfo);
  *ArmCoreTable = mCoreInfo;
  return EFI_SUCCESS;
}

STATIC ARM_MP_CORE_INFO_PPI    mMpCoreInfoPpi = { ShibaGetMpCoreInfo };
STATIC EFI_PEI_PPI_DESCRIPTOR  mPlatformPpiTable[] = {
  {
    EFI_PEI_PPI_DESCRIPTOR_PPI | EFI_PEI_PPI_DESCRIPTOR_TERMINATE_LIST,
    &gArmMpCoreInfoPpiGuid,
    &mMpCoreInfoPpi
  }
};

VOID
ArmPlatformGetPlatformPpiList (
  OUT UINTN                   *PpiListSize,
  OUT EFI_PEI_PPI_DESCRIPTOR  **PpiList
  )
{
  *PpiListSize = sizeof (mPlatformPpiTable);
  *PpiList     = mPlatformPpiTable;
}

UINTN
ArmPlatformGetCorePosition (
  IN UINTN  MpId
  )
{
  return (MpId >> 8) & 0xF;     // cores are numbered in Aff1 (0x000..0x800)
}

UINTN
ArmPlatformGetPrimaryCoreMpId (
  VOID
  )
{
  return 0x81000000;
}

BOOLEAN
ArmPlatformIsPrimaryCore (
  IN UINTN  MpId
  )
{
  return (MpId & 0xFFFFFF) == 0;
}

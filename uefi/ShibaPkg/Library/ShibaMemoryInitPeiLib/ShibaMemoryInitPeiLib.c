/** @file
  MemoryInitPeiLib for the Pixel 8: one resource HOB per region of the platform table (the stock library only
  describes PcdSystemMemoryBase/Size), reserved allocations for firmware data, then the MMU.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#include <PiPei.h>
#include <Library/ArmMmuLib.h>
#include <Library/ArmPlatformLib.h>
#include <Library/DebugLib.h>
#include <Library/HobLib.h>
#include <Library/PcdLib.h>
#include <Shiba.h>

VOID
BuildMemoryTypeInformationHob (
  VOID
  );

#define RAM_ATTRIBUTES  (EFI_RESOURCE_ATTRIBUTE_PRESENT | EFI_RESOURCE_ATTRIBUTE_INITIALIZED |        \
                         EFI_RESOURCE_ATTRIBUTE_TESTED | EFI_RESOURCE_ATTRIBUTE_UNCACHEABLE |           \
                         EFI_RESOURCE_ATTRIBUTE_WRITE_COMBINEABLE |                                     \
                         EFI_RESOURCE_ATTRIBUTE_WRITE_THROUGH_CACHEABLE |                               \
                         EFI_RESOURCE_ATTRIBUTE_WRITE_BACK_CACHEABLE)
#define MMIO_ATTRIBUTES  (EFI_RESOURCE_ATTRIBUTE_PRESENT | EFI_RESOURCE_ATTRIBUTE_INITIALIZED |       \
                          EFI_RESOURCE_ATTRIBUTE_UNCACHEABLE)

EFI_STATUS
EFIAPI
MemoryPeim (
  IN EFI_PHYSICAL_ADDRESS  UefiMemoryBase,
  IN UINT64                UefiMemorySize
  )
{
  ARM_MEMORY_REGION_DESCRIPTOR  *MemoryTable;
  CONST SHIBA_REGION            *Regions;
  UINTN                         Count;
  UINTN                         Index;
  VOID                          *TranslationTableBase;
  UINTN                         TranslationTableSize;
  RETURN_STATUS                 Status;

  Regions = ShibaGetRegions (&Count);
  for (Index = 0; Index < Count; Index++) {
    switch (Regions[Index].Type) {
      case ShibaRam:
        BuildResourceDescriptorHob (EFI_RESOURCE_SYSTEM_MEMORY, RAM_ATTRIBUTES, Regions[Index].Base, Regions[Index].Size);
        break;
      case ShibaReservedWb:
      case ShibaReservedUc:
        BuildResourceDescriptorHob (EFI_RESOURCE_SYSTEM_MEMORY, RAM_ATTRIBUTES, Regions[Index].Base, Regions[Index].Size);
        BuildMemoryAllocationHob (Regions[Index].Base, Regions[Index].Size, EfiReservedMemoryType);
        break;
      case ShibaFramebuffer:
        // Scanned out by the DECON's DMA, not coherent with the CPU caches: offer the OS no cacheable mapping
        // (with WB in the memory map, Windows drew into the cache and the panel never changed).
        BuildResourceDescriptorHob (
          EFI_RESOURCE_SYSTEM_MEMORY,
          EFI_RESOURCE_ATTRIBUTE_PRESENT | EFI_RESOURCE_ATTRIBUTE_INITIALIZED | EFI_RESOURCE_ATTRIBUTE_TESTED |
          EFI_RESOURCE_ATTRIBUTE_UNCACHEABLE | EFI_RESOURCE_ATTRIBUTE_WRITE_COMBINEABLE,
          Regions[Index].Base,
          Regions[Index].Size
          );
        BuildMemoryAllocationHob (Regions[Index].Base, Regions[Index].Size, EfiReservedMemoryType);
        break;
      case ShibaMmio:
        BuildResourceDescriptorHob (EFI_RESOURCE_MEMORY_MAPPED_IO, MMIO_ATTRIBUTES, Regions[Index].Base, Regions[Index].Size);
        break;
      case ShibaFirmware:
        break;    // executed in place, not handed to the OS
    }
  }

  ArmPlatformGetVirtualMemoryMap (&MemoryTable);
  Status = ArmConfigureMmu (MemoryTable, &TranslationTableBase, &TranslationTableSize);
  if (RETURN_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Shiba: ArmConfigureMmu failed: %r\n", Status));
  }

  if (FeaturePcdGet (PcdPrePiProduceMemoryTypeInformationHob)) {
    BuildMemoryTypeInformationHob ();
  }

  return EFI_SUCCESS;
}

/** @file
  Common ACPI header values for the Pixel 8 tables.
  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#ifndef SHIBA_ACPI_H_
#define SHIBA_ACPI_H_

#include <IndustryStandard/Acpi63.h>
#include <AcpiHelperMacros.h>

#define EFI_ACPI_OEM_ID            {'G','O','O','G','L','E'}
#define EFI_ACPI_OEM_TABLE_ID      SIGNATURE_64 ('S','H','I','B','A',' ',' ',' ')
#define EFI_ACPI_OEM_REVISION      0x00000001
#define EFI_ACPI_CREATOR_ID        SIGNATURE_32 ('P','8','W','O')
#define EFI_ACPI_CREATOR_REVISION  0x00000001

#define SHIBA_ACPI_HEADER(Signature, Type, Revision)  {                                         \
    Signature, sizeof (Type), Revision, 0, EFI_ACPI_OEM_ID, EFI_ACPI_OEM_TABLE_ID,             \
    EFI_ACPI_OEM_REVISION, EFI_ACPI_CREATOR_ID, EFI_ACPI_CREATOR_REVISION                      \
  }

//
// CPUs started by Windows through PSCI CPU_ON. Bring-up: the boot core only (the 2026-11-02 notes say gs101
// needed extra PMU writes before CPU_ON upstream; to check before enabling the other 8).
//
#ifndef SHIBA_ACPI_CPUS
#define SHIBA_ACPI_CPUS  9
#endif

#endif

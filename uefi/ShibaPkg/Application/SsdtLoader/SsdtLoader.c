/** @file
  QEMU helper (never on the phone): installs an SSDT declaring the Pixel 8 UFS device (\\_SB.UFS0, GOOG8001 /
  CC_010901), then starts the real Windows Boot Manager (\\EFI\\Microsoft\\Boot\\bootmgfw.orig.efi), so that
  Windows installs storufs for that device while its image runs in QEMU.
  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#include <Uefi.h>
#include <Library/DevicePathLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiLib.h>
#include <Protocol/AcpiTable.h>
#include <Protocol/LoadedImage.h>

STATIC UINT8  mSsdt[] = { 0x53,0x53,0x44,0x54,0x63,0x00,0x00,0x00,0x02,0x28,0x47,0x4f,0x4f,0x47,0x4c,0x45,0x53,0x48,0x49,0x42,0x41,0x55,0x46,0x53,0x01,0x00,0x00,0x00,0x49,0x4e,0x54,0x4c,0x12,0x12,0x25,0x20,0x10,0x3e,0x5c,0x5f,0x53,0x42,0x5f,0x5b,0x82,0x36,0x55,0x46,0x53,0x30,0x08,0x5f,0x48,0x49,0x44,0x0d,0x47,0x4f,0x4f,0x47,0x38,0x30,0x30,0x31,0x00,0x08,0x5f,0x43,0x49,0x44,0x0d,0x43,0x43,0x5f,0x30,0x31,0x30,0x39,0x30,0x31,0x00,0x08,0x5f,0x55,0x49,0x44,0x00,0x08,0x5f,0x43,0x4c,0x53,0x12,0x06,0x03,0x01,0x0a,0x09,0x01 };

EFI_STATUS
EFIAPI
SsdtLoaderEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_ACPI_TABLE_PROTOCOL    *Acpi;
  EFI_LOADED_IMAGE_PROTOCOL  *Self;
  EFI_DEVICE_PATH_PROTOCOL   *Path;
  EFI_HANDLE                 Image;
  UINTN                      Key;
  EFI_STATUS                 Status;

  Status = gBS->LocateProtocol (&gEfiAcpiTableProtocolGuid, NULL, (VOID **)&Acpi);
  if (!EFI_ERROR (Status)) {
    Status = Acpi->InstallAcpiTable (Acpi, mSsdt, sizeof (mSsdt), &Key);
  }
  Print (L"SsdtLoader: UFS0 SSDT %r\n", Status);

  gBS->HandleProtocol (ImageHandle, &gEfiLoadedImageProtocolGuid, (VOID **)&Self);
  Path   = FileDevicePath (Self->DeviceHandle, L"\\EFI\\Microsoft\\Boot\\bootmgfw.orig.efi");
  Status = gBS->LoadImage (FALSE, ImageHandle, Path, NULL, 0, &Image);
  if (!EFI_ERROR (Status)) {
    Status = gBS->StartImage (Image, NULL, NULL);
  }
  Print (L"SsdtLoader: boot manager %r\n", Status);
  return Status;
}

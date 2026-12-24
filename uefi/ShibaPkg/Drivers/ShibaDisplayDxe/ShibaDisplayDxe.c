/** @file
  GOP over the framebuffer ABL leaves on the panel (0xfac00000, 1080x2400, B,G,R,X bytes).

  The DECON0 of ABL works in software-trigger command mode: the panel only shows a new frame when someone
  triggers it. Switching it to the panel's TE (hardware trigger) makes it re-send the framebuffer at 60 Hz by
  itself (probe/dpu phase 2: FRAME_COUNT 5 -> 35 in 500 ms), so this GOP, and Windows' basic display driver
  on top of it, need no further display code.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#include <Uefi.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/FrameBufferBltLib.h>
#include <Library/IoLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Protocol/DevicePath.h>
#include <Protocol/GraphicsOutput.h>
#include <Shiba.h>

#pragma pack (1)
typedef struct {
  VENDOR_DEVICE_PATH          Vendor;
  EFI_DEVICE_PATH_PROTOCOL    End;
} SHIBA_DISPLAY_DEVICE_PATH;
#pragma pack ()

STATIC SHIBA_DISPLAY_DEVICE_PATH  mDevicePath = {
  {
    { HARDWARE_DEVICE_PATH, HW_VENDOR_DP, { sizeof (VENDOR_DEVICE_PATH), 0 } },
    { 0x5d1b6c0e, 0x3a0a, 0x4f1e, { 0x9a, 0x52, 0x8b, 0x5f, 0x3c, 0x1e, 0x7a, 0x10 } }
  },
  { END_DEVICE_PATH_TYPE, END_ENTIRE_DEVICE_PATH_SUBTYPE, { sizeof (EFI_DEVICE_PATH_PROTOCOL), 0 } }
};

STATIC EFI_GRAPHICS_OUTPUT_MODE_INFORMATION  mInfo;
STATIC EFI_GRAPHICS_OUTPUT_PROTOCOL_MODE     mMode;
STATIC EFI_GRAPHICS_OUTPUT_PROTOCOL          mGop;
STATIC FRAME_BUFFER_CONFIGURE                *mBltConfig;
STATIC UINTN                                 mBltConfigSize;

STATIC
EFI_STATUS
EFIAPI
ShibaGopQueryMode (
  IN  EFI_GRAPHICS_OUTPUT_PROTOCOL          *This,
  IN  UINT32                                ModeNumber,
  OUT UINTN                                 *SizeOfInfo,
  OUT EFI_GRAPHICS_OUTPUT_MODE_INFORMATION  **Info
  )
{
  if ((SizeOfInfo == NULL) || (Info == NULL) || (ModeNumber != 0)) {
    return EFI_INVALID_PARAMETER;
  }

  *Info = AllocateCopyPool (sizeof (mInfo), &mInfo);
  if (*Info == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  *SizeOfInfo = sizeof (mInfo);
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
ShibaGopSetMode (
  IN EFI_GRAPHICS_OUTPUT_PROTOCOL  *This,
  IN UINT32                        ModeNumber
  )
{
  if (ModeNumber != 0) {
    return EFI_UNSUPPORTED;
  }

  ZeroMem ((VOID *)(UINTN)SHIBA_FB_BASE, mMode.FrameBufferSize);
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
ShibaGopBlt (
  IN     EFI_GRAPHICS_OUTPUT_PROTOCOL       *This,
  IN OUT EFI_GRAPHICS_OUTPUT_BLT_PIXEL      *BltBuffer  OPTIONAL,
  IN     EFI_GRAPHICS_OUTPUT_BLT_OPERATION  BltOperation,
  IN     UINTN                              SourceX,
  IN     UINTN                              SourceY,
  IN     UINTN                              DestinationX,
  IN     UINTN                              DestinationY,
  IN     UINTN                              Width,
  IN     UINTN                              Height,
  IN     UINTN                              Delta  OPTIONAL
  )
{
  return FrameBufferBlt (mBltConfig, BltBuffer, BltOperation, SourceX, SourceY, DestinationX, DestinationY,
           Width, Height, Delta);
}

/** Switch DECON0 to the panel's TE trigger so it keeps refreshing from the framebuffer on its own. */
STATIC
VOID
ShibaDeconTeTrigger (
  VOID
  )
{
  UINT32  Before;

  Before = MmioRead32 (SHIBA_DECON0_BASE + DECON_FRAME_COUNT);
  MmioAndThenOr32 (SHIBA_DECON0_BASE + DECON_TRIG_CON, ~DECON_TRIG_HW_MASK, DECON_TRIG_HW_EN);
  MmioOr32 (SHIBA_DECON0_BASE + DECON_SHD_REG_UP_REQ, DECON_SHD_UP_GLOBAL | DECON_SHD_UP_CMP | DECON_SHD_UP_WINS);
  MicroSecondDelay (50000);
  DEBUG ((
    DEBUG_INFO,
    "ShibaDisplay: TRIG_CON 0x%x, frames %u -> %u in 50 ms\n",
    MmioRead32 (SHIBA_DECON0_BASE + DECON_TRIG_CON),
    Before,
    MmioRead32 (SHIBA_DECON0_BASE + DECON_FRAME_COUNT)
    ));
}

/** Marks in the log the moment the OS loader leaves the UEFI. */
STATIC
VOID
EFIAPI
OnExitBootServices (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  DEBUG ((DEBUG_INFO, "ShibaDisplay: ExitBootServices (OS loader takes over)\n"));
}

EFI_STATUS
EFIAPI
ShibaDisplayDxeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS  Status;
  EFI_HANDLE  Handle;

  mInfo.Version              = 0;
  mInfo.HorizontalResolution = SHIBA_FB_WIDTH;
  mInfo.VerticalResolution   = SHIBA_FB_HEIGHT;
  mInfo.PixelFormat          = PixelBlueGreenRedReserved8BitPerColor;
  mInfo.PixelsPerScanLine    = SHIBA_FB_WIDTH;

  mMode.MaxMode         = 1;
  mMode.Mode            = 0;
  mMode.Info            = &mInfo;
  mMode.SizeOfInfo      = sizeof (mInfo);
  mMode.FrameBufferBase = SHIBA_FB_BASE;
  mMode.FrameBufferSize = SHIBA_FB_WIDTH * SHIBA_FB_HEIGHT * 4;

  mGop.QueryMode = ShibaGopQueryMode;
  mGop.SetMode   = ShibaGopSetMode;
  mGop.Blt       = ShibaGopBlt;
  mGop.Mode      = &mMode;

  mBltConfigSize = 0;
  Status         = FrameBufferBltConfigure ((VOID *)(UINTN)SHIBA_FB_BASE, &mInfo, NULL, &mBltConfigSize);
  if (Status != RETURN_BUFFER_TOO_SMALL) {
    return EFI_DEVICE_ERROR;
  }

  mBltConfig = AllocatePool (mBltConfigSize);
  if (mBltConfig == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  Status = FrameBufferBltConfigure ((VOID *)(UINTN)SHIBA_FB_BASE, &mInfo, mBltConfig, &mBltConfigSize);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  ShibaDeconTeTrigger ();
  {
    EFI_EVENT  Ebs;
    gBS->CreateEvent (EVT_SIGNAL_EXIT_BOOT_SERVICES, TPL_NOTIFY, OnExitBootServices, NULL, &Ebs);
  }

  Handle = NULL;
  Status = gBS->InstallMultipleProtocolInterfaces (
                  &Handle,
                  &gEfiGraphicsOutputProtocolGuid,
                  &mGop,
                  &gEfiDevicePathProtocolGuid,
                  &mDevicePath,
                  NULL
                  );
  DEBUG ((DEBUG_INFO, "ShibaDisplay: GOP 1080x2400 at 0x%lx: %r\n", SHIBA_FB_BASE, Status));
  return Status;
}

/** @file
  Boot manager hooks for the Pixel 8: the GOP is the console; no input device yet.
  With PcdShibaAutoResetSeconds the phone resets after reaching BDS, so Linux comes back and shows the log
  (bring-up builds).

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#include <Uefi.h>
#include <Library/ArmHvcLib.h>
#include <Library/ArmLib.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/DevicePathLib.h>
#include <Library/IoLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/PcdLib.h>
#include <Library/PlatformBootManagerLib.h>
#include <Library/UefiBootManagerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiLib.h>
#include <Library/UefiRuntimeServicesTableLib.h>
#include <Protocol/BlockIo.h>
#include <Protocol/GraphicsOutput.h>
#include <Protocol/PartitionInfo.h>
#include <Protocol/SimpleFileSystem.h>
#include <Protocol/LoadedImage.h>
#include <Guid/FileInfo.h>
#include <Guid/EventGroup.h>
#include <Guid/GlobalVariable.h>

STATIC
VOID
AddGopToConsoleVariables (
  VOID
  )
{
  EFI_STATUS                Status;
  EFI_HANDLE                *Handles;
  UINTN                     Count;
  UINTN                     Index;
  EFI_DEVICE_PATH_PROTOCOL  *DevicePath;

  Status = gBS->LocateHandleBuffer (ByProtocol, &gEfiGraphicsOutputProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Shiba BDS: no GOP: %r\n", Status));
    return;
  }

  for (Index = 0; Index < Count; Index++) {
    DevicePath = DevicePathFromHandle (Handles[Index]);
    if (DevicePath != NULL) {
      EfiBootManagerUpdateConsoleVariable (ConOut, DevicePath, NULL);
      EfiBootManagerUpdateConsoleVariable (ErrOut, DevicePath, NULL);
    }
  }

  FreePool (Handles);
}

VOID
EFIAPI
PlatformBootManagerBeforeConsole (
  VOID
  )
{
  AddGopToConsoleVariables ();
  // Without EndOfDxe, SecurityStubDxe defers every third-party image (Windows Boot Manager included).
  EfiEventGroupSignal (&gEfiEndOfDxeEventGroupGuid);
}

STATIC
VOID
AutoReset (
  VOID
  )
{
  UINT32  Seconds;

  Seconds = PcdGet32 (PcdShibaAutoResetSeconds);
  if (Seconds == 0) {
    return;
  }

  Print (L"Reset in %u s (bring-up build)\n", Seconds);
  DEBUG ((DEBUG_INFO, "Shiba BDS: reset in %u s\n", Seconds));
  gBS->Stall ((UINTN)Seconds * 1000000);
  DEBUG ((DEBUG_INFO, "Shiba BDS: reset now\n"));
  gRT->ResetSystem (EfiResetCold, EFI_SUCCESS, 0, NULL);
}

/** Lists every block device (UFS LUNs and their GPT partitions) in the log and on screen. Read-only. */
STATIC
VOID
LogBlockDevices (
  VOID
  )
{
  EFI_STATUS                   Status;
  EFI_HANDLE                   *Handles;
  UINTN                        Count;
  UINTN                        Index;
  EFI_BLOCK_IO_PROTOCOL        *BlockIo;
  EFI_PARTITION_INFO_PROTOCOL  *PartInfo;
  CHAR16                       *Text;
  UINT64                       MiB;

  Status = gBS->LocateHandleBuffer (ByProtocol, &gEfiBlockIoProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_INFO, "Shiba BDS: no block device: %r\n", Status));
    for (Index = 0; Index < 0x100; Index += 16) {      // UFS controller state for the log (UFSHCI registers)
      DEBUG ((
        DEBUG_INFO,
        "  ufs %03x: %08x %08x %08x %08x\n",
        Index,
        MmioRead32 (0x13200000 + Index),
        MmioRead32 (0x13200000 + Index + 4),
        MmioRead32 (0x13200000 + Index + 8),
        MmioRead32 (0x13200000 + Index + 12)
        ));
    }

    Print (L"  No block device\n");
    return;
  }

  DEBUG ((DEBUG_INFO, "Shiba BDS: %u block devices\n", Count));
  Print (L"  %u block devices\n", Count);
  for (Index = 0; Index < Count; Index++) {
    if (EFI_ERROR (gBS->HandleProtocol (Handles[Index], &gEfiBlockIoProtocolGuid, (VOID **)&BlockIo))) {
      continue;
    }

    MiB  = MultU64x32 (BlockIo->Media->LastBlock + 1, BlockIo->Media->BlockSize) >> 20;
    Text = ConvertDevicePathToText (DevicePathFromHandle (Handles[Index]), TRUE, TRUE);
    if (!EFI_ERROR (gBS->HandleProtocol (Handles[Index], &gEfiPartitionInfoProtocolGuid, (VOID **)&PartInfo)) &&
        (PartInfo->Type == PARTITION_TYPE_GPT))
    {
#ifdef SHIBA_READ_TEST
      if (StrCmp (PartInfo->Info.Gpt.PartitionName, L"boot_a") == 0) {   // 8 MB in one read: large PRDT entries
        VOID    *Buf = AllocatePages (2048);
        UINT32  Crc  = 0;
        if ((Buf != NULL) && !EFI_ERROR (BlockIo->ReadBlocks (BlockIo, BlockIo->Media->MediaId, 0, SIZE_8MB, Buf))) {
          gBS->CalculateCrc32 (Buf, SIZE_8MB, &Crc);
        }
        DEBUG ((DEBUG_INFO, "read-test boot_a 8 MB crc32 %08x\n", Crc));
      }
#endif
      DEBUG ((DEBUG_INFO, "  part %s %lu MiB [%s]\n", PartInfo->Info.Gpt.PartitionName, MiB, Text));
    } else if (!BlockIo->Media->LogicalPartition) {
      DEBUG ((DEBUG_INFO, "  disk %lu MiB, block %u [%s]\n", MiB, BlockIo->Media->BlockSize, Text));
      Print (L"  disk %lu MiB [%s]\n", MiB, Text);
    }

    if (Text != NULL) {
      FreePool (Text);
    }
  }

  FreePool (Handles);
}

/** Marks the booted A/B slot "successful" in devinfo, as Android's boot-control HAL does after every boot (replaces
    de/tools/p8-slot-ok and win/tools/slot-ok.sh, which needed Linux). Without it ABL spends one retry per boot and
    stops in fastboot at 0; a flash of boot_a or `fastboot set_active` clears the flag.
    devinfo (partition "devinfo", UFS LUN 3; layout from the 2026-11-02 backup and the ABL log): magic "DEVI" at 0,
    slot a data at 0x30, slot b at 0x34; byte 0 retries left, byte 1 flags (1 unbootable, 2 successful, 4 active,
    8 fastboot_ok). ABL started this UEFI from the active slot, so the slot is the one with the active flag; only its
    flags byte changes, only when the successful bit is missing, and the block is read back to check. */
STATIC
VOID
MarkSlotSuccessful (
  VOID
  )
{
  EFI_STATUS                   Status;
  EFI_HANDLE                   *Handles;
  UINTN                        Count;
  UINTN                        Index;
  EFI_BLOCK_IO_PROTOCOL        *BlockIo;
  EFI_PARTITION_INFO_PROTOCOL  *PartInfo;
  UINT8                        *Buf;
  UINT8                        *Check;
  UINTN                        Size;
  UINTN                        Pages;
  UINTN                        Off;
  UINT8                        FlagsA;
  UINT8                        FlagsB;

  Status = gBS->LocateHandleBuffer (ByProtocol, &gEfiPartitionInfoProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR (Status)) {
    return;
  }

  BlockIo = NULL;
  for (Index = 0; Index < Count; Index++) {
    if (!EFI_ERROR (gBS->HandleProtocol (Handles[Index], &gEfiPartitionInfoProtocolGuid, (VOID **)&PartInfo)) &&
        (PartInfo->Type == PARTITION_TYPE_GPT) &&
        (StrCmp (PartInfo->Info.Gpt.PartitionName, L"devinfo") == 0) &&
        !EFI_ERROR (gBS->HandleProtocol (Handles[Index], &gEfiBlockIoProtocolGuid, (VOID **)&BlockIo)))
    {
      break;
    }

    BlockIo = NULL;
  }

  FreePool (Handles);
  if ((BlockIo == NULL) || BlockIo->Media->ReadOnly || (BlockIo->Media->BlockSize < 0x40)) {
    DEBUG ((DEBUG_INFO, "Shiba BDS: slot: no writable devinfo partition\n"));
    return;
  }

  Size  = BlockIo->Media->BlockSize;
  Pages = EFI_SIZE_TO_PAGES (Size);
  Buf   = AllocatePages (2 * Pages);
  if (Buf == NULL) {
    return;
  }

  Check  = Buf + EFI_PAGES_TO_SIZE (Pages);
  Status = BlockIo->ReadBlocks (BlockIo, BlockIo->Media->MediaId, 0, Size, Buf);
  if (EFI_ERROR (Status) || (CompareMem (Buf, "DEVI", 4) != 0)) {
    DEBUG ((DEBUG_INFO, "Shiba BDS: slot: devinfo read %r, magic %02x%02x%02x%02x, not touching it\n", Status, Buf[0], Buf[1], Buf[2], Buf[3]));
    FreePages (Buf, 2 * Pages);
    return;
  }

  FlagsA = Buf[0x31];
  FlagsB = Buf[0x35];
  DEBUG ((DEBUG_INFO, "Shiba BDS: slot a %02x %02x, slot b %02x %02x\n", Buf[0x30], FlagsA, Buf[0x34], FlagsB));
  if (((FlagsA ^ FlagsB) & 4) == 0) {
    DEBUG ((DEBUG_INFO, "Shiba BDS: slot: not exactly one active slot, not touching it\n"));
  } else {
    Off = (FlagsA & 4) ? 0x30 : 0x34;
    if (Buf[Off + 1] & 2) {
      DEBUG ((DEBUG_INFO, "Shiba BDS: slot %c already successful\n", Off == 0x30 ? 'a' : 'b'));
    } else if (Buf[Off + 1] & 1) {
      DEBUG ((DEBUG_INFO, "Shiba BDS: slot %c unbootable, not touching it\n", Off == 0x30 ? 'a' : 'b'));
    } else {
      Buf[Off + 1] |= 2;
      Status = BlockIo->WriteBlocks (BlockIo, BlockIo->Media->MediaId, 0, Size, Buf);
      if (!EFI_ERROR (Status)) {
        Status = BlockIo->FlushBlocks (BlockIo);
      }

      if (!EFI_ERROR (Status)) {
        Status = BlockIo->ReadBlocks (BlockIo, BlockIo->Media->MediaId, 0, Size, Check);
      }

      DEBUG ((
        DEBUG_INFO,
        "Shiba BDS: slot %c marked successful: %r, read back %02x, block %a\n",
        Off == 0x30 ? 'a' : 'b',
        Status,
        Check[Off + 1],
        CompareMem (Buf, Check, Size) == 0 ? "identical" : "DIFFERENT"
        ));
      Print (L"  Slot %c marked successful (%r)\n", Off == 0x30 ? 'a' : 'b', Status);
    }
  }

  FreePages (Buf, 2 * Pages);
}

#ifdef SHIBA_STORUFS_SIM
/** Experiment: what Windows' storufs does on a controller our UEFI brought up (HCE off/on, DME_LINKSTARTUP,
    no vendor calibration). Logs whether the link comes back. */
STATIC
VOID
SimulateStorufs (
  VOID
  )
{
  UINTN   Base = 0x13200000;
  UINTN   Try;
  UINTN   Wait;

  DEBUG ((DEBUG_INFO, "storufs-sim: before HCS %x HCE %x\n", MmioRead32 (Base + 0x30), MmioRead32 (Base + 0x34)));
  MmioWrite32 (Base + 0x34, 0);
  for (Wait = 0; Wait < 1000 && (MmioRead32 (Base + 0x34) & 1); Wait++) {
    gBS->Stall (10);
  }

  MmioWrite32 (Base + 0x34, 1);
  for (Wait = 0; Wait < 1000 && !(MmioRead32 (Base + 0x34) & 1); Wait++) {
    gBS->Stall (10);
  }

  for (Wait = 0; Wait < 1000 && !(MmioRead32 (Base + 0x30) & 8); Wait++) {
    gBS->Stall (10);
  }

  for (Try = 0; Try < 3; Try++) {
    MmioWrite32 (Base + 0x20, MmioRead32 (Base + 0x20));
    MmioWrite32 (Base + 0x94, 0);
    MmioWrite32 (Base + 0x98, 0);
    MmioWrite32 (Base + 0x9C, 0);
    MmioWrite32 (Base + 0x90, 0x16);
    for (Wait = 0; Wait < 100000 && !(MmioRead32 (Base + 0x20) & BIT10); Wait++) {
      gBS->Stall (1);
    }

    DEBUG ((
      DEBUG_INFO,
      "storufs-sim: linkstartup %u IS %x HCS %x ARG2 %x UECPA %x\n",
      Try,
      MmioRead32 (Base + 0x20),
      MmioRead32 (Base + 0x30),
      MmioRead32 (Base + 0x98),
      MmioRead32 (Base + 0x38)
      ));
    if (((MmioRead32 (Base + 0x98) & 0xFF) == 0) && (MmioRead32 (Base + 0x30) & 1)) {
      break;
    }
  }
}
#endif

/**
  "Windows failsafe mode" or "Recovery mode" chosen in the monitor's boot menu (win/monitor/menu.c; HVC 0xC6000004
  returns the choice in x1: 1 failsafe, 2 recovery). Windows' boot manager then starts with the load options in
  \EFI\P8\failsafe.opt or \EFI\P8\recovery.opt, which win/tools/p8failsafe/p8-failsafe.ps1 writes from Windows:
  BCDOBJECT= a second boot manager object whose only entry is Windows with safeboot, or the Windows Recovery
  Environment. Without that file (Windows never set it up) the normal boot goes on.
**/
#if !SHIBA_HAKIOS
STATIC
VOID
BootFailsafeIfAsked (
  VOID
  )
{
  ARM_HVC_ARGS                     Args;
  EFI_STATUS                       Status;
  EFI_HANDLE                       *Handles;
  UINTN                            Count;
  UINTN                            Index;
  EFI_SIMPLE_FILE_SYSTEM_PROTOCOL  *Fs;
  EFI_FILE_PROTOCOL                *Root;
  EFI_FILE_PROTOCOL                *File;
  EFI_FILE_PROTOCOL                *Mgr;
  UINT8                            Opt[512];
  UINTN                            Size;
  CONST CHAR16                     *OptFile;
  CONST CHAR16                     *What;
  EFI_DEVICE_PATH_PROTOCOL         *Path;
  EFI_BOOT_MANAGER_LOAD_OPTION     Option;

  if (ArmReadCurrentEL () != AARCH64_EL1) {
    return;                                       // no monitor, no boot menu
  }

  ZeroMem (&Args, sizeof Args);
  Args.Arg0 = 0xC6000004;
  ArmCallHvc (&Args);
  DEBUG ((DEBUG_INFO, "Shiba BDS: boot menu choice %lx %lx\n", (UINT64)Args.Arg0, (UINT64)Args.Arg1));
  if ((Args.Arg0 != 0) || ((Args.Arg1 != 1) && (Args.Arg1 != 2))) {
    return;
  }

  OptFile = Args.Arg1 == 1 ? L"\\EFI\\P8\\failsafe.opt" : L"\\EFI\\P8\\recovery.opt";
  What    = Args.Arg1 == 1 ? L"failsafe mode" : L"recovery mode";

  Status = gBS->LocateHandleBuffer (ByProtocol, &gEfiSimpleFileSystemProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR (Status)) {
    return;
  }

  for (Index = 0; Index < Count; Index++) {
    if (EFI_ERROR (gBS->HandleProtocol (Handles[Index], &gEfiSimpleFileSystemProtocolGuid, (VOID **)&Fs)) ||
        EFI_ERROR (Fs->OpenVolume (Fs, &Root)))
    {
      continue;
    }

    Size = 0;
    if (!EFI_ERROR (Root->Open (Root, &File, (CHAR16 *)OptFile, EFI_FILE_MODE_READ, 0))) {
      Size   = sizeof Opt;
      Status = File->Read (File, &Size, Opt);
      File->Close (File);
      if (EFI_ERROR (Status) || (Size == sizeof Opt)) {
        Size = 0;
      }
    }

    if ((Size != 0) && !EFI_ERROR (Root->Open (Root, &Mgr, L"\\EFI\\Microsoft\\Boot\\bootmgfw.efi", EFI_FILE_MODE_READ, 0))) {
      Mgr->Close (Mgr);
      Root->Close (Root);
      Path = FileDevicePath (Handles[Index], L"\\EFI\\Microsoft\\Boot\\bootmgfw.efi");
      if (Path == NULL) {
        break;
      }

      Status = EfiBootManagerInitializeLoadOption (
                 &Option,
                 LoadOptionNumberUnassigned,
                 LoadOptionTypeBoot,
                 LOAD_OPTION_ACTIVE,
                 Args.Arg1 == 1 ? L"Windows Boot Manager (failsafe mode)" : L"Windows Boot Manager (recovery mode)",
                 Path,
                 Opt,
                 (UINT32)Size
                 );
      FreePool (Path);
      if (EFI_ERROR (Status)) {
        break;
      }

      Print (L"  Starting Windows in %s\n", What);
      DEBUG ((DEBUG_INFO, "Shiba BDS: %s, %u bytes of load options\n", What, (UINT32)Size));
      EfiBootManagerBoot (&Option);
      DEBUG ((DEBUG_ERROR, "Shiba BDS: %s boot returned %r\n", What, Option.Status));
      EfiBootManagerFreeLoadOption (&Option);
      break;
    }

    Root->Close (Root);
  }

  if (Index == Count) {
    Print (L"  Windows %s is not set up: start Windows normally once\n", What);
    DEBUG ((DEBUG_ERROR, "Shiba BDS: no %s\n", OptFile));
  }

  FreePool (Handles);
}
#endif

#if SHIBA_HAKIOS
//
// HakiOS: start the loader the FV carries (ShibaPkg.fdf, FILE APPLICATION 6E2C1A3B-...). It finds the XNUP payload
// the boot shim copied to SHIBA_HAKIOS_PAYLOAD_BASE, exits boot services and starts XNU; it does not come back
// unless it fails.
//
STATIC CONST EFI_GUID  mHakiosLoaderFile = {
  0x6E2C1A3B, 0x5D4F, 0x4B8A, { 0x9C, 0x71, 0x48, 0x41, 0x4B, 0x49, 0x4F, 0x53 }
};

STATIC
VOID
StartHakiosLoader (
  VOID
  )
{
  EFI_STATUS                         Status;
  EFI_LOADED_IMAGE_PROTOCOL          *Self;
  MEDIA_FW_VOL_FILEPATH_DEVICE_PATH  Node;
  EFI_DEVICE_PATH_PROTOCOL           *Path;
  EFI_HANDLE                         Image;

  Status = gBS->HandleProtocol (gImageHandle, &gEfiLoadedImageProtocolGuid, (VOID **)&Self);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Shiba BDS: HakiOS: no loaded image of BDS: %r\n", Status));
    return;
  }

  EfiInitializeFwVolDevicepathNode (&Node, &mHakiosLoaderFile);
  Path = AppendDevicePathNode (DevicePathFromHandle (Self->DeviceHandle), (EFI_DEVICE_PATH_PROTOCOL *)&Node);
  if (Path == NULL) {
    return;
  }

  Print (L"  Starting HakiOS loader\n");
  DEBUG ((DEBUG_INFO, "Shiba BDS: HakiOS: loading the loader\n"));
  Status = gBS->LoadImage (TRUE, gImageHandle, Path, NULL, 0, &Image);
  FreePool (Path);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Shiba BDS: HakiOS: LoadImage %r\n", Status));
    Print (L"  HakiOS loader: LoadImage %r\n", Status);
    return;
  }

  // as EfiBootManagerBoot does for an OS loader: ShibaUfsHcDxe switches the link from PWM to HS-G4 rate B on
  // ReadyToBoot (UfsGoFast); without it the loader reads the system image at about 0.5 MB/s
  EfiSignalEventReadyToBoot ();
  gBS->SetWatchdogTimer (0, 0, 0, NULL);
  Status = gBS->StartImage (Image, NULL, NULL);
  DEBUG ((DEBUG_ERROR, "Shiba BDS: HakiOS: loader returned %r\n", Status));
  Print (L"  HakiOS loader returned %r\n", Status);
}

#endif

VOID
EFIAPI
PlatformBootManagerAfterConsole (
  VOID
  )
{
  EFI_GRAPHICS_OUTPUT_PROTOCOL  *Gop;

  Print (L"\n  Pixel 8 (shiba) UEFI - Tensor G3\n\n");
  if (!EFI_ERROR (gBS->LocateProtocol (&gEfiGraphicsOutputProtocolGuid, NULL, (VOID **)&Gop))) {
    Print (L"  Display %ux%u, framebuffer 0x%lx\n", Gop->Mode->Info->HorizontalResolution,
      Gop->Mode->Info->VerticalResolution, Gop->Mode->FrameBufferBase);
  }

  DEBUG ((DEBUG_INFO, "Shiba BDS: console up, connecting all\n"));
  EfiBootManagerConnectAll ();
  EfiBootManagerRefreshAllBootOption ();
  LogBlockDevices ();
  MarkSlotSuccessful ();
#ifdef SHIBA_STORUFS_SIM
  SimulateStorufs ();
#endif
#if SHIBA_HAKIOS
  StartHakiosLoader ();                           // (no monitor under it: no HVC may be made)
#else
  BootFailsafeIfAsked ();
#endif
  DEBUG ((DEBUG_INFO, "Shiba BDS: after console done\n"));
}

VOID
EFIAPI
PlatformBootManagerWaitCallback (
  UINT16  TimeoutRemain
  )
{
}

VOID
EFIAPI
PlatformBootManagerUnableToBoot (
  VOID
  )
{
  DEBUG ((DEBUG_INFO, "Shiba BDS: no boot option\n"));
  Print (L"  No bootable device yet.\n");
  AutoReset ();
  CpuDeadLoop ();
}

/** @file
  ShibaSmbiosDxe: SMBIOS tables for Windows (firmware, system, board, chassis, processor, memory, boot status).

  Without them Windows and its apps see no installed memory (Geekbench 6: "Memory 0.00 B", WMI
  Win32_PhysicalMemory empty, GetPhysicallyInstalledSystemMemory fails) and no processor name.

  Every value comes from the phone at boot or from measured data, nothing is guessed:
  - Memory size and address ranges: the device tree ABL passes at 0x8A000000 (ShibaConfigDxe), its
    device_type = "memory" nodes (shiba: 0x80000000, 0x880000000, 0x900000000, 0x980000000, 2 GiB each).
  - Memory maker and type: ABL's bootconfig, appended to the initrd (DT /chosen linux,initrd-end, trailer
    "#BOOTCONFIG\n"), key androidboot.hardware.ddr = "8GiB", "Micron", "LPDDR5", "ff07" (hwinfo/live/bootconfig.txt).
  - Board name and revision: bootconfig androidboot.hardware ("shiba") and androidboot.revision ("MP1.0");
    SKU: DT /chosen/config sku. The serial numbers are left out on purpose (apps upload SMBIOS strings).
  - Memory speed: the MIF's top level in ACPM's fvmap, 3744 MHz (docs/WINDOWS.md "All 9 cores, clocks"), double
    data rate -> 7488 MT/s.
  - Processor speeds: the X3's fvmap top 3015 MHz (maximum) and its DT exynos-acme max-freq 2914 MHz (the _CPC
    nominal, win/pep/p8pep.c); 9 cores (MADT); processor ID = MIDR_EL1 of the boot core (SMBIOS 3.4 layout without
    SoC ID).
  Nothing here is logged except the memory size, maker and type.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#include <Uefi.h>
#include <IndustryStandard/SmBios.h>
#include <Protocol/Smbios.h>
#include <Library/ArmLib.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/UefiBootServicesTableLib.h>

#define ABL_DTB       0x8A000000UL
#define MAX_RANGES    8
#define CPU_MAX_MHZ   3015      // X3 fvmap top (p8pep highest)
#define CPU_NOM_MHZ   2914      // X3 DT max-freq (p8pep nominal)
#define CPU_CORES     9
#define MIF_TOP_MHZ   3744      // MIF fvmap top
#define FD_SIZE       0x700000  // PcdFdSize
#define BC_SCAN_LO    0x80000000UL  // ShibaPlatformLib: 80000000-8affffff is RAM holding ABL's boot image and DTB
#define BC_SCAN_HI    0x8B000000UL

STATIC EFI_SMBIOS_PROTOCOL  *mSmbios;

// Device tree facts (ScanDtb).
STATIC UINT64  mBase[MAX_RANGES], mSize[MAX_RANGES], mInitrdEnd;
STATIC UINTN   mNR;

STATIC UINT32
Be32 (CONST UINT8 *P)
{
  return ((UINT32)P[0] << 24) | ((UINT32)P[1] << 16) | ((UINT32)P[2] << 8) | P[3];
}

// Bootconfig values (NUL-terminated copies), empty when missing.
STATIC CHAR8  mDdrSize[16], mDdrMaker[32], mDdrType[16], mHw[32], mRev[32], mSku[32];

/* Adds one record: the formatted part (Size bytes, Hdr.Length set here) followed by its strings. */
STATIC EFI_SMBIOS_HANDLE
AddRecord (
  VOID         *Rec,
  UINTN        Size,
  CONST CHAR8  **Str,
  UINTN        NStr
  )
{
  UINTN              Total = Size + 1, I, L;
  UINT8              *Buf, *P;
  EFI_SMBIOS_HANDLE  H = SMBIOS_HANDLE_PI_RESERVED;
  EFI_STATUS         St;

  for (I = 0; I < NStr; I++) {
    Total += AsciiStrLen (Str[I]) + 1;
  }

  if (NStr == 0) {
    Total++;
  }

  Buf = AllocateZeroPool (Total);
  if (Buf == NULL) {
    return 0xFFFF;
  }

  CopyMem (Buf, Rec, Size);
  ((SMBIOS_STRUCTURE *)Buf)->Length = (UINT8)Size;
  P                                 = Buf + Size;
  for (I = 0; I < NStr; I++) {
    L = AsciiStrLen (Str[I]);
    CopyMem (P, Str[I], L);
    P += L + 1;
  }

  St = mSmbios->Add (mSmbios, NULL, &H, (EFI_SMBIOS_TABLE_HEADER *)Buf);
  FreePool (Buf);
  if (EFI_ERROR (St)) {
    DEBUG ((DEBUG_ERROR, "ShibaSmbiosDxe: type %d not added (%r)\n", ((SMBIOS_STRUCTURE *)Rec)->Type, St));
    return 0xFFFF;
  }

  return H;
}

/* String index for a field: the next number when Val is non-empty (appended to Str), else 0 (no string). */
STATIC UINT8
StrRef (
  CONST CHAR8  **Str,
  UINTN        *N,
  CONST CHAR8  *Val
  )
{
  if ((Val == NULL) || (Val[0] == 0)) {
    return 0;
  }

  Str[*N] = Val;
  return (UINT8)++*N;
}

/* Copies a value list item: skips spaces and quotes, stops at ',', '"', newline or the end. */
STATIC CONST CHAR8 *
TakeItem (
  CONST CHAR8  *P,
  CONST CHAR8  *End,
  CHAR8        *Out,
  UINTN        OutSize
  )
{
  UINTN  K = 0;

  while (P < End && (*P == ' ' || *P == '"' || *P == '\t')) {
    P++;
  }

  while (P < End && *P != ',' && *P != '"' && *P != '\n' && *P != ';') {
    if ((K + 1 < OutSize) && (*P >= 0x20) && (*P < 0x7F)) {
      Out[K++] = *P;
    }

    P++;
  }

  while (K > 0 && Out[K - 1] == ' ') {
    K--;
  }

  Out[K] = 0;
  while (P < End && *P == '"') {
    P++;
  }

  while (P < End && (*P == ' ' || *P == '\t')) {
    P++;
  }

  if ((P < End) && (*P == ',')) {
    P++;
  }

  return P;
}

/* Finds "Key = value" (also ":=", the override ABL writes: "androidboot.hardware.ddr:=8GiB,Micron,LPDDR5,ff07")
   at a line start in the bootconfig text; the last assignment wins. Returns the value's start or NULL. */
STATIC CONST CHAR8 *
FindKey (
  CONST CHAR8  *Bc,
  CONST CHAR8  *End,
  CONST CHAR8  *Key
  )
{
  UINTN        L = AsciiStrLen (Key);
  CONST CHAR8  *P, *Found = NULL;

  for (P = Bc; P + L < End; P++) {
    if (((P == Bc) || (P[-1] == '\n') || (P[-1] == ';')) && (CompareMem (P, Key, L) == 0)) {
      CONST CHAR8  *V = P + L;
      while (V < End && (*V == ' ' || *V == '\t')) {
        V++;
      }

      if ((V < End) && ((*V == ':') || (*V == '+'))) {
        V++;
      }

      if ((V < End) && (*V == '=')) {
        V++;
        while (V < End && (*V == ' ' || *V == '\t')) {
          V++;
        }

        Found = V;
      }
    }
  }

  return Found;
}

/* ABL's bootconfig: the initrd ends with [text][u32 size][u32 checksum]"#BOOTCONFIG\n". */
STATIC VOID
ReadBootconfig (
  VOID
  )
{
  UINT64       EndAddr = mInitrdEnd;
  CONST CHAR8  *Bc, *End, *V;
  UINT32       Size, Sum, I, Calc = 0;

  if ((EndAddr < BC_SCAN_LO + 20) || (EndAddr > BC_SCAN_HI) ||
      (CompareMem ((CONST VOID *)(UINTN)(EndAddr - 12), "#BOOTCONFIG\n", 12) != 0))
  {
    // Not where the device tree says: look for the trailer in the RAM ABL loads images into (mapped, ShibaPlatformLib).
    CONST UINT8  *Q;
    EndAddr = 0;
    for (Q = (CONST UINT8 *)BC_SCAN_LO + 20; Q + 12 <= (CONST UINT8 *)BC_SCAN_HI; Q++) {
      if ((*Q == '#') && (Q[11] == '\n') && (CompareMem (Q, "#BOOTCONFIG\n", 12) == 0)) {
        EndAddr = (UINTN)Q + 12;
        DEBUG ((DEBUG_INFO, "ShibaSmbiosDxe: bootconfig trailer found at 0x%lx\n", (UINTN)Q));
        break;
      }
    }

    if (EndAddr == 0) {
      DEBUG ((DEBUG_INFO, "ShibaSmbiosDxe: no bootconfig\n"));
      return;
    }
  }

  Size = ReadUnaligned32 ((CONST UINT32 *)(UINTN)(EndAddr - 20));
  Sum  = ReadUnaligned32 ((CONST UINT32 *)(UINTN)(EndAddr - 16));
  if ((Size == 0) || (Size > 0x10000)) {
    return;
  }

  Bc  = (CONST CHAR8 *)(UINTN)(EndAddr - 20 - Size);
  End = Bc + Size;
  for (I = 0; I < Size; I++) {
    Calc += (UINT8)Bc[I];
  }

  if (Calc != Sum) {
    DEBUG ((DEBUG_INFO, "ShibaSmbiosDxe: bootconfig checksum mismatch\n"));
    return;
  }

  V = FindKey (Bc, End, "androidboot.hardware.ddr");
  if (V != NULL) {
    V = TakeItem (V, End, mDdrSize, sizeof mDdrSize);
    V = TakeItem (V, End, mDdrMaker, sizeof mDdrMaker);
    TakeItem (V, End, mDdrType, sizeof mDdrType);
  }

  V = FindKey (Bc, End, "androidboot.hardware");
  if (V != NULL) {
    TakeItem (V, End, mHw, sizeof mHw);
  }

  V = FindKey (Bc, End, "androidboot.revision");
  if (V != NULL) {
    TakeItem (V, End, mRev, sizeof mRev);
  }
}

/* SMBIOS memory type from the bootconfig's DDR type string. */
STATIC UINT8
DdrType (
  VOID
  )
{
  if (AsciiStrCmp (mDdrType, "LPDDR5") == 0) {
    return MemoryTypeLpddr5;
  }

  if (AsciiStrCmp (mDdrType, "LPDDR4") == 0) {
    return MemoryTypeLpddr4;
  }

  if (AsciiStrCmp (mDdrType, "LPDDR4X") == 0) {
    return MemoryTypeLpddr4;
  }

  return MemoryTypeUnknown;
}

/* Adds one "reg" property of a /memory node (root cell sizes Ac/Sc). */
STATIC VOID
AddReg (
  CONST UINT8  *Reg,
  UINT32       Len,
  UINT32       Ac,
  UINT32       Sc
  )
{
  UINT32  I, J;

  for (I = 0; (I + (Ac + Sc) * 4 <= Len) && (mNR < MAX_RANGES); I += (Ac + Sc) * 4) {
    UINT64  B = 0, S = 0;
    for (J = 0; J < Ac; J++) {
      B = (B << 32) | Be32 (Reg + I + J * 4);
    }

    for (J = 0; J < Sc; J++) {
      S = (S << 32) | Be32 (Reg + I + (Ac + J) * 4);
    }

    if (S != 0) {
      mBase[mNR] = B;
      mSize[mNR] = S;
      mNR++;
    }
  }
}

/* Walks the flattened tree once: root cell sizes, device_type = "memory" nodes, /chosen linux,initrd-end and
   /chosen/config sku (the only values read). */
STATIC BOOLEAN
ScanDtb (
  VOID
  )
{
  CONST UINT8  *F = (CONST UINT8 *)ABL_DTB;
  CONST UINT8  *P, *Str, *End, *Reg = NULL;
  UINT32       Ac = 2, Sc = 1, RegLen = 0;
  INTN         Depth = 0;
  BOOLEAN      Chosen = FALSE, Cfg = FALSE, Mem = FALSE;
  UINTN        K, M;

  if ((Be32 (F) != 0xD00DFEED) || (Be32 (F + 4) > 0x200000) || (Be32 (F + 8) >= Be32 (F + 4))) {
    return FALSE;
  }

  P   = F + Be32 (F + 8);
  Str = F + Be32 (F + 12);
  End = F + Be32 (F + 4);
  while (P + 4 <= End) {
    UINT32  Tok = Be32 (P);
    P += 4;
    if (Tok == 1) {
      // FDT_BEGIN_NODE
      CONST UINT8  *Nm = P;
      UINTN        L   = 0;
      while (Nm + L < End && Nm[L] != 0) {
        L++;
      }

      Depth++;
      if (Depth == 2) {
        Chosen = AsciiStrCmp ((CONST CHAR8 *)Nm, "chosen") == 0;
        Mem    = FALSE;
        Reg    = NULL;
      }

      if (Chosen && (Depth == 3)) {
        Cfg = AsciiStrCmp ((CONST CHAR8 *)Nm, "config") == 0;
      }

      P += (L + 4) & ~(UINTN)3;
    } else if (Tok == 2) {
      // FDT_END_NODE
      if ((Depth == 2) && Mem && (Reg != NULL)) {
        AddReg (Reg, RegLen, Ac, Sc);
      }

      if (Depth == 3) {
        Cfg = FALSE;
      }

      if (Depth == 2) {
        Chosen = FALSE;
        Mem    = FALSE;
      }

      Depth--;
    } else if (Tok == 3) {
      // FDT_PROP
      UINT32       Len = Be32 (P), No = Be32 (P + 4);
      CONST UINT8  *V  = P + 8;
      CONST CHAR8  *N  = (CONST CHAR8 *)(Str + No);
      if ((Depth == 1) && (Len == 4) && (AsciiStrCmp (N, "#address-cells") == 0)) {
        Ac = Be32 (V);
      } else if ((Depth == 1) && (Len == 4) && (AsciiStrCmp (N, "#size-cells") == 0)) {
        Sc = Be32 (V);
      } else if ((Depth == 2) && (AsciiStrCmp (N, "device_type") == 0) && (Len == sizeof "memory") &&
                 (CompareMem (V, "memory", sizeof "memory") == 0))
      {
        Mem = TRUE;
      } else if ((Depth == 2) && (AsciiStrCmp (N, "reg") == 0)) {
        Reg    = V;
        RegLen = Len;
      } else if ((Depth == 2) && Chosen && (AsciiStrCmp (N, "linux,initrd-end") == 0) && ((Len == 4) || (Len == 8))) {
        mInitrdEnd = (Len == 4) ? Be32 (V) : ((UINT64)Be32 (V) << 32 | Be32 (V + 4));
      } else if (Cfg && (Depth == 3) && (AsciiStrCmp (N, "sku") == 0) && (Len > 1) && (Len <= sizeof mSku) &&
                 (V[Len - 1] == 0))
      {
        CopyMem (mSku, V, Len);
      }

      P += 8 + ((Len + 3) & ~(UINT32)3);
    } else if (Tok == 4) {
      // FDT_NOP
    } else {
      break;
    }

    if ((Ac < 1) || (Ac > 2) || (Sc < 1) || (Sc > 2)) {
      return FALSE;
    }
  }

  // Sort by base (few entries), then merge touching ranges.
  for (K = 1; K < mNR; K++) {
    for (M = K; M > 0 && mBase[M - 1] > mBase[M]; M--) {
      UINT64  Tb = mBase[M], Ts = mSize[M];
      mBase[M]     = mBase[M - 1];
      mSize[M]     = mSize[M - 1];
      mBase[M - 1] = Tb;
      mSize[M - 1] = Ts;
    }
  }

  for (K = 0, M = 0; K < mNR; K++) {
    if ((M > 0) && (mBase[M - 1] + mSize[M - 1] == mBase[K])) {
      mSize[M - 1] += mSize[K];
    } else {
      mBase[M] = mBase[K];
      mSize[M] = mSize[K];
      M++;
    }
  }

  mNR = M;
  return TRUE;
}

/* "Mmm dd yyyy" (__DATE__) -> "mm/dd/yyyy" (SMBIOS release date). */
STATIC VOID
BuildDate (
  CHAR8  *Out
  )
{
  STATIC CONST CHAR8  Mon[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
  CONST CHAR8         *D    = __DATE__;
  UINTN               M;

  for (M = 0; M < 12; M++) {
    if (CompareMem (Mon + M * 3, D, 3) == 0) {
      break;
    }
  }

  M++;
  Out[0]  = (CHAR8)('0' + M / 10);
  Out[1]  = (CHAR8)('0' + M % 10);
  Out[2]  = '/';
  Out[3]  = D[4] == ' ' ? '0' : D[4];
  Out[4]  = D[5];
  Out[5]  = '/';
  CopyMem (Out + 6, D + 7, 4);
  Out[10] = 0;
}

EFI_STATUS
EFIAPI
ShibaSmbiosDxeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  UINT64               Total = 0;
  UINTN                I, N;
  CONST CHAR8          *Str[8];
  CHAR8                Date[11];
  EFI_SMBIOS_HANDLE    HChassis, HArray, HDev;
  EFI_STATUS           St;

  St = gBS->LocateProtocol (&gEfiSmbiosProtocolGuid, NULL, (VOID **)&mSmbios);
  if (EFI_ERROR (St)) {
    return St;
  }

  if (ScanDtb ()) {
    ReadBootconfig ();
  } else {
    DEBUG ((DEBUG_INFO, "ShibaSmbiosDxe: no device tree at 0x%lx\n", ABL_DTB));
  }

  for (I = 0; I < mNR; I++) {
    Total += mSize[I];
  }

  // Type 0: firmware.
  {
    SMBIOS_TABLE_TYPE0  T;
    ZeroMem (&T, sizeof T);
    BuildDate (Date);
    N                                     = 0;
    T.Hdr.Type                            = EFI_SMBIOS_TYPE_BIOS_INFORMATION;
    T.Vendor                              = StrRef (Str, &N, "WinOnP8");
    T.BiosVersion                         = StrRef (Str, &N, "shiba 0.1");
    T.BiosReleaseDate                     = StrRef (Str, &N, Date);
    T.BiosSize                            = (UINT8)(FD_SIZE / SIZE_64KB - 1);
    T.BiosCharacteristics.BiosCharacteristicsNotSupported = 1;
    T.BIOSCharacteristicsExtensionBytes[1] = BIT3;  // UEFI is supported
    T.SystemBiosMajorRelease              = 0;
    T.SystemBiosMinorRelease              = 1;
    T.EmbeddedControllerFirmwareMajorRelease = 0xFF;
    T.EmbeddedControllerFirmwareMinorRelease = 0xFF;
    AddRecord (&T, sizeof T, Str, N);
  }

  // Type 1: system.
  {
    SMBIOS_TABLE_TYPE1  T;
    ZeroMem (&T, sizeof T);
    N               = 0;
    T.Hdr.Type      = EFI_SMBIOS_TYPE_SYSTEM_INFORMATION;
    T.Manufacturer  = StrRef (Str, &N, "Google");
    T.ProductName   = StrRef (Str, &N, "Pixel 8");
    T.Version       = StrRef (Str, &N, mRev);
    T.WakeUpType    = SystemWakeupTypePowerSwitch;
    T.SKUNumber     = StrRef (Str, &N, mSku);
    T.Family        = StrRef (Str, &N, "Pixel");
    AddRecord (&T, sizeof T, Str, N);
  }

  // Type 3: chassis (added before the board, which points at it).
  {
    UINT8  T[0x16];
    ZeroMem (T, sizeof T);
    N     = 0;
    T[0]  = EFI_SMBIOS_TYPE_SYSTEM_ENCLOSURE;
    T[4]  = StrRef (Str, &N, "Google");     // manufacturer
    // Tablet (1Eh): with ConvertibleSlateMode 0, what Windows 11 needs for its tablet experience ("settings for
    // better tablet experiences"); Hand Held (0Bh) left Windows in desktop mode (DeviceForm Unknown, 2026-11-30).
    T[5]  = MiscChassisTablet;
    T[9]  = ChassisStateSafe;               // boot-up state
    T[10] = ChassisStateSafe;               // power supply state
    T[11] = ChassisStateSafe;               // thermal state
    T[12] = ChassisSecurityStatusNone;
    HChassis = AddRecord (T, sizeof T, Str, N);
  }

  // Type 2: board.
  {
    SMBIOS_TABLE_TYPE2  T;
    ZeroMem (&T, sizeof T);
    N                              = 0;
    T.Hdr.Type                     = EFI_SMBIOS_TYPE_BASEBOARD_INFORMATION;
    T.Manufacturer                 = StrRef (Str, &N, "Google");
    T.ProductName                  = StrRef (Str, &N, mHw);
    T.Version                      = StrRef (Str, &N, mRev);
    T.FeatureFlag.Motherboard      = 1;
    T.ChassisHandle                = HChassis;
    T.BoardType                    = BaseBoardTypeMotherBoard;
    AddRecord (&T, OFFSET_OF (SMBIOS_TABLE_TYPE2, ContainedObjectHandles), Str, N);
  }

  // Type 4: processor (one SoC, 9 cores).
  {
    SMBIOS_TABLE_TYPE4  T;
    UINT32              Midr = (UINT32)ArmReadMidr ();
    ZeroMem (&T, sizeof T);
    N                     = 0;
    T.Hdr.Type            = EFI_SMBIOS_TYPE_PROCESSOR_INFORMATION;
    T.Socket              = StrRef (Str, &N, "SoC");
    T.ProcessorType       = CentralProcessor;
    T.ProcessorFamily     = ProcessorFamilyIndicatorFamily2;
    T.ProcessorFamily2    = ProcessorFamilyARMv9;
    T.ProcessorManufacturer = StrRef (Str, &N, "Google");
    CopyMem (&T.ProcessorId, &Midr, sizeof Midr);
    T.ProcessorVersion    = StrRef (Str, &N, "Google Tensor G3");
    T.MaxSpeed            = CPU_MAX_MHZ;
    T.CurrentSpeed        = CPU_NOM_MHZ;
    T.Status              = 0x41;          // socket populated, CPU enabled
    T.ProcessorUpgrade    = ProcessorUpgradeNone;
    T.L1CacheHandle       = 0xFFFF;
    T.L2CacheHandle       = 0xFFFF;
    T.L3CacheHandle       = 0xFFFF;
    T.CoreCount           = CPU_CORES;
    T.EnabledCoreCount    = CPU_CORES;
    T.ThreadCount         = CPU_CORES;
    T.CoreCount2          = CPU_CORES;
    T.EnabledCoreCount2   = CPU_CORES;
    T.ThreadCount2        = CPU_CORES;
    T.ThreadEnabled       = CPU_CORES;
    T.ProcessorCharacteristics = BIT2 | BIT3 | BIT5 | BIT6 | BIT7;  // 64-bit, multi-core, XN, virtualization, DVFS
    AddRecord (&T, sizeof T, Str, N);
  }

  if (Total != 0) {
    // Type 16: the memory array.
    {
      SMBIOS_TABLE_TYPE16  T;
      ZeroMem (&T, sizeof T);
      T.Hdr.Type                     = EFI_SMBIOS_TYPE_PHYSICAL_MEMORY_ARRAY;
      T.Location                     = MemoryArrayLocationSystemBoard;
      T.Use                          = MemoryArrayUseSystemMemory;
      T.MemoryErrorCorrection        = MemoryErrorCorrectionNone;
      T.MaximumCapacity              = (UINT32)(Total / SIZE_1KB);
      T.MemoryErrorInformationHandle = 0xFFFE;
      T.NumberOfMemoryDevices        = 1;
      HArray                         = AddRecord (&T, sizeof T, Str, 0);
    }

    // Type 17: the DRAM package.
    {
      SMBIOS_TABLE_TYPE17  T;
      ZeroMem (&T, sizeof T);
      N                            = 0;
      T.Hdr.Type                   = EFI_SMBIOS_TYPE_MEMORY_DEVICE;
      T.MemoryArrayHandle          = HArray;
      T.MemoryErrorInformationHandle = 0xFFFE;
      T.TotalWidth                 = 0xFFFF;
      T.DataWidth                  = 0xFFFF;
      if (Total / SIZE_1MB < 0x7FFF) {
        T.Size = (UINT16)(Total / SIZE_1MB);
      } else {
        T.Size         = 0x7FFF;
        T.ExtendedSize = (UINT32)(Total / SIZE_1MB);
      }

      T.FormFactor                 = MemoryFormFactorRowOfChips;
      T.DeviceLocator              = StrRef (Str, &N, "SoC package");
      T.MemoryType                 = DdrType ();
      T.TypeDetail.Synchronous     = 1;
      T.TypeDetail.Unbuffered      = 1;
      T.Speed                      = MIF_TOP_MHZ * 2;
      T.ConfiguredMemoryClockSpeed = MIF_TOP_MHZ * 2;
      T.Manufacturer               = StrRef (Str, &N, mDdrMaker);
      T.MemoryTechnology           = MemoryTechnologyDram;
      T.MemoryOperatingModeCapability.Bits.VolatileMemory = 1;
      T.VolatileSize               = Total;
      T.LogicalSize                = 0;
      HDev                         = AddRecord (&T, sizeof T, Str, N);
      (VOID)HDev;
    }

    // Type 19: one per contiguous range.
    for (I = 0; I < mNR; I++) {
      SMBIOS_TABLE_TYPE19  T;
      UINT64               S = mBase[I] / SIZE_1KB, E = (mBase[I] + mSize[I] - 1) / SIZE_1KB;
      ZeroMem (&T, sizeof T);
      T.Hdr.Type          = EFI_SMBIOS_TYPE_MEMORY_ARRAY_MAPPED_ADDRESS;
      T.MemoryArrayHandle = HArray;
      T.PartitionWidth    = 1;
      if (E < 0xFFFFFFFFULL) {
        T.StartingAddress = (UINT32)S;
        T.EndingAddress   = (UINT32)E;
      } else {
        T.StartingAddress         = 0xFFFFFFFF;
        T.EndingAddress           = 0xFFFFFFFF;
        T.ExtendedStartingAddress = mBase[I];
        T.ExtendedEndingAddress   = mBase[I] + mSize[I] - 1;
      }

      AddRecord (&T, sizeof T, Str, 0);
    }
  }

  // Type 32: boot status.
  {
    SMBIOS_TABLE_TYPE32  T;
    ZeroMem (&T, sizeof T);
    T.Hdr.Type   = EFI_SMBIOS_TYPE_SYSTEM_BOOT_INFORMATION;
    T.BootStatus = BootInformationStatusNoError;
    AddRecord (&T, sizeof T, Str, 0);
  }

  DEBUG ((DEBUG_INFO, "ShibaSmbiosDxe: %Lu MiB in %u ranges, ddr \"%a\" \"%a\" \"%a\", board \"%a\"\n", Total / SIZE_1MB,
          (UINT32)mNR, mDdrSize, mDdrMaker, mDdrType, mHw));
  return EFI_SUCCESS;
}

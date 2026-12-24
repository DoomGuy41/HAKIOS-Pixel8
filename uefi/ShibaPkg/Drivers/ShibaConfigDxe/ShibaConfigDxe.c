/** @file
  ShibaConfigDxe: the phone's provisioned addresses for Windows' drivers.

  ABL passes Linux a device tree at 0x8A000000 (docs/WINDOWS.md "Display as ABL leaves it": DTB at 0x8a000000) whose
  /chosen/config node carries the factory-provisioned addresses as strings "AA:BB:CC:DD:EE:FF": wlan_mac1 (read by
  Google's dhd_custom_google.c dhd_wlan_init_mac_addr) and bt_addr (Google's Bluetooth stack). That memory is ordinary
  RAM for the UEFI ("free after the copy", ShibaPlatformLib) and Windows, so the values are read here, early in DXE,
  and published as volatile runtime variables under gWinOnP8ConfigGuid: "BtAddr" and "WlanMac", 6 bytes each in the
  order written (most significant first). The values are never logged.

  It also publishes "Monitor" (1 byte): 1 when this UEFI runs at EL1, i.e. under the EL2 monitor the boot shim
  starts (win/monitor), 0 when it owns EL2. The Windows drivers call the monitor (HVC) only when it is there
  (win/common/p8mon.h): with nothing at EL2 an HVC is an undefined instruction.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#include <Uefi.h>
#include <Library/ArmLib.h>
#include <Library/BaseLib.h>
#include <Library/DebugLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiRuntimeServicesTableLib.h>

#define ABL_DTB  0x8A000000UL

STATIC EFI_GUID  gWinOnP8ConfigGuid = { 0xa39f5247, 0x4635, 0x474c, { 0xa5, 0x4e, 0xf9, 0x79, 0x11, 0x5a, 0xa3, 0x61 } };

STATIC UINT32
Be32 (CONST UINT8 *P)
{
  return ((UINT32)P[0] << 24) | ((UINT32)P[1] << 16) | ((UINT32)P[2] << 8) | P[3];
}

STATIC BOOLEAN
StrIs (CONST UINT8 *A, CONST CHAR8 *B)
{
  while (*B != 0 && *A == (UINT8)*B) {
    A++;
    B++;
  }

  return *B == 0 && *A == 0;
}

STATIC INTN
HexVal (UINT8 C)
{
  if ((C >= '0') && (C <= '9')) {
    return C - '0';
  }

  C |= 0x20;
  return ((C >= 'a') && (C <= 'f')) ? C - 'a' + 10 : -1;
}

/* "AA:BB:CC:DD:EE:FF" (separators skipped) -> 6 bytes; TRUE when exactly 6 were found. */
STATIC BOOLEAN
ParseAddr (CONST UINT8 *V, UINT32 Len, UINT8 *Out)
{
  UINT32  I = 0;
  UINTN   K = 0;

  while (I + 1 < Len && K < 6) {
    INTN  H = HexVal (V[I]), L = HexVal (V[I + 1]);
    if ((H < 0) || (L < 0)) {
      I++;
      continue;
    }

    Out[K++] = (UINT8)(H << 4 | L);
    I       += 2;
  }

  return K == 6;
}

/* Walks the flattened tree for /chosen/config; fills Bt/Wlan, sets the Got* flags. */
STATIC VOID
ScanDtb (UINT8 *Bt, BOOLEAN *GotBt, UINT8 *Wlan, BOOLEAN *GotWlan)
{
  CONST UINT8  *F = (CONST UINT8 *)ABL_DTB;
  CONST UINT8  *P, *Str, *End;
  INTN         Depth = 0;
  BOOLEAN      Chosen = FALSE, Cfg = FALSE;

  if ((Be32 (F) != 0xD00DFEED) || (Be32 (F + 4) > 0x200000) || (Be32 (F + 8) >= Be32 (F + 4))) {
    DEBUG ((DEBUG_INFO, "ShibaConfigDxe: no device tree at 0x%lx\n", ABL_DTB));
    return;
  }

  P   = F + Be32 (F + 8);
  Str = F + Be32 (F + 12);
  End = F + Be32 (F + 4);
  while (P + 4 <= End) {
    UINT32  Tok = Be32 (P);
    P += 4;
    if (Tok == 1) {
      CONST UINT8  *Nm = P;
      UINTN        L   = 0;
      while (Nm + L < End && Nm[L] != 0) {
        L++;
      }

      Depth++;
      if ((Depth == 2) && StrIs (Nm, "chosen")) {
        Chosen = TRUE;
      }

      if (Chosen && (Depth == 3) && StrIs (Nm, "config")) {
        Cfg = TRUE;
      }

      P += (L + 4) & ~(UINTN)3;
    } else if (Tok == 2) {
      if (Depth == 3) {
        Cfg = FALSE;
      }

      if (Depth == 2) {
        Chosen = FALSE;
      }

      Depth--;
    } else if (Tok == 3) {
      UINT32       Len = Be32 (P), No = Be32 (P + 4);
      CONST UINT8  *V  = P + 8;
      if (Cfg && StrIs (Str + No, "bt_addr")) {
        *GotBt = ParseAddr (V, Len, Bt);
      } else if (Cfg && StrIs (Str + No, "wlan_mac1")) {
        *GotWlan = ParseAddr (V, Len, Wlan);
      }

      P += 8 + ((Len + 3) & ~(UINT32)3);
    } else if (Tok == 4) {
    } else {
      break;
    }
  }
}

EFI_STATUS
EFIAPI
ShibaConfigDxeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  UINT8       Bt[6], Wlan[6];
  BOOLEAN     GotBt = FALSE, GotWlan = FALSE;
  EFI_STATUS  S1 = EFI_NOT_FOUND, S2 = EFI_NOT_FOUND;
  UINT32      Attr = EFI_VARIABLE_BOOTSERVICE_ACCESS | EFI_VARIABLE_RUNTIME_ACCESS;
  UINT8       Mon  = ArmReadCurrentEL () == AARCH64_EL1 ? 1 : 0;
  EFI_STATUS  S3;

  ScanDtb (Bt, &GotBt, Wlan, &GotWlan);
  if (GotBt) {
    S1 = gRT->SetVariable (L"BtAddr", &gWinOnP8ConfigGuid, Attr, sizeof Bt, Bt);
  }

  if (GotWlan) {
    S2 = gRT->SetVariable (L"WlanMac", &gWinOnP8ConfigGuid, Attr, sizeof Wlan, Wlan);
  }

  S3 = gRT->SetVariable (L"Monitor", &gWinOnP8ConfigGuid, Attr, sizeof Mon, &Mon);

  DEBUG ((DEBUG_INFO, "ShibaConfigDxe: bt_addr %a (%r), wlan_mac1 %a (%r), monitor %d (%r)\n", GotBt ? "found" : "missing",
          S1, GotWlan ? "found" : "missing", S2, Mon, S3));
  return EFI_SUCCESS;
}

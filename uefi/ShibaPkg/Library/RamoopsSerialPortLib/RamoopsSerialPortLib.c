/** @file
  SerialPortLib writing into the ramoops console zone, so that Linux shows the UEFI log after a reset in
  /sys/fs/pstore/console-ramoops-0 (the phone has no reachable UART). Stateless: the write position is the
  zone header's size field, so every module (SEC, DXE core, drivers) appends to the same log. SEC starts a
  new log; the region is mapped uncached (ShibaPlatformLib) so the text survives a warm reset.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#include <Base.h>
#include <Library/IoLib.h>
#include <Library/SerialPortLib.h>
#include <Shiba.h>

#define HDR_SIG    (SHIBA_RAMOOPS_BASE + 0)
#define HDR_START  (SHIBA_RAMOOPS_BASE + 4)
#define HDR_SIZE   (SHIBA_RAMOOPS_BASE + 8)
#define DATA       (SHIBA_RAMOOPS_BASE + 12)
#define DATA_MAX   (SHIBA_RAMOOPS_CON_SIZE - 12)

RETURN_STATUS
EFIAPI
SerialPortInitialize (
  VOID
  )
{
  // PeilessSec calls this first, the DXE core again: restart the log only when it is not ours yet.
  if ((MmioRead32 (HDR_SIG) != SHIBA_RAMOOPS_SIG) || (MmioRead32 (HDR_SIZE) > DATA_MAX) ||
      (MmioRead8 (DATA) != 'U'))
  {
    MmioWrite32 (HDR_SIG, SHIBA_RAMOOPS_SIG);
    MmioWrite32 (HDR_START, 0);
    MmioWrite32 (HDR_SIZE, 0);
    SerialPortWrite ((UINT8 *)"UEFI shiba log\n", 15);
  }

  return RETURN_SUCCESS;
}

UINTN
EFIAPI
SerialPortWrite (
  IN UINT8  *Buffer,
  IN UINTN  NumberOfBytes
  )
{
  UINT32  Size;
  UINTN   Index;

  Size = MmioRead32 (HDR_SIZE);
  if (Size > DATA_MAX) {
    Size = 0;
  }

  for (Index = 0; Index < NumberOfBytes && Size < DATA_MAX; Index++) {
    if (Buffer[Index] != '\r') {
      MmioWrite8 (DATA + Size++, Buffer[Index]);
    }
  }

  MmioWrite32 (HDR_SIZE, Size);
  MmioWrite32 (HDR_START, Size);
  return NumberOfBytes;
}

UINTN
EFIAPI
SerialPortRead (
  OUT UINT8  *Buffer,
  IN  UINTN  NumberOfBytes
  )
{
  return 0;
}

BOOLEAN
EFIAPI
SerialPortPoll (
  VOID
  )
{
  return FALSE;
}

RETURN_STATUS
EFIAPI
SerialPortSetControl (
  IN UINT32  Control
  )
{
  return RETURN_UNSUPPORTED;
}

RETURN_STATUS
EFIAPI
SerialPortGetControl (
  OUT UINT32  *Control
  )
{
  *Control = 0;
  return RETURN_SUCCESS;
}

RETURN_STATUS
EFIAPI
SerialPortSetAttributes (
  IN OUT UINT64              *BaudRate,
  IN OUT UINT32              *ReceiveFifoDepth,
  IN OUT UINT32              *Timeout,
  IN OUT EFI_PARITY_TYPE     *Parity,
  IN OUT UINT8               *DataBits,
  IN OUT EFI_STOP_BITS_TYPE  *StopBits
  )
{
  return RETURN_SUCCESS;
}

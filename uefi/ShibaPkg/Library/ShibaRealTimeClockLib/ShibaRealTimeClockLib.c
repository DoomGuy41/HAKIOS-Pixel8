/** @file
  RealTimeClockLib for the Pixel 8 (shiba).

  The real-time clock is in the S2MPG14 PMIC, whose bus belongs to the APM: the AP reaches it through ACPM IPC
  (Google's gs drivers: soc/google/acpm/acpm_mfd.c, mfd/s2mpg14-core.c, rtc/rtc-s2mpg14.c; DT acpm_ipc mailbox
  0x15110000, SRAM 0x15700000 size 0x58000, initdata at 0xa000; s2mpg14mfd acpm-ipc-channel 2). The same IPC as
  the monitor's (win/monitor/xhci.c, validated by probe/touch) and p8touch's.

  LibRtcInitialize reads the RTC once, the way rtc-s2mpg14.c's s2m_rtc_read_time does: RTC_UPDATE with RUDR
  cleared then set, 1 ms, then the 7 time registers from RTC_SEC (binary, 24-hour mode; UTC, as Android and Linux
  keep it). From then on GetTime is that reading plus the generic timer: it never touches the PMIC.
  SetTime writes the PMIC as s2m_rtc_set_time does (the 7 registers, then RTC_UPDATE with WUDR cleared then set),
  with the mailbox and the APM SRAM declared runtime MMIO, for OSes that use it. Windows on ARM64 does not: it
  writes the hardware clock only through an ACPI Time and Alarm device, \_SB.TAD0 in the DSDT (same protocol in
  AML). ACPM channel 2 is shared with p8touch, which uses it only when
  the touch controller powers up; there is no lock between the two (an IPC that gets no answer fails after 100 ms).
  Never earlier than the build time (BUILD_EPOCH): a PMIC whose RTC was reset counts from Google's init_time,
  2022-01-01 12:00 (zuma-pmic.dtsi), until someone sets it; also the fallback when ACPM does not answer.

  Windows reads this clock as local time unless HKLM\SYSTEM\CurrentControlSet\Control\TimeZoneInformation
  RealTimeIsUniversal is 1 (set by win/wlan/setup.ps1).
**/

#include <PiDxe.h>
#include <Guid/EventGroup.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/DxeServicesTableLib.h>
#include <Library/IoLib.h>
#include <Library/RealTimeClockLib.h>
#include <Library/TimeBaseLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiRuntimeLib.h>

#define MBOX_BASE  0x15110000UL
#define MBOX_SIZE  SIZE_64KB             /* runtime regions in 64 KB units (AArch64 runtime granularity) */
#define SRAM_BASE  0x15700000UL
#define SRAM_SIZE  0x60000UL             /* 0x58000 rounded up to 64 KB */

#define RTC_TYPE      2                  /* I2C_ADDR_RTC (s2mpg14-register.h) */
#define RTC_CTRL      0x00
#define RTC_UPDATE    0x01
#define RTC_SEC       0x06               /* SEC MIN HOUR WEEK DAY MON YEAR */
#define RTC_NONCE0_0  0x1C
#define RUDR          (1u << 0)
#define WUDR          (1u << 1)
#define FREEZE        (1u << 2)
#define AUDR          (1u << 4)
#define MODEL24       (1u << 1)
#define HOUR_PM       (1u << 6)

#define FUNC_READ        0
#define FUNC_WRITE       1
#define FUNC_BULK_READ   3
#define FUNC_BULK_WRITE  4

STATIC UINTN    mMbox = MBOX_BASE;
STATIC UINTN    mSram = SRAM_BASE;
STATIC BOOLEAN  mAcpm;                   /* channel 2 found */
STATIC BOOLEAN  mRuntimeMmio;            /* mailbox and SRAM usable after ExitBootServices */
STATIC EFI_EVENT  mVirtualEvent;
STATIC UINT32   mId, mLen, mSize, mTxF, mTxB, mRxF, mRxR, mRxB, mSeq;
STATIC UINT64   mEpochAtZero;            /* UTC seconds when the generic timer read 0 */
STATIC INT16    mTimeZone = EFI_UNSPECIFIED_TIMEZONE;
STATIC UINT8    mDaylight;

STATIC
EFI_STATUS
AcpmInit (
  UINT32  Chan
  )
{
  UINTN   Init  = mSram + 0xA000;
  UINT32  Chans = MmioRead32 (Init + 8);
  UINT32  Nap   = MmioRead32 (Init + 24);
  UINTN   C;

  if ((Chan >= Nap) || (Chans >= SRAM_SIZE)) {
    return EFI_NOT_FOUND;
  }

  C     = mSram + Chans + 72 * Chan;      /* struct ipc_channel, 72 bytes */
  mId   = MmioRead32 (C);
  mTxF  = MmioRead32 (C + 20);            /* AP -> APM queue: the channel's rx_* fields */
  mTxB  = MmioRead32 (C + 24);
  mRxR  = MmioRead32 (C + 40);
  mRxF  = MmioRead32 (C + 44);
  mRxB  = MmioRead32 (C + 48);
  mLen  = MmioRead32 (C + 52);
  mSize = MmioRead32 (C + 56);
  if (  (mLen < 3) || (mLen > 64) || (mSize < 16) || (mSize > 64) || (mId >= 32)
     || (mTxF >= SRAM_SIZE) || (mRxF >= SRAM_SIZE) || (mRxR >= SRAM_SIZE)
     || (mTxB + mLen * mSize > SRAM_SIZE) || (mRxB + mLen * mSize > SRAM_SIZE))
  {
    return EFI_DEVICE_ERROR;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
AcpmXfer (
  UINT32  *Cmd
  )
{
  UINT32  TxF = MmioRead32 (mSram + mTxF);
  UINT32  I, T, Rf, Rr, Seq, Got;
  UINTN   E;

  if (TxF >= mLen) {
    return EFI_DEVICE_ERROR;
  }

  if (++mSeq >= 64) {
    mSeq = 1;
  }

  Seq    = mSeq;
  Cmd[0] = (Cmd[0] & ~(0x3Fu << 16)) | (Seq << 16);
  for (I = 0; I < 4; I++) {
    MmioWrite32 (mSram + mTxB + mSize * TxF + 4 * I, Cmd[I]);
  }

  MmioWrite32 (mSram + mTxF, (TxF + 1) % mLen);
  MmioWrite32 (mMbox + 0x40, 1u << mId);  /* APM_INTGR */
  for (T = 0; T < 10000; T++) {
    Rf = MmioRead32 (mSram + mRxF);
    Rr = MmioRead32 (mSram + mRxR);
    while (Rr != Rf && Rr < mLen) {
      E   = mSram + mRxB + mSize * Rr;
      Got = (MmioRead32 (E) >> 16) & 0x3F;
      if (Got == Seq) {
        for (I = 0; I < 4; I++) {
          Cmd[I] = MmioRead32 (E + 4 * I);
        }
      }

      Rr = (Rr + 1) % mLen;
      MmioWrite32 (mSram + mRxR, Rr);
      MmioWrite32 (mMbox + 0x24, 1u << mId);  /* AP_INTCR */
      if (Got == Seq) {
        return EFI_SUCCESS;
      }
    }

    MicroSecondDelay (10);
  }

  return EFI_TIMEOUT;
}

/* acpm_mfd.c: cmd[0] = type << 8 | reg (channel 0), cmd[1] = func | value << 8; answer: value in cmd[1] bits 8..15,
   APM's bus status in bits 24..31; bulk: count in cmd[1] bits 8..15, bytes in cmd[2] and cmd[3]. */
STATIC
EFI_STATUS
RtcRead (
  UINT8  Reg,
  UINT8  *Val
  )
{
  UINT32  C[4] = { (RTC_TYPE << 8) | Reg, FUNC_READ, 0, 0 };

  if (EFI_ERROR (AcpmXfer (C)) || ((C[1] >> 24) != 0)) {
    return EFI_DEVICE_ERROR;
  }

  *Val = (UINT8)(C[1] >> 8);
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
RtcWrite (
  UINT8  Reg,
  UINT8  Val
  )
{
  UINT32  C[4] = { (RTC_TYPE << 8) | Reg, FUNC_WRITE | ((UINT32)Val << 8), 0, 0 };

  if (EFI_ERROR (AcpmXfer (C)) || ((C[1] >> 24) != 0)) {
    return EFI_DEVICE_ERROR;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
RtcBulk (
  UINT32  Func,
  UINT8   Reg,
  UINT8   *Buf,
  UINT32  Count
  )
{
  UINT32  C[4] = { (RTC_TYPE << 8) | Reg, Func | (Count << 8), 0, 0 };
  UINT32  I;

  if (Count > 8) {
    return EFI_INVALID_PARAMETER;
  }

  if (Func == FUNC_BULK_WRITE) {
    for (I = 0; I < Count; I++) {
      C[2 + I / 4] |= (UINT32)Buf[I] << (8 * (I % 4));
    }
  }

  if (EFI_ERROR (AcpmXfer (C)) || ((C[1] >> 24) != 0)) {
    return EFI_DEVICE_ERROR;
  }

  if (Func == FUNC_BULK_READ) {
    for (I = 0; I < Count; I++) {
      Buf[I] = (UINT8)(C[2 + I / 4] >> (8 * (I % 4)));
    }
  }

  return EFI_SUCCESS;
}

/* s2m_rtc_update: RTC_UPDATE with the request bit cleared, 50 us, set, 1 ms (FREEZE and RUDR never kept, as
   s2m_rtc_init_reg's update_reg) */
STATIC
EFI_STATUS
RtcUpdate (
  UINT8  Bit
  )
{
  UINT8  U;

  if (EFI_ERROR (RtcRead (RTC_UPDATE, &U))) {
    return EFI_DEVICE_ERROR;
  }

  U &= ~(FREEZE | RUDR | Bit);
  if (EFI_ERROR (RtcWrite (RTC_UPDATE, U))) {
    return EFI_DEVICE_ERROR;
  }

  MicroSecondDelay (50);
  if (EFI_ERROR (RtcWrite (RTC_UPDATE, U | Bit))) {
    return EFI_DEVICE_ERROR;
  }

  MicroSecondDelay (1000);
  return EFI_SUCCESS;
}

/* The PMIC's time in UTC seconds, or 0 (no ACPM, or the RTC was reset and never set). Boot services only. */
STATIC
UINT64
ReadPmicRtc (
  VOID
  )
{
  UINT8     Ctrl, D[7];
  EFI_TIME  T;

  if (EFI_ERROR (RtcUpdate (RUDR)) || EFI_ERROR (RtcRead (RTC_CTRL, &Ctrl)) ||
      EFI_ERROR (RtcBulk (FUNC_BULK_READ, RTC_SEC, D, 7)))
  {
    DEBUG ((DEBUG_ERROR, "RTC: ACPM read failed\n"));
    return 0;
  }

  if ((Ctrl & 3) != MODEL24) {
    /* reset (Linux then reinitialises it) or BCD, which Google's driver never sets */
    DEBUG ((DEBUG_ERROR, "RTC: PMIC RTC not initialised (ctrl 0x%x)\n", Ctrl));
    return 0;
  }

  ZeroMem (&T, sizeof T);
  T.Second   = D[0] & 0x7F;
  T.Minute   = D[1] & 0x7F;
  T.Hour     = D[2] & 0x1F;
  T.Day      = D[4] & 0x1F;
  T.Month    = D[5] & 0x0F;
  T.Year     = 2000 + (D[6] & 0x7F);
  T.TimeZone = EFI_UNSPECIFIED_TIMEZONE;
  if (!IsTimeValid (&T)) {
    DEBUG ((DEBUG_ERROR, "RTC: PMIC time invalid\n"));
    return 0;
  }

  DEBUG ((
    DEBUG_INFO,
    "RTC: PMIC %04u-%02u-%02u %02u:%02u:%02u UTC\n",
    T.Year,
    T.Month,
    T.Day,
    T.Hour,
    T.Minute,
    T.Second
    ));
  return EfiTimeToEpoch (&T);
}

/* s2m_rtc_set_time (and s2m_rtc_init_reg's set-up of a reset RTC: 24-hour binary mode, NONCE0_0 = 222).
   Returns 0 or the failing step (1 time out of range, 2 RTC_CTRL, 3 reset RTC set-up, 4 time registers). */
STATIC
UINT32
WritePmicRtc (
  UINT64  Epoch
  )
{
  EFI_TIME  T;
  UINT8     Ctrl, D[7];

  if (Epoch < 946684800ULL + 86400) {    /* the RTC holds years 2000..2127 */
    return 1;
  }

  if (EFI_ERROR (RtcRead (RTC_CTRL, &Ctrl))) {
    return 2;
  }

  if ((Ctrl & 3) != MODEL24) {
    if (  EFI_ERROR (RtcWrite (RTC_CTRL, MODEL24)) || EFI_ERROR (RtcUpdate (AUDR))
       || EFI_ERROR (RtcWrite (RTC_NONCE0_0, 222)))
    {
      return 3;
    }
  }

  EpochToEfiTime ((UINTN)Epoch, &T);
  D[0] = T.Second;
  D[1] = T.Minute;
  D[2] = T.Hour | (T.Hour >= 12 ? HOUR_PM : 0);
  D[3] = (UINT8)(1u << (UINT32)((DivU64x32 (Epoch, 86400) + 4) % 7));   /* BIT(tm_wday); 1970-01-01 was a Thursday */
  D[4] = T.Day;
  D[5] = T.Month;
  D[6] = (UINT8)(T.Year - 2000);
  if (EFI_ERROR (RtcBulk (FUNC_BULK_WRITE, RTC_SEC, D, 7)) || EFI_ERROR (RtcUpdate (WUDR))) {
    return 4;
  }

  return 0;
}

STATIC
UINT64
Uptime (
  UINT64  *Nanoseconds
  )
{
  UINT64  Freq = GetPerformanceCounterProperties (NULL, NULL);
  UINT64  Rem  = 0;
  UINT64  S    = Freq ? DivU64x64Remainder (GetPerformanceCounter (), Freq, &Rem) : 0;

  if (Nanoseconds != NULL) {
    *Nanoseconds = Freq ? DivU64x64Remainder (MultU64x64 (Rem, 1000000000U), Freq, NULL) : 0;
  }

  return S;
}

EFI_STATUS
EFIAPI
LibGetTime (
  OUT EFI_TIME               *Time,
  OUT EFI_TIME_CAPABILITIES  *Capabilities
  )
{
  UINT64  Ns;
  UINT64  Epoch;

  if (Time == NULL) {
    return EFI_INVALID_PARAMETER;
  }

  Epoch = mEpochAtZero + Uptime (&Ns);
  if (mTimeZone != EFI_UNSPECIFIED_TIMEZONE) {
    Epoch += mTimeZone * SEC_PER_MIN;
  }

  if ((mDaylight & EFI_TIME_IN_DAYLIGHT) != 0) {
    Epoch += SEC_PER_HOUR;
  }

  EpochToEfiTime ((UINTN)Epoch, Time);
  Time->Nanosecond = (UINT32)Ns;
  Time->TimeZone   = mTimeZone;
  Time->Daylight   = mDaylight;
  if (Capabilities != NULL) {
    Capabilities->Accuracy   = 0;
    Capabilities->Resolution = 1;
    Capabilities->SetsToZero = FALSE;
  }

  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
LibSetTime (
  IN EFI_TIME  *Time
  )
{
  UINT64  Epoch, Up;

  if (!IsTimeValid (Time)) {
    return EFI_INVALID_PARAMETER;
  }

  Epoch = EfiTimeToEpoch (Time);
  if ((Time->TimeZone != EFI_UNSPECIFIED_TIMEZONE) && (Epoch > (UINT64)(Time->TimeZone * SEC_PER_MIN))) {
    Epoch -= Time->TimeZone * SEC_PER_MIN;
  }

  if (((Time->Daylight & EFI_TIME_IN_DAYLIGHT) != 0) && (Epoch > SEC_PER_HOUR)) {
    Epoch -= SEC_PER_HOUR;
  }

  Up           = Uptime (NULL);
  mEpochAtZero = Epoch > Up ? Epoch - Up : 0;
  mTimeZone    = Time->TimeZone;
  mDaylight    = Time->Daylight;
  if (mAcpm && (mRuntimeMmio || !EfiAtRuntime ())) {
    (VOID)WritePmicRtc (Epoch);           /* the in-memory clock is right either way */
  }

  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
LibGetWakeupTime (
  OUT BOOLEAN   *Enabled,
  OUT BOOLEAN   *Pending,
  OUT EFI_TIME  *Time
  )
{
  return EFI_UNSUPPORTED;
}

EFI_STATUS
EFIAPI
LibSetWakeupTime (
  IN  BOOLEAN   Enabled,
  OUT EFI_TIME  *Time
  )
{
  return EFI_UNSUPPORTED;
}

STATIC
VOID
EFIAPI
VirtualNotifyEvent (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  EfiConvertPointer (0x0, (VOID **)&mMbox);
  EfiConvertPointer (0x0, (VOID **)&mSram);
}

EFI_STATUS
EFIAPI
LibRtcInitialize (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  UINT64  Now = 0;
  UINT64  Up  = Uptime (NULL);

  mAcpm = !EFI_ERROR (AcpmInit (2));
  if (mAcpm) {
    Now = ReadPmicRtc ();
  } else {
    DEBUG ((DEBUG_ERROR, "RTC: ACPM channel 2 not found\n"));
  }

  if (Now < (UINT64)BUILD_EPOCH) {
    DEBUG ((DEBUG_INFO, "RTC: starting at the build time\n"));
    Now = BUILD_EPOCH;
  }

  mEpochAtZero = Now > Up ? Now - Up : 0;

  /* The mailbox and the SRAM are in the platform's MMIO resource (GCD memory-mapped I/O, uncached): mark them
     runtime so SetTime can reach the PMIC once the OS runs. */
  if (mAcpm &&
      !EFI_ERROR (gDS->SetMemorySpaceAttributes (MBOX_BASE, MBOX_SIZE, EFI_MEMORY_UC | EFI_MEMORY_RUNTIME)) &&
      !EFI_ERROR (gDS->SetMemorySpaceAttributes (SRAM_BASE, SRAM_SIZE, EFI_MEMORY_UC | EFI_MEMORY_RUNTIME)) &&
      !EFI_ERROR (
         gBS->CreateEventEx (
                EVT_NOTIFY_SIGNAL,
                TPL_NOTIFY,
                VirtualNotifyEvent,
                NULL,
                &gEfiEventVirtualAddressChangeGuid,
                &mVirtualEvent
                )
         ))
  {
    mRuntimeMmio = TRUE;
    DEBUG ((DEBUG_INFO, "RTC: SetTime will write the PMIC\n"));
  } else if (mAcpm) {
    DEBUG ((DEBUG_ERROR, "RTC: no runtime access to ACPM, SetTime will not reach the PMIC\n"));
  }

  return EFI_SUCCESS;
}

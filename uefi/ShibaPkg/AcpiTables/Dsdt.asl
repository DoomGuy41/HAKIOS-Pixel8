/** @file
  DSDT for the Pixel 8 (shiba). Processors only for now; devices come with their drivers (UFS next).
  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
DefinitionBlock ("Dsdt.aml", "DSDT", 2, "GOOGLE", "SHIBA   ", 1)
{
  Scope (\_SB)
  {
    //
    // Platform-wide _OSC (UUID 0811B06E-..., revision 1; bits as in Linux include/linux/acpi.h OSC_SB_*): grants what
    // the OS asks among _PPC _OST (1), CPPC (5), CPPC v2 (6), platform-coordinated LPI (7), CPPC diverse highest (12)
    // and CPPC registers in any address space (14, ours are SystemMemory). Not OS-initiated LPI (8): BL31's PSCI is
    // platform-coordinated. Added for CPPC (boots 169-170: no _OSC, Windows ignored _PSS and _CPC).
    //
    Method (_OSC, 4, Serialized)
    {
      CreateDWordField (Arg3, 0, CDW1)
      If (Arg0 == ToUUID ("0811b06e-4a27-44f9-8d60-3cbbc22e7b48")) {
        If (Arg1 != One) {
          CDW1 |= 0x08                  // unrecognized revision
          Return (Arg3)
        }
        CreateDWordField (Arg3, 4, CDW2)
        Local0 = CDW2 & 0x50E2
        If (Local0 != CDW2) {
          CDW1 |= 0x10                  // capabilities masked
        }
        CDW2 = Local0
        Return (Arg3)
      }
      CDW1 |= 0x04                      // unrecognized UUID
      Return (Arg3)
    }
    //
    // Processor performance control (ACPI CPPC, _CPC revision 3, read by Windows' processor driver fxppm.sys), so
    // Windows runs its own load-based governor. Plain P-states (_PSS/_PCT) were tried first (boot 169): Windows read
    // the frequencies but reported performance state type "None" and never wrote _PCT. Unit: MHz. Per cluster
    // (zuma-cpu.dtsi exynos-acme domains, ACPM's fvmap levels in the monitor's boot log): highest = the fvmap's top
    // (the user's overclock, MON_OC), nominal = reference = Google's DT max-freq, lowest = lowest nonlinear = the
    // fvmap's lowest. Registers: words in the monitor's trapped page (win/monitor/dvfs.c pp_mmio): Desired
    // Performance 0x13301100 + 4n, CPPC Enable 0x13301140 + 4n, Performance Limited 0x13301180 + 4n, Reference
    // counter 0x13301200 + 8n (the system counter), Delivered counter 0x13301280 + 8n (scaled by the applied rate).
    // The monitor applies Desired Performance through ACPM under its thermal cap and moves MIF, DSU and BCI with
    // Google's tables. _PSD: one domain per cluster (cores 0-3 = 1, 4-7 = 2, 8 = 3), HW_ALL coordination (Windows
    // still writes one value per domain, to all its cores; the monitor runs the cluster at the highest). The A510s
    // stuck at their top in boots 172-176 were Windows' hybrid policy, not these objects: HETEROCLASS0FLOORPERF and
    // HETEROCLASS1INITIALPERF, set to 0 by win/wlan/setup.ps1 part 0e.
    // fxppm.sys (26100) parses revision 3 with a fixed type per element: counter wraparound must be a Buffer (boot
    // 171 WPP trace: "_CPC CounterWraparound INTEGER" refused, event 54 "CPPC disabled: firmware problem"), so the
    // optional elements are null registers (wraparound: none; autonomous selection: no; reference performance:
    // nominal, which our counters use).
    // Not usable here: the cores' Activity Monitors as FFH counters (fxppm's AmuHardwareFeedback, tried in native20-23,
    // docs/WINDOWS.md "CPPC feedback from the cores' Activity Monitors"): zuma's AMEVCNTR01 ("constant" cycles)
    // counts the core clock like AMEVCNTR00, so Windows saw delivered = reference.
    //
    //
    // Processor idle states (ACPI _LPI, Arm FFH entry method: the Register address is the PSCI CPU_SUSPEND power_state,
    // 0xFFFFFFFF = WFI). zuma-cpu.dtsi has one state per cluster, "c2" = core power down (arm,psci-suspend-param
    // 0x0010000, local-timer-stop) with entry/exit latency and minimum residency per cluster. CPU0 gets WFI only: the
    // EL2 monitor runs its periodic work there and wakes the other cores before their timer deadline (their timer
    // stops in C2; the monitor keeps the GTDT's always-on promise, win/monitor/monitor.c sus_deadline).
    //
    Device (CPU0) {
      Name (_HID, "ACPI0007") Name (_UID, 0)
      Name (_LPI, Package () {
        0, 0, 1,                        // revision, level id, count
        Package () {                    // WFI (clock gated)
          1, 1, 1, 0, 0, 0,             // min residency us, wake latency us, enabled, context lost, counter Hz, parent
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0xFFFFFFFF, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "WFI"
        }
      })
      Name (_CPC, Package () {
        23, 3,                          // entries, revision
        2253, 1704, 324, 324,           // highest, nominal, lowest nonlinear, lowest performance (MHz)
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // guaranteed: nominal
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301100, 3) },   // desired performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // minimum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // maximum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reduction tolerance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // time window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // counter wraparound: none
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301200, 4) },   // reference counter
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301280, 4) },   // delivered counter
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301180, 3) },   // performance limited
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301140, 3) },   // CPPC enable
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous selection: no
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous activity window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // energy performance preference
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reference performance: nominal
        324, 1704                      // lowest, nominal frequency (MHz)
      })
      Name (_PSD, Package () { Package () { 5, 0, 1, 0xFE, 4 } })   // entries, revision, domain, HW_ALL, cores
    }
    Device (CPU1) {
      Name (_HID, "ACPI0007") Name (_UID, 1)
      Name (_LPI, Package () {
        0, 0, 2,
        Package () {                    // WFI (clock gated)
          1, 1, 1, 0, 0, 0,             // min residency us, wake latency us, enabled, context lost, counter Hz, parent
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0xFFFFFFFF, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "WFI"
        },
        Package () {                    // C2: core powered down (PSCI CPU_SUSPEND 0x10000)
          2000, 330, 1, 1, 0, 0,       // DT min-residency, entry + exit latency + 100 us, core context lost
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0x00010000, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "C2"
        }
      })
      Name (_CPC, Package () {
        23, 3,                          // entries, revision
        2253, 1704, 324, 324,           // highest, nominal, lowest nonlinear, lowest performance (MHz)
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // guaranteed: nominal
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301104, 3) },   // desired performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // minimum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // maximum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reduction tolerance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // time window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // counter wraparound: none
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301208, 4) },   // reference counter
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301288, 4) },   // delivered counter
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301184, 3) },   // performance limited
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301144, 3) },   // CPPC enable
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous selection: no
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous activity window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // energy performance preference
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reference performance: nominal
        324, 1704                      // lowest, nominal frequency (MHz)
      })
      Name (_PSD, Package () { Package () { 5, 0, 1, 0xFE, 4 } })   // entries, revision, domain, HW_ALL, cores
    }
    Device (CPU2) {
      Name (_HID, "ACPI0007") Name (_UID, 2)
      Name (_LPI, Package () {
        0, 0, 2,
        Package () {                    // WFI (clock gated)
          1, 1, 1, 0, 0, 0,             // min residency us, wake latency us, enabled, context lost, counter Hz, parent
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0xFFFFFFFF, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "WFI"
        },
        Package () {                    // C2: core powered down (PSCI CPU_SUSPEND 0x10000)
          2000, 330, 1, 1, 0, 0,       // DT min-residency, entry + exit latency + 100 us, core context lost
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0x00010000, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "C2"
        }
      })
      Name (_CPC, Package () {
        23, 3,                          // entries, revision
        2253, 1704, 324, 324,           // highest, nominal, lowest nonlinear, lowest performance (MHz)
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // guaranteed: nominal
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301108, 3) },   // desired performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // minimum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // maximum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reduction tolerance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // time window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // counter wraparound: none
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301210, 4) },   // reference counter
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301290, 4) },   // delivered counter
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301188, 3) },   // performance limited
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301148, 3) },   // CPPC enable
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous selection: no
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous activity window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // energy performance preference
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reference performance: nominal
        324, 1704                      // lowest, nominal frequency (MHz)
      })
      Name (_PSD, Package () { Package () { 5, 0, 1, 0xFE, 4 } })   // entries, revision, domain, HW_ALL, cores
    }
    Device (CPU3) {
      Name (_HID, "ACPI0007") Name (_UID, 3)
      Name (_LPI, Package () {
        0, 0, 2,
        Package () {                    // WFI (clock gated)
          1, 1, 1, 0, 0, 0,             // min residency us, wake latency us, enabled, context lost, counter Hz, parent
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0xFFFFFFFF, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "WFI"
        },
        Package () {                    // C2: core powered down (PSCI CPU_SUSPEND 0x10000)
          2000, 330, 1, 1, 0, 0,       // DT min-residency, entry + exit latency + 100 us, core context lost
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0x00010000, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "C2"
        }
      })
      Name (_CPC, Package () {
        23, 3,                          // entries, revision
        2253, 1704, 324, 324,           // highest, nominal, lowest nonlinear, lowest performance (MHz)
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // guaranteed: nominal
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x1330110C, 3) },   // desired performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // minimum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // maximum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reduction tolerance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // time window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // counter wraparound: none
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301218, 4) },   // reference counter
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301298, 4) },   // delivered counter
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x1330118C, 3) },   // performance limited
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x1330114C, 3) },   // CPPC enable
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous selection: no
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous activity window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // energy performance preference
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reference performance: nominal
        324, 1704                      // lowest, nominal frequency (MHz)
      })
      Name (_PSD, Package () { Package () { 5, 0, 1, 0xFE, 4 } })   // entries, revision, domain, HW_ALL, cores
    }
    Device (CPU4) {
      Name (_HID, "ACPI0007") Name (_UID, 4)
      Name (_LPI, Package () {
        0, 0, 2,
        Package () {                    // WFI (clock gated)
          1, 1, 1, 0, 0, 0,             // min residency us, wake latency us, enabled, context lost, counter Hz, parent
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0xFFFFFFFF, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "WFI"
        },
        Package () {                    // C2: core powered down (PSCI CPU_SUSPEND 0x10000)
          2500, 440, 1, 1, 0, 0,       // DT min-residency, entry + exit latency + 100 us, core context lost
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0x00010000, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "C2"
        }
      })
      Name (_CPC, Package () {
        23, 3,                          // entries, revision
        2600, 2367, 402, 402,           // highest, nominal, lowest nonlinear, lowest performance (MHz)
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // guaranteed: nominal
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301110, 3) },   // desired performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // minimum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // maximum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reduction tolerance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // time window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // counter wraparound: none
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301220, 4) },   // reference counter
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x133012A0, 4) },   // delivered counter
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301190, 3) },   // performance limited
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301150, 3) },   // CPPC enable
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous selection: no
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous activity window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // energy performance preference
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reference performance: nominal
        402, 2367                      // lowest, nominal frequency (MHz)
      })
      Name (_PSD, Package () { Package () { 5, 0, 2, 0xFE, 4 } })   // entries, revision, domain, HW_ALL, cores
    }
    Device (CPU5) {
      Name (_HID, "ACPI0007") Name (_UID, 5)
      Name (_LPI, Package () {
        0, 0, 2,
        Package () {                    // WFI (clock gated)
          1, 1, 1, 0, 0, 0,             // min residency us, wake latency us, enabled, context lost, counter Hz, parent
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0xFFFFFFFF, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "WFI"
        },
        Package () {                    // C2: core powered down (PSCI CPU_SUSPEND 0x10000)
          2500, 440, 1, 1, 0, 0,       // DT min-residency, entry + exit latency + 100 us, core context lost
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0x00010000, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "C2"
        }
      })
      Name (_CPC, Package () {
        23, 3,                          // entries, revision
        2600, 2367, 402, 402,           // highest, nominal, lowest nonlinear, lowest performance (MHz)
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // guaranteed: nominal
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301114, 3) },   // desired performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // minimum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // maximum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reduction tolerance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // time window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // counter wraparound: none
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301228, 4) },   // reference counter
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x133012A8, 4) },   // delivered counter
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301194, 3) },   // performance limited
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301154, 3) },   // CPPC enable
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous selection: no
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous activity window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // energy performance preference
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reference performance: nominal
        402, 2367                      // lowest, nominal frequency (MHz)
      })
      Name (_PSD, Package () { Package () { 5, 0, 2, 0xFE, 4 } })   // entries, revision, domain, HW_ALL, cores
    }
    Device (CPU6) {
      Name (_HID, "ACPI0007") Name (_UID, 6)
      Name (_LPI, Package () {
        0, 0, 2,
        Package () {                    // WFI (clock gated)
          1, 1, 1, 0, 0, 0,             // min residency us, wake latency us, enabled, context lost, counter Hz, parent
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0xFFFFFFFF, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "WFI"
        },
        Package () {                    // C2: core powered down (PSCI CPU_SUSPEND 0x10000)
          2500, 440, 1, 1, 0, 0,       // DT min-residency, entry + exit latency + 100 us, core context lost
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0x00010000, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "C2"
        }
      })
      Name (_CPC, Package () {
        23, 3,                          // entries, revision
        2600, 2367, 402, 402,           // highest, nominal, lowest nonlinear, lowest performance (MHz)
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // guaranteed: nominal
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301118, 3) },   // desired performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // minimum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // maximum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reduction tolerance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // time window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // counter wraparound: none
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301230, 4) },   // reference counter
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x133012B0, 4) },   // delivered counter
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301198, 3) },   // performance limited
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301158, 3) },   // CPPC enable
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous selection: no
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous activity window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // energy performance preference
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reference performance: nominal
        402, 2367                      // lowest, nominal frequency (MHz)
      })
      Name (_PSD, Package () { Package () { 5, 0, 2, 0xFE, 4 } })   // entries, revision, domain, HW_ALL, cores
    }
    Device (CPU7) {
      Name (_HID, "ACPI0007") Name (_UID, 7)
      Name (_LPI, Package () {
        0, 0, 2,
        Package () {                    // WFI (clock gated)
          1, 1, 1, 0, 0, 0,             // min residency us, wake latency us, enabled, context lost, counter Hz, parent
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0xFFFFFFFF, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "WFI"
        },
        Package () {                    // C2: core powered down (PSCI CPU_SUSPEND 0x10000)
          2500, 440, 1, 1, 0, 0,       // DT min-residency, entry + exit latency + 100 us, core context lost
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0x00010000, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "C2"
        }
      })
      Name (_CPC, Package () {
        23, 3,                          // entries, revision
        2600, 2367, 402, 402,           // highest, nominal, lowest nonlinear, lowest performance (MHz)
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // guaranteed: nominal
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x1330111C, 3) },   // desired performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // minimum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // maximum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reduction tolerance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // time window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // counter wraparound: none
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301238, 4) },   // reference counter
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x133012B8, 4) },   // delivered counter
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x1330119C, 3) },   // performance limited
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x1330115C, 3) },   // CPPC enable
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous selection: no
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous activity window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // energy performance preference
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reference performance: nominal
        402, 2367                      // lowest, nominal frequency (MHz)
      })
      Name (_PSD, Package () { Package () { 5, 0, 2, 0xFE, 4 } })   // entries, revision, domain, HW_ALL, cores
    }
    Device (CPU8) {
      Name (_HID, "ACPI0007") Name (_UID, 8)
      Name (_LPI, Package () {
        0, 0, 2,
        Package () {                    // WFI (clock gated)
          1, 1, 1, 0, 0, 0,             // min residency us, wake latency us, enabled, context lost, counter Hz, parent
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0xFFFFFFFF, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "WFI"
        },
        Package () {                    // C2: core powered down (PSCI CPU_SUSPEND 0x10000)
          3500, 555, 1, 1, 0, 0,       // DT min-residency, entry + exit latency + 100 us, core context lost
          ResourceTemplate () { Register (FFixedHW, 32, 0, 0x00010000, 3) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },
          "C2"
        }
      })
      Name (_CPC, Package () {
        23, 3,                          // entries, revision
        3015, 2914, 500, 500,           // highest, nominal, lowest nonlinear, lowest performance (MHz)
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // guaranteed: nominal
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301120, 3) },   // desired performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // minimum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // maximum performance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reduction tolerance
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // time window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // counter wraparound: none
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x13301240, 4) },   // reference counter
        ResourceTemplate () { Register (SystemMemory, 64, 0, 0x133012C0, 4) },   // delivered counter
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x133011A0, 3) },   // performance limited
        ResourceTemplate () { Register (SystemMemory, 32, 0, 0x13301160, 3) },   // CPPC enable
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous selection: no
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // autonomous activity window
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // energy performance preference
        ResourceTemplate () { Register (SystemMemory, 0, 0, 0, 0) },            // reference performance: nominal
        500, 2914                      // lowest, nominal frequency (MHz)
      })
      Name (_PSD, Package () { Package () { 5, 0, 3, 0xFE, 1 } })   // entries, revision, domain, HW_ALL, cores
    }

    //
    // UFS host controller (DT ufs@13200000): standard UFSHCI 3.0 registers, SPI 0x1d2 level-high -> GSIV 498.
    // _CLS 01/09/01 (mass storage, UFS, UFSHCI) makes Windows add the compatible ID ACPI\CC_010901, which the
    // inbox driver storufs.sys binds to. DMA is IO-coherent (DT dma-coherent; ABL sets sysreg_ufs 0x710 = 0x13).
    //
#if SHIBA_UFS_NATIVE
    //
    // UFS for our own storport miniport p8ufs.sys (win/ufs): the controller and link as the UEFI leaves them
    // (ShibaUfsHcDxe native mode, Google's vendor steps and CAL, HS-G4 rate B x2), no EL2 monitor. Range 0: UFSHCI
    // registers and zuma's vendor HCI block (0x13201100: PRDT entry size, UTRL nexus type); range 1: the 16 MB DMA
    // workspace (reserved memory, Shiba.h SHIBA_UFS_WS_BASE) holding the request lists the UEFI hands over. No _CID
    // or _CLS: storufs must not bind.
    //
    Device (UFS0)
    {
      Name (_HID, "GOOG8002")
      Name (_UID, 0)
      Name (_CCA, 1)
      Method (_STA, 0) { Return (0x0F) }
      Name (_CRS, ResourceTemplate ()
      {
        Memory32Fixed (ReadWrite, 0x13200000, 0x00002000)
        Memory32Fixed (ReadWrite, 0x8C700000, 0x01000000)
        Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive) { 498 }
      })
    }
#else
    //
    // Placeholder for p8ufs.sys while storufs runs the disk: the same instance path as native mode's UFS0
    // (ACPI\GOOG8002\0), so Windows installs p8ufs on it during a normal session and binds it at the next native
    // boot (a device first seen at boot got no driver: boot 160, INACCESSIBLE_BOOT_DEVICE). Its one page of the
    // workspace is less than p8ufs needs, so p8ufs declines it (SP_RETURN_NOT_FOUND) without touching anything.
    //
    Device (UFSN)
    {
      Name (_HID, "GOOG8002")
      Name (_UID, 0)
      Method (_STA, 0) { Return (0x0F) }
      Name (_CRS, ResourceTemplate () { Memory32Fixed (ReadWrite, 0x8C700000, 0x00001000) })
    }
    Device (UFS0)
    {
      Name (_HID, "GOOG8001")
      Name (_CID, "CC_010901")          // storufs.inf generic entry ACPI\CC_010901 (same IDs as the QEMU SSDT)
      Name (_UID, 0)
      Name (_CLS, Package () { 0x01, 0x09, 0x01 })
      Name (_CCA, 1)
      // Bring-up markers: 0x13200FF0 lies in the UFSHCI page the EL2 monitor traps; it logs these writes and drops
      // them (win/monitor), so the log shows which methods Windows evaluates.
      OperationRegion (MBX, SystemMemory, 0x13200FF0, 4)
      Field (MBX, DWordAcc, NoLock, Preserve) { MARK, 32 }
      Method (_STA, 0) { MARK = 0x11; Return (0x0F) }
      Method (_CRS, 0)
      {
        MARK = 0x22
        // storufs FeatureFlags bit 28 (Enum\ACPI\GOOG8001\0\Device Parameters) takes range 0 as the vendor block
        // of its DesignWare path (a reset sequence at +0 and +0x200, see docs/WINDOWS.md) and range 1 as UFSHCI.
        // Range 0 is the unused upper half of the UFSHCI page: the EL2 monitor traps it, logs and drops the writes
        // (zuma's real vendor block, set up by Google's CAL in the monitor, must not be touched by Windows).
        Return (ResourceTemplate ()
        {
          Memory32Fixed (ReadWrite, 0x13200800, 0x00000700)
          Memory32Fixed (ReadWrite, 0x13200000, 0x00000200)
          Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive) { 498 }
        })
      }
      Method (_PS0, 0) { MARK = 0x33 }
      Method (_PS3, 0) { MARK = 0x44 }
    }
#endif

    //
    // Touch screen: an xHCI controller emulated by the EL2 monitor (win/monitor/xhci.c) with one USB HID touch
    // screen on its single port, fed by the Goodix touch IC. The register page 0x13300000 is unused on the phone
    // (absent from Linux's /proc/iomem) and unmapped in stage 2, so every access traps to the monitor. Interrupt:
    // SPI 0x198 -> GSIV 440, the line of the touch SPI controller (USI2), which the monitor runs without interrupts;
    // the monitor raises it through GICD_ISPENDR, so it is edge-triggered. Windows binds its inbox usbxhci.sys
    // (ACPI\PNP0D10) and HID touch stack without any driver install.
    //
    //
    // Battery and AC adapter: the EL2 monitor (win/monitor/battery.c) reads the MAX77759 fuel gauge and charger
    // over I2C every 5 s and serves the values in the register page 0x13301000 (unmapped in stage 2, every read
    // traps to the monitor). GED0's interrupt (SPI 658 -> GSIV 690, the line of hsi2c@10CA0000, disabled on this
    // phone) is raised by the monitor when the charger state, the charge state or the percentage changes.
    //
    //
    // Who reads the battery: the monitor (BAT0/ADP0 above the trapped page) or our battery miniclass driver
    // p8batt.sys (win/batt, BAT1 below), by the monitor's flag at 0x13301044 (1 = built with MON_BAT=0).
    //
    OperationRegion (BFLG, SystemMemory, 0x13301044, 4)
    Field (BFLG, DWordAcc, NoLock, Preserve) { BDRV, 32 }
    Device (BAT1)
    {
      Name (_HID, "GOOG8030")
      Name (_UID, 0)
      Method (_STA, 0) { If (BDRV == 1) { Return (0x1F) } Return (0) }
      Name (_CRS, ResourceTemplate ()
      {
        Memory32Fixed (ReadWrite, 0x10CB0000, 0x00001000)   // hsi2c@10CB0000 (USI11): gauge 0x36, charger 0x69, TCPC 0x25
        Memory32Fixed (ReadWrite, 0x10C21000, 0x00001000)   // its USI's syscon page (SW_CONF at +0x0C)
      })
    }

    Device (BAT0)
    {
      Name (_HID, EISAID ("PNP0C0A"))
      Name (_UID, 1)
      OperationRegion (BTRG, SystemMemory, 0x13301000, 0x40)
      Field (BTRG, DWordAcc, NoLock, Preserve)
      {
        MAGI, 32, BSTA, 32, BRAT, 32, BREM, 32, BVOL, 32, BFCC, 32, BDES, 32, BCYC, 32,
        ACON, 32, BSOC, 32, BTMP, 32, BVLD, 32, BDVO, 32
      }
      Name (PBIX, Package (20)
      {
        0,              // revision 0
        1,              // power unit: mA, mAh
        4485,           // design capacity (DT google,chg-battery-capacity; replaced by the gauge's value)
        4485,           // last full charge capacity
        1,              // rechargeable
        3870,           // design voltage, mV (replaced by the monitor's value)
        448,            // warning capacity
        150,            // low capacity
        0,              // cycle count
        95000,          // measurement accuracy (95 %)
        0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF,
        1, 1,           // granularity
        "Pixel 8",
        "",
        "LION",
        "Google"
      })
      Name (PBST, Package (4) { 0, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF })
      Method (_STA, 0) { If (\_SB.BDRV == 1) { Return (0) } Return (0x1F) }   // p8batt.sys owns it (MON_BAT=0)
      Method (_BIX, 0, Serialized)
      {
        If (BVLD)
        {
          PBIX[2] = BDES
          PBIX[3] = BFCC
          PBIX[5] = BDVO
          PBIX[6] = BDES / 10
          PBIX[7] = BDES / 30
          PBIX[8] = BCYC
        }
        Return (PBIX)
      }
      Method (_BST, 0, Serialized)
      {
        If (BVLD)
        {
          PBST[0] = BSTA
          PBST[1] = BRAT
          PBST[2] = BREM
          PBST[3] = BVOL
        }
        Return (PBST)
      }
      Name (_PCL, Package () { \_SB })
    }

    Device (ADP0)
    {
      Name (_HID, "ACPI0003")
      Name (_UID, 0)
      Method (_STA, 0) { If (\_SB.BDRV == 1) { Return (0) } Return (0x0F) }
      Method (_PSR, 0) { Return (\_SB.BAT0.ACON) }
      Name (_PCL, Package () { \_SB })
    }

    Device (GED0)
    {
      Name (_HID, "ACPI0013")
      Name (_UID, 0)
      Name (_CRS, ResourceTemplate ()
      {
        Interrupt (ResourceConsumer, Edge, ActiveHigh, Exclusive) { 690 }
      })
      Method (_EVT, 1)
      {
        If (Arg0 == 690)
        {
          Notify (\_SB.ADP0, 0x80)
          Notify (\_SB.BAT0, 0x80)
        }
      }
    }

    //
    // Wi-Fi: Broadcom BCM4398 behind PCIe channel 1, driven by our own driver (win/wlan, p8wlan.sys, KMDF +
    // WiFiCx), not through Windows' PCI bus: the DesignWare root complex has no ECAM, so the driver maps the RC
    // blocks and the outbound window itself. Ranges in the order the driver expects (DT pcie@13120000 reg + ranges,
    // pinctrl@13040000, PMU): 0 elbi, 1 soc, 2 udbg, 3 phy, 4 dbi (with the iATU at +0x300000), 5 pcs, 6 outbound
    // window (BARs at 0x60000000, config at 0x60ffe000), 7 gph3 pins (PERST, CLKREQ, WL_REG_ON), 8 PMU page with the
    // PCIe PHY isolation register (written through the BL31 SMC, read directly). Interrupts: the RC's lines (DT
    // 0x1b7, 0x1b9-0x1bd), unused while the driver polls. Not DMA-coherent (_CCA 0): the rings are uncached memory.
    // Present only in images built with MON_WIFI=0 (the monitor then leaves the chip alone): \_SB.WLN0._STA reads
    // the monitor's flag through the battery register page (offset 0x40).
    //
    Device (WLN0)
    {
      Name (_HID, "GOOG8020")
      Name (_UID, 0)
      Name (_CCA, 0)
      OperationRegion (WFLG, SystemMemory, 0x13301040, 4)
      Field (WFLG, DWordAcc, NoLock, Preserve) { DRVW, 32 }
      Method (_STA, 0) { If (DRVW == 1) { Return (0x0F) } Return (0x00) }
      Name (_CRS, ResourceTemplate ()
      {
        Memory32Fixed (ReadWrite, 0x13120000, 0x00002000)
        Memory32Fixed (ReadWrite, 0x13130000, 0x00005000)
        Memory32Fixed (ReadWrite, 0x13150000, 0x0000D000)
        Memory32Fixed (ReadWrite, 0x13160000, 0x00003000)
        Memory32Fixed (ReadWrite, 0x13400000, 0x00381000)
        Memory32Fixed (ReadWrite, 0x13140000, 0x00005000)
        Memory32Fixed (ReadWrite, 0x60000000, 0x01000000)
        Memory32Fixed (ReadWrite, 0x13040000, 0x00001000)
        Memory32Fixed (ReadWrite, 0x15463000, 0x00001000)
        Interrupt (ResourceConsumer, Level, ActiveHigh, Shared) { 471 }
      })
    }

    Device (XHC0)
    {
      Name (_HID, "PNP0D10")
      Name (_UID, 0)
      Name (_CCA, 1)
      Name (_CRS, ResourceTemplate ()
      {
        Memory32Fixed (ReadWrite, 0x13300000, 0x00001000)
        Interrupt (ResourceConsumer, Edge, ActiveHigh, Exclusive) { 440 }
      })
      Device (RHUB)
      {
        Name (_ADR, 0)
        Device (PRT1)
        {
          Name (_ADR, 1)
          Name (_UPC, Package () { 0xFF, 0xFF, 0, 0 })   // connectable, internal (proprietary) connector
          Name (_PLD, Package () { ToPLD (PLD_Revision = 0x2, PLD_UserVisible = 0x0, PLD_Dock = 0x0, PLD_Lid = 0x0,
                                          PLD_Panel = "FRONT", PLD_Ejectable = 0x0) })
        }
      }
    }

    //
    // Touch screen: the monitor's emulated USB HID device on XHC0 port 1, or our HID source driver p8touch.sys
    // (win/touch) when the monitor is built with MON_TOUCH=0 (flag at 0x13301048 = 1; p8touch also powers the IC up
    // through ACPM). Goodix GT9916 on HSI0 USI2 SPI; IRQ gpn0-0, a wakeup EINT with its own GIC SPI 0 (zuma.dtsi
    // pinctrl@15060000, dt-bindings zuma.h IRQ_ALIVE_CUSTOM_EINT0, level high).
    //
    OperationRegion (TFLG, SystemMemory, 0x13301048, 4)
    Field (TFLG, DWordAcc, NoLock, Preserve) { TDRV, 32 }
    Device (TCH1)
    {
      Name (_HID, "GOOG8031")
      Name (_UID, 0)
      Method (_STA, 0) { If (TDRV == 1) { Return (0x0F) } Return (0) }
      Name (_CRS, ResourceTemplate ()
      {
        Memory32Fixed (ReadWrite, 0x111D0000, 0x00001000)   // spi@111D0000 (USI2): Goodix GT9916
        Memory32Fixed (ReadWrite, 0x15060000, 0x00001000)   // pinctrl@15060000 (GPIO_CUSTOM_ALIVE): gpn0 EINT
        Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive) { 32 }
      })
    }

    //
    // Bluetooth: the monitor's emulated USB controller on XHC0 port 2, or our UART transport p8bt.sys (win/bt, a bus
    // driver whose child binds BthMini.sys) when the monitor is built with MON_BT=2 (flag at 0x1330104C = 1; p8bt
    // powers the chip and loads its patch). UART18 = serial@155D0000 (zuma-usi.dtsi
    // serial_18), GIC SPI IRQ_APM_USI1_UART_INT_ALIVE = 71 (dt-bindings zuma.h), level high -> GSIV 103.
    //
    OperationRegion (BTFL, SystemMemory, 0x1330104C, 4)
    Field (BTFL, DWordAcc, NoLock, Preserve) { BDRB, 32 }
    Device (BTH1)
    {
      Name (_HID, "GOOG8032")
      Name (_UID, 0)
      Method (_STA, 0) { If (BDRB == 1) { Return (0x0F) } Return (0) }
      Name (_CRS, ResourceTemplate ()
      {
        Memory32Fixed (ReadWrite, 0x155D0000, 0x00001000)
        Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive) { 103 }
      })
    }

    //
    // Speaker and microphones: the monitor's emulated USB Audio device on XHC0, or our ACX driver p8audio.sys
    // (win/audio) when the monitor is built with MON_AUDIO=0 (flag at 0x13301050 = 1). The driver starts the AoC
    // (GSA mailbox, Trusty hwmgr through FF-A), sets the two cs35l41 amps up over spi@111C0000 (HSI0 USI1) and
    // streams through the AoC's audio_playback1 / audio_capture0 rings (carveout 0x94000000, AoC mailboxes
    // 0x15200000-0x15240000), like win/monitor/audio.c. Memory ranges for documentation; it maps them itself.
    //
    OperationRegion (AUFL, SystemMemory, 0x13301050, 4)
    Field (AUFL, DWordAcc, NoLock, Preserve) { ADRV, 32 }
    Device (AUD1)
    {
      Name (_HID, "GOOG8033")
      Name (_UID, 0)
      Method (_STA, 0) { If (ADRV == 1) { Return (0x0F) } Return (0) }
      Name (_CRS, ResourceTemplate ()
      {
        Memory32Fixed (ReadWrite, 0x111C0000, 0x00001000)   // spi@111C0000 (USI1): cs35l41 x 2
        Memory32Fixed (ReadWrite, 0x16490000, 0x00001000)   // GSA mailbox (NS)
        Memory32Fixed (ReadWrite, 0x15200000, 0x00050000)   // AoC mailboxes (mailbox-wc)
      })
    }

    //
    // GPU: Mali (arch 11, CSF) at 0x1F000000 for our WDDM driver p8gpu.sys (win/gpu). Resources from Google's DT
    // (zuma-gpu.dtsi mali@1F000000, reg 0x480000; interrupts GIC SPI 347 JOB, 348 MMU, 346 GPU, level high, here as
    // GSIV = SPI + 32). Not cache coherent (no system-coherency in the DT; kbase runs it with COHERENCY_NONE). The
    // driver maps CMU_G3D (0x1EE00000), the PMU and the S2MPU (0x1EE70000) itself, like the other drivers here.
    //
    Device (GPU0)
    {
      Name (_HID, "GOOG8040")
      Name (_UID, 0)
      Name (_CCA, 0)
      Method (_STA, 0) { Return (0x0F) }
      Name (_CRS, ResourceTemplate ()
      {
        Memory32Fixed (ReadWrite, 0x1F000000, 0x00480000)
        Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive) { 379 }   // JOB
        Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive) { 380 }   // MMU
        Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive) { 378 }   // GPU
#if SHIBA_GPU_DISPLAY
        // GPU_DISPLAY=1 (win/gpu/DISPLAY-PLAN.md): p8gpu.sys is also the display adapter, so the DPU path, the boot
        // framebuffer (which makes dxgkrnl hand this device the POST display) and DECON0's frame start (GSIV 275,
        // connected by the driver itself) move here from DISP, which is left out.
        Memory32Fixed (ReadWrite, 0xFAC00000, 0x01E00000)   // GOP frame + p8gpu's two scan-out buffers (SHIBA_SCANOUT_SIZE)
        Memory32Fixed (ReadWrite, 0x19470000, 0x00006000)
        Memory32Fixed (ReadWrite, 0x19440000, 0x00001000)
        Memory32Fixed (ReadWrite, 0x19900000, 0x00001000)
        Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive) { 275 }   // DECON0 frame start
#endif
      })
    }

    //
    // Display: the DPU path ABL leaves running for the google-bigsurf panel (Google's zuma-drm-dpu.dtsi): DECON0
    // (0x19470000), DSIM0 (0x19440000), DPU_DMA L0 (0x19900000, the plane of DECON0 window 5), and the framebuffer
    // ABL and our GOP scan out (0xFAC00000, 1080x2400 BGRX). The framebuffer in _CRS makes dxgkrnl hand this device
    // the POST display, so p8disp.sys (win/disp, display-only driver) replaces Microsoft Basic Display. Interrupt:
    // DECON0 frame start, SPI 243 (IRQ_DPUB_DECON0_FRAME_START_DPUB) = GSIV 275, level high: the VSync source.
    //
#if !SHIBA_GPU_DISPLAY
    Device (DISP)
    {
      Name (_HID, "GOOG8041")
      Name (_UID, 0)
      Name (_CCA, 0)
      Method (_STA, 0) { Return (0x0F) }
      Name (_CRS, ResourceTemplate ()
      {
        Memory32Fixed (ReadWrite, 0xFAC00000, 0x00A00000)
        Memory32Fixed (ReadWrite, 0x19470000, 0x00006000)
        Memory32Fixed (ReadWrite, 0x19440000, 0x00001000)
        Memory32Fixed (ReadWrite, 0x19900000, 0x00001000)
        Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive) { 275 }
      })
    }
#endif

    //
    // Time and Alarm device, real time only (_GCP bit 2). Windows on ARM64 writes the hardware clock only through
    // an ACPI TAD (ntoskrnl HalSetRealTimeClock -> HalpSetAcpiRealTimeClock -> the TAD driver -> _SRT; it never
    // calls UEFI SetTime, checked 2026-11-29). The clock is the S2MPG14 PMIC's RTC (UTC), reached through ACPM IPC
    // like Google's acpm_mfd.c / rtc-s2mpg14.c and our UEFI's ShibaRealTimeClockLib (which reads it at boot):
    // APM SRAM 0x15700000 (initdata at +0xA000: channel table offset at +8, channel count at +24, 72-byte channel
    // structs), mailbox 0x15110000 (AP_INTCR +0x24, APM_INTGR +0x40), channel 2 (DT s2mpg14mfd), RTC block type 2.
    //
    Device (TAD0)
    {
      Name (_HID, "ACPI000E")
      Name (_UID, 0)
      Name (SEQN, 0)
      Mutex (RTCM, 0)
      Method (_STA, 0) { Return (0x0F) }
      Method (_GCP, 0) { Return (0x04) }

      Method (MRD, 1, Serialized)     // 32-bit read at physical address Arg0
      {
        OperationRegion (R, SystemMemory, Arg0, 4)
        Field (R, DWordAcc, NoLock, Preserve) { V, 32 }
        Return (V)
      }
      Method (MWR, 2, Serialized)     // 32-bit write
      {
        OperationRegion (R, SystemMemory, Arg0, 4)
        Field (R, DWordAcc, NoLock, Preserve) { V, 32 }
        V = Arg1
      }

      // One ACPM IPC on channel 2 (acpm_ipc.c's queue protocol): Arg0..Arg3 = the 4 command words. Returns
      // Package {status (0 = answered), the 4 answer words}.
      Name (CHID, 0)
      Name (QLEN, 0)
      Name (QSIZ, 0)
      Method (AIPC, 4, Serialized)
      {
        Local7 = Package (5) { Ones, 0, 0, 0, 0 }
        If (MRD (0x1570A018) <= 2) { Return (Local7) }
        Local0 = 0x15700000 + MRD (0x1570A008) + 144                // struct ipc_channel of channel 2
        CHID = MRD (Local0)
        QLEN = MRD (Local0 + 52)
        QSIZ = MRD (Local0 + 56)
        If ((CHID > 31) || (QLEN < 3) || (QLEN > 64) || (QSIZ < 16) || (QSIZ > 64)) { Return (Local7) }
        Local2 = 0x15700000 + MRD (Local0 + 20)                     // AP -> APM front
        Local3 = 0x15700000 + MRD (Local0 + 24)                     // AP -> APM buffer
        Local6 = MRD (Local2)
        If (Local6 >= QLEN) { Return (Local7) }
        SEQN++
        If (SEQN >= 64) { SEQN = 1 }
        Local3 += QSIZ * Local6
        MWR (Local3, (Arg0 & ~0x3F0000) | (SEQN << 16))
        MWR (Local3 + 4, Arg1)
        MWR (Local3 + 8, Arg2)
        MWR (Local3 + 12, Arg3)
        MWR (Local2, (Local6 + 1) % QLEN)
        MWR (0x15110040, 1 << CHID)                                 // APM_INTGR
        Local2 = 0x15700000 + MRD (Local0 + 40)                     // APM -> AP rear
        Local3 = 0x15700000 + MRD (Local0 + 44)                     // APM -> AP front
        Local0 = 0x15700000 + MRD (Local0 + 48)                     // APM -> AP buffer
        Local6 = 0
        While (Local6 < 10000)
        {
          While (One)
          {
            Local1 = MRD (Local2)
            If ((Local1 == MRD (Local3)) || (Local1 >= QLEN)) { Break }
            Local4 = Local0 + QSIZ * Local1
            Local5 = (MRD (Local4) >> 16) & 0x3F
            If (Local5 == SEQN)
            {
              Local7 [0] = 0
              Local7 [1] = MRD (Local4)
              Local7 [2] = MRD (Local4 + 4)
              Local7 [3] = MRD (Local4 + 8)
              Local7 [4] = MRD (Local4 + 12)
            }
            MWR (Local2, (Local1 + 1) % QLEN)
            MWR (0x15110024, 1 << CHID)                             // AP_INTCR
            If (Local5 == SEQN) { Return (Local7) }
          }
          Stall (10)
          Local6++
        }
        Return (Local7)
      }

      Method (RRD, 1)                 // RTC register Arg0, or Ones
      {
        Local0 = AIPC (0x200 | Arg0, 0, 0, 0)
        If ((DerefOf (Local0 [0]) != 0) || ((DerefOf (Local0 [2]) >> 24) & 0xFF)) { Return (Ones) }
        Return ((DerefOf (Local0 [2]) >> 8) & 0xFF)
      }
      Method (RWR, 2)                 // write Arg1 to RTC register Arg0: 0 or Ones
      {
        Local0 = AIPC (0x200 | Arg0, 1 | (Arg1 << 8), 0, 0)
        If ((DerefOf (Local0 [0]) != 0) || ((DerefOf (Local0 [2]) >> 24) & 0xFF)) { Return (Ones) }
        Return (0)
      }
      Method (RUPD, 1)                // s2m_rtc_update: RTC_UPDATE with bit Arg0 cleared, 50 us, set, 1 ms
      {
        Local0 = RRD (1)
        If (Local0 == Ones) { Return (Ones) }
        Local0 &= ~(0x05 | Arg0)                                    // never keep FREEZE and RUDR
        If (RWR (1, Local0) == Ones) { Return (Ones) }
        Stall (50)
        If (RWR (1, Local0 | Arg0) == Ones) { Return (Ones) }
        Sleep (1)
        Return (0)
      }

      Method (_GRT, 0, Serialized)
      {
        Local7 = Buffer (16) { 0 }
        CreateWordField (Local7, 0, YEAR)
        CreateByteField (Local7, 2, MONT)
        CreateByteField (Local7, 3, DAYM)
        CreateByteField (Local7, 4, HOUR)
        CreateByteField (Local7, 5, MINU)
        CreateByteField (Local7, 6, SECO)
        CreateByteField (Local7, 7, VALD)
        CreateWordField (Local7, 10, TIMZ)
        TIMZ = 2047                                                 // unspecified: the PMIC holds UTC
        Acquire (RTCM, 0xFFFF)
        Local1 = Ones
        If (RUPD (0x01) == 0)                                       // RUDR: latch the counter
        {
          Local1 = RRD (0)                                          // RTC_CTRL
          Local0 = AIPC (0x206, 3 | (7 << 8), 0, 0)                 // bulk read SEC..YEAR
        }
        Release (RTCM)
        If ((Local1 == Ones) || ((Local1 & 3) != 2)) { Return (Local7) }   // reset RTC: not valid
        If ((DerefOf (Local0 [0]) != 0) || ((DerefOf (Local0 [2]) >> 24) & 0xFF)) { Return (Local7) }
        Local2 = DerefOf (Local0 [3])
        Local3 = DerefOf (Local0 [4])
        SECO = Local2 & 0x7F
        MINU = (Local2 >> 8) & 0x7F
        HOUR = (Local2 >> 16) & 0x1F
        DAYM = Local3 & 0x1F
        MONT = (Local3 >> 8) & 0x0F
        YEAR = 2000 + ((Local3 >> 16) & 0x7F)
        VALD = 1
        Return (Local7)
      }

      Method (_SRT, 1, Serialized)
      {
        CreateWordField (Arg0, 0, YEAR)
        CreateByteField (Arg0, 2, MONT)
        CreateByteField (Arg0, 3, DAYM)
        CreateByteField (Arg0, 4, HOUR)
        CreateByteField (Arg0, 5, MINU)
        CreateByteField (Arg0, 6, SECO)
        If ((YEAR < 2000) || (YEAR > 2127) || (MONT < 1) || (MONT > 12) || (DAYM < 1) || (DAYM > 31) ||
            (HOUR > 23) || (MINU > 59) || (SECO > 59)) { Return (0xFFFFFFFF) }
        // weekday (0 = Sunday), Zeller's congruence; the RTC wants BIT(tm_wday)
        Local0 = MONT
        Local1 = YEAR
        If (Local0 < 3) { Local0 += 12
                          Local1-- }
        Local2 = (DAYM + (13 * (Local0 + 1)) / 5 + (Local1 % 100) + (Local1 % 100) / 4 + (Local1 / 100) / 4 +
                  5 * (Local1 / 100)) % 7                           // 0 = Saturday
        Local2 = (Local2 + 6) % 7
        Local3 = HOUR
        If (HOUR >= 12) { Local3 |= 0x40 }                          // rtc-s2mpg14.c sets the PM bit in 24-hour mode
        Local4 = SECO | (MINU << 8) | (Local3 << 16) | ((1 << Local2) << 24)
        Local5 = DAYM | (MONT << 8) | ((YEAR - 2000) << 16)
        Local6 = 0xFFFFFFFF
        Acquire (RTCM, 0xFFFF)
        Local0 = RRD (0)                                            // RTC_CTRL
        If (Local0 != Ones)
        {
          Local6 = 0
          If ((Local0 & 3) != 2)                                    // reset RTC: s2m_rtc_init_reg's set-up
          {
            If ((RWR (0, 2) == Ones) || (RUPD (0x10) == Ones) || (RWR (0x1C, 222) == Ones)) { Local6 = 0xFFFFFFFF }
          }
          If (Local6 == 0)
          {
            Local1 = AIPC (0x206, 4 | (7 << 8), Local4, Local5)     // bulk write SEC..YEAR
            If ((DerefOf (Local1 [0]) != 0) || ((DerefOf (Local1 [2]) >> 24) & 0xFF) || (RUPD (0x02) == Ones))
            {
              Local6 = 0xFFFFFFFF
            }
          }
        }
        Release (RTCM)
        Return (Local6)
      }
    }
  }
}

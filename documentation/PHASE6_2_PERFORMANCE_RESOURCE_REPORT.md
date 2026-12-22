# VEGAPILOT Phase 6.2 — Performance & Resource Report (Host-Only)

> **Warning:** All timings below are **x86_64 Windows desktop host measurements only**. They must **never** be used to claim VEGA ET1031 / RV32IM soft-float WCET or hardware SRAM compliance.

## 1. Host Execution Measurements

| Metric | Value (x86_64 Host) | Notes |
| :--- | :--- | :--- |
| **SIL step duration (`5,000` ticks = 20 s @ 250 Hz)** | mean `14.28 µs`, p95 `21.30 µs`, p99 `53.50 µs`, max `5147.00 µs` | Windows OS scheduling jitter causes max spike |
| **Python harness `tracemalloc`** | start `515,846 B`, end `677,678 B`, delta `+161,832 B`, peak `678,150 B` | Test harness `durs` list; **0** heap calls in `firmware/` |
| **Python `MavlinkV2Codec` throughput** | `2,000` frames (`42,000 B`) in `833.57 ms` (`2,399 fps`, `0.05 MB/s`) | Byte-by-byte `pymavlink` parser |
| **C99 TX ring backlog (20 s undrained)** | `2,041 B` drained from `2,048 B` ring | Confirms TX saturation without draining (`P62-MS-09`) |

## 2. Host Archive Sizes (x86_64 `-O3`, NOT RV32IM)

| Artifact | Bytes |
| :--- | ---: |
| `libvegapilot_core.a` | `23,564` |
| `libvegapilot_comm.a` | `26,786` |
| `libvegapilot_control.a` | `31,064` |
| `libvegapilot_estimator.a` | `36,590` |
| `libvegapilot_navigation.a` | `27,552` |
| `libvegapilot_drivers.a` | `19,882` |
| `libvegapilot_sensors.a` | `11,910` |
| `libvegapilot_flight_modes.a` | `9,364` |
| `libvegapilot_hal_sim.a` | `7,974` |
| `vegapilot_autopilot_sil.dll` | `200,769` |
| `vegapilot_sil.dll` | `63,868` |

## 3. Target-Specific Work Remaining (Phase 7)

RV32IM cross-compilation (`riscv32-unknown-elf-gcc`), static `.bss`/`.data` SRAM budget (`<= 180 KB`), worst-case stack depth, interrupt latency, PWM timer jitter, and hardware watchdog verification all remain Phase 7 deliverables.

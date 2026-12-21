# VEGAPILOT Project Memory

**Project:** VEGAPILOT — Indigenous Flight Controller & Autonomous Drone Ecosystem  
**Team:** Team VAZA | **Competition:** NIDAR 2026–27 Track 2 — Problem Statement 3 (VEGAPilot)  
**Remote Repo:** https://github.com/adwGlitch/VEGAPILOT.git  

---

## Essential Facts to Remember Across Sessions

1. **Target MCU (ARIES v3 / THEJAS32 / VEGA ET1031):**
   - 32-bit RISC-V `RV32IM` @ 100 MHz, `-mabi=ilp32`, **NO hardware FPU** (soft-float).
   - **256 KB internal SRAM** (`0x0020_0000`–`0x0023_FFFF`) holds **all** `.text`, `.rodata`, `.data`, `.bss`, stack, and heap (`link.lds` / `link1.lds`); SPI3 Flash bootloader loads **initial `250 KB`** (`THEJAS32_Datasheet.pdf` §2.2.5). 2 MB external SPI3 Flash (`U5`) stores boot image.
   - **Verified ARIES v3.0 Hardware Caveats:**
     - **ONLY 2 external UARTs (`UART1`, `UART2`)** (`UART0` wired to `CP2102N` USB-C `J6`). GNSS + Telemetry Radio fill both UARTs -> RC Rx protocol (PPM vs shared MAVLink vs SBUS) is a critical bus risk.
     - **NO DMA and NO Hardware Watchdog** documented in `THEJAS32_Datasheet.pdf`.
     - **NO exposed JTAG header** on ARIES v3.0 (JTAG pins `21–23, 28–30` tied to GND via `1K` or NC).
     - **`GPIO25–31` (`J9`)** are sampled at reset to configure `UART0` boot baud rate — do NOT strap/load with external active circuits.
     - **`I2C2` (`0x1000_1000`)** is reserved internally for on-board I2C ADC `U9` (BSP `wiring_analog.cpp` accesses `ADS1015`, not named in board datasheet).
     - **BSP License Trap:** `riscv-vega/vega-bsp` `libraries/SPI/src/SPI.cpp` and `Wire.cpp` carry **GPL-3.0** headers — NEVER copy them; write original clean-room C99 drivers from datasheet specs.
   - **Firmware static budget:** Strictly `<= 180 KB` (`<= 128 KB` code + `<= 48 KB` static data).
   - **Hardware NOT in hand yet** (awarded to Top 100 teams in Phase 2B). Keep `hal_aries_v3` stubbed/unimplemented and concrete IMU/Baro/RC IC drivers deferred until verified.
   - **BSP Gotcha:** `riscv-vega/vega-bsp` `Servo.cpp` uses blocking `delayMicroseconds(5000)` at 50 Hz — never use it; write non-blocking 400 Hz PWM HAL in Phase 7.
2. **Host Workstation Constraints:**
   - Windows 10 Home x64, Intel Core i3-1005G1 (2C/4T @ 1.20 GHz), **3.8 GB RAM**, 61.77 GB free disk.
   - **PowerShell quirk:** `npm.ps1` is blocked by ExecutionPolicy; always use `npm.cmd` (or `cmd /c npm`). PowerShell 5.1 does not support `&&` (use `;`).
   - **Desktop C99 Toolchain:** `CMake 4.5.1` + `Ninja 1.13.2` (installed via `pip`) and portable `w64devkit` (`MinGW-w64 GCC 16.2.0` at `%LOCALAPPDATA%\Programs\w64devkit\bin`). Build via `.\scripts\build_sim.ps1`.
   - **M1 Safety Policy & HAL Contract:** `vp_hal_pwm_write_us()` is fail-closed via `vp_hal_pwm_set_auth_callback()`. In M1 (prior to M2 closed-loop controllers), only `VP_ARM_ARMED` (with valid non-stale attitude, valid sensors, and `!watchdog_tripped`) authorizes motor writes; `VP_ARM_FAILSAFE_ACTIVE` records supervisory intent (`RTL`/`LAND`) while forcing `1000 us` disarmed outputs, and loss of essential control (`IMU_FAULT`, `ATTITUDE_FAULT`, `ATTITUDE_LIMIT`, `WATCHDOG`, `MISSION_ABORT`) transitions immediately to `VP_ARM_EMERGENCY_STOP`. Timestamps use wraparound-safe `uint32_t` bounds with `<= 4000 us` future skew tolerance. `safety_sup` (`50 Hz`) runs before `fast_ctl` (`250 Hz`), and `vp_safety_fast_check` runs at `250 Hz` (`<= 4 ms` latency) before PWM writes.
   - **M2-B1 Sensor Processing (`firmware/sensors/`):** `vp_lpf` (backward-Euler 1st-order LPF, bumpless start, NaN-safe), `vp_gyro_cal` (stationary `double` accumulators, motion/accel-deviation rejection), `vp_accel_validator` (linear bias/scale + norm/axis bounds), and `vp_imu_proc` (rollover-safe monotonic `dt` + `vp_imu_driver_t` integration).
   - **M2-B2 Attitude Estimation (`firmware/estimator/`):** `vp_quat` (scalar-first Hamilton `[w,x,y,z]`, Body FRD -> World NED, exact exponential-map gyro integration, gimbal-lock-safe ZYX Euler) and `vp_ahrs` (Mahony complementary PI filter, accel gating `[0.5g, 1.5g]`, outage degradation -> fault timeout, optional decoupled NED mag yaw fusion, explicit `VP_YAW_AUTH_RELATIVE_GYRO` vs `VP_YAW_AUTH_MAG_FUSED` authority).
   - **M2-B3 Navigation State Estimation (`firmware/estimator/`):** `vp_baro_proc` (ISA + optional hypsometric alt, LPF alt/climb rate, spike rejection), `vp_gnss_proc` (WGS-84 tangent-plane NED in `double`, outage & jump discontinuity detection), and `vp_nav_est` (complementary — not EKF — multi-rate INS+Baro+GNSS fusion, gravity cancellation `R(q)*f_b + [0,0,+g]`, explicit `altitude_m`/`vertical_vel_mps` Up scalars, sensor disagreement detection, bounded GNSS coast -> fail-closed).
   - **M2-B4.1 Rate & Attitude Control (`firmware/control/`):** `vp_pid` (conditional integration anti-windup, derivative-on-measurement + `vp_lpf` D-filter, rollover-safe `dt`), `vp_rate_ctl` (3-axis rad/s inner loops outputting normalized `[-1, 1]`), and `vp_att_ctl` / `vp_cascaded_ctl_step` (`±180 deg` wrapped tilt/heading outer loops, explicit `vp_yaw_authority_t` check preventing relative-yaw heading claims, M1 safety-gated Quad-X mixer integration resetting controllers on disarm/faults).
   - **M2-B4.2 Altitude & Position Control (`firmware/control/`):** `vp_thrust_alloc` (normalized `[0.08, 0.90]` thrust gated by `vp_safety_motors_allowed`), `vp_alt_ctl` (cascaded alt->climb PIDs, baro-loss degradation/fail-closed), `vp_pos_ctl` & `vp_flight_loop_step` (cascaded NED pos->vel PIDs, exact yaw-rotated NED accel->Body FRD roll/pitch inside `25 deg` cone, GNSS-loss resets horizontal PIDs cleanly to level AltHold `VP_OUTER_STATE_DEGRADED`).
   - **M2-B4.3 Flight Mode Manager (`firmware/flight_modes/`):** `vp_mode_mgr` coordinates `DISARMED`, `MANUAL`, `ALTITUDE_HOLD`, `POSITION_HOLD`, `AUTONOMOUS`, `RETURN_TO_HOME`, `LAND`, `DEGRADED`, `EMERGENCY_STOP`; enforces M1 safety priority hierarchy (`E-STOP > Failsafe > Disarmed > GNSS loss > Baro loss > Valid request`), bumpless setpoint seeding, event history ring (`16`), and fail-closed locks while M2-B5.2 RTL/land executors remain unimplemented.
   - **M2-B5.1 Mission Manager (`firmware/navigation/mission/`):** `vp_mission_mgr` validates up to `5` WGS-84 waypoints upfront (origin, geofence `<= 1 km`, duplicates, alt/radius/speed/dwell), executes speed-limited carrot tracking with 3D acceptance + continuous dwell timing, pauses/resumes cleanly, freezes on GNSS discontinuities, demotes via `vp_mode_mgr` on GNSS loss, aborts non-resumably on safety faults/E-STOP.
   - **M2-B5.2 RTL, Controlled Landing & 6-DOF SIL (`firmware/navigation/{rtl,landing}/`, `simulation/`):** `vp_rtl_mgr` manages WGS-84 home capture, safe-altitude climb, carrot cruise, final hover settle, and `VP_FM_LAND` handoff; `vp_land_ctx` manages `ALIGN_HOLD -> FAST_DESCENT -> FINAL_APPROACH -> TOUCHDOWN_CONFIRM -> COMPLETE` with sensor-agnostic touchdown debounce calling `vp_safety_set_landed()`. Both execute under M1 `VP_ARM_ARMED` authorization and never bypass `vp_safety_motors_allowed()`. `vegapilot_autopilot_sil.dll` + pure-Python stdlib 6-DOF SIL verify closed-loop flight with `4.5g` AHRS maneuver/shock gate (`vp_ahrs_default_config()` preserved at `1.5g` for `test_estimator`).
   - **Phase 5 VEGAPILOT GCS (`gcs/` on `feature/phase5-gcs`):** FastAPI (`127.0.0.1:8000`) + SQLite (`missions`, `events`, bounded `telemetry_samples` at `1200` rows) + `schema 1.0.0` `/ws/telemetry` + `SilRuntime` C-ABI adapter + 12-screen React 19/TS/Tailwind v4/offline MapLibre GL JS + SVG fallback/Chart.js frontend (`gcs/frontend/`). Enforces `allow_inf_nan=False`, JSON depth cap, `512 KB` body guard, `1500 ms` stale threshold, and explicit `HTTP 501 UNSUPPORTED_FIRMWARE_CAPABILITY` on `POST /missions/{id}/upload` until Phase 6 exports `vp_mission_*` / MAVLink mission protocol.
   - **No Gazebo/Docker:** 3.8 GB RAM cannot support Gazebo + PX4 SITL. Use lightweight **Python + C-DLL (`vegapilot_sil.dll` & `vegapilot_autopilot_sil.dll`)** SIL.
3. **NIDAR PS3 Compliance Rules (Rulebook v2.2):**
   - ARIES v3 must be the **sole** autopilot MCU (no companion computer or secondary MCU).
   - **Zero Chinese-origin components** in the autopilot.
   - **Zero external networks** (no GSM/LTE/5G/public Wi-Fi/internet/cloud/tethers) during flight.
   - **Mandatory Modes:** Arm/Disarm, Stabilize (30s hover), AltHold (`±1 m` / 30s), PosHold (`±3 m` / 30s), 5-WP Auto Mission (5s dwell/WP), RTL + Auto Land, Safe Land.
   - **Mandatory Failsafes (6):** Low Battery, Comm Loss, GNSS Failure, Unstable Flight/Sensor Fault, Mission Abort, Emergency Landing.
4. **Architecture & Licensing:**
   - Pure **C99** flight core (`PX4`/`ArduPilot` cannot run in 256 KB RV32IM SRAM; zero GPL code copied into `firmware/`).
   - **MAVLink v2** generated C headers carry MIT license exception (`mavlink/COPYING`).
   - `VEGAPILOT GCS`: FastAPI + WebSockets + SQLite (`gcs/backend/`) + React/TS/Vite/Tailwind/MapLibre (`gcs/frontend/`).

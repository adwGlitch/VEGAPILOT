# VEGAPILOT

**Indigenous Autonomous Drone Flight-Controller Ecosystem**  
**NIDAR 2026–27 · Problem Statement 3 (PS3) · Team VAZA**

> **MANDATORY STATUS STATEMENT:**  
> **VEGAPILOT currently has a qualified Desktop SIL software release candidate (`v0.3.0-software-rc`).**  
> **It has NOT been validated on physical ARIES v3 hardware and is NOT flight-ready.**

---

## 1. Project Mission

VEGAPILOT is a modular, hardware-independent drone ecosystem engineered in strict **C99** (zero dynamic memory allocation in flight paths) for eventual deployment on the indigenous **C-DAC ARIES v3.0 / THEJAS32 / VEGA ET1031 (`RV32IM`)** platform. While physical hardware integration is postponed pending toolchain, board, and sensor-BOM availability, the entire autopilot, safety core, MAVLink v2 communication stack, 6-DOF physics simulator, and Ground Control Station (GCS) are implemented and verified in desktop software-in-the-loop (SIL).

---

## 2. System Architecture

```mermaid
flowchart LR
    subgraph SIL["Desktop 6-DOF Simulation (Python)"]
        Plant["6-DOF Rigid Body, Motors, Wind, Sensors"]
    end

    subgraph FW["Portable C99 Flight Firmware (Zero Heap)"]
        HAL["HAL Interface (vp_hal.h)"]
        Sens["Sensor Proc & Calib"]
        Est["Mahony AHRS & Nav Estimator"]
        Ctrl["Cascaded PID / Rate / Att / Alt / Pos"]
        Mode["Flight Mode Mgr & Mission Mgr"]
        Safe["M1/SH1/SH2 Safety Core (Policy B)"]
        RTL["RTL & Controlled LAND"]
        Mix["Quad-X Mixer & PWM Gate"]
        Comm["MAVLink v2 Codec & Mission Proto"]
    end

    subgraph GCS["VEGAPILOT GCS"]
        BE["FastAPI + SQLite + .tlog Replay"]
        FE["React / TypeScript / Vite / Tailwind"]
    end

    Plant <--> HAL
    HAL --> Sens --> Est --> Ctrl --> Mix --> HAL
    Safe -. "Auth / Revoke" .-> Mix
    Mode --> RTL --> Ctrl
    Comm <--> BE
    BE <-->|"REST + 10 Hz WebSocket"| FE
```

---

## 3. Implemented Capabilities (Desktop SIL)

- **Firmware Core (`firmware/core/`, `firmware/hal/`):** Portable C99 architecture, deterministic scheduler, `vp_hal.h` abstraction (with fail-closed PWM authorization gate & nesting-safe critical-section contract), `vegapilot_sil.dll`, and `vegapilot_autopilot_sil.dll`. `vp_hal_aries_v3_stub.c` remains intentionally unimplemented.
- **Sensor Processing & Estimation (`firmware/sensors/`, `firmware/estimator/`):** First-order LPF, stationary gyro bias calibration, accel validation, quaternion math, Mahony AHRS, barometer/GNSS processing, and complementary navigation state estimator (World NED / Body FRD).
- **Control & Modes (`firmware/control/`, `firmware/flight_modes/`):** Anti-windup PID foundation, cascaded angular-rate/attitude/altitude/position controllers, thrust allocation, and supervisory flight-mode manager (`DISARMED`, `MANUAL`, `ALTITUDE_HOLD`, `POSITION_HOLD`, `AUTONOMOUS`, `RETURN_TO_HOME`, `LAND`, `DEGRADED`, `EMERGENCY_STOP`).
- **Safety Core (`firmware/failsafe/`):** Separate normal vs. recovery motor authorization (`VP_REC_AUTH_NONE`/`RTL`/`LAND`), Policy B airborne state latching, `VP_FLIGHT_UNKNOWN` boot state, init-only locked evidence producers (`CAPS`, `LAND`, `LIFTOFF`), AGL-validated touchdown confirmation debounce, battery grace window vs. confirmed insufficient energy, F-02 failsafe-exit debounce, and live monotonic timestamp checks.
- **Mission, RTL & LAND (`firmware/navigation/`):** Fixed-size 5-waypoint mission manager, Return-to-Home (climb/cruise/hover/handoff with GNSS discontinuity handling), and controlled landing with validated touchdown evidence submission.
- **MAVLink v2 Communication (`firmware/communication/`):** Fixed-size RX/TX ring buffers, CRC-16/X.25 streaming parser, atomic mission upload/readback, strict GCS `HEARTBEAT` liveness (`sysid=255, compid=190, type=GCS`, duplicate `seq` rejection, monotonic arrival time), trusted GCS sender policy on `COMMAND_LONG` (identity only, **not** cryptographic auth), `NaN`/`Inf` rejection, mission upload blocking during failsafe/E-STOP/RTL/LAND, and `GLOBAL_POSITION_INT` validity sentinels.
- **Ground Control Station (`gcs/`):** FastAPI backend with SQLite persistence, isolated `.tlog` binary recording/replay (per-frame MAVLink v2 timestamping), non-blocking `asyncio.to_thread` mission upload, server-side pre-upload safety gate, WebSocket `mission_status` events, and a 12-screen React/TypeScript/Vite/Tailwind frontend.
- **Simulation (`simulation/`):** 6-DOF rigid-body physics plant, motor lag & battery sag, wind/gust model, sensor fault injection, and deterministic scenario runner.

---

## 4. Verified Desktop Test Results (Phase 6.4 Baseline `23bd439`)

| Suite | Result |
| :--- | :--- |
| Strict C99 Build (`-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`) | **0 warnings** |
| C Unit Tests (CTest) | **20 / 20 PASSED** (`0.42 s`) |
| M1 Safety & Integration (`pytest`) | **12 / 12 PASSED** (`0.06 s`) |
| 6-DOF Closed-Loop SIL (`pytest tests/simulation`) | **18 / 18 PASSED** (`5.98 s`, `producers_locked == true`) |
| GCS Backend (`pytest` in `gcs/backend`, single full run) | **41 / 41 PASSED** (`24.53 s`, 0 skipped, 0 failed) |
| GCS Frontend (`tsc --noEmit` + Vite build + Vitest) | **0 TS errors · 21 / 21 PASSED** (`7.45 s`) |
| Firmware Heap Allocation Audit (`firmware/**/*.{c,h}`) | **0 occurrences** of `malloc` / `calloc` / `realloc` / `free` |

> *Qualification Decision:* **`QUALIFIED WITH ACCEPTED RISKS`** (Desktop SIL release candidate only). Note that Phase 6.4 fresh read-only subagents hit provider quota (`429`); qualification relies on the full executed regression runs at `23bd439` and Phase 6.3 independent read-only diff review (`56de9075`, 12/12 PASS).

---

## 5. Build & Run Instructions (Windows PowerShell)

```powershell
# 1. Build C99 firmware, SIL DLLs, and run CTest + M1 safety pytest
powershell -ExecutionPolicy Bypass -File .\scripts\build_sim.ps1

# 2. Run 6-DOF closed-loop SIL & Phase 6.2/6.3 combined failure tests
python -m pytest tests/simulation -v

# 3. Run GCS backend tests
Set-Location gcs/backend
python -m pytest -v

# 4. Build and test GCS frontend
Set-Location ..\frontend
cmd /c npm run build
cmd /c npm test
```

---

## 6. Repository Structure

```text
VEGAPILOT/
├── CMakeLists.txt
├── firmware/
│   ├── core/               # Core loop, config, scheduler, SIL C ABIs
│   ├── hal/                # vp_hal.h, vp_hal_sim.c, vp_hal_aries_v3_stub.c
│   ├── failsafe/           # M1/SH1/SH2 arming & recovery safety core
│   ├── mixer/              # Quad-X motor mixer (clamped, NaN-safe)
│   ├── drivers/            # Hardware-independent sensor simulation backends
│   ├── sensors/            # LPF, IMU calibration & processing pipeline
│   ├── estimator/          # Quaternion, Mahony AHRS, baro/GNSS, nav estimator
│   ├── control/            # PID, rate, attitude, thrust alloc, alt & pos control
│   ├── flight_modes/       # Supervisory flight-mode manager
│   ├── navigation/         # 5-WP mission manager, RTL, controlled landing
│   └── communication/      # Ring buffers, MAVLink v2 codec, mission protocol
├── simulation/             # Python 6-DOF physics, wind, sensors, SIL bridge
├── gcs/
│   ├── backend/            # FastAPI, SQLite, .tlog record/replay, WS manager
│   ├── communication/      # Python MAVLink v2 codec & transfer helpers
│   └── frontend/           # React + TypeScript + Vite + Tailwind UI
├── tests/                  # C unit tests, safety invariants, 6-DOF SIL tests
├── documentation/          # Phase 0–7.2.1 engineering & audit reports
└── research/               # Archived C-DAC VEGA / THEJAS32 reference PDFs
```

---

## 7. Known Hardware Limitations & Deferred Work

Physical hardware bring-up is **postponed / `BLOCKED`** pending:
- **`BLK-01`:** Local installation & verification of `riscv32-vega-elf-gcc` v002 (automated download blocked by Cloudflare challenge on `gitlab.com`; SHA-256 provenance verified).
- **`BLK-02`:** Physical **ARIES v3.0** board acquisition.
- **`BLK-03`:** Clean-room HAL policy (official `cdac-vega/vega-sdk` HTTP 404; avoid copying GPL-3.0 `SPI.cpp`/`Wire.cpp` from public `vega-bsp`).
- **`BLK-04`:** Confirmed physical sensor BOM (IMU, baro, GNSS, AGL rangefinder, `U9` ADC scaling, PPM RC).
- **`BLK-05/06/07`:** Board schematics, external hardware watchdog IC, independent kill switch, PWM shadow-register/PLIC verification, and lack of exposed JTAG header on ARIES v3.0.
- **`BLK-08`:** Cryptographic MAVLink v2 SHA-256 signing & persistent replay protection (`VP_MAV2_IFLAG_SIGNED` frames currently dropped).
- **Host-Only Timing:** All performance numbers are `x86_64` desktop measurements, **not** `RV32IM @ 100 MHz` WCET or SRAM validation.

---

## 8. License & Attribution

Developed by **Team VAZA** for **NIDAR 2026–27 (PS3)**. Third-party components remain isolated under their respective licenses (`THIRD_PARTY_COMPONENTS.md`).

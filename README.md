# VEGAPILOT

### Autonomous UAV Research & Development Platform

**Designed and engineered by Team VAZA**

<p align="center">
  <img
    src="assets/images/vegapilot-hero.jpg"
    alt="VEGAPILOT — Autonomous UAV Research and Development Platform by Team VAZA"
    width="100%"
  />
</p>

[![Platform](https://img.shields.io/badge/Platform-Autonomous%20UAV-black)](#)
[![Firmware](https://img.shields.io/badge/Firmware-Portable%20C99-blue)](#)
[![Simulation](https://img.shields.io/badge/Simulation-Desktop%20SIL-success)](#)
[![Status](https://img.shields.io/badge/Status-Software%20RC-orange)](#)

VEGAPILOT is an autonomous unmanned aerial vehicle research and development platform focused on embedded flight-control software, navigation, mission planning, safety supervision and ground control.

Developed by **Team VAZA** for the **NIDAR 2026–27 challenge**, the project brings together a portable C99 firmware architecture, deterministic software-in-the-loop simulation, autonomous mission management and a Python-based ground control station.

The objective is to develop a modular, testable and safety-oriented UAV software platform that can progress from desktop simulation towards validated embedded hardware.

> **Current status:** Desktop SIL Software Release Candidate. Physical ARIES v3 hardware bring-up, target validation and flight testing have not yet been completed.

---

## Project vision

VEGAPILOT aims to establish a reliable foundation for autonomous UAV operation through a modular architecture that separates flight-critical control logic, hardware interfaces, mission intelligence and ground-station communication.

The engineering approach emphasizes:

- Portable and maintainable embedded software.
- Deterministic execution and simulation.
- Modular navigation and control algorithms.
- Explicit safety authorization and failsafe behavior.
- Reproducible software verification.
- A clear separation between simulation evidence and physical hardware validation.

---

## System architecture

The platform is organized into three major software domains.

### 1. Flight firmware

A portable C99 flight-control foundation with hardware abstraction and simulation support.

Core capabilities include:

- Sensor processing and calibration foundations.
- Attitude estimation.
- Navigation state estimation.
- Cascaded rate and attitude controllers.
- Altitude and position control foundations.
- Flight-mode and supervisory management.
- Motor mixing and allocation.
- Arming, disarming and failsafe supervision.
- Autonomous waypoint mission management.
- Return-to-launch and controlled-landing foundations.

### 2. Desktop software-in-the-loop simulation

A deterministic simulation environment used to exercise firmware behavior without physical flight hardware.

The simulation supports:

- Desktop HAL implementation.
- Flight-control execution.
- Six-degree-of-freedom simulation.
- Mission execution scenarios.
- Safety-state testing.
- Repeatable test cases and regression verification.

Simulation results are engineering evidence for the tested software environment, not proof of real-world flight performance.

### 3. Ground control station

A Python-based backend and web frontend designed to provide the operator interface.

The GCS includes foundations for:

- MAVLink communication.
- Vehicle telemetry.
- Heartbeat monitoring.
- Flight-mode visibility.
- Mission management.
- Telemetry logging.
- Operator interaction.
- Safety-aware command handling.

---

## Technical stack

| Domain | Technologies |
|---|---|
| Flight firmware | C99 |
| Build system | CMake, Ninja |
| Simulation | Desktop SIL, 6-DOF simulation |
| Ground control backend | Python, FastAPI |
| Communication | MAVLink |
| Frontend | TypeScript, Vite |
| Testing | CTest, pytest, Vitest |
| Version control | Git, GitHub |
| Target platform | ARIES v3 / VEGA ET1031 (planned validation) |

Exact hardware configuration and target compatibility remain subject to hardware bring-up and authoritative board documentation.

---

## Engineering milestones

| Milestone | Scope | Status |
|---|---|---|
| M1 | Portable firmware foundation and simulation HAL | Completed |
| M2 | Sensors, estimation, control and mission foundations | Completed in Desktop SIL |
| Phase 6 | Firmware and GCS safety integration | Completed |
| Phase 6.2 | System verification and defect audit | Completed |
| Phase 6.3 | Safety and GCS defect remediation | Completed |
| Phase 6.4 | Desktop SIL software qualification | Completed |
| Phase 7 | Hardware bring-up preparation and dependency investigation | Preparation completed; physical bring-up remains blocked pending hardware and toolchain validation |
| Phase 8 | Licensing and repository governance | Deferred until hardware development is complete |

### Software qualification evidence

The Phase 6.4 Desktop SIL qualification baseline recorded:

| Verification | Result |
|---|---:|
| Strict C99 CTest suite | 20/20 passed |
| M1 Python tests | 12/12 passed |
| 6-DOF SIL tests | 18/18 passed |
| GCS backend tests | 41/41 passed |
| GCS frontend tests | 21/21 passed |
| TypeScript errors | 00 |
| Firmware heap-allocation audit | 0 detected allocations |

These results apply to the recorded desktop software baseline and its tested environment.

They do not establish target-board compatibility, hardware timing, physical sensor correctness or flight safety.

---

## Safety engineering

Safety is treated as an architectural requirement rather than an optional feature.

The firmware development includes foundations for:

- Explicit motor authorization.
- Boot-time unknown safety state.
- Separate normal and recovery authorization.
- Evidence freshness and validation.
- Airborne-state latching.
- Controlled landing supervision.
- Battery telemetry validity handling.
- GNSS and sensor health monitoring.
- Watchdog-related checks.
- Mission and flight-mode restrictions.

Safety-related functionality remains subject to further verification against the physical platform.

---

## Hardware development

The intended embedded target is the ARIES v3 / VEGA ET1031 platform.

Hardware bring-up remains a separate engineering phase.

Outstanding validation areas include:

- Official toolchain installation and verification.
- Target-specific compilation and ELF inspection.
- Physical board access.
- HAL implementation and peripheral verification.
- PWM behavior and motor-output safety.
- Watchdog and independent shutdown mechanisms.
- Sensor integration and calibration.
- Memory, timing and interrupt measurements.
- Physical ground testing.
- Controlled flight testing.

**No physical ARIES v3 validation or flight-readiness claim is made by this repository.**

---

## Repository structure

The repository is organized around the flight firmware, simulation, ground control station, verification suites and engineering documentation.

```text
VEGAPILOT/
├── assets/
│   └── images/
│       └── vegapilot-hero.jpg
├── communication/
│   ├── mavlink/
│   ├── protocol/
│   └── telemetry/
├── documentation/
│   ├── ARCHITECTURE.md
│   ├── BUILD_GUIDE.md
│   ├── CHANGELOG.md
│   ├── DEVELOPMENT_ROADMAP.md
│   ├── M1_COMPLETION_REPORT.md
│   ├── REQUIREMENTS.md
│   ├── RESEARCH_REPORT.md
│   ├── SAFETY_CASE.md
│   ├── TESTING_GUIDE.md
│   └── THIRD_PARTY_COMPONENTS.md
├── firmware/
│   ├── control/
│   ├── core/
│   ├── drivers/
│   ├── estimator/
│   ├── failsafe/
│   ├── flight_modes/
│   ├── hal/
│   ├── logger/
│   ├── mixer/
│   ├── navigation/
│   ├── sensors/
│   ├── startup/
│   └── telemetry/
├── gcs/
│   ├── backend/
│   ├── communication/
│   ├── documentation/
│   └── frontend/
├── research/
│   └── nidar_official/
├── scripts/
├── simulation/
│   ├── adapters/
│   ├── configuration/
│   ├── models/
│   └── scenarios/
├── tests/
│   ├── integration/
│   ├── safety/
│   ├── simulation/
│   └── unit/
├── third_party/
├── CMakeLists.txt
└── README.md
```

---

## Key documentation

| Document | Purpose |
|---|---|
| [System Architecture](documentation/ARCHITECTURE.md) | Firmware, HAL, simulation and GCS architecture |
| [Requirements & Traceability](documentation/REQUIREMENTS.md) | Project and competition requirement tracking |
| [Development Roadmap](documentation/DEVELOPMENT_ROADMAP.md) | Development phases, milestone gates and progress |
| [Safety Case](documentation/SAFETY_CASE.md) | Safety invariants, arming and failsafe design |
| [Build Guide](documentation/BUILD_GUIDE.md) | Build environment and build workflow |
| [Testing Guide](documentation/TESTING_GUIDE.md) | Unit, integration, simulation and safety verification |
| [Research Report](documentation/RESEARCH_REPORT.md) | Initial technical research and feasibility work |
| [Third-Party Components](documentation/THIRD_PARTY_COMPONENTS.md) | Evaluated external projects and component licensing notes |
| [Changelog](documentation/CHANGELOG.md) | Recorded project changes and milestones |

---

---

## Development and verification

The firmware uses a portable C99 design and CMake-based build workflow.

The exact commands and prerequisites are documented in `documentation/BUILD_GUIDE.md` and `documentation/TESTING_GUIDE.md`.

Typical development workflow:

1. Configure the desktop build.
2. Compile the firmware and simulation targets.
3. Execute CTest.
4. Run the Python firmware and simulation tests.
5. Run GCS backend tests.
6. Build and test the GCS frontend.
7. Review safety-related regression results.

Refer to the project's development documentation for verified commands and environment requirements.

---

## Project roadmap

### Completed foundations
- Portable firmware architecture.
- Desktop simulation HAL.
- Navigation and attitude-estimation foundations.
- Flight-control and mission-management foundations.
- Safety supervision and GCS integration.
- Desktop software qualification.

### Upcoming engineering work
- Resolve official VEGA toolchain dependencies.
- Obtain and validate physical ARIES v3 hardware.
- Implement and test target-specific HAL.
- Integrate and validate physical sensors.
- Verify motor-output and watchdog safety.
- Conduct hardware-in-the-loop testing.
- Complete controlled ground and flight validation.
- Finalize licensing and project governance.

---

## Team

**TEAM VAZA**

VEGAPILOT is developed as a collaborative engineering project by Team VAZA for the NIDAR 2026–27 challenge.

Project contributors, roles and acknowledgments should be maintained in the repository as formally confirmed.

---

## Licensing and third-party components

Project-wide licensing and contributor-ownership decisions have not been finalized. The licensing and governance work is intentionally deferred until hardware development is complete.

No blanket license claim is made for the entire repository. Third-party software, externally copyrighted research documents and other reference materials remain subject to their respective licenses, copyright notices and redistribution terms.

For the currently documented evaluation of external software and components, see [Third-Party Components](documentation/THIRD_PARTY_COMPONENTS.md).

---

## Safety and disclaimer

VEGAPILOT is an engineering research and development project.

It is not currently certified or represented as a flight-ready or production-certified UAV platform.

Desktop simulation cannot reproduce every physical flight condition or hardware failure.

Do not use this software to operate an aircraft without completing the necessary hardware validation, independent safety review, operational testing and applicable regulatory requirements.

----

**VEGAPILOT — Engineering autonomy, one milestone at a time.**

**Team VAZA | NIDAR 2026–27**

# VEGAPILOT — Release History

- **`v0.2.0-m1`** (`feature/m1-firmware-foundation` / `main` @ `0d89a2d`): C99 firmware core, simulation HAL, scheduler, Quad-X mixer, M1 arming/safety state machine, SIL DLL, and C/Python tests.
- **M2 (`cb4d0bb`):** Sensor drivers/processing, Mahony AHRS, complementary nav estimator, cascaded PID/rate/att/alt/pos control, flight-mode manager, 5-WP mission manager, RTL, controlled landing, and 6-DOF closed-loop SIL.
- **M2 Safety Hardening (`e9bede8`):** SH1 recovery authorization core, Policy B airborne latch, AGL touchdown evidence, HAL critical sections, SH2 recovery integration, and AUD-01..AUD-09 closure.
- **Phase 5 (`6daefba`) & Phase 6/6.1 (`d4eefa4`, `8ce5182`):** FastAPI + SQLite + React/TS GCS, MAVLink v2 codec, atomic mission upload/readback, and isolated `.tlog` record/replay.
- **Phase 6 Safety Integration (`6d4d7d6`):** Merged `e9bede8` + `8ce5182`; implemented F-03, F-08, F-09 hardening.
- **Phase 6.2 (`b006225`):** System-level verification & independent audit (identified 12 HIGH findings).
- **Phase 6.3 (`23bd439`):** Remediated all 12 HIGH findings (`+ P62-SA-06`), verified 12/12 PASS by independent reviewer `56de9075`.
- **`v0.3.0-software-rc` (`3ff7802`):** Phase 6.4 software qualification — **`QUALIFIED WITH ACCEPTED RISKS`** (Desktop SIL only: CTest 20/20, M1 12/12, 6-DOF SIL 18/18, GCS backend 41/41, frontend 21/21, 0 warnings, 0 TS errors, 0 heap calls).
- **Phase 7.1 (`7214b2d`), 7.2 (`02c25a0`), 7.2.1 (`99d40b0`):** *Preparation only — NOT hardware validation.* Documented ARIES v3.0 / THEJAS32 specs, blockers (`BLK-01..08`), clean-room SDK policy, proposed BOM, MAVLink signing plan, and verified `package_vega_index.json` SHA-256 provenance.

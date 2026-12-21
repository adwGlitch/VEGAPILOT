# VEGAPILOT Specialist Agent Organization & Ownership Rules

**Central Specification:** [ARCHITECTURE.md](documentation/ARCHITECTURE.md)  
**Purpose:** Prevent conflicting edits across parallel or multi-session agent workflows and enforce aerospace engineering discipline.

---

## 1. Specialist Roles & Directory Ownership

| Role | Owned Paths | Responsibilities |
| :--- | :--- | :--- |
| **Systems Architect** | `ARCHITECTURE.md`, `CMakeLists.txt`, `firmware/core/`, `firmware/include/`, `AGENTS.md`, `DECISIONS.md` | Shared structs, C ABI (`vp_sil_*`), HAL & driver contracts, memory/CPU budgets |
| **Embedded Firmware & VEGA Researcher** | `firmware/hal/`, `firmware/startup/`, `firmware/drivers/` | `hal_sim` (desktop) & `hal_aries_v3` (Phase 7 only; strictly isolated) |
| **Flight-Control Engineer** | `firmware/sensors/`, `firmware/estimator/`, `firmware/control/`, `firmware/mixer/`, `firmware/navigation/`, `firmware/flight_modes/` | Pure C99 flight algorithms consuming `hal_*` interfaces only |
| **Safety Reviewer** | `firmware/failsafe/`, `tests/safety/`, `documentation/SAFETY_CASE.md` | Arming state machine, motor limits, watchdog, 6 NIDAR failsafes |
| **Simulation Engineer** | `simulation/`, `tests/simulation/` | 6-DOF Python physics, sensor/fault models, `vegapilot_sil` bridge |
| **Communication Engineer** | `communication/`, `firmware/telemetry/`, `gcs/communication/` | Transport-independent MAVLink v2 framing & bandwidth budgets |
| **GCS Developer** | `gcs/frontend/`, `gcs/backend/`, `gcs/documentation/` | `VEGAPILOT GCS` (React/TS/Vite/Tailwind/MapLibre + FastAPI/SQLite) |
| **QA Engineer** | `tests/unit/`, `tests/integration/`, `scripts/`, `documentation/TESTING_GUIDE.md` | Build verification, CTest, pytest, size checks, scenario reports |

---

## 2. Non-Negotiable Engineering Rules

1. **No Phase Skipping:** Complete and verify the current milestone before starting the next.
2. **Never Falsify Verification:** Only mark a build or test as passing after executing it and observing all cases pass.
3. **Hard Hardware Isolation:** Never implement unverified ARIES v3 register drivers in desktop builds; never allow `firmware/core/` or flight-control modules to include Windows/POSIX or THEJAS32-specific headers directly.
4. **Zero Heap in Flight Path:** No `malloc`/`calloc`/`free` in `firmware/` flight execution paths.
5. **Motor Safety Lockout:** Desktop SIL compiles with `VEGAPILOT_DESKTOP_SIL=1`. Physical motor actuation is impossible on desktop; mixer clamps outputs strictly to `[0.0f, 1.0f]` (`1000–2000 us`), locked to `0.0f` (`1000 us`) whenever not `ARMED`.
6. **Preserve Existing Docs & Third-Party Isolation:** Never overwrite Phase 0 research; keep external code strictly in `third_party/` with license attribution.
7. **Git Hygiene:** Work on feature branches (`feature/<milestone>-...`), commit logical checkpoints, never force-push or rewrite history, update memory files at checkpoints.

# VEGAPILOT GCS Architecture Specification

**Project:** VEGAPILOT Ground Control Station (Phase 5)  
**Organization:** Team VAZA — NIDAR 2026–27 PS3  
**Base Commit:** `feature/m2-sensor-drivers @ cb4d0bb`  
**GCS Branch:** `feature/phase5-gcs`  

---

## 1. Architectural Hierarchy & Authority Model

```
React + TypeScript + MapLibre UI (gcs/frontend/)
        │
        │  REST (/api/v1/*) + WebSocket (/ws/telemetry, schema 1.0.0)
        ▼
FastAPI + SQLite Backend (gcs/backend/)
        │
        │  Typed Simulation & Mission Interfaces
        ▼
SIL Runtime Adapter (gcs/backend/app/services/sil_runtime.py)
        │
        │  Verified C ABI (vegapilot_autopilot_sil.dll / vp_ap_sil_*)
        ▼
VEGAPILOT Portable C99 Autopilot ◄──► Python 6-DOF Physics Plant (simulation/)
```

### Non-Negotiable Boundary Rules
1. **GCS Is Strictly Ground-Side:** The React frontend and FastAPI backend NEVER compute stabilization, estimation, mixing, arming eligibility, or failsafe actions.
2. **M1 Safety Authority Preserved:** C99 `vp_safety_motors_allowed()` remains sole authority over motor output (`[1000..2000] us`). No GCS endpoint can write raw PWM or override M1 locks.
3. **Simulation-Only Actuation:** All interactive commands execute strictly through `vegapilot_autopilot_sil.dll` compiled with `VEGAPILOT_DESKTOP_SIL=1`. Physical hardware drivers remain unimplemented until Phase 7.
4. **Honest Capability Reporting:** `vegapilot_autopilot_sil.dll` does not export `vp_mission_load_and_validate` / `vp_mission_start`. Mission upload endpoints persist and validate missions locally against verified `vp_mission.c` bounds and return HTTP `501 UNSUPPORTED_FIRMWARE_CAPABILITY` on firmware upload rather than fabricating firmware execution.
5. **Bounded Memory Footprint (~3.8 GB Host):** Backend maintains a bounded ring (`1200` telemetry samples) and SQLite log tables; frontend caps chart points (`300`), map breadcrumb trails (`200`), and event rows (`300`).

---

## 2. File Ownership Matrix

| Specialist Agent | Owned Directories & Deliverables |
| :--- | :--- |
| **Agent 0 (Orchestrator)** | `gcs/*.md`, shared schemas/types synchronization, integration, `PROJECT_STATE.md` / `TASKS.md` / `MEMORY.md` |
| **Agent 1 (Backend)** | `gcs/backend/app/{core,database,schemas,api,websocket,main.py}`, `gcs/backend/tests/test_*api*.py` |
| **Agent 2 (Frontend UI)** | `gcs/frontend/{package.json,vite.config.ts,tsconfig.json,index.html}`, `src/{styles,services,context,components/layout,components/instruments,pages}` |
| **Agent 3 (Map & Mission)** | `src/utils/geodesy.ts`, `src/components/map/TacticalMapCanvas.tsx`, `src/pages/{LiveFlightMapPage,MissionPlannerPage,MissionMonitorPage}.tsx`, `mission_validator.py` |
| **Agent 4 (SIL & Telemetry)** | `gcs/backend/app/services/sil_runtime.py` bridging `simulation/` + `vegapilot_autopilot_sil.dll` |
| **Agent 5 (QA & Safety)** | `gcs/backend/tests/test_qa_*.py`, `gcs/TEST_REPORT.md`, `gcs/KNOWN_LIMITATIONS.md` |

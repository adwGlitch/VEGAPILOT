# VEGAPILOT Ground Control Station (GCS)

**Project:** VEGAPILOT — Indigenous Flight Controller & Autonomous Drone Ecosystem (NIDAR 2026–27 PS3)  
**Team:** Team VAZA  
**Phase 5 Branch:** `feature/phase5-gcs` (branched from clean `feature/m2-sensor-drivers @ cb4d0bb`)  

---

## Overview

`VEGAPILOT GCS` is a desktop-first aerospace ground control station connected in closed loop to the portable C99 VEGAPILOT autopilot (`build-sim/vegapilot_autopilot_sil.dll`) and Python 6-DOF vehicle plant (`simulation/`). It comprises:

- **Backend (`gcs/backend/`):** FastAPI (`127.0.0.1:8000`), versioned WebSocket stream (`/ws/telemetry`, `schema_version = "1.0.0"`), SQLite persistence (`missions`, `events`, bounded `telemetry_samples`), WGS-84 tangent-plane mission validation matching `vp_mission.c`, and live C-ABI SIL adapter (`SilRuntime`).
- **Frontend (`gcs/frontend/`):** React 19 + TypeScript + Vite + Tailwind CSS v4 + offline MapLibre GL JS (with WebGL/SVG fallback) + Chart.js implementing all **12 required aerospace screens**.

---

## Quick Start

See `DEVELOPMENT_SETUP.md` for full environment & verification commands:

1. **Backend (`127.0.0.1:8000`):**
   - `cd gcs/backend`
   - `python -m uvicorn app.main:app --host 127.0.0.1 --port 8000`
2. **Frontend Dev (`127.0.0.1:5173`) or Preview (`127.0.0.1:4173`):**
   - `cd gcs/frontend`
   - `npm.cmd run dev` (or `npm.cmd run build && npm.cmd run preview`)

---

## Documentation Map

- `ARCHITECTURE.md` — System layering, authority boundaries, memory constraints, and agent ownership
- `API_SPEC.md` — REST v1 endpoints, error semantics, and mission validation parity
- `WEBSOCKET_PROTOCOL.md` — Versioned WebSocket envelope and `1500 ms` stale-data contract
- `SIMULATION_INTEGRATION.md` — Verified `vp_ap_sil_*` C ABI exports and telemetry attribution
- `SAFETY_BOUNDARIES.md` — Non-bypassable M1 safety rules and input guards
- `DEVELOPMENT_SETUP.md` — Local toolchain installation and run steps
- `TEST_REPORT.md` — Verified backend, frontend, QA/security, live proxy E2E, and C99 regression results
- `KNOWN_LIMITATIONS.md` — Honest hardware, C ABI mission upload, and SIL scope limits

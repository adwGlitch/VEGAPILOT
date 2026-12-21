# VEGAPILOT GCS Development Setup

## Prerequisites

- Built desktop C99 firmware & SIL DLLs in `build-sim/` (`.\scripts\build_sim.ps1` using CMake + Ninja + MinGW-w64)
- Python 3.11+ with backend dependencies:
  ```powershell
  python -m pip install -r gcs\backend\requirements.txt
  ```
- Node.js 22+ and npm (`npm.cmd` on Windows PowerShell where `npm.ps1` execution policy blocks script execution):
  ```powershell
  cd gcs\frontend
  cmd /c npm install --no-audit --no-fund
  ```

## Running Backend & Frontend Separately

### 1. Start FastAPI Backend (`127.0.0.1:8000`)
```powershell
cd C:\Users\HP\Desktop\drone\gcs\backend
python -m uvicorn app.main:app --host 127.0.0.1 --port 8000
```

### 2. Start Vite Frontend (`127.0.0.1:5173` dev or `127.0.0.1:4173` preview)
Both `server.proxy` and `preview.proxy` in `gcs/frontend/vite.config.ts` forward `/api` and `/ws` directly to `http://127.0.0.1:8000`:
```powershell
cd C:\Users\HP\Desktop\drone\gcs\frontend
cmd /c npm run dev
```
Or build & preview the production bundle:
```powershell
cd C:\Users\HP\Desktop\drone\gcs\frontend
cmd /c npm run build
cmd /c npm run preview
```

## Running All Test Suites

```powershell
# 1. C99 Firmware Unit & Safety Suites
ctest --test-dir C:\Users\HP\Desktop\drone\build-sim --output-on-failure

# 2. Root SIL Physics, M1 Safety & Closed-Loop Scenarios
python -m pytest C:\Users\HP\Desktop\drone\tests\simulation C:\Users\HP\Desktop\drone\tests\integration C:\Users\HP\Desktop\drone\tests\safety -v

# 3. GCS Backend API, SQLite, WebSocket, SIL Runtime, Adversarial QA & Live E2E
cd C:\Users\HP\Desktop\drone\gcs\backend
python -m pytest -v

# 4. GCS Frontend Strict Typecheck, Production Build & Vitest
cd C:\Users\HP\Desktop\drone\gcs\frontend
cmd /c npm run build
cmd /c npm test
```

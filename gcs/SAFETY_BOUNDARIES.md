# VEGAPILOT GCS Security & Safety Boundaries

1. **Zero Bypass of M1 Authorization:** No REST or WebSocket payload can write motor PWM microseconds, force `motors_allowed = true`, or override `VP_ARM_EMERGENCY_STOP` / `VP_ARM_FAILSAFE_ACTIVE`.
2. **Localhost Binding Only:** FastAPI defaults to `127.0.0.1:8000` with explicit localhost CORS origins; no public exposure, no cloud bridge, no external tile credentials.
3. **Strict Input Validation & Size Limits:** All JSON inputs pass strict Pydantic models (`extra="forbid"` where applicable); arbitrary file paths, shell commands, or ctypes symbols are rejected cleanly.
4. **No Fake Hardware Activation:** GCS operates exclusively through the desktop `VEGAPILOT_DESKTOP_SIL=1` library (`vegapilot_autopilot_sil.dll`).
5. **Visual Distinction of States:** `CONNECTED` (fresh `< 1.5 s`), `STALE` (`>= 1.5 s`), `DISCONNECTED`, and `UNAVAILABLE` states use distinct typography, badges, and status colors; unknown values serialize cleanly as `null` in JSON and `"N/A"` in the UI.

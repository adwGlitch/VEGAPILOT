# VEGAPILOT Phase 7.1 — Hardware Safety Requirements

All existing VEGAPILOT desktop safety contracts carry forward unconditionally to ARIES v3:

1. **Boot Flight State:** Initialize `flight_state = VP_FLIGHT_UNKNOWN`; zero motor authorization while `UNKNOWN`.
2. **Policy B Airborne Latch:** Confirmed `AIRBORNE` stays latched until independently validated touchdown.
3. **AGL Touchdown Requirement:** Production autonomous touchdown requires validated physical AGL rangefinder evidence.
4. **Freshness & Revocation:** Stale capability/evidence snapshots cannot authorize recovery; safety authority (`vp_safety_ctx_t`) exclusively grants/revokes recovery auth.
5. **Emergency Disarm Truth:** Emergency disarm forces `1000 us` / `VP_REC_AUTH_NONE` without falsely marking `LANDED`.

## Mandatory Hardware Controls (Phase 7 Bring-Up)

- **Safe PWM Initialization:** Boot-time hardware pull-downs/reset state holding ESC signals at `1000 us` (inactive) before firmware executes.
- **External Hardware Watchdog:** Required because `THEJAS32_Datasheet.pdf` documents no internal hardware watchdog.
- **Independent Kill Switch:** Hardware power/signal cutoff independent of CPU execution, gated by airborne hazard analysis.
- **Interrupt-Safe Critical Sections:** Save/restore prior `mstatus.MIE` with compiler memory barrier; note NMI and bus faults remain unmasked.
- **Battery Monitoring & Brownout:** Confirm `U9` ADC scaling (`UNK-05`), voltage-divider resistor tolerances, and external brownout supervisor IC.
- **Physical AGL Sensor:** Characterize range, noise, tilt sensitivity, and failure modes over intended NIDAR operating surface.

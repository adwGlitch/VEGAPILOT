# VEGAPILOT — Remaining Work & Roadmap

Physical hardware development is **postponed**. When resumed:

1. **Resolve `BLK-01`:** Manually download `riscv32-vega-elf-gcc` v002 (SHA-256 `2acaeaae1bee30b799f8de93fc7f220006f7d3e2783e8a14b4dee1a1ef3ba8a3`), verify standalone `RV32IM` `.elf` and isolated CMake cross-build.
2. **Resolve `BLK-02` & `BLK-04`:** Obtain ARIES v3.0 hardware and confirm final Team VAZA / NIDAR sensor BOM.
3. **Resolve `BLK-06`:** Add external watchdog IC, independent kill switch, PWM pull-downs, brownout supervisor, and oscilloscope PWM checks.
4. **Resolve `BLK-08`:** Implement MAVLink v2 SHA-256 signing & wear-leveled replay counter.
5. **Phase 7.3–7.6:** Clean-room `vp_hal_aries_v3.c`, target `RV32IM` SRAM/WCET profiling, prop-off board bring-up, and HIL validation.
6. **Optional Software Polish:** Address remaining accepted-risk MEDIUM/LOW items tracked in `PHASE6_4_MEDIUM_LOW_FINDINGS_REGISTER.md`.

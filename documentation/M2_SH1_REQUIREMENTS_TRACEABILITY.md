# M2-SH1 Requirements Traceability Matrix

| Req ID | Rev 4 Invariant | Primary File(s) | Test Verification | Result |
| :--- | :--- | :--- | :--- | :---: |
| SH1-01 | Boot initializes `VP_FLIGHT_UNKNOWN`; no motor auth in `UNKNOWN` | `vp_arming.c` | `test_boot_unknown_and_producers` | **PASS** |
| SH1-02 | Policy B latches `AIRBORNE` until validated touchdown | `vp_arming.c` | `test_policy_b_liftoff_recovery_and_disarm_truth` | **PASS** |
| SH1-03 | Ordinary disarm denied airborne/unknown; emergency disarm preserves `flight_state` | `vp_arming.c` | `test_policy_b_liftoff_recovery_and_disarm_truth` | **PASS** |
| SH1-04 | Recovery auth never grants normal auth | `vp_arming.c` | `test_policy_b_liftoff_recovery_and_disarm_truth` | **PASS** |
| SH1-05 | Missing/stale/future-skewed caps revoke recovery auth | `vp_arming.c` | `test_policy_b_liftoff_recovery_and_disarm_truth` | **PASS** |
| SH1-06 | Tri-state battery: `UNKNOWN` grace vs. `INSUFFICIENT` immediate fault | `vp_arming.c` | `test_battery_tristate_grace_and_land_timeout` | **PASS** |
| SH1-07 | `VP_FS_LAND_TIMEOUT` latches fault without auto-disarm or motor cut | `vp_arming.c` | `test_battery_tristate_grace_and_land_timeout` | **PASS** |
| SH1-08 | AGL mandatory for touchdown; 9-row truth table + contradiction rejection | `vp_arming.c` | `test_agl_truth_table_and_f02_debounce` | **PASS** |
| SH1-09 | Producer registration init-only; missing role locks `NONE` | `vp_arming.c` | `test_boot_unknown_and_producers` | **PASS** |
| SH1-10 | F-02 recoverable fault-clear debounce; critical/E-STOP stay latched | `vp_arming.c` | `test_agl_truth_table_and_f02_debounce` | **PASS** |
| SH1-11 | Critical-section nesting & initially disabled IRQ state preserved | `vp_hal_sim.c` | `test_critical_section_nesting_and_hal_pwm` | **PASS (SIL stub)** |
| SH1-12 | Existing M1/M2 legacy tests unmodified & passing | `tests/unit/`, `tests/safety/` | Full CTest + pytest | **PASS** |

"""End-to-end closed-loop 6-DOF SIL verification of VEGAPILOT C99 firmware."""

from __future__ import annotations

import math

from simulation.adapters.sil_bridge import (
    ARM_DISARMED,
    ARM_EMERGENCY_STOP,
    AutopilotSILBridge,
    FM_DISARMED,
    FM_EMERGENCY_STOP,
    FM_LAND,
    LAND_COMPLETE,
    RTL_HANDOFF_TO_LAND,
)
from simulation.scenarios.presets import (
    emergency_stop_mid_flight_scenario,
    hover_and_step_response_scenario,
    landing_baro_drift_and_sag_scenario,
    motor_degradation_pos_hold_scenario,
    rtl_climb_cruise_hover_land_scenario,
    rtl_gnss_outage_fallback_scenario,
    rtl_headwind_and_gust_scenario,
)
from simulation.scenarios.runner import run_scenario


def test_sil_hover_and_step_response_6dof(autopilot_bridge: AutopilotSILBridge) -> None:
    res = run_scenario(hover_and_step_response_scenario(), bridge=autopilot_bridge)
    assert all(rc == 0 for _, _, rc in res.event_results), res.event_results
    assert abs(res.final_pos_ned_m[0] - 8.0) < 1.0
    assert abs(res.final_pos_ned_m[1] + 4.0) < 1.0
    assert abs(res.final_alt_m - 8.0) < 0.75
    assert res.max_pwm_while_disarmed == 1000


def test_sil_rtl_full_climb_cruise_hover_land_6dof(autopilot_bridge: AutopilotSILBridge) -> None:
    res = run_scenario(rtl_climb_cruise_hover_land_scenario(), bridge=autopilot_bridge)
    assert all(rc == 0 for _, _, rc in res.event_results), res.event_results
    assert res.saw_rtl_climb
    assert res.saw_rtl_cruise
    assert res.saw_rtl_hover
    assert res.saw_rtl_handoff
    assert res.final_rtl_state == RTL_HANDOFF_TO_LAND
    assert res.saw_land_complete
    assert res.disarmed_after_land
    assert res.final_arm_state == ARM_DISARMED
    assert res.final_mode == FM_DISARMED
    assert res.horiz_dist_from_origin_at_end_m() < 1.5
    assert abs(res.final_alt_m) < 0.15
    assert res.peak_impact_speed_mps < 1.2


def test_sil_rtl_under_headwind_and_gust_6dof(autopilot_bridge: AutopilotSILBridge) -> None:
    res = run_scenario(rtl_headwind_and_gust_scenario(), bridge=autopilot_bridge)
    assert all(rc == 0 for _, _, rc in res.event_results), res.event_results
    assert res.saw_rtl_handoff
    assert res.saw_land_complete
    assert res.disarmed_after_land
    assert res.horiz_dist_from_origin_at_end_m() < 2.0
    assert res.peak_impact_speed_mps < 1.35


def test_sil_rtl_gnss_outage_falls_back_to_safe_land_6dof(autopilot_bridge: AutopilotSILBridge) -> None:
    res = run_scenario(rtl_gnss_outage_fallback_scenario(), bridge=autopilot_bridge)
    assert all(rc == 0 for _, _, rc in res.event_results), res.event_results
    # Verify FM_LAND became active after GNSS dropped at 15.0s and reached touchdown
    post_outage = [r for r in res.trace if r.t_s >= 15.5]
    assert any(r.active_mode == FM_LAND for r in post_outage)
    assert res.saw_land_complete
    assert res.disarmed_after_land
    assert res.final_arm_state == ARM_DISARMED
    assert abs(res.final_alt_m) < 0.15


def test_sil_landing_with_baro_drift_and_battery_sag_6dof(autopilot_bridge: AutopilotSILBridge) -> None:
    res = run_scenario(landing_baro_drift_and_sag_scenario(), bridge=autopilot_bridge)
    assert all(rc == 0 for _, _, rc in res.event_results), res.event_results
    assert res.saw_land_complete
    assert res.final_land_state == LAND_COMPLETE
    assert res.disarmed_after_land
    assert res.final_arm_state == ARM_DISARMED
    assert abs(res.final_alt_m) < 0.15
    assert res.peak_impact_speed_mps < 1.2


def test_sil_emergency_stop_cuts_motors_immediately_6dof(autopilot_bridge: AutopilotSILBridge) -> None:
    res = run_scenario(emergency_stop_mid_flight_scenario(), bridge=autopilot_bridge)
    assert all(rc == 0 for _, _, rc in res.event_results), res.event_results
    post_estop = [r for r in res.trace if r.t_s >= 4.05]
    assert post_estop
    for r in post_estop:
        assert r.arm_state == ARM_EMERGENCY_STOP
        assert r.active_mode == FM_EMERGENCY_STOP
        assert not r.motors_allowed
        assert r.pwm_us == (1000, 1000, 1000, 1000)


def test_sil_single_motor_degradation_pos_hold_6dof(autopilot_bridge: AutopilotSILBridge) -> None:
    res = run_scenario(motor_degradation_pos_hold_scenario(), bridge=autopilot_bridge)
    assert all(rc == 0 for _, _, rc in res.event_results), res.event_results
    assert math.isfinite(res.final_alt_m)
    assert abs(res.final_alt_m - 6.0) < 1.0
    assert res.horiz_dist_from_origin_at_end_m() < 1.0

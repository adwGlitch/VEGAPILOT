"""Reusable closed-loop 6-DOF SIL flight scenario presets for M2-B5.2."""

from __future__ import annotations

from simulation.adapters.sil_bridge import FM_POSITION_HOLD
from simulation.models.wind_field import GustPulse, WindProfile
from simulation.scenarios.runner import ScenarioSpec, ScheduledEvent


def hover_and_step_response_scenario() -> ScenarioSpec:
    """Takeoff from pad to 6 m AGL, step to (8 m N, -4 m E), and hold."""
    return ScenarioSpec(
        name="hover_and_step_response",
        duration_s=18.0,
        events=(
            ScheduledEvent(0.05, "set_home"),
            ScheduledEvent(0.10, "arm"),
            ScheduledEvent(0.20, "mode", {"mode": FM_POSITION_HOLD}),
            ScheduledEvent(0.22, "setpoint_ned", {"north_m": 0.0, "east_m": 0.0, "alt_m": 6.0}),
            ScheduledEvent(7.00, "setpoint_ned", {"north_m": 8.0, "east_m": -4.0, "alt_m": 8.0}),
        ),
    )


def rtl_climb_cruise_hover_land_scenario() -> ScenarioSpec:
    """Full mission loop: fly out (22 m N, 8 m E, 5 m AGL) -> RTL -> Hover -> LAND -> Disarm."""
    return ScenarioSpec(
        name="rtl_climb_cruise_hover_land",
        duration_s=52.0,
        events=(
            ScheduledEvent(0.05, "set_home"),
            ScheduledEvent(0.10, "arm"),
            ScheduledEvent(0.20, "mode", {"mode": FM_POSITION_HOLD}),
            ScheduledEvent(0.22, "setpoint_ned", {"north_m": 22.0, "east_m": 8.0, "alt_m": 5.0}),
            ScheduledEvent(11.00, "rtl"),
        ),
    )


def rtl_headwind_and_gust_scenario() -> ScenarioSpec:
    """RTL from (20 m N, -10 m E) under 3.5 m/s steady headwind and 3.0 m/s lateral gust."""
    wind = WindProfile(
        steady_ned_mps=(3.5, 0.8, 0.0),
        gusts=(GustPulse(start_s=14.0, duration_s=4.0, peak_ned_mps=(-1.0, 3.0, 0.0)),),
    )
    return ScenarioSpec(
        name="rtl_headwind_and_gust",
        duration_s=48.0,
        wind=wind,
        events=(
            ScheduledEvent(0.05, "set_home"),
            ScheduledEvent(0.10, "arm"),
            ScheduledEvent(0.20, "mode", {"mode": FM_POSITION_HOLD}),
            ScheduledEvent(0.22, "setpoint_ned", {"north_m": 20.0, "east_m": -10.0, "alt_m": 6.0}),
            ScheduledEvent(10.00, "rtl"),
        ),
    )


def rtl_gnss_outage_fallback_scenario() -> ScenarioSpec:
    """GNSS lost during RTL cruise forces transition to leveled VP_FM_LAND touchdown."""
    return ScenarioSpec(
        name="rtl_gnss_outage_fallback",
        duration_s=42.0,
        events=(
            ScheduledEvent(0.05, "set_home"),
            ScheduledEvent(0.10, "arm"),
            ScheduledEvent(0.20, "mode", {"mode": FM_POSITION_HOLD}),
            ScheduledEvent(0.22, "setpoint_ned", {"north_m": 18.0, "east_m": 0.0, "alt_m": 6.0}),
            ScheduledEvent(9.00, "rtl"),
            ScheduledEvent(15.00, "fault_patch", {"gnss_valid": False}),
        ),
    )


def landing_baro_drift_and_sag_scenario() -> ScenarioSpec:
    """Controlled landing under +0.8 m baro upward bias and low-SoC battery sag."""
    return ScenarioSpec(
        name="landing_baro_drift_and_sag",
        duration_s=32.0,
        events=(
            ScheduledEvent(0.05, "set_home"),
            ScheduledEvent(0.10, "arm"),
            ScheduledEvent(0.20, "mode", {"mode": FM_POSITION_HOLD}),
            ScheduledEvent(0.22, "setpoint_ned", {"north_m": 0.0, "east_m": 0.0, "alt_m": 7.0}),
            ScheduledEvent(7.00, "battery_soc", {"soc": 0.28}),
            ScheduledEvent(7.50, "fault_patch", {"baro_bias_m": 0.8}),
            ScheduledEvent(8.00, "land"),
        ),
    )


def emergency_stop_mid_flight_scenario() -> ScenarioSpec:
    """Emergency stop in flight immediately cuts PWM to 1000 us and locks motors."""
    return ScenarioSpec(
        name="emergency_stop_mid_flight",
        duration_s=8.0,
        events=(
            ScheduledEvent(0.05, "set_home"),
            ScheduledEvent(0.10, "arm"),
            ScheduledEvent(0.20, "mode", {"mode": FM_POSITION_HOLD}),
            ScheduledEvent(0.22, "setpoint_ned", {"north_m": 0.0, "east_m": 0.0, "alt_m": 5.0}),
            ScheduledEvent(4.00, "estop"),
        ),
    )


def motor_degradation_pos_hold_scenario() -> ScenarioSpec:
    """15% efficiency drop on Motor 1 in flight remains stabilized by M2 attitude/pos loops."""
    return ScenarioSpec(
        name="motor_degradation_pos_hold",
        duration_s=18.0,
        events=(
            ScheduledEvent(0.05, "set_home"),
            ScheduledEvent(0.10, "arm"),
            ScheduledEvent(0.20, "mode", {"mode": FM_POSITION_HOLD}),
            ScheduledEvent(0.22, "setpoint_ned", {"north_m": 0.0, "east_m": 0.0, "alt_m": 6.0}),
            ScheduledEvent(6.00, "motor_eff", {"index": 0, "scale": 0.85}),
        ),
    )

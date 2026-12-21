"""Deterministic closed-loop 6-DOF SIL scenario runner driving compiled C99 firmware."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from simulation.adapters.sil_bridge import (
    ARM_ARMED,
    ARM_DISARMED,
    AutopilotSILBridge,
    LAND_COMPLETE,
    RTL_CLIMB_TO_SAFE_ALT,
    RTL_CRUISE_HOME,
    RTL_FINAL_HOVER,
    RTL_HANDOFF_TO_LAND,
)
from simulation.configuration.vehicle_params import VehicleParams
from simulation.models.actuators_battery import ActuatorBatteryModel
from simulation.models.rigid_body_6dof import RigidBody6DOF
from simulation.models.sensors import SensorFaultConfig, SensorSuite
from simulation.models.wind_field import WindField, WindProfile


@dataclass(frozen=True)
class ScheduledEvent:
    """Deterministic time-triggered command or fault injection."""

    time_s: float
    action: str
    kwargs: Dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class ScenarioSpec:
    """Complete definition of a closed-loop 6-DOF SIL flight test scenario."""

    name: str
    duration_s: float
    dt_us: int = 4000
    init_pos_ned_m: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    init_vel_ned_mps: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    init_euler_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    params: VehicleParams = field(default_factory=VehicleParams)
    wind: WindProfile = field(default_factory=WindProfile)
    events: Tuple[ScheduledEvent, ...] = field(default_factory=tuple)
    noise_enabled: bool = True
    seed: int = 42
    prime_steps: int = 50
    sample_stride: int = 5  # Record telemetry every 5th step (50 Hz at 250 Hz physics)


@dataclass(frozen=True)
class StepRecord:
    """Telemetry snapshot captured at a simulation checkpoint."""

    t_s: float
    true_pos_ned_m: Tuple[float, float, float]
    true_vel_ned_mps: Tuple[float, float, float]
    true_euler_deg: Tuple[float, float, float]
    est_pos_ned_m: Tuple[float, float, float]
    est_alt_m: float
    pwm_us: Tuple[int, int, int, int]
    voltage_v: float
    soc: float
    arm_state: int
    active_mode: int
    rtl_state: int
    land_state: int
    motors_allowed: bool
    landed_confirmed: bool
    on_ground: bool
    normal_force_n: float


@dataclass
class ScenarioResult:
    """Aggregated scenario trace and aerospace pass/fail metrics."""

    name: str
    trace: List[StepRecord]
    event_results: List[Tuple[float, str, int]]
    final_pos_ned_m: Tuple[float, float, float]
    final_alt_m: float
    final_arm_state: int
    final_mode: int
    final_rtl_state: int
    final_land_state: int
    peak_impact_speed_mps: float
    min_voltage_v: float
    max_pwm_while_disarmed: int
    saw_rtl_climb: bool
    saw_rtl_cruise: bool
    saw_rtl_hover: bool
    saw_rtl_handoff: bool
    saw_land_complete: bool
    disarmed_after_land: bool
    elapsed_sim_s: float

    def max_alt_m(self) -> float:
        return max((-r.true_pos_ned_m[2] for r in self.trace), default=0.0)

    def state_at_or_after(self, t_s: float) -> Optional[StepRecord]:
        for rec in self.trace:
            if rec.t_s >= t_s:
                return rec
        return self.trace[-1] if self.trace else None

    def horiz_dist_from_origin_at_end_m(self) -> float:
        return math.hypot(self.final_pos_ned_m[0], self.final_pos_ned_m[1])


def _apply_event(
    ev: ScheduledEvent,
    bridge: AutopilotSILBridge,
    wind: WindField,
    act: ActuatorBatteryModel,
    faults: SensorFaultConfig,
) -> int:
    act_name = ev.action
    kw = ev.kwargs
    if act_name == "arm":
        return bridge.command_arm()
    if act_name == "disarm":
        return bridge.command_disarm(bool(kw.get("force_emergency", False)))
    if act_name == "set_home":
        return bridge.set_home_current()
    if act_name == "mode":
        return bridge.command_mode(int(kw["mode"]))
    if act_name == "setpoint_ned":
        return bridge.set_setpoint_ned(
            float(kw["north_m"]),
            float(kw["east_m"]),
            float(kw["alt_m"]),
            float(kw.get("yaw_deg", 0.0)),
        )
    if act_name == "rtl":
        return bridge.command_rtl()
    if act_name == "land":
        return bridge.command_land()
    if act_name == "wind":
        wind.set_profile(kw["profile"])
        return 0
    if act_name == "motor_eff":
        act.set_motor_efficiency(int(kw["index"]), float(kw["scale"]))
        return 0
    if act_name == "battery_soc":
        act.set_battery_soc(float(kw["soc"]))
        return 0
    if act_name == "fault_patch":
        for k, v in kw.items():
            if not hasattr(faults, k):
                raise ValueError(f"Unknown SensorFaultConfig field: {k}")
            setattr(faults, k, v)
        return 0
    if act_name == "estop":
        bridge.command_emergency_stop()
        return 0
    if act_name == "watchdog":
        bridge.force_watchdog_trip(bool(kw.get("tripped", True)))
        return 0
    raise ValueError(f"Unknown scheduled scenario action: {act_name}")


def run_scenario(spec: ScenarioSpec, bridge: Optional[AutopilotSILBridge] = None) -> ScenarioResult:
    """Execute one complete closed-loop 6-DOF SIL scenario."""
    if spec.dt_us <= 0 or spec.duration_s <= 0.0:
        raise ValueError("dt_us and duration_s must be positive")

    b = bridge if bridge is not None else AutopilotSILBridge()
    sp = spec.params.sensors
    rc_init = b.init(sp.origin_lat_deg, sp.origin_lon_deg, sp.origin_alt_m, sp.sea_level_pa)
    if rc_init != 0:
        raise RuntimeError(f"vp_ap_sil_init failed with code {rc_init}")

    rb = RigidBody6DOF(spec.params)
    rb.reset(spec.init_pos_ned_m, spec.init_vel_ned_mps, spec.init_euler_deg)
    act = ActuatorBatteryModel(spec.params)
    wind = WindField(spec.wind)
    sensors = SensorSuite(spec.params, seed=spec.seed)
    faults = SensorFaultConfig(noise_enabled=spec.noise_enabled)

    # Set initial M1 landed state cleanly before liftoff; firmware retains touchdown detection once airborne
    in_air = (-rb.state.pos_ned_m[2]) > 0.20
    b.set_landed(not in_air)

    dt_s = float(spec.dt_us) * 1e-6
    now_us = 0

    # Prime multi-rate sensor pipelines and estimators on stationary pad while disarmed
    for _ in range(spec.prime_steps):
        now_us = (now_us + spec.dt_us) & 0xFFFFFFFF
        syn = sensors.sample(now_us, rb.state, act.state, faults)
        b.push_sensors(syn)
        b.step(spec.dt_us)

    sorted_events = sorted(spec.events, key=lambda e: e.time_s)
    ev_idx = 0
    total_steps = int(round(spec.duration_s / dt_s))

    trace: List[StepRecord] = []
    event_results: List[Tuple[float, str, int]] = []
    min_voltage_v = act.state.voltage_v
    max_pwm_while_disarmed = 1000
    saw_rtl_climb = False
    saw_rtl_cruise = False
    saw_rtl_hover = False
    saw_rtl_handoff = False
    saw_land_complete = False
    disarmed_after_land = False
    airborne_cleared = in_air

    for step_idx in range(total_steps):
        t_s = float(step_idx) * dt_s

        while ev_idx < len(sorted_events) and t_s >= sorted_events[ev_idx].time_s:
            ev = sorted_events[ev_idx]
            rc_ev = _apply_event(ev, b, wind, act, faults)
            event_results.append((t_s, ev.action, rc_ev))
            ev_idx += 1

        # Notify takeoff clearance once airborne so firmware must self-confirm subsequent touchdown
        rb_cur = rb.state
        alt_now = -rb_cur.pos_ned_m[2]
        if not airborne_cleared and alt_now > 0.25 and not rb_cur.on_ground:
            airborne_cleared = True
            b.set_landed(False)

        now_us = (now_us + spec.dt_us) & 0xFFFFFFFF
        syn = sensors.sample(now_us, rb_cur, act.state, faults)
        b.push_sensors(syn)
        b.step(spec.dt_us)
        fw = b.get_status()

        pwm_tuple = (int(fw.pwm_us[0]), int(fw.pwm_us[1]), int(fw.pwm_us[2]), int(fw.pwm_us[3]))
        if fw.arm_state != ARM_ARMED:
            max_pwm_while_disarmed = max(max_pwm_while_disarmed, max(pwm_tuple))

        if fw.rtl_state == RTL_CLIMB_TO_SAFE_ALT:
            saw_rtl_climb = True
        elif fw.rtl_state == RTL_CRUISE_HOME:
            saw_rtl_cruise = True
        elif fw.rtl_state == RTL_FINAL_HOVER:
            saw_rtl_hover = True
        elif fw.rtl_state == RTL_HANDOFF_TO_LAND:
            saw_rtl_handoff = True

        if fw.land_state == LAND_COMPLETE or fw.landed_confirmed:
            saw_land_complete = True
            if fw.arm_state == ARM_DISARMED:
                disarmed_after_land = True

        # Drive 6-DOF motor + battery + rigid-body plant using hardware-gated PWM
        act_st = act.step_pwm(pwm_tuple, dt_s)
        wind_ned = wind.velocity_ned(t_s, max(0.0, alt_now))
        rb_next = rb.step(act_st.thrust_n, wind_ned, dt_s)
        min_voltage_v = min(min_voltage_v, act_st.voltage_v)

        if (step_idx % spec.sample_stride) == 0 or step_idx == (total_steps - 1):
            trace.append(
                StepRecord(
                    t_s=t_s,
                    true_pos_ned_m=rb_next.pos_ned_m,
                    true_vel_ned_mps=rb_next.vel_ned_mps,
                    true_euler_deg=rb_next.euler_deg,
                    est_pos_ned_m=(
                        float(fw.est_pos_ned_m[0]),
                        float(fw.est_pos_ned_m[1]),
                        float(fw.est_pos_ned_m[2]),
                    ),
                    est_alt_m=float(fw.est_alt_m),
                    pwm_us=pwm_tuple,
                    voltage_v=act_st.voltage_v,
                    soc=act_st.soc,
                    arm_state=int(fw.arm_state),
                    active_mode=int(fw.active_mode),
                    rtl_state=int(fw.rtl_state),
                    land_state=int(fw.land_state),
                    motors_allowed=bool(fw.motors_allowed),
                    landed_confirmed=bool(fw.landed_confirmed),
                    on_ground=rb_next.on_ground,
                    normal_force_n=rb_next.normal_force_n,
                )
            )

    last = trace[-1]
    return ScenarioResult(
        name=spec.name,
        trace=trace,
        event_results=event_results,
        final_pos_ned_m=last.true_pos_ned_m,
        final_alt_m=-last.true_pos_ned_m[2],
        final_arm_state=last.arm_state,
        final_mode=last.active_mode,
        final_rtl_state=last.rtl_state,
        final_land_state=last.land_state,
        peak_impact_speed_mps=rb.state.peak_impact_speed_mps,
        min_voltage_v=min_voltage_v,
        max_pwm_while_disarmed=max_pwm_while_disarmed,
        saw_rtl_climb=saw_rtl_climb,
        saw_rtl_cruise=saw_rtl_cruise,
        saw_rtl_hover=saw_rtl_hover,
        saw_rtl_handoff=saw_rtl_handoff,
        saw_land_complete=saw_land_complete,
        disarmed_after_land=disarmed_after_land,
        elapsed_sim_s=float(total_steps) * dt_s,
    )

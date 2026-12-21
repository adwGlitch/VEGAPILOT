"""Unit verification tests for the Python 6-DOF physics, wind, and actuator models."""

from __future__ import annotations

import math

from simulation.configuration.vehicle_params import VehicleParams
from simulation.models.actuators_battery import ActuatorBatteryModel
from simulation.models.rigid_body_6dof import (
    RigidBody6DOF,
    quat_from_euler_rad,
    quat_rotate_vec,
    quat_to_euler_rad,
)
from simulation.models.wind_field import GustPulse, WindProfile


def test_motor_lag_exponential_step_and_battery_sag() -> None:
    params = VehicleParams()
    act = ActuatorBatteryModel(params)
    v_idle = act.state.voltage_v

    # Step to constant 70% PWM across all motors; after 1*tau (~0.04s) reach ~63.2%
    pwm = (1700, 1700, 1700, 1700)
    for _ in range(10):  # 10 * 4 ms = 0.04 s = tau_m_s
        st = act.step_pwm(pwm, 0.004)
    expected = 0.7 * (1.0 - math.exp(-1.0))
    assert abs(st.motor_lag_norm[0] - expected) < 0.015
    assert st.voltage_v < v_idle  # Terminal voltage sag under motor load
    assert st.soc < params.battery.initial_soc


def test_rigid_body_hover_balance_and_ground_contact() -> None:
    params = VehicleParams()
    rb = RigidBody6DOF(params)
    rb.reset((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))

    # On ground with zero thrust: resting supported by ground contact plane
    for _ in range(100):
        st = rb.step((0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.004)
    assert st.on_ground
    assert abs(st.pos_ned_m[2]) < 0.03
    assert abs(st.normal_force_n - params.mass_kg * params.gravity_mps2) < 0.5

    # Airborne equilibrium hover thrust = mg / 4 per motor
    rb.reset((0.0, 0.0, -5.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    hover_t = (params.mass_kg * params.gravity_mps2) / 4.0
    for _ in range(250):
        st = rb.step((hover_t, hover_t, hover_t, hover_t), (0.0, 0.0, 0.0), 0.004)
    assert not st.on_ground
    assert abs((-st.pos_ned_m[2]) - 5.0) < 0.05


def test_rigid_body_frd_mixer_torque_polarities() -> None:
    """Verify 6-DOF motor thrust layout matches C firmware vp_mixer_quad_x polarity."""
    params = VehicleParams()
    rb = RigidBody6DOF(params)
    hover = (params.mass_kg * params.gravity_mps2) / 4.0

    # Roll right (+roll rate): motors M1(FR)-, M2(RL)+, M3(FL)+, M4(RR)-
    rb.reset((0.0, 0.0, -10.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    st_roll = rb.step((hover - 0.5, hover + 0.5, hover + 0.5, hover - 0.5), (0.0, 0.0, 0.0), 0.02)
    assert st_roll.omega_body_rps[0] > 0.05

    # Pitch up (+pitch rate): M1+, M2-, M3+, M4-
    rb.reset((0.0, 0.0, -10.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    st_pitch = rb.step((hover + 0.5, hover - 0.5, hover + 0.5, hover - 0.5), (0.0, 0.0, 0.0), 0.02)
    assert st_pitch.omega_body_rps[1] > 0.05

    # Yaw CW (+yaw rate): M1+, M2+, M3-, M4-
    rb.reset((0.0, 0.0, -10.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    st_yaw = rb.step((hover + 0.5, hover + 0.5, hover - 0.5, hover - 0.5), (0.0, 0.0, 0.0), 0.02)
    assert st_yaw.omega_body_rps[2] > 0.01


def test_wind_ground_shear_and_gust_pulse() -> None:
    profile = WindProfile(
        steady_ned_mps=(4.0, 0.0, 0.0),
        gusts=(GustPulse(start_s=2.0, duration_s=2.0, peak_ned_mps=(0.0, 3.0, 0.0)),),
        ground_shear_alt_m=2.0,
    )
    assert profile.sample_ned(2.5, 0.0) == (0.0, 0.0, 0.0)
    w_mid = profile.sample_ned(3.0, 5.0)
    assert abs(w_mid[0] - 4.0) < 1e-6
    assert abs(w_mid[1] - 3.0) < 1e-6
    w_after = profile.sample_ned(4.1, 5.0)
    assert abs(w_after[1]) < 1e-6


def test_quaternion_round_trip() -> None:
    q = quat_from_euler_rad(math.radians(12.0), math.radians(-8.5), math.radians(45.0))
    r, p, y = quat_to_euler_rad(q)
    assert abs(math.degrees(r) - 12.0) < 1e-6
    assert abs(math.degrees(p) + 8.5) < 1e-6
    assert abs(math.degrees(y) - 45.0) < 1e-6
    v_rot = quat_rotate_vec((1.0, 0.0, 0.0, 0.0), (1.0, 2.0, -3.0))
    assert v_rot == (1.0, 2.0, -3.0)

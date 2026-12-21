"""6-DOF Quad-X rigid-body plant with quadratic drag, wind, and ground contact."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

from simulation.configuration.vehicle_params import VehicleParams


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


def quat_normalize(q: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if n < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    inv = 1.0 / n
    return (q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv)


def quat_from_euler_rad(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    hr, hp, hy = 0.5 * roll, 0.5 * pitch, 0.5 * yaw
    cr, sr = math.cos(hr), math.sin(hr)
    cp, sp = math.cos(hp), math.sin(hp)
    cy, sy = math.cos(hy), math.sin(hy)
    return quat_normalize((
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ))


def quat_to_euler_rad(q: Tuple[float, float, float, float]) -> Tuple[float, float, float]:
    w, x, y, z = quat_normalize(q)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = _clamp(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def quat_rotate_vec(
    q: Tuple[float, float, float, float],
    v: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    """Rotate vector from Body FRD to World NED using scalar-first Hamilton quaternion."""
    w, qx, qy, qz = q
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + w * tx + (qy * tz - qz * ty),
        vy + w * ty + (qz * tx - qx * tz),
        vz + w * tz + (qx * ty - qy * tx),
    )


def quat_rotate_vec_inv(
    q: Tuple[float, float, float, float],
    v: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    """Rotate vector from World NED to Body FRD."""
    return quat_rotate_vec((q[0], -q[1], -q[2], -q[3]), v)


def quat_integrate_gyro(
    q: Tuple[float, float, float, float],
    omega_rps: Tuple[float, float, float],
    dt_s: float,
) -> Tuple[float, float, float, float]:
    wx, wy, wz = omega_rps
    theta = math.sqrt(wx * wx + wy * wy + wz * wz) * dt_s
    if theta < 1e-9:
        dq = (1.0, 0.5 * wx * dt_s, 0.5 * wy * dt_s, 0.5 * wz * dt_s)
    else:
        half = 0.5 * theta
        s = math.sin(half) / (theta / dt_s)
        dq = (math.cos(half), wx * s, wy * s, wz * s)
    aw, ax, ay, az = q
    bw, bx, by, bz = dq
    return quat_normalize((
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ))


@dataclass
class RigidBodyState:
    """Instantaneous 6-DOF vehicle state in NED + Body FRD."""

    pos_ned_m: Tuple[float, float, float]
    vel_ned_mps: Tuple[float, float, float]
    accel_ned_mps2: Tuple[float, float, float]
    specific_force_body_mps2: Tuple[float, float, float]
    q_body_to_ned: Tuple[float, float, float, float]
    euler_deg: Tuple[float, float, float]
    omega_body_rps: Tuple[float, float, float]
    on_ground: bool
    normal_force_n: float
    peak_impact_speed_mps: float


class RigidBody6DOF:
    """Sub-stepped 6-DOF Quad-X rigid-body physics plant."""

    def __init__(self, params: VehicleParams, sub_steps: int = 4) -> None:
        if sub_steps < 1:
            raise ValueError("sub_steps must be >= 1")
        self._params = params
        self._sub_steps = sub_steps
        self._pos = [0.0, 0.0, 0.0]
        self._vel = [0.0, 0.0, 0.0]
        self._acc = [0.0, 0.0, 0.0]
        self._spec_body = [0.0, 0.0, -params.gravity_mps2]
        self._q = (1.0, 0.0, 0.0, 0.0)
        self._omega = [0.0, 0.0, 0.0]
        self._on_ground = True
        self._normal_force_n = params.mass_kg * params.gravity_mps2
        self._peak_impact_vz = 0.0

    def reset(
        self,
        pos_ned_m: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        vel_ned_mps: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        euler_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> None:
        self._pos = [float(pos_ned_m[0]), float(pos_ned_m[1]), float(pos_ned_m[2])]
        self._vel = [float(vel_ned_mps[0]), float(vel_ned_mps[1]), float(vel_ned_mps[2])]
        self._acc = [0.0, 0.0, 0.0]
        self._q = quat_from_euler_rad(
            math.radians(euler_deg[0]),
            math.radians(euler_deg[1]),
            math.radians(euler_deg[2]),
        )
        self._spec_body = list(quat_rotate_vec_inv(self._q, (0.0, 0.0, -self._params.gravity_mps2)))
        self._omega = [0.0, 0.0, 0.0]
        alt_m = -self._pos[2]
        self._on_ground = alt_m <= (self._params.ground.ground_alt_m + self._params.ground.grounded_alt_tol_m)
        self._normal_force_n = (self._params.mass_kg * self._params.gravity_mps2) if self._on_ground else 0.0
        self._peak_impact_vz = 0.0

    def step(
        self,
        thrust_n: Sequence[float],
        wind_ned_mps: Tuple[float, float, float],
        dt_s: float,
    ) -> RigidBodyState:
        if len(thrust_n) != 4:
            raise ValueError("Expected 4 motor thrust values")
        if dt_s <= 0.0:
            raise ValueError("dt_s must be positive")

        p = self._params
        m = p.mass_kg
        g = p.gravity_mps2
        ixx, iyy, izz = p.inertia_kgm2
        arm = p.moment_arm_xy_m
        c_yaw = p.yaw_torque_arm_m

        t0, t1, t2, t3 = (float(thrust_n[0]), float(thrust_n[1]), float(thrust_n[2]), float(thrust_n[3]))
        total_thrust = t0 + t1 + t2 + t3

        # Matches vp_mixer_quad_x FRD polarity
        tau_x_aero = arm * (-t0 + t1 + t2 - t3)
        tau_y_aero = arm * (t0 - t1 + t2 - t3)
        tau_z_aero = c_yaw * (t0 + t1 - t2 - t3)

        dt_sub = dt_s / float(self._sub_steps)
        last_acc = (0.0, 0.0, 0.0)
        last_normal_n = 0.0

        for _ in range(self._sub_steps):
            # 1. Thrust + gravity + linear/quadratic aero drag
            f_thrust_ned = quat_rotate_vec(self._q, (0.0, 0.0, -total_thrust))
            vr_n = self._vel[0] - wind_ned_mps[0]
            vr_e = self._vel[1] - wind_ned_mps[1]
            vr_d = self._vel[2] - wind_ned_mps[2]
            vh = math.hypot(vr_n, vr_e)

            a_n = (f_thrust_ned[0] / m) - (p.aero.lin_drag_horiz_per_s + p.aero.quad_drag_horiz_per_m * vh) * vr_n
            a_e = (f_thrust_ned[1] / m) - (p.aero.lin_drag_horiz_per_s + p.aero.quad_drag_horiz_per_m * vh) * vr_e
            a_d = (f_thrust_ned[2] / m) + g - (p.aero.lin_drag_vert_per_s + p.aero.quad_drag_vert_per_m * abs(vr_d)) * vr_d

            # 2. Ground contact plane at alt_m <= ground_alt_m (NED depth >= 0)
            alt_m = -self._pos[2]
            depth = p.ground.ground_alt_m - alt_m
            in_contact = depth >= 0.0
            normal_acc_up = 0.0
            if in_contact:
                if self._vel[2] > self._peak_impact_vz:
                    self._peak_impact_vz = self._vel[2]
                raw_norm = p.ground.stiffness_per_s2 * depth + p.ground.damping_per_s * self._vel[2]
                normal_acc_up = max(0.0, raw_norm)
                a_d -= normal_acc_up

                if normal_acc_up > 0.0:
                    vh_ground = math.hypot(self._vel[0], self._vel[1])
                    if vh_ground > 1e-6:
                        max_fric_acc = p.ground.friction_coeff * normal_acc_up
                        stop_acc = vh_ground / dt_sub
                        fric_acc = min(max_fric_acc, stop_acc)
                        a_n -= fric_acc * (self._vel[0] / vh_ground)
                        a_e -= fric_acc * (self._vel[1] / vh_ground)

            # Semi-implicit Euler translational update
            self._vel[0] += a_n * dt_sub
            self._vel[1] += a_e * dt_sub
            self._vel[2] += a_d * dt_sub
            self._pos[0] += self._vel[0] * dt_sub
            self._pos[1] += self._vel[1] * dt_sub
            self._pos[2] += self._vel[2] * dt_sub

            # Prevent numerical tunneling and apply slight restitution/static friction settle
            new_alt = -self._pos[2]
            if new_alt < p.ground.ground_alt_m - 0.05:
                self._pos[2] = -(p.ground.ground_alt_m - 0.05)
                if self._vel[2] > 0.0:
                    self._vel[2] = -p.ground.restitution * self._vel[2]

            if in_contact and normal_acc_up > 0.0:
                if math.hypot(self._vel[0], self._vel[1]) < p.ground.contact_vel_thresh_mps and abs(a_n) < 0.2 and abs(a_e) < 0.2:
                    self._vel[0] = 0.0
                    self._vel[1] = 0.0

            # 3. Rotational Euler dynamics + gyroscopic coupling + ground leveling torque
            wx, wy, wz = self._omega
            tau_x = tau_x_aero - p.aero.ang_damp_per_s[0] * ixx * wx - (izz - iyy) * wy * wz
            tau_y = tau_y_aero - p.aero.ang_damp_per_s[1] * iyy * wy - (ixx - izz) * wz * wx
            tau_z = tau_z_aero - p.aero.ang_damp_per_s[2] * izz * wz - (iyy - ixx) * wx * wy

            if in_contact and normal_acc_up > 0.1 * g:
                roll_rad, pitch_rad, _ = quat_to_euler_rad(self._q)
                tau_x += (-18.0 * roll_rad - p.ground.ang_friction_per_s * wx) * ixx
                tau_y += (-18.0 * pitch_rad - p.ground.ang_friction_per_s * wy) * iyy
                tau_z += (-p.ground.ang_friction_per_s * wz) * izz

            self._omega[0] += (tau_x / ixx) * dt_sub
            self._omega[1] += (tau_y / iyy) * dt_sub
            self._omega[2] += (tau_z / izz) * dt_sub
            self._q = quat_integrate_gyro(self._q, (self._omega[0], self._omega[1], self._omega[2]), dt_sub)

            last_acc = (a_n, a_e, a_d)
            last_normal_n = m * normal_acc_up

        self._acc = list(last_acc)
        self._normal_force_n = last_normal_n
        self._spec_body = list(quat_rotate_vec_inv(self._q, (last_acc[0], last_acc[1], last_acc[2] - g)))
        alt_now = -self._pos[2]
        self._on_ground = (alt_now <= p.ground.ground_alt_m + p.ground.grounded_alt_tol_m) and (last_normal_n > 0.05 * m * g)
        return self.state

    @property
    def state(self) -> RigidBodyState:
        r, p_rad, y = quat_to_euler_rad(self._q)
        return RigidBodyState(
            pos_ned_m=(self._pos[0], self._pos[1], self._pos[2]),
            vel_ned_mps=(self._vel[0], self._vel[1], self._vel[2]),
            accel_ned_mps2=(self._acc[0], self._acc[1], self._acc[2]),
            specific_force_body_mps2=(self._spec_body[0], self._spec_body[1], self._spec_body[2]),
            q_body_to_ned=self._q,
            euler_deg=(math.degrees(r), math.degrees(p_rad), math.degrees(y)),
            omega_body_rps=(self._omega[0], self._omega[1], self._omega[2]),
            on_ground=self._on_ground,
            normal_force_n=self._normal_force_n,
            peak_impact_speed_mps=self._peak_impact_vz,
        )

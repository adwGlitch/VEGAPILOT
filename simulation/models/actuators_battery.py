"""ESC/motor first-order lag actuators and 4S LiPo battery voltage sag model."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

from simulation.configuration.vehicle_params import VehicleParams


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


@dataclass
class ActuatorBatteryState:
    """Mutable state of the 4 ESC/motor channels and battery pack."""

    motor_lag_norm: Tuple[float, float, float, float]
    motor_eff_scale: Tuple[float, float, float, float]
    soc: float
    voltage_v: float
    current_a: float
    thrust_n: Tuple[float, float, float, float]


class ActuatorBatteryModel:
    """Models 4-channel first-order motor dynamics and battery terminal voltage sag."""

    def __init__(self, params: VehicleParams) -> None:
        self._params = params
        self._motor_lag = [0.0, 0.0, 0.0, 0.0]
        self._eff_scale = list(params.motors.eff_scale)
        self._soc = _clamp(params.battery.initial_soc, 0.0, 1.0)
        self._current_a = params.battery.idle_current_a
        self._voltage_v = self._compute_terminal_voltage(self._soc, self._current_a)
        self._thrust_n = [0.0, 0.0, 0.0, 0.0]

    def reset(self) -> None:
        self._motor_lag = [0.0, 0.0, 0.0, 0.0]
        self._eff_scale = list(self._params.motors.eff_scale)
        self._soc = _clamp(self._params.battery.initial_soc, 0.0, 1.0)
        self._current_a = self._params.battery.idle_current_a
        self._voltage_v = self._compute_terminal_voltage(self._soc, self._current_a)
        self._thrust_n = [0.0, 0.0, 0.0, 0.0]

    def set_motor_efficiency(self, index: int, scale: float) -> None:
        """Inject or clear a motor thrust degradation factor in [0.0, 1.5]."""
        if not 0 <= index < 4:
            raise ValueError(f"Motor index out of range: {index}")
        self._eff_scale[index] = _clamp(scale, 0.0, 1.5)

    def set_battery_soc(self, soc: float) -> None:
        """Force battery SoC in [0.0, 1.0] (useful for low-battery fault scenarios)."""
        self._soc = _clamp(soc, 0.0, 1.0)
        self._voltage_v = self._compute_terminal_voltage(self._soc, self._current_a)

    def pwm_to_norm(self, pwm_us: Sequence[int]) -> Tuple[float, float, float, float]:
        lo = float(self._params.motors.pwm_min_us)
        span = float(self._params.motors.pwm_max_us - self._params.motors.pwm_min_us)
        return tuple(_clamp((float(p) - lo) / span, 0.0, 1.0) for p in pwm_us)  # type: ignore[return-value]

    def _compute_ocv(self, soc: float) -> float:
        b = self._params.battery
        s = _clamp(soc, 0.0, 1.0)
        # Piecewise-smooth 4S LiPo curve: steeper drop near empty, flat plateau around nominal
        linear = b.v_empty + (b.v_full - b.v_empty) * s
        plateau_bump = 0.25 * math.sin(math.pi * s)
        return _clamp(linear + plateau_bump, b.v_empty, b.v_full)

    def _compute_terminal_voltage(self, soc: float, current_a: float) -> float:
        b = self._params.battery
        v_oc = self._compute_ocv(soc)
        return max(b.min_terminal_v, v_oc - current_a * b.r_internal_ohm)

    def step_pwm(self, pwm_us: Sequence[int], dt_s: float) -> ActuatorBatteryState:
        """Advance motor lag and battery sag by dt_s using PWM microseconds [1000..2000]."""
        return self.step_norm(self.pwm_to_norm(pwm_us), dt_s)

    def step_norm(self, cmd_norm: Sequence[float], dt_s: float) -> ActuatorBatteryState:
        """Advance motor lag and battery sag by dt_s using normalized commands [0..1]."""
        if len(cmd_norm) != 4:
            raise ValueError("Expected exactly 4 motor commands")
        if dt_s <= 0.0:
            raise ValueError("dt_s must be positive")

        tau = self._params.motors.tau_m_s
        alpha = 1.0 if tau <= 1e-6 else (1.0 - math.exp(-dt_s / tau))

        for i in range(4):
            u_cmd = _clamp(float(cmd_norm[i]), 0.0, 1.0)
            self._motor_lag[i] += alpha * (u_cmd - self._motor_lag[i])

        b = self._params.battery
        # Electrical load scales roughly quadratically with throttle command / rotor power
        motor_current = sum(
            b.full_throttle_motor_current_a * (self._motor_lag[i] ** 1.6)
            for i in range(4)
        )
        self._current_a = b.idle_current_a + motor_current

        # Coulomb counting: Ah = capacity_mah / 1000
        cap_as = (b.capacity_mah / 1000.0) * 3600.0
        self._soc = _clamp(self._soc - (self._current_a * dt_s) / cap_as, 0.0, 1.0)
        self._voltage_v = self._compute_terminal_voltage(self._soc, self._current_a)

        v_ratio = max(0.2, self._voltage_v / b.v_nom) ** b.thrust_voltage_exponent
        t_max_motor = self._params.max_thrust_per_motor_n
        self._thrust_n = [
            t_max_motor * self._eff_scale[i] * v_ratio * self._motor_lag[i]
            for i in range(4)
        ]

        return self.state

    @property
    def state(self) -> ActuatorBatteryState:
        return ActuatorBatteryState(
            motor_lag_norm=tuple(self._motor_lag),  # type: ignore[arg-type]
            motor_eff_scale=tuple(self._eff_scale),  # type: ignore[arg-type]
            soc=self._soc,
            voltage_v=self._voltage_v,
            current_a=self._current_a,
            thrust_n=tuple(self._thrust_n),  # type: ignore[arg-type]
        )

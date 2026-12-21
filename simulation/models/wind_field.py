"""Deterministic steady wind and gust disturbance profiles in World NED."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Sequence, Tuple


@dataclass(frozen=True)
class GustPulse:
    """Smooth 1-cosine deterministic wind gust pulse in NED."""

    start_s: float
    duration_s: float
    peak_ned_mps: Tuple[float, float, float]

    def sample(self, t_s: float) -> Tuple[float, float, float]:
        if self.duration_s <= 0.0 or t_s < self.start_s or t_s > (self.start_s + self.duration_s):
            return (0.0, 0.0, 0.0)
        phase = (t_s - self.start_s) / self.duration_s
        amp = 0.5 * (1.0 - math.cos(2.0 * math.pi * phase))
        return (
            self.peak_ned_mps[0] * amp,
            self.peak_ned_mps[1] * amp,
            self.peak_ned_mps[2] * amp,
        )


@dataclass(frozen=True)
class WindProfile:
    """Deterministic wind + gust configuration."""

    steady_ned_mps: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    gusts: Tuple[GustPulse, ...] = field(default_factory=tuple)
    ground_shear_alt_m: float = 1.5

    def sample_ned(self, t_s: float, alt_agl_m: float) -> Tuple[float, float, float]:
        """Evaluate wind velocity [vN, vE, vD] (m/s) at time t_s and altitude AGL."""
        if alt_agl_m <= 0.0:
            shear = 0.0
        elif self.ground_shear_alt_m > 0.0 and alt_agl_m < self.ground_shear_alt_m:
            # Smooth boundary-layer taper from 0 at ground contact to 1 above shear height
            ratio = alt_agl_m / self.ground_shear_alt_m
            shear = 0.5 * (1.0 - math.cos(math.pi * ratio))
        else:
            shear = 1.0

        wn, we, wd = (
            self.steady_ned_mps[0] * shear,
            self.steady_ned_mps[1] * shear,
            self.steady_ned_mps[2] * shear,
        )
        for gust in self.gusts:
            gn, ge, gd = gust.sample(t_s)
            wn += gn * shear
            we += ge * shear
            wd += gd * shear
        return (wn, we, wd)


class WindField:
    """Stateful wrapper allowing dynamic profile updates during a scenario."""

    def __init__(self, profile: WindProfile | None = None) -> None:
        self._profile = profile if profile is not None else WindProfile()

    def set_profile(self, profile: WindProfile) -> None:
        self._profile = profile

    @property
    def profile(self) -> WindProfile:
        return self._profile

    def velocity_ned(self, t_s: float, alt_agl_m: float) -> Tuple[float, float, float]:
        return self._profile.sample_ned(t_s, alt_agl_m)

    @staticmethod
    def combine_profiles(
        steady_ned_mps: Sequence[float],
        gusts: Sequence[GustPulse] = (),
        ground_shear_alt_m: float = 1.5,
    ) -> WindProfile:
        return WindProfile(
            steady_ned_mps=(float(steady_ned_mps[0]), float(steady_ned_mps[1]), float(steady_ned_mps[2])),
            gusts=tuple(gusts),
            ground_shear_alt_m=ground_shear_alt_m,
        )

"""Pure WGS-84 tangent-plane mission validator matching C99 vp_mission.c rules."""

from __future__ import annotations

import math
from typing import Sequence

from ..core.config import SETTINGS, Settings
from ..schemas.mission import (
    MissionValidationIssue,
    MissionValidationReport,
    WaypointInput,
)

WGS84_A_M = 6378137.0
WGS84_E2 = 6.69437999014e-3
DEG_TO_RAD = math.pi / 180.0
NIDAR_ADVISORY_DWELL_MS = 5000


def compute_radii_of_curvature(origin_lat_deg: float) -> tuple[float, float]:
    """Compute WGS-84 meridional (Rn) and prime-vertical cos(lat) (Rm*cos(lat)) radii."""
    lat_rad = origin_lat_deg * DEG_TO_RAD
    sin_lat = math.sin(lat_rad)
    cos_lat = math.cos(lat_rad)
    denom = 1.0 - (WGS84_E2 * sin_lat * sin_lat)
    sqrt_denom = math.sqrt(denom)
    rn_m = (WGS84_A_M * (1.0 - WGS84_E2)) / (denom * sqrt_denom)
    rm_cos_lat_m = (WGS84_A_M / sqrt_denom) * cos_lat
    return rn_m, rm_cos_lat_m


def wrap_lon_delta_deg(dlon_deg: float) -> float:
    """Wrap longitude delta into [-180.0, 180.0] matching vp_gnss_proc.c."""
    while dlon_deg > 180.0:
        dlon_deg -= 360.0
    while dlon_deg < -180.0:
        dlon_deg += 360.0
    return dlon_deg


def geodetic_to_ned(
    origin_lat_deg: float,
    origin_lon_deg: float,
    lat_deg: float,
    lon_deg: float,
    rel_alt_m: float,
    radii: tuple[float, float] | None = None,
) -> tuple[float, float, float]:
    """Project WGS-84 geodetic waypoint + relative altitude (+Up) to local NED (m)."""
    rn_m, rm_cos_lat_m = (
        radii if radii is not None else compute_radii_of_curvature(origin_lat_deg)
    )
    dlat_rad = (lat_deg - origin_lat_deg) * DEG_TO_RAD
    dlon_rad = wrap_lon_delta_deg(lon_deg - origin_lon_deg) * DEG_TO_RAD
    north_m = dlat_rad * rn_m
    east_m = dlon_rad * rm_cos_lat_m
    down_m = -rel_alt_m
    return north_m, east_m, down_m


def validate_mission(
    mission_id: str,
    home_lat_deg: float,
    home_lon_deg: float,
    waypoints: Sequence[WaypointInput],
    settings: Settings = SETTINGS,
) -> MissionValidationReport:
    """Validate mission waypoints against exact C99 vp_mission.c & NIDAR rules."""
    issues: list[MissionValidationIssue] = []

    home_valid = (
        math.isfinite(home_lat_deg)
        and math.isfinite(home_lon_deg)
        and (-89.5 <= home_lat_deg <= 89.5)
        and (-180.0 <= home_lon_deg <= 180.0)
    )
    if not home_valid:
        issues.append(
            MissionValidationIssue(
                waypoint_index=None,
                code="VP_MERR_NO_HOME",
                severity="ERROR",
                message=(
                    f"Home origin ({home_lat_deg}, {home_lon_deg}) must be finite with "
                    "lat in [-89.5, 89.5] and lon in [-180.0, 180.0]."
                ),
            )
        )

    wp_count = len(waypoints)
    if wp_count == 0 or wp_count > settings.mission_max_waypoints:
        issues.append(
            MissionValidationIssue(
                waypoint_index=None,
                code="VP_MERR_COUNT",
                severity="ERROR",
                message=(
                    f"Waypoint count {wp_count} outside allowed range "
                    f"[1, {settings.mission_max_waypoints}]."
                ),
            )
        )

    radii = compute_radii_of_curvature(home_lat_deg) if home_valid else None
    parsed_ned: list[tuple[int, tuple[float, float, float]]] = []
    max_geofence_m = 0.0
    total_distance_m = 0.0
    prev_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)

    for idx, wp in enumerate(waypoints):
        coords_valid = (
            math.isfinite(wp.lat_deg)
            and math.isfinite(wp.lon_deg)
            and (-89.5 <= wp.lat_deg <= 89.5)
            and (-180.0 <= wp.lon_deg <= 180.0)
        )
        if not coords_valid:
            issues.append(
                MissionValidationIssue(
                    waypoint_index=idx,
                    code="VP_MERR_COORD",
                    severity="ERROR",
                    message=(
                        f"Waypoint {idx} coordinates ({wp.lat_deg}, {wp.lon_deg}) outside "
                        "lat [-89.5, 89.5], lon [-180.0, 180.0]."
                    ),
                )
            )

        alt_valid = (
            math.isfinite(wp.rel_alt_m)
            and settings.mission_min_alt_m <= wp.rel_alt_m <= settings.mission_max_alt_m
        )
        if not alt_valid:
            issues.append(
                MissionValidationIssue(
                    waypoint_index=idx,
                    code="VP_MERR_ALTITUDE",
                    severity="ERROR",
                    message=(
                        f"Waypoint {idx} relative altitude {wp.rel_alt_m} m outside "
                        f"[{settings.mission_min_alt_m}, {settings.mission_max_alt_m}] m."
                    ),
                )
            )

        radius_valid = (
            math.isfinite(wp.acceptance_radius_m)
            and settings.mission_min_accept_radius_m
            <= wp.acceptance_radius_m
            <= settings.mission_max_accept_radius_m
        )
        if not radius_valid:
            issues.append(
                MissionValidationIssue(
                    waypoint_index=idx,
                    code="VP_MERR_RADIUS",
                    severity="ERROR",
                    message=(
                        f"Waypoint {idx} acceptance radius {wp.acceptance_radius_m} m outside "
                        f"[{settings.mission_min_accept_radius_m}, "
                        f"{settings.mission_max_accept_radius_m}] m."
                    ),
                )
            )

        speed_valid = (
            math.isfinite(wp.max_speed_mps)
            and 0.0 < wp.max_speed_mps <= settings.mission_max_speed_mps
        )
        if not speed_valid:
            issues.append(
                MissionValidationIssue(
                    waypoint_index=idx,
                    code="VP_MERR_SPEED",
                    severity="ERROR",
                    message=(
                        f"Waypoint {idx} max_speed_mps {wp.max_speed_mps} m/s outside "
                        f"(0.0, {settings.mission_max_speed_mps}] m/s."
                    ),
                )
            )

        dwell_valid = 0 <= wp.dwell_ms <= settings.mission_max_dwell_ms
        if not dwell_valid:
            issues.append(
                MissionValidationIssue(
                    waypoint_index=idx,
                    code="VP_MERR_DWELL",
                    severity="ERROR",
                    message=(
                        f"Waypoint {idx} dwell_ms {wp.dwell_ms} outside "
                        f"[0, {settings.mission_max_dwell_ms}] ms."
                    ),
                )
            )
        elif wp.dwell_ms < NIDAR_ADVISORY_DWELL_MS:
            issues.append(
                MissionValidationIssue(
                    waypoint_index=idx,
                    code="NIDAR_DWELL_ADVISORY",
                    severity="WARNING",
                    message=(
                        f"Waypoint {idx} dwell_ms {wp.dwell_ms} ms is below NIDAR REQ-FM-05 "
                        f"recommended >= {NIDAR_ADVISORY_DWELL_MS} ms hover dwell."
                    ),
                )
            )

        if home_valid and coords_valid:
            rel_alt_safe = wp.rel_alt_m if math.isfinite(wp.rel_alt_m) else 0.0
            ned = geodetic_to_ned(
                home_lat_deg,
                home_lon_deg,
                wp.lat_deg,
                wp.lon_deg,
                rel_alt_safe,
                radii=radii,
            )
            dist_home = math.hypot(ned[0], ned[1])
            if math.isfinite(dist_home):
                max_geofence_m = max(max_geofence_m, dist_home)

            if not math.isfinite(dist_home) or dist_home > settings.mission_max_geofence_radius_m:
                issues.append(
                    MissionValidationIssue(
                        waypoint_index=idx,
                        code="VP_MERR_BOUNDARY",
                        severity="ERROR",
                        message=(
                            f"Waypoint {idx} horizontal distance {dist_home:.2f} m exceeds "
                            f"geofence radius {settings.mission_max_geofence_radius_m} m."
                        ),
                    )
                )

            leg_dist = math.sqrt(
                (ned[0] - prev_ned[0]) ** 2
                + (ned[1] - prev_ned[1]) ** 2
                + (ned[2] - prev_ned[2]) ** 2
            )
            if math.isfinite(leg_dist):
                total_distance_m += leg_dist
                prev_ned = ned

            for prev_idx, prev_pt in parsed_ned:
                dx = ned[0] - prev_pt[0]
                dy = ned[1] - prev_pt[1]
                dz = ned[2] - prev_pt[2]
                spacing = math.sqrt((dx * dx) + (dy * dy) + (dz * dz))
                if not math.isfinite(spacing) or spacing < settings.mission_min_spacing_m:
                    issues.append(
                        MissionValidationIssue(
                            waypoint_index=idx,
                            code="VP_MERR_DUPLICATE",
                            severity="ERROR",
                            message=(
                                f"Waypoint {idx} separation {spacing:.2f} m from waypoint "
                                f"{prev_idx} is below minimum {settings.mission_min_spacing_m} m."
                            ),
                        )
                    )
                    break

            parsed_ned.append((idx, ned))

    valid = not any(issue.severity == "ERROR" for issue in issues)
    return MissionValidationReport(
        mission_id=mission_id,
        valid=valid,
        firmware_upload_supported=False,
        geofence_radius_m=round(max_geofence_m, 3),
        total_distance_m=round(total_distance_m, 3),
        issues=issues,
    )

import type { MissionValidationIssue, WaypointInput } from '../types/gcs';

/**
 * Verified mission validation bounds matching firmware/navigation/mission/vp_mission.c
 * and gcs/backend/app/core/config.py.
 */
export const MISSION_LIMITS = {
  MAX_WAYPOINTS: 5,
  MIN_ALT_M: 1.0,
  MAX_ALT_M: 120.0,
  MIN_RADIUS_M: 0.5,
  MAX_RADIUS_M: 20.0,
  MAX_SPEED_MPS: 5.0,
  MAX_DWELL_MS: 60000,
  MIN_SPACING_M: 1.0,
  MAX_GEOFENCE_M: 1000.0,
  NIDAR_DWELL_MS: 5000,
  MIN_LAT_DEG: -89.5,
  MAX_LAT_DEG: 89.5,
  MIN_LON_DEG: -180.0,
  MAX_LON_DEG: 180.0,
  VERT_ACCEPT_TOL_M: 1.5,
} as const;

const WGS84_A_M = 6378137.0;
const WGS84_E2 = 6.69437999014e-3;
const DEG_TO_RAD = Math.PI / 180.0;
const RAD_TO_DEG = 180.0 / Math.PI;

export interface NedOffset {
  northM: number;
  eastM: number;
  distanceM: number;
  bearingDeg: number;
}

export interface LatLonPoint {
  lat: number;
  lon: number;
}

export interface MissionDraftValidation {
  valid: boolean;
  geofence_radius_m: number;
  total_distance_m: number;
  waypoint_distances_from_home_m: number[];
  issues: MissionValidationIssue[];
}

function wrapLonDeltaDeg(dlonDeg: number): number {
  if (!Number.isFinite(dlonDeg)) {
    return Number.NaN;
  }
  let wrapped = ((dlonDeg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
  if (wrapped === -180.0 && dlonDeg > 0) {
    wrapped = 180.0;
  }
  return wrapped;
}

function computeRadiiOfCurvature(latDeg: number): { rn: number; rmCos: number } {
  const latRad = latDeg * DEG_TO_RAD;
  const sinLat = Math.sin(latRad);
  const cosLat = Math.cos(latRad);
  const denom = 1.0 - WGS84_E2 * sinLat * sinLat;
  const sqrtDenom = Math.sqrt(denom);
  const rn = (WGS84_A_M * (1.0 - WGS84_E2)) / (denom * sqrtDenom);
  const rmCos = (WGS84_A_M / sqrtDenom) * Math.max(1e-9, Math.abs(cosLat));
  return { rn, rmCos };
}

/**
 * Computes clockwise bearing in degrees [0, 360) from NED North/East displacement.
 */
export function computeBearingDeg(northM: number, eastM: number): number {
  if (!Number.isFinite(northM) || !Number.isFinite(eastM)) {
    return Number.NaN;
  }
  if (northM === 0 && eastM === 0) {
    return 0;
  }
  const raw = ((Math.atan2(eastM, northM) * RAD_TO_DEG) + 360.0) % 360.0;
  return raw >= 360.0 ? 0 : raw;
}

/**
 * WGS-84 local tangent-plane projection from origin (lat0, lon0) to target (lat, lon).
 * Matches firmware/estimator/vp_gnss_proc.c (vp_gnss_geodetic_to_ned).
 */
export function nedOffsetMeters(
  lat0: number,
  lon0: number,
  lat: number,
  lon: number,
): NedOffset {
  if (
    !Number.isFinite(lat0) ||
    !Number.isFinite(lon0) ||
    !Number.isFinite(lat) ||
    !Number.isFinite(lon)
  ) {
    return {
      northM: Number.NaN,
      eastM: Number.NaN,
      distanceM: Number.NaN,
      bearingDeg: Number.NaN,
    };
  }
  const { rn, rmCos } = computeRadiiOfCurvature(lat0);
  const dlatRad = (lat - lat0) * DEG_TO_RAD;
  const dlonRad = wrapLonDeltaDeg(lon - lon0) * DEG_TO_RAD;
  const northM = dlatRad * rn;
  const eastM = dlonRad * rmCos;
  const distanceM = Math.hypot(northM, eastM);
  const bearingDeg = computeBearingDeg(northM, eastM);
  return { northM, eastM, distanceM, bearingDeg };
}

/**
 * Inverse WGS-84 local tangent-plane projection from local NED (northM, eastM)
 * around origin (lat0, lon0) back to geodetic degrees.
 */
export function nedToLatLon(
  lat0: number,
  lon0: number,
  northM: number,
  eastM: number,
): LatLonPoint {
  if (
    !Number.isFinite(lat0) ||
    !Number.isFinite(lon0) ||
    !Number.isFinite(northM) ||
    !Number.isFinite(eastM)
  ) {
    return { lat: Number.NaN, lon: Number.NaN };
  }
  const { rn, rmCos } = computeRadiiOfCurvature(lat0);
  const lat = lat0 + (northM / rn) * RAD_TO_DEG;
  const lon = wrapLonDeltaDeg(lon0 + (eastM / rmCos) * RAD_TO_DEG);
  return { lat, lon };
}

/**
 * Generates a closed GeoJSON LinearRing ([lon, lat] pairs) for a true metric circle
 * of radiusM centered at (lat0, lon0).
 */
export function generateCircleRing(
  lat0: number,
  lon0: number,
  radiusM: number,
  segments = 64,
): Array<[number, number]> {
  if (
    !Number.isFinite(lat0) ||
    !Number.isFinite(lon0) ||
    !Number.isFinite(radiusM) ||
    radiusM <= 0
  ) {
    return [];
  }
  const count = Math.max(8, Math.floor(segments));
  const ring: Array<[number, number]> = [];
  for (let i = 0; i < count; i += 1) {
    const theta = (2.0 * Math.PI * i) / count;
    const northM = radiusM * Math.cos(theta);
    const eastM = radiusM * Math.sin(theta);
    const { lat, lon } = nedToLatLon(lat0, lon0, northM, eastM);
    ring.push([lon, lat]);
  }
  if (ring.length > 0) {
    ring.push([ring[0][0], ring[0][1]]);
  }
  return ring;
}

/**
 * Computes distance and return-to-home bearing (from vehicle back to home).
 */
export function computeRthVector(
  homeLat: number,
  homeLon: number,
  vehicleLat: number,
  vehicleLon: number,
): NedOffset {
  const fromHome = nedOffsetMeters(homeLat, homeLon, vehicleLat, vehicleLon);
  if (!Number.isFinite(fromHome.distanceM)) {
    return fromHome;
  }
  const northToHome = -fromHome.northM;
  const eastToHome = -fromHome.eastM;
  return {
    northM: northToHome,
    eastM: eastToHome,
    distanceM: fromHome.distanceM,
    bearingDeg: computeBearingDeg(northToHome, eastToHome),
  };
}

function isValidHomeCoord(lat: number, lon: number): boolean {
  return (
    Number.isFinite(lat) &&
    Number.isFinite(lon) &&
    lat >= MISSION_LIMITS.MIN_LAT_DEG &&
    lat <= MISSION_LIMITS.MAX_LAT_DEG &&
    lon >= MISSION_LIMITS.MIN_LON_DEG &&
    lon <= MISSION_LIMITS.MAX_LON_DEG
  );
}

/**
 * Validates a mission draft client-side using exact C99 vp_mission.c bounds and
 * NIDAR REQ-FM-05 dwell advisory rules.
 */
export function validateMissionDraft(
  homeLat: number,
  homeLon: number,
  waypoints: WaypointInput[],
): MissionDraftValidation {
  const issues: MissionValidationIssue[] = [];
  const homeValid = isValidHomeCoord(homeLat, homeLon);

  if (!homeValid) {
    issues.push({
      waypoint_index: null,
      code: 'NO_HOME',
      severity: 'ERROR',
      message: `Valid home origin required within lat [${MISSION_LIMITS.MIN_LAT_DEG}, ${MISSION_LIMITS.MAX_LAT_DEG}] and lon [${MISSION_LIMITS.MIN_LON_DEG}, ${MISSION_LIMITS.MAX_LON_DEG}].`,
    });
  }

  if (waypoints.length === 0) {
    issues.push({
      waypoint_index: null,
      code: 'COUNT_EMPTY',
      severity: 'ERROR',
      message: 'Mission must contain at least 1 waypoint.',
    });
  } else if (waypoints.length > MISSION_LIMITS.MAX_WAYPOINTS) {
    issues.push({
      waypoint_index: null,
      code: 'COUNT_EXCEEDED',
      severity: 'ERROR',
      message: `Mission has ${waypoints.length} waypoints; maximum allowed is ${MISSION_LIMITS.MAX_WAYPOINTS} (VP_MISSION_MAX_WAYPOINTS).`,
    });
  }

  const parsedNed: Array<{ northM: number; eastM: number; altM: number } | null> = [];
  const distFromHome: number[] = [];
  let maxGeofenceM = 0;
  let totalDistanceM = 0;

  for (let i = 0; i < waypoints.length; i += 1) {
    const wp = waypoints[i];
    const wpLabel = `WP${i + 1}`;
    const coordValid =
      Number.isFinite(wp.lat_deg) &&
      Number.isFinite(wp.lon_deg) &&
      wp.lat_deg >= MISSION_LIMITS.MIN_LAT_DEG &&
      wp.lat_deg <= MISSION_LIMITS.MAX_LAT_DEG &&
      wp.lon_deg >= MISSION_LIMITS.MIN_LON_DEG &&
      wp.lon_deg <= MISSION_LIMITS.MAX_LON_DEG;

    if (!coordValid) {
      issues.push({
        waypoint_index: i,
        code: 'COORD_RANGE',
        severity: 'ERROR',
        message: `${wpLabel} coordinates must be finite and within lat [${MISSION_LIMITS.MIN_LAT_DEG}, ${MISSION_LIMITS.MAX_LAT_DEG}], lon [${MISSION_LIMITS.MIN_LON_DEG}, ${MISSION_LIMITS.MAX_LON_DEG}].`,
      });
    }

    if (
      !Number.isFinite(wp.rel_alt_m) ||
      wp.rel_alt_m < MISSION_LIMITS.MIN_ALT_M ||
      wp.rel_alt_m > MISSION_LIMITS.MAX_ALT_M
    ) {
      issues.push({
        waypoint_index: i,
        code: 'ALTITUDE_OUT_OF_RANGE',
        severity: 'ERROR',
        message: `${wpLabel} relative altitude must be in [${MISSION_LIMITS.MIN_ALT_M}, ${MISSION_LIMITS.MAX_ALT_M}] m.`,
      });
    }

    if (
      !Number.isFinite(wp.acceptance_radius_m) ||
      wp.acceptance_radius_m < MISSION_LIMITS.MIN_RADIUS_M ||
      wp.acceptance_radius_m > MISSION_LIMITS.MAX_RADIUS_M
    ) {
      issues.push({
        waypoint_index: i,
        code: 'RADIUS_OUT_OF_RANGE',
        severity: 'ERROR',
        message: `${wpLabel} acceptance radius must be in [${MISSION_LIMITS.MIN_RADIUS_M}, ${MISSION_LIMITS.MAX_RADIUS_M}] m.`,
      });
    }

    if (
      !Number.isFinite(wp.max_speed_mps) ||
      wp.max_speed_mps <= 0 ||
      wp.max_speed_mps > MISSION_LIMITS.MAX_SPEED_MPS
    ) {
      issues.push({
        waypoint_index: i,
        code: 'SPEED_OUT_OF_RANGE',
        severity: 'ERROR',
        message: `${wpLabel} max speed must be in (0, ${MISSION_LIMITS.MAX_SPEED_MPS}] m/s.`,
      });
    }

    if (
      !Number.isFinite(wp.dwell_ms) ||
      wp.dwell_ms < 0 ||
      wp.dwell_ms > MISSION_LIMITS.MAX_DWELL_MS
    ) {
      issues.push({
        waypoint_index: i,
        code: 'DWELL_OUT_OF_RANGE',
        severity: 'ERROR',
        message: `${wpLabel} dwell must be in [0, ${MISSION_LIMITS.MAX_DWELL_MS}] ms.`,
      });
    } else if (wp.dwell_ms < MISSION_LIMITS.NIDAR_DWELL_MS) {
      issues.push({
        waypoint_index: i,
        code: 'NIDAR_DWELL_ADVISORY',
        severity: 'WARNING',
        message: `${wpLabel} dwell (${wp.dwell_ms} ms) is below NIDAR REQ-FM-05 advisory threshold of ${MISSION_LIMITS.NIDAR_DWELL_MS} ms.`,
      });
    }

    if (homeValid && coordValid) {
      const offset = nedOffsetMeters(homeLat, homeLon, wp.lat_deg, wp.lon_deg);
      distFromHome.push(offset.distanceM);
      if (offset.distanceM > maxGeofenceM) {
        maxGeofenceM = offset.distanceM;
      }

      if (offset.distanceM > MISSION_LIMITS.MAX_GEOFENCE_M) {
        issues.push({
          waypoint_index: i,
          code: 'GEOFENCE_EXCEEDED',
          severity: 'ERROR',
          message: `${wpLabel} is ${offset.distanceM.toFixed(1)} m from home, exceeding the ${MISSION_LIMITS.MAX_GEOFENCE_M} m geofence radius.`,
        });
      }

      const prev = i === 0 ? { northM: 0, eastM: 0 } : parsedNed[i - 1];
      if (prev) {
        totalDistanceM += Math.hypot(
          offset.northM - prev.northM,
          offset.eastM - prev.eastM,
        );
      }

      for (let j = 0; j < i; j += 1) {
        const other = parsedNed[j];
        if (!other) {
          continue;
        }
        const altCurr = Number.isFinite(wp.rel_alt_m) ? wp.rel_alt_m : 0;
        const spacing3d = Math.hypot(
          offset.northM - other.northM,
          offset.eastM - other.eastM,
          altCurr - other.altM,
        );
        if (spacing3d < MISSION_LIMITS.MIN_SPACING_M) {
          issues.push({
            waypoint_index: i,
            code: 'DUPLICATE_WAYPOINT',
            severity: 'ERROR',
            message: `${wpLabel} is only ${spacing3d.toFixed(2)} m (3D) from WP${j + 1} (minimum spacing ${MISSION_LIMITS.MIN_SPACING_M} m).`,
          });
          break;
        }
      }

      parsedNed.push({
        northM: offset.northM,
        eastM: offset.eastM,
        altM: Number.isFinite(wp.rel_alt_m) ? wp.rel_alt_m : 0,
      });
    } else {
      parsedNed.push(null);
      distFromHome.push(Number.NaN);
    }
  }

  const valid = issues.every((issue) => issue.severity !== 'ERROR');

  return {
    valid,
    geofence_radius_m: maxGeofenceM,
    total_distance_m: totalDistanceM,
    waypoint_distances_from_home_m: distFromHome,
    issues,
  };
}

export function formatCoord(
  deg: number | null | undefined,
  axis: 'LAT' | 'LON',
): string {
  if (deg === null || deg === undefined || !Number.isFinite(deg)) {
    return 'N/A';
  }
  const hemi =
    axis === 'LAT' ? (deg >= 0 ? 'N' : 'S') : deg >= 0 ? 'E' : 'W';
  return `${Math.abs(deg).toFixed(6)}° ${hemi}`;
}

export function formatDistanceM(meters: number | null | undefined): string {
  if (meters === null || meters === undefined || !Number.isFinite(meters)) {
    return 'N/A';
  }
  return `${meters.toFixed(1)} m`;
}

export function formatBearingDeg(deg: number | null | undefined): string {
  if (deg === null || deg === undefined || !Number.isFinite(deg)) {
    return 'N/A';
  }
  const norm = ((deg % 360) + 360) % 360;
  return `${Math.round(norm).toString().padStart(3, '0')}°`;
}

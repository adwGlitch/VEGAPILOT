import { describe, expect, it } from 'vitest';
import type { WaypointInput } from '../types/gcs';
import {
  MISSION_LIMITS,
  computeRthVector,
  generateCircleRing,
  nedOffsetMeters,
  nedToLatLon,
  validateMissionDraft,
} from '../utils/geodesy';

const HOME_LAT = 13.0;
const HOME_LON = 77.5;

function makeWpAtOffset(
  seq: number,
  northM: number,
  eastM: number,
  overrides: Partial<WaypointInput> = {},
): WaypointInput {
  const { lat, lon } = nedToLatLon(HOME_LAT, HOME_LON, northM, eastM);
  return {
    seq,
    lat_deg: lat,
    lon_deg: lon,
    rel_alt_m: 15.0,
    acceptance_radius_m: 2.0,
    max_speed_mps: 3.0,
    dwell_ms: MISSION_LIMITS.NIDAR_DWELL_MS,
    ...overrides,
  };
}

describe('MISSION_LIMITS constants', () => {
  it('matches firmware/navigation/mission/vp_mission.c verified bounds', () => {
    expect(MISSION_LIMITS.MAX_WAYPOINTS).toBe(5);
    expect(MISSION_LIMITS.MIN_ALT_M).toBe(1);
    expect(MISSION_LIMITS.MAX_ALT_M).toBe(120);
    expect(MISSION_LIMITS.MIN_RADIUS_M).toBe(0.5);
    expect(MISSION_LIMITS.MAX_RADIUS_M).toBe(20);
    expect(MISSION_LIMITS.MAX_SPEED_MPS).toBe(5);
    expect(MISSION_LIMITS.MAX_DWELL_MS).toBe(60000);
    expect(MISSION_LIMITS.MIN_SPACING_M).toBe(1);
    expect(MISSION_LIMITS.MAX_GEOFENCE_M).toBe(1000);
    expect(MISSION_LIMITS.NIDAR_DWELL_MS).toBe(5000);
  });
});

describe('WGS-84 local tangent-plane geodesy helpers', () => {
  it('performs accurate NED <-> Lat/Lon round-trips across quadrants', () => {
    const vectors = [
      { n: 0, e: 0 },
      { n: 350.25, e: -240.75 },
      { n: -812.4, e: 511.8 },
      { n: 999.0, e: 0 },
    ];

    for (const v of vectors) {
      const pt = nedToLatLon(HOME_LAT, HOME_LON, v.n, v.e);
      const back = nedOffsetMeters(HOME_LAT, HOME_LON, pt.lat, pt.lon);
      expect(back.northM).toBeCloseTo(v.n, 6);
      expect(back.eastM).toBeCloseTo(v.e, 6);
      expect(back.distanceM).toBeCloseTo(Math.hypot(v.n, v.e), 6);
    }
  });

  it('handles high latitudes and antimeridian longitude wrapping cleanly', () => {
    const pt = nedToLatLon(60.0, 179.999, 100.0, 250.0);
    expect(pt.lon).toBeLessThanOrEqual(180.0);
    expect(pt.lon).toBeGreaterThanOrEqual(-180.0);
    const back = nedOffsetMeters(60.0, 179.999, pt.lat, pt.lon);
    expect(back.northM).toBeCloseTo(100.0, 5);
    expect(back.eastM).toBeCloseTo(250.0, 5);
  });

  it('computes cardinal bearings and RTH return vector accurately', () => {
    const northPt = nedToLatLon(HOME_LAT, HOME_LON, 100, 0);
    const eastPt = nedToLatLon(HOME_LAT, HOME_LON, 0, 100);
    const southPt = nedToLatLon(HOME_LAT, HOME_LON, -100, 0);
    const westPt = nedToLatLon(HOME_LAT, HOME_LON, 0, -100);

    expect(nedOffsetMeters(HOME_LAT, HOME_LON, northPt.lat, northPt.lon).bearingDeg).toBeCloseTo(0, 4);
    expect(nedOffsetMeters(HOME_LAT, HOME_LON, eastPt.lat, eastPt.lon).bearingDeg).toBeCloseTo(90, 4);
    expect(nedOffsetMeters(HOME_LAT, HOME_LON, southPt.lat, southPt.lon).bearingDeg).toBeCloseTo(180, 4);
    expect(nedOffsetMeters(HOME_LAT, HOME_LON, westPt.lat, westPt.lon).bearingDeg).toBeCloseTo(270, 4);

    // If vehicle is 100 m North of home, RTH vector points South (180 deg)
    const rth = computeRthVector(HOME_LAT, HOME_LON, northPt.lat, northPt.lon);
    expect(rth.distanceM).toBeCloseTo(100, 4);
    expect(rth.bearingDeg).toBeCloseTo(180, 4);
  });

  it('generates closed metric circle rings for GeoJSON layers', () => {
    const ring = generateCircleRing(HOME_LAT, HOME_LON, 1000, 32);
    expect(ring).toHaveLength(33);
    expect(ring[0]).toEqual(ring[ring.length - 1]);

    for (const [lon, lat] of ring) {
      const offset = nedOffsetMeters(HOME_LAT, HOME_LON, lat, lon);
      expect(offset.distanceM).toBeCloseTo(1000, 3);
    }
  });
});

describe('validateMissionDraft matching vp_mission.c rules', () => {
  it('accepts a valid 5-waypoint NIDAR mission within geofence', () => {
    const wps: WaypointInput[] = [
      makeWpAtOffset(0, 40, 0),
      makeWpAtOffset(1, 40, 60),
      makeWpAtOffset(2, -30, 60),
      makeWpAtOffset(3, -30, -40),
      makeWpAtOffset(4, 15, -20),
    ];

    const report = validateMissionDraft(HOME_LAT, HOME_LON, wps);
    expect(report.valid).toBe(true);
    expect(report.issues).toHaveLength(0);
    expect(report.geofence_radius_m).toBeLessThanOrEqual(MISSION_LIMITS.MAX_GEOFENCE_M);
    expect(report.total_distance_m).toBeGreaterThan(200);
  });

  it('rejects empty missions and >5 waypoint missions', () => {
    const emptyReport = validateMissionDraft(HOME_LAT, HOME_LON, []);
    expect(emptyReport.valid).toBe(false);
    expect(emptyReport.issues.some((i) => i.code === 'COUNT_EMPTY')).toBe(true);

    const sixWps: WaypointInput[] = [
      makeWpAtOffset(0, 10, 0),
      makeWpAtOffset(1, 20, 0),
      makeWpAtOffset(2, 30, 0),
      makeWpAtOffset(3, 40, 0),
      makeWpAtOffset(4, 50, 0),
      makeWpAtOffset(5, 60, 0),
    ];
    const overReport = validateMissionDraft(HOME_LAT, HOME_LON, sixWps);
    expect(overReport.valid).toBe(false);
    expect(overReport.issues.some((i) => i.code === 'COUNT_EXCEEDED')).toBe(true);
  });

  it('rejects waypoints exceeding 1000 m geofence radius and accepts 999 m', () => {
    const inside = validateMissionDraft(HOME_LAT, HOME_LON, [makeWpAtOffset(0, 999, 0)]);
    expect(inside.valid).toBe(true);

    const outside = validateMissionDraft(HOME_LAT, HOME_LON, [makeWpAtOffset(0, 1005, 0)]);
    expect(outside.valid).toBe(false);
    expect(outside.issues.some((i) => i.code === 'GEOFENCE_EXCEEDED' && i.severity === 'ERROR')).toBe(true);
  });

  it('rejects duplicate or overly close waypoints (<1 m spacing)', () => {
    const closeWps: WaypointInput[] = [
      makeWpAtOffset(0, 25, 25),
      makeWpAtOffset(1, 25.5, 25.2), // ~0.54 m away
    ];
    const closeReport = validateMissionDraft(HOME_LAT, HOME_LON, closeWps);
    expect(closeReport.valid).toBe(false);
    expect(closeReport.issues.some((i) => i.code === 'DUPLICATE_WAYPOINT')).toBe(true);

    const validSpaced: WaypointInput[] = [
      makeWpAtOffset(0, 25, 25),
      makeWpAtOffset(1, 26.2, 25),
    ];
    expect(validateMissionDraft(HOME_LAT, HOME_LON, validSpaced).valid).toBe(true);
  });

  it('enforces altitude [1, 120] m and speed (0, 5] m/s bounds', () => {
    expect(
      validateMissionDraft(HOME_LAT, HOME_LON, [makeWpAtOffset(0, 20, 0, { rel_alt_m: 1.0 })]).valid,
    ).toBe(true);
    expect(
      validateMissionDraft(HOME_LAT, HOME_LON, [makeWpAtOffset(0, 20, 0, { rel_alt_m: 120.0 })]).valid,
    ).toBe(true);

    const lowAlt = validateMissionDraft(HOME_LAT, HOME_LON, [makeWpAtOffset(0, 20, 0, { rel_alt_m: 0.5 })]);
    expect(lowAlt.valid).toBe(false);
    expect(lowAlt.issues.some((i) => i.code === 'ALTITUDE_OUT_OF_RANGE')).toBe(true);

    const highAlt = validateMissionDraft(HOME_LAT, HOME_LON, [makeWpAtOffset(0, 20, 0, { rel_alt_m: 125 })]);
    expect(highAlt.valid).toBe(false);
    expect(highAlt.issues.some((i) => i.code === 'ALTITUDE_OUT_OF_RANGE')).toBe(true);

    const zeroSpeed = validateMissionDraft(HOME_LAT, HOME_LON, [makeWpAtOffset(0, 20, 0, { max_speed_mps: 0 })]);
    expect(zeroSpeed.valid).toBe(false);
    expect(zeroSpeed.issues.some((i) => i.code === 'SPEED_OUT_OF_RANGE')).toBe(true);

    const overSpeed = validateMissionDraft(HOME_LAT, HOME_LON, [makeWpAtOffset(0, 20, 0, { max_speed_mps: 5.5 })]);
    expect(overSpeed.valid).toBe(false);
    expect(overSpeed.issues.some((i) => i.code === 'SPEED_OUT_OF_RANGE')).toBe(true);

    expect(
      validateMissionDraft(HOME_LAT, HOME_LON, [makeWpAtOffset(0, 20, 0, { max_speed_mps: 5.0 })]).valid,
    ).toBe(true);
  });

  it('enforces acceptance radius [0.5, 20] m and dwell advisory (<5000 ms) vs error (>60000 ms)', () => {
    const badRadius = validateMissionDraft(HOME_LAT, HOME_LON, [
      makeWpAtOffset(0, 20, 0, { acceptance_radius_m: 0.4 }),
    ]);
    expect(badRadius.valid).toBe(false);
    expect(badRadius.issues.some((i) => i.code === 'RADIUS_OUT_OF_RANGE')).toBe(true);

    const shortDwell = validateMissionDraft(HOME_LAT, HOME_LON, [
      makeWpAtOffset(0, 20, 0, { dwell_ms: 2000 }),
    ]);
    expect(shortDwell.valid).toBe(true);
    expect(shortDwell.issues.some((i) => i.code === 'NIDAR_DWELL_ADVISORY' && i.severity === 'WARNING')).toBe(true);

    const excessiveDwell = validateMissionDraft(HOME_LAT, HOME_LON, [
      makeWpAtOffset(0, 20, 0, { dwell_ms: 65000 }),
    ]);
    expect(excessiveDwell.valid).toBe(false);
    expect(excessiveDwell.issues.some((i) => i.code === 'DWELL_OUT_OF_RANGE')).toBe(true);
  });
});

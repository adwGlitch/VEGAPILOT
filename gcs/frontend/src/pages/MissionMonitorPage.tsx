import React, { useMemo } from 'react';
import {
  Activity,
  AlertTriangle,
  CheckCircle2,
  Compass,
  Lock,
  Navigation,
  Route,
  ShieldAlert,
  Sliders,
} from 'lucide-react';
import { TacticalMapCanvas } from '../components/map/TacticalMapCanvas';
import { useGcs } from '../context/GcsContext';
import {
  formatAltitude,
  formatDistance,
  formatHeading,
  formatSpeed,
  isFiniteNumber,
} from '../utils/formatters';
import {
  MISSION_LIMITS,
  computeRthVector,
  formatBearingDeg,
  nedOffsetMeters,
} from '../utils/geodesy';

const RTL_PIPELINE_STATES = [
  'IDLE',
  'CLIMB_TO_SAFE_ALT',
  'CRUISE_HOME',
  'FINAL_HOVER',
  'HANDOFF_TO_LAND',
  'ABORTED',
] as const;

export const MissionMonitorPage: React.FC = () => {
  const {
    telemetry,
    trail,
    missions,
    stagedMission,
    effectiveConnection,
    units,
    setActiveScreen,
  } = useGcs();

  const missionTel = telemetry?.mission;
  const activeMissionRecord = useMemo(() => {
    if (missionTel?.active_mission_id) {
      const match = missions.find(
        (m) => m.mission_id === missionTel.active_mission_id,
      );
      if (match) return match;
    }
    return stagedMission;
  }, [missionTel?.active_mission_id, missions, stagedMission]);

  const homeLat =
    telemetry?.home_position?.lat_deg ??
    activeMissionRecord?.home_lat_deg ??
    13.0;
  const homeLon =
    telemetry?.home_position?.lon_deg ??
    activeMissionRecord?.home_lon_deg ??
    77.5;

  const vehicleLat = telemetry?.position?.lat_deg ?? null;
  const vehicleLon = telemetry?.position?.lon_deg ?? null;
  const vehicleAlt = telemetry?.position?.relative_altitude_m ?? null;
  const hasVehiclePos = isFiniteNumber(vehicleLat) && isFiniteNumber(vehicleLon);

  const rthVector = useMemo(() => {
    if (!hasVehiclePos) return null;
    return computeRthVector(
      homeLat,
      homeLon,
      vehicleLat as number,
      vehicleLon as number,
    );
  }, [hasVehiclePos, homeLat, homeLon, vehicleLat, vehicleLon]);

  const activeWpIdx = missionTel?.current_waypoint ?? null;
  const firmwareAccepted = missionTel?.firmware_accepted ?? false;
  const missionState =
    missionTel?.state ??
    (activeMissionRecord ? 'STAGED_GCS_PREVIEW' : 'UNAVAILABLE_IN_SIL_ABI');
  const capabilities = telemetry?.failsafe?.capabilities;

  const waypointProgress = useMemo(() => {
    if (!activeMissionRecord) return [];
    return activeMissionRecord.waypoints.map((wp, idx) => {
      const horiz = hasVehiclePos
        ? nedOffsetMeters(
            vehicleLat as number,
            vehicleLon as number,
            wp.lat_deg,
            wp.lon_deg,
          )
        : null;
      const vertDiffM = isFiniteNumber(vehicleAlt)
        ? Math.abs(wp.rel_alt_m - vehicleAlt)
        : null;
      const inAcceptance =
        horiz !== null &&
        horiz.distanceM <= wp.acceptance_radius_m &&
        (vertDiffM === null || vertDiffM <= MISSION_LIMITS.VERT_ACCEPT_TOL_M);

      return {
        idx,
        wp,
        distM: horiz ? horiz.distanceM : null,
        bearingDeg: horiz ? horiz.bearingDeg : null,
        vertDiffM,
        inAcceptance,
      };
    });
  }, [activeMissionRecord, hasVehiclePos, vehicleLat, vehicleLon, vehicleAlt]);

  const currentRtlState = telemetry?.rtl_state ?? null;
  const currentLandState = telemetry?.land_state ?? null;

  return (
    <div className="space-y-4">
      {/* Header */}
      <div className="gcs-panel flex flex-wrap items-center justify-between gap-3 px-4 py-3">
        <div className="flex items-center gap-3">
          <div className="flex h-8 w-8 items-center justify-center rounded border border-cyan-500/40 bg-cyan-950/40 text-cyan-300">
            <Activity className="h-4 w-4" />
          </div>
          <div>
            <h1 className="text-sm font-semibold tracking-wide text-slate-100 uppercase">
              Mission Monitor & Guided / RTL Progress
            </h1>
            <p className="text-xs text-slate-400 font-mono-tech">
              Connection: {effectiveConnection} · Mode:{' '}
              {telemetry?.flight_mode ?? 'N/A'} · Setpoint Owner:{' '}
              {telemetry?.setpoint_owner ?? 'N/A'}
            </p>
          </div>
        </div>

        <div className="flex flex-wrap items-center gap-2">
          <button
            type="button"
            onClick={() => setActiveScreen('mission-planner')}
            className="inline-flex items-center gap-1.5 rounded border border-[#2a3748] bg-[#151e28] px-2.5 py-1.5 text-xs font-mono-tech text-slate-200 hover:border-cyan-500/50 hover:text-cyan-300"
          >
            <Route className="h-3.5 w-3.5" />
            Mission Planner
          </button>
          <button
            type="button"
            onClick={() => setActiveScreen('flight-modes')}
            className="inline-flex items-center gap-1.5 rounded border border-cyan-500/40 bg-cyan-950/40 px-2.5 py-1.5 text-xs font-mono-tech text-cyan-300 hover:bg-cyan-900/40"
          >
            <Sliders className="h-3.5 w-3.5" />
            Flight Modes & RTL
          </button>
        </div>
      </div>

      {/* Explicit Firmware Acceptance / UNAVAILABLE_IN_SIL_ABI Boundary Banner */}
      <div className="gcs-panel border-amber-500/60 bg-amber-950/25 p-4 text-xs">
        <div className="flex flex-wrap items-center justify-between gap-2 border-b border-amber-500/30 pb-2">
          <div className="flex items-center gap-2 font-mono-tech font-semibold text-amber-300">
            <ShieldAlert className="h-4 w-4" />
            <span>
              AUTONOMOUS MISSION FIRMWARE BOUNDARY — UNAVAILABLE_IN_SIL_ABI
            </span>
          </div>
          <div className="flex items-center gap-2 font-mono-tech text-[11px]">
            <span className="rounded border border-red-500/50 bg-red-950/60 px-2 py-0.5 text-red-200">
              firmware_accepted = {String(firmwareAccepted)}
            </span>
            <span className="rounded border border-amber-500/50 bg-amber-950/60 px-2 py-0.5 text-amber-200">
              state = {missionState}
            </span>
          </div>
        </div>
        <p className="mt-2 text-slate-200 leading-relaxed">
          {missionTel?.note ||
            'vegapilot_autopilot_sil.dll does not export vp_mission_load_and_validate or vp_mission_start. Staged missions remain local GCS preview plans only; live closed-loop autonomy in this SIL session operates via Guided NED setpoints, Position Hold, RTL, and Controlled Landing.'}
        </p>
      </div>

      {/* Top Metrics Strip */}
      <div className="grid grid-cols-2 gap-3 lg:grid-cols-5">
        <div className="gcs-panel p-3">
          <div className="text-[10px] font-mono-tech text-slate-400 uppercase">
            Staged Mission
          </div>
          <div className="mt-1 truncate font-mono-tech text-sm text-slate-100">
            {activeMissionRecord ? activeMissionRecord.name : 'NONE STAGED'}
          </div>
          <div className="text-[10px] font-mono-tech text-slate-500 truncate">
            {activeMissionRecord?.mission_id ?? 'N/A'}
          </div>
        </div>

        <div className="gcs-panel p-3">
          <div className="text-[10px] font-mono-tech text-slate-400 uppercase">
            Active WP Index
          </div>
          <div className="mt-1 font-mono-tech text-sm text-amber-300">
            {activeWpIdx !== null
              ? `WP #${activeWpIdx + 1} / ${activeMissionRecord?.waypoint_count ?? missionTel?.waypoint_count ?? '?'}`
              : 'N/A (Preview Only)'}
          </div>
          <div className="text-[10px] font-mono-tech text-slate-500">
            Planned WPs: {activeMissionRecord?.waypoint_count ?? 0} /{' '}
            {MISSION_LIMITS.MAX_WAYPOINTS}
          </div>
        </div>

        <div className="gcs-panel p-3">
          <div className="text-[10px] font-mono-tech text-slate-400 uppercase">
            Flight Mode / Arm
          </div>
          <div className="mt-1 font-mono-tech text-sm text-cyan-300">
            {telemetry?.flight_mode ?? 'N/A'}
          </div>
          <div className="text-[10px] font-mono-tech text-slate-400">
            {telemetry?.armed_state ?? 'N/A'} · Motors:{' '}
            {telemetry?.motors_allowed === null || telemetry?.motors_allowed === undefined
              ? 'N/A'
              : telemetry.motors_allowed
                ? 'ALLOWED'
                : 'LOCKED'}
          </div>
        </div>

        <div className="gcs-panel p-3">
          <div className="text-[10px] font-mono-tech text-slate-400 uppercase">
            RTL / Land State
          </div>
          <div className="mt-1 font-mono-tech text-sm text-emerald-300">
            {currentRtlState ?? 'N/A'}
          </div>
          <div className="text-[10px] font-mono-tech text-slate-400">
            Land: {currentLandState ?? 'N/A'}
          </div>
        </div>

        <div className="gcs-panel p-3">
          <div className="text-[10px] font-mono-tech text-slate-400 uppercase">
            RTH Distance & Bearing
          </div>
          <div className="mt-1 font-mono-tech text-sm text-slate-100">
            {rthVector ? formatDistance(rthVector.distanceM, units) : 'N/A'}
          </div>
          <div className="text-[10px] font-mono-tech text-slate-400">
            To Home: {rthVector ? formatBearingDeg(rthVector.bearingDeg) : 'N/A'}
          </div>
        </div>
      </div>

      {/* Main Content: Map + Live RTL / Guided Progress */}
      <div className="grid grid-cols-1 gap-4 xl:grid-cols-12">
        <div className="xl:col-span-7">
          <TacticalMapCanvas
            homeLat={homeLat}
            homeLon={homeLon}
            vehicleLat={vehicleLat}
            vehicleLon={vehicleLon}
            vehicleHeadingDeg={telemetry?.attitude?.yaw_deg ?? null}
            trail={trail}
            waypoints={activeMissionRecord?.waypoints ?? []}
            activeWaypointIndex={activeWpIdx}
            geofenceRadiusM={MISSION_LIMITS.MAX_GEOFENCE_M}
            interactiveAddWaypoint={false}
            heightClassName="h-[460px] xl:h-[520px]"
          />
        </div>

        <div className="space-y-4 xl:col-span-5">
          {/* Live RTL & Controlled Landing Progress */}
          <section className="gcs-panel p-4 space-y-3">
            <div className="flex items-center justify-between border-b border-[#212c3a] pb-2">
              <div className="flex items-center gap-2 text-xs font-semibold tracking-wider text-emerald-300 uppercase">
                <Compass className="h-3.5 w-3.5" />
                Live RTL & Landing Pipeline
              </div>
              <span className="font-mono-tech text-[10px] text-slate-400">
                Landed:{' '}
                {telemetry?.landed_confirmed === null ||
                telemetry?.landed_confirmed === undefined
                  ? 'N/A'
                  : telemetry.landed_confirmed
                    ? 'YES'
                    : 'NO'}
              </span>
            </div>

            <div className="grid grid-cols-2 gap-1.5 sm:grid-cols-3">
              {RTL_PIPELINE_STATES.map((stateName) => {
                const isActive = currentRtlState === stateName;
                const isAbort = stateName === 'ABORTED' && isActive;
                return (
                  <div
                    key={stateName}
                    className={`rounded border px-2 py-1.5 text-[10px] font-mono-tech ${
                      isAbort
                        ? 'border-red-500/60 bg-red-950/50 text-red-200 font-semibold'
                        : isActive
                          ? 'border-emerald-500/60 bg-emerald-950/50 text-emerald-200 font-semibold'
                          : 'border-[#212c3a] bg-[#0b1016] text-slate-500'
                    }`}
                  >
                    {stateName}
                  </div>
                );
              })}
            </div>

            {/* Position & Velocity Progress */}
            <div className="grid grid-cols-3 gap-2 pt-1 text-xs font-mono-tech">
              <div className="gcs-panel-elevated p-2">
                <div className="text-[10px] text-slate-400">ALT (AGL)</div>
                <div className="text-slate-100">
                  {formatAltitude(vehicleAlt, units)}
                </div>
              </div>
              <div className="gcs-panel-elevated p-2">
                <div className="text-[10px] text-slate-400">GND SPD</div>
                <div className="text-slate-100">
                  {formatSpeed(telemetry?.velocity?.ground_speed_mps, units)}
                </div>
              </div>
              <div className="gcs-panel-elevated p-2">
                <div className="text-[10px] text-slate-400">HEADING</div>
                <div className="text-slate-100">
                  {formatHeading(telemetry?.attitude?.yaw_deg)}
                </div>
              </div>
            </div>

            <div className="grid grid-cols-3 gap-2 text-[11px] font-mono-tech">
              <div className="rounded border border-[#212c3a] bg-[#0b1016] px-2 py-1.5">
                <span className="text-slate-500">N: </span>
                <span className="text-slate-200">
                  {isFiniteNumber(telemetry?.position?.north_m)
                    ? `${telemetry.position.north_m.toFixed(1)}m`
                    : 'N/A'}
                </span>
              </div>
              <div className="rounded border border-[#212c3a] bg-[#0b1016] px-2 py-1.5">
                <span className="text-slate-500">E: </span>
                <span className="text-slate-200">
                  {isFiniteNumber(telemetry?.position?.east_m)
                    ? `${telemetry.position.east_m.toFixed(1)}m`
                    : 'N/A'}
                </span>
              </div>
              <div className="rounded border border-[#212c3a] bg-[#0b1016] px-2 py-1.5">
                <span className="text-slate-500">D: </span>
                <span className="text-slate-200">
                  {isFiniteNumber(telemetry?.position?.down_m)
                    ? `${telemetry.position.down_m.toFixed(1)}m`
                    : 'N/A'}
                </span>
              </div>
            </div>
          </section>

          {/* SIL ABI Capabilities Truth Matrix */}
          <section className="gcs-panel p-4 space-y-2.5">
            <div className="flex items-center justify-between border-b border-[#212c3a] pb-2">
              <span className="text-xs font-semibold tracking-wider text-cyan-300 uppercase">
                Verified SIL C ABI Capabilities
              </span>
              <span className="text-[10px] font-mono-tech text-slate-400">
                vp_ap_sil_*
              </span>
            </div>

            <div className="grid grid-cols-2 gap-2 text-[11px] font-mono-tech">
              {[
                {
                  label: 'Guided NED Setpoint',
                  ok: capabilities?.guided_setpoint_supported ?? false,
                },
                {
                  label: 'RTL Mode',
                  ok: capabilities?.rtl_supported ?? false,
                },
                {
                  label: 'Controlled Land',
                  ok: capabilities?.land_supported ?? false,
                },
                {
                  label: 'FW Mission Upload',
                  ok: capabilities?.mission_upload_supported ?? false,
                },
              ].map((cap) => (
                <div
                  key={cap.label}
                  className={`flex items-center justify-between rounded border px-2.5 py-1.5 ${
                    cap.ok
                      ? 'border-emerald-500/35 bg-emerald-950/25 text-emerald-200'
                      : 'border-amber-500/40 bg-amber-950/25 text-amber-200'
                  }`}
                >
                  <span>{cap.label}</span>
                  {cap.ok ? (
                    <CheckCircle2 className="h-3.5 w-3.5 text-emerald-400" />
                  ) : (
                    <Lock className="h-3.5 w-3.5 text-amber-400" />
                  )}
                </div>
              ))}
            </div>
          </section>

          {/* Staged Preview Waypoint Proximity Table */}
          <section className="gcs-panel p-4">
            <div className="mb-2.5 flex items-center justify-between border-b border-[#212c3a] pb-2">
              <div className="flex items-center gap-2 text-xs font-semibold tracking-wider text-slate-200 uppercase">
                <Navigation className="h-3.5 w-3.5 text-cyan-300" />
                Staged Preview Waypoints
              </div>
              {activeMissionRecord && (
                <span className="text-[10px] font-mono-tech text-slate-400">
                  Route {activeMissionRecord.validation.total_distance_m.toFixed(1)} m
                </span>
              )}
            </div>

            {!activeMissionRecord ? (
              <div className="py-4 text-center text-xs font-mono-tech text-slate-400 space-y-2">
                <p>No mission staged for preview.</p>
                <button
                  type="button"
                  onClick={() => setActiveScreen('mission-planner')}
                  className="rounded border border-cyan-500/40 bg-cyan-950/40 px-3 py-1.5 text-cyan-300 hover:bg-cyan-900/40"
                >
                  Stage a Mission in Planner
                </button>
              </div>
            ) : (
              <div className="space-y-1.5">
                {waypointProgress.map(
                  ({ idx, wp, distM, bearingDeg, vertDiffM, inAcceptance }) => {
                    const isActive = activeWpIdx === idx;
                    return (
                      <div
                        key={`mon-wp-${idx}`}
                        className={`flex items-center justify-between rounded border px-2.5 py-2 text-xs font-mono-tech ${
                          isActive
                            ? 'border-amber-500/60 bg-amber-950/30'
                            : inAcceptance
                              ? 'border-emerald-500/40 bg-emerald-950/20'
                              : 'border-[#212c3a] bg-[#0b1016]'
                        }`}
                      >
                        <div className="flex items-center gap-2">
                          <span
                            className={`inline-flex h-5 w-5 items-center justify-center rounded-full border text-[11px] font-bold ${
                              isActive
                                ? 'border-amber-400 text-amber-300'
                                : 'border-cyan-500/50 text-cyan-300'
                            }`}
                          >
                            {idx + 1}
                          </span>
                          <div>
                            <div className="text-slate-200">
                              Alt {wp.rel_alt_m.toFixed(1)}m · R {wp.acceptance_radius_m.toFixed(1)}m ·{' '}
                              {wp.max_speed_mps.toFixed(1)}m/s
                            </div>
                            <div className="text-[10px] text-slate-400">
                              Dwell {wp.dwell_ms}ms
                              {wp.dwell_ms < MISSION_LIMITS.NIDAR_DWELL_MS && (
                                <span className="ml-1.5 text-amber-300">
                                  (<AlertTriangle className="inline h-3 w-3" /> &lt;5s)
                                </span>
                              )}
                            </div>
                          </div>
                        </div>

                        <div className="text-right">
                          <div
                            className={
                              inAcceptance ? 'text-emerald-300' : 'text-cyan-300'
                            }
                          >
                            {distM !== null ? formatDistance(distM, units) : 'N/A'}
                          </div>
                          <div className="text-[10px] text-slate-400">
                            {bearingDeg !== null
                              ? `${formatBearingDeg(bearingDeg)} · ΔZ ${vertDiffM?.toFixed(1) ?? 'N/A'}m`
                              : 'No UAV pos'}
                          </div>
                        </div>
                      </div>
                    );
                  },
                )}
              </div>
            )}
          </section>
        </div>
      </div>
    </div>
  );
};

export default MissionMonitorPage;

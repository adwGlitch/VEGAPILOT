import React, { useMemo, useState } from 'react';
import {
  AlertTriangle,
  Compass,
  MapPin,
  Navigation,
  Radio,
  Route,
  Satellite,
} from 'lucide-react';
import { TacticalMapCanvas } from '../components/map/TacticalMapCanvas';
import { useGcs } from '../context/GcsContext';
import {
  formatAltitude,
  formatDistance,
  formatHeading,
  formatNumber,
  formatSpeed,
  isFiniteNumber,
} from '../utils/formatters';
import {
  MISSION_LIMITS,
  computeRthVector,
  formatBearingDeg,
  formatCoord,
  nedOffsetMeters,
} from '../utils/geodesy';

function formatGnssFix(fixType: number | null | undefined): string {
  if (!isFiniteNumber(fixType)) return 'N/A';
  switch (Math.round(fixType)) {
    case 0:
    case 1:
      return `${fixType} (NO FIX)`;
    case 2:
      return '2 (2D FIX)';
    case 3:
      return '3 (3D FIX)';
    case 4:
      return '4 (DGPS)';
    case 5:
      return '5 (RTK FLOAT)';
    case 6:
      return '6 (RTK FIXED)';
    default:
      return String(fixType);
  }
}

export const LiveFlightMapPage: React.FC = () => {
  const {
    telemetry,
    trail,
    stagedMission,
    effectiveConnection,
    lastPacketAgeMs,
    units,
    setActiveScreen,
  } = useGcs();

  const [showStagedOverlay, setShowStagedOverlay] = useState<boolean>(true);

  const homeSourceLabel = useMemo(() => {
    if (
      isFiniteNumber(telemetry?.home_position?.lat_deg) &&
      isFiniteNumber(telemetry?.home_position?.lon_deg)
    ) {
      return 'LIVE TELEMETRY HOME';
    }
    if (stagedMission) {
      return 'STAGED MISSION ORIGIN';
    }
    return 'SIL DEFAULT PAD (13.0°N, 77.5°E)';
  }, [telemetry?.home_position?.lat_deg, telemetry?.home_position?.lon_deg, stagedMission]);

  const homeLat =
    telemetry?.home_position?.lat_deg ?? stagedMission?.home_lat_deg ?? 13.0;
  const homeLon =
    telemetry?.home_position?.lon_deg ?? stagedMission?.home_lon_deg ?? 77.5;

  const vehicleLat = telemetry?.position?.lat_deg ?? null;
  const vehicleLon = telemetry?.position?.lon_deg ?? null;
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

  const radialFromHome = useMemo(() => {
    if (!hasVehiclePos) return null;
    return nedOffsetMeters(
      homeLat,
      homeLon,
      vehicleLat as number,
      vehicleLon as number,
    );
  }, [hasVehiclePos, homeLat, homeLon, vehicleLat, vehicleLon]);

  const isStale = effectiveConnection === 'STALE';
  const isDisconnected = effectiveConnection === 'DISCONNECTED';
  const valueToneClass = isDisconnected
    ? 'text-slate-500'
    : isStale
      ? 'text-amber-200/80'
      : 'text-slate-100';

  const connectionBadgeStyle =
    effectiveConnection === 'CONNECTED'
      ? 'border-emerald-500/40 bg-emerald-950/50 text-emerald-300'
      : effectiveConnection === 'STALE'
        ? 'border-amber-500/50 bg-amber-950/60 text-amber-300'
        : 'border-red-500/40 bg-red-950/50 text-red-300';

  const gnssSource = telemetry?.gnss?.source ?? 'UNAVAILABLE';
  const gnssHealthy = telemetry?.gnss?.nav_healthy;
  const overlayWaypoints =
    showStagedOverlay && stagedMission ? stagedMission.waypoints : [];

  return (
    <div className="space-y-4">
      {/* Header Bar */}
      <div className="gcs-panel flex flex-wrap items-center justify-between gap-3 px-4 py-3">
        <div className="flex items-center gap-3">
          <div className="flex h-8 w-8 items-center justify-center rounded border border-cyan-500/40 bg-cyan-950/40 text-cyan-300">
            <Navigation className="h-4 w-4" />
          </div>
          <div>
            <h1 className="text-sm font-semibold tracking-wide text-slate-100 uppercase">
              Live Tactical Flight Map
            </h1>
            <p className="text-xs text-slate-400 font-mono-tech">
              {homeSourceLabel} · Trail {trail.length}/200 pts
            </p>
          </div>
        </div>

        <div className="flex flex-wrap items-center gap-2">
          <span
            className={`inline-flex items-center gap-1.5 rounded border px-2.5 py-1 text-xs font-mono-tech ${connectionBadgeStyle}`}
          >
            <Radio className="h-3.5 w-3.5" />
            <span>{effectiveConnection}</span>
            {isFiniteNumber(lastPacketAgeMs) && (
              <span className="opacity-80">({Math.round(lastPacketAgeMs)} ms)</span>
            )}
          </span>

          <label className="inline-flex cursor-pointer items-center gap-2 rounded border border-[#2a3748] bg-[#151e28] px-2.5 py-1 text-xs text-slate-300">
            <input
              type="checkbox"
              checked={showStagedOverlay}
              onChange={(e) => setShowStagedOverlay(e.target.checked)}
              className="accent-cyan-400"
            />
            <span className="font-mono-tech">
              Preview Route ({stagedMission?.waypoint_count ?? 0} WPs)
            </span>
          </label>

          <button
            type="button"
            onClick={() => setActiveScreen('mission-planner')}
            className="inline-flex items-center gap-1.5 rounded border border-cyan-500/40 bg-cyan-950/40 px-2.5 py-1 text-xs font-mono-tech text-cyan-300 hover:bg-cyan-900/40"
          >
            <Route className="h-3.5 w-3.5" />
            Planner
          </button>
        </div>
      </div>

      {/* Stale / Disconnected Caution Strip */}
      {(isStale || isDisconnected) && (
        <div
          className={`flex items-center justify-between gap-3 rounded border px-3.5 py-2 text-xs font-mono-tech ${
            isStale
              ? 'border-amber-500/50 bg-amber-950/40 text-amber-200'
              : 'border-red-500/40 bg-red-950/40 text-red-200'
          }`}
        >
          <div className="flex items-center gap-2">
            <AlertTriangle className="h-4 w-4 shrink-0" />
            <span>
              {isStale
                ? `TELEMETRY STALE: Last packet age ${lastPacketAgeMs ?? 'N/A'} ms exceeds ${telemetry?.stale_threshold_ms ?? 1500} ms freshness window.`
                : 'TELEMETRY DISCONNECTED: WebSocket offline or simulation stopped. Unknown fields rendered as N/A.'}
            </span>
          </div>
          <span className="uppercase">{telemetry?.data_source ?? 'UNAVAILABLE'}</span>
        </div>
      )}

      {/* Main Tactical Layout: Map + Right Telemetry Stack */}
      <div className="grid grid-cols-1 gap-4 xl:grid-cols-12">
        <div className="xl:col-span-8">
          <TacticalMapCanvas
            homeLat={homeLat}
            homeLon={homeLon}
            vehicleLat={vehicleLat}
            vehicleLon={vehicleLon}
            vehicleHeadingDeg={telemetry?.attitude?.yaw_deg ?? null}
            trail={trail}
            waypoints={overlayWaypoints}
            activeWaypointIndex={telemetry?.mission?.current_waypoint ?? null}
            geofenceRadiusM={
              stagedMission?.validation?.geofence_radius_m &&
              stagedMission.validation.geofence_radius_m > MISSION_LIMITS.MAX_GEOFENCE_M
                ? stagedMission.validation.geofence_radius_m
                : MISSION_LIMITS.MAX_GEOFENCE_M
            }
            interactiveAddWaypoint={false}
            heightClassName="h-[520px] xl:h-[600px]"
          />
        </div>

        {/* Right Side Telemetry Panels */}
        <div className="space-y-4 xl:col-span-4">
          {/* Position & NED Frame */}
          <section className="gcs-panel p-4">
            <div className="mb-3 flex items-center justify-between border-b border-[#212c3a] pb-2">
              <div className="flex items-center gap-2 text-xs font-semibold tracking-wider text-cyan-300 uppercase">
                <MapPin className="h-3.5 w-3.5" />
                Geodetic & Local NED
              </div>
              <span className="rounded border border-[#2a3748] bg-[#151e28] px-1.5 py-0.5 text-[10px] font-mono-tech text-slate-300">
                {telemetry?.flight_mode ?? 'N/A'}
              </span>
            </div>

            <div className="grid grid-cols-2 gap-2.5 text-xs">
              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400 uppercase">Latitude</div>
                <div className={`mt-0.5 font-mono-tech text-sm ${valueToneClass}`}>
                  {formatCoord(vehicleLat, 'LAT')}
                </div>
              </div>
              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400 uppercase">Longitude</div>
                <div className={`mt-0.5 font-mono-tech text-sm ${valueToneClass}`}>
                  {formatCoord(vehicleLon, 'LON')}
                </div>
              </div>
              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400 uppercase">Rel Alt (AGL)</div>
                <div className={`mt-0.5 font-mono-tech text-sm ${valueToneClass}`}>
                  {formatAltitude(telemetry?.position?.relative_altitude_m, units)}
                </div>
              </div>
              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400 uppercase">Heading (Yaw)</div>
                <div className={`mt-0.5 font-mono-tech text-sm ${valueToneClass}`}>
                  {formatHeading(telemetry?.attitude?.yaw_deg)}
                </div>
              </div>
            </div>

            <div className="mt-2.5 grid grid-cols-3 gap-2 text-xs">
              <div className="rounded border border-[#212c3a] bg-[#0b1016] px-2.5 py-2">
                <div className="text-[10px] text-slate-400">NORTH</div>
                <div className={`font-mono-tech text-xs ${valueToneClass}`}>
                  {isFiniteNumber(telemetry?.position?.north_m)
                    ? `${telemetry.position.north_m >= 0 ? '+' : ''}${telemetry.position.north_m.toFixed(2)} m`
                    : 'N/A'}
                </div>
              </div>
              <div className="rounded border border-[#212c3a] bg-[#0b1016] px-2.5 py-2">
                <div className="text-[10px] text-slate-400">EAST</div>
                <div className={`font-mono-tech text-xs ${valueToneClass}`}>
                  {isFiniteNumber(telemetry?.position?.east_m)
                    ? `${telemetry.position.east_m >= 0 ? '+' : ''}${telemetry.position.east_m.toFixed(2)} m`
                    : 'N/A'}
                </div>
              </div>
              <div className="rounded border border-[#212c3a] bg-[#0b1016] px-2.5 py-2">
                <div className="text-[10px] text-slate-400">DOWN</div>
                <div className={`font-mono-tech text-xs ${valueToneClass}`}>
                  {isFiniteNumber(telemetry?.position?.down_m)
                    ? `${telemetry.position.down_m >= 0 ? '+' : ''}${telemetry.position.down_m.toFixed(2)} m`
                    : 'N/A'}
                </div>
              </div>
            </div>

            <div className="mt-2.5 grid grid-cols-2 gap-2 text-xs">
              <div className="rounded border border-[#212c3a] bg-[#0b1016] px-2.5 py-1.5 flex items-center justify-between">
                <span className="text-slate-400">GS</span>
                <span className={`font-mono-tech ${valueToneClass}`}>
                  {formatSpeed(telemetry?.velocity?.ground_speed_mps, units)}
                </span>
              </div>
              <div className="rounded border border-[#212c3a] bg-[#0b1016] px-2.5 py-1.5 flex items-center justify-between">
                <span className="text-slate-400">VS</span>
                <span className={`font-mono-tech ${valueToneClass}`}>
                  {formatSpeed(telemetry?.velocity?.vertical_speed_mps, units)}
                </span>
              </div>
            </div>
          </section>

          {/* RTH Distance & Bearing */}
          <section className="gcs-panel p-4">
            <div className="mb-3 flex items-center justify-between border-b border-[#212c3a] pb-2">
              <div className="flex items-center gap-2 text-xs font-semibold tracking-wider text-emerald-300 uppercase">
                <Compass className="h-3.5 w-3.5" />
                RTH Vector & Geofence
              </div>
              <span className="text-[10px] font-mono-tech text-slate-400">
                RTL: {telemetry?.rtl_state ?? 'N/A'}
              </span>
            </div>

            <div className="grid grid-cols-2 gap-2.5 text-xs">
              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400 uppercase">RTH Distance</div>
                <div
                  className={`mt-0.5 font-mono-tech text-base font-semibold ${
                    rthVector && rthVector.distanceM > MISSION_LIMITS.MAX_GEOFENCE_M
                      ? 'text-red-400'
                      : 'text-emerald-300'
                  }`}
                >
                  {rthVector ? formatDistance(rthVector.distanceM, units) : 'N/A'}
                </div>
              </div>

              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400 uppercase">
                  RTH Bearing (→ Home)
                </div>
                <div className={`mt-0.5 font-mono-tech text-base font-semibold ${valueToneClass}`}>
                  {rthVector ? formatBearingDeg(rthVector.bearingDeg) : 'N/A'}
                </div>
              </div>

              <div className="rounded border border-[#212c3a] bg-[#0b1016] px-2.5 py-2">
                <div className="text-[10px] text-slate-400">HOME → UAV BRG</div>
                <div className={`font-mono-tech text-xs ${valueToneClass}`}>
                  {radialFromHome ? formatBearingDeg(radialFromHome.bearingDeg) : 'N/A'}
                </div>
              </div>

              <div className="rounded border border-[#212c3a] bg-[#0b1016] px-2.5 py-2">
                <div className="text-[10px] text-slate-400">GEOFENCE MARGIN</div>
                <div className={`font-mono-tech text-xs ${valueToneClass}`}>
                  {rthVector
                    ? `${(MISSION_LIMITS.MAX_GEOFENCE_M - rthVector.distanceM).toFixed(1)} m`
                    : 'N/A'}
                </div>
              </div>
            </div>
          </section>

          {/* GNSS Fix / Satellites / HDOP */}
          <section className="gcs-panel p-4">
            <div className="mb-3 flex items-center justify-between border-b border-[#212c3a] pb-2">
              <div className="flex items-center gap-2 text-xs font-semibold tracking-wider text-slate-200 uppercase">
                <Satellite className="h-3.5 w-3.5 text-cyan-300" />
                GNSS Quality
              </div>
              <span
                className={`rounded border px-1.5 py-0.5 text-[10px] font-mono-tech ${
                  gnssSource === 'SIMULATED_PLANT'
                    ? 'border-cyan-500/40 bg-cyan-950/40 text-cyan-300'
                    : 'border-zinc-700 bg-zinc-900 text-zinc-400'
                }`}
              >
                {gnssSource}
              </span>
            </div>

            <div className="grid grid-cols-3 gap-2 text-xs">
              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400">FIX TYPE</div>
                <div className={`mt-0.5 font-mono-tech text-xs ${valueToneClass}`}>
                  {formatGnssFix(telemetry?.gnss?.fix_type)}
                </div>
              </div>
              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400">SATS</div>
                <div className={`mt-0.5 font-mono-tech text-sm ${valueToneClass}`}>
                  {isFiniteNumber(telemetry?.gnss?.satellites)
                    ? telemetry?.gnss?.satellites
                    : 'N/A'}
                </div>
              </div>
              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400">HDOP</div>
                <div className={`mt-0.5 font-mono-tech text-sm ${valueToneClass}`}>
                  {formatNumber(telemetry?.gnss?.hdop, 2)}
                </div>
              </div>
            </div>

            <div className="mt-2.5 flex items-center justify-between rounded border border-[#212c3a] bg-[#0b1016] px-2.5 py-2 text-xs font-mono-tech">
              <span className="text-slate-400">NAV ESTIMATOR</span>
              <span
                className={
                  gnssHealthy === true
                    ? 'text-emerald-300'
                    : gnssHealthy === false
                      ? 'text-amber-300'
                      : 'text-slate-400'
                }
              >
                {telemetry?.gnss?.nav_state ?? 'N/A'}
              </span>
            </div>
          </section>
        </div>
      </div>
    </div>
  );
};

export default LiveFlightMapPage;

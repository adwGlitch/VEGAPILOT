import React from 'react';
import { Activity, Cpu, Map as MapIcon, Radar, Route, ShieldAlert } from 'lucide-react';
import { useGcs } from '../context/GcsContext';
import {
  formatAltitude,
  formatDurationSeconds,
  formatHeading,
  formatIsoDateTime,
  formatNumber,
  formatSpeed,
  isFiniteNumber,
} from '../utils/formatters';
import { MISSION_LIMITS } from '../utils/geodesy';
import { ArtificialHorizon } from '../components/instruments/ArtificialHorizon';
import { MotorBarGrid } from '../components/instruments/MotorBarGrid';
import { StatusBadge } from '../components/instruments/StatusBadge';
import { TacticalMapCanvas } from '../components/map/TacticalMapCanvas';

const DEFAULT_MAP_LAT = 13.0;
const DEFAULT_MAP_LON = 77.5;

export const OverviewPage: React.FC = () => {
  const {
    telemetry,
    trail,
    events,
    stagedMission,
    simStatus,
    effectiveConnection,
    lastPacketAgeMs,
    units,
    setActiveScreen,
  } = useGcs();

  const homeLat = isFiniteNumber(telemetry?.home_position?.lat_deg)
    ? telemetry.home_position.lat_deg
    : stagedMission?.home_lat_deg ?? DEFAULT_MAP_LAT;
  const homeLon = isFiniteNumber(telemetry?.home_position?.lon_deg)
    ? telemetry.home_position.lon_deg
    : stagedMission?.home_lon_deg ?? DEFAULT_MAP_LON;

  const recentAlerts = events.slice(0, 8);

  return (
    <div className="space-y-3">
      {/* Top Status Tiles */}
      <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-5 gap-2.5">
        <div className="gcs-panel p-3 space-y-1.5">
          <div className="text-[10px] font-mono-tech uppercase text-[#8b9bb0]">Link Status</div>
          <div className="flex items-center justify-between gap-2">
            <StatusBadge status={effectiveConnection} />
            <span className="text-xs font-mono-tech text-slate-300">
              {lastPacketAgeMs !== null ? `${Math.round(lastPacketAgeMs)} ms` : 'N/A'}
            </span>
          </div>
          <div className="text-[11px] font-mono-tech text-[#8b9bb0]">
            SEQ: {telemetry?.sequence ?? 'N/A'} · SRC: {telemetry?.data_source ?? 'UNAVAILABLE'}
          </div>
        </div>

        <div className="gcs-panel p-3 space-y-1.5">
          <div className="text-[10px] font-mono-tech uppercase text-[#8b9bb0]">Arm & Flight Mode</div>
          <div className="flex items-center justify-between gap-2">
            <StatusBadge status={telemetry?.armed_state ?? 'UNAVAILABLE'} />
            <span className="text-xs font-mono-tech font-semibold text-cyan-300 truncate">
              {telemetry?.flight_mode ?? 'N/A'}
            </span>
          </div>
          <div className="text-[11px] font-mono-tech text-[#8b9bb0] truncate">
            OWNER: {telemetry?.setpoint_owner ?? 'N/A'}
          </div>
        </div>

        <div className="gcs-panel p-3 space-y-1.5">
          <div className="text-[10px] font-mono-tech uppercase text-[#8b9bb0]">Battery Bus</div>
          <div className="flex items-baseline justify-between gap-2 font-mono-tech">
            <span className="text-base font-bold text-emerald-300">
              {formatNumber(telemetry?.battery?.voltage_v, 2, 'V')}
            </span>
            <span className="text-xs text-slate-300">
              {formatNumber(telemetry?.battery?.percentage, 1, '%')}
            </span>
          </div>
          <div className="text-[11px] font-mono-tech text-[#8b9bb0]">
            CURR: {formatNumber(telemetry?.battery?.current_a, 2, 'A')} ·{' '}
            {telemetry?.battery?.source ?? 'UNAVAILABLE'}
          </div>
        </div>

        <div className="gcs-panel p-3 space-y-1.5">
          <div className="text-[10px] font-mono-tech uppercase text-[#8b9bb0]">Navigation & GNSS</div>
          <div className="flex items-baseline justify-between gap-2 font-mono-tech">
            <span className="text-base font-bold text-cyan-300">
              {formatAltitude(telemetry?.position?.relative_altitude_m, units, 1)}
            </span>
            <span className="text-xs text-slate-200">
              {formatSpeed(telemetry?.velocity?.ground_speed_mps, units, 1)}
            </span>
          </div>
          <div className="text-[11px] font-mono-tech text-[#8b9bb0]">
            SATS: {telemetry?.gnss?.satellites ?? 'N/A'} · HDG:{' '}
            {formatHeading(telemetry?.attitude?.yaw_deg)}
          </div>
        </div>

        <div className="gcs-panel p-3 space-y-1.5">
          <div className="text-[10px] font-mono-tech uppercase text-[#8b9bb0]">SIL Runtime</div>
          <div className="flex items-center justify-between gap-2">
            <StatusBadge status={simStatus?.status ?? 'STOPPED'} />
            <span className="text-xs font-mono-tech text-slate-200">
              {formatDurationSeconds(simStatus?.elapsed_sim_s)}
            </span>
          </div>
          <div className="text-[11px] font-mono-tech text-[#8b9bb0] truncate">
            PRESET: {simStatus?.preset ?? 'N/A'}
          </div>
        </div>
      </div>

      {/* Main Split: Instruments + Tactical Map */}
      <div className="grid grid-cols-1 xl:grid-cols-12 gap-3">
        <div className="xl:col-span-5 space-y-3">
          <ArtificialHorizon
            rollDeg={telemetry?.attitude?.roll_deg ?? null}
            pitchDeg={telemetry?.attitude?.pitch_deg ?? null}
            yawDeg={telemetry?.attitude?.yaw_deg ?? null}
            attitudeValid={telemetry?.attitude?.valid ?? null}
            connectionState={effectiveConnection}
            altitudeM={telemetry?.position?.relative_altitude_m ?? null}
            groundSpeedMps={telemetry?.velocity?.ground_speed_mps ?? null}
            verticalSpeedMps={telemetry?.velocity?.vertical_speed_mps ?? null}
            units={units}
            flightMode={telemetry?.flight_mode ?? null}
            armedState={telemetry?.armed_state ?? null}
          />

          <MotorBarGrid
            pwmUs={telemetry?.actuators?.pwm_us ?? null}
            motorNorm={telemetry?.actuators?.motor_norm ?? null}
            saturated={telemetry?.actuators?.saturated ?? null}
            motorsAllowed={telemetry?.motors_allowed ?? null}
            compact
          />
        </div>

        <div className="xl:col-span-7 space-y-3">
          <div className="gcs-panel p-3 space-y-2">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <div className="flex items-center gap-2">
                <span className="text-xs font-mono-tech uppercase tracking-wider text-slate-200 font-semibold">
                  Tactical Situational Map
                </span>
                {stagedMission && (
                  <StatusBadge
                    status="STAGED_GCS_PREVIEW"
                    label={`STAGED: ${stagedMission.name}`}
                  />
                )}
              </div>
              <button
                type="button"
                onClick={() => setActiveScreen('map')}
                className="text-[11px] font-mono-tech text-cyan-300 hover:text-cyan-200 cursor-pointer"
              >
                OPEN FULL MAP →
              </button>
            </div>

            <TacticalMapCanvas
              homeLat={homeLat}
              homeLon={homeLon}
              vehicleLat={telemetry?.position?.lat_deg ?? null}
              vehicleLon={telemetry?.position?.lon_deg ?? null}
              vehicleHeadingDeg={telemetry?.attitude?.yaw_deg ?? null}
              trail={trail}
              waypoints={stagedMission?.waypoints ?? []}
              activeWaypointIndex={telemetry?.mission?.current_waypoint ?? null}
              geofenceRadiusM={
                stagedMission?.validation?.geofence_radius_m ?? MISSION_LIMITS.MAX_GEOFENCE_M
              }
              heightClassName="h-[340px]"
            />
          </div>

          {/* Quick Nav Strip */}
          <div className="gcs-panel p-3">
            <div className="text-[11px] font-mono-tech uppercase text-[#8b9bb0] mb-2">
              Quick Navigation
            </div>
            <div className="grid grid-cols-2 sm:grid-cols-3 md:grid-cols-6 gap-2 text-xs font-mono-tech">
              {[
                { id: 'map' as const, label: 'Live Map', icon: MapIcon },
                { id: 'sim-lab' as const, label: 'Sim Lab', icon: Cpu },
                { id: 'telemetry' as const, label: 'Charts', icon: Activity },
                { id: 'mission-planner' as const, label: 'Planner', icon: Route },
                { id: 'sensor-health' as const, label: 'Sensors', icon: Radar },
                { id: 'flight-modes' as const, label: 'Safety', icon: ShieldAlert },
              ].map((nav) => {
                const Icon = nav.icon;
                return (
                  <button
                    key={nav.id}
                    type="button"
                    onClick={() => setActiveScreen(nav.id)}
                    className="flex items-center justify-center gap-1.5 px-2.5 py-2 rounded bg-[#141c25] hover:bg-[#1b2735] border border-[#2a3748] text-slate-200 cursor-pointer"
                  >
                    <Icon className="w-3.5 h-3.5 text-cyan-400 shrink-0" />
                    <span>{nav.label}</span>
                  </button>
                );
              })}
            </div>
          </div>
        </div>
      </div>

      {/* Bottom Recent Alerts */}
      <div className="gcs-panel p-3 space-y-2">
        <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
          <span className="text-xs font-mono-tech uppercase tracking-wider text-slate-200 font-semibold">
            Recent Alerts & System Events
          </span>
          <button
            type="button"
            onClick={() => setActiveScreen('events')}
            className="text-[11px] font-mono-tech text-cyan-300 hover:text-cyan-200 cursor-pointer"
          >
            VIEW FULL LOG ({events.length}) →
          </button>
        </div>
        {recentAlerts.length === 0 ? (
          <div className="text-xs font-mono-tech text-slate-500 py-2">
            No alerts or events recorded yet.
          </div>
        ) : (
          <div className="divide-y divide-[#1a2430] text-xs font-mono-tech">
            {recentAlerts.map((ev, idx) => (
              <div
                key={`${ev.id ?? 'ev'}-${ev.timestamp_ms}-${idx}`}
                className="py-1.5 flex flex-wrap items-center justify-between gap-2"
              >
                <div className="flex items-center gap-2 min-w-0">
                  <StatusBadge status={ev.severity} />
                  <span className="text-cyan-300 shrink-0">[{ev.category}]</span>
                  <span className="text-slate-200 truncate">{ev.message}</span>
                </div>
                <span className="text-[11px] text-[#8b9bb0] shrink-0">
                  {formatIsoDateTime(ev.timestamp_ms)}
                </span>
              </div>
            ))}
          </div>
        )}
      </div>
    </div>
  );
};

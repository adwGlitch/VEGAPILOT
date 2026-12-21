import React, { useMemo } from 'react';
import { useGcs } from '../context/GcsContext';
import {
  altitudeUnitLabel,
  convertAltitudeValue,
  convertSpeedValue,
  convertVerticalSpeedValue,
  formatAltitude,
  formatCoord,
  formatHeading,
  formatNumber,
  formatSpeed,
  formatTimestampMs,
  formatVerticalSpeed,
  isFiniteNumber,
  speedUnitLabel,
  verticalSpeedUnitLabel,
} from '../utils/formatters';
import { MotorBarGrid } from '../components/instruments/MotorBarGrid';
import { StatusBadge } from '../components/instruments/StatusBadge';
import { TelemetryChart } from '../components/instruments/TelemetryChart';

function meanMotorPct(motorNorm: number[] | null | undefined): number | null {
  if (!motorNorm || motorNorm.length === 0) return null;
  const nums = motorNorm.filter((v) => isFiniteNumber(v));
  if (nums.length === 0) return null;
  const avg = nums.reduce((acc, v) => acc + v, 0) / nums.length;
  return Number((avg * 100).toFixed(1));
}

export const TelemetryDashboardPage: React.FC = () => {
  const { telemetry, history, effectiveConnection, units } = useGcs();
  const isStale = effectiveConnection !== 'CONNECTED';

  const chartSeriesData = useMemo(() => {
    const labels: string[] = [];
    const roll: Array<number | null> = [];
    const pitch: Array<number | null> = [];
    const alt: Array<number | null> = [];
    const vvel: Array<number | null> = [];
    const groundSpd: Array<number | null> = [];
    const throttlePct: Array<number | null> = [];
    const battV: Array<number | null> = [];
    const battA: Array<number | null> = [];

    for (const pkt of history) {
      labels.push(
        isFiniteNumber(pkt.simulation?.elapsed_sim_s)
          ? `${pkt.simulation.elapsed_sim_s.toFixed(1)}s`
          : formatTimestampMs(pkt.timestamp_ms)
      );

      const attValid = pkt.attitude?.valid === true;
      roll.push(attValid && isFiniteNumber(pkt.attitude?.roll_deg) ? pkt.attitude.roll_deg : null);
      pitch.push(attValid && isFiniteNumber(pkt.attitude?.pitch_deg) ? pkt.attitude.pitch_deg : null);

      alt.push(convertAltitudeValue(pkt.position?.relative_altitude_m, units));
      vvel.push(convertVerticalSpeedValue(pkt.velocity?.vertical_speed_mps, units));

      groundSpd.push(convertSpeedValue(pkt.velocity?.ground_speed_mps, units));
      throttlePct.push(meanMotorPct(pkt.actuators?.motor_norm));

      battV.push(isFiniteNumber(pkt.battery?.voltage_v) ? pkt.battery.voltage_v : null);
      battA.push(isFiniteNumber(pkt.battery?.current_a) ? pkt.battery.current_a : null);
    }

    return { labels, roll, pitch, alt, vvel, groundSpd, throttlePct, battV, battA };
  }, [history, units]);

  return (
    <div className="space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h1 className="text-base font-mono-tech font-bold uppercase tracking-wider text-slate-100">
            Live Telemetry Dashboard
          </h1>
          <p className="text-xs text-[#8b9bb0]">
            Bounded {history.length} / 300 sample ring · Units: {units}
          </p>
        </div>
        <div className="flex items-center gap-2">
          <StatusBadge status={effectiveConnection} />
          <StatusBadge status={telemetry?.data_source ?? 'UNAVAILABLE'} />
        </div>
      </div>

      {/* 2x2 Chart.js Grid */}
      <div className="grid grid-cols-1 xl:grid-cols-2 gap-3">
        <TelemetryChart
          title="Attitude Euler Angles"
          unit="deg"
          labels={chartSeriesData.labels}
          stale={isStale}
          series={[
            { label: 'Roll (deg)', data: chartSeriesData.roll, color: '#22d3ee' },
            { label: 'Pitch (deg)', data: chartSeriesData.pitch, color: '#f59e0b' },
          ]}
        />

        <TelemetryChart
          title="Altitude & Vertical Speed"
          unit={altitudeUnitLabel(units)}
          secondaryUnit={verticalSpeedUnitLabel(units)}
          labels={chartSeriesData.labels}
          stale={isStale}
          series={[
            { label: `Rel Alt (${altitudeUnitLabel(units)})`, data: chartSeriesData.alt, color: '#22d3ee', yAxisID: 'y' },
            { label: `Vert Speed (${verticalSpeedUnitLabel(units)})`, data: chartSeriesData.vvel, color: '#10b981', yAxisID: 'y1' },
          ]}
        />

        <TelemetryChart
          title="Ground Speed & Mean Motor Command"
          unit={speedUnitLabel(units)}
          secondaryUnit="%"
          labels={chartSeriesData.labels}
          stale={isStale}
          series={[
            { label: `Ground Speed (${speedUnitLabel(units)})`, data: chartSeriesData.groundSpd, color: '#38bdf8', yAxisID: 'y' },
            { label: 'Mean Motor (%)', data: chartSeriesData.throttlePct, color: '#a78bfa', yAxisID: 'y1' },
          ]}
        />

        <TelemetryChart
          title="Battery Voltage & Current"
          unit="V"
          secondaryUnit="A"
          labels={chartSeriesData.labels}
          stale={isStale}
          series={[
            { label: 'Voltage (V)', data: chartSeriesData.battV, color: '#10b981', yAxisID: 'y' },
            { label: 'Current (A)', data: chartSeriesData.battA, color: '#f59e0b', yAxisID: 'y1' },
          ]}
        />
      </div>

      {/* Tabular Precision Readouts */}
      <div className="grid grid-cols-1 md:grid-cols-2 xl:grid-cols-4 gap-3">
        <div className="gcs-panel p-3 space-y-2">
          <div className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold border-b border-[#212c3a] pb-1.5">
            Position & Local NED
          </div>
          <dl className="grid grid-cols-2 gap-y-1.5 text-xs font-mono-tech">
            <dt className="text-[#8b9bb0]">Latitude</dt>
            <dd className="text-right text-slate-100">{formatCoord(telemetry?.position?.lat_deg)}</dd>
            <dt className="text-[#8b9bb0]">Longitude</dt>
            <dd className="text-right text-slate-100">{formatCoord(telemetry?.position?.lon_deg)}</dd>
            <dt className="text-[#8b9bb0]">Rel Altitude</dt>
            <dd className="text-right text-cyan-300">{formatAltitude(telemetry?.position?.relative_altitude_m, units, 2)}</dd>
            <dt className="text-[#8b9bb0]">North (m)</dt>
            <dd className="text-right text-slate-100">{formatNumber(telemetry?.position?.north_m, 2)}</dd>
            <dt className="text-[#8b9bb0]">East (m)</dt>
            <dd className="text-right text-slate-100">{formatNumber(telemetry?.position?.east_m, 2)}</dd>
            <dt className="text-[#8b9bb0]">Down (m)</dt>
            <dd className="text-right text-slate-100">{formatNumber(telemetry?.position?.down_m, 2)}</dd>
          </dl>
        </div>

        <div className="gcs-panel p-3 space-y-2">
          <div className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold border-b border-[#212c3a] pb-1.5">
            Velocity Vector
          </div>
          <dl className="grid grid-cols-2 gap-y-1.5 text-xs font-mono-tech">
            <dt className="text-[#8b9bb0]">Ground Speed</dt>
            <dd className="text-right text-slate-100">{formatSpeed(telemetry?.velocity?.ground_speed_mps, units, 2)}</dd>
            <dt className="text-[#8b9bb0]">Vertical Speed</dt>
            <dd className="text-right text-emerald-300">{formatVerticalSpeed(telemetry?.velocity?.vertical_speed_mps, units)}</dd>
            <dt className="text-[#8b9bb0]">Vel North</dt>
            <dd className="text-right text-slate-100">{formatSpeed(telemetry?.velocity?.north_mps, units, 2)}</dd>
            <dt className="text-[#8b9bb0]">Vel East</dt>
            <dd className="text-right text-slate-100">{formatSpeed(telemetry?.velocity?.east_mps, units, 2)}</dd>
            <dt className="text-[#8b9bb0]">Vel Down</dt>
            <dd className="text-right text-slate-100">{formatSpeed(telemetry?.velocity?.down_mps, units, 2)}</dd>
            <dt className="text-[#8b9bb0]">Heading</dt>
            <dd className="text-right text-cyan-300">{formatHeading(telemetry?.attitude?.yaw_deg)}</dd>
          </dl>
        </div>

        <div className="gcs-panel p-3 space-y-2">
          <div className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold border-b border-[#212c3a] pb-1.5">
            Attitude & Timing
          </div>
          <dl className="grid grid-cols-2 gap-y-1.5 text-xs font-mono-tech">
            <dt className="text-[#8b9bb0]">Roll</dt>
            <dd className="text-right text-slate-100">{formatNumber(telemetry?.attitude?.roll_deg, 2, '°')}</dd>
            <dt className="text-[#8b9bb0]">Pitch</dt>
            <dd className="text-right text-slate-100">{formatNumber(telemetry?.attitude?.pitch_deg, 2, '°')}</dd>
            <dt className="text-[#8b9bb0]">Yaw</dt>
            <dd className="text-right text-slate-100">{formatNumber(telemetry?.attitude?.yaw_deg, 2, '°')}</dd>
            <dt className="text-[#8b9bb0]">Attitude Valid</dt>
            <dd className="text-right text-slate-100">
              {telemetry?.attitude?.valid === null || telemetry?.attitude?.valid === undefined
                ? 'N/A'
                : telemetry.attitude.valid
                  ? 'TRUE'
                  : 'FALSE'}
            </dd>
            <dt className="text-[#8b9bb0]">Packet Seq</dt>
            <dd className="text-right text-slate-100">{telemetry?.sequence ?? 'N/A'}</dd>
            <dt className="text-[#8b9bb0]">Sim Time</dt>
            <dd className="text-right text-slate-100">
              {isFiniteNumber(telemetry?.sim_time_us)
                ? `${(telemetry.sim_time_us / 1_000_000).toFixed(2)} s`
                : 'N/A'}
            </dd>
          </dl>
        </div>

        <div className="gcs-panel p-3 space-y-2">
          <div className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold border-b border-[#212c3a] pb-1.5">
            Power & GNSS Feed
          </div>
          <dl className="grid grid-cols-2 gap-y-1.5 text-xs font-mono-tech">
            <dt className="text-[#8b9bb0]">Battery V</dt>
            <dd className="text-right text-emerald-300">{formatNumber(telemetry?.battery?.voltage_v, 2, 'V')}</dd>
            <dt className="text-[#8b9bb0]">Battery A</dt>
            <dd className="text-right text-slate-100">{formatNumber(telemetry?.battery?.current_a, 2, 'A')}</dd>
            <dt className="text-[#8b9bb0]">Battery %</dt>
            <dd className="text-right text-slate-100">{formatNumber(telemetry?.battery?.percentage, 1, '%')}</dd>
            <dt className="text-[#8b9bb0]">GNSS Fix / Sats</dt>
            <dd className="text-right text-slate-100">
              {isFiniteNumber(telemetry?.gnss?.fix_type) || isFiniteNumber(telemetry?.gnss?.satellites)
                ? `${telemetry?.gnss?.fix_type ?? 'N/A'} / ${telemetry?.gnss?.satellites ?? 'N/A'}`
                : 'N/A'}
            </dd>
            <dt className="text-[#8b9bb0]">GNSS HDOP</dt>
            <dd className="text-right text-slate-100">{formatNumber(telemetry?.gnss?.hdop, 2)}</dd>
            <dt className="text-[#8b9bb0]">Plant Source</dt>
            <dd className="text-right text-amber-300">{telemetry?.battery?.source ?? 'UNAVAILABLE'}</dd>
          </dl>
        </div>
      </div>

      <MotorBarGrid
        pwmUs={telemetry?.actuators?.pwm_us ?? null}
        motorNorm={telemetry?.actuators?.motor_norm ?? null}
        saturated={telemetry?.actuators?.saturated ?? null}
        motorsAllowed={telemetry?.motors_allowed ?? null}
      />
    </div>
  );
};

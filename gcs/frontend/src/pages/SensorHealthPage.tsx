import React from 'react';
import { useGcs } from '../context/GcsContext';
import type { SensorChannelHealth } from '../types/gcs';
import { formatMicroseconds, formatNumber } from '../utils/formatters';
import { StatusBadge } from '../components/instruments/StatusBadge';

interface ChannelMeta {
  key: keyof NonNullable<ReturnType<typeof useGcs>['telemetry']>['sensor_health'];
  label: string;
  rateNote: string;
}

const CHANNELS: ChannelMeta[] = [
  { key: 'imu', label: 'IMU (Accel + Gyro)', rateNote: '250 Hz SIL synthesis' },
  { key: 'barometer', label: 'Barometer (Pressure / Alt)', rateNote: '50 Hz SIL synthesis' },
  { key: 'gnss', label: 'GNSS Receiver', rateNote: '10 Hz SIL synthesis' },
  { key: 'magnetometer', label: 'Magnetometer (3-Axis)', rateNote: '50 Hz SIL synthesis' },
  { key: 'rc', label: 'RC Control Link', rateNote: '50 Hz SIL synthesis' },
];

export const SensorHealthPage: React.FC = () => {
  const { telemetry, effectiveConnection } = useGcs();
  const matrix = telemetry?.sensor_health ?? null;

  return (
    <div className="space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h1 className="text-base font-mono-tech font-bold uppercase tracking-wider text-slate-100">
            Sensor Health Matrix
          </h1>
          <p className="text-xs text-[#8b9bb0]">
            Real-time sensor validity flags, microsecond sample timestamps, and fault notes
          </p>
        </div>
        <div className="flex items-center gap-2">
          <StatusBadge status={effectiveConnection} />
          <StatusBadge status={telemetry?.data_source ?? 'UNAVAILABLE'} />
        </div>
      </div>

      {/* 5-Channel Matrix Table */}
      <div className="gcs-panel overflow-hidden">
        <div className="overflow-x-auto">
          <table className="w-full text-left border-collapse font-mono-tech text-xs">
            <thead>
              <tr className="bg-[#141c25] border-b border-[#212c3a] text-[11px] uppercase text-[#8b9bb0]">
                <th className="py-2.5 px-3">Sensor Channel</th>
                <th className="py-2.5 px-3">Health State</th>
                <th className="py-2.5 px-3">Valid Flag</th>
                <th className="py-2.5 px-3">Last Sample Timestamp</th>
                <th className="py-2.5 px-3">Diagnostic Detail</th>
              </tr>
            </thead>
            <tbody className="divide-y divide-[#1a2430]">
              {CHANNELS.map((ch) => {
                const info: SensorChannelHealth | null = matrix ? matrix[ch.key] : null;
                const state = info?.state ?? 'UNAVAILABLE';
                const validStr =
                  info?.valid === true ? 'VALID' : info?.valid === false ? 'INVALID' : 'N/A';

                return (
                  <tr key={ch.key} className="hover:bg-[#121a23]">
                    <td className="py-2.5 px-3">
                      <div className="text-slate-100 font-semibold">{ch.label}</div>
                      <div className="text-[10px] text-[#6d7e94]">{ch.rateNote}</div>
                    </td>
                    <td className="py-2.5 px-3">
                      <StatusBadge status={state} />
                    </td>
                    <td className="py-2.5 px-3">
                      <span
                        className={
                          info?.valid === true
                            ? 'text-emerald-300'
                            : info?.valid === false
                              ? 'text-red-300 font-semibold'
                              : 'text-slate-500'
                        }
                      >
                        {validStr}
                      </span>
                    </td>
                    <td className="py-2.5 px-3 text-slate-200">
                      {formatMicroseconds(info?.last_sample_us)}
                    </td>
                    <td className="py-2.5 px-3 text-[#9fb0c4]">
                      {info?.detail && info.detail.trim().length > 0 ? info.detail : 'N/A'}
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      </div>

      {/* GNSS & Battery Provenance */}
      <div className="grid grid-cols-1 md:grid-cols-2 gap-3">
        <div className="gcs-panel p-3 space-y-2">
          <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
            <h2 className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
              GNSS & Navigation Estimator
            </h2>
            <StatusBadge status={telemetry?.gnss?.source ?? 'UNAVAILABLE'} />
          </div>
          <dl className="grid grid-cols-2 gap-y-1.5 text-xs font-mono-tech">
            <dt className="text-[#8b9bb0]">Fix Type</dt>
            <dd className="text-right text-slate-100">{telemetry?.gnss?.fix_type ?? 'N/A'}</dd>
            <dt className="text-[#8b9bb0]">Satellites</dt>
            <dd className="text-right text-slate-100">{telemetry?.gnss?.satellites ?? 'N/A'}</dd>
            <dt className="text-[#8b9bb0]">HDOP</dt>
            <dd className="text-right text-slate-100">{formatNumber(telemetry?.gnss?.hdop, 2)}</dd>
            <dt className="text-[#8b9bb0]">Nav Estimator State</dt>
            <dd className="text-right text-cyan-300">{telemetry?.gnss?.nav_state ?? 'N/A'}</dd>
            <dt className="text-[#8b9bb0]">Nav Healthy</dt>
            <dd className="text-right">
              {telemetry?.gnss?.nav_healthy === true
                ? 'TRUE'
                : telemetry?.gnss?.nav_healthy === false
                  ? 'FALSE'
                  : 'N/A'}
            </dd>
          </dl>
        </div>

        <div className="gcs-panel p-3 space-y-2">
          <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
            <h2 className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
              Battery & Power Model
            </h2>
            <StatusBadge status={telemetry?.battery?.source ?? 'UNAVAILABLE'} />
          </div>
          <dl className="grid grid-cols-2 gap-y-1.5 text-xs font-mono-tech">
            <dt className="text-[#8b9bb0]">Terminal Voltage</dt>
            <dd className="text-right text-emerald-300">
              {formatNumber(telemetry?.battery?.voltage_v, 2, 'V')}
            </dd>
            <dt className="text-[#8b9bb0]">Total Current</dt>
            <dd className="text-right text-slate-100">
              {formatNumber(telemetry?.battery?.current_a, 2, 'A')}
            </dd>
            <dt className="text-[#8b9bb0]">Remaining Capacity</dt>
            <dd className="text-right text-slate-100">
              {formatNumber(telemetry?.battery?.percentage, 1, '%')}
            </dd>
            <dt className="text-[#8b9bb0]">Data Source</dt>
            <dd className="text-right text-amber-300">
              {telemetry?.battery?.source ?? 'UNAVAILABLE'}
            </dd>
          </dl>
        </div>
      </div>
    </div>
  );
};

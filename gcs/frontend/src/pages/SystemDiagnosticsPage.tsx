import React, { useCallback, useEffect, useState } from 'react';
import { RefreshCw } from 'lucide-react';
import { useGcs } from '../context/GcsContext';
import { ApiHttpError, apiGetHealth, type HealthResponse } from '../services/api';
import { formatDurationSeconds, formatNumber } from '../utils/formatters';
import { StatusBadge } from '../components/instruments/StatusBadge';
import { MavlinkTlogPanel } from '../components/instruments/MavlinkTlogPanel';

export const SystemDiagnosticsPage: React.FC = () => {
  const {
    diagnostics,
    refreshDiagnostics,
    wsState,
    effectiveConnection,
    lastPacketAgeMs,
    history,
    trail,
    events,
    setApiError,
  } = useGcs();

  const [health, setHealth] = useState<HealthResponse | null>(null);
  const [loading, setLoading] = useState(false);

  const refreshAll = useCallback(async () => {
    setLoading(true);
    try {
      const [h] = await Promise.all([apiGetHealth(), refreshDiagnostics()]);
      setHealth(h);
    } catch (err) {
      setApiError(
        err instanceof ApiHttpError
          ? `[${err.status} ${err.code}] ${err.detail}`
          : err instanceof Error
            ? err.message
            : 'Diagnostics refresh failed'
      );
    } finally {
      setLoading(false);
    }
  }, [refreshDiagnostics, setApiError]);

  useEffect(() => {
    void refreshAll();
  }, [refreshAll]);

  return (
    <div className="space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h1 className="text-base font-mono-tech font-bold uppercase tracking-wider text-slate-100">
            System Diagnostics
          </h1>
          <p className="text-xs text-[#8b9bb0]">
            Backend health, WebSocket telemetry pipeline, C99 SIL DLL presence, and memory caps
          </p>
        </div>
        <button
          type="button"
          disabled={loading}
          onClick={() => void refreshAll()}
          className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-[#151e28] hover:bg-[#1e2b3a] border border-[#2a3748] text-xs font-mono-tech text-slate-200 cursor-pointer disabled:opacity-50"
        >
          <RefreshCw className={`w-3.5 h-3.5 ${loading ? 'animate-spin' : ''}`} />
          <span>{loading ? 'POLLING...' : 'REFRESH DIAGNOSTICS'}</span>
        </button>
      </div>

      <div className="grid grid-cols-1 lg:grid-cols-2 gap-3">
        {/* Backend Health & Runtime */}
        <div className="gcs-panel p-3 space-y-2.5">
          <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
            <h2 className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
              Backend Health & Metadata
            </h2>
            <StatusBadge status={health?.status ?? 'UNAVAILABLE'} />
          </div>
          <dl className="grid grid-cols-2 gap-y-1.5 text-xs font-mono-tech">
            <dt className="text-[#8b9bb0]">App Name</dt>
            <dd className="text-right text-slate-100">{health?.app_name ?? 'N/A'}</dd>
            <dt className="text-[#8b9bb0]">App Version</dt>
            <dd className="text-right text-slate-100">
              {diagnostics?.app_version ?? health?.app_version ?? 'N/A'}
            </dd>
            <dt className="text-[#8b9bb0]">Schema Version</dt>
            <dd className="text-right text-cyan-300">
              {diagnostics?.schema_version ?? health?.schema_version ?? 'N/A'}
            </dd>
            <dt className="text-[#8b9bb0]">Backend Uptime</dt>
            <dd className="text-right text-slate-100">
              {diagnostics ? formatDurationSeconds(diagnostics.uptime_s) : 'N/A'}
            </dd>
            <dt className="text-[#8b9bb0]">Hardware Mode</dt>
            <dd className="text-right text-amber-300">{diagnostics?.hardware_mode ?? 'N/A'}</dd>
            <dt className="text-[#8b9bb0]">Simulation Status</dt>
            <dd className="text-right text-slate-100">
              {diagnostics?.simulation_status ?? health?.simulation_status ?? 'N/A'}
            </dd>
          </dl>
        </div>

        {/* WebSocket & Telemetry Rate */}
        <div className="gcs-panel p-3 space-y-2.5">
          <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
            <h2 className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
              WebSocket & Telemetry Pipeline
            </h2>
            <StatusBadge status={effectiveConnection} />
          </div>
          <dl className="grid grid-cols-2 gap-y-1.5 text-xs font-mono-tech">
            <dt className="text-[#8b9bb0]">WS Socket State</dt>
            <dd className="text-right text-slate-100">{wsState}</dd>
            <dt className="text-[#8b9bb0]">Connected WS Clients</dt>
            <dd className="text-right text-slate-100">{diagnostics?.websocket_clients ?? 'N/A'}</dd>
            <dt className="text-[#8b9bb0]">Observed Telemetry Rate</dt>
            <dd className="text-right text-emerald-300">
              {formatNumber(diagnostics?.observed_telemetry_hz, 2, 'Hz')}
            </dd>
            <dt className="text-[#8b9bb0]">Telemetry Sequence</dt>
            <dd className="text-right text-slate-100">{diagnostics?.telemetry_sequence ?? 'N/A'}</dd>
            <dt className="text-[#8b9bb0]">Stale Threshold</dt>
            <dd className="text-right text-slate-100">
              {diagnostics ? `${diagnostics.stale_threshold_ms} ms` : 'N/A'}
            </dd>
            <dt className="text-[#8b9bb0]">Last Packet Age</dt>
            <dd className="text-right text-slate-100">
              {lastPacketAgeMs !== null ? `${Math.round(lastPacketAgeMs)} ms` : 'N/A'}
            </dd>
          </dl>
        </div>

        {/* DLL & SQLite Persistence */}
        <div className="gcs-panel p-3 space-y-2.5">
          <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
            <h2 className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
              C99 SIL Libraries & SQLite
            </h2>
            <StatusBadge
              status={diagnostics?.db_ok ? 'OK' : diagnostics ? 'FAULT' : 'UNAVAILABLE'}
              label={diagnostics?.db_ok ? 'DB OK' : diagnostics ? 'DB FAULT' : 'N/A'}
            />
          </div>
          <dl className="space-y-2 text-xs font-mono-tech">
            <div className="flex items-center justify-between gap-4">
              <dt className="text-[#8b9bb0]">Autopilot SIL DLL</dt>
              <dd className="text-right">
                <StatusBadge
                  status={diagnostics?.autopilot_dll_available ? 'OK' : 'FAULT'}
                  label={diagnostics?.autopilot_dll_available ? 'PRESENT' : 'MISSING'}
                />
              </dd>
            </div>
            <div className="text-[11px] text-[#8b9bb0] break-all bg-[#090d11] border border-[#212c3a] rounded p-2">
              {diagnostics?.autopilot_dll_path ?? 'N/A'}
            </div>
            <div className="flex items-center justify-between gap-4">
              <dt className="text-[#8b9bb0]">M1 Safety SIL DLL</dt>
              <dd className="text-right">
                <StatusBadge
                  status={diagnostics?.m1_sil_dll_available ? 'OK' : 'WARN'}
                  label={diagnostics?.m1_sil_dll_available ? 'PRESENT' : 'MISSING'}
                />
              </dd>
            </div>
            <div className="text-[11px] text-[#8b9bb0] break-all bg-[#090d11] border border-[#212c3a] rounded p-2">
              SQLite Path: {diagnostics?.db_path ?? 'N/A'}
            </div>
          </dl>
        </div>

        {/* Memory & History Caps */}
        <div className="gcs-panel p-3 space-y-2.5">
          <div className="border-b border-[#212c3a] pb-1.5">
            <h2 className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
              Bounded Memory Buffers (~3.8 GB Host Profile)
            </h2>
          </div>
          <dl className="grid grid-cols-2 gap-y-2 text-xs font-mono-tech">
            <dt className="text-[#8b9bb0]">Backend Ring Buffer</dt>
            <dd className="text-right text-slate-100">
              {diagnostics
                ? `${diagnostics.history_buffer_count} / ${diagnostics.history_buffer_capacity}`
                : 'N/A'}
            </dd>
            <dt className="text-[#8b9bb0]">Frontend Chart Ring</dt>
            <dd className="text-right text-slate-100">{history.length} / 300</dd>
            <dt className="text-[#8b9bb0]">Frontend Map Trail</dt>
            <dd className="text-right text-slate-100">{trail.length} / 200</dd>
            <dt className="text-[#8b9bb0]">Frontend Event Table</dt>
            <dd className="text-right text-slate-100">{events.length} / 300</dd>
          </dl>
        </div>
      </div>

      {/* Phase 6 MAVLink v2 Link & .tlog Recording / Read-Only Replay */}
      <MavlinkTlogPanel />
    </div>
  );
};

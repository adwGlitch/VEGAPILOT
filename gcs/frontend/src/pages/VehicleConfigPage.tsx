import React, { useEffect, useState } from 'react';
import { Lock, RefreshCw } from 'lucide-react';
import { useGcs } from '../context/GcsContext';
import { ApiHttpError, apiGetVehicleConfig } from '../services/api';
import type { VehicleConfigResponse } from '../types/gcs';
import { StatusBadge } from '../components/instruments/StatusBadge';

function formatConfigValue(value: unknown): string {
  if (value === null || value === undefined) return 'N/A';
  if (typeof value === 'boolean') return value ? 'TRUE' : 'FALSE';
  if (Array.isArray(value)) return `[${value.join(', ')}]`;
  if (typeof value === 'object') return JSON.stringify(value);
  return String(value);
}

const ConfigSectionTable: React.FC<{
  title: string;
  entries: Record<string, unknown> | null | undefined;
}> = ({ title, entries }) => {
  const keys = entries ? Object.keys(entries) : [];

  return (
    <div className="gcs-panel p-3 space-y-2.5">
      <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
        <h2 className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
          {title}
        </h2>
        <span className="text-[10px] font-mono-tech text-[#8b9bb0]">READ-ONLY</span>
      </div>
      {keys.length === 0 ? (
        <div className="text-xs font-mono-tech text-slate-500 py-2">UNAVAILABLE</div>
      ) : (
        <dl className="divide-y divide-[#1a2430] text-xs font-mono-tech">
          {keys.map((key) => (
            <div key={key} className="py-1.5 flex items-center justify-between gap-4">
              <dt className="text-[#8b9bb0] truncate">{key}</dt>
              <dd className="text-slate-100 text-right break-all">
                {formatConfigValue(entries?.[key])}
              </dd>
            </div>
          ))}
        </dl>
      )}
    </div>
  );
};

export const VehicleConfigPage: React.FC = () => {
  const { vehicleConfig: initialConfig, setApiError } = useGcs();
  const [config, setConfig] = useState<VehicleConfigResponse | null>(initialConfig);
  const [loading, setLoading] = useState(false);

  useEffect(() => {
    if (initialConfig) {
      setConfig(initialConfig);
    }
  }, [initialConfig]);

  const handleRefresh = async () => {
    setLoading(true);
    try {
      const next = await apiGetVehicleConfig();
      setConfig(next);
    } catch (err) {
      setApiError(
        err instanceof ApiHttpError
          ? `[${err.status} ${err.code}] ${err.detail}`
          : err instanceof Error
            ? err.message
            : 'Failed to load vehicle configuration'
      );
    } finally {
      setLoading(false);
    }
  };

  useEffect(() => {
    if (!initialConfig) {
      void handleRefresh();
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  return (
    <div className="space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h1 className="text-base font-mono-tech font-bold uppercase tracking-wider text-slate-100">
            Vehicle Configuration & C99 Bounds
          </h1>
          <p className="text-xs text-[#8b9bb0]">
            Verified firmware compile-time limits and 6-DOF SIL plant parameters
          </p>
        </div>
        <button
          type="button"
          onClick={() => void handleRefresh()}
          disabled={loading}
          className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-[#151e28] hover:bg-[#1c2836] border border-[#2a3748] text-xs font-mono-tech text-slate-200 cursor-pointer disabled:opacity-50"
        >
          <RefreshCw className={`w-3.5 h-3.5 ${loading ? 'animate-spin' : ''}`} />
          <span>{loading ? 'REFRESHING...' : 'REFRESH CONFIG'}</span>
        </button>
      </div>

      <div className="gcs-panel-elevated p-3 flex items-center gap-3 text-xs font-mono-tech text-slate-300">
        <Lock className="w-4 h-4 text-cyan-400 shrink-0" />
        <span>
          Parameters displayed here reflect verified C99 headers (<code className="text-cyan-300">vp_mission.c</code>,{' '}
          <code className="text-cyan-300">vp_safety</code>) and <code className="text-cyan-300">VehicleParams</code>.
          Live firmware parameter write is unsupported in Desktop SIL ABI and never fabricated.
        </span>
      </div>

      <div className="grid grid-cols-1 lg:grid-cols-2 gap-3">
        <ConfigSectionTable title="Vehicle Identity" entries={config?.vehicle_identity} />
        <ConfigSectionTable title="Mission Limits (VP_MISSION_*)" entries={config?.mission_limits} />
        <ConfigSectionTable title="Safety Thresholds (M1 / Failsafe)" entries={config?.safety_thresholds} />
        <ConfigSectionTable title="6-DOF SIL Plant Params" entries={config?.sim_plant_params} />
      </div>

      <div className="gcs-panel p-3 space-y-2.5">
        <div className="flex items-center justify-between gap-2 border-b border-[#212c3a] pb-1.5">
          <h2 className="text-xs font-mono-tech uppercase tracking-wider text-amber-300 font-semibold">
            Unsupported Hardware Parameters (Phase 7 Only)
          </h2>
          <StatusBadge status="UNAVAILABLE" label="HARDWARE NOT PRESENT" />
        </div>
        {!config || config.unsupported_fields.length === 0 ? (
          <div className="text-xs font-mono-tech text-slate-500">
            {config ? 'No unsupported fields reported.' : 'UNAVAILABLE'}
          </div>
        ) : (
          <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-3 gap-2">
            {config.unsupported_fields.map((field) => (
              <div
                key={field}
                className="bg-[#090d11] border border-dotted border-slate-600 rounded px-2.5 py-2 flex items-center justify-between gap-2 text-xs font-mono-tech"
              >
                <span className="text-slate-300 truncate">{field}</span>
                <span className="text-[10px] text-slate-500 uppercase shrink-0">UNAVAILABLE</span>
              </div>
            ))}
          </div>
        )}
      </div>
    </div>
  );
};

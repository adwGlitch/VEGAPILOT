import React from 'react';
import { ShieldCheck } from 'lucide-react';
import { useGcs } from '../context/GcsContext';
import { StatusBadge } from '../components/instruments/StatusBadge';

export const SettingsAboutPage: React.FC = () => {
  const { units, setUnits, telemetry, diagnostics, effectiveConnection } = useGcs();

  return (
    <div className="space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h1 className="text-base font-mono-tech font-bold uppercase tracking-wider text-slate-100">
            Settings & About VEGAPILOT GCS
          </h1>
          <p className="text-xs text-[#8b9bb0]">
            Display unit preferences, stream thresholds, and Team VAZA NIDAR PS3 documentation
          </p>
        </div>
        <StatusBadge status={effectiveConnection} />
      </div>

      <div className="grid grid-cols-1 lg:grid-cols-2 gap-3">
        {/* Units Toggle */}
        <div className="gcs-panel p-3 space-y-3">
          <div className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold border-b border-[#212c3a] pb-1.5">
            Display Units
          </div>
          <p className="text-xs text-[#8b9bb0]">
            Select presentation units for altitude, ground speed, vertical speed, and distance
            across the top bar, PFD, charts, and tactical map. Internal C99 telemetry remains SI.
          </p>
          <div className="grid grid-cols-2 gap-2">
            <button
              type="button"
              onClick={() => setUnits('METRIC')}
              className={`p-3 rounded border text-left font-mono-tech cursor-pointer ${
                units === 'METRIC'
                  ? 'bg-[#122634] border-cyan-400 text-cyan-200'
                  : 'bg-[#090d11] border-[#212c3a] text-slate-300 hover:bg-[#141c25]'
              }`}
            >
              <div className="text-xs font-bold">METRIC (SI)</div>
              <div className="text-[11px] text-[#8b9bb0] mt-1">m, km, m/s</div>
            </button>
            <button
              type="button"
              onClick={() => setUnits('AVIATION')}
              className={`p-3 rounded border text-left font-mono-tech cursor-pointer ${
                units === 'AVIATION'
                  ? 'bg-[#122634] border-cyan-400 text-cyan-200'
                  : 'bg-[#090d11] border-[#212c3a] text-slate-300 hover:bg-[#141c25]'
              }`}
            >
              <div className="text-xs font-bold">AVIATION</div>
              <div className="text-[11px] text-[#8b9bb0] mt-1">ft, nm, kt, fpm</div>
            </button>
          </div>
        </div>

        {/* Stream & Buffer Parameters */}
        <div className="gcs-panel p-3 space-y-2.5">
          <div className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold border-b border-[#212c3a] pb-1.5">
            Telemetry Stream & Stale Thresholds
          </div>
          <dl className="grid grid-cols-2 gap-y-1.5 text-xs font-mono-tech">
            <dt className="text-[#8b9bb0]">WebSocket Endpoint</dt>
            <dd className="text-right text-slate-100">/ws/telemetry</dd>
            <dt className="text-[#8b9bb0]">Envelope Schema</dt>
            <dd className="text-right text-cyan-300">
              {telemetry?.schema_version ?? diagnostics?.schema_version ?? '1.0.0'}
            </dd>
            <dt className="text-[#8b9bb0]">Stale Watchdog Threshold</dt>
            <dd className="text-right text-amber-300">
              {telemetry?.stale_threshold_ms ?? diagnostics?.stale_threshold_ms ?? 1500} ms
            </dd>
            <dt className="text-[#8b9bb0]">Watchdog Timer Cadence</dt>
            <dd className="text-right text-slate-100">250 ms</dd>
            <dt className="text-[#8b9bb0]">Chart / Trail / Events Caps</dt>
            <dd className="text-right text-slate-100">300 / 200 / 300</dd>
          </dl>
        </div>

        {/* Team VAZA & NIDAR PS3 */}
        <div className="gcs-panel p-3 space-y-2">
          <div className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold border-b border-[#212c3a] pb-1.5">
            Team VAZA · NIDAR 2026–27 PS3
          </div>
          <p className="text-xs text-slate-300 leading-relaxed">
            <strong>VEGAPILOT GCS (Phase 5)</strong> provides ground-side mission planning, offline
            MapLibre tactical visualization, live 10 Hz SIL telemetry, and deterministic 6-DOF
            fault testing for the VEGAPILOT portable C99 flight stack targeting VEGA THEJAS32 /
            ARIES v3.
          </p>
          <div className="text-[11px] font-mono-tech text-[#8b9bb0] pt-1">
            Backend Version: {diagnostics?.app_version ?? 'N/A'} · Mode:{' '}
            {diagnostics?.hardware_mode ?? 'DESKTOP_SIL_ONLY'}
          </div>
        </div>

        {/* Safety Disclaimer */}
        <div className="gcs-panel-elevated p-3 space-y-2">
          <div className="flex items-center gap-2 text-xs font-mono-tech uppercase tracking-wider text-emerald-300 font-semibold border-b border-[#212c3a] pb-1.5">
            <ShieldCheck className="w-4 h-4" />
            <span>Safety & Verification Boundary</span>
          </div>
          <ul className="text-xs text-slate-300 space-y-1.5 list-disc pl-4">
            <li>
              Desktop SIL runs strictly with <code className="text-cyan-300">VEGAPILOT_DESKTOP_SIL=1</code>.
              Physical motor actuation is impossible on desktop.
            </li>
            <li>
              Mission upload validates locally against C99 <code className="text-cyan-300">vp_mission.c</code>{' '}
              bounds and returns HTTP 501 for firmware upload until autonomous execution symbols are
              exported in the SIL ABI.
            </li>
            <li>
              Stale (&gt;1.5 s), disconnected, or invalid sensor telemetry is explicitly masked as{' '}
              <code className="text-amber-300">N/A</code> or{' '}
              <code className="text-amber-300">UNAVAILABLE</code> — never fabricated.
            </li>
          </ul>
        </div>
      </div>
    </div>
  );
};

import React, { useState } from 'react';
import {
  Activity,
  AlertOctagon,
  Cpu,
  LayoutDashboard,
  Map as MapIcon,
  Navigation,
  Radar,
  Route,
  ScrollText,
  Settings,
  ShieldAlert,
  SlidersHorizontal,
  Terminal,
  X,
} from 'lucide-react';
import type { ScreenId } from '../../types/gcs';
import { useGcs } from '../../context/GcsContext';
import { ApiHttpError, apiSendSimCommand } from '../../services/api';
import {
  formatAltitude,
  formatNumber,
  formatSpeed,
} from '../../utils/formatters';
import { StatusBadge } from '../instruments/StatusBadge';

interface NavItem {
  id: ScreenId;
  label: string;
  shortNum: string;
  icon: React.ComponentType<{ className?: string }>;
}

const NAV_ITEMS: NavItem[] = [
  { id: 'overview', label: 'Overview', shortNum: '01', icon: LayoutDashboard },
  { id: 'map', label: 'Live Flight Map', shortNum: '02', icon: MapIcon },
  { id: 'telemetry', label: 'Telemetry', shortNum: '03', icon: Activity },
  { id: 'mission-planner', label: 'Mission Planner', shortNum: '04', icon: Route },
  { id: 'mission-monitor', label: 'Mission Monitor', shortNum: '05', icon: Navigation },
  { id: 'vehicle-config', label: 'Vehicle Config', shortNum: '06', icon: SlidersHorizontal },
  { id: 'sim-lab', label: 'Simulation Lab', shortNum: '07', icon: Cpu },
  { id: 'sensor-health', label: 'Sensor Health', shortNum: '08', icon: Radar },
  { id: 'flight-modes', label: 'Modes & Safety', shortNum: '09', icon: ShieldAlert },
  { id: 'events', label: 'Event Log', shortNum: '10', icon: ScrollText },
  { id: 'diagnostics', label: 'Diagnostics', shortNum: '11', icon: Terminal },
  { id: 'settings', label: 'Settings & About', shortNum: '12', icon: Settings },
];

export const AppShell: React.FC<{ children: React.ReactNode }> = ({ children }) => {
  const {
    telemetry,
    simStatus,
    effectiveConnection,
    lastPacketAgeMs,
    activeScreen,
    setActiveScreen,
    units,
    apiError,
    setApiError,
    clearApiError,
    refreshSimStatus,
  } = useGcs();

  const [estopBusy, setEstopBusy] = useState(false);

  const simActive = simStatus?.status === 'RUNNING' || simStatus?.status === 'PAUSED';
  const estopLatched = telemetry?.failsafe?.emergency_stop === true;

  const handleEmergencyStop = async () => {
    if (!simActive || estopBusy) return;
    setEstopBusy(true);
    try {
      const resp = await apiSendSimCommand({ command: 'emergency_stop' });
      if (!resp.accepted) {
        setApiError(`EMERGENCY STOP rejected (fw_status=${resp.fw_status_code}): ${resp.message}`);
      }
      await refreshSimStatus();
    } catch (err) {
      if (err instanceof ApiHttpError) {
        setApiError(`EMERGENCY STOP failed [${err.status} ${err.code}]: ${err.detail}`);
      } else {
        setApiError(err instanceof Error ? err.message : 'EMERGENCY STOP request failed');
      }
    } finally {
      setEstopBusy(false);
    }
  };

  const armedLabel = telemetry?.armed_state ?? 'N/A';
  const modeLabel = telemetry?.flight_mode ?? 'N/A';
  const battVoltage =
    telemetry?.battery?.voltage_v !== null && telemetry?.battery?.voltage_v !== undefined
      ? formatNumber(telemetry.battery.voltage_v, 2, 'V')
      : 'N/A';
  const relAlt = formatAltitude(telemetry?.position?.relative_altitude_m, units, 2);
  const groundSpd = formatSpeed(telemetry?.velocity?.ground_speed_mps, units, 2);

  return (
    <div className="h-screen w-screen overflow-hidden bg-[#090d11] text-slate-200 flex flex-col">
      {/* Persistent Top Aerospace Telemetry Bar */}
      <header className="shrink-0 bg-[#0f151c] border-b border-[#212c3a] px-3 py-2 flex flex-wrap items-center justify-between gap-3">
        <div className="flex items-center gap-3">
          <div className="flex items-center gap-2">
            <span className="inline-block w-2 h-5 bg-cyan-400 rounded-xs" />
            <div>
              <div className="text-xs font-mono-tech font-bold tracking-widest text-slate-100 leading-none">
                VEGAPILOT GCS
              </div>
              <div className="text-[10px] font-mono-tech text-[#8b9bb0] tracking-wider leading-tight">
                TEAM VAZA · SIL VIRTUAL
              </div>
            </div>
          </div>

          <div className="hidden xl:flex items-center gap-1.5 pl-2 border-l border-[#212c3a]">
            <StatusBadge
              status={simStatus?.status ?? 'UNAVAILABLE'}
              label={`SIM: ${simStatus?.status ?? 'N/A'}`}
            />
          </div>
        </div>

        {/* Key Flight Telemetry Strip */}
        <div className="flex flex-wrap items-center gap-3 lg:gap-4 font-mono-tech text-xs">
          <div className="flex items-center gap-1.5">
            <span className="text-[10px] uppercase text-[#8b9bb0]">ARM</span>
            <StatusBadge status={telemetry?.armed_state ?? 'UNAVAILABLE'} label={armedLabel} />
          </div>

          <div className="flex items-center gap-1.5 border-l border-[#212c3a] pl-3">
            <span className="text-[10px] uppercase text-[#8b9bb0]">MODE</span>
            <span className="text-cyan-300 font-semibold">{modeLabel}</span>
          </div>

          <div className="flex items-center gap-1.5 border-l border-[#212c3a] pl-3">
            <span className="text-[10px] uppercase text-[#8b9bb0]">BATT</span>
            <span className="text-slate-100 font-semibold">{battVoltage}</span>
          </div>

          <div className="flex items-center gap-1.5 border-l border-[#212c3a] pl-3">
            <span className="text-[10px] uppercase text-[#8b9bb0]">ALT</span>
            <span className="text-slate-100 font-semibold">{relAlt}</span>
          </div>

          <div className="flex items-center gap-1.5 border-l border-[#212c3a] pl-3">
            <span className="text-[10px] uppercase text-[#8b9bb0]">GS</span>
            <span className="text-slate-100 font-semibold">{groundSpd}</span>
          </div>
        </div>

        {/* Link Status + Immediate E-STOP */}
        <div className="flex items-center gap-2.5">
          <div className="flex items-center gap-1.5">
            <StatusBadge status={effectiveConnection} />
            <span className="hidden sm:inline text-[10px] font-mono-tech text-[#8b9bb0]">
              {lastPacketAgeMs !== null ? `${Math.round(lastPacketAgeMs)}ms` : 'N/A'}
            </span>
          </div>

          <button
            type="button"
            onClick={() => void handleEmergencyStop()}
            disabled={!simActive || estopBusy}
            title={
              simActive
                ? 'Immediately command C99 vp_ap_sil_command_emergency_stop()'
                : 'Simulation must be RUNNING or PAUSED to dispatch E-STOP'
            }
            className={`inline-flex items-center gap-1.5 px-3 py-1.5 rounded font-mono-tech text-xs font-bold uppercase tracking-wider border transition-colors ${
              !simActive
                ? 'bg-[#1a1114] text-red-300/40 border-red-900/40 cursor-not-allowed'
                : estopLatched
                  ? 'bg-[#450a0f] text-red-100 border-red-400 cursor-pointer'
                  : 'bg-[#7f1d1d] hover:bg-[#991b1b] text-white border-red-400 cursor-pointer'
            }`}
          >
            <AlertOctagon className="w-3.5 h-3.5 shrink-0" />
            <span>{estopBusy ? 'SENDING...' : estopLatched ? 'ESTOP ACTIVE' : 'EMERGENCY STOP'}</span>
          </button>
        </div>
      </header>

      {/* Global API Error Strip */}
      {apiError && (
        <div
          role="alert"
          className="shrink-0 bg-[#2a0f12] border-b border-red-500/70 px-4 py-1.5 flex items-center justify-between gap-3 text-xs font-mono-tech text-red-200"
        >
          <span className="truncate">{apiError}</span>
          <button
            type="button"
            onClick={clearApiError}
            className="text-red-300 hover:text-white p-0.5 cursor-pointer"
            aria-label="Dismiss error"
          >
            <X className="w-3.5 h-3.5" />
          </button>
        </div>
      )}

      {/* Body: Left Rail + Main Viewport */}
      <div className="flex-1 min-h-0 flex">
        <nav
          aria-label="Primary GCS Navigation"
          className="w-14 md:w-52 shrink-0 bg-[#0f151c] border-r border-[#212c3a] flex flex-col justify-between overflow-y-auto"
        >
          <div className="p-1.5 flex flex-col gap-0.5">
            {NAV_ITEMS.map((item) => {
              const Icon = item.icon;
              const isActive = activeScreen === item.id;
              return (
                <button
                  key={item.id}
                  type="button"
                  onClick={() => setActiveScreen(item.id)}
                  title={item.label}
                  className={`w-full flex items-center gap-2.5 px-2.5 py-2 rounded text-left text-xs transition-colors cursor-pointer ${
                    isActive
                      ? 'bg-[#152432] text-cyan-200 border border-cyan-500/50 font-semibold'
                      : 'text-[#9fb0c4] hover:bg-[#141c26] hover:text-slate-100 border border-transparent'
                  }`}
                >
                  <Icon
                    className={`w-4 h-4 shrink-0 ${
                      isActive ? 'text-cyan-400' : 'text-[#8b9bb0]'
                    }`}
                  />
                  <span className="hidden md:inline truncate">{item.label}</span>
                  <span className="hidden lg:inline ml-auto text-[10px] font-mono-tech text-[#5c6d82]">
                    {item.shortNum}
                  </span>
                </button>
              );
            })}
          </div>

          <div className="hidden md:block p-3 border-t border-[#212c3a] text-[10px] font-mono-tech text-[#6d7e94] space-y-1">
            <div>AUTHORITY: GROUND-SIDE</div>
            <div>ABI: VEGAPILOT SIL C99</div>
            <div>UNITS: {units}</div>
          </div>
        </nav>

        <main className="flex-1 min-w-0 min-h-0 overflow-y-auto bg-[#090d11] p-3 lg:p-4">
          {children}
        </main>
      </div>
    </div>
  );
};

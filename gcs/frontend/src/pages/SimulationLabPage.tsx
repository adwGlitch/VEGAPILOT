import React, { useEffect, useState } from 'react';
import {
  AlertOctagon,
  Pause,
  Play,
  RotateCcw,
  Send,
  Square,
  Wind,
  Wrench,
} from 'lucide-react';
import { useGcs } from '../context/GcsContext';
import {
  ApiHttpError,
  apiInjectFaults,
  apiPauseSim,
  apiResetSim,
  apiResumeSim,
  apiSendSimCommand,
  apiStartSim,
  apiStopSim,
  type SimulationCommandRequest,
  type SimulationCommandResponse,
  type SimulationFaultRequest,
  type SimulationPresetId,
} from '../services/api';
import { formatDurationSeconds, formatNumber } from '../utils/formatters';
import { StatusBadge } from '../components/instruments/StatusBadge';

const FALLBACK_PRESET_IDS: SimulationPresetId[] = [
  'free_flight',
  'hover_and_step',
  'rtl_full',
  'rtl_headwind_gust',
  'rtl_gnss_outage',
  'landing_baro_sag',
  'estop_cut',
  'motor_degradation',
];

export const SimulationLabPage: React.FC = () => {
  const { telemetry, simStatus, presets, refreshSimStatus, setApiError } = useGcs();

  const [selectedPreset, setSelectedPreset] = useState<SimulationPresetId>('free_flight');
  const [speedMult, setSpeedMult] = useState<number>(1.0);
  const [noiseEnabled, setNoiseEnabled] = useState<boolean>(true);
  const [busyAction, setBusyAction] = useState<string | null>(null);
  const [lastCmdResult, setLastCmdResult] = useState<SimulationCommandResponse | null>(null);
  const [lastFaultNote, setLastFaultNote] = useState<string | null>(null);

  // Command controls
  const [modeChoice, setModeChoice] = useState<'MANUAL' | 'ALTITUDE_HOLD' | 'POSITION_HOLD'>(
    'POSITION_HOLD'
  );
  const [forceEmergencyDisarm, setForceEmergencyDisarm] = useState<boolean>(false);
  const [spNorth, setSpNorth] = useState<number>(0);
  const [spEast, setSpEast] = useState<number>(0);
  const [spAlt, setSpAlt] = useState<number>(15);
  const [spYaw, setSpYaw] = useState<number>(0);

  // Environment & fault injection inputs
  const [windN, setWindN] = useState<number>(0);
  const [windE, setWindE] = useState<number>(0);
  const [windD, setWindD] = useState<number>(0);
  const [battSoc, setBattSoc] = useState<number>(0.92);
  const [battOverrideV, setBattOverrideV] = useState<number>(14.8);
  const [motorIndex, setMotorIndex] = useState<number>(0);
  const [motorEff, setMotorEff] = useState<number>(1.0);
  const [baroBiasM, setBaroBiasM] = useState<number>(0);
  const [gnssJumpN, setGnssJumpN] = useState<number>(0);
  const [gnssJumpE, setGnssJumpE] = useState<number>(0);

  useEffect(() => {
    if (simStatus?.wind_ned_mps && simStatus.wind_ned_mps.length === 3) {
      setWindN(simStatus.wind_ned_mps[0]);
      setWindE(simStatus.wind_ned_mps[1]);
      setWindD(simStatus.wind_ned_mps[2]);
    }
  }, [simStatus?.wind_ned_mps]);

  const status = simStatus?.status ?? 'STOPPED';
  const simActive = status === 'RUNNING' || status === 'PAUSED';
  const activePresetInfo = presets.find((p) => p.id === selectedPreset);

  const reportError = (err: unknown) => {
    if (err instanceof ApiHttpError) {
      setApiError(`[${err.status} ${err.code}] ${err.detail}`);
    } else {
      setApiError(err instanceof Error ? err.message : String(err));
    }
  };

  const runLifecycle = async (label: string, fn: () => Promise<unknown>) => {
    setBusyAction(label);
    try {
      await fn();
      await refreshSimStatus();
    } catch (err) {
      reportError(err);
    } finally {
      setBusyAction(null);
    }
  };

  const dispatchCommand = async (payload: SimulationCommandRequest) => {
    setBusyAction(`cmd:${payload.command}`);
    try {
      const res = await apiSendSimCommand(payload);
      setLastCmdResult(res);
      await refreshSimStatus();
    } catch (err) {
      reportError(err);
    } finally {
      setBusyAction(null);
    }
  };

  const dispatchFaults = async (label: string, payload: SimulationFaultRequest) => {
    setBusyAction(`fault:${label}`);
    try {
      await apiInjectFaults(payload);
      setLastFaultNote(`Applied: ${label}`);
      await refreshSimStatus();
    } catch (err) {
      reportError(err);
    } finally {
      setBusyAction(null);
    }
  };

  const currentFaults = simStatus?.faults ?? {};
  const boolFault = (key: string, defaultVal: boolean): boolean => {
    const val = currentFaults[key];
    return typeof val === 'boolean' ? val : defaultVal;
  };

  return (
    <div className="space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h1 className="text-base font-mono-tech font-bold uppercase tracking-wider text-slate-100">
            SIL Simulation Lab
          </h1>
          <p className="text-xs text-[#8b9bb0]">
            Deterministic 6-DOF closed-loop C99 autopilot testbench & fault injector
          </p>
        </div>
        <div className="flex items-center gap-2">
          <StatusBadge status={status} size="md" />
          <StatusBadge
            status={simStatus?.dll_loaded ? 'OK' : 'UNAVAILABLE'}
            label={simStatus?.dll_loaded ? 'SIL DLL LOADED' : 'SIL DLL NOT LOADED'}
          />
        </div>
      </div>

      {/* Section 1: Lifecycle & Preset Controls */}
      <div className="gcs-panel p-3 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#212c3a] pb-2">
          <span className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
            1. Simulation Lifecycle & Deterministic Preset
          </span>
          <div className="text-xs font-mono-tech text-[#8b9bb0] flex items-center gap-3">
            <span>ELAPSED: {formatDurationSeconds(simStatus?.elapsed_sim_s)}</span>
            <span>PRESET: {simStatus?.preset ?? 'N/A'}</span>
            <span>SPEED: {formatNumber(simStatus?.speed_multiplier, 2, 'x')}</span>
          </div>
        </div>

        <div className="grid grid-cols-1 lg:grid-cols-12 gap-3 items-end">
          <div className="lg:col-span-5 space-y-1">
            <label className="block text-[11px] font-mono-tech uppercase text-[#8b9bb0]">
              Scenario Preset
            </label>
            <select
              value={selectedPreset}
              onChange={(e) => setSelectedPreset(e.target.value as SimulationPresetId)}
              className="w-full bg-[#090d11] border border-[#2a3748] rounded px-2.5 py-1.5 text-xs font-mono-tech text-slate-100"
            >
              {presets.length > 0
                ? presets.map((p) => (
                    <option key={p.id} value={p.id}>
                      {p.id} — {p.name} ({p.duration_s}s)
                    </option>
                  ))
                : FALLBACK_PRESET_IDS.map((id) => (
                    <option key={id} value={id}>
                      {id}
                    </option>
                  ))}
            </select>
            {activePresetInfo && (
              <div className="text-[11px] text-[#8b9bb0]">
                {activePresetInfo.description} ({activePresetInfo.events_count} scripted events)
              </div>
            )}
          </div>

          <div className="lg:col-span-2 space-y-1">
            <label className="block text-[11px] font-mono-tech uppercase text-[#8b9bb0]">
              Speed ({speedMult.toFixed(2)}x)
            </label>
            <input
              type="range"
              min={0.25}
              max={5.0}
              step={0.25}
              value={speedMult}
              onChange={(e) => setSpeedMult(Number(e.target.value))}
              className="w-full accent-cyan-400"
            />
          </div>

          <div className="lg:col-span-2 flex items-center gap-2 pb-1">
            <input
              id="sim-noise-toggle"
              type="checkbox"
              checked={noiseEnabled}
              onChange={(e) => setNoiseEnabled(e.target.checked)}
              className="accent-cyan-400"
            />
            <label htmlFor="sim-noise-toggle" className="text-xs font-mono-tech text-slate-200">
              Sensor Noise
            </label>
          </div>

          <div className="lg:col-span-3 flex flex-wrap gap-1.5 justify-end">
            <button
              type="button"
              disabled={busyAction !== null || status === 'RUNNING'}
              onClick={() =>
                void runLifecycle('start', () =>
                  apiStartSim({
                    preset: selectedPreset,
                    speed_multiplier: speedMult,
                    wind_ned_mps: [windN, windE, windD],
                    noise_enabled: noiseEnabled,
                  })
                )
              }
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-emerald-700 hover:bg-emerald-600 disabled:opacity-40 text-xs font-mono-tech font-semibold text-white cursor-pointer"
            >
              <Play className="w-3.5 h-3.5" /> Start
            </button>

            <button
              type="button"
              disabled={busyAction !== null || status !== 'RUNNING'}
              onClick={() => void runLifecycle('pause', apiPauseSim)}
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-amber-700 hover:bg-amber-600 disabled:opacity-40 text-xs font-mono-tech font-semibold text-white cursor-pointer"
            >
              <Pause className="w-3.5 h-3.5" /> Pause
            </button>

            <button
              type="button"
              disabled={busyAction !== null || status !== 'PAUSED'}
              onClick={() => void runLifecycle('resume', apiResumeSim)}
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-cyan-700 hover:bg-cyan-600 disabled:opacity-40 text-xs font-mono-tech font-semibold text-white cursor-pointer"
            >
              <Play className="w-3.5 h-3.5" /> Resume
            </button>

            <button
              type="button"
              disabled={busyAction !== null || !simActive}
              onClick={() => void runLifecycle('reset', apiResetSim)}
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-[#1b2634] hover:bg-[#243244] disabled:opacity-40 border border-[#2a3748] text-xs font-mono-tech text-slate-200 cursor-pointer"
            >
              <RotateCcw className="w-3.5 h-3.5" /> Reset
            </button>

            <button
              type="button"
              disabled={busyAction !== null || status === 'STOPPED'}
              onClick={() => void runLifecycle('stop', apiStopSim)}
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-red-800 hover:bg-red-700 disabled:opacity-40 text-xs font-mono-tech font-semibold text-white cursor-pointer"
            >
              <Square className="w-3.5 h-3.5" /> Stop
            </button>
          </div>
        </div>

        {simStatus?.last_error && (
          <div className="bg-[#2a1012] border border-red-500/70 rounded px-2.5 py-1.5 text-xs font-mono-tech text-red-200">
            Last Sim Error: {simStatus.last_error}
          </div>
        )}
      </div>

      {/* Section 2: Live Flight Commands */}
      <div className="gcs-panel p-3 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#212c3a] pb-2">
          <span className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
            2. Live SIL Flight Command Dispatch (vp_ap_sil_command_*)
          </span>
          <div className="flex items-center gap-2 text-xs font-mono-tech">
            <span className="text-[#8b9bb0]">ARM:</span>
            <StatusBadge status={telemetry?.armed_state ?? 'UNAVAILABLE'} />
            <span className="text-[#8b9bb0]">MODE:</span>
            <span className="text-cyan-300">{telemetry?.flight_mode ?? 'N/A'}</span>
          </div>
        </div>

        <div className="grid grid-cols-1 xl:grid-cols-2 gap-3">
          {/* Arm / Disarm / Mode / RTL / Land / E-STOP */}
          <div className="bg-[#090d11] border border-[#212c3a] rounded p-3 space-y-3">
            <div className="flex flex-wrap gap-2">
              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() => void dispatchCommand({ command: 'arm' })}
                className="px-3 py-1.5 rounded bg-cyan-700 hover:bg-cyan-600 disabled:opacity-40 text-xs font-mono-tech font-semibold text-white cursor-pointer"
              >
                ARM
              </button>

              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() =>
                  void dispatchCommand({
                    command: 'disarm',
                    force_emergency_disarm: forceEmergencyDisarm,
                  })
                }
                className="px-3 py-1.5 rounded bg-[#1c2633] hover:bg-[#263446] disabled:opacity-40 border border-[#2a3748] text-xs font-mono-tech text-slate-200 cursor-pointer"
              >
                DISARM
              </button>

              <label className="inline-flex items-center gap-1.5 text-[11px] font-mono-tech text-[#8b9bb0]">
                <input
                  type="checkbox"
                  checked={forceEmergencyDisarm}
                  onChange={(e) => setForceEmergencyDisarm(e.target.checked)}
                  className="accent-amber-400"
                />
                Force Disarm
              </label>

              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() => void dispatchCommand({ command: 'set_home' })}
                className="px-3 py-1.5 rounded bg-[#151e28] hover:bg-[#1e2b3a] disabled:opacity-40 border border-[#2a3748] text-xs font-mono-tech text-slate-200 cursor-pointer"
              >
                SET HOME
              </button>
            </div>

            <div className="flex flex-wrap items-center gap-2 pt-2 border-t border-[#18212c]">
              <select
                value={modeChoice}
                onChange={(e) =>
                  setModeChoice(e.target.value as 'MANUAL' | 'ALTITUDE_HOLD' | 'POSITION_HOLD')
                }
                className="bg-[#0f151c] border border-[#2a3748] rounded px-2 py-1.5 text-xs font-mono-tech text-slate-100"
              >
                <option value="MANUAL">MANUAL</option>
                <option value="ALTITUDE_HOLD">ALTITUDE_HOLD</option>
                <option value="POSITION_HOLD">POSITION_HOLD</option>
              </select>
              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() =>
                  void dispatchCommand({ command: 'mode', mode_name: modeChoice })
                }
                className="px-3 py-1.5 rounded bg-cyan-800 hover:bg-cyan-700 disabled:opacity-40 text-xs font-mono-tech text-white cursor-pointer"
              >
                SET MODE
              </button>

              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() => void dispatchCommand({ command: 'rtl' })}
                className="px-3 py-1.5 rounded bg-amber-700 hover:bg-amber-600 disabled:opacity-40 text-xs font-mono-tech font-semibold text-white cursor-pointer"
              >
                RTL
              </button>

              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() => void dispatchCommand({ command: 'land' })}
                className="px-3 py-1.5 rounded bg-emerald-800 hover:bg-emerald-700 disabled:opacity-40 text-xs font-mono-tech font-semibold text-white cursor-pointer"
              >
                LAND
              </button>
            </div>

            <div className="flex flex-wrap items-center gap-2 pt-2 border-t border-[#18212c]">
              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() => void dispatchCommand({ command: 'emergency_stop' })}
                className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-red-800 hover:bg-red-700 disabled:opacity-40 border border-red-500 text-xs font-mono-tech font-bold text-white cursor-pointer"
              >
                <AlertOctagon className="w-3.5 h-3.5" /> EMERGENCY STOP
              </button>
              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() => void dispatchCommand({ command: 'clear_emergency_stop' })}
                className="px-3 py-1.5 rounded bg-[#151e28] hover:bg-[#1e2b3a] disabled:opacity-40 border border-[#2a3748] text-xs font-mono-tech text-slate-200 cursor-pointer"
              >
                CLEAR E-STOP
              </button>
            </div>
          </div>

          {/* Guided NED Setpoint */}
          <div className="bg-[#090d11] border border-[#212c3a] rounded p-3 space-y-3">
            <div className="text-xs font-mono-tech uppercase text-slate-300 font-semibold">
              Guided NED Setpoint (Relative to Home)
            </div>
            <div className="grid grid-cols-2 sm:grid-cols-4 gap-2 text-xs font-mono-tech">
              <label className="space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">NORTH (m)</span>
                <input
                  type="number"
                  min={-1000}
                  max={1000}
                  step={1}
                  value={spNorth}
                  onChange={(e) => setSpNorth(Number(e.target.value))}
                  className="w-full bg-[#0f151c] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                />
              </label>
              <label className="space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">EAST (m)</span>
                <input
                  type="number"
                  min={-1000}
                  max={1000}
                  step={1}
                  value={spEast}
                  onChange={(e) => setSpEast(Number(e.target.value))}
                  className="w-full bg-[#0f151c] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                />
              </label>
              <label className="space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">ALT (m)</span>
                <input
                  type="number"
                  min={0}
                  max={120}
                  step={1}
                  value={spAlt}
                  onChange={(e) => setSpAlt(Number(e.target.value))}
                  className="w-full bg-[#0f151c] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                />
              </label>
              <label className="space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">YAW (deg)</span>
                <input
                  type="number"
                  min={-180}
                  max={180}
                  step={5}
                  value={spYaw}
                  onChange={(e) => setSpYaw(Number(e.target.value))}
                  className="w-full bg-[#0f151c] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                />
              </label>
            </div>
            <div className="flex items-center justify-between gap-2">
              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() =>
                  void dispatchCommand({
                    command: 'setpoint_ned',
                    north_m: spNorth,
                    east_m: spEast,
                    alt_m: spAlt,
                    yaw_deg: spYaw,
                  })
                }
                className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-cyan-700 hover:bg-cyan-600 disabled:opacity-40 text-xs font-mono-tech font-semibold text-white cursor-pointer"
              >
                <Send className="w-3.5 h-3.5" /> SEND NED SETPOINT
              </button>
              <span className="text-[11px] font-mono-tech text-[#8b9bb0]">
                {!simActive ? 'Start simulation to dispatch commands' : 'Routes through C ABI'}
              </span>
            </div>

            {lastCmdResult && (
              <div
                className={`rounded border px-2.5 py-1.5 text-xs font-mono-tech ${
                  lastCmdResult.accepted
                    ? 'bg-[#0b241c] border-emerald-500/60 text-emerald-200'
                    : 'bg-[#2a1012] border-red-500/70 text-red-200'
                }`}
              >
                [{lastCmdResult.command}] {lastCmdResult.accepted ? 'ACCEPTED' : 'REJECTED'} (fw=
                {lastCmdResult.fw_status_code}): {lastCmdResult.message}
              </div>
            )}
          </div>
        </div>
      </div>

      {/* Section 3: Environment, Battery, Motor & Sensor Fault Injectors */}
      <div className="grid grid-cols-1 xl:grid-cols-3 gap-3">
        {/* Wind NED */}
        <div className="gcs-panel p-3 space-y-2.5">
          <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
            <span className="inline-flex items-center gap-1.5 text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
              <Wind className="w-3.5 h-3.5" /> Wind NED (m/s)
            </span>
            <span className="text-[11px] font-mono-tech text-[#8b9bb0]">
              [{windN.toFixed(1)}, {windE.toFixed(1)}, {windD.toFixed(1)}]
            </span>
          </div>
          {[
            ['North Wind (m/s)', windN, setWindN],
            ['East Wind (m/s)', windE, setWindE],
            ['Down Wind (m/s)', windD, setWindD],
          ].map(([label, val, setter]) => (
            <div key={String(label)} className="space-y-1">
              <div className="flex justify-between text-[11px] font-mono-tech text-[#8b9bb0]">
                <span>{label as string}</span>
                <span className="text-slate-100">{(val as number).toFixed(1)} m/s</span>
              </div>
              <input
                type="range"
                min={-15}
                max={15}
                step={0.5}
                value={val as number}
                onChange={(e) => (setter as (n: number) => void)(Number(e.target.value))}
                className="w-full accent-cyan-400"
              />
            </div>
          ))}
          <div className="flex gap-2 pt-1">
            <button
              type="button"
              disabled={!simActive || busyAction !== null}
              onClick={() =>
                void dispatchFaults('wind', { wind_ned_mps: [windN, windE, windD] })
              }
              className="px-2.5 py-1.5 rounded bg-cyan-700 hover:bg-cyan-600 disabled:opacity-40 text-xs font-mono-tech text-white cursor-pointer"
            >
              APPLY WIND
            </button>
            <button
              type="button"
              disabled={!simActive || busyAction !== null}
              onClick={() => {
                setWindN(0);
                setWindE(0);
                setWindD(0);
                void dispatchFaults('zero-wind', { wind_ned_mps: [0, 0, 0] });
              }}
              className="px-2.5 py-1.5 rounded bg-[#151e28] hover:bg-[#1e2b3a] disabled:opacity-40 border border-[#2a3748] text-xs font-mono-tech text-slate-200 cursor-pointer"
            >
              ZERO WIND
            </button>
          </div>
        </div>

        {/* Battery & Motor Degradation */}
        <div className="gcs-panel p-3 space-y-2.5">
          <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
            <span className="inline-flex items-center gap-1.5 text-xs font-mono-tech uppercase tracking-wider text-amber-300 font-semibold">
              <Wrench className="w-3.5 h-3.5" /> Battery & Motor Faults
            </span>
          </div>

          <div className="space-y-2 text-xs font-mono-tech">
            <div className="grid grid-cols-2 gap-2 items-end">
              <label className="space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">BATT SoC (0.05–1.0)</span>
                <input
                  type="number"
                  min={0.05}
                  max={1.0}
                  step={0.05}
                  value={battSoc}
                  onChange={(e) => setBattSoc(Number(e.target.value))}
                  className="w-full bg-[#090d11] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                />
              </label>
              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() => void dispatchFaults('batt-soc', { batt_soc: battSoc })}
                className="px-2.5 py-1.5 rounded bg-amber-700 hover:bg-amber-600 disabled:opacity-40 text-xs text-white cursor-pointer"
              >
                SET SoC
              </button>
            </div>

            <div className="grid grid-cols-2 gap-2 items-end">
              <label className="space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">VOLTAGE OVERRIDE (V)</span>
                <input
                  type="number"
                  min={0}
                  max={20}
                  step={0.2}
                  value={battOverrideV}
                  onChange={(e) => setBattOverrideV(Number(e.target.value))}
                  className="w-full bg-[#090d11] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                />
              </label>
              <div className="flex gap-1.5">
                <button
                  type="button"
                  disabled={!simActive || busyAction !== null}
                  onClick={() =>
                    void dispatchFaults('batt-v', { batt_override_v: battOverrideV })
                  }
                  className="flex-1 px-2 py-1.5 rounded bg-amber-700 hover:bg-amber-600 disabled:opacity-40 text-xs text-white cursor-pointer"
                >
                  FORCE V
                </button>
                <button
                  type="button"
                  disabled={!simActive || busyAction !== null}
                  onClick={() =>
                    void dispatchFaults('batt-clear', { clear_batt_override: true })
                  }
                  className="px-2 py-1.5 rounded bg-[#151e28] border border-[#2a3748] disabled:opacity-40 text-xs text-slate-200 cursor-pointer"
                >
                  CLR
                </button>
              </div>
            </div>

            <div className="pt-2 border-t border-[#18212c] grid grid-cols-3 gap-2 items-end">
              <label className="space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">MOTOR IDX</span>
                <select
                  value={motorIndex}
                  onChange={(e) => setMotorIndex(Number(e.target.value))}
                  className="w-full bg-[#090d11] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                >
                  <option value={0}>M1 (0)</option>
                  <option value={1}>M2 (1)</option>
                  <option value={2}>M3 (2)</option>
                  <option value={3}>M4 (3)</option>
                </select>
              </label>
              <label className="space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">EFF SCALE</span>
                <input
                  type="number"
                  min={0}
                  max={1.5}
                  step={0.05}
                  value={motorEff}
                  onChange={(e) => setMotorEff(Number(e.target.value))}
                  className="w-full bg-[#090d11] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                />
              </label>
              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() =>
                  void dispatchFaults('motor-eff', {
                    motor_index: motorIndex,
                    motor_eff_scale: motorEff,
                  })
                }
                className="px-2 py-1.5 rounded bg-red-800 hover:bg-red-700 disabled:opacity-40 text-xs text-white cursor-pointer"
              >
                APPLY EFF
              </button>
            </div>
          </div>
        </div>

        {/* Sensor & Watchdog Fault Toggles */}
        <div className="gcs-panel p-3 space-y-2.5">
          <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
            <span className="text-xs font-mono-tech uppercase tracking-wider text-red-300 font-semibold">
              Sensor, RC & Watchdog Faults
            </span>
            {lastFaultNote && (
              <span className="text-[10px] font-mono-tech text-emerald-300">{lastFaultNote}</span>
            )}
          </div>

          <div className="grid grid-cols-2 gap-1.5 text-xs font-mono-tech">
            {[
              { label: 'IMU', key: 'imu_valid', goodVal: true },
              { label: 'MAG', key: 'mag_valid', goodVal: true },
              { label: 'BARO', key: 'baro_valid', goodVal: true },
              { label: 'GNSS', key: 'gnss_valid', goodVal: true },
              { label: 'RC LINK', key: 'rc_link_ok', goodVal: true },
              { label: 'BATT VALID', key: 'batt_valid', goodVal: true },
            ].map((item) => {
              const healthy = boolFault(item.key, item.goodVal);
              return (
                <button
                  key={item.key}
                  type="button"
                  disabled={!simActive || busyAction !== null}
                  onClick={() =>
                    void dispatchFaults(item.key, {
                      [item.key]: !healthy,
                    } as SimulationFaultRequest)
                  }
                  className={`px-2 py-1.5 rounded border flex items-center justify-between cursor-pointer disabled:opacity-40 ${
                    healthy
                      ? 'bg-[#0b241c] border-emerald-500/60 text-emerald-200'
                      : 'bg-[#2a1012] border-red-500/80 text-red-200'
                  }`}
                >
                  <span>{item.label}</span>
                  <span>{healthy ? 'OK' : 'FAULT'}</span>
                </button>
              );
            })}

            <button
              type="button"
              disabled={!simActive || busyAction !== null}
              onClick={() =>
                void dispatchFaults('watchdog', {
                  watchdog_tripped: !boolFault('watchdog_tripped', false),
                })
              }
              className={`col-span-2 px-2 py-1.5 rounded border flex items-center justify-between cursor-pointer disabled:opacity-40 ${
                boolFault('watchdog_tripped', false)
                  ? 'bg-[#2a1012] border-red-500 text-red-200 font-bold'
                  : 'bg-[#090d11] border-[#2a3748] text-slate-300'
              }`}
            >
              <span>WATCHDOG TRIP</span>
              <span>{boolFault('watchdog_tripped', false) ? 'TRIPPED' : 'NOMINAL'}</span>
            </button>
          </div>

          <div className="pt-2 border-t border-[#18212c] space-y-2 text-xs font-mono-tech">
            <div className="grid grid-cols-3 gap-2 items-end">
              <label className="col-span-2 space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">BARO BIAS (m [-15..15])</span>
                <input
                  type="number"
                  min={-15}
                  max={15}
                  step={0.5}
                  value={baroBiasM}
                  onChange={(e) => setBaroBiasM(Number(e.target.value))}
                  className="w-full bg-[#090d11] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                />
              </label>
              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() => void dispatchFaults('baro-bias', { baro_bias_m: baroBiasM })}
                className="px-2 py-1.5 rounded bg-amber-700 hover:bg-amber-600 disabled:opacity-40 text-xs text-white cursor-pointer"
              >
                BIAS
              </button>
            </div>

            <div className="grid grid-cols-3 gap-2 items-end">
              <label className="space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">GNSS JUMP N</span>
                <input
                  type="number"
                  step={1}
                  value={gnssJumpN}
                  onChange={(e) => setGnssJumpN(Number(e.target.value))}
                  className="w-full bg-[#090d11] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                />
              </label>
              <label className="space-y-1">
                <span className="text-[10px] text-[#8b9bb0]">GNSS JUMP E</span>
                <input
                  type="number"
                  step={1}
                  value={gnssJumpE}
                  onChange={(e) => setGnssJumpE(Number(e.target.value))}
                  className="w-full bg-[#090d11] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
                />
              </label>
              <button
                type="button"
                disabled={!simActive || busyAction !== null}
                onClick={() =>
                  void dispatchFaults('gnss-jump', {
                    gnss_jump_ned_m: [gnssJumpN, gnssJumpE],
                  })
                }
                className="px-2 py-1.5 rounded bg-amber-700 hover:bg-amber-600 disabled:opacity-40 text-xs text-white cursor-pointer"
              >
                JUMP
              </button>
            </div>
          </div>
        </div>
      </div>
    </div>
  );
};

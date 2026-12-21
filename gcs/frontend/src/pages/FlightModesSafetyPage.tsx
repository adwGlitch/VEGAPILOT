import React from 'react';
import { ShieldAlert } from 'lucide-react';
import { useGcs } from '../context/GcsContext';
import { StatusBadge } from '../components/instruments/StatusBadge';

const FAILSAFE_FLAGS: Array<{ bit: number; label: string; description: string }> = [
  { bit: 1 << 0, label: 'LOW_BATT_WARN', description: 'Battery warning voltage/SoC threshold reached' },
  { bit: 1 << 1, label: 'LOW_BATT_CRIT', description: 'Critical battery threshold — forced descent/RTL' },
  { bit: 1 << 2, label: 'RC_LOSS', description: 'RC link timeout or loss detected' },
  { bit: 1 << 3, label: 'GCS_LOSS', description: 'GCS heartbeat link timeout' },
  { bit: 1 << 4, label: 'GNSS_LOSS', description: 'GNSS fix lost or degraded below threshold' },
  { bit: 1 << 5, label: 'IMU_FAULT', description: 'IMU sample validity or consistency fault' },
  { bit: 1 << 6, label: 'ATTITUDE_LIMIT', description: 'Bank/pitch safety envelope exceeded' },
  { bit: 1 << 7, label: 'WATCHDOG', description: 'Autopilot execution watchdog trip' },
  { bit: 1 << 8, label: 'MISSION_ABORT', description: 'Autonomous mission safety abort triggered' },
  { bit: 1 << 9, label: 'BATT_FAULT', description: 'Battery monitor invalid or critical sag' },
  { bit: 1 << 10, label: 'ATTITUDE_FAULT', description: 'Attitude estimator invalid during flight' },
];

function formatHexMask(mask: number | null | undefined): string {
  if (mask === null || mask === undefined || !Number.isFinite(mask)) return 'N/A';
  return `0x${(mask >>> 0).toString(16).toUpperCase().padStart(4, '0')}`;
}

export const FlightModesSafetyPage: React.FC = () => {
  const { telemetry, simStatus, effectiveConnection } = useGcs();

  const fs = telemetry?.failsafe;
  const activeMask = fs?.flags_bitmask ?? null;
  const latchedMask = fs?.latched_bitmask ?? null;
  const caps = fs?.capabilities ?? simStatus?.capabilities ?? null;

  return (
    <div className="space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h1 className="text-base font-mono-tech font-bold uppercase tracking-wider text-slate-100">
            Flight Modes & Safety State Machine
          </h1>
          <p className="text-xs text-[#8b9bb0]">
            Decoded C99 M1 arming, setpoint ownership, RTL/Land states, and failsafe bitmasks
          </p>
        </div>
        <StatusBadge status={effectiveConnection} />
      </div>

      {/* Mandatory Display-Only Authorization Warning */}
      <div
        role="note"
        className="bg-[#221907] border border-dashed border-amber-500/80 rounded p-3 flex items-start gap-3 text-xs font-mono-tech text-amber-200"
      >
        <ShieldAlert className="w-4 h-4 text-amber-400 shrink-0 mt-0.5" />
        <div>
          <div className="font-bold uppercase tracking-wider">
            DISPLAY-ONLY AUTHORIZATION WARNING
          </div>
          <div className="text-amber-200/85 mt-0.5">
            This screen inspects ground-received firmware telemetry only. Arming eligibility,
            failsafe latches, and PWM lockouts are enforced exclusively by C99 M1 safety logic
            (<code className="text-amber-100">vp_safety_motors_allowed()</code>). No GCS screen can
            bypass firmware safety gates or authorize physical motors.
          </div>
        </div>
      </div>

      {/* Core State Machines */}
      <div className="grid grid-cols-1 md:grid-cols-2 xl:grid-cols-4 gap-3">
        <div className="gcs-panel p-3 space-y-2">
          <div className="text-[11px] font-mono-tech uppercase text-[#8b9bb0]">Arming State</div>
          <div>
            <StatusBadge status={telemetry?.armed_state ?? 'UNAVAILABLE'} size="md" />
          </div>
          <div className="text-xs font-mono-tech text-[#8b9bb0] flex justify-between pt-1 border-t border-[#1a2430]">
            <span>Motors Allowed</span>
            <span className={telemetry?.motors_allowed ? 'text-cyan-300 font-semibold' : 'text-slate-300'}>
              {telemetry?.motors_allowed === true
                ? 'TRUE'
                : telemetry?.motors_allowed === false
                  ? 'FALSE (LOCKED)'
                  : 'N/A'}
            </span>
          </div>
        </div>

        <div className="gcs-panel p-3 space-y-2">
          <div className="text-[11px] font-mono-tech uppercase text-[#8b9bb0]">
            Mode & Setpoint Owner
          </div>
          <div className="text-sm font-mono-tech font-bold text-cyan-300">
            {telemetry?.flight_mode ?? 'N/A'}
          </div>
          <div className="text-xs font-mono-tech text-[#8b9bb0] flex justify-between pt-1 border-t border-[#1a2430]">
            <span>Setpoint Owner</span>
            <span className="text-slate-100">{telemetry?.setpoint_owner ?? 'N/A'}</span>
          </div>
        </div>

        <div className="gcs-panel p-3 space-y-2">
          <div className="text-[11px] font-mono-tech uppercase text-[#8b9bb0]">
            RTL / Land Sub-States
          </div>
          <dl className="space-y-1 text-xs font-mono-tech">
            <div className="flex justify-between">
              <dt className="text-[#8b9bb0]">RTL State</dt>
              <dd className="text-slate-100">{telemetry?.rtl_state ?? 'N/A'}</dd>
            </div>
            <div className="flex justify-between">
              <dt className="text-[#8b9bb0]">Land State</dt>
              <dd className="text-slate-100">{telemetry?.land_state ?? 'N/A'}</dd>
            </div>
            <div className="flex justify-between">
              <dt className="text-[#8b9bb0]">Landed Confirmed</dt>
              <dd className="text-slate-100">
                {telemetry?.landed_confirmed === true
                  ? 'TRUE'
                  : telemetry?.landed_confirmed === false
                    ? 'FALSE'
                    : 'N/A'}
              </dd>
            </div>
          </dl>
        </div>

        <div className="gcs-panel p-3 space-y-2">
          <div className="text-[11px] font-mono-tech uppercase text-[#8b9bb0]">
            Bitmask Summary & E-STOP
          </div>
          <dl className="space-y-1 text-xs font-mono-tech">
            <div className="flex justify-between">
              <dt className="text-[#8b9bb0]">Active Mask</dt>
              <dd className="text-amber-300">{formatHexMask(activeMask)}</dd>
            </div>
            <div className="flex justify-between">
              <dt className="text-[#8b9bb0]">Latched Mask</dt>
              <dd className="text-red-300">{formatHexMask(latchedMask)}</dd>
            </div>
            <div className="flex justify-between items-center pt-1">
              <dt className="text-[#8b9bb0]">Emergency Stop</dt>
              <dd>
                <StatusBadge
                  status={
                    fs?.emergency_stop === true
                      ? 'EMERGENCY_STOP'
                      : fs?.emergency_stop === false
                        ? 'OK'
                        : 'UNAVAILABLE'
                  }
                  label={
                    fs?.emergency_stop === true
                      ? 'ACTIVE'
                      : fs?.emergency_stop === false
                        ? 'CLEAR'
                        : 'N/A'
                  }
                />
              </dd>
            </div>
          </dl>
        </div>
      </div>

      {/* Failsafe Flag Matrix */}
      <div className="gcs-panel p-3 space-y-2.5">
        <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#212c3a] pb-1.5">
          <h2 className="text-xs font-mono-tech uppercase tracking-wider text-slate-200 font-semibold">
            NIDAR Failsafe Flag Matrix (VP_FS_*)
          </h2>
          <div className="flex flex-wrap gap-1.5">
            {fs?.active_labels && fs.active_labels.length > 0 ? (
              fs.active_labels.map((lbl) => (
                <StatusBadge key={lbl} status="FAULT" label={`ACTIVE: ${lbl}`} />
              ))
            ) : (
              <StatusBadge status={telemetry ? 'OK' : 'UNAVAILABLE'} label={telemetry ? 'NO ACTIVE FAILSAFE' : 'N/A'} />
            )}
          </div>
        </div>

        <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-3 gap-2">
          {FAILSAFE_FLAGS.map((flag) => {
            const isActive = activeMask !== null && (activeMask & flag.bit) !== 0;
            const isLatched = latchedMask !== null && (latchedMask & flag.bit) !== 0;
            return (
              <div
                key={flag.label}
                className={`p-2.5 rounded border text-xs font-mono-tech flex flex-col gap-1 ${
                  isActive
                    ? 'bg-[#2a1012] border-red-500/80 text-red-200'
                    : isLatched
                      ? 'bg-[#221907] border-amber-500/75 text-amber-200'
                      : 'bg-[#090d11] border-[#212c3a] text-slate-300'
                }`}
              >
                <div className="flex items-center justify-between gap-2">
                  <span className="font-semibold">{flag.label}</span>
                  <span className="text-[10px]">
                    {isActive ? 'ACTIVE' : isLatched ? 'LATCHED' : telemetry ? 'CLEAR' : 'N/A'}
                  </span>
                </div>
                <span className="text-[11px] text-[#8b9bb0] font-sans">{flag.description}</span>
              </div>
            );
          })}
        </div>
      </div>

      {/* Capability Flags */}
      <div className="gcs-panel p-3 space-y-2.5">
        <div className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold border-b border-[#212c3a] pb-1.5">
          C99 SIL ABI Capability Flags
        </div>
        <div className="grid grid-cols-2 md:grid-cols-3 lg:grid-cols-6 gap-2 text-xs font-mono-tech">
          {[
            ['arm_supported', caps?.arm_supported],
            ['mode_supported', caps?.mode_supported],
            ['guided_setpoint_supported', caps?.guided_setpoint_supported],
            ['rtl_supported', caps?.rtl_supported],
            ['land_supported', caps?.land_supported],
            ['mission_upload_supported', caps?.mission_upload_supported],
          ].map(([name, supported]) => (
            <div
              key={String(name)}
              className="bg-[#090d11] border border-[#212c3a] rounded p-2 flex flex-col gap-1.5"
            >
              <span className="text-[10px] text-[#8b9bb0] truncate">{name}</span>
              <StatusBadge
                status={
                  supported === true ? 'OK' : supported === false ? 'UNAVAILABLE' : 'UNAVAILABLE'
                }
                label={supported === true ? 'SUPPORTED' : supported === false ? 'UNSUPPORTED' : 'N/A'}
              />
            </div>
          ))}
        </div>
      </div>
    </div>
  );
};

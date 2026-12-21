import React from 'react';
import { isFiniteNumber } from '../../utils/formatters';
import { StatusBadge } from './StatusBadge';

export interface MotorBarGridProps {
  pwmUs: number[] | null;
  motorNorm: number[] | null;
  saturated: boolean | null;
  motorsAllowed: boolean | null;
  compact?: boolean;
}

const MOTOR_LABELS = [
  'M1 · FR (CCW)',
  'M2 · RL (CCW)',
  'M3 · FL (CW)',
  'M4 · RR (CW)',
];

export const MotorBarGrid: React.FC<MotorBarGridProps> = ({
  pwmUs,
  motorNorm,
  saturated,
  motorsAllowed,
  compact = false,
}) => {
  return (
    <div className="gcs-panel p-3 flex flex-col gap-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-2">
          <span className="text-xs font-mono-tech uppercase tracking-wider text-slate-200 font-semibold">
            Quad-X Actuators
          </span>
          <StatusBadge status="SIL_VIRTUAL" label="SIL VIRTUAL" />
        </div>
        <div className="flex items-center gap-2">
          <StatusBadge
            status={motorsAllowed === true ? 'ARMED' : motorsAllowed === false ? 'DISARMED' : 'UNAVAILABLE'}
            label={
              motorsAllowed === true
                ? 'MOTORS ALLOWED'
                : motorsAllowed === false
                  ? 'LOCKED 1000 us'
                  : 'LOCK UNKNOWN'
            }
          />
          {saturated === true && <StatusBadge status="WARN" label="SATURATED" />}
        </div>
      </div>

      <div className={`grid ${compact ? 'grid-cols-2' : 'grid-cols-2 md:grid-cols-4'} gap-2.5`}>
        {MOTOR_LABELS.map((label, idx) => {
          const pwm = pwmUs && idx < pwmUs.length ? pwmUs[idx] : null;
          const norm = motorNorm && idx < motorNorm.length ? motorNorm[idx] : null;
          const pwmValid = isFiniteNumber(pwm);
          const normValid = isFiniteNumber(norm);

          const pct = pwmValid
            ? Math.max(0, Math.min(100, ((pwm - 1000) / 1000) * 100))
            : 0;

          const barColor = !pwmValid
            ? 'bg-slate-700'
            : saturated && pwm >= 1980
              ? 'bg-amber-400'
              : motorsAllowed
                ? 'bg-cyan-400'
                : 'bg-slate-500';

          return (
            <div
              key={label}
              className="bg-[#090d11] border border-[#212c3a] rounded p-2.5 flex flex-col gap-2"
            >
              <div className="flex items-center justify-between text-[11px] font-mono-tech text-[#8b9bb0]">
                <span className="text-slate-300 font-medium">{label}</span>
                <span>{normValid ? `${(norm * 100).toFixed(1)}%` : 'N/A'}</span>
              </div>

              <div className="h-2.5 w-full bg-[#141c26] rounded-sm overflow-hidden border border-[#212c3a]">
                <div
                  className={`h-full transition-[width] duration-75 ${barColor}`}
                  style={{ width: `${pct.toFixed(1)}%` }}
                />
              </div>

              <div className="flex items-center justify-between text-xs font-mono-tech">
                <span className={pwmValid ? 'text-slate-100 font-semibold' : 'text-slate-500'}>
                  {pwmValid ? `${Math.round(pwm)} us` : 'N/A'}
                </span>
                <span className="text-[10px] text-slate-500">
                  {normValid ? norm.toFixed(3) : '---'}
                </span>
              </div>
            </div>
          );
        })}
      </div>

      <div className="text-[11px] font-mono-tech text-[#8b9bb0] flex items-center justify-between">
        <span>Authority: C99 vp_safety_motors_allowed() [1000–2000 us]</span>
        <span>VEGAPILOT_DESKTOP_SIL=1</span>
      </div>
    </div>
  );
};

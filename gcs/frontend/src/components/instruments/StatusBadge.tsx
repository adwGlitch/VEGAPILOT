import React from 'react';
import {
  AlertTriangle,
  Ban,
  CheckCircle2,
  Clock,
  OctagonAlert,
  Radio,
  ShieldAlert,
  ShieldCheck,
  WifiOff,
  Zap,
} from 'lucide-react';

export interface StatusBadgeProps {
  status: string | null | undefined;
  label?: string;
  size?: 'sm' | 'md';
  showIcon?: boolean;
  className?: string;
}

interface BadgeStyle {
  classes: string;
  icon: React.ComponentType<{ className?: string }>;
}

const DEFAULT_MUTED: BadgeStyle = {
  classes: 'bg-[#131922] text-slate-300 border border-slate-600/70',
  icon: Radio,
};

function resolveStyle(raw: string): BadgeStyle {
  const s = raw.trim().toUpperCase();

  if (s === 'EMERGENCY_STOP' || s === 'ESTOP') {
    return {
      classes: 'bg-[#310b10] text-red-200 border border-red-500 font-semibold',
      icon: OctagonAlert,
    };
  }

  if (
    s === 'FAULT' ||
    s === 'FAILSAFE_ACTIVE' ||
    s === 'CRITICAL' ||
    s === 'ERROR' ||
    s === 'ABORTED'
  ) {
    return {
      classes: 'bg-[#2a1012] text-red-300 border border-red-500/80',
      icon: ShieldAlert,
    };
  }

  if (s === 'DISCONNECTED' || s === 'OFFLINE') {
    return {
      classes: 'bg-[#1b1215] text-red-300/90 border border-red-800/75',
      icon: WifiOff,
    };
  }

  if (s === 'STALE' || s === 'PAUSED' || s === 'WARN' || s === 'WARNING' || s === 'PREARM_FAIL') {
    return {
      classes: 'bg-[#221907] text-amber-300 border border-dashed border-amber-500/80',
      icon: s === 'STALE' ? Clock : AlertTriangle,
    };
  }

  if (s === 'UNAVAILABLE' || s === 'UNAVAILABLE_IN_SIL_ABI' || s === 'N/A' || s === 'UNINIT') {
    return {
      classes: 'bg-[#10151c] text-slate-400 border border-dotted border-slate-600',
      icon: Ban,
    };
  }

  if (s === 'ARMED') {
    return {
      classes: 'bg-[#0b2730] text-cyan-200 border border-cyan-400 font-semibold',
      icon: Zap,
    };
  }

  if (s === 'CONNECTED' || s === 'HEALTHY' || s === 'RUNNING' || s === 'OK') {
    return {
      classes: 'bg-[#0b241c] text-emerald-300 border border-emerald-500/65',
      icon: s === 'CONNECTED' || s === 'HEALTHY' ? CheckCircle2 : ShieldCheck,
    };
  }

  if (s === 'STAGED_GCS_PREVIEW' || s === 'SIL_VIRTUAL' || s === 'SIM_SIL') {
    return {
      classes: 'bg-[#0d212b] text-cyan-300 border border-cyan-600/60',
      icon: Radio,
    };
  }

  if (s === 'DISARMED' || s === 'STOPPED' || s === 'IDLE' || s === 'EMPTY') {
    return {
      classes: 'bg-[#141b24] text-slate-400 border border-slate-700',
      icon: Radio,
    };
  }

  return DEFAULT_MUTED;
}

export const StatusBadge: React.FC<StatusBadgeProps> = ({
  status,
  label,
  size = 'sm',
  showIcon = true,
  className = '',
}) => {
  const normalized = status && status.trim().length > 0 ? status.trim() : 'UNAVAILABLE';
  const style = resolveStyle(normalized);
  const Icon = style.icon;
  const sizeClasses =
    size === 'md'
      ? 'px-2.5 py-1 text-xs gap-1.5 rounded'
      : 'px-2 py-0.5 text-[11px] gap-1 rounded';

  return (
    <span
      className={`inline-flex items-center font-mono-tech uppercase tracking-wider leading-none whitespace-nowrap ${sizeClasses} ${style.classes} ${className}`}
    >
      {showIcon && <Icon className={size === 'md' ? 'w-3.5 h-3.5 shrink-0' : 'w-3 h-3 shrink-0'} />}
      <span>{label ?? normalized}</span>
    </span>
  );
};

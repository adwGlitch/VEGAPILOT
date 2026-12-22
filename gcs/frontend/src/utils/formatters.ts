export type UnitSystem = 'METRIC' | 'AVIATION';

const M_TO_FT = 3.280839895;
const MPS_TO_KT = 1.943844492;
const MPS_TO_FPM = 196.8503937;
const M_TO_NM = 1 / 1852;

export function isFiniteNumber(value: number | null | undefined): value is number {
  return typeof value === 'number' && Number.isFinite(value);
}

export function formatNumber(
  value: number | null | undefined,
  decimals = 2,
  suffix = ''
): string {
  if (!isFiniteNumber(value)) return 'N/A';
  const formatted = value.toFixed(decimals);
  return suffix ? `${formatted} ${suffix}` : formatted;
}

export function formatAltitude(
  meters: number | null | undefined,
  units: UnitSystem,
  decimals = 2
): string {
  if (!isFiniteNumber(meters)) return 'N/A';
  if (units === 'AVIATION') {
    return `${(meters * M_TO_FT).toFixed(Math.max(0, decimals - 1))} ft`;
  }
  return `${meters.toFixed(decimals)} m`;
}

export function convertAltitudeValue(
  meters: number | null | undefined,
  units: UnitSystem
): number | null {
  if (!isFiniteNumber(meters)) return null;
  return units === 'AVIATION' ? meters * M_TO_FT : meters;
}

export function altitudeUnitLabel(units: UnitSystem): string {
  return units === 'AVIATION' ? 'ft' : 'm';
}

export function formatSpeed(
  mps: number | null | undefined,
  units: UnitSystem,
  decimals = 2
): string {
  if (!isFiniteNumber(mps)) return 'N/A';
  if (units === 'AVIATION') {
    return `${(mps * MPS_TO_KT).toFixed(Math.max(1, decimals - 1))} kt`;
  }
  return `${mps.toFixed(decimals)} m/s`;
}

export function convertSpeedValue(
  mps: number | null | undefined,
  units: UnitSystem
): number | null {
  if (!isFiniteNumber(mps)) return null;
  return units === 'AVIATION' ? mps * MPS_TO_KT : mps;
}

export function speedUnitLabel(units: UnitSystem): string {
  return units === 'AVIATION' ? 'kt' : 'm/s';
}

export function formatVerticalSpeed(
  mps: number | null | undefined,
  units: UnitSystem
): string {
  if (!isFiniteNumber(mps)) return 'N/A';
  const sign = mps > 0 ? '+' : '';
  if (units === 'AVIATION') {
    return `${sign}${(mps * MPS_TO_FPM).toFixed(0)} fpm`;
  }
  return `${sign}${mps.toFixed(2)} m/s`;
}

export function convertVerticalSpeedValue(
  mps: number | null | undefined,
  units: UnitSystem
): number | null {
  if (!isFiniteNumber(mps)) return null;
  return units === 'AVIATION' ? mps * MPS_TO_FPM : mps;
}

export function verticalSpeedUnitLabel(units: UnitSystem): string {
  return units === 'AVIATION' ? 'fpm' : 'm/s';
}

export function formatDistance(
  meters: number | null | undefined,
  units: UnitSystem
): string {
  if (!isFiniteNumber(meters)) return 'N/A';
  if (units === 'AVIATION') {
    if (Math.abs(meters) >= 1852) {
      return `${(meters * M_TO_NM).toFixed(2)} nm`;
    }
    return `${(meters * M_TO_FT).toFixed(0)} ft`;
  }
  if (Math.abs(meters) >= 1000) {
    return `${(meters / 1000).toFixed(2)} km`;
  }
  return `${meters.toFixed(1)} m`;
}

export function wrapHeading360(deg: number | null | undefined): number | null {
  if (!isFiniteNumber(deg)) return null;
  return ((deg % 360) + 360) % 360;
}

export function formatHeading(deg: number | null | undefined): string {
  const wrapped = wrapHeading360(deg);
  if (wrapped === null) return 'N/A';
  return `${Math.round(wrapped).toString().padStart(3, '0')}°`;
}

export function formatCoord(deg: number | null | undefined, decimals = 6): string {
  if (!isFiniteNumber(deg)) return 'N/A';
  return `${deg.toFixed(decimals)}°`;
}

export function formatTimestampMs(tsMs: number | null | undefined): string {
  if (!isFiniteNumber(tsMs) || tsMs <= 0) return 'N/A';
  const d = new Date(tsMs);
  if (Number.isNaN(d.getTime())) return 'N/A';
  const hh = d.getHours().toString().padStart(2, '0');
  const mm = d.getMinutes().toString().padStart(2, '0');
  const ss = d.getSeconds().toString().padStart(2, '0');
  const ms = d.getMilliseconds().toString().padStart(3, '0');
  return `${hh}:${mm}:${ss}.${ms}`;
}

export function formatIsoDateTime(tsMs: number | null | undefined): string {
  if (!isFiniteNumber(tsMs) || tsMs <= 0) return 'N/A';
  const d = new Date(tsMs);
  if (Number.isNaN(d.getTime())) return 'N/A';
  return d.toISOString().replace('T', ' ').slice(0, 23);
}

export function formatDurationSeconds(seconds: number | null | undefined): string {
  if (!isFiniteNumber(seconds) || seconds < 0) return 'N/A';
  const mins = Math.floor(seconds / 60);
  const rem = seconds - mins * 60;
  return `${mins.toString().padStart(2, '0')}:${rem.toFixed(1).padStart(4, '0')}`;
}

export function formatMicroseconds(us: number | null | undefined): string {
  if (!isFiniteNumber(us)) return 'N/A';
  return `${(us / 1_000_000).toFixed(3)} s (${Math.round(us)} us)`;
}

import React from 'react';
import type { ConnectionState } from '../../types/gcs';
import {
  formatAltitude,
  formatHeading,
  formatNumber,
  formatSpeed,
  formatVerticalSpeed,
  isFiniteNumber,
  type UnitSystem,
} from '../../utils/formatters';

export interface ArtificialHorizonProps {
  rollDeg: number | null;
  pitchDeg: number | null;
  yawDeg: number | null;
  attitudeValid: boolean | null;
  connectionState: ConnectionState;
  altitudeM?: number | null;
  groundSpeedMps?: number | null;
  verticalSpeedMps?: number | null;
  units?: UnitSystem;
  flightMode?: string | null;
  armedState?: string | null;
  compact?: boolean;
}

const PITCH_RUNGS = [-30, -25, -20, -15, -10, -5, 5, 10, 15, 20, 25, 30];
const BANK_TICKS = [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60];
const PX_PER_PITCH_DEG = 2.8;
const CX = 180;
const CY = 136;

export const ArtificialHorizon: React.FC<ArtificialHorizonProps> = ({
  rollDeg,
  pitchDeg,
  yawDeg,
  attitudeValid,
  connectionState,
  altitudeM = null,
  groundSpeedMps = null,
  verticalSpeedMps = null,
  units = 'METRIC',
  flightMode = null,
  armedState = null,
  compact = false,
}) => {
  const hasAttitudeNumbers = isFiniteNumber(rollDeg) && isFiniteNumber(pitchDeg);
  const isFreshAndValid =
    connectionState === 'CONNECTED' && attitudeValid === true && hasAttitudeNumbers;

  const safeRoll = isFreshAndValid ? Math.max(-180, Math.min(180, rollDeg as number)) : 0;
  const safePitch = isFreshAndValid ? Math.max(-60, Math.min(60, pitchDeg as number)) : 0;

  let unavailableReason = 'ATTITUDE DATA UNAVAILABLE';
  if (connectionState === 'DISCONNECTED') {
    unavailableReason = 'LINK DISCONNECTED';
  } else if (connectionState === 'STALE') {
    unavailableReason = 'TELEMETRY STALE (>1.5s)';
  } else if (attitudeValid === false) {
    unavailableReason = 'AHRS / ATTITUDE FLAG INVALID';
  }

  return (
    <div className="gcs-panel p-3 flex flex-col gap-2">
      <div className="flex items-center justify-between gap-2 text-[11px] font-mono-tech text-[#8b9bb0]">
        <span className="uppercase tracking-wider text-slate-300 font-semibold">
          Primary Flight Display
        </span>
        <div className="flex items-center gap-2">
          <span>{armedState ?? 'N/A'}</span>
          <span className="text-slate-600">|</span>
          <span className="text-cyan-300">{flightMode ?? 'N/A'}</span>
        </div>
      </div>

      <div className="relative w-full">
        <svg
          viewBox="0 0 360 272"
          className={`w-full ${compact ? 'max-h-[210px]' : 'max-h-[272px]'} block rounded bg-[#090d11] border border-[#212c3a]`}
          role="img"
          aria-label="Artificial Horizon Primary Flight Display"
        >
          <defs>
            <clipPath id="pfd-aperture-clip">
              <rect x="58" y="34" width="244" height="204" rx="6" />
            </clipPath>
          </defs>

          {/* Outer instrument frame */}
          <rect x="0" y="0" width="360" height="272" fill="#090d11" />

          {/* Top heading tape pill */}
          <rect
            x="144"
            y="6"
            width="72"
            height="22"
            rx="3"
            fill="#0f151c"
            stroke="#2a3748"
            strokeWidth="1"
          />
          <text
            x="180"
            y="21"
            textAnchor="middle"
            className="font-mono-tech"
            fill={isFreshAndValid ? '#22d3ee' : '#64748b'}
            fontSize="11"
            fontWeight="600"
          >
            HDG {isFreshAndValid ? formatHeading(yawDeg) : 'N/A'}
          </text>

          {/* Horizon Aperture */}
          <g clipPath="url(#pfd-aperture-clip)">
            {isFreshAndValid ? (
              <>
                <g
                  transform={`translate(${CX}, ${CY}) rotate(${-safeRoll}) translate(0, ${safePitch * PX_PER_PITCH_DEG})`}
                >
                  {/* Sky & Ground flat aerospace colors (zero gradients) */}
                  <rect x="-320" y="-420" width="640" height="420" fill="#12283d" />
                  <rect x="-320" y="0" width="640" height="420" fill="#2a1d13" />
                  <line x1="-320" y1="0" x2="320" y2="0" stroke="#e2e8f0" strokeWidth="1.8" />

                  {/* Pitch ladder */}
                  {PITCH_RUNGS.map((deg) => {
                    const y = -deg * PX_PER_PITCH_DEG;
                    const isMajor = deg % 10 === 0;
                    const halfSpan = isMajor ? 36 : 18;
                    const gap = 12;
                    const tickDir = deg > 0 ? 5 : -5;
                    return (
                      <g key={deg}>
                        <line
                          x1={-halfSpan}
                          y1={y}
                          x2={-gap}
                          y2={y}
                          stroke="#e2e8f0"
                          strokeWidth={isMajor ? 1.4 : 1}
                          strokeDasharray={deg < 0 ? '4 3' : undefined}
                        />
                        <line
                          x1={gap}
                          y1={y}
                          x2={halfSpan}
                          y2={y}
                          stroke="#e2e8f0"
                          strokeWidth={isMajor ? 1.4 : 1}
                          strokeDasharray={deg < 0 ? '4 3' : undefined}
                        />
                        {isMajor && (
                          <>
                            <line
                              x1={-halfSpan}
                              y1={y}
                              x2={-halfSpan}
                              y2={y + tickDir}
                              stroke="#e2e8f0"
                              strokeWidth="1.4"
                            />
                            <line
                              x1={halfSpan}
                              y1={y}
                              x2={halfSpan}
                              y2={y + tickDir}
                              stroke="#e2e8f0"
                              strokeWidth="1.4"
                            />
                            <text
                              x={-halfSpan - 5}
                              y={y + 3}
                              textAnchor="end"
                              fill="#cbd5e1"
                              fontSize="9"
                              className="font-mono-tech"
                            >
                              {Math.abs(deg)}
                            </text>
                            <text
                              x={halfSpan + 5}
                              y={y + 3}
                              textAnchor="start"
                              fill="#cbd5e1"
                              fontSize="9"
                              className="font-mono-tech"
                            >
                              {Math.abs(deg)}
                            </text>
                          </>
                        )}
                      </g>
                    );
                  })}
                </g>

                {/* Roll bank scale arc */}
                <path
                  d="M 102 91 A 90 90 0 0 1 258 91"
                  fill="none"
                  stroke="#94a3b8"
                  strokeWidth="1"
                  opacity="0.7"
                />
                {BANK_TICKS.map((deg) => {
                  const rad = ((deg - 90) * Math.PI) / 180;
                  const rOuter = deg % 30 === 0 ? 96 : 93;
                  const rInner = 88;
                  const x1 = CX + rInner * Math.cos(rad);
                  const y1 = CY + rInner * Math.sin(rad);
                  const x2 = CX + rOuter * Math.cos(rad);
                  const y2 = CY + rOuter * Math.sin(rad);
                  return (
                    <line
                      key={deg}
                      x1={x1}
                      y1={y1}
                      x2={x2}
                      y2={y2}
                      stroke={deg === 0 ? '#22d3ee' : '#cbd5e1'}
                      strokeWidth={deg === 0 || deg % 30 === 0 ? 1.6 : 1}
                    />
                  );
                })}

                {/* Fixed zero-bank reference marker */}
                <polygon points={`${CX},48 ${CX - 4},41 ${CX + 4},41`} fill="#22d3ee" />

                {/* Rotating roll pointer + skid/slip chevron */}
                <g transform={`translate(${CX}, ${CY}) rotate(${-safeRoll})`}>
                  <polygon points="0,-86 -5,-77 5,-77" fill="#f59e0b" />
                  <polygon points="-6,-74 6,-74 8,-70 -8,-70" fill="#f59e0b" />
                </g>

                {/* Fixed center aircraft waterline symbol */}
                <path
                  d={`M ${CX - 34} ${CY} H ${CX - 14} L ${CX - 9} ${CY + 6} M ${CX + 34} ${CY} H ${CX + 14} L ${CX + 9} ${CY + 6}`}
                  fill="none"
                  stroke="#f59e0b"
                  strokeWidth="2.4"
                  strokeLinecap="square"
                />
                <circle cx={CX} cy={CY} r="2.5" fill="#f59e0b" />
              </>
            ) : (
              /* Stale / Disconnected / Invalid Attitude Overlay */
              <g data-testid="pfd-unavailable-overlay">
                <rect x="58" y="34" width="244" height="204" fill="#0d1218" />
                <line
                  x1="76"
                  y1={CY}
                  x2="284"
                  y2={CY}
                  stroke="#334155"
                  strokeWidth="1"
                  strokeDasharray="6 4"
                />
                <line
                  x1={CX}
                  y1="52"
                  x2={CX}
                  y2="220"
                  stroke="#334155"
                  strokeWidth="1"
                  strokeDasharray="6 4"
                />
                <rect
                  x="74"
                  y="108"
                  width="212"
                  height="56"
                  rx="4"
                  fill="#1f1307"
                  stroke="#f59e0b"
                  strokeWidth="1.2"
                  strokeDasharray="4 3"
                />
                <text
                  x={CX}
                  y="131"
                  textAnchor="middle"
                  fill="#fbbf24"
                  fontSize="11"
                  fontWeight="700"
                  className="font-mono-tech"
                >
                  ATTITUDE UNAVAILABLE / STALE
                </text>
                <text
                  x={CX}
                  y="149"
                  textAnchor="middle"
                  fill="#cbd5e1"
                  fontSize="9.5"
                  className="font-mono-tech"
                >
                  {unavailableReason}
                </text>
              </g>
            )}
          </g>

          {/* Aperture border */}
          <rect
            x="58"
            y="34"
            width="244"
            height="204"
            rx="6"
            fill="none"
            stroke={isFreshAndValid ? '#2a3748' : '#b45309'}
            strokeWidth="1.2"
          />

          {/* Left Ground Speed Box */}
          <rect
            x="4"
            y="112"
            width="50"
            height="48"
            rx="3"
            fill="#0f151c"
            stroke="#212c3a"
            strokeWidth="1"
          />
          <text x="29" y="126" textAnchor="middle" fill="#8b9bb0" fontSize="8.5" className="font-mono-tech">
            GS
          </text>
          <text
            x="29"
            y="144"
            textAnchor="middle"
            fill={isFreshAndValid ? '#e2e8f0' : '#64748b'}
            fontSize="10"
            fontWeight="600"
            className="font-mono-tech"
          >
            {isFreshAndValid ? formatSpeed(groundSpeedMps, units, 1) : 'N/A'}
          </text>

          {/* Right Altitude & VSI Box */}
          <rect
            x="306"
            y="98"
            width="50"
            height="76"
            rx="3"
            fill="#0f151c"
            stroke="#212c3a"
            strokeWidth="1"
          />
          <text x="331" y="112" textAnchor="middle" fill="#8b9bb0" fontSize="8.5" className="font-mono-tech">
            ALT
          </text>
          <text
            x="331"
            y="128"
            textAnchor="middle"
            fill={isFreshAndValid ? '#22d3ee' : '#64748b'}
            fontSize="10"
            fontWeight="600"
            className="font-mono-tech"
          >
            {isFreshAndValid ? formatAltitude(altitudeM, units, 1) : 'N/A'}
          </text>
          <line x1="312" y1="138" x2="350" y2="138" stroke="#212c3a" strokeWidth="1" />
          <text x="331" y="151" textAnchor="middle" fill="#8b9bb0" fontSize="8" className="font-mono-tech">
            VSI
          </text>
          <text
            x="331"
            y="165"
            textAnchor="middle"
            fill={isFreshAndValid ? '#10b981' : '#64748b'}
            fontSize="9"
            className="font-mono-tech"
          >
            {isFreshAndValid ? formatVerticalSpeed(verticalSpeedMps, units) : 'N/A'}
          </text>

          {/* Bottom Roll / Pitch / Yaw numerical bar */}
          <text x="64" y="258" fill="#8b9bb0" fontSize="9.5" className="font-mono-tech">
            ROLL{' '}
            <tspan fill={isFreshAndValid ? '#e2e8f0' : '#64748b'}>
              {isFreshAndValid ? `${formatNumber(rollDeg, 1)}°` : 'N/A'}
            </tspan>
          </text>
          <text x="155" y="258" fill="#8b9bb0" fontSize="9.5" className="font-mono-tech">
            PITCH{' '}
            <tspan fill={isFreshAndValid ? '#e2e8f0' : '#64748b'}>
              {isFreshAndValid ? `${formatNumber(pitchDeg, 1)}°` : 'N/A'}
            </tspan>
          </text>
          <text x="252" y="258" fill="#8b9bb0" fontSize="9.5" className="font-mono-tech">
            YAW{' '}
            <tspan fill={isFreshAndValid ? '#22d3ee' : '#64748b'}>
              {isFreshAndValid ? `${formatNumber(yawDeg, 1)}°` : 'N/A'}
            </tspan>
          </text>
        </svg>
      </div>
    </div>
  );
};

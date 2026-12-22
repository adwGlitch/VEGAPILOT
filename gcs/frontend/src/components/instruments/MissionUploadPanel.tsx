import React from 'react';
import {
  CheckCircle2,
  Lock,
  RefreshCw,
  ShieldAlert,
  UploadCloud,
  XCircle,
} from 'lucide-react';
import type {
  MavlinkMissionUploadResponse,
  MissionLifecycleStatus,
} from '../../services/api';
import type { WaypointInput } from '../../types/gcs';

export interface MissionUploadPanelProps {
  lifecycleStatus: MissionLifecycleStatus;
  missionName: string;
  missionId: string | null;
  uploadedWaypoints: WaypointInput[];
  confirmOpen: boolean;
  busy: boolean;
  lastResult: MavlinkMissionUploadResponse | null;
  history: MavlinkMissionUploadResponse[];
  error: string | null;
  onConfirmUpload: () => void;
  onCancelConfirm: () => void;
  onVerifyReadback: () => void;
  onRefreshHistory: () => void;
}

function badgeClassForStatus(status: MissionLifecycleStatus): string {
  switch (status) {
    case 'READBACK_VERIFIED':
    case 'FIRMWARE_ACCEPTED':
    case 'COMPLETED':
      return 'border-emerald-500/60 bg-emerald-950/40 text-emerald-300';
    case 'LOCALLY_VALIDATED':
      return 'border-cyan-500/60 bg-cyan-950/40 text-cyan-300';
    case 'UPLOAD_REQUESTED':
    case 'UPLOADING':
    case 'ACTIVE':
      return 'border-amber-500/60 bg-amber-950/40 text-amber-300';
    case 'FIRMWARE_REJECTED':
    case 'TIMEOUT':
    case 'ABORTED':
      return 'border-red-500/60 bg-red-950/40 text-red-300';
    default:
      return 'border-[#2a3748] bg-[#151e28] text-slate-300';
  }
}

export const MissionUploadPanel: React.FC<MissionUploadPanelProps> = ({
  lifecycleStatus,
  missionName,
  missionId,
  uploadedWaypoints,
  confirmOpen,
  busy,
  lastResult,
  history,
  error,
  onConfirmUpload,
  onCancelConfirm,
  onVerifyReadback,
  onRefreshHistory,
}) => {
  const rbWps = lastResult?.readback_waypoints ?? [];

  return (
    <section
      className="gcs-panel border-cyan-500/40 bg-[#0d141c] p-4 space-y-3 text-xs"
      data-testid="mission-upload-panel"
    >
      {/* Header & Lifecycle State Badge */}
      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#212c3a] pb-2">
        <div className="flex items-center gap-2 font-mono-tech">
          <UploadCloud className="h-4 w-4 text-cyan-300" />
          <span className="font-semibold uppercase tracking-wider text-slate-100">
            MAVLink v2 Mission Transfer &amp; Readback Verification
          </span>
        </div>
        <div className="flex items-center gap-2">
          <span
            data-testid="mission-lifecycle-badge"
            className={`rounded border px-2 py-0.5 font-mono-tech text-[11px] font-semibold ${badgeClassForStatus(lifecycleStatus)}`}
          >
            {lifecycleStatus}
          </span>
          <button
            type="button"
            disabled={busy}
            onClick={onVerifyReadback}
            className="inline-flex items-center gap-1 rounded border border-cyan-500/40 bg-cyan-950/30 px-2 py-1 font-mono-tech text-[11px] text-cyan-200 hover:bg-cyan-900/40 disabled:opacity-40"
          >
            <RefreshCw className={`h-3 w-3 ${busy ? 'animate-spin' : ''}`} />
            Readback
          </button>
        </div>
      </div>

      {/* Explicit Confirmation Step (Never uploads on save) */}
      {confirmOpen && (
        <div
          className="rounded border border-amber-500/60 bg-amber-950/25 p-3 space-y-2"
          data-testid="upload-confirm-dialog"
        >
          <div className="flex items-center gap-2 font-mono-tech font-semibold text-amber-300">
            <ShieldAlert className="h-4 w-4" />
            <span>CONFIRM MAVLINK v2 ATOMIC UPLOAD</span>
          </div>
          <p className="text-slate-200 leading-relaxed">
            Transmit mission <span className="font-mono-tech text-cyan-200">&ldquo;{missionName}&rdquo;</span>{' '}
            ({uploadedWaypoints.length} waypoint{uploadedWaypoints.length === 1 ? '' : 's'}) to the C99
            autopilot via <span className="font-mono-tech">MISSION_COUNT → REQUEST_INT → ITEM_INT → ACK</span>.
            Firmware will stage and validate atomically. Acceptance does <strong>not</strong> start flight.
          </p>
          <div className="flex flex-wrap items-center gap-2 pt-1">
            <button
              type="button"
              disabled={busy}
              onClick={onConfirmUpload}
              className="rounded border border-emerald-500/60 bg-emerald-950/60 px-3 py-1.5 font-mono-tech text-[11px] font-semibold text-emerald-200 hover:bg-emerald-900/60 disabled:opacity-40"
            >
              {busy ? 'Uploading...' : 'Confirm & Upload via MAVLink v2'}
            </button>
            <button
              type="button"
              disabled={busy}
              onClick={onCancelConfirm}
              className="rounded border border-[#2a3748] bg-[#151e28] px-3 py-1.5 font-mono-tech text-[11px] text-slate-300 hover:text-slate-100 disabled:opacity-40"
            >
              Cancel
            </button>
          </div>
        </div>
      )}

      {/* Error Banner */}
      {error && (
        <div className="flex items-start gap-2 rounded border border-red-500/50 bg-red-950/35 px-3 py-2 font-mono-tech text-[11px] text-red-200">
          <XCircle className="h-4 w-4 shrink-0 text-red-400 mt-0.5" />
          <span>{error}</span>
        </div>
      )}

      {/* Latest Transaction & Firmware Acknowledgement */}
      {lastResult && (
        <div className="space-y-2.5">
          <div className="grid grid-cols-2 gap-2 font-mono-tech text-[11px] sm:grid-cols-4">
            <div className="rounded border border-[#212c3a] bg-[#090d11] px-2.5 py-1.5">
              <span className="block text-[10px] text-slate-400">TRANSACTION ID</span>
              <span className="text-slate-100">{lastResult.transaction_id ?? 'N/A'}</span>
            </div>
            <div className="rounded border border-[#212c3a] bg-[#090d11] px-2.5 py-1.5">
              <span className="block text-[10px] text-slate-400">FIRMWARE MISSION_ACK</span>
              <span
                className={
                  lastResult.accepted ? 'text-emerald-300 font-semibold' : 'text-red-300 font-semibold'
                }
              >
                {lastResult.ack_name} ({lastResult.ack_code ?? '—'})
              </span>
            </div>
            <div className="rounded border border-[#212c3a] bg-[#090d11] px-2.5 py-1.5">
              <span className="block text-[10px] text-slate-400">READBACK VERIFIED</span>
              <span
                className={
                  lastResult.readback_verified ? 'text-emerald-300 font-semibold' : 'text-amber-300 font-semibold'
                }
              >
                {lastResult.readback_verified
                  ? `YES (${rbWps.length}/${lastResult.uploaded_count})`
                  : `NO (${rbWps.length}/${lastResult.uploaded_count})`}
              </span>
            </div>
            <div className="rounded border border-[#212c3a] bg-[#090d11] px-2.5 py-1.5">
              <span className="block text-[10px] text-slate-400">EXECUTION ACTIVATION</span>
              <span className="inline-flex items-center gap-1 text-amber-300 font-semibold">
                <Lock className="h-3 w-3" />
                UNSUPPORTED (MANUAL)
              </span>
            </div>
          </div>

          {lastResult.diff_notes && lastResult.diff_notes.length > 0 && (
            <div className="rounded border border-amber-500/50 bg-amber-950/25 p-2.5 font-mono-tech text-[11px] text-amber-200">
              <div className="font-semibold mb-1">Readback / Transfer Differences:</div>
              <ul className="list-disc pl-4 space-y-0.5">
                {lastResult.diff_notes.map((n, i) => (
                  <li key={i}>{n}</li>
                ))}
              </ul>
            </div>
          )}

          {/* Side-by-side Uploaded vs Readback Comparison Table */}
          {rbWps.length > 0 && (
            <div className="overflow-x-auto rounded border border-[#212c3a] bg-[#090d11]">
              <table className="w-full border-collapse text-left font-mono-tech text-[11px]">
                <thead>
                  <tr className="border-b border-[#212c3a] text-[10px] text-slate-400 uppercase">
                    <th className="px-2 py-1.5">Seq</th>
                    <th className="px-2 py-1.5">Uploaded Lat / Lon</th>
                    <th className="px-2 py-1.5">Readback Lat / Lon</th>
                    <th className="px-2 py-1.5">Alt (Up / RB)</th>
                    <th className="px-2 py-1.5">Dwell (ms)</th>
                    <th className="px-2 py-1.5 text-right">Match</th>
                  </tr>
                </thead>
                <tbody>
                  {rbWps.map((rb, idx) => {
                    const up = uploadedWaypoints[idx];
                    const rbLat = Number(rb.lat_deg ?? 0);
                    const rbLon = Number(rb.lon_deg ?? 0);
                    const rbAlt = Number(rb.rel_alt_m ?? 0);
                    const rbDwell = Number(rb.dwell_ms ?? 0);
                    const ok =
                      !!up &&
                      Math.abs(up.lat_deg - rbLat) <= 1e-6 &&
                      Math.abs(up.lon_deg - rbLon) <= 1e-6 &&
                      Math.abs(up.rel_alt_m - rbAlt) <= 0.05 &&
                      Math.abs(up.dwell_ms - rbDwell) <= 5;
                    return (
                      <tr key={idx} className="border-b border-[#1b2430] last:border-b-0">
                        <td className="px-2 py-1 text-slate-300">WP{idx + 1}</td>
                        <td className="px-2 py-1 text-slate-300">
                          {up ? `${up.lat_deg.toFixed(6)}, ${up.lon_deg.toFixed(6)}` : '—'}
                        </td>
                        <td className="px-2 py-1 text-cyan-200">
                          {rbLat.toFixed(6)}, {rbLon.toFixed(6)}
                        </td>
                        <td className="px-2 py-1 text-slate-200">
                          {up ? `${up.rel_alt_m.toFixed(1)}m` : '—'} / {rbAlt.toFixed(1)}m
                        </td>
                        <td className="px-2 py-1 text-slate-300">
                          {up ? up.dwell_ms : '—'} / {rbDwell}
                        </td>
                        <td className="px-2 py-1 text-right">
                          {ok ? (
                            <span className="inline-flex items-center gap-1 text-emerald-300">
                              <CheckCircle2 className="h-3 w-3" /> OK
                            </span>
                          ) : (
                            <span className="text-amber-300">DIFF</span>
                          )}
                        </td>
                      </tr>
                    );
                  })}
                </tbody>
              </table>
            </div>
          )}
        </div>
      )}

      {/* Explicit Separation Notice */}
      <div className="flex flex-wrap items-center justify-between gap-2 rounded border border-[#212c3a] bg-[#0b1016] px-2.5 py-1.5 font-mono-tech text-[11px] text-slate-400">
        <span>
          Mission ID: <span className="text-slate-200">{missionId ?? 'unsaved'}</span> · Legacy HTTP 501
          preview endpoint is deprecated and no longer used by Mission Planner.
        </span>
        <button
          type="button"
          onClick={onRefreshHistory}
          className="text-cyan-300 hover:underline"
        >
          Refresh History ({history.length})
        </button>
      </div>

      {/* Transaction History */}
      {history.length > 0 && (
        <div className="max-h-36 overflow-y-auto rounded border border-[#212c3a] bg-[#090d11] p-2 space-y-1 font-mono-tech text-[11px]">
          <div className="text-[10px] uppercase text-slate-400 mb-1">Recent Upload Transactions</div>
          {history.slice(0, 8).map((tx, idx) => (
            <div
              key={tx.transaction_id ?? idx}
              className="flex flex-wrap items-center justify-between gap-2 border-b border-[#18212c] pb-1 last:border-b-0"
            >
              <span className="text-slate-200">
                {tx.transaction_id ?? 'tx'} · {tx.mission_name ?? tx.mission_id}
              </span>
              <span
                className={
                  tx.accepted ? 'text-emerald-300' : 'text-red-300'
                }
              >
                {tx.status ?? tx.ack_name} ({tx.ack_name})
              </span>
            </div>
          ))}
        </div>
      )}
    </section>
  );
};

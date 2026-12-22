import React, { useCallback, useEffect, useState } from 'react';
import { Radio, Disc, Square, Play, Pause, RotateCcw, StepForward } from 'lucide-react';
import {
  apiControlTlogReplay,
  apiGetMavlinkStatus,
  apiGetTlogReplayStatus,
  apiListTlogs,
  apiOpenTlogReplay,
  apiSendMavlinkHeartbeat,
  apiStartTlog,
  apiStopTlog,
  type MavlinkStatusResponse,
  type TlogReplayStatus,
} from '../../services/api';
import { StatusBadge } from './StatusBadge';

export const MavlinkTlogPanel: React.FC = () => {
  const [mav, setMav] = useState<MavlinkStatusResponse | null>(null);
  const [logs, setLogs] = useState<Array<Record<string, unknown>>>([]);
  const [selectedLog, setSelectedLog] = useState<string>('');
  const [replay, setReplay] = useState<TlogReplayStatus | null>(null);
  const [note, setNote] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);

  const refresh = useCallback(async () => {
    try {
      const [m, l, r] = await Promise.all([
        apiGetMavlinkStatus(),
        apiListTlogs(),
        apiGetTlogReplayStatus(),
      ]);
      setMav(m);
      setLogs(l.logs);
      setReplay(r);
      if (!selectedLog && l.logs.length > 0 && typeof l.logs[0].filename === 'string') {
        setSelectedLog(l.logs[0].filename);
      }
    } catch (err) {
      setNote(err instanceof Error ? err.message : String(err));
    }
  }, [selectedLog]);

  useEffect(() => {
    void refresh();
  }, [refresh]);

  const runAction = async (label: string, fn: () => Promise<void>) => {
    setBusy(true);
    setNote(null);
    try {
      await fn();
      await refresh();
    } catch (err) {
      setNote(`${label}: ${err instanceof Error ? err.message : String(err)}`);
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="grid grid-cols-1 lg:grid-cols-2 gap-3">
      {/* MAVLink v2 Link & Ring Diagnostics */}
      <div className="gcs-panel p-3 space-y-2.5">
        <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
          <div className="flex items-center gap-2">
            <Radio className="w-3.5 h-3.5 text-cyan-300" />
            <h2 className="text-xs font-mono-tech uppercase tracking-wider text-cyan-300 font-semibold">
              MAVLink v2 Transport &amp; Rings (C99 SIL)
            </h2>
          </div>
          <div className="flex items-center gap-2">
            <StatusBadge
              status={mav?.link_state === 'CONNECTED' ? 'CONNECTED' : 'DISCONNECTED'}
              label={mav?.link_state ?? 'N/A'}
            />
            <button
              type="button"
              disabled={busy}
              onClick={() =>
                void runAction('Heartbeat', async () => {
                  const res = await apiSendMavlinkHeartbeat();
                  setNote(`Sent ${res.sent_bytes} B GCS heartbeat (${res.frames_handled} frame(s) handled).`);
                })
              }
              className="text-[11px] font-mono-tech px-2 py-1 rounded border border-cyan-500/40 bg-cyan-950/40 text-cyan-200 hover:bg-cyan-900/40 disabled:opacity-40"
            >
              Send HB
            </button>
          </div>
        </div>

        <dl className="grid grid-cols-2 gap-y-1.5 text-xs font-mono-tech">
          <dt className="text-[#8b9bb0]">Protocol / Policy</dt>
          <dd className="text-right text-slate-200">v2 Unsigned Local</dd>
          <dt className="text-[#8b9bb0]">GCS Heartbeat Seen / Age</dt>
          <dd className="text-right text-slate-100">
            {mav?.gcs_heartbeat_seen ? 'YES' : 'NO'} /{' '}
            {mav?.heartbeat_age_ms !== null && mav?.heartbeat_age_ms !== undefined
              ? `${mav.heartbeat_age_ms} ms`
              : 'N/A'}
          </dd>
          <dt className="text-[#8b9bb0]">Transfers OK / Fail / Abort / TO</dt>
          <dd className="text-right text-slate-100">
            {mav?.transfers_ok ?? 0} / {mav?.transfers_failed ?? 0} / {mav?.transfers_aborted ?? 0} /{' '}
            {mav?.transfers_timed_out ?? 0}
          </dd>
          <dt className="text-[#8b9bb0]">RX / TX Frames OK</dt>
          <dd className="text-right text-slate-100">
            {mav?.rx_ok ?? 0} / {mav?.tx_ok ?? 0}
          </dd>
          <dt className="text-[#8b9bb0]">CRC / Unknown / Signed Drop</dt>
          <dd className="text-right text-slate-100">
            {mav?.rx_crc_err ?? 0} / {mav?.rx_unknown_id ?? 0} / {mav?.rx_signed_dropped ?? 0}
          </dd>
          <dt className="text-[#8b9bb0]">Seq Gaps</dt>
          <dd className="text-right text-slate-100">{mav?.rx_seq_gaps ?? 0}</dd>
          <dt className="text-[#8b9bb0]">RX Ring Used / Overflow</dt>
          <dd className="text-right text-slate-100">
            {mav?.rx_ring_used ?? 0} B / {mav?.rx_ring_overflow ?? 0}
          </dd>
          <dt className="text-[#8b9bb0]">TX Ring Used / Overflow</dt>
          <dd className="text-right text-slate-100">
            {mav?.tx_ring_used ?? 0} B / {mav?.tx_ring_overflow ?? 0}
          </dd>
          <dt className="text-[#8b9bb0]">Committed Mission</dt>
          <dd className="text-right text-emerald-300">
            {mav?.has_committed_mission
              ? `ID #${mav.committed_mission_id} (${mav.committed_waypoint_count} WPs)`
              : 'NONE'}
          </dd>
        </dl>
      </div>

      {/* Binary .tlog Recording & Isolated Read-Only Replay */}
      <div className="gcs-panel p-3 space-y-2.5">
        <div className="flex items-center justify-between border-b border-[#212c3a] pb-1.5">
          <h2 className="text-xs font-mono-tech uppercase tracking-wider text-amber-300 font-semibold">
            .TLOG Record &amp; Read-Only Replay
          </h2>
          <StatusBadge
            status={replay && replay.state !== 'IDLE' ? 'WARN' : mav?.tlog_recording ? 'RUNNING' : 'DISCONNECTED'}
            label={replay && replay.state !== 'IDLE' ? 'REPLAY — READ ONLY' : mav?.tlog_recording ? 'RECORDING' : 'IDLE'}
          />
        </div>

        <div className="flex flex-wrap items-center gap-2">
          {!mav?.tlog_recording ? (
            <button
              type="button"
              disabled={busy}
              onClick={() =>
                void runAction('Start TLOG', async () => {
                  const res = await apiStartTlog('gcs');
                  setNote(`Recording started: ${res.filename}`);
                })
              }
              className="inline-flex items-center gap-1.5 text-[11px] font-mono-tech px-2.5 py-1 rounded border border-red-500/50 bg-red-950/40 text-red-200 hover:bg-red-900/40 disabled:opacity-40"
            >
              <Disc className="w-3 h-3" /> Start .tlog
            </button>
          ) : (
            <button
              type="button"
              disabled={busy}
              onClick={() =>
                void runAction('Stop TLOG', async () => {
                  const res = await apiStopTlog();
                  setNote(`Recording stopped (${res.meta?.filename ?? 'ok'}).`);
                })
              }
              className="inline-flex items-center gap-1.5 text-[11px] font-mono-tech px-2.5 py-1 rounded border border-amber-500/50 bg-amber-950/40 text-amber-200 hover:bg-amber-900/40 disabled:opacity-40"
            >
              <Square className="w-3 h-3" /> Stop ({mav.tlog_filename})
            </button>
          )}

          <select
            value={selectedLog}
            onChange={(e) => setSelectedLog(e.target.value)}
            className="text-[11px] font-mono-tech bg-[#090d11] border border-[#2a3748] rounded px-2 py-1 text-slate-200"
          >
            {logs.length === 0 && <option value="">No .tlog files</option>}
            {logs.map((l) => {
              const name = String(l.filename ?? '');
              return (
                <option key={name} value={name}>
                  {name}
                </option>
              );
            })}
          </select>

          <button
            type="button"
            disabled={busy || !selectedLog}
            onClick={() =>
              void runAction('Open Replay', async () => {
                const st = await apiOpenTlogReplay(selectedLog);
                setReplay(st);
              })
            }
            className="text-[11px] font-mono-tech px-2 py-1 rounded border border-cyan-500/40 bg-cyan-950/40 text-cyan-200 disabled:opacity-40"
          >
            Open
          </button>
        </div>

        <div className="flex flex-wrap items-center gap-1.5">
          <button
            type="button"
            disabled={busy || !replay || replay.total_records === 0}
            onClick={() => void runAction('Play', async () => setReplay(await apiControlTlogReplay('play')))}
            className="inline-flex items-center gap-1 text-[11px] font-mono-tech px-2 py-1 rounded border border-[#2a3748] bg-[#151e28] text-slate-200 disabled:opacity-40"
          >
            <Play className="w-3 h-3" /> Play
          </button>
          <button
            type="button"
            disabled={busy || !replay || replay.state !== 'PLAYING'}
            onClick={() => void runAction('Pause', async () => setReplay(await apiControlTlogReplay('pause')))}
            className="inline-flex items-center gap-1 text-[11px] font-mono-tech px-2 py-1 rounded border border-[#2a3748] bg-[#151e28] text-slate-200 disabled:opacity-40"
          >
            <Pause className="w-3 h-3" /> Pause
          </button>
          <button
            type="button"
            disabled={busy || !replay || replay.total_records === 0}
            onClick={() => void runAction('Step', async () => setReplay(await apiControlTlogReplay('step', undefined, 1)))}
            className="inline-flex items-center gap-1 text-[11px] font-mono-tech px-2 py-1 rounded border border-[#2a3748] bg-[#151e28] text-slate-200 disabled:opacity-40"
          >
            <StepForward className="w-3 h-3" /> Step
          </button>
          <button
            type="button"
            disabled={busy || !replay || replay.total_records === 0}
            onClick={() => void runAction('Reset', async () => setReplay(await apiControlTlogReplay('reset')))}
            className="inline-flex items-center gap-1 text-[11px] font-mono-tech px-2 py-1 rounded border border-[#2a3748] bg-[#151e28] text-slate-200 disabled:opacity-40"
          >
            <RotateCcw className="w-3 h-3" /> Reset
          </button>
          <button
            type="button"
            disabled={busy || !replay || replay.state === 'IDLE'}
            onClick={() => void runAction('Stop', async () => setReplay(await apiControlTlogReplay('stop')))}
            className="text-[11px] font-mono-tech px-2 py-1 rounded border border-[#2a3748] bg-[#151e28] text-slate-300 disabled:opacity-40"
          >
            Close
          </button>
        </div>

        <div className="space-y-1.5 text-[11px] font-mono-tech text-[#8b9bb0] bg-[#090d11] border border-[#212c3a] rounded p-2">
          <div className="flex flex-wrap items-center justify-between gap-2">
            <span>
              Replay isolated from live TX: <span className="text-emerald-300">YES (read-only)</span>
            </span>
            <span>
              Record:{' '}
              {replay ? `${replay.index + (replay.total_records > 0 ? 1 : 0)} / ${replay.total_records}` : '0 / 0'}
              {replay?.duration_ms ? ` · ${(replay.duration_ms / 1000).toFixed(1)}s` : ''}
            </span>
          </div>
          {replay && replay.total_records > 1 && (
            <div className="flex items-center gap-2">
              <input
                type="range"
                min={0}
                max={Math.max(0, replay.total_records - 1)}
                value={replay.index}
                onChange={(e) =>
                  void runAction('Seek', async () =>
                    setReplay(await apiControlTlogReplay('seek', Number(e.target.value)))
                  )
                }
                aria-label="Replay Timeline"
                className="flex-1 accent-cyan-400"
              />
              <select
                aria-label="Replay Speed"
                value={replay.playback_speed ?? 1}
                onChange={(e) =>
                  void runAction('Speed', async () =>
                    setReplay(await apiControlTlogReplay('speed', undefined, 1, Number(e.target.value)))
                  )
                }
                className="bg-[#151e28] border border-[#2a3748] rounded px-1.5 py-0.5 text-slate-200"
              >
                <option value={0.5}>0.5x</option>
                <option value={1}>1x</option>
                <option value={2}>2x</option>
                <option value={4}>4x</option>
              </select>
            </div>
          )}
          {selectedLog && (
            <a
              href={`/api/v1/logs/tlog/${encodeURIComponent(selectedLog)}/download`}
              className="inline-block text-cyan-300 hover:underline"
            >
              Download {selectedLog}
            </a>
          )}
          {replay?.current_record && (
            <div className="text-slate-300 truncate">
              Last frame: {replay.current_record.msg_type} (ID {replay.current_record.msgid})
            </div>
          )}
        </div>

        {note && <div className="text-[11px] font-mono-tech text-cyan-200">{note}</div>}
      </div>
    </div>
  );
};

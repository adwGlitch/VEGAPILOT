import React, { useEffect, useMemo, useState } from 'react';
import {
  AlertCircle,
  AlertTriangle,
  ArrowDown,
  ArrowUp,
  CheckCircle2,
  Database,
  FilePlus2,
  Lock,
  MapPin,
  Plus,
  Route,
  Sparkles,
  Trash2,
  UploadCloud,
} from 'lucide-react';
import { TacticalMapCanvas } from '../components/map/TacticalMapCanvas';
import { MissionUploadPanel } from '../components/instruments/MissionUploadPanel';
import { useGcs } from '../context/GcsContext';
import {
  ApiHttpError,
  apiCreateMission,
  apiListMissionUploads,
  apiReadbackMissionMavlink,
  apiUploadMissionMavlink,
  apiValidateMission,
  type MavlinkMissionUploadResponse,
  type MissionLifecycleStatus,
} from '../services/api';
import type {
  MissionRecord,
  MissionValidationReport,
  WaypointInput,
} from '../types/gcs';
import { formatDistance, isFiniteNumber } from '../utils/formatters';
import {
  MISSION_LIMITS,
  formatBearingDeg,
  nedOffsetMeters,
  nedToLatLon,
  validateMissionDraft,
} from '../utils/geodesy';

function normalizeSequences(list: WaypointInput[]): WaypointInput[] {
  return list.map((wp, idx) => ({ ...wp, seq: idx }));
}

function buildNidarSampleWaypoints(homeLat: number, homeLon: number): WaypointInput[] {
  const offsets: Array<{ n: number; e: number; alt: number }> = [
    { n: 60, e: 0, alt: 15 },
    { n: 60, e: 80, alt: 20 },
    { n: -40, e: 80, alt: 20 },
    { n: -40, e: -60, alt: 15 },
    { n: 20, e: -30, alt: 12 },
  ];
  return offsets.map((o, idx) => {
    const ll = nedToLatLon(homeLat, homeLon, o.n, o.e);
    return {
      seq: idx,
      lat_deg: Number(ll.lat.toFixed(7)),
      lon_deg: Number(ll.lon.toFixed(7)),
      rel_alt_m: o.alt,
      acceptance_radius_m: 2.0,
      max_speed_mps: 3.0,
      dwell_ms: MISSION_LIMITS.NIDAR_DWELL_MS,
    };
  });
}

function formatError(err: unknown): string {
  if (err instanceof ApiHttpError) {
    return `HTTP ${err.status} (${err.code}): ${err.detail}`;
  }
  if (err instanceof Error) {
    return err.message;
  }
  return String(err);
}

export const MissionPlannerPage: React.FC = () => {
  const {
    telemetry,
    trail,
    missions,
    stagedMission,
    refreshMissions,
    units,
  } = useGcs();

  const liveHomeLat = telemetry?.home_position?.lat_deg;
  const liveHomeLon = telemetry?.home_position?.lon_deg;
  const hasLiveHome = isFiniteNumber(liveHomeLat) && isFiniteNumber(liveHomeLon);

  const [missionName, setMissionName] = useState<string>('NIDAR-Alpha-5WP');
  const [homeLat, setHomeLat] = useState<number>(() =>
    hasLiveHome ? (liveHomeLat as number) : 13.0,
  );
  const [homeLon, setHomeLon] = useState<number>(() =>
    hasLiveHome ? (liveHomeLon as number) : 77.5,
  );
  const [homePinnedManually, setHomePinnedManually] = useState<boolean>(false);

  const [waypoints, setWaypoints] = useState<WaypointInput[]>([]);
  const [selectedWpIndex, setSelectedWpIndex] = useState<number | null>(null);
  const [interactiveAdd, setInteractiveAdd] = useState<boolean>(true);

  const [savedMission, setSavedMission] = useState<MissionRecord | null>(null);
  const [dirty, setDirty] = useState<boolean>(false);
  const [backendValidation, setBackendValidation] =
    useState<MissionValidationReport | null>(null);
  const [uploadConfirmOpen, setUploadConfirmOpen] = useState<boolean>(false);
  const [mavUploadResult, setMavUploadResult] =
    useState<MavlinkMissionUploadResponse | null>(null);
  const [uploadHistory, setUploadHistory] = useState<
    MavlinkMissionUploadResponse[]
  >([]);
  const [uploadError, setUploadError] = useState<string | null>(null);
  const [lifecycleStatus, setLifecycleStatus] =
    useState<MissionLifecycleStatus>('DRAFT');
  const [actionError, setActionError] = useState<string | null>(null);
  const [actionNotice, setActionNotice] = useState<string | null>(null);
  const [busyAction, setBusyAction] = useState<
    'save' | 'validate' | 'upload' | 'readback' | null
  >(null);

  // Sync home origin from live telemetry until the operator pins/loads a mission
  useEffect(() => {
    if (
      !homePinnedManually &&
      waypoints.length === 0 &&
      hasLiveHome &&
      (liveHomeLat !== homeLat || liveHomeLon !== homeLon)
    ) {
      setHomeLat(liveHomeLat as number);
      setHomeLon(liveHomeLon as number);
    }
  }, [
    hasLiveHome,
    homeLat,
    homeLon,
    homePinnedManually,
    liveHomeLat,
    liveHomeLon,
    waypoints.length,
  ]);

  const draftValidation = useMemo(
    () => validateMissionDraft(homeLat, homeLon, waypoints),
    [homeLat, homeLon, waypoints],
  );

  const draftErrors = useMemo(
    () => draftValidation.issues.filter((i) => i.severity === 'ERROR'),
    [draftValidation.issues],
  );
  const draftWarnings = useMemo(
    () => draftValidation.issues.filter((i) => i.severity === 'WARNING'),
    [draftValidation.issues],
  );

  const geofencePct = Math.min(
    100,
    (draftValidation.geofence_radius_m / MISSION_LIMITS.MAX_GEOFENCE_M) * 100,
  );
  const geofenceBarColor =
    draftValidation.geofence_radius_m > MISSION_LIMITS.MAX_GEOFENCE_M
      ? 'bg-red-500'
      : draftValidation.geofence_radius_m > MISSION_LIMITS.MAX_GEOFENCE_M * 0.75
        ? 'bg-amber-400'
        : 'bg-emerald-400';

  const refreshUploadHistory = async () => {
    try {
      const resp = await apiListMissionUploads();
      setUploadHistory(resp.transactions);
    } catch {
      // Ignore background history poll failure if backend unavailable
    }
  };

  useEffect(() => {
    void refreshUploadHistory();
  }, []);

  const markDraftModified = () => {
    setDirty(true);
    setUploadConfirmOpen(false);
    setMavUploadResult(null);
    setUploadError(null);
    setLifecycleStatus('DRAFT');
    setActionError(null);
    setActionNotice(null);
  };

  const handleUseLiveHome = () => {
    if (!hasLiveHome) return;
    setHomeLat(liveHomeLat as number);
    setHomeLon(liveHomeLon as number);
    setHomePinnedManually(false);
    markDraftModified();
  };

  const handleMapClickAddWaypoint = (latDeg: number, lonDeg: number) => {
    if (waypoints.length >= MISSION_LIMITS.MAX_WAYPOINTS) {
      setActionError(
        `Maximum ${MISSION_LIMITS.MAX_WAYPOINTS} waypoints reached (VP_MISSION_MAX_WAYPOINTS). Remove a waypoint to add another.`,
      );
      return;
    }
    const nextWp: WaypointInput = {
      seq: waypoints.length,
      lat_deg: Number(latDeg.toFixed(7)),
      lon_deg: Number(lonDeg.toFixed(7)),
      rel_alt_m: 15.0,
      acceptance_radius_m: 2.0,
      max_speed_mps: 3.0,
      dwell_ms: MISSION_LIMITS.NIDAR_DWELL_MS,
    };
    const next = normalizeSequences([...waypoints, nextWp]);
    setWaypoints(next);
    setSelectedWpIndex(next.length - 1);
    markDraftModified();
  };

  const handleAddManualWaypoint = () => {
    if (waypoints.length >= MISSION_LIMITS.MAX_WAYPOINTS) {
      setActionError(
        `Maximum ${MISSION_LIMITS.MAX_WAYPOINTS} waypoints reached (VP_MISSION_MAX_WAYPOINTS).`,
      );
      return;
    }
    const prevWp = waypoints[waypoints.length - 1];
    const baseOffset = prevWp
      ? nedOffsetMeters(homeLat, homeLon, prevWp.lat_deg, prevWp.lon_deg)
      : { northM: 0, eastM: 0 };
    const nextN = (Number.isFinite(baseOffset.northM) ? baseOffset.northM : 0) + 25;
    const nextE = Number.isFinite(baseOffset.eastM) ? baseOffset.eastM : 0;
    const ll = nedToLatLon(homeLat, homeLon, nextN, nextE);
    handleMapClickAddWaypoint(ll.lat, ll.lon);
  };

  const handleLoadSampleMission = () => {
    setWaypoints(buildNidarSampleWaypoints(homeLat, homeLon));
    setSelectedWpIndex(0);
    setMissionName('NIDAR-5WP-Survey');
    setSavedMission(null);
    setBackendValidation(null);
    markDraftModified();
    setActionNotice('Loaded 5-waypoint NIDAR survey pattern around current Home origin.');
  };

  const handleNewDraft = () => {
    setWaypoints([]);
    setSelectedWpIndex(null);
    setSavedMission(null);
    setBackendValidation(null);
    setUploadConfirmOpen(false);
    setMavUploadResult(null);
    setUploadError(null);
    setLifecycleStatus('DRAFT');
    setDirty(false);
    setActionError(null);
    setActionNotice('Cleared planner draft.');
  };

  const handleLoadExistingMission = (record: MissionRecord) => {
    setHomePinnedManually(true);
    setMissionName(record.name);
    setHomeLat(record.home_lat_deg);
    setHomeLon(record.home_lon_deg);
    setWaypoints(normalizeSequences(record.waypoints));
    setSelectedWpIndex(record.waypoints.length > 0 ? 0 : null);
    setSavedMission(record);
    setBackendValidation(record.validation);
    setUploadConfirmOpen(false);
    setMavUploadResult(null);
    setUploadError(null);
    setLifecycleStatus(record.validation.valid ? 'LOCALLY_VALIDATED' : 'DRAFT');
    setDirty(false);
    setActionError(null);
    setActionNotice(`Loaded persisted mission "${record.name}" (${record.mission_id}).`);
  };

  const updateWaypointField = (
    idx: number,
    field: keyof WaypointInput,
    rawValue: string,
  ) => {
    const parsed = rawValue.trim() === '' ? Number.NaN : Number(rawValue);
    setWaypoints((prev) =>
      prev.map((wp, i) => (i === idx ? { ...wp, [field]: parsed } : wp)),
    );
    markDraftModified();
  };

  const handleMoveWaypoint = (idx: number, delta: -1 | 1) => {
    const target = idx + delta;
    if (target < 0 || target >= waypoints.length) return;
    const copy = [...waypoints];
    const [moved] = copy.splice(idx, 1);
    copy.splice(target, 0, moved);
    setWaypoints(normalizeSequences(copy));
    setSelectedWpIndex(target);
    markDraftModified();
  };

  const handleDeleteWaypoint = (idx: number) => {
    const next = normalizeSequences(waypoints.filter((_, i) => i !== idx));
    setWaypoints(next);
    setSelectedWpIndex((prev) => {
      if (next.length === 0) return null;
      if (prev === null) return null;
      if (prev === idx) return Math.min(idx, next.length - 1);
      if (prev > idx) return prev - 1;
      return prev;
    });
    markDraftModified();
  };

  const persistDraftToBackend = async (): Promise<MissionRecord> => {
    const trimmedName = missionName.trim();
    if (!trimmedName) {
      throw new Error('Mission name is required before saving to SQLite.');
    }
    if (waypoints.length === 0) {
      throw new Error('Add at least 1 waypoint before saving to SQLite.');
    }
    const sanitized = normalizeSequences(waypoints).map((wp) => ({
      ...wp,
      lat_deg: Number.isFinite(wp.lat_deg) ? wp.lat_deg : 0,
      lon_deg: Number.isFinite(wp.lon_deg) ? wp.lon_deg : 0,
      rel_alt_m: Number.isFinite(wp.rel_alt_m) ? wp.rel_alt_m : 0,
      acceptance_radius_m: Number.isFinite(wp.acceptance_radius_m)
        ? wp.acceptance_radius_m
        : 0,
      max_speed_mps: Number.isFinite(wp.max_speed_mps) ? wp.max_speed_mps : 0,
      dwell_ms: Number.isFinite(wp.dwell_ms) ? Math.round(wp.dwell_ms) : 0,
    }));

    const created = await apiCreateMission({
      name: trimmedName,
      home_lat_deg: homeLat,
      home_lon_deg: homeLon,
      waypoints: sanitized,
    });
    setSavedMission(created);
    setBackendValidation(created.validation);
    setDirty(false);
    await refreshMissions();
    return created;
  };

  const handleSaveMission = async () => {
    setBusyAction('save');
    setActionError(null);
    setActionNotice(null);
    try {
      const created = await persistDraftToBackend();
      setActionNotice(
        `Saved mission "${created.name}" (${created.mission_id}) to backend SQLite.`,
      );
    } catch (err) {
      setActionError(formatError(err));
    } finally {
      setBusyAction(null);
    }
  };

  const handleValidateMission = async () => {
    setBusyAction('validate');
    setActionError(null);
    setActionNotice(null);
    try {
      const target =
        savedMission && !dirty ? savedMission : await persistDraftToBackend();
      const report = await apiValidateMission(target.mission_id);
      setBackendValidation(report);
      setLifecycleStatus(report.valid ? 'LOCALLY_VALIDATED' : 'DRAFT');
      await refreshMissions();
      setActionNotice(
        report.valid
          ? `Backend validation PASSED (${report.total_distance_m.toFixed(1)} m route, ${report.geofence_radius_m.toFixed(1)} m geofence).`
          : `Backend validation flagged ${report.issues.filter((i) => i.severity === 'ERROR').length} error(s).`,
      );
    } catch (err) {
      setActionError(formatError(err));
    } finally {
      setBusyAction(null);
    }
  };

  const handleRequestUpload = () => {
    setUploadError(null);
    setActionError(null);
    setUploadConfirmOpen(true);
  };

  const handleConfirmMavlinkUpload = async () => {
    setBusyAction('upload');
    setActionError(null);
    setUploadError(null);
    setActionNotice(null);
    setLifecycleStatus('UPLOADING');
    try {
      const target =
        savedMission && !dirty ? savedMission : await persistDraftToBackend();
      const resp = await apiUploadMissionMavlink(target.mission_id);
      setMavUploadResult(resp);
      setUploadConfirmOpen(false);
      setLifecycleStatus(
        resp.status ??
          (resp.accepted
            ? resp.readback_verified
              ? 'READBACK_VERIFIED'
              : 'FIRMWARE_ACCEPTED'
            : 'FIRMWARE_REJECTED'),
      );
      await refreshUploadHistory();
      await refreshMissions();
      setActionNotice(
        resp.accepted
          ? `Firmware ACK: ${resp.ack_name} (readback_verified=${String(resp.readback_verified)}). Flight execution remains locked.`
          : `Firmware rejected mission: ${resp.ack_name} (${resp.ack_code ?? '—'}). Prior mission preserved.`,
      );
    } catch (err) {
      const msg = formatError(err);
      setUploadError(msg);
      setLifecycleStatus('ABORTED');
    } finally {
      setBusyAction(null);
    }
  };

  const handleVerifyReadback = async () => {
    setBusyAction('readback');
    setUploadError(null);
    try {
      const rb = await apiReadbackMissionMavlink();
      const diffs: string[] = [];
      if (rb.count !== waypoints.length) {
        diffs.push(`Count mismatch: draft=${waypoints.length}, readback=${rb.count}`);
      } else {
        rb.waypoints.forEach((item, idx) => {
          const orig = waypoints[idx];
          if (!orig) return;
          if (Math.abs(orig.lat_deg - Number(item.lat_deg)) > 1e-6) diffs.push(`WP${idx + 1} lat mismatch`);
          if (Math.abs(orig.lon_deg - Number(item.lon_deg)) > 1e-6) diffs.push(`WP${idx + 1} lon mismatch`);
          if (Math.abs(orig.rel_alt_m - Number(item.rel_alt_m)) > 0.05) diffs.push(`WP${idx + 1} alt mismatch`);
          if (Math.abs(orig.dwell_ms - Number(item.dwell_ms)) > 5) diffs.push(`WP${idx + 1} dwell mismatch`);
        });
      }
      setMavUploadResult({
        mission_id: savedMission?.mission_id ?? 'readback-only',
        supported: true,
        accepted: rb.count > 0,
        ack_code: 0,
        ack_name: rb.count > 0 ? 'READBACK_OK' : 'EMPTY_MISSION',
        uploaded_count: waypoints.length,
        readback_verified: rb.count > 0 && diffs.length === 0,
        readback_waypoints: rb.waypoints,
        diff_notes: diffs,
        firmware_execution_activated: false,
        note: 'Direct readback queried from C99 firmware via MISSION_REQUEST_LIST.',
      });
      if (rb.count > 0 && diffs.length === 0) {
        setLifecycleStatus('READBACK_VERIFIED');
      }
    } catch (err) {
      setUploadError(formatError(err));
    } finally {
      setBusyAction(null);
    }
  };

  return (
    <div className="space-y-4">
      {/* Header & Primary Action Bar */}
      <div className="gcs-panel flex flex-wrap items-center justify-between gap-3 px-4 py-3">
        <div className="flex items-center gap-3">
          <div className="flex h-8 w-8 items-center justify-center rounded border border-cyan-500/40 bg-cyan-950/40 text-cyan-300">
            <Route className="h-4 w-4" />
          </div>
          <div>
            <h1 className="text-sm font-semibold tracking-wide text-slate-100 uppercase">
              Mission Planner (5-WP NIDAR Envelope)
            </h1>
            <p className="text-xs text-slate-400 font-mono-tech">
              Limits: ≤{MISSION_LIMITS.MAX_WAYPOINTS} WPs · Alt{' '}
              {MISSION_LIMITS.MIN_ALT_M}–{MISSION_LIMITS.MAX_ALT_M}m · Speed ≤
              {MISSION_LIMITS.MAX_SPEED_MPS}m/s · Geofence ≤
              {MISSION_LIMITS.MAX_GEOFENCE_M}m
            </p>
          </div>
        </div>

        <div className="flex flex-wrap items-center gap-2">
          <button
            type="button"
            onClick={handleLoadSampleMission}
            className="inline-flex items-center gap-1.5 rounded border border-[#2a3748] bg-[#151e28] px-2.5 py-1.5 text-xs font-mono-tech text-slate-200 hover:border-cyan-500/50 hover:text-cyan-300"
          >
            <Sparkles className="h-3.5 w-3.5 text-cyan-300" />
            Load 5-WP Sample
          </button>

          <button
            type="button"
            onClick={handleNewDraft}
            className="inline-flex items-center gap-1.5 rounded border border-[#2a3748] bg-[#151e28] px-2.5 py-1.5 text-xs font-mono-tech text-slate-300 hover:border-slate-500"
          >
            <FilePlus2 className="h-3.5 w-3.5" />
            Clear
          </button>

          <button
            type="button"
            disabled={busyAction !== null || waypoints.length === 0}
            onClick={() => void handleSaveMission()}
            className="inline-flex items-center gap-1.5 rounded border border-emerald-500/50 bg-emerald-950/50 px-3 py-1.5 text-xs font-mono-tech text-emerald-200 hover:bg-emerald-900/50 disabled:cursor-not-allowed disabled:opacity-40"
          >
            <Database className="h-3.5 w-3.5" />
            {busyAction === 'save' ? 'Saving...' : 'Save SQLite'}
          </button>

          <button
            type="button"
            disabled={busyAction !== null || waypoints.length === 0}
            onClick={() => void handleValidateMission()}
            className="inline-flex items-center gap-1.5 rounded border border-cyan-500/50 bg-cyan-950/50 px-3 py-1.5 text-xs font-mono-tech text-cyan-200 hover:bg-cyan-900/50 disabled:cursor-not-allowed disabled:opacity-40"
          >
            <CheckCircle2 className="h-3.5 w-3.5" />
            {busyAction === 'validate' ? 'Validating...' : 'Backend Validate'}
          </button>

          <button
            type="button"
            disabled={busyAction !== null || waypoints.length === 0}
            onClick={handleRequestUpload}
            className="inline-flex items-center gap-1.5 rounded border border-cyan-500/60 bg-cyan-950/50 px-3 py-1.5 text-xs font-mono-tech text-cyan-200 hover:bg-cyan-900/50 disabled:cursor-not-allowed disabled:opacity-40"
          >
            <UploadCloud className="h-3.5 w-3.5" />
            {busyAction === 'upload' ? 'Uploading...' : 'Upload via MAVLink v2'}
          </button>
        </div>
      </div>

      {/* Live Validation Banner */}
      <div
        className={`rounded border px-3.5 py-2.5 text-xs ${
          !draftValidation.valid
            ? 'border-red-500/50 bg-red-950/35 text-red-200'
            : draftWarnings.length > 0
              ? 'border-amber-500/50 bg-amber-950/35 text-amber-200'
              : 'border-emerald-500/40 bg-emerald-950/30 text-emerald-200'
        }`}
      >
        <div className="flex flex-wrap items-center justify-between gap-2">
          <div className="flex items-center gap-2 font-mono-tech font-semibold">
            {!draftValidation.valid ? (
              <>
                <AlertCircle className="h-4 w-4 text-red-400" />
                <span>
                  DRAFT INVALID ({draftErrors.length} C99 RULE ERROR
                  {draftErrors.length > 1 ? 'S' : ''})
                </span>
              </>
            ) : draftWarnings.length > 0 ? (
              <>
                <AlertTriangle className="h-4 w-4 text-amber-400" />
                <span>
                  DRAFT VALID WITH {draftWarnings.length} NIDAR REQ-FM-05 DWELL
                  ADVISORY
                </span>
              </>
            ) : (
              <>
                <CheckCircle2 className="h-4 w-4 text-emerald-400" />
                <span>
                  DRAFT VALIDATED AGAINST vp_mission.c BOUNDS ({waypoints.length}/
                  {MISSION_LIMITS.MAX_WAYPOINTS} WPs)
                </span>
              </>
            )}
          </div>
          <div className="font-mono-tech text-[11px] opacity-85">
            {savedMission
              ? dirty
                ? `Unsaved edits since ${savedMission.mission_id}`
                : `Persisted: ${savedMission.mission_id}`
              : 'Not yet saved to SQLite'}
          </div>
        </div>

        {(draftErrors.length > 0 || draftWarnings.length > 0) && (
          <ul className="mt-2 space-y-1 border-t border-white/10 pt-2 font-mono-tech text-[11px]">
            {[...draftErrors, ...draftWarnings].map((issue, i) => (
              <li key={`${issue.code}-${i}`} className="flex items-start gap-2">
                <span
                  className={`rounded px-1 py-0.2 text-[10px] ${
                    issue.severity === 'ERROR'
                      ? 'bg-red-500/25 text-red-300'
                      : 'bg-amber-500/25 text-amber-300'
                  }`}
                >
                  {issue.code}
                </span>
                <span>{issue.message}</span>
              </li>
            ))}
          </ul>
        )}
      </div>

      {/* Phase 6.1 MAVLink v2 Upload, Confirmation, Acknowledgement & Readback Comparison */}
      <MissionUploadPanel
        lifecycleStatus={lifecycleStatus}
        missionName={missionName}
        missionId={savedMission?.mission_id ?? null}
        uploadedWaypoints={waypoints}
        confirmOpen={uploadConfirmOpen}
        busy={busyAction === 'upload' || busyAction === 'readback'}
        lastResult={mavUploadResult}
        history={uploadHistory}
        error={uploadError}
        onConfirmUpload={() => void handleConfirmMavlinkUpload()}
        onCancelConfirm={() => setUploadConfirmOpen(false)}
        onVerifyReadback={() => void handleVerifyReadback()}
        onRefreshHistory={() => void refreshUploadHistory()}
      />

      {/* Action Notices / API Errors */}
      {(actionError || actionNotice) && (
        <div
          className={`flex items-center justify-between rounded border px-3 py-2 text-xs font-mono-tech ${
            actionError
              ? 'border-red-500/50 bg-red-950/35 text-red-200'
              : 'border-cyan-500/40 bg-cyan-950/30 text-cyan-200'
          }`}
        >
          <span>{actionError ?? actionNotice}</span>
          <button
            type="button"
            onClick={() => {
              setActionError(null);
              setActionNotice(null);
            }}
            className="ml-3 text-[11px] opacity-75 hover:opacity-100"
          >
            Dismiss
          </button>
        </div>
      )}

      {/* Map + Draft Summary Grid */}
      <div className="grid grid-cols-1 gap-4 xl:grid-cols-12">
        <div className="space-y-2 xl:col-span-7">
          <div className="flex flex-wrap items-center justify-between gap-2 text-xs">
            <label className="inline-flex cursor-pointer items-center gap-2 rounded border border-[#2a3748] bg-[#151e28] px-2.5 py-1 font-mono-tech text-slate-200">
              <input
                type="checkbox"
                checked={interactiveAdd}
                onChange={(e) => setInteractiveAdd(e.target.checked)}
                className="accent-amber-400"
              />
              <span>
                Click-to-Add Waypoints ({waypoints.length}/{MISSION_LIMITS.MAX_WAYPOINTS})
              </span>
            </label>

            <button
              type="button"
              disabled={waypoints.length >= MISSION_LIMITS.MAX_WAYPOINTS}
              onClick={handleAddManualWaypoint}
              className="inline-flex items-center gap-1 rounded border border-cyan-500/40 bg-cyan-950/40 px-2.5 py-1 font-mono-tech text-cyan-300 hover:bg-cyan-900/40 disabled:cursor-not-allowed disabled:opacity-40"
            >
              <Plus className="h-3.5 w-3.5" />
              Add WP (+25m N)
            </button>
          </div>

          <TacticalMapCanvas
            homeLat={homeLat}
            homeLon={homeLon}
            vehicleLat={telemetry?.position?.lat_deg ?? null}
            vehicleLon={telemetry?.position?.lon_deg ?? null}
            vehicleHeadingDeg={telemetry?.attitude?.yaw_deg ?? null}
            trail={trail}
            waypoints={waypoints}
            activeWaypointIndex={selectedWpIndex}
            geofenceRadiusM={MISSION_LIMITS.MAX_GEOFENCE_M}
            interactiveAddWaypoint={
              interactiveAdd && waypoints.length < MISSION_LIMITS.MAX_WAYPOINTS
            }
            onMapClickAddWaypoint={handleMapClickAddWaypoint}
            heightClassName="h-[460px] xl:h-[520px]"
          />
        </div>

        {/* Right Column: Mission Identity, Route/Geofence Meter, Backend Validation, SQLite Missions */}
        <div className="space-y-4 xl:col-span-5">
          {/* Mission Metadata & Home Origin */}
          <section className="gcs-panel p-4 space-y-3">
            <div className="flex items-center justify-between border-b border-[#212c3a] pb-2">
              <span className="text-xs font-semibold tracking-wider text-cyan-300 uppercase">
                Mission Parameters & Home Origin
              </span>
              {hasLiveHome && (
                <button
                  type="button"
                  onClick={handleUseLiveHome}
                  className="inline-flex items-center gap-1 rounded border border-emerald-500/40 bg-emerald-950/40 px-2 py-0.5 text-[11px] font-mono-tech text-emerald-300 hover:bg-emerald-900/40"
                >
                  <MapPin className="h-3 w-3" />
                  Sync Live Home
                </button>
              )}
            </div>

            <div className="space-y-2 text-xs">
              <label className="block">
                <span className="text-[11px] text-slate-400">Mission Name</span>
                <input
                  type="text"
                  maxLength={64}
                  value={missionName}
                  onChange={(e) => {
                    setMissionName(e.target.value);
                    markDraftModified();
                  }}
                  className="mt-1 w-full rounded border border-[#2a3748] bg-[#090d11] px-2.5 py-1.5 font-mono-tech text-slate-100 focus:border-cyan-400 focus:outline-none"
                />
              </label>

              <div className="grid grid-cols-2 gap-2">
                <label className="block">
                  <span className="text-[11px] text-slate-400">Home Lat (°)</span>
                  <input
                    type="number"
                    step="0.0001"
                    value={Number.isFinite(homeLat) ? homeLat : ''}
                    onChange={(e) => {
                      const v = Number(e.target.value);
                      setHomePinnedManually(true);
                      setHomeLat(e.target.value === '' ? Number.NaN : v);
                      markDraftModified();
                    }}
                    className="mt-1 w-full rounded border border-[#2a3748] bg-[#090d11] px-2.5 py-1.5 font-mono-tech text-slate-100 focus:border-cyan-400 focus:outline-none"
                  />
                </label>
                <label className="block">
                  <span className="text-[11px] text-slate-400">Home Lon (°)</span>
                  <input
                    type="number"
                    step="0.0001"
                    value={Number.isFinite(homeLon) ? homeLon : ''}
                    onChange={(e) => {
                      const v = Number(e.target.value);
                      setHomePinnedManually(true);
                      setHomeLon(e.target.value === '' ? Number.NaN : v);
                      markDraftModified();
                    }}
                    className="mt-1 w-full rounded border border-[#2a3748] bg-[#090d11] px-2.5 py-1.5 font-mono-tech text-slate-100 focus:border-cyan-400 focus:outline-none"
                  />
                </label>
              </div>
            </div>
          </section>

          {/* Route Distance & Geofence Meter */}
          <section className="gcs-panel p-4 space-y-3">
            <div className="flex items-center justify-between border-b border-[#212c3a] pb-2">
              <span className="text-xs font-semibold tracking-wider text-slate-200 uppercase">
                Route Distance & Geofence Meter
              </span>
              <span className="font-mono-tech text-xs text-slate-400">
                {waypoints.length}/{MISSION_LIMITS.MAX_WAYPOINTS} WPs
              </span>
            </div>

            <div className="grid grid-cols-2 gap-2.5 text-xs">
              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400 uppercase">
                  Total Route Distance
                </div>
                <div className="mt-0.5 font-mono-tech text-base text-cyan-300">
                  {formatDistance(draftValidation.total_distance_m, units)}
                </div>
                <div className="text-[10px] font-mono-tech text-slate-500">
                  {draftValidation.total_distance_m.toFixed(1)} m (Home→WP1..n)
                </div>
              </div>

              <div className="gcs-panel-elevated p-2.5">
                <div className="text-[10px] text-slate-400 uppercase">
                  Max Geofence Radius
                </div>
                <div
                  className={`mt-0.5 font-mono-tech text-base ${
                    draftValidation.geofence_radius_m > MISSION_LIMITS.MAX_GEOFENCE_M
                      ? 'text-red-400'
                      : 'text-emerald-300'
                  }`}
                >
                  {draftValidation.geofence_radius_m.toFixed(1)} m
                </div>
                <div className="text-[10px] font-mono-tech text-slate-500">
                  Limit {MISSION_LIMITS.MAX_GEOFENCE_M} m
                </div>
              </div>
            </div>

            <div>
              <div className="mb-1 flex justify-between text-[11px] font-mono-tech text-slate-400">
                <span>GEOFENCE UTILIZATION</span>
                <span>{geofencePct.toFixed(1)}%</span>
              </div>
              <div className="h-2 w-full overflow-hidden rounded bg-[#090d11] border border-[#212c3a]">
                <div
                  className={`h-full transition-all duration-150 ${geofenceBarColor}`}
                  style={{ width: `${geofencePct}%` }}
                />
              </div>
            </div>

            {/* Backend Validation Report Snapshot */}
            {backendValidation && (
              <div className="rounded border border-[#2a3748] bg-[#0b1016] p-2.5 text-[11px] font-mono-tech">
                <div className="flex items-center justify-between">
                  <span className="text-slate-400">BACKEND C99 REPORT</span>
                  <span
                    className={
                      backendValidation.valid
                        ? 'text-emerald-300 font-semibold'
                        : 'text-red-300 font-semibold'
                    }
                  >
                    {backendValidation.valid ? 'VALID' : 'INVALID'}
                  </span>
                </div>
                <div className="mt-1 flex items-center justify-between text-slate-400">
                  <span>FW Upload Supported:</span>
                  <span className="inline-flex items-center gap-1 text-amber-300">
                    <Lock className="h-3 w-3" />
                    {String(backendValidation.firmware_upload_supported)}
                  </span>
                </div>
                {backendValidation.issues.length > 0 && (
                  <div className="mt-1.5 space-y-0.5 border-t border-[#212c3a] pt-1.5 text-amber-200">
                    {backendValidation.issues.map((iss, idx) => (
                      <div key={idx}>
                        [{iss.severity}] {iss.code}: {iss.message}
                      </div>
                    ))}
                  </div>
                )}
              </div>
            )}
          </section>

          {/* Saved SQLite Missions */}
          <section className="gcs-panel p-4">
            <div className="mb-2 flex items-center justify-between border-b border-[#212c3a] pb-2">
              <span className="text-xs font-semibold tracking-wider text-slate-200 uppercase">
                SQLite Mission Store ({missions.length})
              </span>
              {stagedMission && (
                <span className="rounded border border-amber-500/40 bg-amber-950/40 px-1.5 py-0.5 text-[10px] font-mono-tech text-amber-300">
                  STAGED: {stagedMission.name}
                </span>
              )}
            </div>

            {missions.length === 0 ? (
              <p className="text-xs text-slate-500 font-mono-tech py-2">
                No persisted missions in SQLite yet. Save a draft above.
              </p>
            ) : (
              <div className="max-h-40 space-y-1.5 overflow-y-auto pr-1">
                {missions.map((m) => (
                  <div
                    key={m.mission_id}
                    className={`flex items-center justify-between rounded border px-2.5 py-1.5 text-xs ${
                      savedMission?.mission_id === m.mission_id
                        ? 'border-cyan-500/50 bg-cyan-950/25'
                        : 'border-[#212c3a] bg-[#0b1016]'
                    }`}
                  >
                    <div className="min-w-0">
                      <div className="truncate font-mono-tech text-slate-100">
                        {m.name}
                        {m.staged_for_preview && (
                          <span className="ml-2 rounded bg-amber-500/20 px-1 py-0.5 text-[10px] text-amber-300">
                            PREVIEW
                          </span>
                        )}
                      </div>
                      <div className="text-[10px] font-mono-tech text-slate-400">
                        {m.waypoint_count} WPs · {m.validation.total_distance_m.toFixed(1)}m ·{' '}
                        {m.validation.valid ? 'VALID' : 'INVALID'}
                      </div>
                    </div>
                    <button
                      type="button"
                      onClick={() => handleLoadExistingMission(m)}
                      className="ml-2 shrink-0 rounded border border-[#2a3748] bg-[#151e28] px-2 py-1 text-[11px] font-mono-tech text-cyan-300 hover:border-cyan-500/50"
                    >
                      Load
                    </button>
                  </div>
                ))}
              </div>
            )}
          </section>
        </div>
      </div>

      {/* Waypoint Editor Table */}
      <section className="gcs-panel overflow-hidden">
        <div className="flex items-center justify-between border-b border-[#212c3a] px-4 py-2.5">
          <h2 className="text-xs font-semibold tracking-wider text-slate-200 uppercase">
            Waypoint Parameters Table
          </h2>
          <span className="text-[11px] font-mono-tech text-slate-400">
            Bounds: Alt [1..120] m · Radius [0.5..20] m · Speed (0..5] m/s · Dwell [0..60000] ms
          </span>
        </div>

        {waypoints.length === 0 ? (
          <div className="px-4 py-8 text-center text-xs font-mono-tech text-slate-400">
            No waypoints in draft. Click the tactical map above, press &ldquo;Add WP&rdquo;, or
            load the 5-WP NIDAR template.
          </div>
        ) : (
          <div className="overflow-x-auto">
            <table className="w-full border-collapse text-left text-xs font-mono-tech">
              <thead>
                <tr className="border-b border-[#212c3a] bg-[#0b1016] text-[10px] text-slate-400 uppercase">
                  <th className="px-3 py-2">WP</th>
                  <th className="px-3 py-2">Home Offset</th>
                  <th className="px-3 py-2">Lat (°)</th>
                  <th className="px-3 py-2">Lon (°)</th>
                  <th className="px-3 py-2">Rel Alt (m)</th>
                  <th className="px-3 py-2">Radius (m)</th>
                  <th className="px-3 py-2">Speed (m/s)</th>
                  <th className="px-3 py-2">Dwell (ms)</th>
                  <th className="px-3 py-2 text-right">Order / Del</th>
                </tr>
              </thead>
              <tbody>
                {waypoints.map((wp, idx) => {
                  const wpErrors = draftErrors.filter((i) => i.waypoint_index === idx);
                  const wpWarnings = draftWarnings.filter((i) => i.waypoint_index === idx);
                  const offset = nedOffsetMeters(homeLat, homeLon, wp.lat_deg, wp.lon_deg);
                  const rowHighlight =
                    wpErrors.length > 0
                      ? 'bg-red-950/20'
                      : selectedWpIndex === idx
                        ? 'bg-cyan-950/20'
                        : '';

                  return (
                    <tr
                      key={`wp-row-${idx}`}
                      onClick={() => setSelectedWpIndex(idx)}
                      className={`border-b border-[#212c3a] hover:bg-[#151e28]/60 ${rowHighlight}`}
                    >
                      <td className="px-3 py-2">
                        <span
                          className={`inline-flex h-6 w-6 items-center justify-center rounded-full border text-xs font-bold ${
                            wpErrors.length > 0
                              ? 'border-red-500 text-red-300'
                              : selectedWpIndex === idx
                                ? 'border-amber-400 text-amber-300'
                                : 'border-cyan-500/60 text-cyan-300'
                          }`}
                        >
                          {idx + 1}
                        </span>
                      </td>

                      <td className="px-3 py-2 whitespace-nowrap text-slate-300">
                        {Number.isFinite(offset.distanceM) ? (
                          <div>
                            <span
                              className={
                                offset.distanceM > MISSION_LIMITS.MAX_GEOFENCE_M
                                  ? 'text-red-400 font-semibold'
                                  : ''
                              }
                            >
                              {offset.distanceM.toFixed(1)}m
                            </span>{' '}
                            <span className="text-slate-500">
                              {formatBearingDeg(offset.bearingDeg)}
                            </span>
                          </div>
                        ) : (
                          'N/A'
                        )}
                      </td>

                      <td className="px-2 py-1.5">
                        <input
                          type="number"
                          step="0.00001"
                          value={Number.isFinite(wp.lat_deg) ? wp.lat_deg : ''}
                          onChange={(e) =>
                            updateWaypointField(idx, 'lat_deg', e.target.value)
                          }
                          aria-label={`WP${idx + 1} Latitude`}
                          className="w-28 rounded border border-[#2a3748] bg-[#090d11] px-2 py-1 text-slate-100 focus:border-cyan-400 focus:outline-none"
                        />
                      </td>

                      <td className="px-2 py-1.5">
                        <input
                          type="number"
                          step="0.00001"
                          value={Number.isFinite(wp.lon_deg) ? wp.lon_deg : ''}
                          onChange={(e) =>
                            updateWaypointField(idx, 'lon_deg', e.target.value)
                          }
                          aria-label={`WP${idx + 1} Longitude`}
                          className="w-28 rounded border border-[#2a3748] bg-[#090d11] px-2 py-1 text-slate-100 focus:border-cyan-400 focus:outline-none"
                        />
                      </td>

                      <td className="px-2 py-1.5">
                        <input
                          type="number"
                          step="0.5"
                          value={Number.isFinite(wp.rel_alt_m) ? wp.rel_alt_m : ''}
                          onChange={(e) =>
                            updateWaypointField(idx, 'rel_alt_m', e.target.value)
                          }
                          aria-label={`WP${idx + 1} Altitude`}
                          className="w-20 rounded border border-[#2a3748] bg-[#090d11] px-2 py-1 text-slate-100 focus:border-cyan-400 focus:outline-none"
                        />
                      </td>

                      <td className="px-2 py-1.5">
                        <input
                          type="number"
                          step="0.5"
                          value={
                            Number.isFinite(wp.acceptance_radius_m)
                              ? wp.acceptance_radius_m
                              : ''
                          }
                          onChange={(e) =>
                            updateWaypointField(
                              idx,
                              'acceptance_radius_m',
                              e.target.value,
                            )
                          }
                          aria-label={`WP${idx + 1} Acceptance Radius`}
                          className="w-20 rounded border border-[#2a3748] bg-[#090d11] px-2 py-1 text-slate-100 focus:border-cyan-400 focus:outline-none"
                        />
                      </td>

                      <td className="px-2 py-1.5">
                        <input
                          type="number"
                          step="0.1"
                          value={
                            Number.isFinite(wp.max_speed_mps) ? wp.max_speed_mps : ''
                          }
                          onChange={(e) =>
                            updateWaypointField(idx, 'max_speed_mps', e.target.value)
                          }
                          aria-label={`WP${idx + 1} Max Speed`}
                          className="w-20 rounded border border-[#2a3748] bg-[#090d11] px-2 py-1 text-slate-100 focus:border-cyan-400 focus:outline-none"
                        />
                      </td>

                      <td className="px-2 py-1.5">
                        <div className="flex items-center gap-1.5">
                          <input
                            type="number"
                            step="500"
                            value={Number.isFinite(wp.dwell_ms) ? wp.dwell_ms : ''}
                            onChange={(e) =>
                              updateWaypointField(idx, 'dwell_ms', e.target.value)
                            }
                            aria-label={`WP${idx + 1} Dwell ms`}
                            className="w-24 rounded border border-[#2a3748] bg-[#090d11] px-2 py-1 text-slate-100 focus:border-cyan-400 focus:outline-none"
                          />
                          {wpWarnings.length > 0 && (
                            <span
                              title="Below 5000 ms NIDAR REQ-FM-05 advisory"
                              className="rounded border border-amber-500/40 bg-amber-950/60 px-1 py-0.5 text-[10px] text-amber-300"
                            >
                              &lt;5s
                            </span>
                          )}
                        </div>
                      </td>

                      <td className="px-3 py-1.5 text-right whitespace-nowrap">
                        <div className="inline-flex items-center gap-1">
                          <button
                            type="button"
                            disabled={idx === 0}
                            onClick={(e) => {
                              e.stopPropagation();
                              handleMoveWaypoint(idx, -1);
                            }}
                            className="rounded border border-[#2a3748] bg-[#151e28] p-1 text-slate-300 hover:text-cyan-300 disabled:opacity-30"
                            title="Move Up"
                            aria-label={`Move WP${idx + 1} Up`}
                          >
                            <ArrowUp className="h-3.5 w-3.5" />
                          </button>
                          <button
                            type="button"
                            disabled={idx === waypoints.length - 1}
                            onClick={(e) => {
                              e.stopPropagation();
                              handleMoveWaypoint(idx, 1);
                            }}
                            className="rounded border border-[#2a3748] bg-[#151e28] p-1 text-slate-300 hover:text-cyan-300 disabled:opacity-30"
                            title="Move Down"
                            aria-label={`Move WP${idx + 1} Down`}
                          >
                            <ArrowDown className="h-3.5 w-3.5" />
                          </button>
                          <button
                            type="button"
                            onClick={(e) => {
                              e.stopPropagation();
                              handleDeleteWaypoint(idx);
                            }}
                            className="rounded border border-red-500/30 bg-red-950/30 p-1 text-red-300 hover:bg-red-900/50"
                            title="Delete Waypoint"
                            aria-label={`Delete WP${idx + 1}`}
                          >
                            <Trash2 className="h-3.5 w-3.5" />
                          </button>
                        </div>
                      </td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          </div>
        )}
      </section>
    </div>
  );
};

export default MissionPlannerPage;

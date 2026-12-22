import React, {
  createContext,
  useCallback,
  useContext,
  useEffect,
  useMemo,
  useRef,
  useState,
} from 'react';
import type {
  ConnectionState,
  DiagnosticsResponse,
  EventRecord,
  MissionRecord,
  MissionTelemetry,
  ScreenId,
  SimulationPresetInfo,
  SimulationStatusResponse,
  TelemetryPayload,
  VehicleConfigResponse,
  WsEnvelope,
} from '../types/gcs';
import {
  ApiHttpError,
  apiGetDiagnostics,
  apiGetEvents,
  apiGetLatestTelemetry,
  apiGetMissions,
  apiGetPresets,
  apiGetSimStatus,
  apiGetTelemetryHistory,
  apiGetVehicleConfig,
} from '../services/api';
import { TelemetryWsClient, type WsConnectionState } from '../services/wsClient';
import type { UnitSystem } from '../utils/formatters';

const MAX_HISTORY_POINTS = 300;
const MAX_TRAIL_POINTS = 200;
const MAX_EVENT_ROWS = 300;
const DEFAULT_STALE_THRESHOLD_MS = 1500;

export interface GcsContextValue {
  telemetry: TelemetryPayload | null;
  history: TelemetryPayload[];
  trail: Array<[number, number]>;
  events: EventRecord[];
  missions: MissionRecord[];
  stagedMission: MissionRecord | null;
  simStatus: SimulationStatusResponse | null;
  presets: SimulationPresetInfo[];
  diagnostics: DiagnosticsResponse | null;
  vehicleConfig: VehicleConfigResponse | null;
  wsState: WsConnectionState;
  effectiveConnection: ConnectionState;
  lastPacketAgeMs: number | null;
  activeScreen: ScreenId;
  setActiveScreen: (screen: ScreenId) => void;
  units: UnitSystem;
  setUnits: (units: UnitSystem) => void;
  refreshMissions: () => Promise<void>;
  refreshDiagnostics: () => Promise<void>;
  refreshSimStatus: () => Promise<void>;
  refreshEvents: () => Promise<void>;
  apiError: string | null;
  setApiError: (message: string | null) => void;
  clearApiError: () => void;
}

const GcsContext = createContext<GcsContextValue | null>(null);

function formatErrorMessage(err: unknown): string {
  if (err instanceof ApiHttpError) {
    return `[${err.status} ${err.code}] ${err.detail}`;
  }
  if (err instanceof Error) {
    return err.message;
  }
  return String(err);
}

function coerceEventRecord(envelope: WsEnvelope): EventRecord {
  const d = envelope.data;
  const sevRaw = typeof d.severity === 'string' ? d.severity.toUpperCase() : '';
  const severity: EventRecord['severity'] =
    sevRaw === 'INFO' || sevRaw === 'WARN' || sevRaw === 'ERROR' || sevRaw === 'CRITICAL'
      ? sevRaw
      : envelope.type === 'alert'
        ? 'WARN'
        : 'INFO';

  const catRaw = typeof d.category === 'string' ? d.category.toUpperCase() : '';
  const category: EventRecord['category'] =
    catRaw === 'SYSTEM' ||
    catRaw === 'SAFETY' ||
    catRaw === 'SIMULATION' ||
    catRaw === 'MISSION' ||
    catRaw === 'COMMAND' ||
    catRaw === 'WEBSOCKET'
      ? catRaw
      : envelope.type === 'alert'
        ? 'SAFETY'
        : 'SYSTEM';

  const message =
    typeof d.message === 'string'
      ? d.message
      : typeof d.detail === 'string'
        ? d.detail
        : `${envelope.type} #${envelope.sequence}`;

  return {
    id: typeof d.id === 'number' ? d.id : null,
    timestamp_ms: typeof d.timestamp_ms === 'number' ? d.timestamp_ms : envelope.timestamp_ms,
    severity,
    category,
    message,
    details:
      d.details && typeof d.details === 'object' && !Array.isArray(d.details)
        ? (d.details as Record<string, unknown>)
        : d,
  };
}

function mergeEvents(incoming: EventRecord[], existing: EventRecord[]): EventRecord[] {
  const combined = [...incoming, ...existing];
  const seen = new Set<string>();
  const deduped: EventRecord[] = [];
  for (const ev of combined) {
    const key =
      ev.id !== null && ev.id !== undefined
        ? `id:${ev.id}`
        : `${ev.timestamp_ms}:${ev.severity}:${ev.category}:${ev.message}`;
    if (seen.has(key)) continue;
    seen.add(key);
    deduped.push(ev);
    if (deduped.length >= MAX_EVENT_ROWS) break;
  }
  return deduped;
}

function buildTrailFromHistory(packets: TelemetryPayload[]): Array<[number, number]> {
  const pts: Array<[number, number]> = [];
  for (const pkt of packets) {
    const lat = pkt.position?.lat_deg;
    const lon = pkt.position?.lon_deg;
    if (
      typeof lat === 'number' &&
      Number.isFinite(lat) &&
      typeof lon === 'number' &&
      Number.isFinite(lon)
    ) {
      const last = pts[pts.length - 1];
      if (!last || Math.abs(last[0] - lon) > 1e-8 || Math.abs(last[1] - lat) > 1e-8) {
        pts.push([lon, lat]);
      }
    }
  }
  return pts.slice(-MAX_TRAIL_POINTS);
}

export const GcsProvider: React.FC<{ children: React.ReactNode }> = ({ children }) => {
  const [telemetry, setTelemetry] = useState<TelemetryPayload | null>(null);
  const [history, setHistory] = useState<TelemetryPayload[]>([]);
  const [trail, setTrail] = useState<Array<[number, number]>>([]);
  const [events, setEvents] = useState<EventRecord[]>([]);
  const [missions, setMissions] = useState<MissionRecord[]>([]);
  const [simStatus, setSimStatus] = useState<SimulationStatusResponse | null>(null);
  const [presets, setPresets] = useState<SimulationPresetInfo[]>([]);
  const [diagnostics, setDiagnostics] = useState<DiagnosticsResponse | null>(null);
  const [vehicleConfig, setVehicleConfig] = useState<VehicleConfigResponse | null>(null);

  const [wsState, setWsState] = useState<WsConnectionState>('CONNECTING');
  const [nowMs, setNowMs] = useState<number>(() => Date.now());
  const [activeScreen, setActiveScreen] = useState<ScreenId>('overview');
  const [units, setUnits] = useState<UnitSystem>('METRIC');
  const [apiError, setApiError] = useState<string | null>(null);

  const prevSimTimeUsRef = useRef<number | null>(null);
  const staleThresholdOverrideRef = useRef<number | null>(null);

  const clearApiError = useCallback(() => {
    setApiError(null);
  }, []);

  const refreshMissions = useCallback(async () => {
    try {
      const list = await apiGetMissions();
      setMissions(list);
    } catch (err) {
      setApiError(formatErrorMessage(err));
    }
  }, []);

  const refreshDiagnostics = useCallback(async () => {
    try {
      const diag = await apiGetDiagnostics();
      setDiagnostics(diag);
    } catch (err) {
      setApiError(formatErrorMessage(err));
    }
  }, []);

  const refreshSimStatus = useCallback(async () => {
    try {
      const status = await apiGetSimStatus();
      setSimStatus(status);
    } catch (err) {
      setApiError(formatErrorMessage(err));
    }
  }, []);

  const refreshEvents = useCallback(async () => {
    try {
      const list = await apiGetEvents({ limit: 200 });
      setEvents((prev) => mergeEvents(list, prev).slice(0, MAX_EVENT_ROWS));
    } catch (err) {
      setApiError(formatErrorMessage(err));
    }
  }, []);

  // Initial REST hydration
  useEffect(() => {
    let active = true;

    async function hydrate() {
      const results = await Promise.allSettled([
        apiGetLatestTelemetry(),
        apiGetTelemetryHistory(MAX_HISTORY_POINTS),
        apiGetMissions(),
        apiGetSimStatus(),
        apiGetPresets(),
        apiGetEvents({ limit: 150 }),
        apiGetDiagnostics(),
        apiGetVehicleConfig(),
      ]);

      if (!active) return;

      const [
        latestRes,
        historyRes,
        missionsRes,
        simRes,
        presetsRes,
        eventsRes,
        diagRes,
        cfgRes,
      ] = results;

      if (historyRes.status === 'fulfilled' && historyRes.value.length > 0) {
        const boundedHistory = historyRes.value.slice(-MAX_HISTORY_POINTS);
        setHistory(boundedHistory);
        setTrail(buildTrailFromHistory(boundedHistory));
      }

      if (latestRes.status === 'fulfilled') {
        const latest = latestRes.value;
        setTelemetry(latest);
        prevSimTimeUsRef.current = latest.sim_time_us ?? null;
      }

      if (missionsRes.status === 'fulfilled') setMissions(missionsRes.value);
      if (simRes.status === 'fulfilled') setSimStatus(simRes.value);
      if (presetsRes.status === 'fulfilled') setPresets(presetsRes.value);
      if (eventsRes.status === 'fulfilled') {
        setEvents(eventsRes.value.slice(0, MAX_EVENT_ROWS));
      }
      if (diagRes.status === 'fulfilled') setDiagnostics(diagRes.value);
      if (cfgRes.status === 'fulfilled') setVehicleConfig(cfgRes.value);
    }

    void hydrate();

    return () => {
      active = false;
    };
  }, []);

  // WebSocket live stream
  useEffect(() => {
    const client = new TelemetryWsClient({
      onStateChange: (nextState) => {
        setWsState(nextState);
      },
      onReconnect: () => {
        void refreshSimStatus();
        void refreshMissions();
        void refreshEvents();
      },
      onMessage: (envelope) => {
        setNowMs(Date.now());

        switch (envelope.type) {
          case 'telemetry': {
            const packet = envelope.data as unknown as TelemetryPayload;
            if (!packet || typeof packet !== 'object' || !packet.position) return;

            const prevUs = prevSimTimeUsRef.current;
            const nextUs = packet.sim_time_us ?? null;
            const isSimReset =
              prevUs !== null && nextUs !== null && nextUs < prevUs;
            prevSimTimeUsRef.current = nextUs;

            setTelemetry(packet);

            setHistory((prev) => {
              const base = isSimReset ? [] : prev;
              const next = [...base, packet];
              return next.length > MAX_HISTORY_POINTS
                ? next.slice(next.length - MAX_HISTORY_POINTS)
                : next;
            });

            const lat = packet.position?.lat_deg;
            const lon = packet.position?.lon_deg;
            setTrail((prev) => {
              const base = isSimReset ? [] : prev;
              if (
                typeof lat !== 'number' ||
                !Number.isFinite(lat) ||
                typeof lon !== 'number' ||
                !Number.isFinite(lon)
              ) {
                return base;
              }
              const last = base[base.length - 1];
              if (
                last &&
                Math.abs(last[0] - lon) <= 1e-8 &&
                Math.abs(last[1] - lat) <= 1e-8
              ) {
                return base;
              }
              const next: Array<[number, number]> = [...base, [lon, lat]];
              return next.length > MAX_TRAIL_POINTS
                ? next.slice(next.length - MAX_TRAIL_POINTS)
                : next;
            });

            if (packet.simulation) {
              setSimStatus((prev) =>
                prev
                  ? {
                      ...prev,
                      status: packet.simulation.status,
                      preset: packet.simulation.scenario_name,
                      elapsed_sim_s: packet.simulation.elapsed_sim_s,
                      speed_multiplier: packet.simulation.speed_multiplier,
                      dll_loaded: packet.simulation.dll_loaded,
                      wind_ned_mps: packet.simulation.wind_ned_mps,
                    }
                  : prev
              );
            }
            break;
          }

          case 'vehicle_status': {
            const d = envelope.data;
            setTelemetry((prev) => {
              if (!prev) return prev;
              return {
                ...prev,
                timestamp_ms: envelope.timestamp_ms,
                connection_state:
                  d.connection_state === 'CONNECTED' ||
                  d.connection_state === 'STALE' ||
                  d.connection_state === 'DISCONNECTED'
                    ? d.connection_state
                    : prev.connection_state,
                data_source:
                  d.data_source === 'SIM_SIL' || d.data_source === 'UNAVAILABLE'
                    ? d.data_source
                    : prev.data_source,
                armed_state:
                  typeof d.armed_state === 'string' || d.armed_state === null
                    ? (d.armed_state as string | null)
                    : prev.armed_state,
                motors_allowed:
                  typeof d.motors_allowed === 'boolean' || d.motors_allowed === null
                    ? (d.motors_allowed as boolean | null)
                    : prev.motors_allowed,
                flight_mode:
                  typeof d.flight_mode === 'string' || d.flight_mode === null
                    ? (d.flight_mode as string | null)
                    : prev.flight_mode,
                setpoint_owner:
                  typeof d.setpoint_owner === 'string' || d.setpoint_owner === null
                    ? (d.setpoint_owner as string | null)
                    : prev.setpoint_owner,
                rtl_state:
                  typeof d.rtl_state === 'string' || d.rtl_state === null
                    ? (d.rtl_state as string | null)
                    : prev.rtl_state,
                land_state:
                  typeof d.land_state === 'string' || d.land_state === null
                    ? (d.land_state as string | null)
                    : prev.land_state,
                landed_confirmed:
                  typeof d.landed_confirmed === 'boolean' || d.landed_confirmed === null
                    ? (d.landed_confirmed as boolean | null)
                    : prev.landed_confirmed,
                failsafe:
                  d.failsafe && typeof d.failsafe === 'object'
                    ? (d.failsafe as TelemetryPayload['failsafe'])
                    : prev.failsafe,
              };
            });
            break;
          }

          case 'mission_status': {
            const d = envelope.data as unknown as Partial<MissionTelemetry>;
            setTelemetry((prev) => {
              if (!prev) return prev;
              return {
                ...prev,
                mission: {
                  ...prev.mission,
                  ...d,
                },
              };
            });
            void refreshMissions();
            break;
          }

          case 'simulation_status': {
            const d = envelope.data as unknown as Partial<SimulationStatusResponse>;
            setSimStatus((prev) => {
              if (
                typeof d.status === 'string' &&
                typeof d.dll_loaded === 'boolean' &&
                typeof d.elapsed_sim_s === 'number'
              ) {
                return d as SimulationStatusResponse;
              }
              return prev ? { ...prev, ...d } : prev;
            });
            if (d.status === 'STOPPED') {
              void apiGetLatestTelemetry()
                .then((pkt) => setTelemetry(pkt))
                .catch(() => undefined);
            }
            break;
          }

          case 'connection_status': {
            const threshold = envelope.data.stale_threshold_ms;
            if (typeof threshold === 'number' && Number.isFinite(threshold) && threshold > 0) {
              staleThresholdOverrideRef.current = threshold;
            }
            break;
          }

          case 'alert':
          case 'system_event': {
            const rec = coerceEventRecord(envelope);
            setEvents((prev) => mergeEvents([rec], prev));
            break;
          }
        }
      },
    });

    client.connect();
    return () => {
      client.disconnect();
    };
  }, [refreshEvents, refreshMissions, refreshSimStatus]);

  // 250ms staleness watchdog timer
  useEffect(() => {
    const timer = window.setInterval(() => {
      setNowMs(Date.now());
    }, 250);
    return () => window.clearInterval(timer);
  }, []);

  const lastPacketAgeMs = useMemo(() => {
    if (!telemetry || typeof telemetry.timestamp_ms !== 'number') return null;
    return Math.max(0, nowMs - telemetry.timestamp_ms);
  }, [nowMs, telemetry]);

  const effectiveConnection: ConnectionState = useMemo(() => {
    if (wsState !== 'OPEN') return 'DISCONNECTED';
    if (!telemetry || lastPacketAgeMs === null) return 'STALE';
    if (telemetry.connection_state === 'DISCONNECTED') return 'DISCONNECTED';
    if (telemetry.simulation?.status === 'PAUSED') return 'CONNECTED';
    const threshold =
      telemetry.stale_threshold_ms ||
      staleThresholdOverrideRef.current ||
      DEFAULT_STALE_THRESHOLD_MS;
    if (lastPacketAgeMs > threshold || telemetry.connection_state === 'STALE') {
      return 'STALE';
    }
    return 'CONNECTED';
  }, [lastPacketAgeMs, telemetry, wsState]);

  const stagedMission = useMemo<MissionRecord | null>(() => {
    const activeId = telemetry?.mission?.active_mission_id;
    if (activeId) {
      const byActive = missions.find((m) => m.mission_id === activeId);
      if (byActive) return byActive;
    }
    return missions.find((m) => m.staged_for_preview) ?? null;
  }, [missions, telemetry?.mission?.active_mission_id]);

  const value = useMemo<GcsContextValue>(
    () => ({
      telemetry,
      history,
      trail,
      events,
      missions,
      stagedMission,
      simStatus,
      presets,
      diagnostics,
      vehicleConfig,
      wsState,
      effectiveConnection,
      lastPacketAgeMs,
      activeScreen,
      setActiveScreen,
      units,
      setUnits,
      refreshMissions,
      refreshDiagnostics,
      refreshSimStatus,
      refreshEvents,
      apiError,
      setApiError,
      clearApiError,
    }),
    [
      telemetry,
      history,
      trail,
      events,
      missions,
      stagedMission,
      simStatus,
      presets,
      diagnostics,
      vehicleConfig,
      wsState,
      effectiveConnection,
      lastPacketAgeMs,
      activeScreen,
      units,
      refreshMissions,
      refreshDiagnostics,
      refreshSimStatus,
      refreshEvents,
      apiError,
      clearApiError,
    ]
  );

  return <GcsContext.Provider value={value}>{children}</GcsContext.Provider>;
};

export function useGcs(): GcsContextValue {
  const ctx = useContext(GcsContext);
  if (!ctx) {
    throw new Error('useGcs must be used within a GcsProvider');
  }
  return ctx;
}

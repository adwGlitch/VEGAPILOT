import type {
  DiagnosticsResponse,
  EventRecord,
  MissionRecord,
  MissionUploadResponse,
  MissionValidationReport,
  SimulationPresetInfo,
  SimulationStatusResponse,
  TelemetryPayload,
  VehicleConfigResponse,
  WaypointInput,
} from '../types/gcs';

const API_BASE = '/api/v1';

export interface HealthResponse {
  status: 'OK' | 'DEGRADED';
  app_name: string;
  app_version: string;
  schema_version: string;
  db_ok: boolean;
  autopilot_dll_available: boolean;
  m1_sil_dll_available: boolean;
  simulation_status: string;
  timestamp_ms: number;
}

export interface MissionCreateRequest {
  name: string;
  home_lat_deg?: number | null;
  home_lon_deg?: number | null;
  waypoints: WaypointInput[];
}

export type SimulationPresetId =
  | 'free_flight'
  | 'hover_and_step'
  | 'rtl_full'
  | 'rtl_headwind_gust'
  | 'rtl_gnss_outage'
  | 'landing_baro_sag'
  | 'estop_cut'
  | 'motor_degradation';

export interface SimulationStartRequest {
  preset?: SimulationPresetId;
  speed_multiplier?: number;
  wind_ned_mps?: number[] | null;
  noise_enabled?: boolean;
}

export type SimCommandName =
  | 'arm'
  | 'disarm'
  | 'mode'
  | 'setpoint_ned'
  | 'set_home'
  | 'rtl'
  | 'land'
  | 'emergency_stop'
  | 'clear_emergency_stop';

export interface SimulationCommandRequest {
  command: SimCommandName;
  mode_name?: 'MANUAL' | 'ALTITUDE_HOLD' | 'POSITION_HOLD' | null;
  force_emergency_disarm?: boolean;
  north_m?: number | null;
  east_m?: number | null;
  alt_m?: number | null;
  yaw_deg?: number;
}

export interface SimulationCommandResponse {
  command: string;
  accepted: boolean;
  fw_status_code: number;
  message: string;
}

export interface SimulationFaultRequest {
  wind_ned_mps?: number[] | null;
  imu_valid?: boolean | null;
  mag_valid?: boolean | null;
  baro_valid?: boolean | null;
  baro_bias_m?: number | null;
  gnss_valid?: boolean | null;
  gnss_jump_ned_m?: number[] | null;
  rc_link_ok?: boolean | null;
  batt_valid?: boolean | null;
  batt_soc?: number | null;
  batt_override_v?: number | null;
  clear_batt_override?: boolean;
  motor_index?: number | null;
  motor_eff_scale?: number | null;
  watchdog_tripped?: boolean | null;
}

export class ApiHttpError extends Error {
  readonly status: number;
  readonly code: string;
  readonly detail: string;
  readonly supported: boolean;
  readonly body?: unknown;

  constructor(
    status: number,
    detail: string,
    code = `HTTP_${status}`,
    supported = true,
    body?: unknown
  ) {
    super(detail);
    this.name = 'ApiHttpError';
    this.status = status;
    this.code = code;
    this.detail = detail;
    this.supported = supported;
    this.body = body;
    Object.setPrototypeOf(this, ApiHttpError.prototype);
  }
}

async function safeParseJson(res: Response): Promise<unknown> {
  const text = await res.text();
  if (!text) return null;
  try {
    return JSON.parse(text) as unknown;
  } catch {
    return text;
  }
}

function extractErrorFields(
  status: number,
  statusText: string,
  parsed: unknown
): { code: string; detail: string; supported: boolean } {
  let code = `HTTP_${status}`;
  let detail = statusText || `Request failed with status ${status}`;
  let supported = true;

  if (typeof parsed === 'string' && parsed.trim()) {
    return { code, detail: parsed.trim(), supported };
  }

  if (parsed && typeof parsed === 'object') {
    const obj = parsed as Record<string, unknown>;
    if (typeof obj.code === 'string' && obj.code) {
      code = obj.code;
    }
    if (typeof obj.supported === 'boolean') {
      supported = obj.supported;
    }
    if (typeof obj.detail === 'string' && obj.detail) {
      detail = obj.detail;
    } else if (obj.detail && typeof obj.detail === 'object' && !Array.isArray(obj.detail)) {
      const nested = obj.detail as Record<string, unknown>;
      if (typeof nested.code === 'string' && nested.code) code = nested.code;
      if (typeof nested.detail === 'string' && nested.detail) detail = nested.detail;
      if (typeof nested.supported === 'boolean') supported = nested.supported;
    } else if (Array.isArray(obj.detail)) {
      const msgs = obj.detail
        .map((item) => {
          if (item && typeof item === 'object') {
            const rec = item as Record<string, unknown>;
            const loc = Array.isArray(rec.loc) ? rec.loc.join('.') : '';
            const msg = typeof rec.msg === 'string' ? rec.msg : JSON.stringify(rec);
            return loc ? `${loc}: ${msg}` : msg;
          }
          return String(item);
        })
        .join('; ');
      if (msgs) detail = msgs;
    } else if (typeof obj.message === 'string' && obj.message) {
      detail = obj.message;
    }
  }

  return { code, detail, supported };
}

async function requestJson<T>(path: string, init?: RequestInit): Promise<T> {
  const headers = new Headers(init?.headers);
  if (init?.body !== undefined && !headers.has('Content-Type')) {
    headers.set('Content-Type', 'application/json');
  }

  const res = await fetch(`${API_BASE}${path}`, {
    ...init,
    headers,
  });

  const parsed = await safeParseJson(res);
  if (!res.ok) {
    const { code, detail, supported } = extractErrorFields(res.status, res.statusText, parsed);
    throw new ApiHttpError(res.status, detail, code, supported, parsed);
  }

  return parsed as T;
}

function unwrapList<T>(data: unknown, candidateKeys: string[]): T[] {
  if (Array.isArray(data)) {
    return data as T[];
  }
  if (data && typeof data === 'object') {
    const obj = data as Record<string, unknown>;
    for (const key of candidateKeys) {
      if (Array.isArray(obj[key])) {
        return obj[key] as T[];
      }
    }
  }
  return [];
}

export async function apiGetHealth(): Promise<HealthResponse> {
  return requestJson<HealthResponse>('/health');
}

export async function apiGetVehicleStatus(): Promise<TelemetryPayload> {
  return requestJson<TelemetryPayload>('/vehicle/status');
}

export async function apiGetLatestTelemetry(): Promise<TelemetryPayload> {
  return requestJson<TelemetryPayload>('/telemetry/latest');
}

export async function apiGetTelemetryHistory(limit = 200): Promise<TelemetryPayload[]> {
  const clamped = Math.max(1, Math.min(1200, Math.floor(limit)));
  const data = await requestJson<unknown>(`/telemetry/history?limit=${clamped}`);
  return unwrapList<TelemetryPayload>(data, ['items', 'history', 'packets', 'telemetry']);
}

export async function apiGetMissions(): Promise<MissionRecord[]> {
  const data = await requestJson<unknown>('/missions');
  return unwrapList<MissionRecord>(data, ['items', 'missions']);
}

export async function apiCreateMission(payload: MissionCreateRequest): Promise<MissionRecord> {
  return requestJson<MissionRecord>('/missions', {
    method: 'POST',
    body: JSON.stringify(payload),
  });
}

export async function apiGetMission(missionId: string): Promise<MissionRecord> {
  return requestJson<MissionRecord>(`/missions/${encodeURIComponent(missionId)}`);
}

export async function apiValidateMission(missionId: string): Promise<MissionValidationReport> {
  return requestJson<MissionValidationReport>(
    `/missions/${encodeURIComponent(missionId)}/validate`,
    { method: 'POST' }
  );
}

/**
 * Uploads/stages a mission preview. Per GCS capability contract, HTTP 501
 * indicates firmware mission upload is unsupported in the SIL ABI while
 * local GCS staging/validation succeeded; resolves cleanly with MissionUploadResponse.
 */
export async function apiUploadMission(missionId: string): Promise<MissionUploadResponse> {
  const res = await fetch(`${API_BASE}/missions/${encodeURIComponent(missionId)}/upload`, {
    method: 'POST',
  });
  const parsed = await safeParseJson(res);

  if (res.status === 501) {
    if (parsed && typeof parsed === 'object') {
      const obj = parsed as Record<string, unknown>;
      const source =
        obj.detail && typeof obj.detail === 'object' && !Array.isArray(obj.detail)
          ? (obj.detail as Record<string, unknown>)
          : obj;
      return {
        supported: typeof source.supported === 'boolean' ? source.supported : false,
        code:
          typeof source.code === 'string'
            ? source.code
            : 'UNSUPPORTED_FIRMWARE_CAPABILITY',
        detail:
          typeof source.detail === 'string'
            ? source.detail
            : 'Firmware mission upload is unsupported in current SIL C ABI.',
        mission_id:
          typeof source.mission_id === 'string' ? source.mission_id : missionId,
        gcs_validation_passed:
          typeof source.gcs_validation_passed === 'boolean'
            ? source.gcs_validation_passed
            : true,
        staged_for_preview:
          typeof source.staged_for_preview === 'boolean'
            ? source.staged_for_preview
            : true,
      };
    }

    return {
      supported: false,
      code: 'UNSUPPORTED_FIRMWARE_CAPABILITY',
      detail: 'Firmware mission upload is unsupported in current SIL C ABI.',
      mission_id: missionId,
      gcs_validation_passed: true,
      staged_for_preview: true,
    };
  }

  if (!res.ok) {
    const { code, detail, supported } = extractErrorFields(res.status, res.statusText, parsed);
    throw new ApiHttpError(res.status, detail, code, supported, parsed);
  }

  return parsed as MissionUploadResponse;
}

export async function apiStartSim(
  payload: SimulationStartRequest = {}
): Promise<SimulationStatusResponse> {
  return requestJson<SimulationStatusResponse>('/simulation/start', {
    method: 'POST',
    body: JSON.stringify(payload),
  });
}

export async function apiPauseSim(): Promise<SimulationStatusResponse> {
  return requestJson<SimulationStatusResponse>('/simulation/pause', {
    method: 'POST',
  });
}

export async function apiResumeSim(): Promise<SimulationStatusResponse> {
  return requestJson<SimulationStatusResponse>('/simulation/resume', {
    method: 'POST',
  });
}

export async function apiResetSim(): Promise<SimulationStatusResponse> {
  return requestJson<SimulationStatusResponse>('/simulation/reset', {
    method: 'POST',
  });
}

export async function apiStopSim(): Promise<SimulationStatusResponse> {
  return requestJson<SimulationStatusResponse>('/simulation/stop', {
    method: 'POST',
  });
}

export async function apiSendSimCommand(
  payload: SimulationCommandRequest
): Promise<SimulationCommandResponse> {
  return requestJson<SimulationCommandResponse>('/simulation/command', {
    method: 'POST',
    body: JSON.stringify(payload),
  });
}

export async function apiInjectFaults(
  payload: SimulationFaultRequest
): Promise<SimulationStatusResponse> {
  return requestJson<SimulationStatusResponse>('/simulation/faults', {
    method: 'POST',
    body: JSON.stringify(payload),
  });
}

export async function apiGetPresets(): Promise<SimulationPresetInfo[]> {
  const data = await requestJson<unknown>('/simulation/presets');
  return unwrapList<SimulationPresetInfo>(data, ['items', 'presets']);
}

export async function apiGetSimStatus(): Promise<SimulationStatusResponse> {
  return requestJson<SimulationStatusResponse>('/simulation/status');
}

export async function apiGetEvents(
  params?: { limit?: number; severity?: string; category?: string } | number
): Promise<EventRecord[]> {
  const search = new URLSearchParams();
  if (typeof params === 'number') {
    search.set('limit', String(Math.max(1, Math.min(1000, Math.floor(params)))));
  } else if (params) {
    if (params.limit !== undefined) {
      search.set('limit', String(Math.max(1, Math.min(1000, Math.floor(params.limit)))));
    }
    if (params.severity && params.severity !== 'ALL') {
      search.set('severity', params.severity);
    }
    if (params.category && params.category !== 'ALL') {
      search.set('category', params.category);
    }
  }
  const qs = search.toString();
  const data = await requestJson<unknown>(qs ? `/events?${qs}` : '/events');
  return unwrapList<EventRecord>(data, ['items', 'events']);
}

export async function apiGetDiagnostics(): Promise<DiagnosticsResponse> {
  return requestJson<DiagnosticsResponse>('/diagnostics');
}

export async function apiGetVehicleConfig(): Promise<VehicleConfigResponse> {
  return requestJson<VehicleConfigResponse>('/config/vehicle');
}

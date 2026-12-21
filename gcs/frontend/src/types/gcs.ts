export type ConnectionState = 'CONNECTED' | 'STALE' | 'DISCONNECTED';

export interface PositionTelemetry {
  lat_deg: number | null;
  lon_deg: number | null;
  relative_altitude_m: number | null;
  north_m: number | null;
  east_m: number | null;
  down_m: number | null;
}

export interface VelocityTelemetry {
  ground_speed_mps: number | null;
  vertical_speed_mps: number | null;
  north_mps: number | null;
  east_mps: number | null;
  down_mps: number | null;
}

export interface AttitudeTelemetry {
  roll_deg: number | null;
  pitch_deg: number | null;
  yaw_deg: number | null;
  valid: boolean | null;
}

export interface BatteryTelemetry {
  voltage_v: number | null;
  current_a: number | null;
  percentage: number | null;
  source: 'SIMULATED_PLANT' | 'UNAVAILABLE';
}

export interface GnssTelemetry {
  fix_type: number | null;
  satellites: number | null;
  hdop: number | null;
  nav_state: string | null;
  nav_healthy: boolean | null;
  source: 'SIMULATED_PLANT' | 'UNAVAILABLE';
}

export interface ActuatorsTelemetry {
  pwm_us: number[] | null;
  motor_norm: number[] | null;
  saturated: boolean | null;
}

export interface SensorChannelHealth {
  state: 'HEALTHY' | 'FAULT' | 'STALE' | 'UNAVAILABLE';
  valid: boolean | null;
  last_sample_us: number | null;
  detail: string | null;
}

export interface SensorHealthMatrix {
  imu: SensorChannelHealth;
  barometer: SensorChannelHealth;
  gnss: SensorChannelHealth;
  magnetometer: SensorChannelHealth;
  rc: SensorChannelHealth;
}

export interface CapabilitiesStatus {
  arm_supported: boolean;
  mode_supported: boolean;
  guided_setpoint_supported: boolean;
  rtl_supported: boolean;
  land_supported: boolean;
  mission_upload_supported: boolean;
}

export interface FailsafeTelemetry {
  flags_bitmask: number;
  latched_bitmask: number;
  active_labels: string[];
  latched_labels: string[];
  emergency_stop: boolean;
  capabilities: CapabilitiesStatus;
}

export interface MissionTelemetry {
  active_mission_id: string | null;
  state: 'EMPTY' | 'STAGED_GCS_PREVIEW' | 'UNAVAILABLE_IN_SIL_ABI';
  current_waypoint: number | null;
  waypoint_count: number | null;
  firmware_accepted: boolean;
  note: string;
}

export interface SimulationSummary {
  status: 'STOPPED' | 'RUNNING' | 'PAUSED' | 'ERROR';
  scenario_name: string | null;
  elapsed_sim_s: number;
  speed_multiplier: number;
  dll_loaded: boolean;
  wind_ned_mps: number[];
}

export interface TelemetryPayload {
  schema_version: string;
  timestamp_ms: number;
  sim_time_us: number | null;
  sequence: number;
  connection_state: ConnectionState;
  stale_threshold_ms: number;
  data_source: 'SIM_SIL' | 'UNAVAILABLE';
  armed_state: string | null;
  motors_allowed: boolean | null;
  flight_mode: string | null;
  setpoint_owner: string | null;
  rtl_state: string | null;
  land_state: string | null;
  landed_confirmed: boolean | null;
  home_position: PositionTelemetry | null;
  position: PositionTelemetry;
  velocity: VelocityTelemetry;
  attitude: AttitudeTelemetry;
  battery: BatteryTelemetry;
  gnss: GnssTelemetry;
  actuators: ActuatorsTelemetry;
  sensor_health: SensorHealthMatrix;
  failsafe: FailsafeTelemetry;
  mission: MissionTelemetry;
  simulation: SimulationSummary;
}

export type WsMessageType =
  | 'telemetry'
  | 'vehicle_status'
  | 'mission_status'
  | 'alert'
  | 'simulation_status'
  | 'connection_status'
  | 'system_event';

export interface WsEnvelope {
  schema_version: string;
  type: WsMessageType;
  timestamp_ms: number;
  sequence: number;
  data: Record<string, unknown>;
}

export interface EventRecord {
  id?: number | null;
  timestamp_ms: number;
  severity: 'INFO' | 'WARN' | 'ERROR' | 'CRITICAL';
  category: 'SYSTEM' | 'SAFETY' | 'SIMULATION' | 'MISSION' | 'COMMAND' | 'WEBSOCKET';
  message: string;
  details?: Record<string, unknown> | null;
}

export interface WaypointInput {
  seq: number;
  lat_deg: number;
  lon_deg: number;
  rel_alt_m: number;
  acceptance_radius_m: number;
  max_speed_mps: number;
  dwell_ms: number;
}

export interface MissionValidationIssue {
  waypoint_index: number | null;
  code: string;
  severity: 'ERROR' | 'WARNING';
  message: string;
}

export interface MissionValidationReport {
  mission_id: string;
  valid: boolean;
  firmware_upload_supported: boolean;
  geofence_radius_m: number;
  total_distance_m: number;
  issues: MissionValidationIssue[];
}

export interface MissionRecord {
  mission_id: string;
  name: string;
  home_lat_deg: number;
  home_lon_deg: number;
  waypoint_count: number;
  waypoints: WaypointInput[];
  validation: MissionValidationReport;
  staged_for_preview: boolean;
  created_at_ms: number;
  updated_at_ms: number;
}

export interface MissionUploadResponse {
  supported: boolean;
  code: string;
  detail: string;
  mission_id: string;
  gcs_validation_passed: boolean;
  staged_for_preview: boolean;
}

export interface SimulationPresetInfo {
  id: string;
  name: string;
  description: string;
  duration_s: number;
  events_count: number;
}

export interface SimulationStatusResponse {
  status: 'STOPPED' | 'RUNNING' | 'PAUSED' | 'ERROR';
  preset: string | null;
  elapsed_sim_s: number;
  speed_multiplier: number;
  dll_loaded: boolean;
  dll_path: string;
  wind_ned_mps: number[];
  faults: Record<string, unknown>;
  capabilities: CapabilitiesStatus;
  last_error: string | null;
}

export interface DiagnosticsResponse {
  app_version: string;
  schema_version: string;
  uptime_s: number;
  db_ok: boolean;
  db_path: string;
  autopilot_dll_available: boolean;
  autopilot_dll_path: string;
  m1_sil_dll_available: boolean;
  websocket_clients: number;
  telemetry_sequence: number;
  observed_telemetry_hz: number;
  history_buffer_count: number;
  history_buffer_capacity: number;
  simulation_status: string;
  stale_threshold_ms: number;
  hardware_mode: string;
}

export interface VehicleConfigResponse {
  vehicle_identity: Record<string, unknown>;
  mission_limits: Record<string, unknown>;
  safety_thresholds: Record<string, unknown>;
  sim_plant_params: Record<string, unknown>;
  unsupported_fields: string[];
}

export type ScreenId =
  | 'overview'
  | 'map'
  | 'telemetry'
  | 'mission-planner'
  | 'mission-monitor'
  | 'vehicle-config'
  | 'sim-lab'
  | 'sensor-health'
  | 'flight-modes'
  | 'events'
  | 'diagnostics'
  | 'settings';

/* eslint-disable */
// Auto-generated from FastAPI OpenAPI schema by scripts/generate_bff_types.py.

export interface ActionDeleteResponse {
  ok: boolean;
  name: string;
  kind: "json" | "bvh";
}

export interface ActionListResponse {
  actions: Record<string, unknown>[];
}

export interface ActionSaveRequest {
  name: string;
  text: string;
  overwrite?: boolean;
}

export interface ActionSaveResponse {
  ok: boolean;
  action: Record<string, unknown>;
}

export interface BenchActionRequest {
  payload?: Record<string, unknown>;
}

export interface BenchGravityGainRequest {
  gain: number;
}

export interface BenchUnitLogRequest {
  unit: string;
  lines?: number;
}

export interface DiagnosticsSnapshot {
  uptime_s: number;
  ros_connected: boolean;
  event_loop_lag_ms: number;
  ws_clients: number;
  active_controllers: number;
  ws_broadcast_hz: number;
  topics: Record<string, TopicHealth>;
}

export interface ExecuteConfigRequest {
  request: Record<string, unknown>;
  timeout_ms?: number;
  model?: string;
}

export interface HTTPValidationError {
  detail?: ValidationError[];
}

export interface HealthResponse {
  status?: string;
}

export interface JointTargetRequest {
  names: string[];
  positions: number[];
  velocities?: number[];
  efforts?: number[];
  stamp_ns?: number | null;
  frame_id?: string;
}

export interface LeaseAcquireRequest {
  client_id: string;
  label?: string;
  force?: boolean;
  pin?: string | null;
}

export interface LeaseAcquireResponse {
  lease: LeaseState;
  token: string;
  preempted_previous?: boolean;
}

export interface LeaseHeartbeatRequest {
  client_id: string;
  token: string;
}

export interface LeaseHeartbeatResponse {
  ok: boolean;
  lease: LeaseState;
  server_ts_ms: number;
}

export interface LeaseReleaseRequest {
  client_id: string;
  token: string;
}

export interface LeaseState {
  owner_id?: string | null;
  owner_label?: string | null;
  owner_source?: string | null;
  acquired_at_ms?: number | null;
  expires_at_ms?: number | null;
  active_controllers: number;
  connected_clients: number;
  pin_required?: boolean;
  epoch: number;
}

export interface ModelTransmissionsResponse {
  model?: string;
  driver_file?: string;
  mapping_kind?: string;
  hardware_ready?: boolean | null;
  hardware_block_reason?: string;
  groups?: Record<string, unknown>[];
  direct_joints?: Record<string, unknown>;
  policy_defaults?: Record<string, unknown>;
  disabled_groups?: string[];
  disabled_motor_ids?: number[];
  gravity_excluded_groups?: string[];
  gravity_excluded_motor_ids?: number[];
}

export interface ModelsResponse {
  models: string[];
}

export interface MotionBvhUploadRequest {
  name: string;
  text: string;
  overwrite?: boolean;
}

export interface MotionBvhUploadResponse {
  ok: boolean;
  action: Record<string, unknown>;
}

export interface MotionJobConvertRequest {
  mapping?: unknown;
  remember_mapping?: boolean;
}

export interface MotionJobCreateRequest {
  model?: string | null;
  retargeting?: string | null;
  review_mapping?: boolean;
  up_axis?: string | null;
  scale?: number | null;
  bvh_name?: string | null;
  bvh_text?: string | null;
  bvh_source?: string | null;
  urdf_name?: string | null;
  urdf_text?: string | null;
}

export interface MotionJobResponse {
  id: string;
  state: string;
  progress?: number;
  error?: string | null;
}

export interface MotionLibraryItem {
  name: string;
  state: "ready" | "queued" | "parsing" | "needs_mapping" | "failed";
  progress?: number;
  mapping_origin?: string;
  warnings?: string[];
  error?: string;
  frames?: number;
  duration_s?: number;
  nonconverged_solves?: number;
  direction_mean_deg?: number | null;
  orientation_mean_deg?: number | null;
  direction_max_deg?: number | null;
  orientation_max_deg?: number | null;
  collision_checked?: boolean;
  collision_ok?: boolean | null;
  collision_min_clearance_mm?: number | null;
  updated_at_ms?: number;
}

export interface MotionLibraryResponse {
  model?: string;
  enabled?: boolean;
  paused_reason?: string;
  json_version?: number;
  items?: MotionLibraryItem[];
}

export interface MotionLibraryRetryRequest {
  name?: string | null;
}

export interface MotionSourceStatusItem {
  name: string;
  saved?: boolean;
  error?: string | null;
}

export interface MotionSourcesResponse {
  sources: string[];
}

export interface MotionSourcesStatusRequest {
  model?: string | null;
  retargeting?: string | null;
  up_axis?: string | null;
  scale?: number | null;
  urdf_text?: string | null;
  urdf_name?: string | null;
  bvh_name?: string | null;
}

export interface MotionSourcesStatusResponse {
  sources: MotionSourceStatusItem[];
}

export interface MotionTrajectoryResponse {
  joint_names?: string[];
  frame_time?: number;
  positions?: number[][];
}

export interface MotorParamsResponse {
  model?: string;
  schema_version?: number;
  templates?: Record<string, unknown>;
  motors?: Record<string, unknown>[];
}

export interface MotorSpecsResponse {
  motor_types: Record<string, unknown>;
}

export interface NeckConfigResponse {
  model?: string;
  available?: boolean;
  joints?: string[];
  servos?: Record<string, unknown>[];
  servo_ids?: number[];
  joint_limits?: Record<string, number[]>;
  coupled_limits?: Record<string, unknown>;
  bus?: Record<string, unknown>;
  motion_limits?: Record<string, number>;
}

export interface NeckJointTargetRequest {
  names: string[];
  positions: number[];
  frame_id?: string;
}

export interface NeckPublishResponse {
  ok: boolean;
  published: boolean;
}

export interface NeckServiceRequest {
  session_id?: number;
  op: number;
  servo_id?: number;
  axis_mask?: number;
  mode?: number;
  flags?: number;
  value?: number;
  raw_value?: number;
  reg_address?: number;
  reg_length?: number;
  timeout_s?: number;
}

export interface NeckStateResponse {
  available?: boolean;
  age_ms?: number | null;
  data?: Record<string, unknown> | null;
}

export interface NeckStatusResponse {
  available?: boolean;
  age_ms?: number | null;
  data?: Record<string, unknown> | null;
}

export interface NodeParametersRequest {
  node: "/bench_manager" | "/workbench_control" | "/firmware_topic_bridge" | "/host_control/gravity_controller";
  parameters: Record<string, unknown>[];
}

export interface PlaybackActionItem {
  name: string;
  kind: string;
  ready: boolean;
  cached: boolean;
  target_count?: number;
  point_count?: number;
  duration_ms?: number;
  error?: string;
}

export interface PlaybackActionsResponse {
  ok: boolean;
  model?: string;
  actions?: PlaybackActionItem[];
  error_message?: string;
}

export interface PlaybackCancelRequest {
  run_id?: string;
  reason?: string;
}

export interface PlaybackCancelResponse {
  accepted: boolean;
  run_id?: string;
  error_code?: string;
  error_message?: string;
}

export interface PlaybackReturnToZeroRequest {
  model?: string;
  regions?: string[];
  joint_names?: string[];
  preempt?: boolean;
  confirm_unprotected?: boolean;
}

export interface PlaybackStartRequest {
  action_name: string;
  model?: string;
  speed?: number;
  loop?: boolean;
  return_to_zero?: boolean;
  regions?: string[];
  preempt?: boolean;
  confirm_unprotected?: boolean;
}

export interface PlaybackStartResponse {
  accepted: boolean;
  run_id: string;
  status: Record<string, unknown>;
}

export interface PlaybackStatusResponse {
  available: boolean;
  age_ms?: number | null;
  data?: Record<string, unknown> | null;
}

export interface PublishAck {
  accepted: boolean;
  published: boolean;
  topic: string;
  timestamp_ms: number;
}

export interface RuntimeConfig {
  control_mode: "bench" | "readonly";
  robot_model?: string;
  transport?: "bff";
  pin_required?: boolean;
}

export interface ServiceCallResponse {
  ok: boolean;
  service: string;
  result: Record<string, unknown>;
}

export interface StopRequest {
  reason?: string;
  client_id?: string | null;
}

export interface StopResponse {
  accepted: boolean;
  published: boolean;
  reason: string;
  timestamp_ms: number;
}

export interface SubmitPolicyRequest {
  session_id: number;
  source_time_ns?: number;
  targets: Record<string, unknown>[];
  update_only?: boolean;
  expected_stop_generation?: number | null;
  expected_stop_policy_id?: number | null;
}

export interface TopicHealth {
  topic: string;
  channel: string;
  rx_count: number;
  rx_hz: number;
  age_ms?: number | null;
}

export interface TrajectoryPoint {
  positions: number[];
  velocities?: number[];
  accelerations?: number[];
  effort?: number[];
  time_from_start_ms?: number;
  time_from_start_ns?: number | null;
}

export interface TrajectoryRequest {
  joint_names: string[];
  points: TrajectoryPoint[];
  stamp_ns?: number | null;
  frame_id?: string;
}

export interface ValidationError {
  loc: (string | number)[];
  msg: string;
  type: string;
  input?: unknown;
  ctx?: Record<string, unknown>;
}

export interface VdmocapImportRequest {
  model?: string | null;
  name?: string | null;
  capture?: Record<string, unknown> | null;
}

export interface VdmocapImportResponse {
  state?: string;
  name?: string;
  model?: string;
  job_id?: string | null;
  matched_targets?: number;
  joint_count?: number;
  preview_only?: boolean;
  result_cached?: boolean;
}

export interface VdmocapLiveRequest {
  model?: string | null;
  viewer?: string | null;
  ip?: string | null;
  port?: number | string | null;
}

export interface BffEndpoints {
  "GET /api/actions": { request: never; response: ActionListResponse };
  "POST /api/actions": { request: ActionSaveRequest; response: ActionSaveResponse };
  "DELETE /api/actions/{name}": { request: never; response: ActionDeleteResponse };
  "GET /api/actions/{name}": { request: never; response: unknown };
  "GET /api/bench/agent-status": { request: never; response: ServiceCallResponse };
  "POST /api/bench/agent/start": { request: BenchActionRequest; response: ServiceCallResponse };
  "POST /api/bench/agent/stop": { request: never; response: ServiceCallResponse };
  "POST /api/bench/gravity/gain": { request: BenchGravityGainRequest; response: ServiceCallResponse };
  "POST /api/bench/gravity/start": { request: BenchActionRequest; response: ServiceCallResponse };
  "POST /api/bench/gravity/stop": { request: never; response: ServiceCallResponse };
  "POST /api/bench/motor-backend/command": { request: BenchActionRequest; response: ServiceCallResponse };
  "POST /api/bench/motor-backend/start": { request: BenchActionRequest; response: ServiceCallResponse };
  "POST /api/bench/motor-backend/stop": { request: never; response: ServiceCallResponse };
  "GET /api/bench/options": { request: never; response: ServiceCallResponse };
  "POST /api/bench/simulation/start": { request: BenchActionRequest; response: ServiceCallResponse };
  "POST /api/bench/simulation/stop": { request: never; response: ServiceCallResponse };
  "POST /api/bench/unit-log": { request: BenchUnitLogRequest; response: ServiceCallResponse };
  "POST /api/control/joint-target": { request: JointTargetRequest; response: PublishAck };
  "GET /api/control/lease": { request: never; response: LeaseState };
  "POST /api/control/lease/acquire": { request: LeaseAcquireRequest; response: LeaseAcquireResponse };
  "POST /api/control/lease/heartbeat": { request: LeaseHeartbeatRequest; response: LeaseHeartbeatResponse };
  "POST /api/control/lease/release": { request: LeaseReleaseRequest; response: LeaseState };
  "POST /api/control/parameters": { request: NodeParametersRequest; response: ServiceCallResponse };
  "POST /api/control/stop": { request: StopRequest; response: StopResponse };
  "POST /api/control/trajectory": { request: TrajectoryRequest; response: PublishAck };
  "GET /api/diagnostics": { request: never; response: DiagnosticsSnapshot };
  "GET /api/health": { request: never; response: HealthResponse };
  "GET /api/model-transmissions": { request: never; response: ModelTransmissionsResponse };
  "GET /api/models": { request: never; response: ModelsResponse };
  "POST /api/motion/imports/vdmocap": { request: VdmocapImportRequest; response: VdmocapImportResponse };
  "POST /api/motion/jobs": { request: MotionJobCreateRequest; response: MotionJobResponse };
  "GET /api/motion/jobs/{job_id}": { request: never; response: MotionJobResponse };
  "POST /api/motion/jobs/{job_id}/convert": { request: MotionJobConvertRequest; response: MotionJobResponse };
  "GET /api/motion/jobs/{job_id}/trajectory": { request: never; response: MotionTrajectoryResponse };
  "GET /api/motion/jobs/{job_id}/{artifact}": { request: never; response: unknown };
  "GET /api/motion/library": { request: never; response: MotionLibraryResponse };
  "POST /api/motion/library/retry": { request: MotionLibraryRetryRequest; response: MotionLibraryResponse };
  "POST /api/motion/library/upload": { request: MotionBvhUploadRequest; response: MotionBvhUploadResponse };
  "POST /api/motion/live/vdmocap": { request: VdmocapLiveRequest; response: unknown };
  "GET /api/motion/sources": { request: never; response: MotionSourcesResponse };
  "POST /api/motion/sources/status": { request: MotionSourcesStatusRequest; response: MotionSourcesStatusResponse };
  "GET /api/motor-params": { request: never; response: MotorParamsResponse };
  "GET /api/motor-specs": { request: never; response: MotorSpecsResponse };
  "POST /api/motor/config": { request: ExecuteConfigRequest; response: ServiceCallResponse };
  "GET /api/motor/device-info": { request: never; response: ServiceCallResponse };
  "POST /api/motor/policy": { request: SubmitPolicyRequest; response: ServiceCallResponse };
  "POST /api/neck/center-raw": { request: never; response: NeckPublishResponse };
  "GET /api/neck/config": { request: never; response: NeckConfigResponse };
  "POST /api/neck/joint-target": { request: NeckJointTargetRequest; response: NeckPublishResponse };
  "POST /api/neck/service": { request: NeckServiceRequest; response: ServiceCallResponse };
  "GET /api/neck/state": { request: never; response: NeckStateResponse };
  "GET /api/neck/status": { request: never; response: NeckStatusResponse };
  "POST /api/neck/stop": { request: never; response: NeckPublishResponse };
  "GET /api/playback/actions": { request: never; response: PlaybackActionsResponse };
  "POST /api/playback/cancel": { request: PlaybackCancelRequest; response: PlaybackCancelResponse };
  "POST /api/playback/return-to-standard": { request: PlaybackReturnToZeroRequest; response: PlaybackStartResponse };
  "POST /api/playback/return-to-zero": { request: PlaybackReturnToZeroRequest; response: PlaybackStartResponse };
  "POST /api/playback/start": { request: PlaybackStartRequest; response: PlaybackStartResponse };
  "GET /api/playback/status": { request: never; response: PlaybackStatusResponse };
  "GET /api/runtime": { request: never; response: RuntimeConfig };
  "POST /api/sim/joint-target": { request: JointTargetRequest; response: PublishAck };
}

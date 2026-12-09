"""Pydantic v2 domain schemas for the single-port FastAPI + rclpy BFF."""
from __future__ import annotations

import math
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, StrictBool, field_validator, model_validator

_MAX_DURATION_SEC = 2_147_483_647
_MAX_DURATION_NS = _MAX_DURATION_SEC * 1_000_000_000 + 999_999_999
_MAX_DURATION_MS = _MAX_DURATION_SEC * 1_000 + 999


def _ensure_finite_floats(values: list[float], field_name: str) -> list[float]:
    for idx, val in enumerate(values):
        if not math.isfinite(val):
            raise ValueError(f'{field_name}[{idx}] must be a finite number')
    return values


class RuntimeConfig(BaseModel):
    """Workbench runtime mode and initial model configuration."""

    control_mode: Literal['bench', 'readonly']
    robot_model: str = ''
    transport: Literal['bff'] = 'bff'
    pin_required: bool = False


class LeaseState(BaseModel):
    """Current single-controller lease state."""

    owner_id: str | None = None
    owner_label: str | None = None
    acquired_at_ms: int | None = None
    expires_at_ms: int | None = None
    active_controllers: int = Field(ge=0, le=1)
    connected_clients: int = Field(ge=0)
    pin_required: bool = False
    epoch: int = Field(ge=0)


class LeaseAcquireRequest(BaseModel):
    """Request body to acquire or force-takeover the single control lease."""

    client_id: str = Field(min_length=1, max_length=64)
    label: str = Field(default='', max_length=64)
    force: bool = False
    pin: str | None = None


class LeaseAcquireResponse(BaseModel):
    """Response returned when a client acquires the control lease."""

    lease: LeaseState
    token: str
    preempted_previous: bool = False


class LeaseReleaseRequest(BaseModel):
    """Request body to release an active control lease."""

    client_id: str = Field(min_length=1, max_length=64)
    token: str = Field(min_length=1)


class StopRequest(BaseModel):
    """Request body for operator soft-stop (open to all connected clients)."""

    reason: str = Field(default='operator_stop', max_length=128)
    client_id: str | None = None


class StopResponse(BaseModel):
    """Result of publishing a soft-stop intent to ROS 2."""

    accepted: bool
    published: bool
    reason: str
    timestamp_ms: int


class JointTargetRequest(BaseModel):
    """Joint follow target published to /control/joint_target or /robot_sim/joint_position_target."""

    names: list[str]
    positions: list[float]
    velocities: list[float] = Field(default_factory=list)
    efforts: list[float] = Field(default_factory=list)
    stamp_ns: int | None = None
    frame_id: str = ''

    @field_validator('positions', 'velocities', 'efforts')
    @classmethod
    def _validate_finite(cls, value: list[float], info: Any) -> list[float]:
        return _ensure_finite_floats(value, info.field_name)

    @model_validator(mode='after')
    def _validate_lengths(self) -> JointTargetRequest:
        n = len(self.names)
        if len(self.positions) != n:
            raise ValueError('positions length must match names length')
        if self.velocities and len(self.velocities) != n:
            raise ValueError('velocities must be empty or match names length')
        if self.efforts and len(self.efforts) != n:
            raise ValueError('efforts must be empty or match names length')
        return self


class TrajectoryPoint(BaseModel):
    """Single trajectory waypoint."""

    positions: list[float]
    velocities: list[float] = Field(default_factory=list)
    accelerations: list[float] = Field(default_factory=list)
    effort: list[float] = Field(default_factory=list)
    time_from_start_ms: int = Field(default=0, ge=0, le=_MAX_DURATION_MS)
    time_from_start_ns: int | None = Field(default=None, ge=0, le=_MAX_DURATION_NS)

    @field_validator('positions', 'velocities', 'accelerations', 'effort')
    @classmethod
    def _validate_finite(cls, value: list[float], info: Any) -> list[float]:
        return _ensure_finite_floats(value, info.field_name)


class TrajectoryRequest(BaseModel):
    """Joint trajectory published to /control/trajectory."""

    joint_names: list[str]
    points: list[TrajectoryPoint]
    stamp_ns: int | None = None
    frame_id: str = ''

    @model_validator(mode='after')
    def _validate_points(self) -> TrajectoryRequest:
        n = len(self.joint_names)
        for idx, pt in enumerate(self.points):
            if len(pt.positions) != n:
                raise ValueError(f'points[{idx}].positions length must match joint_names length')
            for attr in ('velocities', 'accelerations', 'effort'):
                arr = getattr(pt, attr)
                if arr and len(arr) != n:
                    raise ValueError(
                        f'points[{idx}].{attr} must be empty or match joint_names length'
                    )
        return self


class PublishAck(BaseModel):
    """Acknowledgement for a published domain command."""

    accepted: bool
    published: bool
    topic: str
    timestamp_ms: int


class SubmitPolicyRequest(BaseModel):
    """Domain payload for /motor/submit_policy."""

    session_id: int = Field(ge=0)
    source_time_ns: int = Field(default=0, ge=0)
    targets: list[dict[str, Any]]


class ExecuteConfigRequest(BaseModel):
    """Domain payload for /motor/execute_config."""

    request: dict[str, Any]
    timeout_ms: int = Field(default=10000, ge=500, le=60000)
    model: str = Field(default='', max_length=128)


class ServiceCallResponse(BaseModel):
    """Response wrapper for domainized ROS service calls."""

    ok: bool
    service: str
    result: dict[str, Any]


class NeckServiceRequest(BaseModel):
    """Domain payload for /neck/service (firmware_msgs/srv/NeckServoControl)."""

    session_id: int = Field(default=0, ge=0)
    op: int = Field(ge=1, le=11)
    servo_id: int = Field(default=0, ge=0, le=8)
    axis_mask: int = Field(default=0, ge=0, le=255)
    mode: int = Field(default=0, ge=0, le=1)
    flags: int = Field(default=0, ge=0, le=7)
    value: int = Field(default=0, ge=-4095, le=4095)
    raw_value: int = Field(default=0, ge=0, le=65535)
    reg_address: int = Field(default=0, ge=0, le=255)
    reg_length: int = Field(default=0, ge=0, le=15)
    timeout_s: float = Field(default=8.0, ge=0.5, le=15.0)


class NeckStateResponse(BaseModel):
    """Latest /neck/state snapshot cached by the BFF ROS gateway."""

    available: bool = False
    age_ms: float | None = None
    data: dict[str, Any] | None = None


class BenchActionRequest(BaseModel):
    """Generic payload for bench lifecycle actions."""

    payload: dict[str, Any] = Field(default_factory=dict)


class BenchUnitLogRequest(BaseModel):
    """Request body for reading systemd unit logs via bench_manager."""

    unit: str = Field(min_length=1, max_length=128)
    lines: int = Field(default=80, ge=1, le=2000)


class BenchGravityGainRequest(BaseModel):
    """Request body to set gravity feedforward gain."""

    gain: float

    @field_validator('gain')
    @classmethod
    def _validate_gain_finite(cls, value: float) -> float:
        if not math.isfinite(value):
            raise ValueError('gain must be a finite number')
        return value


class NodeParametersRequest(BaseModel):
    """Atomic parameter update against an allowlisted ROS 2 node."""

    node: Literal['/bench_manager', '/workbench_control', '/firmware_topic_bridge', '/host_control/gravity_controller']
    parameters: list[dict[str, Any]]


class ActionSaveRequest(BaseModel):
    """Request body to save an action JSON file."""

    name: str = Field(min_length=1, max_length=128)
    text: str
    overwrite: bool = False


class ActionSaveResponse(BaseModel):
    """Saved action library entry."""

    ok: bool
    action: dict[str, Any]


class TopicHealth(BaseModel):
    """Live per-topic health metrics."""

    topic: str
    channel: str
    rx_count: int = Field(ge=0)
    rx_hz: float = Field(ge=0.0)
    age_ms: float | None = None


class DiagnosticsSnapshot(BaseModel):
    """Runtime health and throughput diagnostics for the BFF gateway."""

    uptime_s: float
    ros_connected: bool
    event_loop_lag_ms: float
    ws_clients: int
    active_controllers: int
    ws_broadcast_hz: float
    topics: dict[str, TopicHealth]


class HealthResponse(BaseModel):
    """Liveness response for /api/health."""

    status: str = 'ok'


class ModelsResponse(BaseModel):
    """Available robot model names."""

    models: list[str]


class MotorSpecsResponse(BaseModel):
    """Motor library specification dictionary."""

    motor_types: dict[str, Any]


class MotorParamsResponse(BaseModel):
    """Per-model motor parameters loaded from YAML/URDF."""

    model_config = ConfigDict(extra='allow')

    model: str = ''
    schema_version: int = 1
    templates: dict[str, Any] = Field(default_factory=dict)
    motors: list[dict[str, Any]] = Field(default_factory=list)


class ModelTransmissionsResponse(BaseModel):
    """Per-model transmission groups and direct joint mappings."""

    model_config = ConfigDict(extra='allow')

    model: str = ''
    driver_file: str = ''
    mapping_kind: str = ''
    hardware_ready: bool | None = None
    hardware_block_reason: str = ''
    groups: list[dict[str, Any]] = Field(default_factory=list)
    direct_joints: dict[str, Any] = Field(default_factory=dict)
    policy_defaults: dict[str, Any] = Field(default_factory=dict)
    disabled_groups: list[str] = Field(default_factory=list)
    disabled_motor_ids: list[int] = Field(default_factory=list)
    gravity_excluded_groups: list[str] = Field(default_factory=list)
    gravity_excluded_motor_ids: list[int] = Field(default_factory=list)
    neck_motor_ids: list[int] = Field(default_factory=list)
    neck_servo_map: dict[str, int] = Field(default_factory=dict)

    @field_validator('direct_joints', 'policy_defaults', 'neck_servo_map', mode='before')
    @classmethod
    def _stringify_motor_id_keys(cls, value: Any) -> Any:
        if isinstance(value, dict):
            return {str(k): v for k, v in value.items()}
        return value


class ActionListResponse(BaseModel):
    """Saved action library entries."""

    actions: list[dict[str, Any]]


class MotionSourcesResponse(BaseModel):
    """List of BVH source files available in the action library."""

    sources: list[str]


class MotionSourcesStatusRequest(BaseModel):
    """Request body for checking saved retargeting mappings per BVH source."""

    model_config = ConfigDict(extra='allow')

    model: str | None = None
    retargeting: str | None = None
    up_axis: str | None = None
    scale: float | None = None
    urdf_text: str | None = None
    urdf_name: str | None = None
    bvh_name: str | None = None


class MotionSourceStatusItem(BaseModel):
    """Mapping status for a single BVH library source."""

    model_config = ConfigDict(extra='allow')

    name: str
    saved: bool = False
    error: str | None = None


class MotionSourcesStatusResponse(BaseModel):
    """Batch mapping status for BVH library sources."""

    sources: list[MotionSourceStatusItem]


class MotionJobCreateRequest(BaseModel):
    """Request body to create a BVH motion retargeting job."""

    model_config = ConfigDict(extra='allow')

    model: str | None = None
    retargeting: str | None = None
    review_mapping: bool = False
    up_axis: str | None = None
    scale: float | None = None
    bvh_name: str | None = None
    bvh_text: str | None = None
    bvh_source: str | None = None
    urdf_name: str | None = None
    urdf_text: str | None = None


class MotionJobConvertRequest(BaseModel):
    """Request body to start conversion on a created motion job."""

    model_config = ConfigDict(extra='allow')

    mapping: Any = None
    remember_mapping: StrictBool = False


class MotionJobResponse(BaseModel):
    """Motion retargeting job status and metadata."""

    model_config = ConfigDict(extra='allow')

    id: str
    state: str
    progress: int | float = 0
    error: str | None = None


class MotionTrajectoryResponse(BaseModel):
    """Converted joint trajectory for playback."""

    model_config = ConfigDict(extra='allow')

    joint_names: list[str] = Field(default_factory=list)
    frame_time: float = 0.0
    positions: list[list[float]] = Field(default_factory=list)


class VdmocapImportRequest(BaseModel):
    """Request body for importing a VDMocap capture."""

    model_config = ConfigDict(extra='allow')

    model: str | None = None
    name: str | None = None
    capture: dict[str, Any] | None = None


class VdmocapImportResponse(BaseModel):
    """Result of importing a VDMocap capture."""

    model_config = ConfigDict(extra='allow')

    state: str = 'done'
    name: str = ''
    model: str = ''
    job_id: str | None = None
    matched_targets: int = 0
    joint_count: int = 0
    preview_only: bool = False
    result_cached: bool = False


class VdmocapLiveRequest(BaseModel):
    """Request body to open a live VDMocap NDJSON stream."""

    model_config = ConfigDict(extra='allow')

    model: str | None = None
    viewer: str | None = None
    ip: str | None = None
    port: int | str | None = None

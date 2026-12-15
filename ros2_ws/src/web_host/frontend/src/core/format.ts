// 话题、协议枚举与显示格式。

export interface TopicSpec {
  name: string;
  type: string;
}

export const TOPICS: Record<string, TopicSpec> = {
  state: { name: '/motor/state', type: 'firmware_msgs/msg/MotorSystemState' },
  motion: { name: '/motor/motion', type: 'firmware_msgs/msg/MotorMotionStateArray' },
  events: { name: '/motor/events', type: 'firmware_msgs/msg/MotorEvent' },
  imu: { name: '/imu/data', type: 'sensor_msgs/msg/Imu' },
  temp: { name: '/imu/temp_raw', type: 'sensor_msgs/msg/Temperature' },
  // 低频输入由客户端映射到 ros2_control；周期命令只由 controller_manager 产生。
  trajectory: {
    name: '/control/trajectory',
    type: 'trajectory_msgs/msg/JointTrajectory',
  },
  commandStatus: { name: '/control/status', type: 'std_msgs/msg/String' },
  stop: { name: '/control/stop', type: 'std_msgs/msg/Empty' },
  // 关节侧实测构型；显示和控制都检查其新鲜度。
  jointStates: { name: '/joint_states', type: 'sensor_msgs/msg/JointState' },
  jointTarget: { name: '/control/joint_target', type: 'sensor_msgs/msg/JointState' },
  neckJointTarget: { name: '/neck/joint_target', type: 'sensor_msgs/msg/JointState' },
  neckStop: { name: '/neck/stop', type: 'std_msgs/msg/Empty' },
  simJointTarget: { name: '/robot_sim/joint_position_target', type: 'sensor_msgs/msg/JointState' },
  simPositionStatus: { name: '/robot_sim/position_status', type: 'std_msgs/msg/String' },
  robotTransmissionStatus: { name: '/robot_transmission/status', type: 'std_msgs/msg/String' },
  // TF（关节侧）：robot_state_publisher 发；页面只读，用来与电机流对照。
  tf: { name: '/tf', type: 'tf2_msgs/msg/TFMessage' },
  tfStatic: { name: '/tf_static', type: 'tf2_msgs/msg/TFMessage' },
  // 台架状态（bench_manager 节点，1 Hz + 命令后立即发）：仿真 / Agent / 电机
  // 后端 / 重力前馈四段快照的 JSON 字符串。
  bench: { name: '/bench/status', type: 'std_msgs/msg/String' },
};

export function headerStampNs(message: any): number {
  const stamp = message?.header?.stamp;
  if (!stamp || !Number.isFinite(Number(stamp.sec)) || !Number.isFinite(Number(stamp.nanosec))) return 0;
  return Number(stamp.sec) * 1e9 + Number(stamp.nanosec);
}

export function nsToHeader(ns: number) {
  const safe = Number.isFinite(Number(ns)) && Number(ns) > 0 ? Math.floor(Number(ns)) : 0;
  return { stamp: { sec: Math.floor(safe / 1e9), nanosec: safe % 1e9 }, frame_id: '' };
}

export const LIFECYCLE = [
  'ABSENT', 'DISCOVERED', 'IDENTIFYING', 'READY_DISABLED',
  'ACTIVE', 'SAFE_STOP', 'FAULT', 'CONFIG_CONFLICT', 'OFFLINE',
];
export const EVENT_NAMES = [
  'DISCOVERED', 'PROFILE_BOUND', 'PROFILE_REJECTED', 'READY',
  'ACTIVE', 'SOFT_STOP', 'DISABLE', 'FAULT', 'CONFIG_CONFLICT', 'OFFLINE',
  'RECONNECTED', 'AUTHORIZATION_LOST', 'SNAPSHOT_REJECTED', 'CONFIG_RESULT',
  'REGISTRY_FULL', 'DEV_INIT', 'TRAJECTORY_REJECTED',
];
// 索引即故障码；8（已退役的 ZERO_STALE）保留不复用，避免误读旧日志。
export const FAULT_NAMES = [
  '无', '协议', '厂家', 'Profile', '冲突', '离线',
  '设备参数', '策略代数', undefined, '缺武装确认',
];
export const SYS_CMD = { REFRESH: 1, SET_ZERO: 2, CLEAR_FAULT: 3, REPORT: 4, SAVE_DEVICE: 5 };
export const MOTOR_ID_NONE = 65535;
export const CHART_COLORS = [
  '#4da3ff', '#37d67a', '#f5b94a', '#ff6b6b', '#c792ea',
  '#f78c6c', '#82aaff', '#ff9e64', '#7e8bab',
];
export const TRAJ_MAX_POINTS = 256;
export const TRAJ_MAX_PLAN_POINTS = 8192; // 主机完整计划上限，与 TrajectoryAssembly 一致。
export const TRAJ_MAX_MOTORS = 64;
export const TRAJ_STATE_TIMEOUT_PAD_MS = 3000;

export const fmt = (v: any, d = 2): string => (v === null || v === undefined || !Number.isFinite(v))
  ? '--' : Number(v).toFixed(d);
export const ageText = (ms: number | null | undefined): string => {
  if (ms === null || ms === undefined || !Number.isFinite(ms)) return '--';
  if (ms === 0xFFFFFFFF) return '从未';
  const rounded = Math.max(0, Math.round(ms));
  return rounded < 1000 ? `${rounded} ms` : `${(rounded / 1000).toFixed(1)} s`;
};
export function quatToEuler(x: number, y: number, z: number, w: number) {
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const sinp = 2 * (w * y - z * x);
  const pitch = sinp >= 1 ? Math.PI / 2 : (sinp <= -1 ? -Math.PI / 2 : Math.asin(sinp));
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return { roll, pitch, yaw };
}
export const rad2deg = (r: number): number => r * 180 / Math.PI;

export function lifecyclePill(lc: number | null | undefined, view: any = null): string {
  if (view) {
    const hasFault = Boolean(view.fault || view.vendorFaultCode);
    const cls = hasFault || !view.online ? 'off' : view.active ? 'on' : 'mid';
    const title = hasFault
      ? `${view.connection} · ${view.health} · ${view.protocol}`
      : `${view.connection} · ${view.execution} · ${view.protocol}`;
    return `<span class="pill ${cls}" title="${title}">${view.lifecycle}</span>`;
  }
  if (lc === undefined || lc === null) return '--';
  const name = LIFECYCLE[lc] !== undefined ? LIFECYCLE[lc] : 'S' + lc;
  const cls = lc === 4 ? 'on' : (lc === 5 ? 'warn' : (lc === 6 || lc === 7 || lc === 8 ? 'off' : 'mid'));
  return `<span class="pill ${cls}">${name}</span>`;
}

export function busLabel(index: number | null | undefined): string {
  if (index === 3) return 'CAN4 (MCP2518FD)';
  return typeof index === 'number' && Number.isInteger(index) && index >= 0 && index < 3
    ? `FDCAN${index + 1}` : 'CAN --';
}

export function download(name: string, text: string, mime?: string): void {
  const blob = new Blob([text], { type: mime || 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 3000);
}

// 参数值显示：内核把这些量存成 float32，拓宽成 double 后会出现
// 0.20000000298023224 这类尾巴——显示时收敛到有效位，别让人误以为是精度问题。
// 只影响显示；未编辑的字段不会下发。
export function fmtParam(value: any): string {
  if (value === undefined || value === null || value === '') return '';
  const n = Number(value);
  if (!Number.isFinite(n)) return '';
  const s = Math.abs(n) >= 1e6 || (n !== 0 && Math.abs(n) < 1e-4)
    ? n.toExponential(6)
    : String(Number(n.toPrecision(7)));
  return s;
}

export const CONTROLLER_PORT_STORAGE_KEY = 'robot2.controllerSerialPort';

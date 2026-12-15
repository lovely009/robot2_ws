// 关节入口只校验身份与新鲜度；传动数值换算全部在主机共享库执行。
import { describeMotorState } from './motor_state';
import { clampJointTarget, jointLimitSyncError } from './joint_limits';

export function hasNeckSubsystem(state: any, model: string): boolean {
  const cfg = state?.neckConfig;
  return Boolean(
    cfg
    && cfg.model === model
    && cfg.available === true
    && Array.isArray(cfg.joints)
    && cfg.joints.length > 0,
  );
}

export function neckJointNames(state: any, model: string): string[] {
  if (!hasNeckSubsystem(state, model)) return [];
  const out: string[] = [];
  const seen = new Set<string>();
  for (const name of state.neckConfig.joints || []) {
    if (typeof name === 'string' && name && !seen.has(name)) {
      seen.add(name);
      out.push(name);
    }
  }
  return out;
}

export function isNeckJoint(state: any, model: string, jointName: string): boolean {
  return neckJointNames(state, model).includes(jointName);
}

export function isNeckAnyEnabled(state: any, model: string, now = Date.now()): boolean {
  if (!state?.conn?.connected || !hasNeckSubsystem(state, model)) return false;
  const ns = state.neckState;
  const age = now - Number(ns?.at ?? 0);
  const data = ns?.data;
  if (!data || !Number.isFinite(age) || age < 0 || age > 1500) return false;
  if (Number(data.startup_state) !== 1 || data.fault_latched) return false;
  return (Number(data.enabled_mask ?? 0) & 0xff) !== 0;
}

export function isNeckAllEnabled(state: any, model: string, now = Date.now()): boolean {
  if (!state?.conn?.connected || !hasNeckSubsystem(state, model)) return false;
  const ns = state.neckState;
  const age = now - Number(ns?.at ?? 0);
  const data = ns?.data;
  if (!data || !Number.isFinite(age) || age < 0 || age > 1500) return false;
  if (Number(data.startup_state) !== 1 || data.fault_latched) return false;
  return (Number(data.enabled_mask ?? 0) & 0xff) === 0xff;
}

export function isNeckReadyToEnable(state: any, model: string, now = Date.now()): boolean {
  if (!state?.conn?.connected || !hasNeckSubsystem(state, model)) return false;
  const ns = state.neckState;
  const age = now - Number(ns?.at ?? 0);
  const data = ns?.data;
  if (!data || !Number.isFinite(age) || age < 0 || age > 1500) return false;
  if (Number(data.startup_state) !== 1 || data.fault_latched) return false;
  return (Number(data.online_mask ?? 0) & 0xff) === 0xff;
}

export function getNeckJointLimits(
  state: any,
  model: string,
  jointName: string,
): { lower: number | null; upper: number | null; error: string } {
  if (!hasNeckSubsystem(state, model)) {
    return { lower: null, upper: null, error: '当前模型未配置独立颈部子系统' };
  }
  const pair = state.neckConfig.joint_limits?.[jointName];
  if (Array.isArray(pair) && pair.length === 2
      && Number.isFinite(pair[0]) && Number.isFinite(pair[1]) && pair[0] < pair[1]) {
    return { lower: Number(pair[0]), upper: Number(pair[1]), error: '' };
  }
  const urdfJoint = state.modelJoints?.find((j: any) => j?.name === jointName);
  if (urdfJoint && Number.isFinite(urdfJoint.lower) && Number.isFinite(urdfJoint.upper)
      && urdfJoint.lower < urdfJoint.upper) {
    return { lower: Number(urdfJoint.lower), upper: Number(urdfJoint.upper), error: '' };
  }
  return { lower: null, upper: null, error: `颈部关节 ${jointName} 缺少有效限位` };
}

export function neckControlError(
  state: any,
  model: string,
  joint?: string,
  now = Date.now(),
): string {
  if (!state?.conn?.connected) return '未连接 BFF 网关';
  if (!hasNeckSubsystem(state, model)) return '当前模型未配置独立颈部子系统';
  const joints = neckJointNames(state, model);
  if (joint && !joints.includes(joint)) return '该关节不属于颈部子系统';
  const ns = state?.neckState;
  const age = now - Number(ns?.at ?? 0);
  const data = ns?.data;
  if (!data || !Number.isFinite(age) || age < 0 || age > 1500) {
    return '颈部舵机状态未收到或已过期';
  }
  if (Number(data.startup_state) !== 1) {
    return '颈部舵机尚未完成上电自检与就绪';
  }
  if (data.fault_latched) {
    return `颈部舵机存在锁存故障（axis=${data.fault_axis}, code=${data.fault_code}），请先清错`;
  }
  const onlineMask = Number(data.online_mask ?? 0);
  const enabledMask = Number(data.enabled_mask ?? 0);
  for (let id = 1; id <= 8; id++) {
    const bit = 1 << (id - 1);
    if ((onlineMask & bit) === 0) return `颈部舵机 ID ${id} 离线`;
    if ((enabledMask & bit) === 0) return `颈部舵机 ID ${id} 未使能，请先在颈部面板或顶栏使能`;
  }
  const checkJoints = joint ? [joint] : joints;
  for (const name of checkJoints) {
    const sample = state.jointStates?.byName?.[name];
    if (!Number.isFinite(sample?.position) || !Number.isFinite(sample?.at)
        || now - sample.at < 0 || now - sample.at > 1000) {
      return `颈部关节 ${name} 缺少新鲜反馈（请确认 neck_controller 已运行）`;
    }
  }
  return '';
}

export function buildNeckJointTarget(
  state: any,
  model: string,
  joint: any,
  target: number,
  now = Date.now(),
) {
  const error = neckControlError(state, model, joint.name, now);
  if (error) throw new Error(error);
  if (!Number.isFinite(target)) throw new Error('目标必须为有限值');
  const bounds = getNeckJointLimits(state, model, joint.name);
  if (bounds.error || bounds.lower === null || bounds.upper === null) {
    throw new Error(bounds.error || `颈部关节 ${joint.name} 缺少有效限位`);
  }
  const clamped = Math.min(bounds.upper, Math.max(bounds.lower, target));
  return {
    header: { stamp: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1e6 }, frame_id: '' },
    name: [joint.name],
    position: [clamped],
    velocity: [],
    effort: [],
  };
}

export interface LatestTargetSenderOptions<T> {
  send: (value: number) => void;
  isCurrent: (context: T) => boolean;
  onError?: (error: unknown) => void;
  intervalMs?: number;
}

// 连续拖动只保留最新目标；不把鼠标事件排成待执行轨迹队列。
export function createLatestTargetSender<T>({
  send, isCurrent, onError = () => {}, intervalMs = 50,
}: LatestTargetSenderOptions<T>) {
  let pending: { value: number; context: T } | null = null;
  let timer: ReturnType<typeof setTimeout> | null = null;
  let last: { value: number; context: T } | null = null;
  let sentAt = -Infinity;
  let disposed = false;

  const cancel = () => {
    if (timer !== null) clearTimeout(timer);
    timer = null; pending = null; last = null; sentAt = -Infinity;
  };
  const flush = () => {
    if (timer !== null) clearTimeout(timer);
    timer = null;
    const target = pending; pending = null;
    if (disposed || !target) return;
    if (!isCurrent(target.context)) { cancel(); return; }
    if (last && last.value === target.value && last.context === target.context) return;
    try {
      send(target.value); last = target; sentAt = Date.now();
    } catch (error) { cancel(); onError(error); }
  };
  return {
    update(value: number, context: T, final = false) {
      if (disposed) return;
      if (!isCurrent(context)) { cancel(); return; }
      if (last && last.context !== context) cancel();
      pending = { value, context };
      const remaining = intervalMs - (Date.now() - sentAt);
      if (final || remaining <= 0) flush();
      else if (timer === null) timer = setTimeout(flush, remaining);
    },
    cancel,
    dispose() { cancel(); disposed = true; },
  };
}

export function controlGroups(state: any): any[] | undefined {
  return state.modelTransmissions?.hardware_ready === false
    ? state.transmissionStatus?.data?.control_groups
    : state.modelTransmissions?.groups;
}

export function controlSessionError(state: any, model: string, now = Date.now()): string {
  if (!state.conn?.connected) return '未连接 BFF 网关';
  const meta = state.modelTransmissions;
  if (meta?.model === model && meta.hardware_ready === false
      && !Array.isArray(controlGroups(state))) {
    const sim = state.bench?.simulation;
    const hilActive = sim?.state === 'running'
      && (sim?.config?.controller_mode === 'firmware' || sim?.config?.controller_mode === 'virtual_mcu')
      && sim?.config?.model === model;
    if (hilActive) {
      const label = sim?.config?.controller_mode === 'virtual_mcu' ? '虚拟 MCU 仿真' : 'HIL';
      return `${label} 控制会话未就绪：${state.bench?.feedback?.error || state.bench?.feedback?.reason || '正在等待主机控制会话启动'}`;
    }
    return meta.hardware_block_reason || '传动参数待标定';
  }
  if (meta?.model !== model || meta.error || !Array.isArray(meta.groups) || !meta.groups.length
      || meta.groups.some((g: any) => !Array.isArray(g?.joints) || !g.joints.length
        || !Array.isArray(g?.motors) || !g.motors.length)) return '模型传动配置未就绪';
  const runtime = state.transmissionStatus;
  if (!runtime?.last || now - runtime.last < 0 || now - runtime.last > 2500) return '主机传动桥状态已过期';
  if (runtime.data?.model !== model) return '页面模型与主机传动模型不一致';
  if (runtime.data.trajectory_enabled !== true) return '主机传动桥为只读模式';
  const command = state.commandStatus;
  if (!command?.last || now - command.last < 0 || now - command.last > 2500
      || command.data?.output_topic !== '/motor/command'
      || command.data?.trajectory_output_topic !== '/host_control/trajectory_controller/follow_joint_trajectory') {
    return '主机轨迹路由未就绪';
  }
  if (command.data.model !== model) return '页面模型与 ros2_control 模型不一致';
  if (command.data.feedback_fresh !== true) return '主机关节反馈未就绪，请检查主机控制会话';
  if (command.data.controllers_ready !== true) return '主机控制器未就绪';
  const groups = controlGroups(state);
  if (!Array.isArray(groups) || !groups.length || groups.some(group =>
    !Array.isArray(group?.joints) || !group.joints.length
    || !Array.isArray(group?.motors) || !group.motors.length)) return '主机控制传动组无效';
  const motors = groups.flatMap((group: any) => group.motors.map((member: any) => member?.id));
  const knownMotors = new Set(meta.groups.flatMap((group: any) => group.motors.map((member: any) => Number(member.id))));
  if (new Set(motors).size !== motors.length
      || motors.some((id: any) => !Number.isInteger(id) || !knownMotors.has(id))) return '主机控制电机与模型不一致';
  const joints = groups.flatMap((g: any) => g.joints);
  const controlled = runtime.data.joint_names;
  const reported = command.data.joint_names;
  if (new Set(joints).size !== joints.length || joints.some((name: any) => typeof name !== 'string' || !name)
      || !Array.isArray(controlled) || !controlled.length || new Set(controlled).size !== controlled.length
      || controlled.some((name: string) => !joints.includes(name))
      || !Array.isArray(reported) || reported.length !== controlled.length
      || new Set(reported).size !== reported.length || controlled.some((name: string) => !reported.includes(name))
      || (meta.hardware_ready === false && (joints.length !== controlled.length
        || command.data.feedback_fresh !== true || command.data.controllers_ready !== true))
      || groups.some((group: any) => group.joints.some((name: string) => controlled.includes(name))
        && !group.joints.every((name: string) => controlled.includes(name)))) {
    return '主机控制关节与模型完整传动组不一致';
  }
  return '';
}

export function jointControlError(state: any, model: string, joint: string, now = Date.now()): string {
  const session = controlSessionError(state, model, now);
  if (session) return session;
  if (!state.modelTransmissions.groups.some((group: any) => group.joints.includes(joint)))
    return '关节未配置模型传动组';
  if (!state.transmissionStatus.data.joint_names.includes(joint)) return '该关节未接入当前控制会话';
  const group = controlGroups(state)!.find((g: any) => g.joints.includes(joint));
  if (!group) return '关节未配置传动组';
  for (const name of group.joints) {
    const limitError = jointLimitSyncError(state, model, name);
    if (limitError) return limitError;
    const sample = state.jointStates?.byName?.[name];
    if (!Number.isFinite(sample?.position) || !Number.isFinite(sample?.at)
        || now - sample.at < 0 || now - sample.at > 500) return `同组关节 ${name} 缺少新鲜反馈`;
  }
  for (const member of group.motors) {
    const memberId = Number(member.id);
    const policy = state.policy?.get(memberId);
    if (policy?.enabled === false) return `m${memberId} 已请求失能，请重新使能所选传动组`;
    if (policy?.receipt != null && policy.receipt !== 0) return `m${memberId} 的使能策略被拒绝（reason=${policy.receipt}），请重新下发`;
    if (state.controlStates?.seen) {
      if (!describeMotorState(state, memberId, now).canCommand) {
        return `MCU 状态未确认 m${memberId} 控制已使能、在线且反馈新鲜`;
      }
      continue;
    }
    const status = state.motors.get(memberId)?.status;
    if (!status?.online || ![3, 4].includes(status.lifecycle) || Number(status.unified_fault_code || 0)) {
      return `传动组 ${group.name} 的 m${memberId} 未就绪、离线或存在故障`;
    }
    if (status.lifecycle === 3 && !state.policy?.get(memberId)?.enabled) {
      return `请先下发 m${memberId} 的使能策略，再提交首个关节目标`;
    }
  }
  return '';
}

export function buildJointTarget(state: any, model: string, joint: any, target: number, now = Date.now()) {
  const error = jointControlError(state, model, joint.name, now);
  if (error) throw new Error(error);
  if (!Number.isFinite(target)) throw new Error('目标必须为有限值');
  const clamped = clampJointTarget(state, model, joint.name, target);
  if (clamped.error) throw new Error(clamped.error);
  return {
    header: { stamp: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1e6 }, frame_id: '' },
    name: [joint.name], position: [clamped.value], velocity: [], effort: [],
  };
}

export function rawCouplingError(state: any, model: string, ids: number[]): string {
  if (!ids.length) return '';
  const meta = state.modelTransmissions;
  if (meta?.model === model && meta.hardware_ready === false) {
    const hilGroups = state.transmissionStatus?.data?.control_groups;
    if (!Array.isArray(hilGroups) || !hilGroups.length) {
      return meta.hardware_block_reason || '传动参数待标定';
    }
    const unknown = ids.find(id => !hilGroups.some((g: any) => g.motors.some((m: any) => Number(m.id) === Number(id))));
    if (unknown !== undefined) return `m${unknown} 不属于当前 HIL 控制传动组`;
    const touched = [...(meta.groups || []), ...hilGroups].find((g: any) =>
      (g.motors.length > 1 || g.joints.length > 1)
      && g.motors.some((m: any) => ids.includes(Number(m.id))));
    return touched ? `传动组 ${touched.name} 必须使用关节目标；原始电机命令不执行混控` : '';
  }
  if (meta?.model !== model || !Array.isArray(meta.groups)) return '当前模型传动配置未就绪，拒绝原始运动下发';
  const unknown = ids.find(id => !meta.groups.some((g: any) => g.motors.some((m: any) => Number(m.id) === Number(id))));
  if (unknown !== undefined) return `m${unknown} 不属于当前模型传动组`;
  const touched = meta.groups.find((g: any) => (g.motors.length > 1 || g.joints.length > 1)
    && g.motors.some((m: any) => ids.includes(Number(m.id))));
  return touched ? `传动组 ${touched.name} 必须使用关节目标；原始电机命令不执行混控` : '';
}

import { store, MODEL } from './store';
import { controlGroups, controlSessionError } from './joint_control';
import { startGravityFeedforward, stopGravityFeedforward, setGravityFeedforwardGain } from './agent';
import { callService, getConnectionGeneration, pub } from './ros';
import { describeMotorState } from './motor_state';
import type { ReturnModeSnapshot } from '../contracts';

export const RELEASE_HOLD_FRAME_ID = 'workbench-release-hold';
export const MAX_GRAVITY_GAIN = 2.0;

export interface ReturnModeConfig {
  enabled: boolean;
  max_error_deg: number;
  max_return_torque_nm: number;
  kd_scale: number;
  locked_groups: string[];
  standard_angles_rad: Record<string, number>;
}

export function describeGravityControl(state: any, model: string, now = Date.now()) {
  const report = state.commandStatus, host = report?.data;
  const known = state.conn.connected && report?.last > 0
    && now - report.last >= 0 && now - report.last <= 2500 && host?.model === model
    && typeof host.gravity_enabled === 'boolean' && Number.isFinite(host.effort_gain);
  const managerAge = now - state.bench.gravity_feedforward_last;
  const managerFresh = state.bench.gravity_feedforward_last > 0 && managerAge >= 0 && managerAge <= 2500;
  let blocked = state.runtimeMode !== 'bench' ? '当前页面只读' : controlSessionError(state, model, now);
  if (!blocked && (!known || host.effort_gain < 0 || host.effort_gain > MAX_GRAVITY_GAIN)) blocked = '主机重力配置未就绪';
  if (!blocked && host.controllers_ready !== true) blocked = '主机控制器未就绪';
  if (!blocked && host.feedback_fresh !== true) blocked = '主机关节反馈未就绪';
  if (!blocked && !managerFresh) blocked = '重力补偿服务状态已过期';
  const modelJoints: string[] = state.modelTransmissions?.groups?.flatMap((group: any) => group.joints) || [];
  const controlledJoints: string[] = Array.isArray(host?.joint_names) ? host.joint_names : [];
  const eligibleJoints: string[] = Array.isArray(host?.gravity_eligible_joints)
    ? host.gravity_eligible_joints
    : controlledJoints;
  const skippedJoints: string[] = Array.isArray(host?.gravity_skipped_joints)
    ? host.gravity_skipped_joints
    : [];
  const totalCount = modelJoints.length;
  const controlledCount = eligibleJoints.length;
  const isPartial = totalCount > 0 && controlledCount > 0 && controlledCount < totalCount;
  if (!blocked && typeof host?.gravity_model_error === 'string' && host.gravity_model_error) {
    blocked = host.gravity_model_error;
  } else if (!blocked && (isPartial || (totalCount > 0 && controlledJoints.length < totalCount))
      && host?.gravity_model_error !== '') {
    blocked = '主机控制程序未确认局部重力补偿拓扑，请更新主机或接入全部关节';
  }
  if (!blocked && state.controlStates?.seen) {
    const checkJoints = eligibleJoints.length ? eligibleJoints : controlledJoints;
    const activeGroups = (controlGroups(state) || []).filter((group: any) =>
      Array.isArray(group?.joints) && group.joints.every((joint: string) => checkJoints.includes(joint)),
    );
    const motorIds: number[] = (activeGroups.length ? activeGroups : (state.modelTransmissions?.groups || []))
      .flatMap((group: any) => (group.motors || []).map((m: any) => Number(m?.id)))
      .filter((id: number) => Number.isInteger(id) && id > 0);
    if (motorIds.length > 0 && !motorIds.some(id => describeMotorState(state, id, now).policyEnabled === true)) {
      blocked = '请先开启整机使能';
    }
  }
  const enabled = known ? host.gravity_enabled : null;
  const zeroGravity = enabled === true && host.mode === 'gravity'
    && host.active_controllers?.includes('gravity_controller');
  const returnModeActive = enabled === true && host.mode === 'return'
    && host.active_controllers?.includes('follow_controller')
    && host.active_controllers?.includes('gravity_controller');
  const feedforward = enabled === true && ['follow', 'trajectory'].includes(host.mode)
    && host.active_controllers?.includes(host.mode + '_controller')
    && host.active_controllers?.includes('gravity_controller');
  const mode: 'off' | 'zero_gravity' | 'feedforward' | 'return' | 'waiting' = enabled !== true
    ? 'off'
    : zeroGravity ? 'zero_gravity' : returnModeActive ? 'return' : feedforward ? 'feedforward' : 'waiting';
  const active = Boolean(zeroGravity || feedforward || returnModeActive);
  const canReleaseHold = Boolean(
    known && state.runtimeMode === 'bench' && enabled === true
    && ['follow', 'trajectory', 'return'].includes(host.mode),
  );
  const effortGain = known ? Number(host.effort_gain) : null;
  const jointEffortGains: Record<string, number> =
    known && host?.joint_effort_gains && typeof host.joint_effort_gains === 'object'
      ? { ...host.joint_effort_gains }
      : {};
  const lockedJoints: string[] =
    known && Array.isArray(host?.locked_joints) ? [...host.locked_joints] : [];
  const returnMode: ReturnModeSnapshot | null =
    known && host?.return_mode && typeof host.return_mode === 'object'
      ? {
          enabled: Boolean(host.return_mode.enabled),
          max_error_deg: Number(host.return_mode.max_error_deg ?? 5.0),
          max_return_torque_nm: Number(host.return_mode.max_return_torque_nm ?? 2.0),
          kd_scale: Number(host.return_mode.kd_scale ?? 0.0),
          locked_groups: Array.isArray(host.return_mode.locked_groups) ? [...host.return_mode.locked_groups] : [],
        }
      : null;
  return {
    enabled, active, mode, blocked,
    pending: Boolean(managerFresh && state.bench.gravity_feedforward?.pending),
    canReleaseHold,
    partial: Boolean(known && isPartial),
    controlledCount,
    totalCount,
    skippedJoints,
    effortGain,
    jointEffortGains,
    lockedJoints,
    returnMode,
  };
}

export function releaseHold(): boolean {
  return pub('trajectory', {
    header: { frame_id: RELEASE_HOLD_FRAME_ID },
    joint_names: [],
    points: [],
  });
}

let busy = false;
let explicitZeroPreset: { generation: number; model: string; identity: string } | null = null;

function resolveStartEffortGain(
  view: ReturnType<typeof describeGravityControl>,
  generation: number,
  model: string,
  identity: string,
  requested?: number,
): number {
  if (requested !== undefined) return requested;
  if (view.effortGain !== null && view.effortGain > 0 && view.effortGain <= MAX_GRAVITY_GAIN) {
    return view.effortGain;
  }
  if (
    view.effortGain === 0
    && explicitZeroPreset?.generation === generation
    && explicitZeroPreset.model === model
    && explicitZeroPreset.identity === identity
  ) {
    return 0;
  }
  return 1;
}

export async function setGravityEnabled(enabled: boolean, effortGain?: number): Promise<void> {
  if (typeof enabled !== 'boolean') throw new Error('重力补偿开关必须为布尔值');
  if (effortGain !== undefined && (!Number.isFinite(effortGain) || effortGain < 0 || effortGain > MAX_GRAVITY_GAIN)) {
    throw new Error(`重力补偿比例必须在 [0, ${MAX_GRAVITY_GAIN}] 范围内`);
  }
  const view = describeGravityControl(store, MODEL);
  if (busy || view.pending) throw new Error('重力补偿请求尚未完成');
  if (!store.conn.connected || store.runtimeMode !== 'bench') throw new Error('未连接或当前页面只读');
  if (view.enabled === null || (enabled && view.blocked)) throw new Error(view.blocked || '主机重力配置未就绪');
  const model = MODEL, generation = getConnectionGeneration();
  const identity = JSON.stringify(store.commandStatus.data.joint_names);
  const targetGain = enabled ? resolveStartEffortGain(view, generation, model, identity, effortGain) : 0;
  const started = Date.now();
  busy = true;
  try {
    if (enabled) await startGravityFeedforward({ model, joint_map: '', effort_gain: targetGain });
    else {
      explicitZeroPreset = null;
      await stopGravityFeedforward();
    }
    while (Date.now() - started < 4000) {
      const report = store.commandStatus, manager = store.bench.gravity_feedforward;
      if (!store.conn.connected || generation !== getConnectionGeneration() || MODEL !== model
          || report.data?.model !== model || JSON.stringify(report.data.joint_names) !== identity) {
        throw new Error('控制会话已更换，未确认重力补偿结果');
      }
      if (manager?.error) throw new Error(manager.error);
      const current = describeGravityControl(store, model);
      if (manager?.fresh && !manager.pending && store.bench.gravity_feedforward_last > started
          && Date.now() - store.bench.gravity_feedforward_last <= 2500 && manager.config?.model === model
          && report.last > started && current.enabled === enabled
          && Math.abs(Number(report.data.effort_gain) - targetGain) < 1e-6) {
        if (enabled) explicitZeroPreset = null;
        return;
      }
      await new Promise(resolve => setTimeout(resolve, 50));
    }
    throw new Error('等待主机确认重力补偿超时，请核对主机状态');
  } finally { busy = false; }
}

export async function setGravityGain(gain: number): Promise<void> {
  if (!Number.isFinite(gain) || gain < 0 || gain > MAX_GRAVITY_GAIN) {
    throw new Error(`重力补偿比例必须在 [0, ${MAX_GRAVITY_GAIN}] 范围内`);
  }
  const view = describeGravityControl(store, MODEL);
  if (busy || view.pending) throw new Error('重力补偿请求尚未完成');
  if (!store.conn.connected || store.runtimeMode !== 'bench') throw new Error('未连接或当前页面只读');
  if (view.enabled === null) throw new Error('主机重力配置未就绪');
  const model = MODEL, generation = getConnectionGeneration();
  const identity = JSON.stringify(store.commandStatus.data.joint_names);
  const started = Date.now();
  busy = true;
  try {
    await setGravityFeedforwardGain(gain);
    while (Date.now() - started < 4000) {
      const report = store.commandStatus, manager = store.bench.gravity_feedforward;
      if (!store.conn.connected || generation !== getConnectionGeneration() || MODEL !== model
          || report.data?.model !== model || JSON.stringify(report.data.joint_names) !== identity) {
        throw new Error('控制会话已更换，未确认重力比例结果');
      }
      if (manager?.gain_error || manager?.error) throw new Error(manager.gain_error || manager.error);
      if (manager?.fresh && !manager.pending && store.bench.gravity_feedforward_last > started
          && report.last > started && Math.abs(Number(report.data.effort_gain) - gain) < 1e-6) {
        explicitZeroPreset = gain === 0 ? { generation, model, identity } : null;
        return;
      }
      await new Promise(resolve => setTimeout(resolve, 50));
    }
    throw new Error('等待主机确认重力比例超时，请核对主机状态');
  } finally { busy = false; }
}

export async function setJointGravityGain(joint: string, gain: number | null): Promise<void> {
  if (!store.conn.connected || store.runtimeMode !== 'bench') throw new Error('未连接或当前页面只读');
  if (!joint) throw new Error('请选择关节');
  if (gain !== null && (!Number.isFinite(gain) || gain < 0 || gain > MAX_GRAVITY_GAIN)) {
    throw new Error(`单关节重力比例必须在 [0, ${MAX_GRAVITY_GAIN}] 范围内`);
  }
  const value = gain === null ? -1.0 : Number(gain);
  const reply = await callService(
    '/host_control/gravity_controller/set_parameters_atomically',
    'rcl_interfaces/srv/SetParametersAtomically',
    {
      parameters: [{
        name: `joint_effort_gains.${joint}`,
        value: { type: 3, double_value: value },
      }],
    },
  );
  if (!reply?.result?.successful) {
    throw new Error(reply?.result?.reason || '设置单关节重力比例失败');
  }
}

export async function clearAllJointGravityGains(joints: string[]): Promise<void> {
  if (!store.conn.connected || store.runtimeMode !== 'bench') throw new Error('未连接或当前页面只读');
  if (!joints.length) return;
  const reply = await callService(
    '/host_control/gravity_controller/set_parameters_atomically',
    'rcl_interfaces/srv/SetParametersAtomically',
    {
      parameters: joints.map(joint => ({
        name: `joint_effort_gains.${joint}`,
        value: { type: 3, double_value: -1.0 },
      })),
    },
  );
  if (!reply?.result?.successful) {
    throw new Error(reply?.result?.reason || '清空单关节重力比例失败');
  }
}

export function describeCollisionControl(state: any, model: string, now = Date.now()) {
  const report = state.commandStatus, host = report?.data;
  const known = state.conn.connected && report?.last > 0
    && now - report.last >= 0 && now - report.last <= 2500 && host?.model === model
    && typeof host.collision_enabled === 'boolean';
  const available = known ? host.collision_available !== false : false;
  let sessionBlocked = state.runtimeMode !== 'bench' ? '当前页面只读' : controlSessionError(state, model, now);
  if (!sessionBlocked && !known) sessionBlocked = '主机碰撞配置未就绪';
  if (!sessionBlocked && host.controllers_ready !== true) sessionBlocked = '主机控制器未就绪';
  const blocked = sessionBlocked || (!available ? '当前模型未配置自碰撞几何体' : '');
  const canDisable = !sessionBlocked;
  const enabled = known ? host.collision_enabled : null;
  const active = Boolean(
    enabled === true && host.active_controllers?.includes('gravity_controller'),
  );
  const mode: 'off' | 'active' | 'armed' = enabled !== true
    ? 'off'
    : active ? 'active' : 'armed';
  return {
    enabled,
    active,
    available,
    mode,
    blocked,
    canDisable,
  };
}

let collisionBusy = false;

export async function setCollisionEnabled(enabled: boolean): Promise<void> {
  if (typeof enabled !== 'boolean') throw new Error('碰撞检测开关必须为布尔值');
  if (collisionBusy) throw new Error('碰撞检测请求尚未完成');
  if (!store.conn.connected || store.runtimeMode !== 'bench') throw new Error('未连接或当前页面只读');
  const view = describeCollisionControl(store, MODEL);
  if (view.enabled === null) throw new Error(view.blocked || '主机碰撞配置未就绪');
  if (enabled && view.blocked) throw new Error(view.blocked);
  if (!enabled && !view.canDisable) throw new Error(view.blocked || '当前状态无法修改碰撞检测开关');
  const model = MODEL, generation = getConnectionGeneration();
  const identity = JSON.stringify(store.commandStatus.data.joint_names);
  const started = Date.now();
  collisionBusy = true;
  try {
    const reply = await callService(
      '/host_control/gravity_controller/set_parameters_atomically',
      'rcl_interfaces/srv/SetParametersAtomically',
      {
        parameters: [{
          name: 'collision_enabled',
          value: { type: 1, bool_value: enabled },
        }],
      },
    );
    if (!reply?.result?.successful) {
      throw new Error(reply?.result?.reason || '主机拒绝修改碰撞检测开关');
    }
    while (Date.now() - started < 4000) {
      const report = store.commandStatus;
      if (!store.conn.connected || generation !== getConnectionGeneration() || MODEL !== model
          || report.data?.model !== model || JSON.stringify(report.data.joint_names) !== identity) {
        throw new Error('控制会话已更换，未确认碰撞检测状态');
      }
      const current = describeCollisionControl(store, model);
      if (report.last > started && current.enabled === enabled) {
        return;
      }
      await new Promise(resolve => setTimeout(resolve, 50));
    }
    throw new Error('等待主机确认碰撞检测状态超时，请核对主机状态');
  } finally { collisionBusy = false; }
}

export async function applyReturnMode(config: ReturnModeConfig): Promise<void> {
  if (!store.conn.connected || store.runtimeMode !== 'bench') throw new Error('未连接或当前页面只读');
  if (!Number.isFinite(config.max_error_deg) || config.max_error_deg <= 0 || config.max_error_deg > 180) {
    throw new Error('回正饱和角误差须在 (0, 180] 度内');
  }
  if (!Number.isFinite(config.max_return_torque_nm) || config.max_return_torque_nm < 0) {
    throw new Error('最大回弹力矩须 >= 0');
  }
  if (!Number.isFinite(config.kd_scale) || config.kd_scale < 0 || config.kd_scale > 1) {
    throw new Error('阻尼比例 kd_scale 须在 [0, 1] 范围内');
  }
  const view = describeGravityControl(store, MODEL);
  if (config.enabled && view.enabled === false) {
    await setGravityEnabled(true);
  }
  const service = store.transmissionStatus?.data?.control_service || '/workbench_control/set_parameters_atomically';
  const reply = await callService(service, 'rcl_interfaces/srv/SetParametersAtomically', {
    parameters: [{
      name: 'return_mode_json',
      value: { type: 4, string_value: JSON.stringify(config) },
    }],
  });
  if (!reply?.result?.successful) {
    throw new Error(reply?.result?.reason || '主机拒绝标准姿态回正配置');
  }
}

export async function exitReturnMode(): Promise<void> {
  const view = describeGravityControl(store, MODEL);
  const current = view.returnMode;
  await applyReturnMode({
    enabled: false,
    max_error_deg: current?.max_error_deg ?? 5.0,
    max_return_torque_nm: current?.max_return_torque_nm ?? 2.0,
    kd_scale: current?.kd_scale ?? 0.0,
    locked_groups: current?.locked_groups ?? [],
    standard_angles_rad: {},
  });
}

import { store } from './store';
import { describeMotorState } from './motor_state';
import { isNeckAnyEnabled } from './joint_control';
import { classifyJointRegion, type BodyRegion } from './live_robot_follow';
export { isNeckAnyEnabled };

export const SPRING_TORQUE_KEEP = -1;
export const SPRING_TORQUE_UNLIMITED = 0;

function isGravityActive(state: any): boolean {
  const host = state.commandStatus?.data;
  return host?.gravity_enabled === true || host?.mode === 'gravity' || host?.mode === 'return';
}

function readSpringCap(state: any, model: string, id: number): number {
  if (!isGravityActive(state)) {
    return SPRING_TORQUE_UNLIMITED;
  }
  if (gravityExcludedMotorIds(state, model).has(id)) {
    return SPRING_TORQUE_UNLIMITED;
  }
  if (state.springTorqueLimits?.has(id)) {
    const raw = Number(state.springTorqueLimits.get(id) ?? 0);
    return Number.isFinite(raw) && raw > 0 ? raw : SPRING_TORQUE_UNLIMITED;
  }
  const def = Number(resolvePolicyGains(state, model, id)?.max_spring_torque_nm ?? 0);
  return Number.isFinite(def) && def > 0 ? def : SPRING_TORQUE_UNLIMITED;
}

export function isUnprotected(id: number): boolean {
  const protect = Number(store.paramCache.get(id)?.pick?.limit_protect);
  return Number.isFinite(protect) && protect === 0;
}

export function disabledMotorIds(state: any, model: string): Set<number> {
  const out = new Set<number>();
  if (state.modelTransmissions?.model === model) {
    for (const id of state.modelTransmissions.disabled_motor_ids || []) {
      const n = Number(id);
      if (Number.isInteger(n)) out.add(n);
    }
    for (const group of state.modelTransmissions.groups || []) {
      if (group?.disabled !== true) continue;
      for (const motor of group.motors || []) {
        const n = Number(motor?.id);
        if (Number.isInteger(n)) out.add(n);
      }
    }
  }
  const runtime = state.transmissionStatus?.data;
  if (runtime?.model === model) {
    for (const id of runtime.disabled_motor_ids || []) {
      const n = Number(id);
      if (Number.isInteger(n)) out.add(n);
    }
  }
  return out;
}

function gravityExcludedMotorIds(state: any, model: string): Set<number> {
  const out = new Set<number>();
  if (state.modelTransmissions?.model === model) {
    for (const id of state.modelTransmissions.gravity_excluded_motor_ids || []) {
      const n = Number(id);
      if (Number.isInteger(n)) out.add(n);
    }
    for (const group of state.modelTransmissions.groups || []) {
      const excluded = group?.gravity_excluded === true
        || (Array.isArray(group?.joints) && group.joints.length > 1)
        || (Array.isArray(group?.motors) && group.motors.length > 1);
      if (!excluded) continue;
      for (const motor of group.motors || []) {
        const n = Number(motor?.id);
        if (Number.isInteger(n)) out.add(n);
      }
    }
  }
  const runtime = state.transmissionStatus?.data;
  if (runtime?.model === model) {
    for (const group of runtime.control_groups || []) {
      const excluded = group?.gravity_excluded === true
        || (Array.isArray(group?.joints) && group.joints.length > 1)
        || (Array.isArray(group?.motors) && group.motors.length > 1);
      if (!excluded) continue;
      for (const motor of group.motors || []) {
        const n = Number(motor?.id);
        if (Number.isInteger(n)) out.add(n);
      }
    }
  }
  return out;
}

function resolvePolicyGains(state: any, model: string, id: number) {
  const runtime = state.transmissionStatus;
  const runtimeDefaults = runtime?.data?.model === model && Object.hasOwn(runtime.data, 'policy_defaults');
  let baseGains: any;
  if (!runtimeDefaults) {
    baseGains = state.modelTransmissions?.policy_defaults?.[id];
  } else if (Array.isArray(runtime.data.control_groups)) {
    const runtimeIds = new Set<number>(
      runtime.data.control_groups.flatMap((g: any) => (g?.motors || []).map((m: any) => Number(m?.id))),
    );
    baseGains = !runtimeIds.has(id)
      ? (runtime.data.policy_defaults?.[id] ?? state.modelTransmissions?.policy_defaults?.[id])
      : runtime.data.policy_defaults?.[id];
  } else {
    baseGains = runtime.data.policy_defaults?.[id];
  }
  const ov = state.policyGainOverrides?.get(id);
  if (ov && Number.isFinite(ov.kp) && ov.kp >= 0 && Number.isFinite(ov.kd) && ov.kd >= 0) {
    return { ...(baseGains || {}), kp: ov.kp, kd: ov.kd };
  }
  return baseGains;
}

function isMotorArmable(state: any, id: number, now = Date.now()): boolean {
  if (!describeMotorState(state, id, now).online) return false;
  if (state.controlStates?.seen) {
    const s = state.controlStates.byId.get(id);
    if (s && s.control_lifecycle !== undefined) {
      return s.control_lifecycle === 2 || s.control_lifecycle === 3;
    }
    return true;
  }
  const row = state.motors?.get(id);
  const lc = row?.status?.lifecycle ?? row?.topo?.lifecycle;
  return lc === undefined || lc === 3 || lc === 4 || lc === 5;
}

function groupMatchesRegions(group: any, regions: ReadonlySet<BodyRegion>): boolean {
  const joints: string[] = Array.isArray(group?.joints) ? group.joints : [];
  if (!joints.length) return false;
  return joints.every((name) => regions.has(classifyJointRegion(String(name))));
}

export function jointPolicyTargets(
  state: any,
  model: string,
  enabled: boolean,
  now = Date.now(),
  regions?: ReadonlySet<BodyRegion> | null,
) {
  if (!state.conn.connected) throw new Error('未连接 BFF 网关');
  const metadata = state.modelTransmissions;
  if (metadata?.model !== model || metadata.error || !Array.isArray(metadata.groups)
      || !metadata.groups.length || metadata.groups.some((group: any) => !Array.isArray(group?.motors) || !group.motors.length)) {
    throw new Error('模型电机映射未就绪');
  }
  if (enabled && [state.transmissionStatus?.data, state.commandStatus?.data]
      .some(status => status?.model && status.model !== model)) {
    throw new Error('页面模型与主机控制模型不一致，请等待模型切换完成');
  }
  const activeGroups = enabled && regions
    ? metadata.groups.filter((group: any) => groupMatchesRegions(group, regions))
    : metadata.groups;
  if (enabled && regions && !activeGroups.length) {
    return [];
  }
  const mapped: number[] = [...new Set<number>(activeGroups.flatMap((group: any) => group.motors.map((motor: any) => Number(motor.id))))];
  if (mapped.some(id => !Number.isInteger(id) || id < 1 || id > 64)) {
    throw new Error('模型电机 ID 无效');
  }
  const disabledIds = disabledMotorIds(state, model);
  // 使能按就绪的在线电机生成（跳过配置关闭及仍在识别/配置中的电机）；失能覆盖已发现或曾请求使能的电机，允许掉线后撤权。
  const ids = mapped.filter(id => {
    if (enabled) {
      return !disabledIds.has(id) && isMotorArmable(state, id, now);
    }
    if (disabledIds.has(id)) {
      return state.controlStates?.byId.get(id)?.policy_enabled === true
        || state.policy?.get(id)?.enabled === true;
    }
    return state.motors.has(id) || state.controlStates?.byId.has(id) || state.policy?.get(id)?.enabled;
  }).sort((a, b) => a - b);
  if (!ids.length) {
    if (enabled && mapped.some(id => !disabledIds.has(id) && describeMotorState(state, id, now).online)) {
      throw new Error('在线电机尚未完成型号识别/配置，暂无可使能电机');
    }
    throw new Error('当前模型没有可控制的在线电机');
  }
  if (ids.length > 37) throw new Error('单次使能策略最多支持 37 台电机');
  const runtime = state.transmissionStatus;
  const runtimeDefaults = runtime?.data?.model === model && Object.hasOwn(runtime.data, 'policy_defaults');
  if (enabled && runtimeDefaults && (!runtime.last || now - runtime.last < 0 || now - runtime.last > 2500)) {
    throw new Error('主机电机增益已过期');
  }
  return ids.map(id => {
    if (!enabled) {
      return {
        motor_id: id, enabled: false, kp: 0, kd: 0,
        confirm_unprotected: false, max_spring_torque_nm: SPRING_TORQUE_UNLIMITED,
      };
    }
    const actual = describeMotorState(state, id, now);
    if (!actual.online || actual.fault) throw new Error(`m${id} 离线或存在故障`);
    const gains = resolvePolicyGains(state, model, id);
    if (![gains?.kp, gains?.kd].every(value => Number.isFinite(value) && value >= 0)) {
      throw new Error(`模型缺少 m${id} 的有效增益`);
    }
    return {
      motor_id: id, enabled: true, kp: gains.kp, kd: gains.kd,
      confirm_unprotected: false, max_spring_torque_nm: readSpringCap(state, model, id),
    };
  });
}

export function springLimitPolicyTargets(
  state: any,
  model: string,
  motorIds: number[],
  now = Date.now(),
) {
  if (!state.conn.connected || !motorIds.length) return [];
  const disabledIds = disabledMotorIds(state, model);
  const excludedIds = gravityExcludedMotorIds(state, model);
  const isGravity = state.commandStatus?.data?.mode === 'gravity';
  const out: any[] = [];
  for (const id of [...new Set(motorIds)].sort((a, b) => a - b)) {
    if (disabledIds.has(id)) continue;
    const view = describeMotorState(state, id, now);
    if (!view.online || view.fault || view.policyEnabled !== true) continue;
    const gains = resolvePolicyGains(state, model, id);
    if (![gains?.kp, gains?.kd].every((v: any) => Number.isFinite(v) && v >= 0)) continue;
    const useGravityGains = isGravity && !excludedIds.has(id);
    out.push({
      motor_id: id,
      enabled: true,
      kp: useGravityGains ? 0 : gains.kp,
      kd: useGravityGains ? gains.kd * 0.3 : gains.kd,
      confirm_unprotected: isUnprotected(id),
      max_spring_torque_nm: readSpringCap(state, model, id),
    });
  }
  return out;
}

// 主机回读是生效范围；浏览器仅记住已经确认的设置，不自动恢复旧草稿。
const keyOf = (model: string) => `web_host.joint_limits.v1.${model}`;

function recordsOf(model: string, storage: Storage | undefined): Record<string, any> {
  const raw = storage?.getItem(keyOf(model));
  if (raw === null || raw === undefined) return {};
  const records = JSON.parse(raw);
  if (!records || typeof records !== 'object' || Array.isArray(records)) {
    throw new Error('关节软限位存储格式无效');
  }
  return records;
}

export interface JointBounds {
  lower: number | null;
  upper: number | null;
  dynamic?: boolean;
  error: string;
}

export function getJointLimits(state: any, model: string, joint: any): JointBounds {
  if (state.neckConfig?.model === model && state.neckConfig?.available === true) {
    const pair = state.neckConfig.joint_limits?.[joint.name];
    if (Array.isArray(pair) && pair.length === 2
        && Number.isFinite(pair[0]) && Number.isFinite(pair[1]) && pair[0] < pair[1]) {
      return { lower: Number(pair[0]), upper: Number(pair[1]), error: '' };
    }
  }
  const runtime = state.transmissionStatus?.data;
  const fallback: JointBounds = {
    lower: Number.isFinite(joint.lower) ? joint.lower : null,
    upper: Number.isFinite(joint.upper) ? joint.upper : null,
    error: '',
  };
  if (runtime?.model !== model || !Array.isArray(runtime.joint_names) || !runtime.joint_names.includes(joint.name)) return fallback;
  const bounds = runtime.joint_limits?.[joint.name];
  const dynamic = runtime.dynamic_joint_names?.includes(joint.name) === true;
  if (dynamic) {
    const valid = bounds && Number.isFinite(bounds.lower) && Number.isFinite(bounds.upper)
      && bounds.lower <= bounds.upper;
    const error = runtime.joint_limit_errors
      ? runtime.joint_limit_errors[joint.name] : runtime.joint_limit_error;
    return {
      lower: valid ? bounds.lower : null,
      upper: valid ? bounds.upper : null,
      dynamic: true,
      error: error || (!valid ? '等待主机动态限位回读'
        : bounds.lower === bounds.upper ? '当前姿态下该轴的可动范围为 0，已锁定' : ''),
    };
  }
  if (!bounds || !(['lower', 'upper'] as const).every(side => bounds[side] === null || Number.isFinite(bounds[side]))
      || (bounds.lower !== null && bounds.upper !== null && bounds.lower >= bounds.upper)) {
    return { lower: null, upper: null, error: '主机未提供有效关节限位回读' };
  }
  return { lower: bounds.lower, upper: bounds.upper, error: '' };
}

export function getConfiguredJointLimits(state: any, model: string, joint: any): JointBounds {
  const runtime = state.transmissionStatus?.data;
  if (runtime?.model === model && Array.isArray(runtime.joint_names) && runtime.joint_names.includes(joint.name)) {
    const configured = runtime.configured_joint_limits?.[joint.name];
    if (configured && (['lower', 'upper'] as const).every(side => configured[side] === null || Number.isFinite(configured[side]))
        && !(configured.lower !== null && configured.upper !== null && configured.lower >= configured.upper)) {
      return { lower: configured.lower, upper: configured.upper, error: '' };
    }
  }
  return getJointLimits(state, model, joint);
}

export function isJointLimitCustomized(state: any, model: string, name: string): boolean {
  const runtime = state.transmissionStatus?.data;
  return runtime?.model === model && Array.isArray(runtime.custom_joint_limit_names)
    && runtime.custom_joint_limit_names.includes(name);
}

export function hasAnyCustomJointLimits(state: any, model: string): boolean {
  const runtime = state.transmissionStatus?.data;
  return runtime?.model === model && Array.isArray(runtime.custom_joint_limit_names)
    && runtime.custom_joint_limit_names.length > 0;
}

export function saveJointLimits(model: string, joint: any, bounds: { lower: number | null; upper: number | null }, storage = globalThis.localStorage): void {
  if (!storage) throw new Error('浏览器本地存储不可用');
  let records: Record<string, any>;
  try { records = recordsOf(model, storage); } catch (_) { records = {}; }
  storage.setItem(keyOf(model), JSON.stringify({
    ...records, [joint.name]: { lower: bounds.lower, upper: bounds.upper },
  }));
}

export function jointLimitsParameter(state: any, model: string, change: { name: string; side: 'lower' | 'upper'; value: number }) {
  const runtime = state.transmissionStatus?.data;
  if (runtime?.model !== model || !Array.isArray(runtime.joint_names)) {
    throw new Error('主机关节模型未就绪');
  }
  if (!change || !runtime.joint_names.includes(change.name)) throw new Error('该关节未接入当前控制会话，不能提交限位');
  if (!['lower', 'upper'].includes(change.side) || !Number.isFinite(change.value)) {
    throw new Error('关节软限位必须是有限数值');
  }
  const joint_limits: Record<string, { lower: number; upper: number }> = {};
  for (const name of runtime.joint_names) {
    const isDynamic = runtime.dynamic_joint_names?.includes(name) === true;
    const hasConfigured = Boolean(runtime.configured_joint_limits?.[name]);
    if (isDynamic && !hasConfigured && name !== change.name) continue;
    const joint = state.modelJoints?.find((j: any) => j.name === name);
    if (!joint) throw new Error(`关节 ${name} 的模型限位尚未加载`);
    const bounds = getConfiguredJointLimits(state, model, joint);
    if (bounds.error) throw new Error(bounds.error);
    if (name === change.name) {
      bounds[change.side] = change.value;
      if (![bounds.lower, bounds.upper].every(Number.isFinite) || (bounds.lower as number) >= (bounds.upper as number)) {
        throw new Error('关节软限位必须是有限数值，且下限小于上限');
      }
    }
    if (bounds.lower !== null && bounds.upper !== null) {
      joint_limits[name] = { lower: bounds.lower, upper: bounds.upper };
    }
  }
  return {
    name: 'joint_limits_json',
    value: { type: 4, string_value: JSON.stringify({ model, joint_limits }) },
  };
}

export function resetJointLimitParameter(state: any, model: string, targetName: string) {
  const runtime = state.transmissionStatus?.data;
  if (runtime?.model !== model || !Array.isArray(runtime.joint_names)) {
    throw new Error('主机关节模型未就绪');
  }
  if (!runtime.joint_names.includes(targetName)) {
    throw new Error('该关节未接入当前控制会话，不能恢复默认限位');
  }
  const joint_limits: Record<string, { lower: number; upper: number }> = {};
  for (const name of runtime.joint_names) {
    if (name === targetName) continue;
    const isDynamic = runtime.dynamic_joint_names?.includes(name) === true;
    const hasConfigured = Boolean(runtime.configured_joint_limits?.[name]);
    if (isDynamic && !hasConfigured) continue;
    const joint = state.modelJoints?.find((j: any) => j.name === name);
    if (!joint) throw new Error(`关节 ${name} 的模型限位尚未加载`);
    const bounds = getConfiguredJointLimits(state, model, joint);
    if (bounds.error) throw new Error(bounds.error);
    if (bounds.lower !== null && bounds.upper !== null) {
      joint_limits[name] = { lower: bounds.lower, upper: bounds.upper };
    }
  }
  return {
    name: 'joint_limits_json',
    value: { type: 4, string_value: JSON.stringify({ model, joint_limits }) },
  };
}

export function resetAllJointLimitsParameter(state: any, model: string) {
  const runtime = state.transmissionStatus?.data;
  if (runtime?.model !== model || !Array.isArray(runtime.joint_names)) {
    throw new Error('主机关节模型未就绪');
  }
  return {
    name: 'joint_limits_json',
    value: { type: 4, string_value: JSON.stringify({ model, joint_limits: {} }) },
  };
}

export function jointLimitSyncError(state: any, model: string, name: string): string {
  const joint = state.modelJoints?.find((j: any) => j.name === name);
  if (!joint) return `关节 ${name} 的模型限位尚未加载`;
  return getJointLimits(state, model, joint).error;
}

export function jointTargetLimitError(state: any, model: string, name: string, target: number): string {
  const joint = state.modelJoints?.find((j: any) => j.name === name);
  if (!joint) return '关节软限位尚未加载';
  const bounds = getJointLimits(state, model, joint);
  if (bounds.error) return bounds.error;
  if (bounds.lower === null || bounds.upper === null) return '请先设置该关节的左右软限位';
  if (target < bounds.lower || target > bounds.upper) {
    return `${name} 目标超出关节软限位 [${bounds.lower}, ${bounds.upper}]`;
  }
  return '';
}

export function clampJointTarget(
  state: any,
  model: string,
  name: string,
  target: number,
): { value: number; clamped: boolean; lower: number | null; upper: number | null; error: string } {
  const joint = state.modelJoints?.find((j: any) => j.name === name);
  if (!joint) return { value: target, clamped: false, lower: null, upper: null, error: '关节软限位尚未加载' };
  const bounds = getJointLimits(state, model, joint);
  if (bounds.error) return { value: target, clamped: false, lower: bounds.lower, upper: bounds.upper, error: bounds.error };
  if (bounds.lower === null || bounds.upper === null) {
    return { value: target, clamped: false, lower: null, upper: null, error: '请先设置该关节的左右软限位' };
  }
  if (!Number.isFinite(target)) {
    return { value: target, clamped: false, lower: bounds.lower, upper: bounds.upper, error: '目标必须为有限值' };
  }
  const value = Math.min(bounds.upper, Math.max(bounds.lower, target));
  return { value, clamped: value !== target, lower: bounds.lower, upper: bounds.upper, error: '' };
}

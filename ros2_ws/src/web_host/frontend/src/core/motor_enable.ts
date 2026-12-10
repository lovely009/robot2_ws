import { store, MODEL, DIRTY, markDirty } from './store';
import { getConnectionGeneration, submitPolicy } from './ros';
import { jointPolicyTargets, isUnprotected, springLimitPolicyTargets } from './control_policy';
import { describeMotorState, policyRequestState, policyControlError, applyPolicySubmission } from './motor_state';
import { stopAll } from './playback';
import { stopGravityFeedforward } from './agent';

export interface MotorEnableView {
  hidden: boolean;
  checked: boolean;
  indeterminate: boolean;
  disabled: boolean;
  showDisableButton: boolean;
  disableDisabled: boolean;
  title: string;
  statusText: string;
  warn: boolean;
  anyEnabled: boolean;
}

let pendingPolicy: {
  enabled: boolean;
  ticket: any;
  ids: number[];
  deadline: number;
  model: string;
  connection: number;
} | null = null;
let policyResult = '';
let submittingPolicy = false;

export function isSimulationExternal(state: any, model: string): boolean {
  const config = state.bench.simulation?.config;
  return Boolean(model) && config?.model === model
    && config.backend === 'mujoco' && config.controller_mode === 'external';
}

export function describeMotorEnable(state: any, model: string, now = Date.now()): MotorEnableView {
  let controlled: number[] = [];
  let controlError = '';
  try {
    controlled = jointPolicyTargets(state, model, false).map(target => target.motor_id);
  } catch (error: any) {
    controlError = String(error?.message || error);
  }
  const allEnabled = controlled.length > 0
    && controlled.every(id => describeMotorState(state, id, now).policyEnabled === true);
  const anyEnabled = controlled.some(id => describeMotorState(state, id, now).policyEnabled === true);

  if (pendingPolicy) {
    const request = pendingPolicy;
    const outcome = policyRequestState(state, request.ticket, request.ids, request.enabled, now);
    if (request.model !== model || request.connection !== getConnectionGeneration() || !state.conn.connected) {
      policyResult = '连接或模型已变化，请重新确认';
      pendingPolicy = null;
    } else if (outcome.error) {
      policyResult = outcome.error;
      pendingPolicy = null;
    } else if (outcome.confirmed) {
      policyControlError(state, request.ids, now);
      policyResult = `MCU 已确认${request.enabled ? '使能' : '失能'}`;
      pendingPolicy = null;
    } else if (now > request.deadline) {
      policyResult = 'MCU 尚未确认请求，请检查设备状态';
      pendingPolicy = null;
    }
  }
  if (!pendingPolicy && !submittingPolicy
      && (policyResult === 'MCU 已确认使能' || policyResult === 'MCU 已确认失能'
       || policyResult === 'MCU 已确认部分使能')) {
    policyResult = !controlled.length ? '' : !anyEnabled ? 'MCU 已确认失能'
      : allEnabled ? 'MCU 已确认使能' : 'MCU 已确认部分使能';
  }

  let enableError = '';
  try {
    jointPolicyTargets(state, model, true);
  } catch (error: any) {
    enableError = String(error?.message || error);
  }

  const simSelected = isSimulationExternal(state, model);
  const reason = controlError || enableError;
  const anyPolicyEnabled = controlled.some(id => state.policy?.get(id)?.enabled === true);
  return {
    hidden: simSelected,
    checked: anyEnabled,
    indeterminate: submittingPolicy || Boolean(pendingPolicy) || (anyEnabled && !allEnabled),
    disabled: simSelected || !state.conn.connected || !controlled.length
      || submittingPolicy || Boolean(pendingPolicy) || (Boolean(enableError) && !anyEnabled),
    showDisableButton: !simSelected && controlled.length > 0 && Boolean(enableError) && !anyEnabled && anyPolicyEnabled,
    disableDisabled: !state.conn.connected || submittingPolicy || Boolean(pendingPolicy),
    title: reason || '使能当前模型的在线电机（整机上电）；关闭时同时关闭重力补偿并停止控制',
    statusText: submittingPolicy ? '正在提交使能请求…'
      : pendingPolicy ? policyResult : reason || policyResult,
    warn: Boolean(reason),
    anyEnabled,
  };
}

export async function setMotorEnabled(enabled: boolean): Promise<void> {
  if (isSimulationExternal(store, MODEL) || submittingPolicy || pendingPolicy) return;
  const model = MODEL;
  const connection = getConnectionGeneration();
  try {
    const targets = jointPolicyTargets(store, MODEL, enabled);
    if (!enabled) {
      if (!stopAll()) throw new Error('停止请求未发送');
      void stopGravityFeedforward().catch(() => {});
      await new Promise(resolve => setTimeout(resolve, 60));
    }
    const unprotected = enabled ? targets.filter(target => isUnprotected(target.motor_id)) : [];
    if (unprotected.length
        && !window.confirm(`m${unprotected.map(target => target.motor_id).join('、m')} 的设备限位保护已关闭，确认使能？`)) {
      markDirty(DIRTY.STATUS);
      return;
    }
    for (const target of unprotected) target.confirm_unprotected = true;
    submittingPolicy = true;
    markDirty(DIRTY.STATUS);
    const ticket = await submitPolicy(targets);
    if (model !== MODEL || connection !== getConnectionGeneration()) {
      throw new Error('连接或模型已变化，使能请求失效');
    }
    applyPolicySubmission(store, targets, ticket);
    pendingPolicy = {
      enabled,
      ticket,
      ids: targets.map(target => target.motor_id),
      deadline: Date.now() + 3000,
      model,
      connection,
    };
    policyResult = '请求已发送，等待 MCU 确认';
    markDirty(DIRTY.POLICY, DIRTY.STATUS);
  } catch (error: any) {
    policyResult = String(error?.message || error);
    throw error;
  } finally {
    submittingPolicy = false;
    markDirty(DIRTY.STATUS);
  }
}

export async function applySpringTorqueLimits(
  motorIds: number[],
): Promise<{ applied: number; savedOnly: boolean }> {
  if (isSimulationExternal(store, MODEL)) {
    return { applied: 0, savedOnly: true };
  }
  const targets = springLimitPolicyTargets(store, MODEL, motorIds);
  if (!targets.length) {
    return { applied: 0, savedOnly: true };
  }
  const ticket = await submitPolicy(targets);
  applyPolicySubmission(store, targets, ticket);
  markDirty(DIRTY.POLICY, DIRTY.STATUS);
  return { applied: targets.length, savedOnly: false };
}

import { store, MODEL, DIRTY, markDirty } from './store';
import { getConnectionGeneration, submitPolicy } from './ros';
import { jointPolicyTargets, isUnprotected, springLimitPolicyTargets } from './control_policy';
import {
  hasNeckSubsystem,
  isNeckAllEnabled,
  isNeckAnyEnabled,
  isNeckReadyToEnable,
  neckJointNames,
} from './joint_control';
import {
  classifyJointRegion,
  REGION_LABELS,
  REGION_PRESETS,
  type BodyRegion,
} from './live_robot_follow';
import { describeMotorState, policyRequestState, policyControlError, applyPolicySubmission, stopPolicyIntents } from './motor_state';
import { stopGravityFeedforward } from './agent';
import {
  describeCollisionControl,
  describeGravityControl,
  setCollisionEnabled,
  setGravityEnabled,
} from './gravity_control';
import { bffClient } from '../api/bff_client';

export interface MotorEnableView {
  hidden: boolean;
  label: string;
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
let submittingEnable = false;
let policyOpGeneration = 0;

export function isSimulationExternal(state: any, model: string): boolean {
  const config = state.bench.simulation?.config;
  return Boolean(model) && config?.model === model
    && config.backend === 'mujoco' && config.controller_mode === 'external';
}

function activeRegions(state: any): Set<BodyRegion> | null {
  const raw = state?.selectedRegions;
  if (raw instanceof Set && raw.size > 0) {
    return raw as Set<BodyRegion>;
  }
  return null;
}

function summarizeSelectedRegions(
  state: any,
  model: string,
  regions: ReadonlySet<BodyRegion> | null,
): { allSelected: boolean; label: string; scopeText: string } {
  if (!regions) {
    return { allSelected: true, label: '整机使能', scopeText: '全身' };
  }
  const bodyNames: string[] = Array.isArray(state?.transmissionStatus?.data?.joint_names)
    && state.transmissionStatus.data.joint_names.length > 0
    ? state.transmissionStatus.data.joint_names
    : (state?.modelTransmissions?.groups || []).flatMap((g: any) => (Array.isArray(g?.joints) ? g.joints : []));
  const neckNames = neckJointNames(state, model);
  const basisNames = [...new Set([...bodyNames, ...neckNames])];
  if (!basisNames.length) {
    return { allSelected: true, label: '整机使能', scopeText: '全身' };
  }
  const present = new Set(basisNames.map((n) => classifyJointRegion(String(n))));
  const ordered: BodyRegion[] = ['left_arm', 'right_arm', 'waist_hips', 'left_leg', 'right_leg', 'neck', 'other'];
  const available = ordered.filter((r) => present.has(r));
  const selected = available.filter((r) => regions.has(r));
  if (!available.length || selected.length === available.length) {
    return { allSelected: true, label: '整机使能', scopeText: '全身' };
  }
  for (const preset of REGION_PRESETS) {
    const target = preset.regions.filter((r) => available.includes(r));
    if (target.length > 0 && target.length === selected.length && target.every((r) => selected.includes(r))) {
      return {
        allSelected: false,
        label: `使能(${preset.label})`,
        scopeText: preset.label,
      };
    }
  }
  if (selected.length === 1) {
    const text = REGION_LABELS[selected[0]!];
    return { allSelected: false, label: `使能(${text})`, scopeText: text };
  }
  if (selected.length === 2) {
    const text = selected.map((r) => REGION_LABELS[r]).join('+');
    return { allSelected: false, label: `使能(${text})`, scopeText: text };
  }
  return {
    allSelected: false,
    label: `部位使能(${selected.length}区)`,
    scopeText: selected.map((r) => REGION_LABELS[r]).join('、'),
  };
}

function selectedCanMotorIds(
  state: any,
  model: string,
  regions: ReadonlySet<BodyRegion> | null,
  controlled: number[],
): number[] {
  if (!regions) return controlled;
  const groups = state?.modelTransmissions?.model === model && Array.isArray(state.modelTransmissions.groups)
    ? state.modelTransmissions.groups
    : [];
  if (!groups.length) return controlled;
  const controlledSet = new Set(controlled);
  const out = new Set<number>();
  for (const group of groups) {
    const joints: string[] = Array.isArray(group?.joints) ? group.joints : [];
    if (!joints.length || !joints.every((n) => regions.has(classifyJointRegion(String(n))))) continue;
    for (const motor of group.motors || []) {
      const id = Number(motor?.id);
      if (controlledSet.has(id)) out.add(id);
    }
  }
  return [...out].sort((a, b) => a - b);
}

export function describeMotorEnable(state: any, model: string, now = Date.now()): MotorEnableView {
  const regions = activeRegions(state);
  const regionSummary = summarizeSelectedRegions(state, model, regions);
  let controlled: number[] = [];
  let controlError = '';
  try {
    controlled = jointPolicyTargets(state, model, false).map(target => target.motor_id);
  } catch (error: any) {
    controlError = String(error?.message || error);
  }
  const targetCanIds = selectedCanMotorIds(state, model, regions, controlled);
  const targetCanSet = new Set(targetCanIds);
  const allTargetCanEnabled = targetCanIds.length > 0
    && targetCanIds.every(id => describeMotorState(state, id, now).policyEnabled === true);
  const anyEnabled = controlled.some(id => describeMotorState(state, id, now).policyEnabled === true);
  const anyUnselectedCanEnabled = controlled.some(
    id => !targetCanSet.has(id) && describeMotorState(state, id, now).policyEnabled === true,
  );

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

  let enableError = '';
  let plannedCanTargets: any[] = [];
  try {
    plannedCanTargets = jointPolicyTargets(state, model, true, now, regions);
  } catch (error: any) {
    enableError = String(error?.message || error);
  }

  const simSelected = isSimulationExternal(state, model);
  const neckAvailable = hasNeckSubsystem(state, model);
  const neckWanted = neckAvailable && (!regions || regions.has('neck'));
  const neckAnyEnabled = isNeckAnyEnabled(state, model, now);
  const neckAllEnabled = isNeckAllEnabled(state, model, now);
  const neckReady = isNeckReadyToEnable(state, model, now);
  const combinedAnyEnabled = anyEnabled || neckAnyEnabled;
  const wantsCan = targetCanIds.length > 0 || plannedCanTargets.length > 0 || Boolean(enableError);
  const canEnableCan = !wantsCan || (!controlError && !enableError && plannedCanTargets.length > 0);
  const canEnableNeck = !neckWanted || neckAllEnabled || neckReady;
  const hasAnySelectedTarget = wantsCan || neckWanted;

  let reason = '';
  if (!hasAnySelectedTarget) {
    reason = controlError || enableError || '当前所选播放部位没有可使能的电机或颈部舵机';
  } else if (!canEnableCan) {
    reason = controlError || enableError;
  } else if (!canEnableNeck) {
    reason = '颈部舵机未就绪（请先检查「颈部」状态或取消勾选「颈部」部位）';
  }

  const targetMatchesEnabled = hasAnySelectedTarget
    && (targetCanIds.length === 0 ? !anyEnabled : (allTargetCanEnabled && !anyUnselectedCanEnabled))
    && (neckWanted ? neckAllEnabled : !neckAnyEnabled);

  if (!pendingPolicy && !submittingPolicy
      && (policyResult === 'MCU 已确认使能' || policyResult === 'MCU 已确认失能'
       || policyResult === 'MCU 已确认部分使能')) {
    policyResult = !combinedAnyEnabled ? 'MCU 已确认失能'
      : targetMatchesEnabled ? 'MCU 已确认使能' : 'MCU 已确认部分使能';
  }

  const anyPolicyEnabled = controlled.some(id => state.policy?.get(id)?.enabled === true);
  // 安全失能必须始终可抢占（即使有正在进行中的使能请求或待确认使能票据）
  const canClickToDisable = combinedAnyEnabled || pendingPolicy?.enabled === true || submittingEnable;
  const partialMismatchText = combinedAnyEnabled && !targetMatchesEnabled
    ? (neckWanted && !neckAllEnabled && targetCanIds.length > 0 && allTargetCanEnabled && !anyUnselectedCanEnabled
      ? '仅机身已使能（颈部未使能，点击可全部卸力或在「颈部」页单独使能）'
      : (!anyEnabled && neckAnyEnabled
        ? '仅颈部舵机已使能（关闭可全部卸力）'
        : `当前使能范围与所选部位（${regionSummary.scopeText}）不一致，点击可全部失能后按部位重新使能`))
    : '';

  return {
    hidden: simSelected,
    label: regionSummary.label,
    checked: canClickToDisable,
    indeterminate: submittingPolicy || Boolean(pendingPolicy)
      || (combinedAnyEnabled && !targetMatchesEnabled),
    disabled: simSelected || !state.conn.connected
      || (canClickToDisable ? false : (submittingPolicy || Boolean(pendingPolicy) || Boolean(reason))),
    showDisableButton: !simSelected && controlled.length > 0 && Boolean(enableError) && !canClickToDisable && anyPolicyEnabled,
    disableDisabled: !state.conn.connected,
    title: reason || `按当前「播放部位」（${regionSummary.scopeText}）完整使能；关闭时同时失能全部机身电机、关闭重力补偿并卸力颈部`,
    statusText: submittingPolicy ? (policyResult || '正在提交使能请求…')
      : pendingPolicy ? policyResult
      : partialMismatchText
      || reason
      || policyResult,
    warn: Boolean(reason || partialMismatchText),
    anyEnabled,
  };
}

function checkNeckServiceAck(resp: any, label: string, requireAllEnabled = false): string {
  const res = resp?.result;
  const code = Number(res?.status ?? -1);
  if (code !== 0 && code !== 1) {
    const axis = Number(res?.fault_axis ?? 0);
    const fault = Number(res?.fault_code ?? 0);
    const faultSuffix = (axis || fault) ? `, fault=(${axis},${fault})` : '';
    return `${label}失败（status=${code}${faultSuffix}）`;
  }
  if (requireAllEnabled) {
    const mask = Number(res?.enabled_mask ?? 0) & 0xff;
    if (mask !== 0xff) {
      return `${label}未完整使能（enabled_mask=0x${mask.toString(16).padStart(2, '0')}）`;
    }
  }
  return '';
}

function scheduleDefaultSafetyEnable(
  opGen: number,
  model: string,
  connection: number,
  enabledIds: number[],
): void {
  if (!enabledIds.length) return;
  void (async () => {
    const stale = () => (
      opGen !== policyOpGeneration
      || model !== MODEL
      || connection !== getConnectionGeneration()
      || !store.conn.connected
      || store.runtimeMode !== 'bench'
    );
    if (stale()) return;

    // 1) Enable L1 self-collision repulsion field immediately if available & currently off.
    const colView = describeCollisionControl(store, model);
    if (colView.enabled === false && colView.available && !colView.blocked) {
      try {
        await setCollisionEnabled(true);
      } catch {
        /* non-fatal: keep motors enabled even if collision toggle is rejected */
      }
    }
    if (stale()) return;

    // 2) Wait briefly for MCU /motor/state to confirm policy_enabled, then auto-enable gravity
    //    compensation so the robot settles into zero-gravity standby without showing Release Hold.
    const deadline = Date.now() + 4000;
    while (!stale() && Date.now() < deadline) {
      const gravView = describeGravityControl(store, model);
      if (gravView.enabled === null || gravView.enabled === true) return;
      if (!gravView.blocked && !gravView.pending) {
        try {
          await setGravityEnabled(true);
        } catch {
          /* non-fatal: keep motors enabled on topologies where gravity cannot start */
        }
        return;
      }
      const anyConfirmed = enabledIds.some(
        id => describeMotorState(store, id).policyEnabled === true,
      );
      if (anyConfirmed && gravView.blocked && gravView.blocked !== '请先开启整机使能') {
        return;
      }
      await new Promise(resolve => setTimeout(resolve, 80));
    }
  })();
}

export async function setMotorEnabled(enabled: boolean): Promise<void> {
  if (isSimulationExternal(store, MODEL)) return;
  if (enabled && (submittingPolicy || pendingPolicy)) return;
  const opGen = ++policyOpGeneration;
  const model = MODEL;
  const connection = getConnectionGeneration();
  const neckAvailable = hasNeckSubsystem(store, MODEL);
  const neckFresh = Boolean(
    neckAvailable
    && store.neckState?.data
    && Date.now() - Number(store.neckState.at || 0) <= 1500,
  );
  const neckSessionId = neckFresh ? Number(store.neckState?.data?.session_id ?? 0) : 0;

  if (!enabled) {
    // 失能立即递增代次使任何在途使能失效，且三路（软停 / CAN 失能 / 颈部卸力）独立并发执行并逐路上报异常。
    pendingPolicy = null;
    submittingEnable = false;
    stopPolicyIntents(store);
    const errors: string[] = [];
    void stopGravityFeedforward().catch(() => {});

    const stopPromise = bffClient.triggerStop('operator_stop').then((resp) => {
      if (resp?.accepted !== true || resp?.published !== true) {
        errors.push('软停 /control/stop 未实际发布（网关或控制通道不可用）');
      }
    }).catch((err: any) => {
      errors.push(`软停 /control/stop 失败：${String(err?.message || err)}`);
    });

    let targets: any[] = [];
    try {
      targets = jointPolicyTargets(store, MODEL, false);
    } catch (err: any) {
      const msg = String(err?.message || err);
      const isNoOnlineCan = msg === '当前模型没有可控制的在线电机';
      if (!neckAvailable || !isNoOnlineCan) {
        errors.push(`机身 CAN 失能检查失败：${msg}`);
      }
    }

    // 颈部卸力不依赖 /neck/state 新鲜度：固件 OP_DISABLE 明确放行 session_id=0 安全卸力。
    const neckUnloadPromise = neckAvailable
      ? bffClient.callNeckService({
        session_id: neckSessionId,
        op: 2,
        servo_id: 0,
        axis_mask: 0xff,
      }).then((resp) => {
        const ackErr = checkNeckServiceAck(resp, '颈部 8 轴卸力');
        if (ackErr) errors.push(ackErr);
      }).catch((err: any) => {
        errors.push(`颈部 8 轴卸力失败：${String(err?.message || err)}`);
      })
      : Promise.resolve();

    const canDisablePromise = targets.length > 0
      ? (async () => {
        await new Promise(resolve => setTimeout(resolve, 60));
        if (opGen !== policyOpGeneration) return;
        const ticket = await submitPolicy(targets);
        if (opGen !== policyOpGeneration) return;
        if (model !== MODEL || connection !== getConnectionGeneration()) {
          throw new Error('连接或模型已变化，失能请求失效');
        }
        applyPolicySubmission(store, targets, ticket);
        pendingPolicy = {
          enabled: false,
          ticket,
          ids: targets.map(target => target.motor_id),
          deadline: Date.now() + 3000,
          model,
          connection,
        };
      })().catch((err: any) => {
        errors.push(`机身 CAN 失能失败：${String(err?.message || err)}`);
      })
      : Promise.resolve();

    submittingPolicy = true;
    markDirty(DIRTY.STATUS);
    try {
      await Promise.all([stopPromise, neckUnloadPromise, canDisablePromise]);
      if (opGen !== policyOpGeneration) return;
      if (errors.length) {
        policyResult = errors.join('；');
        throw new Error(policyResult);
      }
      policyResult = targets.length > 0
        ? '失能与卸力请求已发送，等待 MCU 确认'
        : '已发送颈部 8 轴卸力请求';
      markDirty(DIRTY.POLICY, DIRTY.STATUS, DIRTY.NECK);
    } finally {
      if (opGen === policyOpGeneration) {
        submittingPolicy = false;
      }
      markDirty(DIRTY.STATUS);
    }
    return;
  }

  let neckEnabledByThisCall = false;
  try {
    const regions = activeRegions(store);
    const neckWanted = neckAvailable && (!regions || regions.has('neck'));
    const neckAlreadyAllEnabled = neckWanted && isNeckAllEnabled(store, MODEL);
    const needEnableNeck = neckWanted && !neckAlreadyAllEnabled;

    let targets: any[] = [];
    let canError: unknown = null;
    try {
      targets = jointPolicyTargets(store, MODEL, true, Date.now(), regions);
    } catch (err) {
      canError = err;
    }

    if (canError) throw canError;
    if (needEnableNeck && !isNeckReadyToEnable(store, MODEL)) {
      throw new Error('颈部舵机未就绪，无法完成所选部位使能（请先检查「颈部」状态或取消勾选「颈部」部位）');
    }
    if (!targets.length && !neckWanted) {
      throw new Error('当前所选播放部位没有可使能的电机或颈部舵机');
    }

    const unprotected = targets.filter(target => isUnprotected(target.motor_id));
    if (unprotected.length
        && !window.confirm(`m${unprotected.map(target => target.motor_id).join('、m')} 的设备限位保护已关闭，确认使能？`)) {
      markDirty(DIRTY.STATUS);
      return;
    }
    if (opGen !== policyOpGeneration) return;
    for (const target of unprotected) target.confirm_unprotected = true;

    submittingPolicy = true;
    submittingEnable = true;

    // 含颈部时先在机身 500Hz 空闲窗口内完成颈部 8 轴使能并强确认，任一环节失败回滚，杜绝半使能。
    if (needEnableNeck) {
      policyResult = '正在使能颈部 8 轴舵机…';
      markDirty(DIRTY.STATUS, DIRTY.NECK);
      const neckResp = await bffClient.callNeckService({
        session_id: neckSessionId,
        op: 1,
        servo_id: 0,
        axis_mask: 0xff,
      });
      if (opGen !== policyOpGeneration || model !== MODEL || connection !== getConnectionGeneration()) {
        if ((Number(neckResp?.result?.enabled_mask ?? 0) & 0xff) !== 0) {
          void bffClient.callNeckService({
            session_id: neckSessionId,
            op: 2,
            servo_id: 0,
            axis_mask: 0xff,
          }).catch(() => {});
        }
        return;
      }
      const ackErr = checkNeckServiceAck(neckResp, '颈部 8 轴使能', true);
      if (ackErr) throw new Error(ackErr);
      neckEnabledByThisCall = true;
      markDirty(DIRTY.NECK, DIRTY.STATUS);
    }

    if (!targets.length) {
      policyResult = '已使能颈部 8 轴舵机';
      markDirty(DIRTY.NECK, DIRTY.STATUS);
      return;
    }

    policyResult = '正在提交机身使能请求…';
    markDirty(DIRTY.STATUS);
    const ticket = await submitPolicy(targets);
    if (opGen !== policyOpGeneration) {
      if (neckEnabledByThisCall) {
        void bffClient.callNeckService({
          session_id: neckSessionId,
          op: 2,
          servo_id: 0,
          axis_mask: 0xff,
        }).catch(() => {});
      }
      return;
    }
    if (model !== MODEL || connection !== getConnectionGeneration()) {
      throw new Error('连接或模型已变化，使能请求失效');
    }
    applyPolicySubmission(store, targets, ticket);
    pendingPolicy = {
      enabled: true,
      ticket,
      ids: targets.map(target => target.motor_id),
      deadline: Date.now() + 3000,
      model,
      connection,
    };
    policyResult = '请求已发送，等待 MCU 确认';
    markDirty(DIRTY.POLICY, DIRTY.STATUS, DIRTY.NECK);
    scheduleDefaultSafetyEnable(
      opGen,
      model,
      connection,
      targets.map(target => target.motor_id),
    );
  } catch (error: any) {
    if (neckEnabledByThisCall) {
      void bffClient.callNeckService({
        session_id: neckSessionId,
        op: 2,
        servo_id: 0,
        axis_mask: 0xff,
      }).catch(() => {});
    }
    if (opGen === policyOpGeneration) {
      policyResult = String(error?.message || error);
    }
    throw error;
  } finally {
    if (opGen === policyOpGeneration) {
      submittingPolicy = false;
      submittingEnable = false;
    }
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
  const ticket = await submitPolicy(targets, { updateOnly: true });
  applyPolicySubmission(store, targets, ticket);
  markDirty(DIRTY.POLICY, DIRTY.STATUS);
  return { applied: targets.length, savedOnly: false };
}

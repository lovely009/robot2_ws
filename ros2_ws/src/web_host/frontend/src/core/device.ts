// 参数查询、失能态方向设置/驱动板保存、设零与故障清除。
import { MODEL, store, markDirty, DIRTY, paramReadState, motorHasDeviceParams } from './store';
import { SYS_CMD, MOTOR_ID_NONE, nsToHeader } from './format';
import { executeConfig, fetchDeviceInfo, isConnected, getConnectionGeneration } from './ros';
import { describeMotorState, policyControlError } from './motor_state';
import { disabledMotorIds } from './control_policy';

let paramReq = (Date.now() & 0x3fffffff) >>> 0;
function nextParamReq(): number {
  paramReq = (paramReq + 1) & 0x3fffffff;
  return paramReq === 0 ? (paramReq = 1) : paramReq;
}

const CONFIG_STATUS = { PENDING: 0, SUCCEEDED: 1, FAILED: 2, BUSY: 3, CONFLICT: 4 };

function formatConfigResult(result: any, label: string) {
  if (!result) return { ok: false, outcome: 'timeout', text: `${label}：服务未返回结果` };
  if (Number(result.status) === CONFIG_STATUS.SUCCEEDED) {
    return { ok: true, result, text: `${label}成功（完成 ${result.completed_targets} 项）` };
  }
  const statusText = Number(result.status) === CONFIG_STATUS.PENDING
    ? '等待设备终态超时（设备可能仍在处理，不能据此判断已回滚）'
    : Number(result.status) === CONFIG_STATUS.BUSY ? '设备忙'
    : Number(result.status) === CONFIG_STATUS.CONFLICT ? 'request_id 冲突' : '设备拒绝';
  const code = Number(result.error_code);
  const codeHint = code === 3
    ? '（该型号/协议不支持此操作）'
    : code === 5
      ? '（设备响应超时）'
      : code === 6
        ? '（事务被中止或结果未确认）'
        : code === 12
          ? '（型号未识别或未绑定）'
          : '';
  return {
    ok: false, outcome: 'failed', result,
    text: `${label}${statusText}：error_code=${result.error_code}${codeHint}，` +
      `失败 ${result.failed_targets} 项 / 完成 ${result.completed_targets} 项`,
  };
}

export function writeResult(key: string, ok: boolean, text: string): void {
  store.results.set(key, { ok, text, t: Date.now() });
  markDirty(DIRTY.PARAMS);
}
export function setParamResult(ok: boolean, text: string): void { writeResult('paramResult', ok, text); }

async function runConfigService(request: Record<string, any>, timeoutMs: number, label: string) {
  try {
    const result = await executeConfig(request, timeoutMs);
    return formatConfigResult(result, label);
  } catch (error: any) {
    return { ok: false, outcome: 'error', text: `${label}：${error?.message || '服务调用失败'}` };
  }
}

async function runSystemCommand(command: number, motorId: number | undefined, timeoutMs: number, label: string) {
  if (![SYS_CMD.REFRESH, SYS_CMD.SET_ZERO, SYS_CMD.CLEAR_FAULT, SYS_CMD.REPORT, SYS_CMD.SAVE_DEVICE].includes(command)) {
    return { ok: false, text: `${label}：未知系统命令`, result: undefined as any };
  }
  if (!isConnected()) { setParamResult(false, '未连接 BFF 网关'); return null; }
  const syncTime = store.controlStates.sourceTimeNs || 0;
  if (command !== SYS_CMD.REPORT && !syncTime) {
    setParamResult(false, '尚未收到 MCU 同步源时间，未发送维护请求');
    return null;
  }
  return runConfigService({
    header: nsToHeader(syncTime),
    session_id: Number(store.configSessionId) || 0,
    request_id: nextParamReq(),
    kind: 1,
    targets: [],
    command,
    motor_id: motorId === undefined ? MOTOR_ID_NONE : motorId,
  }, timeoutMs, label);
}

const zeroRequests = new Set<number>();
const deviceRequests = new Set<number>();

function hostControlBusy(): boolean {
  const host = store.commandStatus.data;
  if (!host) return false;
  if (store.commandStatus.last > 0 && Date.now() - store.commandStatus.last > 2500) return false;
  return ['switching', 'stopping', 'manual', 'trajectory', 'error'].includes(host.mode)
    || Boolean(host.active_controllers?.length)
    || Boolean(host.pending_goal_ids?.length);
}

async function settleAfterConfirm(): Promise<void> {
  const prevAt = store.controlStates.at;
  const deadline = Date.now() + 800;
  while (Date.now() < deadline) {
    await new Promise<void>(resolve => setTimeout(resolve, 40));
    if (!isConnected() || store.controlStates.at > prevAt) return;
  }
}

export function motorZeroError(id: number): string {
  if (!isConnected()) return '未连接 BFF 网关';
  if (store.runtimeMode === 'readonly') return '当前工作台为只读模式';
  if (!Number.isInteger(id) || id < 1 || id > 64) return '请选择有效电机';
  if (deviceRequests.has(id)) return `电机 ${id} 参数事务处理中，请等待设备回执`;
  if (zeroRequests.has(id)) return `电机 ${id} 设零处理中，请等待设备回执`;
  const actual = describeMotorState(store, id);
  const control = store.controlStates.byId.get(id);
  if (!actual.online) return `电机 ${id} 离线或状态超时`;
  if (actual.fault || !control || control.vendor_fault_code || control.control_lifecycle !== 2 || control.policy_enabled
      || control.motion_enabled || control.execution_state !== 1) return `请先失能电机 ${id} 并清除故障，再设零`;
  if (hostControlBusy()) return '请先停止主机关节控制，再设零';
  return '';
}

export function motorDeviceParameterError(id: number): string {
  const error = motorZeroError(id);
  if (error) return error.replaceAll('设零', '设置参数');
  if (store.motors.get(id)?.topo?.protocol !== 1) return '仅 CERB 驱动板支持方向设置与参数保存';
  const pending = policyControlError(store, [id]);
  if (pending) return pending;
  const cache = store.controlStates;
  const state = cache.byId.get(id);
  if (!cache.valid || !state || state.state_age_ms + Date.now() - cache.at > 1500)
    return '请等待新的 MCU 电机反馈';
  if (!cache.sourceTimeNs || !store.configSessionId || String(cache.session) !== String(store.configSessionId)) return '请等待 MCU 同步时间与会话';
  return '';
}

export async function setMotorDirection(id: number, value: number) {
  const error = motorDeviceParameterError(id);
  if (error || ![0, 1].includes(value)) { setParamResult(false, error || '方向值无效'); return; }
  const confirmAt = Date.now();
  if (!window.confirm(`将电机 ${id} 驱动力矩方向设置为 ${value ? 'CCW' : 'CW'}？\n不改变位置坐标、零点或限位。方向为易失参数，驱动板保存不能固化方向。`)) return;
  if (Date.now() - confirmAt >= 300) await settleAfterConfirm();
  const changed = motorDeviceParameterError(id);
  if (changed) { setParamResult(false, changed); return; }
  deviceRequests.add(id);
  setParamResult(true, `电机 ${id} 方向已请求，等待设备回读核验…`);
  try {
    const result = await runConfigService({
      header: nsToHeader(store.controlStates.sourceTimeNs),
      session_id: Number(store.configSessionId) || 0,
      request_id: nextParamReq(),
      kind: 0,
      targets: [{ motor_id: id, field: 5, value }],
      command: 0,
      motor_id: MOTOR_ID_NONE,
    }, 10000, `电机 ${id} 方向设置`);
    setParamResult(result.ok, result.ok ? `电机 ${id} 方向已回读核验；方向易失，断电后需重新设置` : result.text);
  } finally { deviceRequests.delete(id); markDirty(DIRTY.PARAMS); }
}

async function setMotorMitScale(
  id: number,
  field: 6 | 8 | 9 | 10 | 11,
  value: number,
  label: string,
  sdoObj: string,
  unit: string,
): Promise<boolean> {
  const error = motorDeviceParameterError(id);
  let valid = false;
  let rangeHint = '';
  let normalized = value;
  if (field === 10 || field === 11) {
    valid = Number.isFinite(value) && value >= 0.01 && value <= 10.0
      && Math.abs(value * 100 - Math.round(value * 100)) <= 1e-3;
    rangeHint = `${label}须为 0.01..10.00（步进 0.01）`;
    normalized = Math.round(value * 100) / 100;
  } else {
    const maxRaw = field === 8 ? 5000 : 500;
    valid = Number.isInteger(value) && value >= 1 && value <= maxRaw;
    rangeHint = `${label}须为 1..${maxRaw} 整数`;
  }
  if (error || !valid) {
    setParamResult(false, error || rangeHint);
    return false;
  }
  const confirmAt = Date.now();
  if (!window.confirm(`将电机 ${id} 的 ${label}（${sdoObj}）设置为 ${normalized} ${unit}？\n将同步写入驱动板 RAM 并回读核验；如需掉电保持，请点击「保存电机参数」写入驱动板 Flash。`)) {
    return false;
  }
  if (Date.now() - confirmAt >= 300) await settleAfterConfirm();
  const changed = motorDeviceParameterError(id);
  if (changed) { setParamResult(false, changed); return false; }
  deviceRequests.add(id);
  setParamResult(true, `电机 ${id} ${label}已请求，等待设备回读核验…`);
  try {
    const result = await runConfigService({
      header: nsToHeader(store.controlStates.sourceTimeNs),
      session_id: Number(store.configSessionId) || 0,
      request_id: nextParamReq(),
      kind: 0,
      targets: [{ motor_id: id, field, value: normalized }],
      command: 0,
      motor_id: MOTOR_ID_NONE,
    }, 10000, `电机 ${id} ${label}设置`);
    if (!result.ok) {
      setParamResult(false, result.text);
      return false;
    }
    await loadParams();
    setParamResult(true, `电机 ${id} ${label}已回读核验（${normalized} ${unit}）；如需掉电保持请保存电机参数`);
    return true;
  } finally { deviceRequests.delete(id); markDirty(DIRTY.PARAMS); }
}

export async function setMotorNodeId(id: number, newId: number): Promise<boolean> {
  const error = motorDeviceParameterError(id);
  const valid = Number.isInteger(newId) && newId >= 1 && newId <= 64;
  if (error || !valid) {
    setParamResult(false, error || '电机 ID 须为 1..64 整数');
    return false;
  }
  if (newId !== id && store.motors.has(newId)) {
    setParamResult(false, `目标 ID ${newId} 已被当前已发现电机占用，不能重复`);
    return false;
  }
  const confirmAt = Date.now();
  if (!window.confirm(
    `将电机 ${id} 的电机 ID（0x2530）修改为 ${newId}？\n` +
    `将写入驱动板并回读核验；修改后该电机通信 ID 将变为 ${newId}。` +
    '请确认总线上无其他电机使用该 ID；如需掉电保持，请按厂家说明点击「保存电机参数」并重启核对。',
  )) {
    return false;
  }
  if (Date.now() - confirmAt >= 300) await settleAfterConfirm();
  const changed = motorDeviceParameterError(id);
  if (changed) { setParamResult(false, changed); return false; }
  if (newId !== id && store.motors.has(newId)) {
    setParamResult(false, `目标 ID ${newId} 已被当前已发现电机占用，不能重复`);
    return false;
  }
  deviceRequests.add(id);
  setParamResult(true, `电机 ${id} ID 修改为 ${newId} 已请求，等待设备回读核验…`);
  try {
    const result = await runConfigService({
      header: nsToHeader(store.controlStates.sourceTimeNs),
      session_id: Number(store.configSessionId) || 0,
      request_id: nextParamReq(),
      kind: 0,
      targets: [{ motor_id: id, field: 7, value: newId }],
      command: 0,
      motor_id: MOTOR_ID_NONE,
    }, 10000, `电机 ${id} ID 设置`);
    if (!result.ok) {
      setParamResult(false, result.text);
      return false;
    }
    await loadParams();
    if (newId !== id && !store.motors.has(id) && (store.motors.has(newId) || store.paramCache.has(newId))) {
      store.paramCache.delete(id);
      if (store.selectedId === id) {
        store.selectedId = newId;
        markDirty(DIRTY.TOPOLOGY);
      }
    }
    setParamResult(
      true,
      `电机 ${id} ID 已修改为 ${newId} 并回读核验；如需掉电保持请保存电机参数并核对重启后通信 ID`,
    );
    return true;
  } finally { deviceRequests.delete(id); markDirty(DIRTY.PARAMS); }
}

export async function setMotorTMax(id: number, value: number): Promise<boolean> {
  return setMotorMitScale(id, 6, value, 'T_max', '0x2546', 'N·m');
}

export async function setMotorKpMax(id: number, value: number): Promise<boolean> {
  return setMotorMitScale(id, 8, value, 'Kp_max', '0x2544', 'N·m/rad');
}

export async function setMotorKdMax(id: number, value: number): Promise<boolean> {
  return setMotorMitScale(id, 9, value, 'Kd_max', '0x2545', 'N·m·s/rad');
}

export async function setMotorPMax(id: number, value: number): Promise<boolean> {
  return setMotorMitScale(id, 10, value, 'P_max', '0x2542', 'rad');
}

export async function setMotorVMax(id: number, value: number): Promise<boolean> {
  return setMotorMitScale(id, 11, value, 'V_max', '0x2543', 'rad/s');
}

export async function saveMotorDeviceParameters(id: number) {
  const error = motorDeviceParameterError(id);
  if (error) { setParamResult(false, error); return; }
  const confirmAt = Date.now();
  if (!window.confirm(`保存电机 ${id} 的驱动板参数？\n将保存位置上下限、速度、力矩上限与 T_max / Kp_max / Kd_max / P_max / V_max；不保存方向，不写控制板存储。`)) return;
  if (Date.now() - confirmAt >= 300) await settleAfterConfirm();
  const changed = motorDeviceParameterError(id);
  if (changed) { setParamResult(false, changed); return; }
  deviceRequests.add(id);
  setParamResult(true, `电机 ${id} 驱动板保存已请求，等待设备事务终态…`);
  try {
    const result = await runSystemCommand(SYS_CMD.SAVE_DEVICE, id, 10000, `电机 ${id} 驱动板保存`);
    if (!result) return;
    setParamResult(result.ok, result.ok ? `电机 ${id} 已完成发送驱动板保存指令；厂家协议无保存应答，未验证掉电保持` : result.text);
  } finally { deviceRequests.delete(id); markDirty(DIRTY.PARAMS); }
}

export async function setMotorZero(id: number) {
  const error = motorZeroError(id);
  if (error) { setParamResult(false, error); return; }
  const confirmAt = Date.now();
  if (!window.confirm(`将电机 ${id} 的当前位置设为设备零点？\n设备位置限位对应的机械位置会随零点改变，请确认当前姿态与机械行程。`)) return;
  if (Date.now() - confirmAt >= 300) await settleAfterConfirm();
  const changed = motorZeroError(id);
  if (changed) { setParamResult(false, changed); return; }
  zeroRequests.add(id);
  setParamResult(true, `电机 ${id} 设零已请求，等待设备确认…`);
  try {
    const result = await runSystemCommand(SYS_CMD.SET_ZERO, id, 10000, `电机 ${id} 设零`);
    if (!result) return;
    setParamResult(result.ok, result.ok
      ? `电机 ${id} 设零成功（设备已确认），请核对实际位置与机械行程`
      : result.text + (Number(result.result?.error_code) === 5
        ? '；设备零位可能已改变，请核对实际反馈，勿直接重试' : ''));
  } finally { zeroRequests.delete(id); markDirty(DIRTY.PARAMS); }
}

export function onlineMotorIds(): number[] {
  return [...store.motors.keys()]
    .filter(id => Number.isInteger(id) && id >= 1 && id <= 64 && describeMotorState(store, id).online)
    .sort((a, b) => a - b);
}

export function zeroEligibleMotorIds(): { eligible: number[]; skipped: number[]; disabled: number[] } {
  const disabledSet = disabledMotorIds(store, MODEL);
  const eligible: number[] = [];
  const disabled: number[] = [];
  for (const id of onlineMotorIds()) {
    if (disabledSet.has(id)) disabled.push(id);
    else eligible.push(id);
  }
  return { eligible, skipped: [], disabled };
}

export function allMotorsZeroError(ids = zeroEligibleMotorIds().eligible): string {
  if (!isConnected()) return '未连接 BFF 网关';
  if (store.runtimeMode === 'readonly') return '当前工作台为只读模式';
  if (!ids.length) return '暂无支持设备设零的在线电机';
  for (const id of ids) {
    const err = motorZeroError(id);
    if (err) return err;
  }
  return '';
}

export async function setAllMotorsZero(): Promise<boolean> {
  const { eligible: ids, skipped, disabled } = zeroEligibleMotorIds();
  const error = allMotorsZeroError(ids);
  if (error) { setParamResult(false, error); return false; }
  const skipNote = skipped.length
    ? `\n将自动跳过 ${skipped.length} 台不支持设备设零的电机（${skipped.map(id => `m${id}`).join('、')}）。`
    : '';
  const disabledNote = disabled.length
    ? `\n将自动跳过 ${disabled.length} 台配置禁用的电机（${disabled.map(id => `m${id}`).join('、')}）。`
    : '';
  const confirmAt = Date.now();
  if (!window.confirm(
    `将全部 ${ids.length} 台支持设零的在线电机（${ids.map(id => `m${id}`).join('、')}）的当前位置设为设备零点？${skipNote}${disabledNote}\n` +
    '设备位置限位对应的机械位置会随零点改变，请确认当前姿态与机械行程。',
  )) return false;
  if (Date.now() - confirmAt >= 300) await settleAfterConfirm();
  const changed = allMotorsZeroError(ids);
  if (changed) { setParamResult(false, changed); return false; }
  for (const id of ids) zeroRequests.add(id);
  markDirty(DIRTY.PARAMS);
  const succeeded: number[] = [];
  const failed: string[] = [];
  try {
    for (let index = 0; index < ids.length; index++) {
      const id = ids[index]!;
      if (!isConnected()) {
        failed.push(`m${id}（连接已断开）`);
        break;
      }
      setParamResult(true, `一键设零中（${index + 1}/${ids.length}：电机 ${id}）…`);
      const result = await runSystemCommand(SYS_CMD.SET_ZERO, id, 10000, `电机 ${id} 设零`);
      if (result?.ok) {
        succeeded.push(id);
      } else {
        const suffix = Number(result?.result?.error_code) === 5 ? '（设备零位可能已改变，勿直接重试）' : '';
        failed.push(`m${id}：${(result?.text || '未连接') + suffix}`);
      }
    }
  } finally {
    for (const id of ids) zeroRequests.delete(id);
    markDirty(DIRTY.PARAMS);
  }
  const skippedSuffix = skipped.length ? `；已跳过 ${skipped.length} 台不支持设备设零的电机` : '';
  const disabledSuffix = disabled.length ? `；已跳过 ${disabled.length} 台配置禁用电机` : '';
  if (!failed.length && succeeded.length === ids.length) {
    setParamResult(true, `一键设零成功（已确认 ${succeeded.length}/${ids.length} 台），请核对实际位置与机械行程${skippedSuffix}${disabledSuffix}`);
    return true;
  }
  setParamResult(false, `一键设零完成：成功 ${succeeded.length}/${ids.length} 台，失败 ${failed.length} 台（${failed.join('；')}）${skippedSuffix}${disabledSuffix}`);
  return false;
}

export interface MitScaleDefaults {
  tMax: number;
  kpMax: number;
  kdMax: number;
  pMax: number;
  vMax: number;
}

export const DEFAULT_CERB_MIT_SCALES: Record<'r58' | 'r48', MitScaleDefaults> = {
  r58: { tMax: 45, kpMax: 100, kdMax: 20, pMax: 3.14, vMax: 3.14 },
  r48: { tMax: 12, kpMax: 50, kdMax: 10, pMax: 3.14, vMax: 3.14 },
};

export function defaultMitScaleForModel(
  modelName: string | undefined,
): (MitScaleDefaults & { family: 'r58' | 'r48' }) | null {
  const name = String(modelName || '').toLowerCase();
  if (name === 'cerb_r58_101' || /\br58\b|cerb_r58/.test(name)) {
    return { family: 'r58', ...DEFAULT_CERB_MIT_SCALES.r58 };
  }
  if (name === 'cerb_r48_101' || /\br48\b|cerb_r48/.test(name)) {
    return { family: 'r48', ...DEFAULT_CERB_MIT_SCALES.r48 };
  }
  return null;
}

export interface GlobalMitTarget extends MitScaleDefaults {
  id: number;
  model: string;
  family: 'r58' | 'r48';
}

export function globalMitTargetIds(): { eligible: GlobalMitTarget[]; skipped: number[]; disabled: number[] } {
  const disabledSet = disabledMotorIds(store, MODEL);
  const eligible: GlobalMitTarget[] = [];
  const skipped: number[] = [];
  const disabled: number[] = [];
  for (const id of onlineMotorIds()) {
    if (disabledSet.has(id)) {
      disabled.push(id);
      continue;
    }
    const topo = store.motors.get(id)?.topo;
    const defaults = topo?.protocol === 1 && motorHasDeviceParams(id)
      ? defaultMitScaleForModel(topo.model_name)
      : null;
    if (defaults) {
      eligible.push({ id, model: String(topo.model_name || ''), ...defaults });
    } else {
      skipped.push(id);
    }
  }
  return { eligible, skipped, disabled };
}

export function globalMitScaleError(ids = globalMitTargetIds().eligible.map(e => e.id)): string {
  if (!isConnected()) return '未连接 BFF 网关';
  if (store.runtimeMode === 'readonly') return '当前工作台为只读模式';
  if (!ids.length) return '暂无可匹配的在线 CERB 58/48 电机';
  for (const id of ids) {
    const err = motorDeviceParameterError(id);
    if (err) return err;
  }
  return '';
}

export async function applyDefaultMitScalesToAllMotors(): Promise<boolean> {
  const { eligible, skipped, disabled } = globalMitTargetIds();
  const ids = eligible.map(e => e.id);
  const error = globalMitScaleError(ids);
  if (error) { setParamResult(false, error); return false; }

  const r58Ids = eligible.filter(e => e.family === 'r58').map(e => e.id);
  const r48Ids = eligible.filter(e => e.family === 'r48').map(e => e.id);
  const lines: string[] = [];
  if (r58Ids.length) {
    lines.push(`• 58 电机（${r58Ids.length} 台：${r58Ids.map(id => `m${id}`).join('、')}）：T_max=45 N·m、Kp_max=100 N·m/rad、Kd_max=20 N·m·s/rad、P_max=3.14 rad、V_max=3.14 rad/s`);
  }
  if (r48Ids.length) {
    lines.push(`• 48 电机（${r48Ids.length} 台：${r48Ids.map(id => `m${id}`).join('、')}）：T_max=12 N·m、Kp_max=50 N·m/rad、Kd_max=10 N·m·s/rad、P_max=3.14 rad、V_max=3.14 rad/s`);
  }
  const skipNote = skipped.length
    ? `\n将自动跳过 ${skipped.length} 台非 CERB 58/48 电机（${skipped.map(id => `m${id}`).join('、')}）。`
    : '';
  const disabledNote = disabled.length
    ? `\n将自动跳过 ${disabled.length} 台配置禁用的电机（${disabled.map(id => `m${id}`).join('、')}）。`
    : '';
  const confirmAt = Date.now();
  if (!window.confirm(
    `一键下发默认量程并写入驱动板 Flash？\n\n${lines.join('\n')}${skipNote}${disabledNote}\n\n` +
    '将写入驱动板 RAM、自动写入 Flash（SAVE_DEVICE）并回读核验。',
  )) return false;
  if (Date.now() - confirmAt >= 300) await settleAfterConfirm();

  const changed = globalMitScaleError(ids);
  if (changed) { setParamResult(false, changed); return false; }

  for (const id of ids) deviceRequests.add(id);
  markDirty(DIRTY.PARAMS);
  const allTargets = eligible.flatMap(e => [
    { motor_id: e.id, field: 6 as const, value: e.tMax },
    { motor_id: e.id, field: 8 as const, value: e.kpMax },
    { motor_id: e.id, field: 9 as const, value: e.kdMax },
    { motor_id: e.id, field: 10 as const, value: e.pMax },
    { motor_id: e.id, field: 11 as const, value: e.vMax },
  ]);
  const MAX_TARGETS_PER_REQ = 16;
  const chunks: typeof allTargets[] = [];
  for (let i = 0; i < allTargets.length; i += MAX_TARGETS_PER_REQ) {
    chunks.push(allTargets.slice(i, i + MAX_TARGETS_PER_REQ));
  }
  let totalCompleted = 0;
  const ramErrors: string[] = [];
  let flashSaved = 0;
  const flashErrors: string[] = [];
  try {
    for (let batchIdx = 0; batchIdx < chunks.length; batchIdx++) {
      const chunk = chunks[batchIdx]!;
      if (!isConnected()) {
        ramErrors.push('连接已断开');
        break;
      }
      setParamResult(true, `一键下发默认量程中（第 ${batchIdx + 1}/${chunks.length} 批，共 ${allTargets.length} 项）…`);
      const timeoutMs = Math.min(30000, Math.max(10000, chunk.length * 1500));
      const res = await runConfigService({
        header: nsToHeader(store.controlStates.sourceTimeNs),
        session_id: Number(store.configSessionId) || 0,
        request_id: nextParamReq(),
        kind: 0,
        targets: chunk,
        command: 0,
        motor_id: MOTOR_ID_NONE,
      }, timeoutMs, `默认量程第 ${batchIdx + 1}/${chunks.length} 批`);
      totalCompleted += Number(res.result?.completed_targets) || 0;
      if (!res.ok) ramErrors.push(res.text);
    }

    if (!ramErrors.length) {
      for (let idx = 0; idx < eligible.length; idx++) {
        const entry = eligible[idx]!;
        if (!isConnected()) {
          flashErrors.push(`m${entry.id}（连接已断开）`);
          break;
        }
        setParamResult(true, `正在写入驱动板 Flash（${idx + 1}/${eligible.length}：电机 ${entry.id}）…`);
        const saveRes = await runSystemCommand(SYS_CMD.SAVE_DEVICE, entry.id, 10000, `电机 ${entry.id} 写入 Flash`);
        if (saveRes?.ok) flashSaved++;
        else flashErrors.push(`m${entry.id}：${saveRes?.text || '未连接'}`);
      }
    }
  } finally {
    for (const id of ids) deviceRequests.delete(id);
    markDirty(DIRTY.PARAMS);
  }
  if (totalCompleted > 0) await loadParams();
  const skippedSuffix = skipped.length ? `；已跳过 ${skipped.length} 台非 CERB 58/48 电机` : '';
  const disabledSuffix = disabled.length ? `；已跳过 ${disabled.length} 台配置禁用电机` : '';
  if (!ramErrors.length && !flashErrors.length) {
    setParamResult(
      true,
      `已一键下发默认量程并写入 Flash（${eligible.length} 台 CERB 电机：58=${r58Ids.length} 台 [45/100/20]、48=${r48Ids.length} 台 [12/50/10]，已回读核验）${skippedSuffix}${disabledSuffix}`,
    );
    return true;
  }
  if (ramErrors.length) {
    setParamResult(false, `一键下发默认量程失败（已完成 ${totalCompleted}/${allTargets.length} 项，未写入 Flash：${ramErrors.join('；')}）`);
    return false;
  }
  setParamResult(false, `默认量程已写入 RAM，但驱动板 Flash 保存部分失败（成功 ${flashSaved}/${eligible.length} 台：${flashErrors.join('；')}）${skippedSuffix}${disabledSuffix}`);
  return false;
}

export async function loadParams() {
  if (!isConnected()) return;
  setParamResult(true, '读取中…');
  try {
    await fetchDeviceInfo(0);
  } catch (error: any) {
    setParamResult(false, `读取失败：${error?.message || '未收到 device_info——固件/agent 未就绪？'}`);
    return;
  }
  const allIds = [...store.paramCache.keys()];
  const supported = allIds.filter(id => motorHasDeviceParams(id));
  const unsupportedCount = allIds.length - supported.length;
  const states = supported.map(id => ({ id, ...paramReadState(id) }));
  const missing = states.filter(state => state.usable < 12);
  if (!allIds.length || missing.length) {
    setParamResult(false, `参数读取不完整：${allIds.length ? missing.map(state => `电机 ${state.id}（${state.usable}/12 项）`).join('、') : '没有电机参数'}。` +
      '请检查电机型号识别和设备回读；ID/T_max/Kp_max/Kd_max/P_max/V_max 需要新版固件与桥接支持。收到报告不代表已读到有效参数。');
    return;
  }
  if (!states.length) {
    setParamResult(true, `已发现 ${unsupportedCount} 台软件限位电机（无驱动板参数对象）。`);
    return;
  }
  const withDev = states.filter(state => state.device === 12).length;
  const skippedSuffix = unsupportedCount ? `；另有 ${unsupportedCount} 台无驱动板参数（如 Vaxor）已跳过` : '';
  setParamResult(true, `已收到 ${states.length} 台有效参数：${withDev} 台完整驱动板回读，` +
    `${states.length - withDev} 台含固件记录回落值${skippedSuffix}。`);
}

export async function refreshMotorParams() {
  if (!isConnected()) return;
  const ids = [...new Set([...store.motors.keys(), ...store.paramCache.keys()])].sort((a, b) => a - b);
  const id = ids.includes(store.selectedId) ? store.selectedId : ids[0];
  if (id === undefined) { setParamResult(false, '尚未发现电机，无法回读参数'); return; }
  if (!motorHasDeviceParams(id)) {
    setParamResult(true, '读取中…');
    try {
      await fetchDeviceInfo(0);
    } catch (error: any) {
      setParamResult(false, `读取失败：${error?.message || '未收到 device_info——固件/agent 未就绪？'}`);
      return;
    }
    setParamResult(true, `电机 ${id} 为软件限位协议（无驱动板参数对象），无需驱动板回读。`);
    return;
  }
  setParamResult(true, `正在回读电机 ${id} 的驱动板参数…`);
  const request = await runSystemCommand(SYS_CMD.REFRESH, id, 6000, '电机参数回读');
  if (!request) return;
  if (!request.ok) {
    setParamResult(false, request.result?.error_code === 12
      ? `电机 ${id} 尚未识别型号或未绑定，固件拒绝回读（error_code=12）。请先检查设备身份读取与型号绑定。`
      : request.text);
    return;
  }
  await loadParams();
}

export async function clearMotorFault(id: number) {
  if (!isConnected()) return;
  const ok = window.confirm(
    `清除电机 ${id} 的故障锁存？\n\n` +
    '· 仅在该台非运动态受理（运动中会被固件拒绝）\n' +
    '· 身份冲突锁存（跨总线/协议身份不符）无法清除，会被固件拒绝\n' +
    '· 设备参数未初始化会触发一次回读重比对\n' +
    '· 清完仍须显式使能 + 新的完整快照/轨迹才可能回运动');
  if (!ok) return;

  setParamResult(true, `电机 ${id} 故障清除已请求…`);
  const result = await runSystemCommand(SYS_CMD.CLEAR_FAULT, id, 10000, `电机 ${id} 故障清除`);
  if (!result) return;
  if (!result.ok) { setParamResult(false, result.text); return; }
  setParamResult(true, `电机 ${id} 故障清除已受理：厂家故障需设备状态帧回报 ` +
    'fault_active=false 才收敛到 READY_DISABLED，届时再显式使能');
  await loadParams();
}

export const FIRMWARE_FIELDS = [
  'system.agent_ping_hz', 'system.motion_report_hz',
  'system.status_report_hz', 'system.imu_report_hz',
  'system.temperature_report_hz', 'system.motor_command_hz',
] as const;

export const FIRMWARE_FIELD_OPTIONS: Record<(typeof FIRMWARE_FIELDS)[number], readonly number[]> = {
  'system.agent_ping_hz': [1, 2, 5, 10],
  'system.motion_report_hz': [10, 20, 25, 40, 50, 100, 200],
  'system.status_report_hz': [1, 2, 5, 10, 20, 25, 50],
  'system.imu_report_hz': [1, 2, 5, 10, 20, 50, 100, 200],
  'system.temperature_report_hz': [1, 2, 4, 5, 10, 20],
  'system.motor_command_hz': [50, 100, 125, 200, 250, 500, 1000],
};

export const FIRMWARE_FIELD_DEFAULTS: Record<(typeof FIRMWARE_FIELDS)[number], number> = {
  'system.agent_ping_hz': 1,
  'system.motion_report_hz': 50,
  'system.status_report_hz': 10,
  'system.imu_report_hz': 20,
  'system.temperature_report_hz': 2,
  'system.motor_command_hz': 500,
};

async function waitFirmwareReport(after = -1) {
  const started = Date.now();
  const session = store.configSessionId;
  const generation = getConnectionGeneration();
  while (Date.now() - started < 3000) {
    if (!isConnected() || getConnectionGeneration() !== generation ||
        (session !== null && store.configSessionId !== session)) throw new Error('固件配置连接或会话已更换');
    const report = store.firmwareReport;
    if (report.values && report.seq > after && Date.now() - report.at < 1000) return report;
    await new Promise(resolve => setTimeout(resolve, 50));
  }
  throw new Error('未收到新的固件参数 topic 回读，请确认控制板固件版本');
}

export async function readFirmwareParameter(name: string): Promise<number | boolean> {
  const report = await waitFirmwareReport();
  if (name === 'system.unsaved') return report.unsaved;
  if (name === 'system.can_nominal_kbps') return 1000;
  if (name === 'system.can_data_kbps') return 5000;
  const field = FIRMWARE_FIELDS.indexOf(name as any);
  if (field < 0) throw new Error(`未知固件参数 ${name}`);
  return report.values![field]!;
}

export async function writeFirmwareParameters(
  updates: Partial<Record<(typeof FIRMWARE_FIELDS)[number], number>>,
): Promise<Record<string, number>> {
  if (!isConnected()) throw new Error('未连接 BFF 网关');
  if (store.runtimeMode !== 'bench') throw new Error('当前为只读模式，请先申请控制权');
  const targets: Array<{ motor_id: number; field: number; value: number }> = [];
  let touchesMotorCmdHz = false;
  for (const [name, raw] of Object.entries(updates)) {
    const field = FIRMWARE_FIELDS.indexOf(name as any);
    if (field < 0) throw new Error(`未知固件参数 ${name}`);
    const hz = Number(raw);
    if (!Number.isInteger(hz) || hz < 1 || hz > 1000 || 1000 % hz !== 0) {
      throw new Error(`${name} 必须为能整除 1000 的整数频率`);
    }
    if (name === 'system.motor_command_hz') touchesMotorCmdHz = true;
    targets.push({ motor_id: MOTOR_ID_NONE, field, value: hz });
  }
  if (!targets.length) {
    const cur = await waitFirmwareReport();
    return Object.fromEntries(FIRMWARE_FIELDS.map((n, i) => [n, cur.values![i]!]));
  }
  const seqBefore = store.firmwareReport.seq;
  const res = await runConfigService({
    header: nsToHeader(store.controlStates.sourceTimeNs),
    session_id: Number(store.configSessionId) || 0,
    request_id: nextParamReq(),
    kind: 2,
    targets,
    command: 0,
    motor_id: MOTOR_ID_NONE,
  }, 5000, '固件频率设置');
  if (!res.ok) {
    const status = Number(res.result?.status);
    if (touchesMotorCmdHz && status === 2) {
      throw new Error('修改电机控制频率须先失能全部电机');
    }
    throw new Error(res.text);
  }
  const report = await waitFirmwareReport(seqBefore);
  return Object.fromEntries(FIRMWARE_FIELDS.map((n, i) => [n, report.values![i]!]));
}

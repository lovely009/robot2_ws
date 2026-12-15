import { FAULT_NAMES, headerStampNs } from './format';

// MCU 控制快照是授权事实；页面草稿与旧运行态保持独立。
export const CONTROL_LIFECYCLE: Record<number, string> = {
  0: '未知', 1: '未配置', 2: '就绪 · 未使能', 3: '活动 · 已使能', 4: '已终止',
  10: '配置中', 13: '使能中', 14: '失能中', 15: '错误处理中',
};
export const EXECUTION = ['未知', '空闲', '保持', '快照控制', '执行轨迹', '软停', '驱动使能中', '驱动失能中'];
const uint = (v: any, max = 0xFFFFFFFF): boolean => Number.isSafeInteger(v) && v >= 0 && v <= max;

export interface ControlStateCache {
  seen: boolean;
  valid: boolean;
  at: number;
  session: number;
  sourceTimeNs: number;
  sequence: number;
  stopGeneration?: number;
  byId: Map<number, any>;
}

export function createControlStateCache(): ControlStateCache {
  return { seen: false, valid: false, at: 0, session: 0, sourceTimeNs: 0, sequence: 0, byId: new Map() };
}

export function applyControlState(cache: ControlStateCache, message: any, now = Date.now()): boolean {
  cache.seen = true;
  const invalid = () => { cache.valid = false; return false; };
  if (!message || message.schema_version !== 8 || !uint(message.session_id, Number.MAX_SAFE_INTEGER)
      || !message.session_id || !uint(message.sequence) || !Array.isArray(message.motors)
      || message.motors.length > 37 || !Number.isFinite(now)) return invalid();
  if (cache.session && message.session_id < cache.session) return false;
  if (cache.session === message.session_id) {
    const advance = (message.sequence - cache.sequence) >>> 0;
    if (!advance || advance >= 0x80000000) return false;
  }
  const byId = new Map<number, any>();
  for (const s of message.motors) {
    if (!s || !uint(s.motor_id, 65535) || byId.has(s.motor_id)
        || !Number.isInteger(s.control_lifecycle) || !(s.control_lifecycle in CONTROL_LIFECYCLE)
        || !uint(s.execution_state, 7) || typeof s.online !== 'boolean'
        || typeof s.policy_enabled !== 'boolean' || typeof s.motion_enabled !== 'boolean'
        || !uint(s.state_age_ms) || !uint(s.unified_fault_code, 65535)
        || !uint(s.vendor_fault_code) || !uint(s.last_failure_reason, 65535)
        || !uint(s.policy_generation)) return invalid();
    byId.set(s.motor_id, { ...s });
  }
  const sourceTimeNs = headerStampNs(message);
  const stopGeneration = uint(message.stop_generation) ? Number(message.stop_generation) : undefined;
  Object.assign(cache, {
    valid: true, at: now, session: message.session_id,
    sourceTimeNs: sourceTimeNs > 0 ? sourceTimeNs : 0,
    sequence: message.sequence, stopGeneration, byId,
  });
  return true;
}

export interface MotorStateView {
  protocol: string;
  online: boolean;
  active: boolean;
  fault: number;
  vendorFaultCode: number;
  connection: string;
  lifecycle: string;
  execution: string;
  health: string;
  canCommand: boolean | null;
  policyEnabled: boolean | null;
  generation: number | null;
}

function formatVendorFaultCode(code: number): string {
  return `0x${code.toString(16).toUpperCase().padStart(4, '0')}`;
}

function formatFaultHealth(fault: number, vendorFaultCode: number): string {
  if (!fault && !vendorFaultCode) return '正常';
  const label = fault ? (FAULT_NAMES[fault] || String(fault)) : (FAULT_NAMES[2] || '厂家');
  return vendorFaultCode > 0 ? `故障：${label} (${formatVendorFaultCode(vendorFaultCode)})` : `故障：${label}`;
}

export function describeMotorState(state: any, id: number, now = Date.now()): MotorStateView {
  const cache = state.controlStates, row = state.motors.get(id) || {}, st = row.status || {}, topo = row.topo || {};
  if (cache?.seen) {
    const s = cache.byId.get(id), age = now - cache.at;
    const fresh = Boolean(state.conn.connected && cache.valid && s && age >= 0 && age <= 2500);
    const feedbackFresh = fresh && s.state_age_ms + age <= 1500;
    const online = fresh && s.online;
    const fault = Number(s?.unified_fault_code || 0);
    const vendorFaultCode = Number(s?.vendor_fault_code || 0);
    const hasFault = Boolean(fault || vendorFaultCode);
    const active = Boolean(state.conn.connected && online && s.control_lifecycle === 3 && s.policy_enabled && !hasFault);
    return {
      protocol: 'MCU 状态', online: Boolean(online), active, fault, vendorFaultCode,
      connection: !state.conn.connected ? '未连接' : !fresh ? '状态超时' : !s.online ? '离线' : (!feedbackFresh && !hasFault) ? '反馈超时' : '在线',
      lifecycle: !fresh ? '状态待更新' : hasFault ? '故障' : CONTROL_LIFECYCLE[s.control_lifecycle],
      execution: fresh ? EXECUTION[s.execution_state] : '未知',
      health: formatFaultHealth(fault, vendorFaultCode),
      canCommand: active && s.state_age_ms + age <= 500,
      policyEnabled: fresh ? s.policy_enabled : null,
      generation: fresh ? s.policy_generation : null,
    };
  }
  const age = now - (row.statusAt ?? now), fresh = age >= 0 && age <= 2500;
  const online = Boolean(state.conn.connected && fresh && (st.online ?? topo.online));
  const raw = st.lifecycle ?? topo.lifecycle;
  const fault = Number(st.unified_fault_code || 0);
  const vendorFaultCode = Number(st.vendor_fault_code || 0);
  const hasFault = Boolean(fault || vendorFaultCode);
  const names = ['未发现', '未配置', '配置中', '就绪 · 使能待确认', '活动（旧版）', '软停', '故障', '配置冲突', '离线'];
  const motion = row.motion || {};
  return {
    protocol: '旧版状态', online, active: online && raw === 4 && !hasFault, fault, vendorFaultCode,
    connection: !state.conn.connected ? '未连接' : !fresh ? '状态超时' : online ? '在线' : '离线',
    lifecycle: !fresh ? '状态待更新' : hasFault ? '故障' : (names[raw] || '未知'),
    execution: raw === 5 ? '软停' : raw === 4 ? (motion.target_source === 2 ? '轨迹归属（旧版）' : '控制中（旧版）') : '未知',
    health: formatFaultHealth(fault, vendorFaultCode), canCommand: null, policyEnabled: null, generation: null,
  };
}

export function controlTargetsError(state: any, ids: number[], now = Date.now()): string {
  const intentError = policyControlError(state, ids, now);
  if (intentError) return intentError;
  if (!state.controlStates?.seen) return '';
  const blocked = ids.filter(id => !describeMotorState(state, Number(id), now).canCommand);
  return blocked.length ? `MCU 未确认 m${blocked.join('、m')} 控制已使能、在线且反馈新鲜` : '';
}

// 成功回执与当前 MCU 状态必须同时属于这次人工意图。
export function policyRequestState(state: any, ticket: any, ids: number[], enabled: boolean, now = Date.now()) {
  const views = ids.map(id => describeMotorState(state, id, now));
  if (!enabled) return { confirmed: views.every(view => view.policyEnabled === false), error: '' };
  if (String(state.controlStates.session) !== String(ticket.session_id)) return { confirmed: false, error: 'MCU 会话已变化，请重新使能' };
  if (views.some(view => (view.generation ?? 0) > ticket.policy_generation)) return { confirmed: false, error: '使能策略已被更新，请重新确认后播放' };
  const receipt = state.configResults.get(ticket.request_id);
  const matching = receipt && String(receipt.session_id) === String(ticket.session_id)
    && receipt.intent_id === ticket.intent_id && Number(receipt.request_id) === ticket.request_id
    && Number(receipt.kind) === 2 && Number(receipt.command) === 0;
  if (matching && [2, 3, 4].includes(Number(receipt.status))) {
    const label = ({ 2: '设备拒绝', 3: '设备忙', 4: '请求冲突' } as Record<number, string>)[Number(receipt.status)];
    return {
      confirmed: false,
      error: `使能${label}：error_code=${receipt.error_code}，`
        + `失败 ${receipt.failed_targets} 项 / 完成 ${receipt.completed_targets} 项`,
    };
  }
  const rejected = ids
    .map(id => ({ id: Number(id), policy: state.policy?.get(Number(id)) }))
    .filter(({ policy }) => policy && policy.requestId === ticket.request_id
      && policy.receipt != null && Number(policy.receipt) !== 0);
  if (rejected.length) {
    const detail = rejected.map(({ id, policy }) => `m${id}(reason=${policy.receipt})`).join('、');
    return { confirmed: false, error: `使能被设备拒绝：${detail}` };
  }
  return { confirmed: views.every(view => view.canCommand && view.generation === ticket.policy_generation), error: '' };
}

// 同一请求的全部电机共享 intent；停止后迟到票据不能恢复该意图。
export function beginPolicyIntent(state: any, targets: any[]) {
  const intent = {
    ids: targets.map(target => target.motor_id), enabled: targets.some(target => target.enabled),
    ticket: null as any, error: '', confirmed: false,
  };
  for (const id of intent.ids) state.policy.set(id, { ...state.policy.get(id), intent, confirmed: false });
  return intent;
}

export function acceptPolicyTicket(state: any, intent: any, ticket: any) {
  if (intent.error) throw new Error(intent.error);
  if (intent.ids.some((id: number) => state.policy.get(id)?.intent !== intent)) throw new Error('使能意图已被替换');
  intent.ticket = ticket;
}

export function failPolicyIntent(_state: any, intent: any, error: any) {
  intent.error = String(error?.message || error);
}

export function applyPolicySubmission(state: any, targets: any[], ticket: any) {
  for (const target of targets) {
    const intent = state.policy.get(target.motor_id)?.intent;
    if (intent?.error) throw new Error(intent.error);
    if (intent && intent.ticket !== ticket) throw new Error('使能意图已被替换');
  }
  for (const target of targets) {
    const previous = state.policy.get(target.motor_id) || {};
    state.policy.set(target.motor_id, {
      ...previous, ...(target.enabled ? target : {}), enabled: target.enabled,
      requestId: ticket.request_id, generation: ticket.policy_generation, receipt: null,
    });
  }
}

export function confirmPolicyIntent(state: any, ids: number[], ticket: any) {
  for (const id of ids) {
    const policy = state.policy.get(id);
    const intent = policy?.intent;
    if (intent?.ticket === ticket && !intent.error) {
      policy.confirmed = true;
      intent.confirmed = true;
    }
  }
}

export function stopPolicyIntents(state: any) {
  for (const policy of state.policy.values()) {
    if (policy.intent && !policy.intent.confirmed) policy.intent.error = '已停止，请重新提交人工使能';
  }
}

export function applyPolicyReceipt(state: any, message: any): boolean {
  const policy = state.policy.get(message.motor_id);
  if (!policy || policy.requestId !== message.request_id) return false;
  policy.receipt = message.reason;
  return true;
}

export function policyControlError(state: any, ids: number[], now = Date.now()): string {
  for (const rawId of ids) {
    const id = Number(rawId);
    const policy = state.policy?.get(id);
    const intent = policy?.intent;
    if (!intent || intent.confirmed || policy?.confirmed) continue;
    if (intent.error) return intent.error;
    if (intent.ticket) {
      const outcome = policyRequestState(state, intent.ticket, [id], intent.enabled, now);
      if (outcome.error) return outcome.error;
      if (outcome.confirmed) {
        if (policy) policy.confirmed = true;
        if (intent.ids.every((memberId: number) => state.policy?.get(Number(memberId))?.confirmed)) {
          intent.confirmed = true;
        }
        continue;
      }
    }
    return '本次使能/失能尚未确认，请等待对应 MCU 回执';
  }
  return '';
}

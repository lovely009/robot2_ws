// 纯意图下发 + 后端 telemetry:playback 状态消费（不再在浏览器内做轨迹规划与轮询）。
import { MODEL, markDirty, DIRTY, store } from './store';
import { pub, isConnected } from './ros';
import { stopPolicyIntents } from './motor_state';
import { type BodyRegion } from './live_robot_follow';
import { BffHttpError, bffClient } from '../api/bff_client';

const RETURN_ZERO_SPEED_RAD_S = 0.4;
const RETURN_ZERO_MIN_MS = 2000;
const RETURN_ZERO_MAX_MS = 10000;
const ZERO_EPS_RAD = 0.005;

const ACTIVE_BACKEND_PHASES = new Set([
  'preflight',
  'converting',
  'aligning',
  'playing',
  'returning',
  'canceling',
]);

export function computeReturnZeroDurationMs(positions: number[]): number {
  let maxAbs = 0;
  for (const v of positions) {
    if (Number.isFinite(v)) maxAbs = Math.max(maxAbs, Math.abs(v));
  }
  if (maxAbs < ZERO_EPS_RAD) return 1000;
  return Math.min(RETURN_ZERO_MAX_MS, Math.max(RETURN_ZERO_MIN_MS, Math.ceil((maxAbs / RETURN_ZERO_SPEED_RAD_S) * 1000)));
}

export function trajectoryWindowResult(state: any, tid: number, durationMs: number): 'waiting' | 'done' | 'canceled' {
  if (!state || state.trajectory_id !== tid) return 'waiting';
  if (!state.active && state.completed && state.elapsed_ms >= durationMs) return 'done';
  return state.active ? 'waiting' : 'canceled';
}

export function loadSeries(document_: any) {
  if (!document_ || typeof document_ !== 'object') throw new Error('不是 JSON 对象');
  if (document_.interpolation !== undefined && !['monotone', 'linear'].includes(document_.interpolation)) {
    throw new Error('动作插值模式只能为 monotone 或 linear');
  }
  const ids: number[] = [...new Set<number>((document_.target_ids || []).map(Number))];
  if (!ids.length) throw new Error('动作缺 target_ids');
  const buckets = new Map<number, Record<number, [number, number, number]>>();
  for (const point of document_.points || []) {
    const id = Number(point.motor_id);
    if (!ids.includes(id)) continue;
    const t = Math.round(Number(point.time_from_start_ms));
    if (!Number.isFinite(t)) throw new Error('路点缺 time_from_start_ms');
    const effort = point.effort !== undefined ? point.effort : (point.torque || 0);
    if (!buckets.has(t)) buckets.set(t, {});
    buckets.get(t)![id] = [
      Number(point.position), Number(point.velocity || 0), Number(effort),
    ];
  }
  const zero = Object.fromEntries(ids.map((id) => [id, [0, 0, 0]])) as Record<number, [number, number, number]>;
  const steps: { t: number; vals: Record<number, [number, number, number]> }[] = [];
  for (const t of [...buckets.keys()].sort((a, b) => a - b)) {
    const vals = { ...(steps.length ? steps[steps.length - 1]!.vals : zero) };
    Object.assign(vals, buckets.get(t));
    steps.push({ t, vals });
  }
  if (!steps.length) throw new Error('动作没有路点');
  return { ids, steps, interpolation: (document_.interpolation ?? 'monotone') as string };
}

const player = {
  runId: '',
  phase: 'idle' as 'idle' | 'running' | 'done' | 'error',
  rawPhase: 'idle',
  detail: '',
  error: '',
  name: '',
  source: '',
  ownerId: '',
  loop: false,
  speed: 1,
  round: 0,
  progress: 0,
};

const playbackListeners = new Set<(snap: ReturnType<typeof playbackSnapshot>) => void>();

export function subscribePlayback(
  listener: (snap: ReturnType<typeof playbackSnapshot>) => void,
): () => void {
  playbackListeners.add(listener);
  return () => { playbackListeners.delete(listener); };
}

function announce() {
  markDirty(DIRTY.TRAJ);
  if (playbackListeners.size) {
    const snap = playbackSnapshot();
    for (const listener of [...playbackListeners]) {
      try { listener(snap); } catch {}
    }
  }
}

function applyBackendStatus(data: Record<string, any> | null | undefined): void {
  if (!data || typeof data !== 'object') return;
  const rawPhase = String(data.phase || 'idle');
  player.runId = String(data.run_id || '');
  player.rawPhase = rawPhase;
  player.name = String(
    data.action_name
      || (data.kind === 'return_to_standard'
        ? '标准姿态'
        : data.kind === 'return_to_zero'
          ? '标定零位'
          : ''),
  );
  player.source = String(data.source || '');
  player.ownerId = String(data.owner_id || '');
  player.loop = Boolean(data.loop);
  player.speed = Number(data.speed || 1) || 1;
  player.round = Number(data.round || 0) || 0;
  player.progress = Number(data.progress || 0) || 0;
  player.detail = String(data.detail || '');
  if (ACTIVE_BACKEND_PHASES.has(rawPhase)) {
    player.phase = 'running';
    player.error = '';
  } else if (rawPhase === 'done') {
    player.phase = 'done';
    player.error = '';
  } else if (rawPhase === 'canceled') {
    player.phase = 'idle';
    player.error = '';
    if (!player.detail) player.detail = '已取消播放并保持当前位置';
  } else if (rawPhase === 'error') {
    player.phase = 'error';
    player.error = String(data.error_message || data.detail || '播放失败');
  } else {
    player.phase = 'idle';
    player.error = '';
  }
  announce();
}

export function ingestPlaybackStatus(data: unknown): void {
  if (data && typeof data === 'object') {
    applyBackendStatus(data as Record<string, any>);
  }
}

function extractErrorDetail(err: unknown): { code: string; message: string; unprotectedIds: number[] } {
  if (err instanceof BffHttpError) {
    const detail = err.payload?.detail && typeof err.payload.detail === 'object'
      ? err.payload.detail
      : (err.payload || {});
    const code = String(detail.code || '');
    const message = String(detail.error || detail.message || err.message || '播放请求失败');
    const unprotectedIds = Array.isArray(detail.unprotected_motor_ids)
      ? detail.unprotected_motor_ids.map(Number).filter((n: number) => Number.isInteger(n) && n > 0)
      : [];
    return { code, message, unprotectedIds };
  }
  return { code: '', message: err instanceof Error ? err.message : String(err), unprotectedIds: [] };
}

function confirmUnprotectedMotors(ids: number[], actionLabel: string): boolean {
  const promptText = `m${ids.join('、m')} 的设备侧限位保护当前是关闭的：\n\n`
    + `这些关节没有任何限位在执行（含看门狗自锁）。确认继续${actionLabel}吗？`;
  return Boolean(globalThis.window?.confirm?.(promptText));
}

export async function playAction(
  name: string,
  options: {
    loop: boolean;
    returnToZero?: boolean;
    speed?: number;
    regions?: ReadonlySet<BodyRegion>;
    preempt?: boolean;
    confirmUnprotected?: boolean;
  } = { loop: false },
): Promise<void> {
  if (!isConnected()) {
    player.phase = 'error';
    player.error = '未连接 BFF 网关';
    announce();
    return;
  }
  const speed = options.speed ?? 1;
  if (!Number.isFinite(speed) || speed <= 0) {
    player.phase = 'error';
    player.error = '播放速度必须为正数';
    announce();
    return;
  }
  const regions = options.regions ? [...options.regions] : [];
  const baseBody = {
    action_name: name,
    model: MODEL,
    speed,
    loop: Boolean(options.loop),
    return_to_zero: options.returnToZero ?? true,
    regions,
    preempt: Boolean(options.preempt),
    confirm_unprotected: Boolean(options.confirmUnprotected),
  };

  player.phase = 'running';
  player.rawPhase = 'preflight';
  player.name = name;
  player.loop = baseBody.loop;
  player.speed = speed;
  player.error = '';
  player.detail = `请求播放 ${name}…`;
  announce();

  try {
    let res = await bffClient.startPlayback(baseBody);
    applyBackendStatus(res.status);
  } catch (err) {
    const info = extractErrorDetail(err);
    if (info.code === 'unprotected_motors' && info.unprotectedIds.length && !baseBody.confirm_unprotected) {
      if (confirmUnprotectedMotors(info.unprotectedIds, '播放')) {
        try {
          const retry = await bffClient.startPlayback({ ...baseBody, confirm_unprotected: true });
          applyBackendStatus(retry.status);
          return;
        } catch (retryErr) {
          const rinfo = extractErrorDetail(retryErr);
          player.phase = 'error';
          player.error = rinfo.message;
          announce();
          return;
        }
      }
      player.phase = 'error';
      player.error = '已取消（限位保护未确认）';
      announce();
      return;
    }
    player.phase = 'error';
    player.error = info.message;
    announce();
  }
}

interface ReturnPoseOptions {
  regions?: ReadonlySet<BodyRegion>;
  jointNames?: readonly string[];
  label?: string;
  preempt?: boolean;
  confirmUnprotected?: boolean;
}

async function dispatchReturnPose(
  kind: 'zero' | 'standard',
  options?: ReturnPoseOptions,
): Promise<void> {
  const defaultLabel = kind === 'standard' ? '标准姿态' : '标定零位';
  const actionLabel = options?.label?.trim() || defaultLabel;
  if (!isConnected()) {
    player.phase = 'error';
    player.error = '未连接 BFF 网关';
    announce();
    return;
  }
  let regions: string[] = [];
  let joint_names: string[] = [];
  if (options?.jointNames) {
    joint_names = [...new Set(options.jointNames.map((n) => String(n).trim()).filter(Boolean))];
    if (!joint_names.length) {
      player.phase = 'error';
      player.error = `未指定有效关节，无法回到${actionLabel}`;
      announce();
      return;
    }
  } else if (options?.regions) {
    regions = [...options.regions];
    if (!regions.length) {
      player.phase = 'error';
      player.error = '请至少选择一个播放部位';
      announce();
      return;
    }
  }
  const baseBody = {
    model: MODEL,
    regions,
    joint_names,
    preempt: Boolean(options?.preempt),
    confirm_unprotected: Boolean(options?.confirmUnprotected),
  };
  const send = kind === 'standard'
    ? (body: typeof baseBody) => bffClient.returnToStandardPlayback(body)
    : (body: typeof baseBody) => bffClient.returnToZeroPlayback(body);

  player.phase = 'running';
  player.rawPhase = 'preflight';
  player.name = actionLabel;
  player.loop = false;
  player.speed = 1;
  player.error = '';
  player.detail = `请求回到${actionLabel}…`;
  announce();

  try {
    const res = await send(baseBody);
    applyBackendStatus(res.status);
  } catch (err) {
    const info = extractErrorDetail(err);
    if (info.code === 'unprotected_motors' && info.unprotectedIds.length && !baseBody.confirm_unprotected) {
      if (confirmUnprotectedMotors(info.unprotectedIds, actionLabel)) {
        try {
          const retry = await send({ ...baseBody, confirm_unprotected: true });
          applyBackendStatus(retry.status);
          return;
        } catch (retryErr) {
          const rinfo = extractErrorDetail(retryErr);
          player.phase = 'error';
          player.error = rinfo.message;
          announce();
          return;
        }
      }
      player.phase = 'error';
      player.error = '已取消（限位保护未确认）';
      announce();
      return;
    }
    player.phase = 'error';
    player.error = info.message;
    announce();
  }
}

export async function returnToZero(options?: ReturnPoseOptions): Promise<void> {
  return dispatchReturnPose('zero', options);
}

export async function returnToStandard(options?: ReturnPoseOptions): Promise<void> {
  return dispatchReturnPose('standard', options);
}

export function stopPlayback(): void {
  stopPolicyIntents(store);
  void bffClient
    .cancelPlayback({ run_id: '', reason: 'operator_cancel' })
    .then((res) => {
      if (!res?.accepted) {
        player.phase = 'error';
        player.error = res?.error_message || '取消播放请求未被受理';
        announce();
      }
    })
    .catch(() => {
      // Fallback to raw empty trajectory only when action_player is unreachable
      pub('trajectory', { header: {}, joint_names: [], points: [] });
    });
  if (player.phase !== 'running') {
    player.phase = 'idle';
    player.detail = '已请求平滑取消并保持位置；全部软停请使用停止控件';
    announce();
  }
}

export function stopAll(): boolean {
  stopPlayback();
  return isConnected() && pub('stop', {});
}

export function playbackSnapshot() {
  const { runId, phase, rawPhase, detail, error, name, source, ownerId, loop, speed, round, progress } = player;
  return { runId, phase, rawPhase, detail, error, name, source, ownerId, loop, speed, round, progress };
}

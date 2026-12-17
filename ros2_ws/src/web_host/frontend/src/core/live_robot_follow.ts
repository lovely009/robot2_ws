import {
  controlGroups,
  controlSessionError,
  getNeckJointLimits,
  hasNeckSubsystem,
  jointControlError,
  neckControlError,
  neckJointNames,
} from './joint_control';
import { getJointLimits } from './joint_limits';
import { policyControlError } from './motor_state';

export type BodyRegion = 'left_arm' | 'right_arm' | 'waist_hips' | 'left_leg' | 'right_leg' | 'neck' | 'other';
export type RegionPresetId = 'all' | 'upper' | 'arms' | 'legs';
export type LiveFollowMode = 'host' | 'sim_external' | 'none';
export type LiveFollowPhase = 'idle' | 'ramping' | 'tracking' | 'paused';

export const REGION_LABELS: Record<BodyRegion, string> = {
  left_arm: '左臂',
  right_arm: '右臂',
  waist_hips: '腰胯',
  left_leg: '左腿',
  right_leg: '右腿',
  neck: '颈部',
  other: '其他',
};

export const REGION_PRESETS: { id: RegionPresetId; label: string; regions: BodyRegion[] }[] = [
  { id: 'all', label: '全身', regions: ['left_arm', 'right_arm', 'waist_hips', 'left_leg', 'right_leg', 'neck', 'other'] },
  { id: 'upper', label: '上半身', regions: ['left_arm', 'right_arm', 'waist_hips', 'neck', 'other'] },
  { id: 'arms', label: '双臂', regions: ['left_arm', 'right_arm'] },
  { id: 'legs', label: '双腿', regions: ['left_leg', 'right_leg'] },
];

export interface JointBoundsRange {
  lower: number;
  upper: number;
}

export interface ReadyControlGroup {
  name: string;
  joints: string[];
}

export interface LiveFollowTargetStatus {
  mode: LiveFollowMode;
  ready: boolean;
  reason: string;
  sessionId: string;
  readyGroups: ReadyControlGroup[];
  readyJoints: string[];
  boundsByJoint: Record<string, JointBoundsRange>;
}

export function classifyJointRegion(jointName: string): BodyRegion {
  if (/^left_(scapula|shoulder|elbow|forearm|wrist)/i.test(jointName)) return 'left_arm';
  if (/^right_(scapula|shoulder|elbow|forearm|wrist)/i.test(jointName)) return 'right_arm';
  if (/^(waist|pelvis|torso|spine|hips)_/i.test(jointName)) return 'waist_hips';
  if (/^left_(hip|knee|shank|ankle|leg|foot)/i.test(jointName)) return 'left_leg';
  if (/^right_(hip|knee|shank|ankle|leg|foot)/i.test(jointName)) return 'right_leg';
  if (/^(neck|head)_/i.test(jointName)) return 'neck';
  return 'other';
}

function emptyTargetStatus(reason: string): LiveFollowTargetStatus {
  return {
    mode: 'none',
    ready: false,
    reason,
    sessionId: '',
    readyGroups: [],
    readyJoints: [],
    boundsByJoint: {},
  };
}

export function detectLiveFollowTarget(
  state: any,
  activeModel: string,
  liveModel: string,
  controlJointNames: string[],
  options: { isOwner: boolean; now?: number; playbackActive?: boolean },
): LiveFollowTargetStatus {
  const now = options.now ?? Date.now();
  if (!activeModel || liveModel !== activeModel) {
    return emptyTargetStatus(`预览模型 (${liveModel || '未选'}) 与当前控制会话模型 (${activeModel || '未选'}) 不一致`);
  }
  if (!state.conn?.connected) {
    return emptyTargetStatus('未连接后端通信');
  }
  if (state.runtimeMode === 'readonly') {
    return emptyTargetStatus('工作台当前为只读模式');
  }
  if (!options.isOwner) {
    return emptyTargetStatus('未持有控制权，请先在顶部栏获取控制权');
  }

  const simConfig = state.bench?.simulation?.config;
  const simSelected = simConfig?.model === activeModel
    && simConfig?.backend === 'mujoco'
    && simConfig?.controller_mode === 'external';

  if (simSelected) {
    if (state.bench?.simulation?.state !== 'running') {
      return emptyTargetStatus('MuJoCo 外部仿真尚未运行');
    }
    const simPos = state.simPositionStatus;
    if (!simPos?.last || now - simPos.last < 0 || now - simPos.last > 2000 || simPos.data?.model !== activeModel) {
      return emptyTargetStatus('等待 MuJoCo 外部仿真状态就绪');
    }
    const session = typeof simPos.data?.session === 'string' ? simPos.data.session : '';
    if (!session) {
      return emptyTargetStatus('仿真位置控制会话尚未就绪');
    }
    const limits = simPos.data?.limits || {};
    const candidates = controlJointNames.length > 0 ? controlJointNames : Object.keys(limits);
    const readyGroups: ReadyControlGroup[] = [];
    const readyJoints: string[] = [];
    const boundsByJoint: Record<string, JointBoundsRange> = {};
    for (const joint of candidates) {
      const pair = limits[joint];
      if (!Array.isArray(pair) || pair.length !== 2) continue;
      const [lo, hi] = pair;
      if (!Number.isFinite(lo) || !Number.isFinite(hi) || lo > hi) continue;
      readyGroups.push({ name: joint, joints: [joint] });
      readyJoints.push(joint);
      boundsByJoint[joint] = { lower: lo, upper: hi };
    }
    if (!readyJoints.length) {
      return emptyTargetStatus('等待仿真位置控制限位就绪');
    }
    return {
      mode: 'sim_external',
      ready: true,
      reason: '',
      sessionId: session,
      readyGroups,
      readyJoints,
      boundsByJoint,
    };
  }

  if (options.playbackActive) {
    return emptyTargetStatus('动作轨迹正在播放中，请先停止播放再开启实时跟随');
  }

  const sessionErr = controlSessionError(state, activeModel, now);
  const liveSet = controlJointNames.length > 0 ? new Set(controlJointNames) : null;
  const readyGroups: ReadyControlGroup[] = [];
  const readyJoints: string[] = [];
  const boundsByJoint: Record<string, JointBoundsRange> = {};
  let firstFailureReason = sessionErr;

  if (!sessionErr) {
    const controlledSet = new Set<string>(state.transmissionStatus?.data?.joint_names || []);
    const groups = controlGroups(state) || [];
    const modelJointByName = new Map<string, any>(
      (state.modelJoints || []).map((j: any) => [j.name, j]),
    );

    for (const group of groups) {
      const joints: string[] = Array.isArray(group?.joints) ? group.joints : [];
      if (!joints.length) continue;
      if (!joints.every(j => controlledSet.has(j))) continue;
      if (liveSet && !joints.every(j => liveSet.has(j))) continue;

      const motorIds = (group.motors || []).map((m: any) => Number(m.id));
      let groupError = policyControlError(state, motorIds);
      const groupBounds: Record<string, JointBoundsRange> = {};

      if (!groupError) {
        for (const j of joints) {
          const err = jointControlError(state, activeModel, j, now);
          if (err) {
            groupError = err;
            break;
          }
          const modelJoint = modelJointByName.get(j);
          const bounds = modelJoint ? getJointLimits(state, activeModel, modelJoint) : { lower: null, upper: null, error: `关节 ${j} 限位未加载` };
          if (bounds.error || bounds.lower === null || bounds.upper === null || bounds.lower > bounds.upper) {
            groupError = bounds.error || `关节 ${j} 缺少有效限位`;
            break;
          }
          groupBounds[j] = { lower: bounds.lower, upper: bounds.upper };
        }
      }

      if (groupError) {
        if (!firstFailureReason) firstFailureReason = groupError;
        continue;
      }

      readyGroups.push({ name: String(group.name || joints.join('+')), joints: [...joints] });
      for (const j of joints) {
        readyJoints.push(j);
        boundsByJoint[j] = groupBounds[j]!;
      }
    }
  }

  // Independent neck subsystem (routes to /neck/joint_target)
  if (hasNeckSubsystem(state, activeModel)) {
    const neckJoints = neckJointNames(state, activeModel);
    if (neckJoints.length && (!liveSet || neckJoints.every(j => liveSet.has(j)))) {
      const neckErr = neckControlError(state, activeModel, undefined, now);
      if (!neckErr) {
        const neckBounds: Record<string, JointBoundsRange> = {};
        let boundsOk = true;
        for (const j of neckJoints) {
          const b = getNeckJointLimits(state, activeModel, j);
          if (b.error || b.lower === null || b.upper === null || b.lower > b.upper) {
            boundsOk = false;
            if (!firstFailureReason) firstFailureReason = b.error || `颈部关节 ${j} 缺少有效限位`;
            break;
          }
          neckBounds[j] = { lower: b.lower, upper: b.upper };
        }
        if (boundsOk) {
          readyGroups.push({ name: 'neck', joints: [...neckJoints] });
          for (const j of neckJoints) {
            readyJoints.push(j);
            boundsByJoint[j] = neckBounds[j]!;
          }
        }
      } else if (!firstFailureReason) {
        firstFailureReason = neckErr;
      }
    }
  }

  if (!readyJoints.length) {
    return emptyTargetStatus(firstFailureReason || '没有在线且已使能的完整传动组');
  }

  return {
    mode: 'host',
    ready: true,
    reason: '',
    sessionId: '',
    readyGroups,
    readyJoints,
    boundsByJoint,
  };
}

export function selectActiveFollowJoints(
  readyGroups: ReadyControlGroup[],
  selectedRegions: ReadonlySet<BodyRegion>,
): string[] {
  const joints: string[] = [];
  for (const group of readyGroups) {
    if (group.joints.length > 0 && group.joints.every(j => selectedRegions.has(classifyJointRegion(j)))) {
      joints.push(...group.joints);
    }
  }
  return joints;
}

export function applyMirrorToControlPose(
  names: string[],
  positions: number[],
  mirrorMap?: Record<string, [string, number]>,
  enabled = true,
): number[] {
  if (!enabled) return positions.slice();
  const byName = new Map<string, number>();
  for (let i = 0; i < names.length; i++) {
    byName.set(names[i]!, positions[i] ?? 0);
  }
  return names.map((name, i) => {
    const mapped = mirrorMap?.[name];
    if (mapped) {
      const [partner, sign] = mapped;
      return (byName.get(partner) ?? positions[i] ?? 0) * sign;
    }
    const partner = name.startsWith('left_')
      ? `right_${name.slice(5)}`
      : name.startsWith('right_')
        ? `left_${name.slice(6)}`
        : name;
    const sign = /pitch/i.test(name) ? 1 : -1;
    return (byName.get(partner) ?? positions[i] ?? 0) * sign;
  });
}

export function mirrorRootQuaternion(quat: number[], enabled = true): number[] {
  if (!enabled || quat.length !== 4) return quat.slice();
  // Sagittal reflection M = diag(1, -1, 1): [x, y, z, w] -> [-x, y, -z, w].
  return [-quat[0]!, quat[1]!, -quat[2]!, quat[3]!];
}

export function applyControlPositionsToDisplay(
  displayNames: string[],
  displayPositions: number[],
  controlNames: string[],
  effectiveControlPositions: number[],
): number[] {
  const out = displayPositions.slice();
  const displayIndex = new Map<string, number>();
  for (let i = 0; i < displayNames.length; i++) {
    displayIndex.set(displayNames[i]!, i);
  }
  for (let i = 0; i < controlNames.length; i++) {
    const idx = displayIndex.get(controlNames[i]!);
    if (idx !== undefined && Number.isFinite(effectiveControlPositions[i])) {
      out[idx] = effectiveControlPositions[i]!;
    }
  }
  return out;
}

function clampValue(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

function clampToBounds(v: number, bounds: JointBoundsRange | undefined): { value: number; clamped: boolean } {
  if (!bounds) return { value: v, clamped: false };
  const span = bounds.upper - bounds.lower;
  const margin = span > 2e-4 ? 1e-5 : 0;
  const lo = bounds.lower + margin;
  const hi = bounds.upper - margin;
  if (v < lo) return { value: lo, clamped: true };
  if (v > hi) return { value: hi, clamped: true };
  return { value: v, clamped: false };
}

export interface LiveFollowStepInput {
  now: number;
  controlJointNames: string[];
  rawControlPositions: number[];
  mirrorMap?: Record<string, [string, number]>;
  velocityLimits?: Record<string, number>;
  restart: boolean;
  activeJoints: string[];
  boundsByJoint: Record<string, JointBoundsRange>;
  measuredPose: Record<string, number>;
  sessionId: string;
}

export interface LiveFollowPublishPayload {
  topic: 'jointTarget' | 'neckJointTarget' | 'simJointTarget';
  message: Record<string, any>;
}

export interface LiveFollowStepResult {
  previewControlPositions: number[];
  publish: LiveFollowPublishPayload | null;
  publishes: LiveFollowPublishPayload[];
  disarmed: boolean;
  shouldReleaseHold: boolean;
  disarmReason: string;
}

export class LiveFollowController {
  private _armed = false;
  private _mode: LiveFollowMode = 'none';
  private _phase: LiveFollowPhase = 'idle';
  private _rampDurationSec = 2.0;
  private _speedScale = 0.5;
  private _mirror = false;
  private _publishIntervalMs = 25;
  private _interruptTimeoutMs = 2000;

  private _rampStartMs = 0;
  private _rampProgress = 0;
  private _lastTickMs = 0;
  private _lastPublishMs = -Infinity;
  private _interruptedSinceMs: number | null = null;
  private _lastDisarmReason = '';
  private _clampedCount = 0;
  private _activeJointCount = 0;

  private initialPose: Record<string, number> = {};
  private lastCommanded: Record<string, number> = {};
  private activeJointSet = new Set<string>();

  get armed() { return this._armed; }
  get mode() { return this._mode; }
  get phase() { return this._phase; }
  get rampProgress() { return this._rampProgress; }
  get lastDisarmReason() { return this._lastDisarmReason; }
  get clampedCount() { return this._clampedCount; }
  get activeJointCount() { return this._activeJointCount; }

  get rampDurationSec() { return this._rampDurationSec; }
  set rampDurationSec(value: number) {
    if (Number.isFinite(value)) this._rampDurationSec = clampValue(value, 0.5, 5.0);
  }

  get speedScale() { return this._speedScale; }
  set speedScale(value: number) {
    if (Number.isFinite(value)) this._speedScale = clampValue(value, 0.2, 1.0);
  }

  get mirror() { return this._mirror; }
  set mirror(value: boolean) { this._mirror = Boolean(value); }

  engage(options: {
    mode: Exclude<LiveFollowMode, 'none'>;
    activeJoints: string[];
    measuredPose: Record<string, number>;
    boundsByJoint: Record<string, JointBoundsRange>;
    now?: number;
  }): void {
    const now = options.now ?? Date.now();
    if (!options.activeJoints.length) {
      throw new Error('请至少选择一个有效部位的关节再启动同步控制');
    }
    const init: Record<string, number> = {};
    const cmd: Record<string, number> = {};
    for (const joint of options.activeJoints) {
      const measured = options.measuredPose[joint];
      if (!Number.isFinite(measured)) {
        if (options.mode === 'host') {
          throw new Error(`关节 ${joint} 缺少实时实测角度，无法安全切入`);
        }
        const clamped = clampToBounds(0, options.boundsByJoint[joint]).value;
        init[joint] = clamped;
        cmd[joint] = clamped;
      } else {
        const clamped = clampToBounds(measured, options.boundsByJoint[joint]).value;
        init[joint] = clamped;
        cmd[joint] = clamped;
      }
    }
    this.initialPose = init;
    this.lastCommanded = cmd;
    this.activeJointSet = new Set(options.activeJoints);
    this._armed = true;
    this._mode = options.mode;
    this._phase = 'ramping';
    this._rampStartMs = now;
    this._rampProgress = 0;
    this._lastTickMs = now;
    this._lastPublishMs = -Infinity;
    this._interruptedSinceMs = null;
    this._lastDisarmReason = '';
    this._clampedCount = 0;
    this._activeJointCount = options.activeJoints.length;
  }

  reRamp(
    now: number,
    activeJoints: string[],
    measuredPose: Record<string, number>,
    boundsByJoint: Record<string, JointBoundsRange>,
  ): void {
    if (!this._armed) return;
    const nextInit: Record<string, number> = {};
    const nextCmd: Record<string, number> = {};
    for (const joint of activeJoints) {
      const base = Number.isFinite(this.lastCommanded[joint])
        ? this.lastCommanded[joint]!
        : Number.isFinite(measuredPose[joint])
          ? measuredPose[joint]!
          : 0;
      const clamped = clampToBounds(base, boundsByJoint[joint]).value;
      nextInit[joint] = clamped;
      nextCmd[joint] = clamped;
    }
    this.initialPose = nextInit;
    this.lastCommanded = nextCmd;
    this.activeJointSet = new Set(activeJoints);
    this._rampStartMs = now;
    this._rampProgress = 0;
    this._phase = 'ramping';
    this._activeJointCount = activeJoints.length;
  }

  disarm(reason = ''): { shouldReleaseHold: boolean; reason: string } {
    const shouldReleaseHold = this._armed && this._mode === 'host';
    this._armed = false;
    this._mode = 'none';
    this._phase = 'idle';
    this._rampProgress = 0;
    this._interruptedSinceMs = null;
    this._lastDisarmReason = reason;
    this._clampedCount = 0;
    this._activeJointCount = 0;
    this.initialPose = {};
    this.lastCommanded = {};
    this.activeJointSet.clear();
    return { shouldReleaseHold, reason };
  }

  onStreamState(streamState: string, now = Date.now()): {
    disarmed: boolean;
    shouldReleaseHold: boolean;
    reason: string;
  } {
    if (!this._armed) {
      return { disarmed: false, shouldReleaseHold: false, reason: '' };
    }
    if (streamState === 'error' || streamState === 'connecting' || streamState === 'waiting') {
      const res = this.disarm('动捕数据流中断，已自动退出同步控制');
      return { disarmed: true, ...res };
    }
    if (streamState === 'paused' || streamState === 'disconnected' || streamState === 'invalid') {
      this._phase = 'paused';
      if (this._interruptedSinceMs === null) {
        this._interruptedSinceMs = now;
      }
      if (now - this._interruptedSinceMs >= this._interruptTimeoutMs) {
        const reason = this._mode === 'host'
          ? '动捕信号中断超过 2 秒，已自动退出同步控制并释放保持'
          : '动捕信号中断超过 2 秒，已自动退出同步控制';
        const res = this.disarm(reason);
        return { disarmed: true, ...res };
      }
    }
    return { disarmed: false, shouldReleaseHold: false, reason: '' };
  }

  stepFrame(input: LiveFollowStepInput): LiveFollowStepResult {
    const mirrored = applyMirrorToControlPose(
      input.controlJointNames,
      input.rawControlPositions,
      input.mirrorMap,
      this._mirror,
    );

    if (!this._armed) {
      return {
        previewControlPositions: mirrored,
        publish: null,
        publishes: [],
        disarmed: false,
        shouldReleaseHold: false,
        disarmReason: '',
      };
    }

    if (input.restart) {
      const res = this.disarm('检测到动捕帧跳变/重置，已自动退出同步控制');
      return {
        previewControlPositions: mirrored,
        publish: null,
        publishes: [],
        disarmed: true,
        shouldReleaseHold: res.shouldReleaseHold,
        disarmReason: res.reason,
      };
    }

    if (!input.activeJoints.length) {
      const res = this.disarm('当前所选部位无在线可用关节，已自动退出同步控制');
      return {
        previewControlPositions: mirrored,
        publish: null,
        publishes: [],
        disarmed: true,
        shouldReleaseHold: res.shouldReleaseHold,
        disarmReason: res.reason,
      };
    }

    if (
      input.activeJoints.length !== this.activeJointSet.size
      || input.activeJoints.some(j => !this.activeJointSet.has(j))
    ) {
      this.reRamp(input.now, input.activeJoints, input.measuredPose, input.boundsByJoint);
    }

    this._interruptedSinceMs = null;
    const u = clampValue((input.now - this._rampStartMs) / (this._rampDurationSec * 1000), 0, 1);
    const alpha = u * u * (3 - 2 * u);
    this._rampProgress = u;
    this._phase = u < 1 ? 'ramping' : 'tracking';

    const dt = clampValue((input.now - this._lastTickMs) / 1000, 0.001, 0.1);
    this._lastTickMs = input.now;

    const indexByName = new Map<string, number>();
    for (let i = 0; i < input.controlJointNames.length; i++) {
      indexByName.set(input.controlJointNames[i]!, i);
    }

    let clampedCount = 0;
    for (const joint of input.activeJoints) {
      const idx = indexByName.get(joint);
      const rawTarget = idx !== undefined ? (mirrored[idx] ?? 0) : 0;
      const start = this.initialPose[joint] ?? 0;
      const blended = start + (rawTarget - start) * alpha;
      const bounds = input.boundsByJoint[joint];
      const clampedTarget = clampToBounds(blended, bounds);
      if (clampedTarget.clamped) clampedCount += 1;

      const vLim = input.velocityLimits?.[joint];
      const safeVLim = vLim !== undefined && Number.isFinite(vLim) && vLim > 0 ? vLim : 2.0;
      const maxDelta = safeVLim * this._speedScale * dt;
      const prev = this.lastCommanded[joint] ?? start;
      const rateLimited = clampValue(clampedTarget.value, prev - maxDelta, prev + maxDelta);
      const finalPos = clampToBounds(rateLimited, bounds);
      if (finalPos.clamped && !clampedTarget.clamped) clampedCount += 1;
      this.lastCommanded[joint] = finalPos.value;
    }
    this._clampedCount = clampedCount;
    this._activeJointCount = input.activeJoints.length;

    const previewControlPositions = input.controlJointNames.map((name, i) => {
      if (this.activeJointSet.has(name)) {
        return this.lastCommanded[name] ?? mirrored[i] ?? 0;
      }
      const measured = input.measuredPose[name];
      return Number.isFinite(measured) ? measured! : 0;
    });

    const publishes: LiveFollowPublishPayload[] = [];
    if (input.now - this._lastPublishMs >= this._publishIntervalMs) {
      this._lastPublishMs = input.now;
      if (this._mode === 'host') {
        const bodyJoints: string[] = [];
        const bodyPositions: number[] = [];
        const neckJoints: string[] = [];
        const neckPositions: number[] = [];
        for (const j of input.activeJoints) {
          const val = this.lastCommanded[j] ?? 0;
          if (classifyJointRegion(j) === 'neck') {
            neckJoints.push(j);
            neckPositions.push(val);
          } else {
            bodyJoints.push(j);
            bodyPositions.push(val);
          }
        }
        const header = {
          stamp: {
            sec: Math.floor(input.now / 1000),
            nanosec: Math.floor((input.now % 1000) * 1e6),
          },
          frame_id: '',
        };
        if (bodyJoints.length) {
          publishes.push({
            topic: 'jointTarget',
            message: {
              header,
              name: bodyJoints,
              position: bodyPositions,
              velocity: [],
              effort: [],
            },
          });
        }
        if (neckJoints.length) {
          publishes.push({
            topic: 'neckJointTarget',
            message: {
              header,
              name: neckJoints,
              position: neckPositions,
              velocity: [],
              effort: [],
            },
          });
        }
      } else if (this._mode === 'sim_external') {
        const positions = input.activeJoints.map(j => this.lastCommanded[j] ?? 0);
        publishes.push({
          topic: 'simJointTarget',
          message: {
            header: { frame_id: input.sessionId },
            name: [...input.activeJoints],
            position: positions,
          },
        });
      }
    }

    return {
      previewControlPositions,
      publish: publishes[0] ?? null,
      publishes,
      disarmed: false,
      shouldReleaseHold: false,
      disarmReason: '',
    };
  }
}

export const UNCONFIRMED_PLAYBACK_TAKEOVER_PHASES = new Set(['preflight', 'converting']);

export interface PlaybackPhaseLike {
  phase: string;
  rawPhase: string;
}

export interface DeferredReleaseAction {
  releaseBody: boolean;
  releaseNeck: boolean;
}

/**
 * Coordinates releasing body hold / stopping neck when live-follow disarms alongside
 * playback takeover. While playback is still in unconfirmed phases (`preflight` or
 * `converting`), suppresses retroactive stops so takeover is not disturbed, while
 * retaining release responsibility so any preflight/conversion failure compensates.
 */
export class PlaybackTakeoverReleaseTracker {
  private deferredBody = false;
  private deferredNeck = false;

  get hasDeferred(): boolean {
    return this.deferredBody || this.deferredNeck;
  }

  onDisarm(
    shouldReleaseHold: boolean,
    hasBody: boolean,
    hasNeck: boolean,
    pb: PlaybackPhaseLike,
  ): DeferredReleaseAction {
    if (pb.phase === 'running') {
      if (shouldReleaseHold && UNCONFIRMED_PLAYBACK_TAKEOVER_PHASES.has(pb.rawPhase)) {
        this.deferredBody = this.deferredBody || hasBody;
        this.deferredNeck = this.deferredNeck || hasNeck;
      } else if (!UNCONFIRMED_PLAYBACK_TAKEOVER_PHASES.has(pb.rawPhase)) {
        this.deferredBody = false;
        this.deferredNeck = false;
      }
      return { releaseBody: false, releaseNeck: false };
    }
    this.deferredBody = false;
    this.deferredNeck = false;
    if (!shouldReleaseHold) {
      return { releaseBody: false, releaseNeck: false };
    }
    return { releaseBody: hasBody, releaseNeck: hasNeck };
  }

  onPlaybackTransition(pb: PlaybackPhaseLike): DeferredReleaseAction {
    if (pb.phase === 'running') {
      if (!UNCONFIRMED_PLAYBACK_TAKEOVER_PHASES.has(pb.rawPhase)) {
        this.deferredBody = false;
        this.deferredNeck = false;
      }
      return { releaseBody: false, releaseNeck: false };
    }
    const action = { releaseBody: this.deferredBody, releaseNeck: this.deferredNeck };
    this.deferredBody = false;
    this.deferredNeck = false;
    return action;
  }

  takeDeferred(): DeferredReleaseAction {
    const action = { releaseBody: this.deferredBody, releaseNeck: this.deferredNeck };
    this.deferredBody = false;
    this.deferredNeck = false;
    return action;
  }
}

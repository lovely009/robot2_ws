<script lang="ts">
// Stable across start/stop and scene changes in this tab; another viewer has its own receiver claim.
const viewer = Array.from(crypto.getRandomValues(new Uint8Array(16)), n => n.toString(16).padStart(2, '0')).join('');
</script>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue';
import { createMotionPreview } from '../renderers/motionPreview';
import { store, MODEL } from '../core/store';
import { pub } from '../core/ros';
import { playbackSnapshot, subscribePlayback } from '../core/playback';
import { runtime } from '../runtime';
import { useLeaseStore } from '../stores/lease';
import { bffClient } from '../api/bff_client';
import {
  applyControlPositionsToDisplay,
  classifyJointRegion,
  detectLiveFollowTarget,
  LiveFollowController,
  mirrorRootQuaternion,
  PlaybackTakeoverReleaseTracker,
  REGION_LABELS,
  REGION_PRESETS,
  selectActiveFollowJoints,
  UNCONFIRMED_PLAYBACK_TAKEOVER_PHASES,
  type BodyRegion,
  type LiveFollowPhase,
  type LiveFollowTargetStatus,
  type RegionPresetId,
} from '../core/live_robot_follow';

const props = defineProps<{ model: string }>();
const leaseStore = useLeaseStore();

const canvas = ref<HTMLCanvasElement>();
const ready = ref(false);
const state = ref('connecting');
const detail = ref('');
const endpoint = ref('');
const frameIndex = ref<number>();
const frequency = ref<number>();
const modelStatus = ref('');
const labels: Record<string, string> = {
  connecting: '正在连接动捕接收端', waiting: '等待 DreamsCapStudio 播放', streaming: '实时跟随中',
  paused: '播放已暂停，等待新帧', disconnected: '广播中断，等待恢复', invalid: '已跳过无效帧',
  error: '实时跟随已中断',
};
type Rig = { names: string[]; parents: number[] };
type Scene = {
  source_to_robot: number[][];
  source: Rig;
  robot: Rig & {
    joint_names: string[];
    urdf: string;
    control_joint_names?: string[];
    control_velocity_limits?: number[];
    mirror_map?: Record<string, [string, number]>;
  };
};
type Frame = {
  index: number;
  frequency: number;
  source: number[][];
  robot: number[][];
  joint_positions: number[];
  root_quaternion: number[];
  control_joint_positions?: number[];
  restart?: boolean;
};

const controller = new LiveFollowController();
const armed = ref(false);
const phase = ref<LiveFollowPhase>('idle');
const rampProgress = ref(0);
const disarmReason = ref('');
const hostFeedbackAlert = ref('');
const hostFeedbackLevel = ref<'warn' | 'err' | ''>('');
const clampedCount = ref(0);
const mirror = ref(false);
const rampDurationSec = ref(2.0);
const speedScale = ref(0.5);
const controlsExpanded = ref(true);
const endpointIp = ref(localStorage.getItem('robot2.vdmocap.ip') || '');
const endpointPort = ref(localStorage.getItem('robot2.vdmocap.port') || '');
const selectedRegions = ref<Set<BodyRegion>>(
  new Set(['left_arm', 'right_arm', 'waist_hips', 'left_leg', 'right_leg', 'neck', 'other']),
);
const sceneControlJointNames = ref<string[]>([]);
const targetStatus = ref<LiveFollowTargetStatus>({
  mode: 'none',
  ready: false,
  reason: '正在检测控制链路…',
  sessionId: '',
  readyGroups: [],
  readyJoints: [],
  boundsByJoint: {},
});

let abortController: AbortController | undefined;
let display: { updateLiveFrame(pose: Frame): void; dispose(): void } | undefined;
let animation = 0;
let watchdogTimer: ReturnType<typeof setInterval> | null = null;
let lastStreamActivityAt = 0;
let sceneControlVelocityLimits: Record<string, number> = {};
let sceneMirrorMap: Record<string, [string, number]> | undefined;

const availableRegions = computed<BodyRegion[]>(() => {
  const present = new Set<BodyRegion>();
  const names = sceneControlJointNames.value.length
    ? sceneControlJointNames.value
    : targetStatus.value.readyJoints;
  for (const name of names) {
    present.add(classifyJointRegion(name));
  }
  const ordered: BodyRegion[] = ['left_arm', 'right_arm', 'waist_hips', 'left_leg', 'right_leg', 'neck', 'other'];
  return ordered.filter(r => (r !== 'other' && r !== 'neck') || present.has(r));
});

const activeFollowJoints = computed(() =>
  selectActiveFollowJoints(targetStatus.value.readyGroups, selectedRegions.value),
);

const modeBadgeText = computed(() => {
  if (!targetStatus.value.ready) return `仅预览 · ${targetStatus.value.reason}`;
  const prefix = targetStatus.value.mode === 'sim_external' ? 'MuJoCo 仿真' : '主机控制（真机/HIL）';
  return `${prefix} · ${targetStatus.value.readyJoints.length} 轴在线`;
});

const phaseBadgeText = computed(() => {
  if (!armed.value) return '';
  if (phase.value === 'paused') return '信号暂停 · 保持姿态';
  if (phase.value === 'ramping') return `平滑切入中 ${Math.round(rampProgress.value * 100)}%`;
  return `实时同步中 · ${activeFollowJoints.value.length} 轴`;
});

const syncDisabled = computed(() => {
  if (armed.value) return false;
  return !targetStatus.value.ready || state.value !== 'streaming' || activeFollowJoints.value.length === 0;
});

const syncDisabledReason = computed(() => {
  if (armed.value) return '点击停止同步控制并保持/释放当前位置';
  if (!targetStatus.value.ready) return targetStatus.value.reason;
  if (state.value !== 'streaming') return '请先等待 DreamsCapStudio 动捕数据流正常传输';
  if (activeFollowJoints.value.length === 0) return '当前所选部位没有在线可用的关节';
  return '先平滑过渡到当前动捕姿态，再实时驱动机器人跟随';
});

function syncControllerRefs() {
  armed.value = controller.armed;
  phase.value = controller.phase;
  rampProgress.value = controller.rampProgress;
  clampedCount.value = controller.clampedCount;
}

function currentMeasuredPose(): Record<string, number> {
  const pose: Record<string, number> = {};
  for (const [name, sample] of Object.entries(store.jointStates.byName)) {
    if (sample && Number.isFinite(sample.position)) {
      pose[name] = sample.position;
    }
  }
  return pose;
}

function refreshTargetStatus(now = Date.now()) {
  targetStatus.value = detectLiveFollowTarget(
    store,
    MODEL,
    props.model,
    sceneControlJointNames.value,
    {
      isOwner: leaseStore.isOwner,
      now,
      playbackActive: playbackSnapshot().phase === 'running',
    },
  );
  const cmdData = store.commandStatus?.data;
  const cmdFresh = Boolean(store.commandStatus?.last && now - store.commandStatus.last >= 0 && now - store.commandStatus.last <= 2500);
  const neckData = store.neckStatus?.data;
  const neckFresh = Boolean(store.neckStatus?.at && now - store.neckStatus.at >= 0 && now - store.neckStatus.at <= 2500);
  const hostReject = cmdFresh && typeof cmdData?.reject === 'string' ? cmdData.reject.trim() : '';
  const hostClamp = cmdFresh && typeof cmdData?.clamp_notice === 'string' ? cmdData.clamp_notice.trim() : '';
  const neckReject = neckFresh && typeof neckData?.reject === 'string' ? neckData.reject.trim() : '';
  const errors: string[] = [];
  if (hostReject) errors.push(`机身拒绝：${hostReject}`);
  if (neckReject && (selectedRegions.value.has('neck') || controller.armed)) {
    errors.push(`颈部拒绝：${neckReject}`);
  }
  if (errors.length) {
    hostFeedbackAlert.value = errors.join('；');
    hostFeedbackLevel.value = 'err';
  } else if (hostClamp && controller.armed) {
    hostFeedbackAlert.value = `主机安全保护：${hostClamp}`;
    hostFeedbackLevel.value = 'warn';
  } else {
    hostFeedbackAlert.value = '';
    hostFeedbackLevel.value = '';
  }
}

let armedHasBody = false;
let armedHasNeck = false;
const releaseTracker = new PlaybackTakeoverReleaseTracker();

function applyReleaseAction(action: { releaseBody: boolean; releaseNeck: boolean }) {
  if (action.releaseBody) runtime.releaseHold();
  if (action.releaseNeck) pub('neckStop', {});
}

function finalizeDisarmRelease(shouldReleaseHold: boolean) {
  const action = releaseTracker.onDisarm(
    shouldReleaseHold,
    armedHasBody,
    armedHasNeck,
    playbackSnapshot(),
  );
  armedHasBody = false;
  armedHasNeck = false;
  applyReleaseAction(action);
}

function settlePlaybackTransition(snap: ReturnType<typeof playbackSnapshot>) {
  if (snap.phase === 'running' && controller.armed) {
    disarmRobot('动作回放接管控制，已自动退出同步控制');
    return;
  }
  applyReleaseAction(releaseTracker.onPlaybackTransition(snap));
}

function disarmRobot(reason = '') {
  const res = controller.disarm(reason);
  finalizeDisarmRelease(res.shouldReleaseHold);
  if (reason) disarmReason.value = reason;
  syncControllerRefs();
}

function toggleSyncControl() {
  if (armed.value) {
    disarmReason.value = '';
    disarmRobot('');
    return;
  }
  refreshTargetStatus();
  if (!targetStatus.value.ready || targetStatus.value.mode === 'none') {
    disarmReason.value = targetStatus.value.reason || '控制链路尚未就绪';
    return;
  }
  if (state.value !== 'streaming') {
    disarmReason.value = '请先等待动捕数据流进入实时传输状态';
    return;
  }
  if (!activeFollowJoints.value.length) {
    disarmReason.value = '请至少选择一个在线可用的跟随部位';
    return;
  }
  try {
    disarmReason.value = '';
    controller.rampDurationSec = rampDurationSec.value;
    controller.speedScale = speedScale.value;
    controller.mirror = mirror.value;
    controller.engage({
      mode: targetStatus.value.mode,
      activeJoints: activeFollowJoints.value,
      measuredPose: currentMeasuredPose(),
      boundsByJoint: targetStatus.value.boundsByJoint,
    });
    armedHasBody = activeFollowJoints.value.some(j => classifyJointRegion(j) !== 'neck');
    armedHasNeck = activeFollowJoints.value.some(j => classifyJointRegion(j) === 'neck');
    syncControllerRefs();
  } catch (err) {
    disarmReason.value = err instanceof Error ? err.message : String(err);
    syncControllerRefs();
  }
}

function toggleMirror() {
  mirror.value = !mirror.value;
  controller.mirror = mirror.value;
  if (controller.armed) {
    controller.reRamp(
      Date.now(),
      activeFollowJoints.value,
      currentMeasuredPose(),
      targetStatus.value.boundsByJoint,
    );
    armedHasBody = armedHasBody || activeFollowJoints.value.some(j => classifyJointRegion(j) !== 'neck');
    armedHasNeck = armedHasNeck || activeFollowJoints.value.some(j => classifyJointRegion(j) === 'neck');
    syncControllerRefs();
  }
}

function isPresetActive(presetId: RegionPresetId): boolean {
  const preset = REGION_PRESETS.find(p => p.id === presetId);
  if (!preset) return false;
  const target = new Set(preset.regions.filter(r => availableRegions.value.includes(r)));
  return target.size === selectedRegions.value.size
    && [...target].every(r => selectedRegions.value.has(r));
}

function applyPreset(presetId: RegionPresetId) {
  const preset = REGION_PRESETS.find(p => p.id === presetId);
  if (!preset) return;
  const next = new Set<BodyRegion>(preset.regions.filter(r => availableRegions.value.includes(r)));
  if (!next.size) return;
  selectedRegions.value = next;
  if (controller.armed) {
    if (activeFollowJoints.value.length === 0) {
      disarmRobot('当前所选部位无在线可用关节，已自动退出同步控制');
    } else {
      const hasBodyNow = activeFollowJoints.value.some(j => classifyJointRegion(j) !== 'neck');
      const hasNeckNow = activeFollowJoints.value.some(j => classifyJointRegion(j) === 'neck');
      if (hasBodyNow) armedHasBody = true;
      if (hasNeckNow) {
        armedHasNeck = true;
      } else if (armedHasNeck) {
        if (controller.mode === 'host') pub('neckStop', {});
        armedHasNeck = false;
      }
    }
  }
}

function toggleRegion(region: BodyRegion) {
  const next = new Set(selectedRegions.value);
  if (next.has(region)) {
    if (next.size <= 1) return;
    next.delete(region);
  } else {
    next.add(region);
  }
  selectedRegions.value = next;
  if (controller.armed) {
    if (activeFollowJoints.value.length === 0) {
      disarmRobot('当前所选部位无在线可用关节，已自动退出同步控制');
    } else {
      const hasBodyNow = activeFollowJoints.value.some(j => classifyJointRegion(j) !== 'neck');
      const hasNeckNow = activeFollowJoints.value.some(j => classifyJointRegion(j) === 'neck');
      if (hasBodyNow) armedHasBody = true;
      if (hasNeckNow) {
        armedHasNeck = true;
      } else if (armedHasNeck) {
        if (controller.mode === 'host') pub('neckStop', {});
        armedHasNeck = false;
      }
    }
  }
}

function applyEndpoint() {
  if (!leaseStore.isOwner) {
    disarmReason.value = '未持有控制权时仅允许使用服务端默认动捕地址预览，请先在顶部栏获取控制权';
    return;
  }
  const ipText = endpointIp.value.trim();
  const portText = String(endpointPort.value).trim();
  if (ipText && !/^(\d{1,3}\.){3}\d{1,3}$/.test(ipText)) {
    disarmReason.value = '动捕 IP 地址无效，请填写 IPv4 地址（如 192.168.1.9）';
    return;
  }
  if (ipText) {
    const octets = ipText.split('.').map(Number);
    if (octets.some(o => !Number.isInteger(o) || o < 0 || o > 255)) {
      disarmReason.value = '动捕 IP 地址无效，请填写 IPv4 地址（如 192.168.1.9）';
      return;
    }
  }
  if (portText) {
    const p = Number(portText);
    if (!Number.isInteger(p) || p < 1 || p > 65535) {
      disarmReason.value = '动捕端口无效，请填写 1~65535 之间的整数';
      return;
    }
  }
  endpointIp.value = ipText;
  endpointPort.value = portText;
  if (ipText) localStorage.setItem('robot2.vdmocap.ip', ipText);
  else localStorage.removeItem('robot2.vdmocap.ip');
  if (portText) localStorage.setItem('robot2.vdmocap.port', portText);
  else localStorage.removeItem('robot2.vdmocap.port');
  disarmReason.value = '';
  if (controller.armed) {
    disarmRobot('动捕地址已修改，已退出同步控制并重新连接');
  }
  void connect();
}

watch(rampDurationSec, value => {
  controller.rampDurationSec = value;
});
watch(speedScale, value => {
  controller.speedScale = value;
});

function release() {
  abortController?.abort();
  cancelAnimationFrame(animation);
  animation = 0;
  display?.dispose();
  display = undefined;
}

async function connect() {
  release();
  const abort = new AbortController();
  abortController = abort;
  state.value = 'connecting';
  detail.value = '';
  ready.value = false;
  frameIndex.value = undefined;
  endpoint.value = '';
  modelStatus.value = '';
  sceneControlJointNames.value = [];
  sceneControlVelocityLimits = {};
  sceneMirrorMap = undefined;
  lastStreamActivityAt = 0;

  let scene: Scene | undefined;
  let latest: Frame | undefined;
  let flushLastFrame: (() => void) | undefined;

  function fail(error: unknown) {
    if (abort.signal.aborted) return;
    if (controller.armed) {
      disarmRobot('动捕连接中断，已自动退出同步控制');
    }
    state.value = 'error';
    detail.value = error instanceof Error ? error.message : String(error);
    abort.abort();
    cancelAnimationFrame(animation);
    animation = 0;
  }

  try {
    const ipText = endpointIp.value.trim();
    const portNum = Number(String(endpointPort.value).trim());
    const requestBody: Record<string, any> = { model: props.model, viewer };
    const sentCustomEndpoint = Boolean(leaseStore.isOwner && (ipText || (Number.isInteger(portNum) && portNum >= 1 && portNum <= 65535)));
    if (sentCustomEndpoint) {
      if (ipText) requestBody.ip = ipText;
      if (Number.isInteger(portNum) && portNum >= 1 && portNum <= 65535) requestBody.port = portNum;
    }
    let response = await bffClient.openLiveVdmocapStream(requestBody, abort.signal);
    if (!response.ok) {
      const errBody = await response.json().catch(() => ({}));
      const errCode = errBody.code || errBody.detail?.code;
      if (response.status === 403 && errCode === 'lease_required' && sentCustomEndpoint) {
        response = await bffClient.openLiveVdmocapStream({ model: props.model, viewer }, abort.signal);
      }
      if (!response.ok) {
        const finalErr = response.status === 403 && errCode === 'lease_required' && sentCustomEndpoint
          ? await response.json().catch(() => ({}))
          : errBody;
        const msg = finalErr.error || finalErr.detail?.error || (typeof finalErr.detail === 'string' ? finalErr.detail : '');
        throw Error(msg || `HTTP ${response.status}`);
      }
    }
    if (!response.body) throw Error('浏览器未提供动捕数据流');
    const reader = response.body.pipeThrough(new TextDecoderStream()).getReader();
    let pending = '';
    const paint = () => {
      animation = 0;
      if (!latest || !scene || !canvas.value || abort.signal.aborted) return;
      try {
        const pose = latest;
        if (display) display.updateLiveFrame(pose);
        else {
          display = createMotionPreview(
            canvas.value,
            {
              times: [0],
              duration: 0,
              source_to_robot: scene.source_to_robot,
              source: { ...scene.source, frames: [pose.source] },
              robot: {
                ...scene.robot,
                frames: [pose.robot],
                joint_positions: [pose.joint_positions],
                root_quaternions: [pose.root_quaternion],
              },
            },
            { live: true, onModelStatus: (text: string) => { modelStatus.value = text; } },
          );
        }
        frameIndex.value = pose.index;
        frequency.value = pose.frequency;
        ready.value = true;
      } catch (error) {
        fail(error);
      }
    };
    flushLastFrame = paint;

    while (!abort.signal.aborted) {
      const { done, value } = await reader.read();
      if (done) throw Error('接收端已关闭连接');
      pending += value;
      const lines = pending.split('\n');
      pending = lines.pop()!;
      for (const line of lines) {
        if (!line) continue;
        const event = JSON.parse(line);
        if (event.type === 'error') throw Error(event.message);
        if (event.type === 'scene') {
          scene = event;
          const controlNames = event.robot?.control_joint_names || event.robot?.joint_names || [];
          sceneControlJointNames.value = controlNames;
          sceneMirrorMap = event.robot?.mirror_map;
          const velMap: Record<string, number> = {};
          const rawVels: number[] = event.robot?.control_velocity_limits || [];
          controlNames.forEach((name: string, i: number) => {
            const modelVel = store.modelJoints?.find((j: any) => j.name === name)?.velocity;
            const v = Number.isFinite(rawVels[i]) && rawVels[i]! > 0
              ? rawVels[i]!
              : Number.isFinite(modelVel) && modelVel > 0
                ? modelVel
                : 2.0;
            velMap[name] = v;
          });
          sceneControlVelocityLimits = velMap;
          refreshTargetStatus();
        }
        if (event.type === 'state') {
          lastStreamActivityAt = Date.now();
          state.value = event.state;
          detail.value = event.message || '';
          if (event.endpoint) {
            endpoint.value = event.endpoint;
            const sep = String(event.endpoint).lastIndexOf(':');
            if (sep > 0) {
              if (!endpointIp.value) endpointIp.value = String(event.endpoint).slice(0, sep);
              if (!endpointPort.value) endpointPort.value = String(event.endpoint).slice(sep + 1);
            }
          }
          if (controller.armed) {
            const stateRes = controller.onStreamState(event.state, Date.now());
            if (stateRes.disarmed) {
              finalizeDisarmRelease(stateRes.shouldReleaseHold);
              if (stateRes.reason) disarmReason.value = stateRes.reason;
            }
            syncControllerRefs();
          }
        }
        if (event.type === 'frame') {
          if (!scene) throw Error('接收端尚未发送骨架');
          state.value = 'streaming';
          detail.value = '';
          const now = Date.now();
          lastStreamActivityAt = now;
          const controlNames = sceneControlJointNames.value;
          const rawControl = Array.isArray(event.control_joint_positions)
            ? event.control_joint_positions
            : event.joint_positions;

          const stepRes = controller.stepFrame({
            now,
            controlJointNames: controlNames,
            rawControlPositions: rawControl,
            mirrorMap: sceneMirrorMap,
            velocityLimits: sceneControlVelocityLimits,
            restart: Boolean(event.restart),
            activeJoints: activeFollowJoints.value,
            boundsByJoint: targetStatus.value.boundsByJoint,
            measuredPose: currentMeasuredPose(),
            sessionId: targetStatus.value.sessionId,
          });

          if (stepRes.disarmed) {
            finalizeDisarmRelease(stepRes.shouldReleaseHold);
            if (stepRes.disarmReason) disarmReason.value = stepRes.disarmReason;
          } else if (stepRes.publishes.length) {
            for (const item of stepRes.publishes) {
              if (item.topic === 'jointTarget') armedHasBody = true;
              if (item.topic === 'neckJointTarget') armedHasNeck = true;
              const ok = pub(item.topic, item.message);
              if (!ok) {
                disarmRobot('控制指令发送失败，连接已断开');
                break;
              }
            }
          }
          syncControllerRefs();

          const displayPositions = applyControlPositionsToDisplay(
            scene.robot.joint_names,
            event.joint_positions,
            controlNames,
            stepRes.previewControlPositions,
          );
          const displayRootQuat = mirror.value
            ? mirrorRootQuaternion(event.root_quaternion, true)
            : event.root_quaternion;
          latest = {
            ...event,
            joint_positions: displayPositions,
            root_quaternion: displayRootQuat,
          };
          if (!animation) animation = requestAnimationFrame(paint);
        }
      }
    }
  } catch (error) {
    if (animation && !abort.signal.aborted) {
      cancelAnimationFrame(animation);
      flushLastFrame?.();
    }
    fail(error);
  }
}

function handlePageHide() {
  if (controller.armed) {
    disarmRobot('页面离开，已自动退出同步控制');
  }
}

watch(() => props.model, () => {
  if (controller.armed) {
    disarmRobot('目标模型切换，已自动退出同步控制');
  }
  void connect();
});

let unsubStopMotion: (() => void) | null = null;
let unsubPlayback: (() => void) | null = null;

onMounted(() => {
  unsubStopMotion = runtime.onStopMotion(() => {
    if (controller.armed) {
      disarmRobot('已触发全部软停，自动退出同步控制');
    }
  });
  unsubPlayback = subscribePlayback((snap) => {
    settlePlaybackTransition(snap);
  });
  refreshTargetStatus();
  watchdogTimer = setInterval(() => {
    const now = Date.now();
    refreshTargetStatus(now);
    if (!controller.armed) return;
    if (!targetStatus.value.ready) {
      disarmRobot(targetStatus.value.reason || '控制条件不再满足，已自动退出同步控制');
      return;
    }
    if (state.value !== 'streaming') {
      const stateRes = controller.onStreamState(state.value, now);
      if (stateRes.disarmed) {
        finalizeDisarmRelease(stateRes.shouldReleaseHold);
        if (stateRes.reason) disarmReason.value = stateRes.reason;
      }
    } else if (lastStreamActivityAt > 0 && now - lastStreamActivityAt >= 2000) {
      disarmRobot(
        controller.mode === 'host'
          ? '动捕数据流超过 2 秒无响应，已自动退出同步控制并释放保持'
          : '动捕数据流超过 2 秒无响应，已自动退出同步控制',
      );
    }
    syncControllerRefs();
  }, 100);
  window.addEventListener('pagehide', handlePageHide);
  window.addEventListener('beforeunload', handlePageHide);
  void connect();
});

onBeforeUnmount(() => {
  if (unsubStopMotion) {
    unsubStopMotion();
    unsubStopMotion = null;
  }
  if (unsubPlayback) {
    unsubPlayback();
    unsubPlayback = null;
  }
  if (watchdogTimer !== null) {
    clearInterval(watchdogTimer);
    watchdogTimer = null;
  }
  window.removeEventListener('pagehide', handlePageHide);
  window.removeEventListener('beforeunload', handlePageHide);
  if (controller.armed) {
    disarmRobot('');
  }
  // If unmounted while playback preflight/conversion is still unconfirmed, keep a self-cleaning
  // one-shot subscriber so a failed preflight or BVH conversion still releases body hold / stops neck.
  if (releaseTracker.hasDeferred) {
    const pending = releaseTracker.takeDeferred();
    let detach: (() => void) | null = null;
    detach = subscribePlayback((snap) => {
      if (snap.phase === 'running' && UNCONFIRMED_PLAYBACK_TAKEOVER_PHASES.has(snap.rawPhase)) return;
      if (detach) {
        detach();
        detach = null;
      }
      if (snap.phase !== 'running') {
        applyReleaseAction(pending);
      }
    });
  }
  release();
});
</script>

<template>
  <div class="live-preview">
    <div class="live-control-bar">
      <div class="live-control-row">
        <span class="live-mode-pill" :class="{ ready: targetStatus.ready }" :title="targetStatus.reason || modeBadgeText">
          {{ modeBadgeText }}
        </span>
        <button
          class="live-sync-btn"
          type="button"
          :aria-pressed="armed"
          :disabled="syncDisabled"
          :title="syncDisabledReason"
          @click="toggleSyncControl"
        >
          {{ armed ? '停止同步控制' : '同步控制机器人' }}
        </button>
        <span v-if="armed" class="live-phase-badge" :class="phase">
          <span>{{ phaseBadgeText }}</span>
          <span v-if="clampedCount > 0" class="live-clamped-hint">限位裁剪 {{ clampedCount }} 轴</span>
        </span>
        <button
          class="live-mirror-btn"
          type="button"
          :aria-pressed="mirror"
          title="左右镜像（面对面操作视角）"
          @click="toggleMirror"
        >
          左右镜像
        </button>
        <button
          class="live-expand-btn"
          type="button"
          :aria-expanded="controlsExpanded"
          @click="controlsExpanded = !controlsExpanded"
        >
          {{ controlsExpanded ? '收起参数' : '参数与部位' }}
        </button>
      </div>

      <div v-if="controlsExpanded" class="live-control-details">
        <div class="live-endpoint-field">
          <span>动捕地址</span>
          <input
            v-model="endpointIp"
            class="live-ip-input"
            type="text"
            placeholder="192.168.1.9"
            aria-label="动捕 UDP IP"
            @keydown.enter="applyEndpoint"
          />
          <span class="live-endpoint-sep">:</span>
          <input
            v-model="endpointPort"
            class="live-port-input"
            type="text"
            inputmode="numeric"
            placeholder="7000"
            aria-label="动捕 UDP 端口"
            @keydown.enter="applyEndpoint"
          />
          <button type="button" class="live-chip" @click="applyEndpoint">应用并重连</button>
        </div>
        <label class="live-slider-field">
          <span>切入时长 <strong>{{ rampDurationSec.toFixed(1) }} s</strong></span>
          <input
            v-model.number="rampDurationSec"
            type="range"
            min="0.5"
            max="5.0"
            step="0.5"
            aria-label="切入过渡时长"
          />
        </label>
        <label class="live-slider-field">
          <span>速度倍率 <strong>{{ Math.round(speedScale * 100) }}%</strong></span>
          <input
            v-model.number="speedScale"
            type="range"
            min="0.2"
            max="1.0"
            step="0.05"
            aria-label="实时速度倍率"
          />
        </label>
        <div class="live-region-group">
          <span class="live-region-label">跟随部位（{{ activeFollowJoints.length }} / {{ targetStatus.readyJoints.length }} 轴）</span>
          <div class="live-region-presets">
            <button
              v-for="preset in REGION_PRESETS"
              :key="preset.id"
              type="button"
              class="live-chip"
              :class="{ active: isPresetActive(preset.id) }"
              @click="applyPreset(preset.id)"
            >
              {{ preset.label }}
            </button>
          </div>
          <span class="live-region-divider" aria-hidden="true" />
          <div class="live-region-chips">
            <button
              v-for="region in availableRegions"
              :key="region"
              type="button"
              class="live-chip"
              :class="{ active: selectedRegions.has(region) }"
              :aria-pressed="selectedRegions.has(region)"
              @click="toggleRegion(region)"
            >
              {{ REGION_LABELS[region] }}
            </button>
          </div>
        </div>
      </div>

      <div v-if="disarmReason" class="live-disarm-alert" role="alert">
        <span>{{ disarmReason }}</span>
        <button type="button" aria-label="关闭提示" @click="disarmReason = ''">×</button>
      </div>
      <div
        v-if="hostFeedbackAlert"
        class="live-host-alert"
        :class="hostFeedbackLevel"
        role="status"
      >
        <span>{{ hostFeedbackAlert }}</span>
      </div>
    </div>

    <div class="live-stage">
      <canvas v-show="ready" ref="canvas" aria-label="实时人体与机器人三维预览" />
      <div class="live-status" :class="{ overlay: ready }">
        <strong role="status">{{ labels[state] }}</strong>
        <span v-if="endpoint">{{ endpoint }} / UDP</span>
        <span v-if="frameIndex !== undefined" aria-label="实时源帧">帧 {{ frameIndex }} · {{ frequency }} Hz</span>
        <span v-if="ready">{{ modelStatus }}</span>
        <span v-if="detail">{{ detail }}</span>
        <button v-if="state === 'error'" type="button" @click="connect">重新连接</button>
      </div>
    </div>
  </div>
</template>

<style scoped>
.live-preview { position: absolute; inset: 0; display: flex; flex-direction: column; min-height: 0; }
.live-control-bar { display: flex; flex-direction: column; gap: 8px; padding: 9px 12px; background: #10171a; border-bottom: 1px solid var(--line); z-index: 2; }
.live-control-row { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; }
.live-mode-pill { font-size: 11px; color: var(--muted); padding: 3px 8px; border: 1px solid var(--line-2); border-radius: 4px; max-width: 340px; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
.live-mode-pill.ready { color: var(--accent); border-color: #2f6c58; background: #142823; }
.live-sync-btn { padding: 5px 11px; font-size: 12px; font-weight: 600; border-radius: 4px; border: 1px solid var(--line-2); background: var(--panel-2); color: var(--text); }
.live-sync-btn:not(:disabled):not([aria-pressed="true"]) { border-color: var(--accent); color: var(--accent); }
.live-sync-btn[aria-pressed="true"] { background: #6b2924; border-color: #c76258; color: #ffdeda; }
.live-sync-btn:disabled { opacity: 0.45; cursor: not-allowed; }
.live-phase-badge { display: inline-flex; align-items: center; gap: 8px; font-size: 11px; padding: 3px 8px; border-radius: 4px; background: #162621; color: var(--accent); }
.live-phase-badge.ramping { background: #292212; color: var(--warn); }
.live-phase-badge.paused { background: #2c1c18; color: var(--err); }
.live-clamped-hint { color: var(--warn); }
.live-mirror-btn, .live-expand-btn { padding: 4px 9px; font-size: 11px; border-radius: 4px; }
.live-mirror-btn { margin-left: auto; }
.live-mirror-btn[aria-pressed="true"] { color: var(--accent); border-color: var(--accent); }
.live-control-details { display: flex; flex-wrap: wrap; align-items: center; gap: 10px 16px; padding-top: 6px; border-top: 1px solid var(--line); }
.live-endpoint-field { display: flex; align-items: center; gap: 5px; font-size: 11px; color: var(--muted); }
.live-ip-input { width: 112px; padding: 2px 6px; font-size: 11px; }
.live-port-input { width: 58px; padding: 2px 6px; font-size: 11px; }
.live-endpoint-sep { color: var(--muted); }
.live-slider-field { display: flex; align-items: center; gap: 8px; font-size: 11px; color: var(--muted); }
.live-slider-field strong { color: var(--text); font-weight: 500; min-width: 38px; display: inline-block; }
.live-slider-field input[type="range"] { width: 96px; accent-color: var(--accent); padding: 0; }
.live-region-group { display: flex; flex-wrap: wrap; align-items: center; gap: 6px 8px; }
.live-region-label { font-size: 11px; color: var(--muted); }
.live-region-presets, .live-region-chips { display: flex; flex-wrap: wrap; gap: 4px; }
.live-region-divider { width: 1px; height: 14px; background: var(--line-2); }
.live-chip { padding: 2px 7px; font-size: 11px; border-radius: 4px; border: 1px solid var(--line-2); background: #141c20; color: var(--muted); }
.live-chip.active { color: var(--accent); border-color: var(--accent); background: #162a23; }
.live-disarm-alert { display: flex; align-items: center; justify-content: space-between; gap: 8px; padding: 5px 9px; border-radius: 4px; background: #2d1b18; border: 1px solid #69463d; color: var(--err); font-size: 11px; }
.live-disarm-alert button { padding: 0 4px; color: inherit; font-size: 14px; line-height: 1; }
.live-host-alert { display: flex; align-items: center; gap: 8px; padding: 5px 9px; border-radius: 4px; font-size: 11px; border: 1px solid var(--line-2); }
.live-host-alert.warn { background: #292212; border-color: #6e5928; color: var(--warn); }
.live-host-alert.err { background: #2d1b18; border-color: #69463d; color: var(--err); }
.live-stage { position: relative; flex: 1; min-height: 0; }
.live-stage canvas { position: absolute; inset: 0; width: 100%; height: 100%; display: block; }
.live-status { position: absolute; inset: 0; display: flex; gap: 7px; flex-direction: column; align-items: center; justify-content: center; color: var(--muted); font-size: 13px; pointer-events: none; }
.live-status strong { color: var(--text); }
.live-status.overlay { inset: auto auto 12px 12px; background: #101719ec; border: 1px solid var(--line-2); border-radius: 5px; align-items: start; padding: 8px 12px; font-size: 12px; }
.live-status button { pointer-events: auto; }
</style>

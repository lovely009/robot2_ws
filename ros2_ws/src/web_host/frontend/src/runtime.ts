import { ref, shallowRef } from "vue";
import type { WorkbenchSnapshot, EventLogEntry } from "./contracts";
import * as data from "./core/store";
import * as ros from "./core/ros";
import * as agent from "./core/agent";
import * as device from "./core/device";
import * as format from "./core/format";
import * as actions from "./core/playback";
import * as gravity from "./core/gravity_control";
import * as motorEnable from "./core/motor_enable";
import * as jointControl from "./core/joint_control";
import * as armScene from "./renderers/armScene";
import { createMotionPreview } from "./renderers/motionPreview";
import { pinia } from "./stores";
import { useLeaseStore } from "./stores/lease";
import { useWorkbenchStore } from "./stores/workbench";
import { bffClient } from "./api/bff_client";

export const initialized = ref(false);
export const startupError = ref("");
export const notice = ref("");
export const eventLog = shallowRef<readonly EventLogEntry[]>([]);
export const benchRevision = ref(0);
export const paramRevision = ref(0);
export const statusRevision = ref(0);
export const motionRevision = ref(0);

export const snapshot = shallowRef<WorkbenchSnapshot>({
  firmwareConnectionKey: '',
  connected: false,
  connectionText: "未连接",
  agent: "stopped",
  agentDevice: "",
  agentError: "",
  canStopAgent: false,
  model: "",
  selectedId: 0,
  motors: [],
  total: 0,
  online: 0,
  active: 0,
  fault: 0,
  motionAt: null,
  communication: { link: '未连接', clock: '未知', authority: '未知', detail: '' },
  gravity: {
    enabled: null, active: false, mode: 'off', blocked: '等待主机状态', pending: false,
    canReleaseHold: false, partial: false, controlledCount: 0, totalCount: 0, skippedJoints: [],
    effortGain: null, jointEffortGains: {}, lockedJoints: [], returnMode: null,
  },
  motorEnable: {
    hidden: false, checked: false, indeterminate: false, disabled: true,
    showDisableButton: false, disableDisabled: true, title: '', statusText: '', warn: false, anyEnabled: false,
  },
  session: "未获台架状态",
  mappingError: "",
});

export function installTestHooks() {
  window.__workbench = {
    data,
    store: data.store,
    markDirty: data.markDirty,
    DIRTY: data.DIRTY,
    ros,
    arm: armScene,
    createMotionPreview,
  };
}

let starting: Promise<void> | undefined;
let disposed = false;
let generation = 0;
let navigation: (screen: string) => void = () => {};
const stopListeners = new Set<() => void>();
let frame = 0;
let lastMotionCount = 0;
let lastMotionAt: number | null = null;
let lastMotionBumpAt = 0;
let wasConnected = false;
let lastCommandMode = '';
let feedbackSyncKey = '';
let feedbackSyncPending = false;
let feedbackSyncFailed = false;
let feedbackSyncAt = 0;

function updateSnapshot() {
  const s = data.store;
  if (s.motionCount !== lastMotionCount) {
    lastMotionCount = s.motionCount;
    lastMotionAt = Date.now();
  }
  if (!s.conn.connected) lastMotionAt = null;
  const simulation = s.bench.simulation;
  snapshot.value = {
    firmwareConnectionKey: `${generation}:${s.configSessionId ?? 0}`,
    connected: s.conn.connected,
    connectionText: s.conn.text,
    agent: s.conn.agent,
    agentDevice: s.conn.agentDevice,
    agentError: s.conn.agentError,
    canStopAgent: s.conn.canStop,
    model: data.MODEL,
    selectedId: s.selectedId,
    motors: [...new Set<number>([...s.motors.keys(), ...s.paramCache.keys()])]
      .sort((a, b) => a - b)
      .map(id => ({ id, model: s.motors.get(id)?.topo?.model_name || '' })),
    ...data.countMotors(),
    motionAt: lastMotionAt,
    communication: agent.describeAgentStatus(s),
    gravity: gravity.describeGravityControl(s, data.MODEL),
    motorEnable: motorEnable.describeMotorEnable(s, data.MODEL),
    session: simulation
      ? `仿真进程：${simulation.state || "未知"}${s.conn.agent === "running" ? " · Agent 运行中" : ""}`
      : s.conn.agent === "running"
        ? "Agent 运行中 · 控制对象待核对"
        : "未获台架状态",
    mappingError:
      data.jointMapSource.kind === "unavailable"
        ? `模型无设备映射：${data.jointMapSource.error}`
        : data.jointMapSource.kind === "topology"
          ? jointControl.controlSessionError(s, data.MODEL)
            ? `${data.store.modelTransmissions.groups.reduce((count: number, group: any) => count + group.motors.length, 0)} 台电机映射已加载；传动参数待标定，真机控制未开放`
            : `主机控制会话已接入 ${s.transmissionStatus.data.joint_names.length} 个关节；各关节按 MCU 使能与反馈状态开放`
          : "",
  };
}

function dirty(batch: Set<string>, now = Date.now()) {
  if (disposed) return;
  const s = data.store;
  if (wasConnected !== s.conn.connected) {
    generation++;
    wasConnected = s.conn.connected;
    if (!s.conn.connected) lastCommandMode = '';
  }
  const currentMode = String(s.commandStatus.data?.mode || '');
  if ((lastCommandMode === 'return' || lastCommandMode === 'gravity') &&
      currentMode !== '' && currentMode !== lastCommandMode &&
      currentMode !== 'return' && currentMode !== 'gravity') {
    const restoreIds = new Set<number>([
      ...s.policyGainOverrides.keys(),
      ...(lastCommandMode === 'return' ? s.springTorqueLimits.keys() : []),
    ]);
    if (restoreIds.size > 0 && s.conn.connected && s.runtimeMode === 'bench') {
      void motorEnable.applySpringTorqueLimits([...restoreIds]).catch((err) => {
        console.warn('恢复用户增益/弹簧上限失败', err);
      });
    }
  }
  if (currentMode !== '') lastCommandMode = currentMode;
  const leaseStore = useLeaseStore(pinia);
  const canWriteControl = leaseStore.isOwner;
  const feedbackKey = `${generation}:${data.MODEL}`;
  const feedbackNeedsModel = s.bench.feedback && !s.bench.feedback.desired_model;
  if (s.conn.connected && canWriteControl && !feedbackSyncPending &&
      (feedbackKey !== feedbackSyncKey ||
        ((feedbackNeedsModel || feedbackSyncFailed) && now - feedbackSyncAt > 5000))) {
    const epoch = generation, model = data.MODEL;
    feedbackSyncKey = feedbackKey;
    feedbackSyncAt = now;
    feedbackSyncPending = true;
    void agent.setFeedbackModel(model).then(() => {
      if (epoch === generation && model === data.MODEL) {
        feedbackSyncFailed = false;
      }
    }).catch((error: unknown) => {
      if (epoch === generation && model === data.MODEL) {
        feedbackSyncFailed = true;
        console.warn('关节反馈模型同步失败', error);
      }
    }).finally(() => { feedbackSyncPending = false; });
  }
  if (s.conn.connected && !s.conn.benchLoaded) {
    s.conn.benchLoaded = true;
    void agent.refreshAgentControls();
  }
  if (s.conn.connected && !s.conn.autoLoaded) {
    s.conn.autoLoaded = true;
    const epoch = generation;
    void ros
      .waitSysStatus()
      .then((seen: boolean) => {
        if (seen && !disposed && epoch === generation && s.conn.connected)
          return device.loadParams();
      })
      .catch((error: unknown) => {
        notice.value = String(error);
      });
  }
  if (!s.selectedId && s.motors.size) {
    s.selectedId = s.motors.keys().next().value!;
    batch.add(data.DIRTY.SELECTED);
  }
  const wb = useWorkbenchStore(pinia);
  if (batch.has(data.DIRTY.EVENTS)) eventLog.value = s.events.slice();
  if (batch.has(data.DIRTY.BENCH)) {
    benchRevision.value++;
    wb.benchRevision++;
  }
  if (batch.has(data.DIRTY.PARAMS) || batch.has(data.DIRTY.SELECTED) || batch.has(data.DIRTY.TOPOLOGY)) {
    paramRevision.value++;
    wb.paramRevision++;
  }
  if (batch.has(data.DIRTY.MODEL) || batch.has(data.DIRTY.TOPOLOGY)) {
    wb.modelRevision++;
  }
  if (batch.has(data.DIRTY.TRAJ)) {
    wb.trajRevision++;
  }
  if (batch.has(data.DIRTY.IMU)) {
    wb.imuRevision++;
  }
  if (batch.has(data.DIRTY.NECK)) {
    wb.neckRevision++;
  }
  if (batch.has(data.DIRTY.STATUS) || batch.has(data.DIRTY.CONN) || batch.has(data.DIRTY.COMMAND) || batch.has(data.DIRTY.POLICY) || batch.has(data.DIRTY.TRAJ) || batch.has(data.DIRTY.NECK)) {
    statusRevision.value++;
    wb.statusRevision++;
  }
  if (batch.has(data.DIRTY.MOTION) || batch.has(data.DIRTY.TF)) {
    wb.fastMotionRevision++;
  }
  if (batch.has(data.DIRTY.MOTION) && now - lastMotionBumpAt >= 200) {
    lastMotionBumpAt = now;
    motionRevision.value++;
    wb.motionRevision++;
  }
  updateSnapshot();
}

async function start() {
  if (starting) return starting;
  starting = (async () => {
    try {
      if (
        import.meta.env.DEV
        || globalThis.navigator?.webdriver
        || new URLSearchParams(location.search).has("test_modules")
      ) {
        installTestHooks();
      }
      const leaseStore = useLeaseStore(pinia);
      ros.setBffObserver({
        onConfigure: (cfg) => leaseStore.configureTransport(cfg),
        onConnected: (hello) => {
          leaseStore.syncClientId(hello?.client_id);
          if (hello?.lease) leaseStore.applyLeaseState(hello.lease);
          void leaseStore.tryAutoAcquire(hello?.control_mode || 'bench').finally(() => {
            data.markDirty(data.DIRTY.CONN);
          });
        },
        onLease: (leaseState) => {
          leaseStore.applyLeaseState(leaseState);
          if (leaseStore.isOwner) data.markDirty(data.DIRTY.CONN);
        },
        onLeaseLost: () => {
          leaseStore.handleLeaseLost();
          data.markDirty(data.DIRTY.CONN);
        },
        onRtt: (rttMs) => leaseStore.setRtt(rttMs),
        onError: (detail) => {
          if (detail.code === 'lease_required') {
            leaseStore.handleLeaseLost();
            data.markDirty(data.DIRTY.CONN);
          }
          notice.value = detail.message;
        },
        onMotionLibrary: (payload) => {
          if (payload && typeof payload === 'object') {
            useWorkbenchStore(pinia).setMotionLibrary(payload as any);
          }
        },
      });
      const runtimeConfig = await bffClient.getRuntime();
      if (disposed) return;
      ros.configureControl(runtimeConfig);
      if (runtimeConfig.robot_model) data.setModel(runtimeConfig.robot_model);
      const render = () => {
        if (!disposed) {
          const wallNow = Date.now();
          const batch = data.consumeDirty(wallNow);
          if (batch) dirty(batch, wallNow);
          frame = requestAnimationFrame(render);
        }
      };
      frame = requestAnimationFrame(render);
      await data.loadModelJoints();
      if (disposed) return;
      eventLog.value = data.store.events.slice();
      updateSnapshot();
      initialized.value = true;
      ros.connect();
    } catch (error) {
      startupError.value =
        error instanceof Error ? error.message : String(error);
    }
  })();
  return starting;
}

export const runtime = {
  start,
  setModel(name: string) {
    if (disposed) return;
    data.setModel(name);
  },
  async setGravityEnabled(enabled: boolean, effortGain?: number) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    await gravity.setGravityEnabled(enabled, effortGain);
  },
  async setGravityGain(gain: number) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    await gravity.setGravityGain(gain);
  },
  async setJointGravityGain(joint: string, gain: number | null) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    await gravity.setJointGravityGain(joint, gain);
  },
  async clearAllJointGravityGains(joints: string[]) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    await gravity.clearAllJointGravityGains(joints);
  },
  async applyReturnMode(config: gravity.ReturnModeConfig) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    await gravity.applyReturnMode(config);
  },
  async exitReturnMode() {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    await gravity.exitReturnMode();
  },
  async setMotorEnabled(enabled: boolean) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    await motorEnable.setMotorEnabled(enabled);
  },
  releaseHold() {
    if (!initialized.value || disposed) return false;
    return gravity.releaseHold();
  },
  async readFirmwareParameter(name: string) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    return device.readFirmwareParameter(name);
  },
  async writeFirmwareParameters(updates: Record<string, number>) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    return device.writeFirmwareParameters(updates);
  },
  clearEvents() {
    if (disposed) return;
    data.store.events.length = 0;
    data.markDirty(data.DIRTY.EVENTS);
  },
  selectMotor(id: number) {
    if (disposed) return;
    data.store.selectedId = id;
    data.markDirty(data.DIRTY.SELECTED);
  },
  async setSpringTorqueLimit(id: number, limitNm: number) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    data.setSpringTorqueLimit(id, limitNm);
    return motorEnable.applySpringTorqueLimits([id]);
  },
  async setAllSpringTorqueLimits(limitNm: number) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    const ids = [...new Set<number>(
      (data.store.modelTransmissions?.groups || [])
        .flatMap((g: any) => (g.motors || []).map((m: any) => Number(m.id))),
    )].filter(id => Number.isInteger(id) && id >= 1 && id <= 64);
    data.setAllSpringTorqueLimits(ids, limitNm);
    return motorEnable.applySpringTorqueLimits(ids);
  },
  async resetSpringTorqueLimits() {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    const ids = [...new Set<number>(
      (data.store.modelTransmissions?.groups || [])
        .flatMap((g: any) => (g.motors || []).map((m: any) => Number(m.id))),
    )].filter(id => Number.isInteger(id) && id >= 1 && id <= 64);
    data.resetSpringTorqueLimits(ids);
    return motorEnable.applySpringTorqueLimits(ids);
  },
  async setMotorImpedance(
    id: number,
    opts: { kp?: number; kd?: number; maxSpringTorqueNm?: number },
  ) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    if (opts.kp !== undefined && opts.kd !== undefined) {
      data.setPolicyGains(id, opts.kp, opts.kd);
    }
    if (opts.maxSpringTorqueNm !== undefined) {
      data.setSpringTorqueLimit(id, opts.maxSpringTorqueNm);
    }
    return motorEnable.applySpringTorqueLimits([id]);
  },
  async setMotorImpedanceBatch(
    items: Array<{ id: number; kp?: number; kd?: number; maxSpringTorqueNm?: number }>,
  ) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    if (!items.length) return { applied: 0, savedOnly: true };
    const ids: number[] = [];
    for (const item of items) {
      if (item.kp !== undefined && item.kd !== undefined) {
        data.setPolicyGains(item.id, item.kp, item.kd);
      }
      if (item.maxSpringTorqueNm !== undefined) {
        data.setSpringTorqueLimit(item.id, item.maxSpringTorqueNm);
      }
      ids.push(item.id);
    }
    return motorEnable.applySpringTorqueLimits(ids);
  },
  async resetMotorImpedance(id?: number) {
    if (!initialized.value || disposed) throw new Error('工作区尚未就绪');
    if (id !== undefined) {
      data.resetPolicyGains([id]);
      data.resetSpringTorqueLimits([id]);
      return motorEnable.applySpringTorqueLimits([id]);
    }
    const ids = [...new Set<number>(
      (data.store.modelTransmissions?.groups || [])
        .flatMap((g: any) => (g.motors || []).map((m: any) => Number(m.id))),
    )].filter(mid => Number.isInteger(mid) && mid >= 1 && mid <= 64);
    data.resetPolicyGains(ids);
    data.resetSpringTorqueLimits(ids);
    return motorEnable.applySpringTorqueLimits(ids);
  },
  setNavigation(callback: (screen: string) => void) {
    navigation = callback;
  },
  wake() {
    if (!initialized.value || disposed) return;
    window.dispatchEvent(new Event("resize"));
  },
  async startAgent() {
    if (initialized.value) await agent.startAgent();
  },
  async stopAgent() {
    if (initialized.value) await agent.stopAgent();
  },
  async refreshAgentControls(background = false) {
    if (initialized.value) await agent.refreshAgentControls(background);
  },
  setActiveChannels(channels: string[]) {
    ros.setActiveChannels(channels);
  },
  onStopMotion(listener: () => void) {
    stopListeners.add(listener);
    return () => { stopListeners.delete(listener); };
  },
  async stopMotion() {
    if (!initialized.value) return false;
    // 无条件停止本地回放/取消待发策略并撤防实时动捕，绝不因 HTTP 异步发送而短路。
    actions.stopAll();
    for (const listener of stopListeners) {
      try { listener(); } catch { /* ignore listener errors */ }
    }
    if (!ros.isConnected()) {
      notice.value = "后端未连接，软停请求未发送；已停止本地回放与实时跟随";
      return false;
    }
    try {
      const res = await bffClient.triggerStop('operator_stop');
      const published = Boolean(res?.published);
      if (published && snapshot.value.gravity.enabled === true) {
        void agent.stopGravityFeedforward().catch(() => {});
      }
      notice.value = published
        ? "已请求全部软停（停用运动控制器）；请核对设备反馈"
        : "软停接口已受理但 ROS 网关未成功发布 /control/stop，请立即检查连接与急停！";
      return published;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      notice.value = `软停请求失败（${msg}），请立即检查后端或使用物理急停！`;
      return false;
    }
  },
  dispose() {
    disposed = true;
    lastCommandMode = '';
    generation++;
    cancelAnimationFrame(frame);
    stopListeners.clear();
    ros.disconnect();
  },
};

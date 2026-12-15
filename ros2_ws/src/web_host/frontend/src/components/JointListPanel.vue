<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from "vue";
import { releaseHold } from "../core/gravity_control";
import {
  buildJointTarget,
  buildNeckJointTarget,
  hasNeckSubsystem,
  isNeckAnyEnabled,
  isNeckJoint,
  jointControlError,
  neckControlError,
  neckJointNames,
} from "../core/joint_control";
import {
  hasAnyCustomJointLimits,
  jointLimitsParameter,
  resetAllJointLimitsParameter,
  resetJointLimitParameter,
} from "../core/joint_limits";
import { describeMotorEnable, isSimulationExternal } from "../core/motor_enable";
import { policyControlError } from "../core/motor_state";
import { callService, getConnectionGeneration, isConnected, pub } from "../core/ros";
import { MODEL, store } from "../core/store";
import { useWorkbenchStore } from "../stores/workbench";
import JointRow from "./JointRow.vue";

const STALE_MS = 1500;

defineProps<{ active: boolean }>();
const workbenchStore = useWorkbenchStore();

const rowRefs = ref<InstanceType<typeof JointRow>[]>([]);
const unitMode = ref<"rad" | "deg">(
  localStorage.getItem("robot2.jointUnit") === "deg" ? "deg" : "rad",
);
const filterQuery = ref("");
const slidersUnlocked = ref(false);
const pending = ref(false);
const nowMs = ref(Date.now());
const manualNotice = ref<{ text: string; warn: boolean } | null>(null);

let generation = -1;
let advertised = 0;
let sliderContext = "";
let disposed = false;
let ageTimer: ReturnType<typeof setInterval> | undefined;

const revision = computed(
  () => workbenchStore.fastMotionRevision
    + workbenchStore.statusRevision
    + workbenchStore.paramRevision
    + workbenchStore.modelRevision
    + workbenchStore.benchRevision
    + workbenchStore.neckRevision,
);

const joints = computed(() => {
  void workbenchStore.modelRevision;
  return store.modelJoints;
});

const neckJointNameSet = computed(() => {
  void workbenchStore.modelRevision;
  void workbenchStore.neckRevision;
  return new Set(neckJointNames(store, MODEL));
});

const bodyJoints = computed(() =>
  joints.value.filter((j: any) => !neckJointNameSet.value.has(j.name)),
);

const neckJoints = computed(() =>
  joints.value.filter((j: any) => neckJointNameSet.value.has(j.name)),
);

const neckSectionStatus = computed(() => {
  void revision.value;
  if (!neckJoints.value.length) return { text: "", cls: "" };
  if (simulationSelected()) return { text: "MuJoCo 外部仿真", cls: "" };
  const err = neckControlError(store, MODEL);
  if (!err) return { text: "独立子系统 · 已就绪", cls: "ok" };
  return { text: err, cls: "warn" };
});

function toggleUnit() {
  unitMode.value = unitMode.value === "rad" ? "deg" : "rad";
  localStorage.setItem("robot2.jointUnit", unitMode.value);
}

function isRowHidden(jointName: string): boolean {
  const q = filterQuery.value.trim().toLowerCase();
  return Boolean(q) && !jointName.toLowerCase().includes(q);
}

function simulationSelected(): boolean {
  return isSimulationExternal(store, MODEL);
}

function simulationSession() {
  const { data, last } = store.simPositionStatus;
  return simulationSelected()
    && store.bench.simulation.state === "running"
    && Date.now() - last < 2000
    && data?.model === MODEL
    && typeof data.session === "string"
    && data.session
    ? data
    : null;
}

function simulationBounds(name: string) {
  if (!simulationSelected()) return null;
  const session = simulationSession();
  const bounds = session?.limits?.[name];
  if (!Array.isArray(bounds) || bounds.length !== 2 || !bounds.every(Number.isFinite) || bounds[0] > bounds[1]) {
    return { lower: null, upper: null };
  }
  return {
    lower: bounds[0],
    upper: bounds[1],
    session: session.session,
    error: bounds[0] === bounds[1] ? "当前姿态下该轴的可动范围为 0，已锁定" : "",
  };
}

function commandContext(): string {
  return `${getConnectionGeneration()}:${simulationSession()?.session || ""}`;
}

function bridgeReady(): boolean {
  return store.conn.connected
    && store.transmissionStatus.data?.model === MODEL
    && Date.now() - store.transmissionStatus.last >= 0
    && Date.now() - store.transmissionStatus.last < 2500;
}

function cancelAllRows() {
  for (const row of rowRefs.value) row?.cancel?.();
}

function onSliderUnlockChange() {
  manualNotice.value = null;
  if (!slidersUnlocked.value) {
    cancelAllRows();
    if (
      !simulationSelected()
      && store.commandStatus.data?.mode === "follow"
      && store.commandStatus.data?.gravity_enabled === true
    ) {
      releaseHold();
    }
  }
}

watch(revision, () => {
  if (isConnected() && generation !== getConnectionGeneration()) {
    generation = getConnectionGeneration();
    advertised = Date.now();
  }
  const currentContext = `${getConnectionGeneration()}:${MODEL}`;
  if (currentContext !== sliderContext) {
    sliderContext = currentContext;
    slidersUnlocked.value = false;
  }
  const motorView = describeMotorEnable(store, MODEL);
  const anyJointEnabled = motorView.anyEnabled || isNeckAnyEnabled(store, MODEL);
  if (!simulationSelected() && !anyJointEnabled && slidersUnlocked.value) {
    slidersUnlocked.value = false;
    cancelAllRows();
  }
});

async function applyParameters(
  parameters: any[],
  isConfirmed: (data: any) => boolean,
  successMessage: string,
): Promise<string> {
  if (!bridgeReady() || pending.value) throw new Error("主机未就绪或正在更新关节控制设置");
  const model = MODEL;
  const connection = getConnectionGeneration();
  const started = Date.now();
  cancelAllRows();
  pending.value = true;
  try {
    const service = store.transmissionStatus.data.control_service
      || "/firmware_topic_bridge/set_parameters_atomically";
    const reply = await callService(service, "rcl_interfaces/srv/SetParametersAtomically", { parameters });
    if (disposed || model !== MODEL || connection !== getConnectionGeneration()) {
      throw new Error("连接或模型已变化，请重新提交关节控制设置");
    }
    if (!reply.result?.successful) throw new Error(reply.result?.reason || "主机拒绝更新关节控制设置");
    const deadline = Date.now() + 2500;
    while (Date.now() < deadline) {
      const rt = store.transmissionStatus;
      if (
        disposed
        || model !== MODEL
        || connection !== getConnectionGeneration()
        || !store.conn.connected
        || (rt.data?.control_service || "/firmware_topic_bridge/set_parameters_atomically") !== service
      ) {
        throw new Error("连接、模型或主机控制会话已变化，请重新提交限位");
      }
      if (rt.data?.model === model && rt.last >= started && isConfirmed(rt.data)) {
        return successMessage;
      }
      await new Promise((resolve) => setTimeout(resolve, 50));
    }
    throw new Error("主机已受理，但限位回读未确认；请核对当前生效范围");
  } finally {
    pending.value = false;
  }
}

const approx = (a: unknown, b: number) => typeof a === "number" && Math.abs(a - b) <= 1e-6;

function limitEditError(name?: string): string {
  if (simulationSelected()) return "仿真模式下使用模型几何范围，不支持自定义限位";
  if (name && isNeckJoint(store, MODEL, name)) return "颈部为独立子系统，软限位由 neck.yaml 管理";
  if (!bridgeReady()) return "主机控制会话未就绪";
  if (pending.value) return "正在更新关节控制设置";
  const cmd = store.commandStatus.data;
  if (cmd?.model === MODEL) {
    const active = Array.isArray(cmd.active_controllers) ? cmd.active_controllers : [];
    const activeMotion = active.filter((c: string) => c !== "gravity_controller");
    if (activeMotion.length || cmd.return_mode?.enabled || ["follow", "trajectory", "return"].includes(cmd.mode)) {
      return "请先停止运动控制器，再修改关节限位（失能或纯重力补偿态可修改）";
    }
  }
  if (name && !store.transmissionStatus.data?.joint_names?.includes(name)) {
    return "该关节未接入当前控制会话";
  }
  return "";
}

function syncLimits(joint: any, side: "lower" | "upper", value: number) {
  const parameter = jointLimitsParameter(store, MODEL, { name: joint.name, side, value });
  const expected = JSON.parse(parameter.value.string_value).joint_limits;
  return applyParameters(
    [parameter],
    (data: any) => {
      const target = data.configured_joint_limits?.[joint.name] ?? data.joint_limits?.[joint.name];
      const exp = expected[joint.name];
      return Boolean(target && exp && approx(target.lower, exp.lower) && approx(target.upper, exp.upper));
    },
    "主机关节限位已生效并保存（已回读确认）",
  );
}

function resetJointLimit(joint: any) {
  const parameter = resetJointLimitParameter(store, MODEL, joint.name);
  return applyParameters(
    [parameter],
    (data: any) => (
      Array.isArray(data.custom_joint_limit_names)
        ? !data.custom_joint_limit_names.includes(joint.name)
        : true
    ),
    `已恢复 ${joint.name} 默认限位`,
  );
}

async function onResetAllLimits() {
  if (disposed || limitEditError()) return;
  if (!window.confirm("确认将全部自定义关节软限位恢复为模型默认值？")) return;
  try {
    const parameter = resetAllJointLimitsParameter(store, MODEL);
    const confirmation = await applyParameters(
      [parameter],
      (data: any) => (
        Array.isArray(data.custom_joint_limit_names)
          ? data.custom_joint_limit_names.length === 0
          : true
      ),
      "已恢复全部关节默认限位",
    );
    if (!disposed) manualNotice.value = { text: confirmation, warn: false };
  } catch (error: any) {
    if (!disposed) manualNotice.value = { text: String(error?.message || error), warn: true };
  }
}

function sendError(name: string): string {
  if (simulationSelected()) {
    if (!store.conn.connected || store.runtimeMode === "readonly") return "工作台未连接或只读";
    const bounds = simulationBounds(name);
    if (!bounds?.session) return "仿真位置控制未就绪";
    if (bounds.error) return bounds.error;
    if (Date.now() - (store.jointStates.byName[name]?.at || 0) > 500) return "等待仿真关节反馈";
    return Date.now() - advertised < 300 ? "关节控制入口准备中" : "";
  }
  if (!slidersUnlocked.value) return "请先勾选「解锁滑块」";
  if (isNeckJoint(store, MODEL, name)) {
    return neckControlError(store, MODEL, name)
      || (Date.now() - advertised < 300 ? "关节控制入口准备中" : "");
  }
  const motorIds = store.modelTransmissions.groups
    .filter((group: any) => group.joints.includes(name))
    .flatMap((group: any) => group.motors.map((motor: any) => motor.id));
  return policyControlError(store, motorIds)
    || (pending.value ? "正在更新关节控制设置" : "")
    || jointControlError(store, MODEL, name)
    || (Date.now() - advertised < 300 ? "关节控制入口准备中" : "");
}

function send(joint: any, value: number): string {
  const blocked = sendError(joint.name);
  if (blocked) throw new Error(blocked);
  if (simulationSelected()) {
    const { lower, upper, session } = simulationBounds(joint.name)!;
    if (!Number.isFinite(value)) throw new Error("目标必须为有限值");
    const clampedVal = Math.min(upper, Math.max(lower, value));
    if (!pub("simJointTarget", { header: { frame_id: session }, name: [joint.name], position: [clampedVal] })) {
      throw new Error("连接已断开，未提交目标");
    }
    return clampedVal !== value
      ? `已钳位至 ${clampedVal.toFixed(3)} rad`
      : `已提交 ${clampedVal.toFixed(3)} rad`;
  }
  if (isNeckJoint(store, MODEL, joint.name)) {
    const message = buildNeckJointTarget(store, MODEL, joint, value);
    const sentVal = message.position[0]!;
    if (!pub("neckJointTarget", message)) throw new Error("连接已断开，未提交颈部目标");
    return sentVal !== value
      ? `已钳位至 ${sentVal.toFixed(3)} rad（经 neck_controller）`
      : `已提交 ${sentVal.toFixed(3)} rad（经 neck_controller）`;
  }
  const message = buildJointTarget(store, MODEL, joint, value);
  const sentVal = message.position[0]!;
  if (!pub("jointTarget", message)) throw new Error("连接已断开，未提交目标");
  const unit = joint.type === "prismatic" ? "m" : "rad";
  return sentVal !== value
    ? `已钳位至 ${sentVal.toFixed(3)} ${unit}，请核对实际反馈`
    : `已提交 ${sentVal.toFixed(3)} ${unit}，请核对实际反馈`;
}

const panelStatus = computed(() => {
  void revision.value;
  const simSelected = simulationSelected();
  const sim = simulationSession();
  const motorView = describeMotorEnable(store, MODEL);
  const neckEnabled = isNeckAnyEnabled(store, MODEL);
  const anyJointEnabled = motorView.anyEnabled || neckEnabled;
  const hasNeck = hasNeckSubsystem(store, MODEL);
  const hostReject = !simSelected && store.commandStatus.data?.model === MODEL
    ? String(store.commandStatus.data.reject || "")
    : "";
  const hostClamp = !simSelected && store.commandStatus.data?.model === MODEL
    ? String(store.commandStatus.data.clamp_notice || "")
    : "";
  const reason = simSelected
    ? sim?.reject || (sim ? "" : "等待 MuJoCo 位置控制")
    : hostReject
      ? `主机拒绝：${hostReject}`
      : !anyJointEnabled
        ? (hasNeck ? "请先在顶栏开启「整机使能」或在「颈部」面板使能舵机" : "请先在顶栏开启「整机使能」")
        : "";
  const text = manualNotice.value?.text ?? (
    simSelected
      ? reason || "MuJoCo 位置控制"
      : reason
        || (slidersUnlocked.value ? "滑块已解锁（拖动实时跟随）" : (!motorView.anyEnabled && neckEnabled ? "颈部舵机已使能（勾选解锁后可拖动颈部滑块）" : ""))
        || motorView.statusText
        || hostClamp
        || (slidersUnlocked.value ? "滑块已解锁（拖动实时跟随）" : "滑块已锁定（勾选解锁后可拖动）")
  );
  const warn = manualNotice.value?.warn ?? Boolean(reason || (neckEnabled ? (motorView.anyEnabled && motorView.warn) : motorView.warn));
  const resetAllHidden = simSelected || !bridgeReady() || !hasAnyCustomJointLimits(store, MODEL);
  const resetAllDisabled = Boolean(limitEditError());
  const feedback = store.bench.feedback;
  const feedbackText = feedback
    ? (feedback.error || `${feedback.reason}${feedback.model ? ` · ${feedback.model}` : ""}`)
    : "";
  const fresh = joints.value.filter((j: any) => {
    const reading = store.jointStates.byName[j.name];
    return reading && nowMs.value - reading.at < STALE_MS;
  }).length;
  return {
    simSelected,
    unlockDisabled: simSelected || !store.conn.connected || !anyJointEnabled,
    text,
    warn,
    resetAllHidden,
    resetAllDisabled,
    feedbackText,
    feedbackWarn: Boolean(feedback?.error),
    summaryText: joints.value.length ? `${fresh}/${joints.value.length} 关节` : "--",
  };
});

onMounted(() => {
  ageTimer = setInterval(() => {
    nowMs.value = Date.now();
  }, 1000);
});

onBeforeUnmount(() => {
  disposed = true;
  if (ageTimer !== undefined) clearInterval(ageTimer);
});
</script>

<template>
  <section v-show="active" data-workbench-panel="jointList" class="workbench-panel">
    <div class="panel-content">
      <details class="card" data-fold="joints" open>
        <summary title="关节表来自模型 URDF；数值与年龄来自 /joint_states，TF 由 robot_state_publisher 发布">
          关节 <span class="spacer" />
          <label
            class="joint-control-toggle"
            title="仅解锁关节滑块发送目标，不影响电机上电；关闭时自动释放滑块跟随保持"
            :hidden="panelStatus.simSelected"
            @click.stop
          >
            <input
              id="jointSliderUnlock"
              v-model="slidersUnlocked"
              type="checkbox"
              :disabled="panelStatus.unlockDisabled"
              @change="onSliderUnlockChange"
            />解锁滑块</label>
          <button
            id="btnJointUnit"
            type="button"
            class="tiny-btn secondary"
            aria-label="切换角度单位"
            @click.prevent.stop="toggleUnit"
          >
            {{ unitMode === 'deg' ? 'deg' : 'rad' }}
          </button>
          <span id="sumJoints" class="sum">{{ panelStatus.summaryText }}</span>
        </summary>
        <div class="joint-status-bar">
          <div id="jointControlResult" class="tiny muted" :class="{ warn: panelStatus.warn }" role="status">
            {{ panelStatus.text }}
          </div>
          <button
            id="btnResetAllLimits"
            type="button"
            class="tiny-btn secondary"
            title="将全部自定义关节软限位恢复为模型默认值"
            :hidden="panelStatus.resetAllHidden"
            :disabled="panelStatus.resetAllDisabled"
            @click="onResetAllLimits"
          >
            恢复默认限位
          </button>
        </div>
        <div id="jointFeedbackSource" class="tiny muted" :class="{ warn: panelStatus.feedbackWarn }">
          {{ panelStatus.feedbackText }}
        </div>
        <input
          id="jointFilter"
          v-model="filterQuery"
          type="search"
          class="joint-filter"
          placeholder="筛选关节…"
          aria-label="筛选关节"
          :hidden="joints.length <= 6"
        />
        <ul id="jointRows" class="joints">
          <template v-if="joints.length">
            <JointRow
              v-for="joint in bodyJoints"
              :key="`${MODEL}:${joint.name}`"
              ref="rowRefs"
              :joint="joint"
              :model="MODEL"
              :display-deg="unitMode === 'deg'"
              :now-ms="nowMs"
              :revision="revision"
              :hidden="isRowHidden(joint.name)"
              :send="send"
              :send-error="sendError"
              :sync-limits="syncLimits"
              :reset-joint-limit="resetJointLimit"
              :limit-edit-error="limitEditError"
              :simulation-bounds="simulationBounds"
              :command-context="commandContext"
            />
            <li
              v-if="neckJoints.length && neckJoints.some((j: any) => !isRowHidden(j.name))"
              class="joint-group-divider"
              aria-label="颈部独立子系统"
            >
              <span class="joint-group-title">颈部（独立子系统）</span>
              <span class="tiny muted" :class="neckSectionStatus.cls">{{ neckSectionStatus.text }}</span>
            </li>
            <JointRow
              v-for="joint in neckJoints"
              :key="`${MODEL}:${joint.name}`"
              ref="rowRefs"
              :joint="joint"
              :model="MODEL"
              :display-deg="unitMode === 'deg'"
              :now-ms="nowMs"
              :revision="revision"
              :hidden="isRowHidden(joint.name)"
              :send="send"
              :send-error="sendError"
              :sync-limits="syncLimits"
              :reset-joint-limit="resetJointLimit"
              :limit-edit-error="limitEditError"
              :simulation-bounds="simulationBounds"
              :command-context="commandContext"
            />
          </template>
          <li v-else class="empty">等待模型 URDF…</li>
        </ul>
      </details>
    </div>
  </section>
</template>

<style scoped>
.joint-group-divider {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-top: 8px;
  padding: 5px 6px 4px;
  border-top: 1px dashed var(--line-2);
  list-style: none;
}
.joint-group-title {
  font-size: 11px;
  font-weight: 600;
  color: var(--ink-2, var(--text));
}
.joint-group-divider .ok {
  color: var(--ok);
}
.joint-group-divider .warn {
  color: var(--warn);
}
</style>

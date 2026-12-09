<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from "vue";
import { ageText, fmt } from "../core/format";
import { createLatestTargetSender } from "../core/joint_control";
import {
  getConfiguredJointLimits,
  getJointLimits,
  isJointLimitCustomized,
  saveJointLimits,
} from "../core/joint_limits";
import { MODEL, selectGroups, selectJoint, store } from "../core/store";

const STALE_MS = 1500;

const props = defineProps<{
  joint: any;
  model: string;
  displayDeg: boolean;
  nowMs: number;
  revision: number;
  hidden: boolean;
  send: (joint: any, value: number) => string;
  sendError: (name: string) => string;
  syncLimits: (joint: any, side: "lower" | "upper", value: number) => Promise<string>;
  resetJointLimit: (joint: any) => Promise<string>;
  limitEditError: (name?: string) => string;
  simulationBounds: (name: string) => any;
  commandContext: () => string;
}>();

const lowerEditorEl = ref<HTMLInputElement | null>(null);
const upperEditorEl = ref<HTMLInputElement | null>(null);

const draft = ref<number | null>(null);
const editing = ref<"lower" | "upper" | null>(null);
const editValue = ref("");
const saving = ref(false);
const result = ref("");
const editError = ref("");
let disposed = false;
let boundsKey = "";

const isPrismatic = computed(() => props.joint.type === "prismatic");

const unitLabel = computed(() =>
  isPrismatic.value ? "m" : props.displayDeg ? "°" : "rad",
);

function formatVal(val: number, decimals = 3): string {
  if (isPrismatic.value || !props.displayDeg) return fmt(val, decimals);
  return fmt((val * 180) / Math.PI, 1);
}

const groups = computed(() => {
  void props.revision;
  return store.modelTransmissions.groups.filter((g: any) =>
    g.joints.includes(props.joint.name),
  );
});

const groupsCsv = computed(() => groups.value.map((g: any) => g.name).join(","));

const selected = computed(() => {
  void props.revision;
  const activeGroups = store.selectedGroup.split(",");
  return groups.value.some((g: any) => activeGroups.includes(g.name));
});

function selectRow() {
  selectJoint(props.joint.name);
  selectGroups(groups.value.map((g: any) => g.name));
}

function onRowClick(event: Event) {
  if (!(event.target as Element).closest("input,button")) selectRow();
}

const sender = createLatestTargetSender({
  isCurrent: (context) =>
    !disposed
    && props.model === MODEL
    && context === props.commandContext()
    && !document.hidden
    && !props.sendError(props.joint.name),
  send: (value) => {
    result.value = props.send(props.joint, value);
    editError.value = "";
  },
  onError: (error) => {
    editError.value = String((error as Error).message || error);
  },
});

const reading = computed(() => {
  void props.revision;
  return store.jointStates.byName[props.joint.name];
});

const age = computed(() => {
  void props.nowMs;
  return reading.value ? Math.max(0, Date.now() - reading.value.at) : Infinity;
});

const sim = computed(() => {
  void props.revision;
  return props.simulationBounds(props.joint.name);
});

const bounds = computed(() => {
  void props.revision;
  return sim.value ?? getJointLimits(store, props.model, props.joint);
});

const dynamic = computed(() => bounds.value.dynamic === true);

const available = computed(
  () => bounds.value.lower !== null && bounds.value.upper !== null && !bounds.value.error,
);

const customized = computed(() => {
  void props.revision;
  return !sim.value && isJointLimitCustomized(store, props.model, props.joint.name);
});

const configuredBounds = computed(() => {
  void props.revision;
  return sim.value ? bounds.value : getConfiguredJointLimits(store, props.model, props.joint);
});

function syncBoundsKey() {
  const cur = sim.value ?? getJointLimits(store, props.model, props.joint);
  boundsKey = JSON.stringify([cur.session, cur.lower, cur.upper]);
}

watch(
  [() => sim.value?.session, () => bounds.value.lower, () => bounds.value.upper],
  ([session, lower, upper]) => {
    const nextBounds = JSON.stringify([session, lower, upper]);
    if (boundsKey === nextBounds) return;
    boundsKey = nextBounds;
    const keepDraft = dynamic.value
      && !bounds.value.error
      && Number.isFinite(draft.value)
      && bounds.value.lower <= draft.value!
      && draft.value! <= bounds.value.upper;
    if (!keepDraft) {
      sender.cancel();
      draft.value = null;
      if (!saving.value) result.value = "";
    }
  },
  { immediate: true },
);

watch(
  () => Boolean(sim.value),
  (isSim) => {
    if (isSim && editing.value !== null) editing.value = null;
  },
);

const editBlocked = computed(() => {
  void props.revision;
  if (sim.value) return "仿真模式不支持自定义限位";
  if (saving.value) return "正在同步关节限位…";
  return props.limitEditError(props.joint.name) || "";
});

const feedbackFresh = computed(() =>
  Boolean(reading.value && Number.isFinite(reading.value.position) && age.value < STALE_MS),
);

const captureBlocked = computed(
  () => editBlocked.value || (!feedbackFresh.value ? "等待新鲜关节反馈后可设为限位" : ""),
);

const blocked = computed(() => {
  void props.revision;
  return (saving.value ? "正在同步关节限位…" : "")
    || bounds.value.error
    || (sim.value || available.value
      ? props.sendError(props.joint.name)
      : "单击左右端设置软限位");
});

watch(blocked, (val) => {
  if (val) sender.cancel();
});

const sliderMin = computed(() => (available.value ? String(bounds.value.lower) : "0"));
const sliderMax = computed(() => (available.value ? String(bounds.value.upper) : "1"));

const sliderValue = computed(() => {
  const value = draft.value ?? reading.value?.position;
  if (Number.isFinite(value) && available.value) {
    const clamped = Math.min(bounds.value.upper, Math.max(bounds.value.lower, value));
    return String(clamped);
  }
  if (available.value) {
    return String(Math.min(bounds.value.upper, Math.max(bounds.value.lower, 0)));
  }
  return "0.5";
});

const jdotBg = computed(() =>
  !reading.value ? "var(--dim-2)" : age.value >= STALE_MS ? "var(--warn)" : "var(--ok)",
);

const jposText = computed(() =>
  reading.value ? formatVal(reading.value.position, 3) : "--",
);

const jstateText = computed(() =>
  reading.value ? ageText(age.value) : "无反馈",
);

const targetText = computed(() =>
  `目标 ${Number.isFinite(draft.value) ? formatVal(draft.value!, 3) : "--"} ${unitLabel.value}`,
);

const msgInfo = computed(() => {
  void props.revision;
  const rejection = !sim.value && selected.value && store.commandStatus.data?.model === props.model
    ? store.commandStatus.data.reject
    : "";
  const hostClamp = !sim.value && selected.value && store.commandStatus.data?.model === props.model
    ? String(store.commandStatus.data.clamp_notice || "")
    : "";
  const text = editError.value
    || (rejection ? `主机拒绝：${rejection}` : "")
    || result.value
    || hostClamp
    || bounds.value.error
    || (selected.value ? blocked.value : "");
  const warn = Boolean(
    editError.value || rejection || (!result.value && !hostClamp && blocked.value),
  );
  return { text, warn };
});

function boundText(side: "lower" | "upper"): string {
  const shown = bounds.value[side] ?? configuredBounds.value[side];
  return shown === null
    ? sim.value || dynamic.value ? "—" : "设置"
    : formatVal(shown, 3);
}

function boundTitle(): string {
  if (sim.value) return "当前 MuJoCo 模型的仿真范围";
  return dynamic.value
    ? "单击编辑软限位（与耦合碰撞范围取交集）"
    : "单击编辑软限位";
}

function captureTitle(side: "lower" | "upper"): string {
  if (captureBlocked.value) return captureBlocked.value;
  return `点击将当前位置 (${formatVal(reading.value!.position, 3)} ${unitLabel.value}) 设为${side === "lower" ? "下限" : "上限"}`;
}

function onSliderInput(event: Event, final: boolean) {
  if (disposed || props.model !== MODEL || Boolean(blocked.value)) {
    sender.cancel();
    return;
  }
  const value = Number((event.target as HTMLInputElement).value);
  draft.value = available.value
    ? Math.min(bounds.value.upper, Math.max(bounds.value.lower, value))
    : value;
  selectRow();
  sender.update(draft.value, props.commandContext(), final);
}

function onNudge(dir: -1 | 1) {
  if (disposed || props.model !== MODEL || Boolean(blocked.value)) return;
  const step = isPrismatic.value ? 0.005 : Math.PI / 180;
  const base = draft.value ?? Number(sliderValue.value);
  const lo = Number(sliderMin.value);
  const hi = Number(sliderMax.value);
  const next = Math.min(hi, Math.max(lo, base + dir * step));
  draft.value = next;
  selectRow();
  sender.update(next, props.commandContext(), true);
}

async function beginEdit(side: "lower" | "upper") {
  if (Boolean(sim.value) || editing.value || saving.value) return;
  editing.value = side;
  editError.value = "";
  draft.value = null;
  result.value = "";
  sender.cancel();
  selectRow();
  const cfg = getConfiguredJointLimits(store, props.model, props.joint);
  editValue.value = cfg[side] === null ? "" : String(cfg[side]);
  await nextTick();
  const input = side === "lower" ? lowerEditorEl.value : upperEditorEl.value;
  input?.focus();
  input?.select();
}

function closeEdit() {
  editing.value = null;
}

async function commitEdit(side: "lower" | "upper") {
  if (disposed || props.model !== MODEL || editing.value !== side || saving.value) return;
  try {
    const raw = String(editValue.value ?? "").trim();
    if (!raw) throw new Error("软限位不能为空");
    saving.value = true;
    sender.cancel();
    const confirmation = await props.syncLimits(props.joint, side, Number(raw));
    if (disposed || props.model !== MODEL) return;
    const cfg = getConfiguredJointLimits(store, props.model, props.joint);
    closeEdit();
    editError.value = "";
    syncBoundsKey();
    result.value = confirmation;
    try {
      saveJointLimits(props.model, props.joint, cfg);
    } catch (error: any) {
      editError.value = `主机限位已生效，本地记录未保存：${error.message}`;
    }
  } catch (error: any) {
    if (!disposed && props.model === MODEL) editError.value = String(error.message || error);
  } finally {
    saving.value = false;
  }
}

async function captureLimit(side: "lower" | "upper") {
  if (disposed || props.model !== MODEL || saving.value || Boolean(captureBlocked.value)) return;
  const r = store.jointStates.byName[props.joint.name];
  const ageVal = r ? Date.now() - r.at : Infinity;
  if (!r || !Number.isFinite(r.position) || ageVal >= STALE_MS) {
    editError.value = "等待新鲜关节反馈后可设为限位";
    return;
  }
  try {
    saving.value = true;
    editError.value = "";
    result.value = "";
    sender.cancel();
    selectRow();
    await props.syncLimits(props.joint, side, r.position);
    if (disposed || props.model !== MODEL) return;
    const cfg = getConfiguredJointLimits(store, props.model, props.joint);
    syncBoundsKey();
    result.value = `已将当前位置 ${formatVal(r.position, 3)} ${unitLabel.value} 设为${side === "lower" ? "下限" : "上限"}（已保存）`;
    try {
      saveJointLimits(props.model, props.joint, cfg);
    } catch (error: any) {
      editError.value = `主机限位已生效，本地记录未保存：${error.message}`;
    }
  } catch (error: any) {
    if (!disposed && props.model === MODEL) editError.value = String(error.message || error);
  } finally {
    saving.value = false;
  }
}

async function onResetLimit() {
  if (disposed || props.model !== MODEL || saving.value || Boolean(editBlocked.value)) return;
  try {
    saving.value = true;
    editError.value = "";
    result.value = "";
    sender.cancel();
    selectRow();
    const resetMessage = await props.resetJointLimit(props.joint);
    syncBoundsKey();
    result.value = resetMessage;
  } catch (error: any) {
    if (!disposed && props.model === MODEL) editError.value = String(error.message || error);
  } finally {
    saving.value = false;
  }
}

const onVisibility = () => {
  if (document.hidden) sender.cancel();
};

onMounted(() => {
  document.addEventListener("visibilitychange", onVisibility);
});

onBeforeUnmount(() => {
  disposed = true;
  editing.value = null;
  sender.dispose();
  document.removeEventListener("visibilitychange", onVisibility);
});

defineExpose({ cancel: () => sender.cancel() });
</script>

<template>
  <li
    class="joint-row"
    :class="{ on: selected, 'is-custom': customized }"
    :data-joint="joint.name"
    :data-groups="groupsCsv"
    :hidden="hidden"
    :title="`关节 ${joint.name} · ${joint.parent} → ${joint.child} · 实际反馈 ${unitLabel}`"
    @click="onRowClick"
  >
    <div class="joint-row-head">
      <span class="jdot" :style="{ background: jdotBg }" />
      <span class="jid">{{ joint.name }}</span>
      <span class="jpos" :title="`实际位置 ${unitLabel}`">{{ jposText }}</span>
      <span class="jstate" :class="{ warn: age >= STALE_MS }">{{ jstateText }}</span>
      <button
        type="button"
        class="tiny-btn secondary joint-reset"
        data-reset-limit
        :hidden="!customized"
        :disabled="Boolean(editBlocked)"
        title="恢复该关节默认限位"
        aria-label="恢复默认限位"
        @click="onResetLimit"
      >↺</button>
      <span
        class="joint-message info-badge"
        :class="{ warn: msgInfo.warn }"
        tabindex="0"
        :hidden="!msgInfo.text"
        :title="msgInfo.text"
        :aria-label="msgInfo.text"
      >!</span>
    </div>
    <span class="joint-slider-control">
      <button
        type="button"
        class="tiny-btn secondary joint-capture"
        data-capture="lower"
        :disabled="Boolean(captureBlocked)"
        :title="captureTitle('lower')"
        :aria-label="`将当前位置设为 ${joint.name} 下限`"
        @click="captureLimit('lower')"
      >⇤</button>
      <button
        type="button"
        class="joint-bound"
        data-bound="lower"
        :hidden="editing === 'lower'"
        :disabled="Boolean(sim)"
        :title="boundTitle()"
        :aria-label="`${joint.name} 下限 ${unitLabel}`"
        @click="beginEdit('lower')"
        @keydown.enter.prevent="beginEdit('lower')"
        @keydown.f2.prevent="beginEdit('lower')"
      >{{ boundText('lower') }}</button>
      <input
        ref="lowerEditorEl"
        v-model="editValue"
        type="number"
        step="any"
        class="joint-bound-editor"
        data-bound-editor="lower"
        :hidden="editing !== 'lower'"
        :disabled="saving"
        :aria-label="`编辑 ${joint.name} 下限 ${unitLabel}`"
        @blur="commitEdit('lower')"
        @keydown.enter.prevent="commitEdit('lower')"
        @keydown.esc.prevent="closeEdit(); editError = ''"
      />
      <button
        type="button"
        class="tiny-btn secondary joint-nudge"
        data-nudge="-1"
        :disabled="Boolean(blocked)"
        aria-label="微调减小"
        @click="onNudge(-1)"
      >−</button>
      <span class="joint-range">
        <input
          type="range"
          step="0.001"
          :min="sliderMin"
          :max="sliderMax"
          :value="sliderValue"
          :disabled="Boolean(blocked)"
          :title="blocked || `拖动连续发送目标 ${unitLabel}（最高 20 Hz），松手提交最终位置`"
          :aria-label="`${joint.name} 目标 ${unitLabel}`"
          @input="onSliderInput($event, false)"
          @change="onSliderInput($event, true)"
        />
        <span class="joint-target-value">{{ targetText }}</span>
      </span>
      <button
        type="button"
        class="tiny-btn secondary joint-nudge"
        data-nudge="1"
        :disabled="Boolean(blocked)"
        aria-label="微调增大"
        @click="onNudge(1)"
      >+</button>
      <button
        type="button"
        class="joint-bound"
        data-bound="upper"
        :hidden="editing === 'upper'"
        :disabled="Boolean(sim)"
        :title="boundTitle()"
        :aria-label="`${joint.name} 上限 ${unitLabel}`"
        @click="beginEdit('upper')"
        @keydown.enter.prevent="beginEdit('upper')"
        @keydown.f2.prevent="beginEdit('upper')"
      >{{ boundText('upper') }}</button>
      <input
        ref="upperEditorEl"
        v-model="editValue"
        type="number"
        step="any"
        class="joint-bound-editor"
        data-bound-editor="upper"
        :hidden="editing !== 'upper'"
        :disabled="saving"
        :aria-label="`编辑 ${joint.name} 上限 ${unitLabel}`"
        @blur="commitEdit('upper')"
        @keydown.enter.prevent="commitEdit('upper')"
        @keydown.esc.prevent="closeEdit(); editError = ''"
      />
      <button
        type="button"
        class="tiny-btn secondary joint-capture"
        data-capture="upper"
        :disabled="Boolean(captureBlocked)"
        :title="captureTitle('upper')"
        :aria-label="`将当前位置设为 ${joint.name} 上限`"
        @click="captureLimit('upper')"
      >⇥</button>
    </span>
  </li>
</template>

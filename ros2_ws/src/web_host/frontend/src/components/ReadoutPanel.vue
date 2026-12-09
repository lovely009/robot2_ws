<script setup lang="ts">
import { computed, onMounted, reactive, ref, watch } from "vue";
import { initialized, motionRevision, paramRevision, runtime, snapshot, statusRevision } from "../runtime";
import { describeMotorState } from "../core/motor_state";
import { ageText, busLabel, fmt } from "../core/format";
import {
  getDefaultPolicyGains,
  getDefaultSpringTorqueLimit,
  getPolicyGains,
  getSpringTorqueLimit,
  orderedMotorIds,
  store,
} from "../core/store";

const props = defineProps<{ active: boolean }>();
const contentRoot = ref<HTMLElement>();
const isCardsMode = ref(false);

type ModelFilter = "all" | "r58" | "r48" | "vaxor";
const modelFilter = ref<ModelFilter>("all");
const batchKpInput = ref("");
const batchKdInput = ref("");
const batchSpringInput = ref("");
const springBusy = ref(false);
const springMessage = ref("");

const drafts = reactive<Record<number, { kp: string; kd: string; spring: string }>>({});
const editedIds = reactive(new Set<number>());

const motorIds = computed(() => {
  void statusRevision.value;
  void paramRevision.value;
  const fromModel = [...new Set<number>(
    (store.modelTransmissions?.groups || [])
      .flatMap((g: any) => (g.motors || []).map((m: any) => Number(m.id))),
  )].filter(id => Number.isInteger(id) && id >= 1 && id <= 64).sort((a, b) => a - b);
  return fromModel.length ? fromModel : orderedMotorIds();
});

function motorModelTag(id: number): "r58" | "r48" | "vaxor" | "other" {
  const topoName = String(store.motors.get(id)?.topo?.model_name || "");
  if (/r58/i.test(topoName)) return "r58";
  if (/r48/i.test(topoName)) return "r48";
  if (/vaxor/i.test(topoName)) return "vaxor";
  const def = getDefaultPolicyGains(id);
  const defSpring = getDefaultSpringTorqueLimit(id);
  if (def && def.kp > 0 && def.kp < 1) return "vaxor";
  if (def && (def.kp >= 50 || (def.kp >= 25 && defSpring > 1.2))) return "r58";
  if (def && def.kp >= 5) return "r48";
  return "other";
}

function motorModelLabel(id: number): string {
  const topoName = store.motors.get(id)?.topo?.model_name;
  if (topoName) return String(topoName).replace("cerb_", "").replace("_101", "");
  const tag = motorModelTag(id);
  return tag === "r58" ? "R58" : tag === "r48" ? "R48" : tag === "vaxor" ? "VAXOR" : "--";
}

function motorJointLabel(id: number): string {
  const direct = store.modelTransmissions?.direct_joints?.[id];
  if (direct) return String(direct);
  const group = (store.modelTransmissions?.groups || []).find(
    (g: any) => Array.isArray(g.motors) && g.motors.some((m: any) => Number(m.id) === id),
  );
  return group?.name ? String(group.name) : "";
}

function isSpringLimitedLive(id: number): boolean {
  const flags = Number(store.motors.get(id)?.status?.limit_flags ?? 0);
  return (flags & (1 << 4)) !== 0;
}

function effectiveValues(id: number): { kp: number; kd: number; spring: number } {
  const gains = getPolicyGains(id);
  return {
    kp: gains ? gains.kp : 0,
    kd: gains ? gains.kd : 0,
    spring: getSpringTorqueLimit(id),
  };
}

function isRowDirty(id: number): boolean {
  const d = drafts[id];
  if (!d) return false;
  const eff = effectiveValues(id);
  return Number(d.kp) !== eff.kp || Number(d.kd) !== eff.kd || Number(d.spring) !== eff.spring;
}

function isRowOverridden(id: number): boolean {
  return store.policyGainOverrides.has(id) || store.springTorqueLimits.has(id);
}

function markRowEdited(id: number) {
  if (isRowDirty(id)) editedIds.add(id);
  else editedIds.delete(id);
}

function syncRowDraft(id: number, force = false) {
  if (force) editedIds.delete(id);
  if (!force && drafts[id] && editedIds.has(id)) return;
  const eff = effectiveValues(id);
  drafts[id] = {
    kp: String(eff.kp),
    kd: String(eff.kd),
    spring: String(eff.spring),
  };
}

watch(
  [motorIds, () => store.modelTransmissions, () => store.transmissionStatus?.data],
  ([ids]) => {
    for (const id of ids) syncRowDraft(id, false);
  },
  { immediate: true },
);

const filteredMotorIds = computed(() => {
  void statusRevision.value;
  if (modelFilter.value === "all") return motorIds.value;
  return motorIds.value.filter(id => motorModelTag(id) === modelFilter.value);
});

const dirtyIds = computed(() => {
  void statusRevision.value;
  return motorIds.value.filter(isRowDirty);
});

const activeSpringCaps = computed(() => {
  void statusRevision.value;
  return motorIds.value
    .map(id => [id, getSpringTorqueLimit(id)] as const)
    .filter(([, v]) => Number.isFinite(v) && v > 0)
    .sort((a, b) => a[0] - b[0]);
});

function validateAxis(id: number, kp: number, kd: number, spring: number): string | null {
  if (!Number.isFinite(kp) || kp < 0 || !Number.isFinite(kd) || kd < 0 || !Number.isFinite(spring) || spring < 0) {
    return `m${id} 参数须为 ≥ 0 的有限数值`;
  }
  const tag = motorModelTag(id);
  if (tag === "vaxor") {
    if (kp > 0.65535) return `m${id} (VAXOR) Kp 不能超过 0.65535`;
    if (kd > 655.35) return `m${id} (VAXOR) Kd 不能超过 655.35`;
    if (spring > 2.0) return `m${id} (VAXOR) 弹簧上限建议 ≤ 2.0 N·m`;
  } else {
    if (kp > 500) return `m${id} (CERB) Kp 不能超过 500`;
    if (kd > 20) return `m${id} (CERB) Kd 不能超过 20`;
    if (spring > 60) return `m${id} (CERB) 弹簧上限不能超过 60 N·m`;
  }
  return null;
}

async function applyRow(id: number) {
  if (springBusy.value) return;
  const d = drafts[id];
  if (!d) return;
  const kp = Number(d.kp);
  const kd = Number(d.kd);
  const spring = Number(d.spring);
  const err = validateAxis(id, kp, kd, spring);
  if (err) {
    springMessage.value = err;
    return;
  }
  springBusy.value = true;
  springMessage.value = "";
  try {
    const res = await runtime.setMotorImpedance(id, { kp, kd, maxSpringTorqueNm: spring });
    syncRowDraft(id, true);
    const desc = `Kp=${kp}, Kd=${kd}, 上限=${spring > 0 ? `${spring} N·m` : "关闭(0)"}`;
    springMessage.value = res.savedOnly ? `已保存 m${id} ${desc}（使能后生效）` : `已下发 m${id} ${desc}`;
  } catch (e) {
    springMessage.value = e instanceof Error ? e.message : String(e);
  } finally {
    springBusy.value = false;
  }
}

async function resetRow(id: number) {
  if (springBusy.value) return;
  springBusy.value = true;
  springMessage.value = "";
  try {
    const res = await runtime.resetMotorImpedance(id);
    syncRowDraft(id, true);
    springMessage.value = res.savedOnly ? `已恢复 m${id} 默认（使能后生效）` : `已恢复 m${id} 模型默认参数`;
  } catch (e) {
    springMessage.value = e instanceof Error ? e.message : String(e);
  } finally {
    springBusy.value = false;
  }
}

async function applyAllDirty() {
  if (springBusy.value || !dirtyIds.value.length) return;
  const items: Array<{ id: number; kp: number; kd: number; maxSpringTorqueNm: number }> = [];
  for (const id of dirtyIds.value) {
    const d = drafts[id]!;
    const kp = Number(d.kp);
    const kd = Number(d.kd);
    const spring = Number(d.spring);
    const err = validateAxis(id, kp, kd, spring);
    if (err) {
      springMessage.value = err;
      return;
    }
    items.push({ id, kp, kd, maxSpringTorqueNm: spring });
  }
  springBusy.value = true;
  springMessage.value = "";
  try {
    const res = await runtime.setMotorImpedanceBatch(items);
    for (const item of items) syncRowDraft(item.id, true);
    springMessage.value = res.savedOnly
      ? `已保存 ${items.length} 台电机修改（使能后生效）`
      : `已批量下发 ${res.applied} 台已使能电机修改`;
  } catch (e) {
    springMessage.value = e instanceof Error ? e.message : String(e);
  } finally {
    springBusy.value = false;
  }
}

async function applyBatchFiltered(clearSpringOnly = false) {
  if (springBusy.value || !filteredMotorIds.value.length) return;
  const kpSet = !clearSpringOnly && batchKpInput.value.trim() !== "";
  const kdSet = !clearSpringOnly && batchKdInput.value.trim() !== "";
  const spSet = clearSpringOnly || batchSpringInput.value.trim() !== "";
  if (!kpSet && !kdSet && !spSet) {
    springMessage.value = "请至少填写一项批量值（Kp / Kd / 上限）";
    return;
  }
  const items: Array<{ id: number; kp?: number; kd?: number; maxSpringTorqueNm?: number }> = [];
  for (const id of filteredMotorIds.value) {
    const eff = effectiveValues(id);
    const kp = kpSet ? Number(batchKpInput.value) : eff.kp;
    const kd = kdSet ? Number(batchKdInput.value) : eff.kd;
    const spring = clearSpringOnly ? 0 : spSet ? Number(batchSpringInput.value) : eff.spring;
    const err = validateAxis(id, kp, kd, spring);
    if (err) {
      springMessage.value = err;
      return;
    }
    const item: { id: number; kp?: number; kd?: number; maxSpringTorqueNm?: number } = { id };
    if (kpSet || kdSet) {
      item.kp = kp;
      item.kd = kd;
    }
    if (spSet) item.maxSpringTorqueNm = spring;
    items.push(item);
  }
  springBusy.value = true;
  springMessage.value = "";
  try {
    const res = await runtime.setMotorImpedanceBatch(items);
    for (const item of items) syncRowDraft(item.id, true);
    springMessage.value = res.savedOnly
      ? `已对当前筛选 ${items.length} 台保存批量设置（使能后生效）`
      : `已对当前筛选 ${res.applied} 台已使能电机下发批量设置`;
  } catch (e) {
    springMessage.value = e instanceof Error ? e.message : String(e);
  } finally {
    springBusy.value = false;
  }
}

async function resetAllDefaults() {
  if (springBusy.value) return;
  springBusy.value = true;
  springMessage.value = "";
  try {
    const res = await runtime.resetMotorImpedance();
    for (const id of motorIds.value) syncRowDraft(id, true);
    springMessage.value = res.savedOnly
      ? "已恢复全部电机模型默认 Kp/Kd 与弹簧上限（使能后生效）"
      : `已恢复 ${res.applied} 台电机模型默认 Kp/Kd 与弹簧上限`;
  } catch (e) {
    springMessage.value = e instanceof Error ? e.message : String(e);
  } finally {
    springBusy.value = false;
  }
}

const motorStatusRows = computed(() => {
  void statusRevision.value;
  void motionRevision.value;
  void paramRevision.value;
  const selectedId = snapshot.value.selectedId;
  return orderedMotorIds().map((id) => {
    const r = store.motors.get(id) || {};
    const t = r.topo || {};
    const st = r.status || {};
    const mo = r.motion || {};
    const view = describeMotorState(store, id);
    const fault = Boolean(view.fault || view.vendorFaultCode);
    const springLimited = ((Number(st.limit_flags) || 0) & (1 << 4)) !== 0;
    const busIndex = Number.isInteger(st.bus_index) ? st.bus_index : t.bus_index;
    const err = "--";
    const detail = [
      `位置 ${fmt(mo.position, 3)} rad`,
      `速度 ${fmt(mo.velocity, 3)} rad/s`,
      `力矩 ${fmt(mo.effort, 3)} N·m`,
      `电流 ${fmt(st.current, 2)} A`,
      `温度 ${fmt(st.temperature, 1)} °C`,
      `跟随误差 ${err}`,
      `命令源 ${["无", "快照", "轨迹"][mo.target_source] || "--"}`,
      fault ? view.health : "故障 无",
      ...(springLimited ? ["弹簧限力 触发"] : []),
      `测量年龄 ${ageText(mo.state_age_ms)}`,
    ].join(" · ");
    const stateText = `${view.connection} · ${view.lifecycle} · ${view.execution} · ${view.health} · ${view.protocol}`;
    return {
      id,
      selected: id === selectedId,
      modelName: String(t.model_name || "未绑定型号"),
      online: view.online,
      fault,
      lifecycle: view.lifecycle,
      connection: view.connection,
      busLabelText: busLabel(busIndex),
      controlDetailText: fault
        ? String(view.health)
        : `${view.execution} · ${view.protocol}${springLimited ? " · 弹簧限力" : ""}`,
      posText: fmt(mo.position, 3),
      velText: fmt(mo.velocity, 3),
      curText: fmt(st.current, 2),
      effText: fmt(mo.effort, 3),
      tempText: fmt(st.temperature, 1),
      stateText,
      detail,
    };
  });
});

const onlineStatusCount = computed(() =>
  motorStatusRows.value.filter((row) => row.online).length,
);

const selTitleText = computed(() => {
  void statusRevision.value;
  void paramRevision.value;
  const id = snapshot.value.selectedId;
  if (!id || isCardsMode.value) return "电机状态";
  const r = store.motors.get(id) || {};
  const t = r.topo || {};
  const st = r.status || {};
  const busIndex = Number.isInteger(st.bus_index) ? st.bus_index : t.bus_index;
  return `m${id} · ${busLabel(busIndex)} · ${t.model_name || "未绑定"} · ${describeMotorState(store, id).lifecycle}`;
});

const selSumText = computed(() =>
  motorStatusRows.value.length ? `${onlineStatusCount.value}/${motorStatusRows.value.length} 在线` : "--",
);

onMounted(() => {
  isCardsMode.value = Boolean(contentRoot.value?.closest(".objects-area, .motor-inspector-panel"));
});
</script>

<template>
  <section v-show="active" data-workbench-panel="readout" class="workbench-panel readout-split-panel">
    <div ref="contentRoot" class="panel-content readout-split-content" :class="{ 'readout-cards': isCardsMode }">
      <details class="card readout-fold" data-fold="spring-limit" open>
        <summary>
          <span>电机阻抗与增益（Kp / Kd / 阻抗上限）</span>
          <span class="spacer" />
          <span class="sum">
            {{ activeSpringCaps.length ? `${activeSpringCaps.length} 台已设上限` : '0=关闭阻抗限幅' }}{{ dirtyIds.length ? ` · ${dirtyIds.length} 项待应用` : '' }}
          </span>
        </summary>
        <div class="spring-limit-box" style="flex:1 1 0;min-height:0;display:flex;flex-direction:column;gap:6px;padding:6px 2px 2px;overflow:hidden;">
          <div class="tiny muted" style="line-height:1.4;">
            0=关闭阻抗限幅（仅硬件峰值/前馈兜底）；&gt;0 启用总阻抗限幅（弹簧+阻尼）并按总力矩非对称预算。按型号筛选可安全批量调节。
          </div>
          <div style="display:flex;align-items:center;gap:4px;flex-wrap:wrap;">
            <span class="tiny muted">型号：</span>
            <button v-for="f in ([['all','全部'],['r58','R58'],['r48','R48'],['vaxor','VAXOR']] as const)" :key="f[0]"
              type="button" class="tiny-btn" :class="{ secondary: modelFilter !== f[0] }"
              @click="modelFilter = f[0]">{{ f[1] }}</button>
          </div>
          <div style="display:flex;align-items:center;gap:6px;flex-wrap:wrap;">
            <span class="tiny muted">批量</span>
            <input v-model="batchKpInput" aria-label="批量 Kp" type="number" min="0" step="1" placeholder="Kp 不改" :disabled="!filteredMotorIds.length || springBusy" style="width:68px;" />
            <input v-model="batchKdInput" aria-label="批量 Kd" type="number" min="0" step="0.1" placeholder="Kd 不改" :disabled="!filteredMotorIds.length || springBusy" style="width:68px;" />
            <input v-model="batchSpringInput" aria-label="批量弹簧上限" type="number" min="0" step="0.1" placeholder="上限 N·m" :disabled="!filteredMotorIds.length || springBusy" style="width:78px;" />
            <button type="button" class="tiny-btn secondary" :disabled="!initialized || !filteredMotorIds.length || springBusy" @click="applyBatchFiltered(false)">应用筛选</button>
            <button type="button" class="tiny-btn secondary" :disabled="!initialized || !filteredMotorIds.length || springBusy" @click="applyBatchFiltered(true)">清空筛选上限(0)</button>
            <button type="button" class="tiny-btn" :disabled="!initialized || !dirtyIds.length || springBusy" @click="applyAllDirty">应用全部修改({{ dirtyIds.length }})</button>
            <button type="button" class="tiny-btn secondary" :disabled="!initialized || !motorIds.length || springBusy" @click="resetAllDefaults">全部恢复默认</button>
          </div>
          <div v-if="springMessage || snapshot.connected === false" class="tiny muted" role="status">{{ springMessage || '未连接主机' }}</div>
          <div class="spring-rows">
            <div v-for="id in filteredMotorIds" :key="id"
              @click="runtime.selectMotor(id)"
              :style="{
                display: 'flex',
                alignItems: 'center',
                gap: '4px',
                flexWrap: 'nowrap',
                padding: '3px 5px',
                borderRadius: '6px',
                border: isRowDirty(id) ? '1px solid #f59e0b' : store.selectedId === id ? '1px solid rgba(96,165,250,0.6)' : '1px solid rgba(148,163,184,0.18)',
                background: isRowDirty(id) ? 'rgba(245,158,11,0.08)' : isRowOverridden(id) ? 'rgba(59,130,246,0.07)' : 'transparent',
              }">
              <div style="min-width:86px;flex:1 1 86px;display:flex;align-items:center;gap:4px;overflow:hidden;white-space:nowrap;">
                <strong style="font-size:12px;">m{{ id }}</strong>
                <span class="tiny muted">{{ motorModelLabel(id) }}</span>
                <span v-if="motorJointLabel(id)" class="tiny muted" style="opacity:0.8;overflow:hidden;text-overflow:ellipsis;">{{ motorJointLabel(id) }}</span>
                <span v-if="isSpringLimitedLive(id)" style="font-size:10px;padding:1px 5px;border-radius:999px;background:rgba(245,158,11,0.2);color:#fbbf24;">限力中</span>
              </div>
              <label class="tiny muted" style="display:flex;align-items:center;gap:2px;flex:0 0 auto;">
                Kp
                <input v-model="drafts[id]!.kp" :aria-label="`m${id} Kp`" type="number" min="0"
                  :step="motorModelTag(id) === 'vaxor' ? 0.001 : 1" :disabled="springBusy" style="width:52px;" @input="markRowEdited(id)" />
              </label>
              <label class="tiny muted" style="display:flex;align-items:center;gap:2px;flex:0 0 auto;">
                Kd
                <input v-model="drafts[id]!.kd" :aria-label="`m${id} Kd`" type="number" min="0" step="0.1"
                  :disabled="springBusy" style="width:46px;" @input="markRowEdited(id)" />
              </label>
              <label class="tiny muted" style="display:flex;align-items:center;gap:2px;flex:0 0 auto;">
                上限
                <input v-model="drafts[id]!.spring" :aria-label="`m${id} 弹簧上限`" type="number" min="0" step="0.1"
                  :disabled="springBusy" style="width:48px;" @input="markRowEdited(id)" />
              </label>
              <button type="button" class="tiny-btn secondary" :disabled="!initialized || springBusy" @click.stop="applyRow(id)">应用</button>
              <button type="button" class="tiny-btn secondary" :disabled="!initialized || springBusy" @click.stop="resetRow(id)">默认</button>
            </div>
            <div v-if="!filteredMotorIds.length" class="tiny muted">当前筛选下无电机</div>
          </div>
        </div>
      </details>
      <details class="card readout-fold" data-fold="sel" open>
        <summary><span id="selTitle">{{ selTitleText }}</span><span class="spacer" /><span id="selSum" class="sum">{{ selSumText }}</span></summary>
        <div class="motor-status-body">
          <div id="motorCards" class="motor-cards" :hidden="!isCardsMode">
            <template v-if="motorStatusRows.length">
              <button
                v-for="row in motorStatusRows"
                :key="row.id"
                type="button"
                class="motor-card"
                :class="{ on: row.selected }"
                :data-id="row.id"
                :aria-pressed="row.selected"
                :title="row.detail"
                @click="runtime.selectMotor(row.id)"
              >
                <span class="motor-card-heading">
                  <span class="motor-card-id-group"><strong>m{{ row.id }}</strong><span class="motor-card-model">{{ row.modelName }}</span></span>
                  <span
                    class="motor-card-state"
                    :class="{ fault: row.fault, online: !row.fault && row.online }"
                    :title="row.stateText"
                  >{{ row.lifecycle }}</span>
                </span>
                <span class="motor-card-meta">
                  <span class="motor-card-bus"><i class="dot" :class="row.online ? 'green' : 'amber'" />{{ row.busLabelText }} · {{ row.connection }}</span>
                  <span class="motor-card-control-detail" :class="{ fault: row.fault }">{{ row.controlDetailText }}</span>
                </span>
                <span class="motor-card-metrics">
                  <span><span>位置 <small>rad</small></span><b>{{ row.posText }}</b></span>
                  <span><span>速度 <small>rad/s</small></span><b>{{ row.velText }}</b></span>
                  <span><span>电流 <small>A</small></span><b>{{ row.curText }}</b></span>
                  <span><span>力矩 <small>N·m</small></span><b>{{ row.effText }}</b></span>
                  <span><span>温度 <small>°C</small></span><b>{{ row.tempText }}</b></span>
                </span>
              </button>
            </template>
            <div v-else class="motor-card-empty">等待电机反馈</div>
          </div>
          <div class="table-wrap" :hidden="isCardsMode">
            <table class="jstates">
              <thead>
                <tr><th>ID</th><th class="num">位置</th><th class="num">力矩</th><th class="num">温度</th><th>状态</th></tr>
              </thead>
              <tbody id="selRows">
                <template v-if="motorStatusRows.length">
                  <tr
                    v-for="row in motorStatusRows"
                    :key="row.id"
                    :class="{ on: row.selected }"
                    :data-id="row.id"
                    :title="row.detail"
                    @click="runtime.selectMotor(row.id)"
                  >
                    <td class="jid">m{{ row.id }}</td>
                    <td class="num">{{ row.posText }}</td>
                    <td class="num">{{ row.effText }}</td>
                    <td class="num">{{ row.tempText }}</td>
                    <td class="jst" :class="{ warn: row.fault }">{{ row.stateText }}</td>
                  </tr>
                </template>
                <tr v-else class="empty"><td colspan="5">等待 motor_topology…</td></tr>
              </tbody>
            </table>
          </div>
        </div>
      </details>
    </div>
  </section>
</template>

<style scoped>
.readout-split-panel {
  flex: 1 1 0;
  height: 100%;
  min-height: 0;
  display: flex;
  flex-direction: column;
  overflow: hidden !important;
}
.readout-split-content {
  flex: 1 1 0;
  min-height: 0;
  display: flex;
  flex-direction: column;
  overflow: hidden;
}
.readout-fold {
  flex: 0 0 auto;
  min-height: 0;
}
.readout-fold[open] {
  flex: 1 1 0;
  min-height: 0;
  display: flex;
  flex-direction: column;
  overflow: hidden;
}
.readout-fold[open]::details-content {
  flex: 1 1 0;
  min-height: 0;
  display: flex;
  flex-direction: column;
  overflow: hidden;
}
.readout-fold > summary {
  flex: 0 0 auto;
}
.readout-fold + .readout-fold {
  border-top: 1px solid rgba(148, 163, 184, 0.16);
}
.spring-limit-box > :not(.spring-rows) {
  flex-shrink: 0;
}
.spring-rows {
  flex: 1 1 0;
  min-height: 0;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 4px;
  padding-right: 2px;
}
.motor-status-body {
  flex: 1 1 0;
  min-height: 0;
  overflow-y: auto;
}
</style>

<script setup lang="ts">
import { computed, ref, watch } from "vue";
import { initialized, motionRevision, runtime, snapshot, statusRevision } from "../runtime";
import { MODEL, store } from "../core/store";
import { controlGroups } from "../core/joint_control";

defineProps<{ active: boolean }>();

const STORAGE_PREFIX = "robot2.returnStandardAnglesDeg.";

const gravityState = computed(() => snapshot.value.gravity);
const modelJoints = computed(() => {
  void statusRevision.value;
  return (store.modelJoints || []) as { name: string; lower: number; upper: number }[];
});
const groups = computed(() => {
  void statusRevision.value;
  return (controlGroups(store) || []) as {
    name: string;
    joints: string[];
    motors: { id: number }[];
    gravity_excluded?: boolean;
  }[];
});

// --- Section 1: Gravity Compensation Gain [0, 2] & Per-Joint Overrides ---
const globalGain = ref(1.0);
const gainBusy = ref(false);
const gainStatus = ref("");
const selectedJoint = ref("");
const jointGainInput = ref("1.0");
const jointGainBusy = ref(false);
const jointGainStatus = ref("");

watch(
  () => gravityState.value.effortGain,
  (val) => {
    if (typeof val === "number" && Number.isFinite(val)) {
      globalGain.value = Number(val.toFixed(2));
    }
  },
  { immediate: true },
);

watch(
  modelJoints,
  (joints) => {
    if (!joints.length) {
      selectedJoint.value = "";
      return;
    }
    if (!joints.some((j) => j.name === selectedJoint.value)) {
      selectedJoint.value = joints[0]!.name;
    }
  },
  { immediate: true },
);

watch(selectedJoint, (name) => {
  if (!name) return;
  const ov = gravityState.value.jointEffortGains?.[name];
  jointGainInput.value = Number.isFinite(ov) ? String(ov) : String(globalGain.value);
});

const overrideEntries = computed(() => {
  return Object.entries(gravityState.value.jointEffortGains || {}).sort(([a], [b]) =>
    a.localeCompare(b),
  );
});

async function applyGlobalGain(target?: number) {
  if (gainBusy.value) return;
  const val = target !== undefined ? target : Number(globalGain.value);
  if (!Number.isFinite(val) || val < 0 || val > 2) {
    gainStatus.value = "比例须在 [0, 2] 范围内";
    return;
  }
  globalGain.value = val;
  gainBusy.value = true;
  gainStatus.value = "";
  try {
    await runtime.setGravityGain(val);
    gainStatus.value = gravityState.value.enabled === true
      ? `全局重力比例已生效：${val.toFixed(2)}`
      : `全局重力比例已预设：${val.toFixed(2)}（开启重力补偿后生效）`;
  } catch (e) {
    gainStatus.value = e instanceof Error ? e.message : String(e);
  } finally {
    gainBusy.value = false;
  }
}

async function applyJointGain(clear = false) {
  if (jointGainBusy.value || !selectedJoint.value) return;
  const val = clear ? null : Number(jointGainInput.value);
  if (val !== null && (!Number.isFinite(val) || val < 0 || val > 2)) {
    jointGainStatus.value = "单关节比例须在 [0, 2] 范围内";
    return;
  }
  jointGainBusy.value = true;
  jointGainStatus.value = "";
  try {
    await runtime.setJointGravityGain(selectedJoint.value, val);
    jointGainStatus.value =
      val === null
        ? `已恢复 ${selectedJoint.value} 跟随全局`
        : `已覆盖 ${selectedJoint.value} = ${val.toFixed(2)}`;
  } catch (e) {
    jointGainStatus.value = e instanceof Error ? e.message : String(e);
  } finally {
    jointGainBusy.value = false;
  }
}

async function clearAllJointGains() {
  if (jointGainBusy.value || !overrideEntries.value.length) return;
  jointGainBusy.value = true;
  jointGainStatus.value = "";
  try {
    await runtime.clearAllJointGravityGains(overrideEntries.value.map(([name]) => name));
    jointGainStatus.value = "已清空全部单关节覆盖";
  } catch (e) {
    jointGainStatus.value = e instanceof Error ? e.message : String(e);
  } finally {
    jointGainBusy.value = false;
  }
}

// --- Section 2: Standard Pose Return Mode & Group Locking ---
const maxErrorDeg = ref(5.0);
const maxReturnTorqueNm = ref(2.0);
const kdScale = ref(0.0);
const lockedGroups = ref<string[]>([]);
const anglesDeg = ref<Record<string, number>>({});
const jointSearch = ref("");
const returnBusy = ref(false);
const returnStatus = ref("");

const isReturnActive = computed(() => gravityState.value.mode === "return");
const equivalentKp = computed(() => {
  if (maxReturnTorqueNm.value <= 0 || maxErrorDeg.value <= 0) return 0;
  return maxReturnTorqueNm.value / ((maxErrorDeg.value * Math.PI) / 180);
});

function loadStoredAngles(model: string, joints: string[]) {
  const next: Record<string, number> = {};
  let stored: Record<string, number> = {};
  let hasStored = false;
  try {
    const raw = localStorage.getItem(`${STORAGE_PREFIX}${model}`);
    if (raw) {
      stored = JSON.parse(raw) || {};
      hasStored = Object.keys(stored).length > 0;
    }
  } catch {
    stored = {};
  }
  for (const name of joints) {
    const v = Number(stored[name]);
    next[name] = Number.isFinite(v) ? v : 0;
  }
  anglesDeg.value = next;
  if (!hasStored && joints.length) {
    void loadStandingPose(true);
  }
}

function saveStoredAngles() {
  try {
    localStorage.setItem(`${STORAGE_PREFIX}${MODEL}`, JSON.stringify(anglesDeg.value));
  } catch {
    /* ignore storage error */
  }
}

function isCoupledGroup(group: { joints: string[]; motors: { id: number }[] }): boolean {
  return group.joints.length > 1 || group.motors.length > 1;
}

function isGravityExcludedGroup(group: { joints: string[]; motors: { id: number }[]; gravity_excluded?: boolean }): boolean {
  return group.gravity_excluded === true || isCoupledGroup(group);
}

function mandatoryLockedGroupNames(): string[] {
  return groups.value.filter(isGravityExcludedGroup).map((g) => g.name);
}

function withMandatoryLocked(names: string[]): string[] {
  const set = new Set([...names, ...mandatoryLockedGroupNames()]);
  return groups.value.map((g) => g.name).filter((n) => set.has(n));
}

function applyDefaultLockedPreset() {
  lockedGroups.value = groups.value
    .filter((g) => {
      if (isGravityExcludedGroup(g)) return true;
      return g.motors.some((m) => {
        const modelName = store.motors.get(Number(m.id))?.topo?.model_name || "";
        return /vaxor/i.test(modelName);
      });
    })
    .map((g) => g.name);
}

watch(
  [() => snapshot.value.model, modelJoints, groups],
  ([model, joints], oldVal) => {
    const prevModel = oldVal?.[0];
    if (model !== prevModel || !Object.keys(anglesDeg.value).length) {
      loadStoredAngles(
        model || MODEL,
        joints.map((j) => j.name),
      );
    }
    if (!lockedGroups.value.length && groups.value.length) {
      applyDefaultLockedPreset();
    } else if (groups.value.length) {
      lockedGroups.value = withMandatoryLocked(lockedGroups.value);
    }
  },
  { immediate: true },
);

const filteredJoints = computed(() => {
  const q = jointSearch.value.trim().toLowerCase();
  if (!q) return modelJoints.value;
  return modelJoints.value.filter((j) => j.name.toLowerCase().includes(q));
});

function groupMotorLabel(group: { motors: { id: number }[] }): string {
  return group.motors
    .map((m) => {
      const id = Number(m.id);
      const name = store.motors.get(id)?.topo?.model_name;
      return name ? `m${id}(${name})` : `m${id}`;
    })
    .join("、");
}

function toggleGroupLock(groupName: string, locked: boolean) {
  const group = groups.value.find((g) => g.name === groupName);
  if (group && isGravityExcludedGroup(group) && !locked) return;
  const set = new Set(lockedGroups.value);
  if (locked) set.add(groupName);
  else set.delete(groupName);
  lockedGroups.value = withMandatoryLocked(Array.from(set));
}

function captureCurrentPose() {
  void motionRevision.value;
  const next = { ...anglesDeg.value };
  for (const j of modelJoints.value) {
    const rad = store.jointStates?.byName?.[j.name]?.position;
    if (Number.isFinite(rad)) {
      next[j.name] = Number(((rad * 180) / Math.PI).toFixed(2));
    }
  }
  anglesDeg.value = next;
  saveStoredAngles();
  returnStatus.value = "已采集当前关节角到标准姿态";
}

function zeroAllAngles() {
  const next: Record<string, number> = {};
  for (const j of modelJoints.value) next[j.name] = 0;
  anglesDeg.value = next;
  saveStoredAngles();
  returnStatus.value = "已填入标定零位（全轴 0°）";
}

async function loadStandingPose(silent = false) {
  if (!silent) returnStatus.value = "";
  try {
    const resp = await fetch(`/robot_sim/models/${encodeURIComponent(MODEL)}/config/standing.json`);
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
    const doc = await resp.json();
    const next = { ...anglesDeg.value };
    for (const j of modelJoints.value) {
      const rad = Number(doc[j.name]);
      if (Number.isFinite(rad)) next[j.name] = Number(((rad * 180) / Math.PI).toFixed(2));
    }
    anglesDeg.value = next;
    if (!silent) {
      saveStoredAngles();
      returnStatus.value = "已加载标准姿态（standing.json）";
    }
  } catch (e) {
    if (!silent) {
      returnStatus.value = `加载标准姿态失败：${e instanceof Error ? e.message : String(e)}`;
    }
  }
}

function setAngleDeg(name: string, raw: string) {
  const val = Number(raw);
  anglesDeg.value = {
    ...anglesDeg.value,
    [name]: Number.isFinite(val) ? val : 0,
  };
  saveStoredAngles();
}

function buildConfig(enabled: boolean) {
  const standard_angles_rad: Record<string, number> = {};
  for (const j of modelJoints.value) {
    const deg = Number(anglesDeg.value[j.name] ?? 0);
    standard_angles_rad[j.name] = (Number.isFinite(deg) ? deg : 0) * (Math.PI / 180);
  }
  return {
    enabled,
    max_error_deg: Number(maxErrorDeg.value),
    max_return_torque_nm: Number(maxReturnTorqueNm.value),
    kd_scale: Number(kdScale.value),
    locked_groups: [...lockedGroups.value],
    standard_angles_rad,
  };
}

async function submitReturnMode(enabled: boolean) {
  if (returnBusy.value) return;
  returnBusy.value = true;
  returnStatus.value = "";
  try {
    if (enabled) {
      await runtime.applyReturnMode(buildConfig(true));
      returnStatus.value = "已开启标准姿态回正";
    } else {
      await runtime.exitReturnMode();
      returnStatus.value = "已退出标准姿态回正";
    }
  } catch (e) {
    returnStatus.value = e instanceof Error ? e.message : String(e);
  } finally {
    returnBusy.value = false;
  }
}
</script>

<template>
  <section v-show="active" class="workbench-panel compliance-panel">
    <div class="panel-content">
      <details class="card" open>
        <summary>
          <span>重力补偿比例（0 ~ 2.0）</span>
          <span class="spacer" />
          <span class="sum">{{ gravityState.effortGain !== null ? gravityState.effortGain.toFixed(2) : "--" }}</span>
        </summary>
        <div class="compliance-box">
          <div class="compliance-row">
            <input
              v-model.number="globalGain"
              aria-label="全局重力比例滑块"
              type="range"
              min="0"
              max="2"
              step="0.05"
              :disabled="!initialized || gainBusy"
              style="flex:1;min-width:90px;"
            />
            <input
              v-model.number="globalGain"
              aria-label="全局重力比例数值"
              type="number"
              min="0"
              max="2"
              step="0.05"
              :disabled="!initialized || gainBusy"
              style="width:68px;"
            />
            <button type="button" class="tiny-btn secondary" :disabled="!initialized || gainBusy || gravityState.effortGain === null || gravityState.pending" @click="applyGlobalGain()">应用</button>
            <button type="button" class="tiny-btn secondary" :disabled="!initialized || gainBusy || gravityState.effortGain === null || gravityState.pending" @click="applyGlobalGain(1.0)">1.0</button>
          </div>
          <div v-if="gainStatus" class="tiny muted" role="status">{{ gainStatus }}</div>

          <div class="compliance-row" style="margin-top:6px;">
            <select v-model="selectedJoint" aria-label="选择单关节重力覆盖" :disabled="!modelJoints.length || jointGainBusy" style="flex:1;min-width:110px;">
              <option v-for="j in modelJoints" :key="j.name" :value="j.name">{{ j.name }}</option>
            </select>
            <input
              v-model="jointGainInput"
              aria-label="单关节重力比例"
              type="number"
              min="0"
              max="2"
              step="0.05"
              :disabled="!selectedJoint || jointGainBusy"
              style="width:68px;"
            />
            <button type="button" class="tiny-btn secondary" :disabled="!initialized || !selectedJoint || jointGainBusy" @click="applyJointGain(false)">覆盖</button>
            <button type="button" class="tiny-btn secondary" :disabled="!initialized || !selectedJoint || jointGainBusy" @click="applyJointGain(true)">跟随</button>
          </div>
          <div v-if="overrideEntries.length" class="compliance-row">
            <span class="tiny muted" style="flex:1;line-height:1.4;">
              已覆盖：{{ overrideEntries.map(([n, v]) => `${n}:${v.toFixed(2)}`).join(" · ") }}
            </span>
            <button type="button" class="tiny-btn secondary" :disabled="!initialized || jointGainBusy" @click="clearAllJointGains">清空覆盖</button>
          </div>
          <div v-if="jointGainStatus" class="tiny muted" role="status">{{ jointGainStatus }}</div>
        </div>
      </details>

      <details class="card" open>
        <summary>
          <span>标准姿态回正 & 分组锁定</span>
          <span class="spacer" />
          <span class="sum">{{ isReturnActive ? "回正中" : `${lockedGroups.length}/${groups.length} 组锁定` }}</span>
        </summary>
        <div class="compliance-box">
          <div class="compliance-row">
            <button
              type="button"
              class="tiny-btn"
              :disabled="!initialized || returnBusy"
              @click="submitReturnMode(true)"
            >{{ isReturnActive ? "应用热更新" : "开启回正" }}</button>
            <button
              type="button"
              class="tiny-btn secondary"
              :disabled="!initialized || returnBusy || !isReturnActive"
              @click="submitReturnMode(false)"
            >退出回正</button>
            <span class="tiny muted">等效 kp={{ equivalentKp.toFixed(1) }} N·m/rad</span>
          </div>

          <div class="compliance-grid">
            <label class="tiny">饱和误差 (°)
              <input v-model.number="maxErrorDeg" aria-label="回正饱和角误差" type="number" min="0.5" max="180" step="0.5" :disabled="returnBusy" />
            </label>
            <label class="tiny">最大回弹 (N·m)
              <input v-model.number="maxReturnTorqueNm" aria-label="最大回弹力矩" type="number" min="0" max="100" step="0.5" :disabled="returnBusy" />
            </label>
            <label class="tiny">阻尼比例 kd
              <input v-model.number="kdScale" aria-label="阻尼比例" type="number" min="0" max="1" step="0.05" :disabled="returnBusy" />
            </label>
          </div>

          <div class="compliance-row" style="margin-top:4px;">
            <span class="tiny muted">分组预设：</span>
            <button type="button" class="tiny-btn secondary" :disabled="returnBusy" @click="applyDefaultLockedPreset">差动/小电机锁定</button>
            <button type="button" class="tiny-btn secondary" :disabled="returnBusy" @click="lockedGroups = mandatoryLockedGroupNames()">仅非补偿锁定</button>
            <button type="button" class="tiny-btn secondary" :disabled="returnBusy" @click="lockedGroups = groups.map(g => g.name)">全锁定</button>
          </div>

          <div class="group-lock-list">
            <label v-for="g in groups" :key="g.name" class="group-lock-item">
              <input
                type="checkbox"
                :checked="lockedGroups.includes(g.name)"
                :disabled="returnBusy || isGravityExcludedGroup(g)"
                @change="toggleGroupLock(g.name, ($event.target as HTMLInputElement).checked)"
              />
              <span class="group-name">{{ g.name }}</span>
              <span class="tiny muted">{{ isCoupledGroup(g) ? "耦合连杆 · 高刚度位置控制" : isGravityExcludedGroup(g) ? "不重力补偿 · 高刚度位置控制" : (lockedGroups.includes(g.name) ? "位置锁定" : "柔顺回正") }} · {{ groupMotorLabel(g) }}</span>
            </label>
          </div>

          <div v-if="returnStatus" class="tiny muted" role="status">{{ returnStatus }}</div>
        </div>
      </details>

      <details class="card">
        <summary>
          <span>标准姿态角度 (°)</span>
          <span class="spacer" />
          <span class="sum">{{ modelJoints.length }} 轴</span>
        </summary>
        <div class="compliance-box">
          <div class="compliance-row">
            <button type="button" class="tiny-btn secondary" :disabled="returnBusy || !modelJoints.length" @click="captureCurrentPose">采集当前姿态</button>
            <button type="button" class="tiny-btn secondary" :disabled="returnBusy || !modelJoints.length" @click="() => loadStandingPose()">标准姿态</button>
            <button type="button" class="tiny-btn secondary" :disabled="returnBusy || !modelJoints.length" @click="zeroAllAngles">标定零位</button>
          </div>
          <input v-model="jointSearch" type="search" class="joint-filter" placeholder="筛选标准姿态关节…" aria-label="筛选标准姿态关节" />
          <div class="angle-table">
            <div v-for="j in filteredJoints" :key="j.name" class="angle-row">
              <span class="angle-name" :title="j.name">{{ j.name }}</span>
              <input
                type="number"
                step="0.5"
                :value="anglesDeg[j.name] ?? 0"
                :aria-label="`标准角度 ${j.name}`"
                :disabled="returnBusy"
                @change="setAngleDeg(j.name, ($event.target as HTMLInputElement).value)"
              />
            </div>
          </div>
        </div>
      </details>
    </div>
  </section>
</template>

<style scoped>
.compliance-box {
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding: 6px 2px 2px;
}
.compliance-row {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
}
.compliance-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 6px;
}
.compliance-grid label {
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.compliance-grid input {
  width: 100%;
  box-sizing: border-box;
}
.group-lock-list {
  display: flex;
  flex-direction: column;
  gap: 4px;
  max-height: 180px;
  overflow-y: auto;
}
.group-lock-item {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 12px;
}
.group-name {
  font-weight: 500;
}
.angle-table {
  display: flex;
  flex-direction: column;
  gap: 4px;
  max-height: 220px;
  overflow-y: auto;
}
.angle-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  font-size: 12px;
}
.angle-name {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.angle-row input {
  width: 74px;
}
</style>

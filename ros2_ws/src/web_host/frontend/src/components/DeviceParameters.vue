<script setup lang="ts">
import { computed, onMounted, reactive, ref } from 'vue';
import { bffClient } from '../api/bff_client';
import {
  allMotorsZeroError,
  applyDefaultMitScalesToAllMotors,
  clearMotorFault,
  globalMitScaleError,
  globalMitTargetIds,
  motorDeviceParameterError,
  motorZeroError,
  onlineMotorIds,
  refreshMotorParams,
  saveMotorDeviceParameters,
  setAllMotorsZero,
  setMotorDirection,
  setMotorKdMax,
  setMotorKpMax,
  setMotorNodeId,
  setMotorPMax,
  setMotorTMax,
  setMotorVMax,
  setMotorZero,
  zeroEligibleMotorIds,
} from '../core/device';
import { fmt, fmtParam } from '../core/format';
import { describeMotorState } from '../core/motor_state';
import { DIRTY, markDirty, motorHasDeviceParams, paramReadState, paramRowIds, store } from '../core/store';
import { motionRevision, paramRevision, statusRevision } from '../runtime';

const props = defineProps<{ active: boolean }>();

const motorSpecs = ref<Record<string, any> | null>(null);
const directionDrafts = reactive<Record<number, number>>({});
const nodeIdDrafts = reactive<Record<number, string>>({});
const tMaxDrafts = reactive<Record<number, string>>({});
const kpMaxDrafts = reactive<Record<number, string>>({});
const kdMaxDrafts = reactive<Record<number, string>>({});
const pMaxDrafts = reactive<Record<number, string>>({});
const vMaxDrafts = reactive<Record<number, string>>({});

onMounted(() => {
  bffClient.getMotorSpecs()
    .then(d => {
      motorSpecs.value = d.motor_types || {};
      markDirty(DIRTY.PARAMS);
    })
    .catch(() => {
      motorSpecs.value = {};
    });
});

const connected = computed(() => {
  void statusRevision.value;
  return store.conn.connected;
});

const allIds = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  return [...new Set([...store.motors.keys(), ...store.paramCache.keys()])].sort((a, b) => a - b);
});

const selectedMotor = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  return allIds.value.includes(store.selectedId) ? store.selectedId : allIds.value[0];
});

const selectedHasDeviceParams = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  const id = selectedMotor.value;
  return id === undefined ? true : motorHasDeviceParams(id);
});

const paramIds = computed(() => {
  void paramRevision.value;
  return paramRowIds(true);
});

const selectionHintText = computed(() => {
  const selected = selectedMotor.value;
  if (selected === undefined) return '等待电机反馈后读取参数。';
  return `电机 ${selected} 暂无参数，请读取电机参数。`;
});

const showSelectionHint = computed(() => {
  const selected = selectedMotor.value;
  return !(selected !== undefined && store.paramCache.has(selected));
});

const sumDevText = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  let conflict = 0;
  for (const r of store.motors.values()) {
    const st = r.status || {}, t = r.topo || {};
    if (t.conflict || st.lifecycle === 7) conflict++;
  }
  return store.paramCache.size
    ? `${store.paramCache.size} 台已报告${conflict ? ` · 未初始化 ${conflict}` : ''}`
    : '未读取';
});

const paramResult = computed(() => {
  void paramRevision.value;
  return store.results.get('paramResult') || null;
});

const saveError = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  return motorDeviceParameterError(store.selectedId);
});

function rawValue(row: any, field: string, value: number): string {
  const isCerb = row.topo?.protocol === 1;
  if (!isCerb || !Number.isFinite(value)) return '';
  if (field === 'pos_min' || field === 'pos_max') {
    return `${Math.round(value * 65536 / (2 * Math.PI))} cnt`;
  }
  const model = row.topo?.model_name || '';
  const spec = motorSpecs.value ? motorSpecs.value[model] : null;
  if (field === 'torque_limit') {
    if (!spec) return '';
    const peakT = Number(spec.peak_torque_nm);
    const peakI = Number(spec.peak_current_amp);
    const nmPerAmp = (Number.isFinite(peakT) && peakT > 0 && Number.isFinite(peakI) && peakI > 0)
      ? (peakT / peakI)
      : (Number(spec.torque_constant_nm_per_amp) * Number(spec.gear_ratio) * Number(spec.gear_efficiency));
    if (Number.isFinite(nmPerAmp) && nmPerAmp > 0) {
      return `${Math.round((value / nmPerAmp) * 1000)} mA`;
    }
    return '';
  }
  const gear = spec ? Number(spec.gear_ratio) : NaN;
  if (field === 'vel_limit' && Number.isFinite(gear) && gear > 0) {
    return `${Math.round(value * gear * 60 / (2 * Math.PI))} RPM`;
  }
  return '';
}

function fieldHint(v: any, row: any, f: string): string {
  const dev = rawValue(row, f, v.pick[f]);
  const mismatch = v.rec[f] === v.dev[f] ? '' : `；记录 ${fmtParam(v.rec[f])} / 驱动板 ${fmtParam(v.dev[f])}`;
  return (dev ? `设备端 ${dev}` : '') + mismatch;
}

const motorItems = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  void motorSpecs.value;
  return paramIds.value.map((id) => {
    const v = store.paramCache.get(id);
    const pick = v.pick;
    const row = store.motors.get(id) || {};
    const model = row.topo?.model_name || '';
    const view = describeMotorState(store, id);
    const availability = paramReadState(id);
    const hasDeviceParams = motorHasDeviceParams(id);
    const srcText = !hasDeviceParams ? '无驱动板参数'
      : availability.verified ? '驱动板 · 已核对'
        : availability.device === 12 ? '驱动板 · 完整回读'
          : availability.device ? '部分设备回读 · 未核对'
            : availability.record ? '固件记录 · 未核对' : '无有效参数';
    const hasFault = Boolean(view.fault || view.vendorFaultCode);
    const pillClass = hasFault || !view.online ? 'off' : view.active ? 'on' : 'mid';
    const pillTitle = hasFault
      ? `${view.connection} · ${view.health} · ${view.protocol}`
      : `${view.connection} · ${view.execution} · ${view.protocol}`;
    const unprotected = pick.limit_protect === 0;
    const protectCell = Number.isFinite(pick.limit_protect)
      ? (pick.limit_protect === 1 ? '开启' : '关闭') : '未读取';
    const dirValue = directionDrafts[id] ?? pick.direction;
    const dirSelectValue = [0, 1].includes(dirValue) ? String(dirValue) : '';
    const nodeIdInputValue = nodeIdDrafts[id] ?? (Number.isFinite(pick.node_id) ? String(Math.round(pick.node_id)) : '');
    const tMaxInputValue = tMaxDrafts[id] ?? (Number.isFinite(pick.t_max) ? String(Math.round(pick.t_max)) : '');
    const kpMaxInputValue = kpMaxDrafts[id] ?? (Number.isFinite(pick.kp_max) ? String(Math.round(pick.kp_max)) : '');
    const kdMaxInputValue = kdMaxDrafts[id] ?? (Number.isFinite(pick.kd_max) ? String(Math.round(pick.kd_max)) : '');
    const pMaxInputValue = pMaxDrafts[id] ?? (Number.isFinite(pick.p_max) ? pick.p_max.toFixed(2) : '');
    const vMaxInputValue = vMaxDrafts[id] ?? (Number.isFinite(pick.v_max) ? pick.v_max.toFixed(2) : '');
    const nodeIdNum = Number(nodeIdInputValue);
    const tMaxNum = Number(tMaxInputValue);
    const kpMaxNum = Number(kpMaxInputValue);
    const kdMaxNum = Number(kdMaxInputValue);
    const pMaxNum = Number(pMaxInputValue);
    const vMaxNum = Number(vMaxInputValue);
    const nodeIdInRange = nodeIdInputValue.trim() !== '' && Number.isInteger(nodeIdNum) && nodeIdNum >= 1 && nodeIdNum <= 64;
    const nodeIdConflict = nodeIdInRange && nodeIdNum !== id && store.motors.has(nodeIdNum);
    const nodeIdConflictHint = nodeIdConflict ? `ID ${nodeIdNum} 已被占用` : '';
    const nodeIdValid = nodeIdInRange && !nodeIdConflict;
    const tMaxValid = tMaxInputValue.trim() !== '' && Number.isInteger(tMaxNum) && tMaxNum >= 1 && tMaxNum <= 500;
    const kpMaxValid = kpMaxInputValue.trim() !== '' && Number.isInteger(kpMaxNum) && kpMaxNum >= 1 && kpMaxNum <= 5000;
    const kdMaxValid = kdMaxInputValue.trim() !== '' && Number.isInteger(kdMaxNum) && kdMaxNum >= 1 && kdMaxNum <= 500;
    const pMaxValid = pMaxInputValue.trim() !== '' && Number.isFinite(pMaxNum) && pMaxNum >= 0.01 && pMaxNum <= 10.0 && Math.abs(pMaxNum * 100 - Math.round(pMaxNum * 100)) <= 1e-3;
    const vMaxValid = vMaxInputValue.trim() !== '' && Number.isFinite(vMaxNum) && vMaxNum >= 0.01 && vMaxNum <= 10.0 && Math.abs(vMaxNum * 100 - Math.round(vMaxNum * 100)) <= 1e-3;
    const devError = motorDeviceParameterError(id);
    const zeroError = motorZeroError(id);
    return {
      id,
      v,
      pick,
      row,
      model,
      view,
      availability,
      srcText,
      pillClass,
      pillTitle,
      unprotected,
      protectCell,
      dirSelectValue,
      nodeIdInputValue,
      nodeIdValid,
      nodeIdConflictHint,
      tMaxInputValue,
      kpMaxInputValue,
      kdMaxInputValue,
      pMaxInputValue,
      vMaxInputValue,
      tMaxValid,
      kpMaxValid,
      kdMaxValid,
      pMaxValid,
      vMaxValid,
      devError,
      zeroError,
      hasDeviceParams,
      visible: selectedMotor.value === id,
    };
  });
});

function currentPositionText(id: number): string {
  void motionRevision.value;
  const row = store.motors.get(id) || {};
  return fmt(row.motion?.position, 4);
}

function onDirectionChange(id: number, event: Event) {
  const value = (event.target as HTMLSelectElement).value;
  if (value !== '') directionDrafts[id] = Number(value);
}

function onSetDirection(id: number) {
  const item = motorItems.value.find(entry => entry.id === id);
  const val = item?.dirSelectValue;
  if (val !== undefined && val !== '') {
    void setMotorDirection(id, Number(val));
  }
}

function onNodeIdInput(id: number, event: Event) {
  nodeIdDrafts[id] = (event.target as HTMLInputElement).value;
}

function onTMaxInput(id: number, event: Event) {
  tMaxDrafts[id] = (event.target as HTMLInputElement).value;
}

function onKpMaxInput(id: number, event: Event) {
  kpMaxDrafts[id] = (event.target as HTMLInputElement).value;
}

function onKdMaxInput(id: number, event: Event) {
  kdMaxDrafts[id] = (event.target as HTMLInputElement).value;
}

function onPMaxInput(id: number, event: Event) {
  pMaxDrafts[id] = (event.target as HTMLInputElement).value;
}

function onVMaxInput(id: number, event: Event) {
  vMaxDrafts[id] = (event.target as HTMLInputElement).value;
}

async function onSetNodeId(id: number) {
  const item = motorItems.value.find(entry => entry.id === id);
  if (item?.nodeIdValid && await setMotorNodeId(id, Number(item.nodeIdInputValue))) {
    delete nodeIdDrafts[id];
  }
}

async function onSetTMax(id: number) {
  const item = motorItems.value.find(entry => entry.id === id);
  if (item?.tMaxValid && await setMotorTMax(id, Number(item.tMaxInputValue))) {
    delete tMaxDrafts[id];
  }
}

async function onSetKpMax(id: number) {
  const item = motorItems.value.find(entry => entry.id === id);
  if (item?.kpMaxValid && await setMotorKpMax(id, Number(item.kpMaxInputValue))) {
    delete kpMaxDrafts[id];
  }
}

async function onSetKdMax(id: number) {
  const item = motorItems.value.find(entry => entry.id === id);
  if (item?.kdMaxValid && await setMotorKdMax(id, Number(item.kdMaxInputValue))) {
    delete kdMaxDrafts[id];
  }
}

async function onSetPMax(id: number) {
  const item = motorItems.value.find(entry => entry.id === id);
  if (item?.pMaxValid && await setMotorPMax(id, Number(item.pMaxInputValue))) {
    delete pMaxDrafts[id];
  }
}

async function onSetVMax(id: number) {
  const item = motorItems.value.find(entry => entry.id === id);
  if (item?.vMaxValid && await setMotorVMax(id, Number(item.vMaxInputValue))) {
    delete vMaxDrafts[id];
  }
}

const zeroTargets = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  return zeroEligibleMotorIds();
});

const zeroAllError = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  return allMotorsZeroError(zeroTargets.value.eligible);
});

const globalTargets = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  return globalMitTargetIds();
});

const globalMitError = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  return globalMitScaleError(globalTargets.value.eligible.map(item => item.id));
});

const actionBlockHint = computed(() => {
  void paramRevision.value;
  void statusRevision.value;
  if (!connected.value) return '';
  return zeroAllError.value || globalMitError.value || '';
});

async function onZeroAll() {
  await setAllMotorsZero();
}

async function onApplyGlobalMitDefaults() {
  await applyDefaultMitScalesToAllMotors();
}
</script>

<template>
  <section v-show="active" data-workbench-panel="deviceParams" class="motor-parameters">
    <p class="firmware-config-notice">查询设备参数与初始化核验状态；方向设置和驱动板保存须先失能。</p>
    <div class="firmware-parameter-actions">
      <button id="btnParamLoad" class="secondary compact" :disabled="!connected" @click="refreshMotorParams">读取电机参数</button>
      <button
        v-if="selectedHasDeviceParams"
        id="btnParamSaveDevice"
        class="secondary compact"
        :disabled="!connected || Boolean(saveError)"
        :title="saveError || `保存电机 ${store.selectedId} 驱动板的位置、速度、力矩上限与 T_max / Kp_max / Kd_max / P_max / V_max（不保存方向）`"
        @click="saveMotorDeviceParameters(store.selectedId)"
      >
        保存电机参数
      </button>
      <button
        id="btnParamZeroAll"
        class="secondary compact"
        :disabled="!connected || Boolean(zeroAllError)"
        :title="zeroAllError || `将全部 ${zeroTargets.eligible.length} 台在线电机的当前位置设为设备零点（仅全员失能态受理）${zeroTargets.disabled.length ? `；已跳过 ${zeroTargets.disabled.length} 台配置禁用电机` : ''}`"
        @click="onZeroAll"
      >
        一键设零
      </button>
      <button
        id="btnGlobalMitDefaults"
        class="secondary compact"
        :disabled="!connected || Boolean(globalMitError)"
        :title="globalMitError || `按型号一键下发默认量程并写入 Flash：58(45/100/20)、48(12/50/10)，共 ${globalTargets.eligible.length} 台在线 CERB 电机${globalTargets.disabled.length ? `；已跳过 ${globalTargets.disabled.length} 台配置禁用电机` : ''}`"
        @click="onApplyGlobalMitDefaults"
      >
        一键下发默认量程
      </button>
      <span id="sumDev" class="micro">{{ sumDevText }}</span>
    </div>
    <div id="paramResult" class="result tiny" :class="{ ok: paramResult?.ok, err: paramResult && !paramResult.ok }" role="status">{{ paramResult?.text || '' }}</div>
    <p v-if="actionBlockHint" id="paramBlockHint" class="micro muted">全局操作暂不可用：{{ actionBlockHint }}</p>
    <p id="paramSelectionHint" class="micro" :hidden="!showSelectionHint">{{ selectionHintText }}</p>
    <div id="paramRows" class="motor-parameter-list">
      <details
        v-for="item in motorItems"
        :key="item.id"
        class="motor-parameter-item"
        :class="{ unprotected: item.unprotected }"
        :data-motor="item.id"
        :hidden="!item.visible"
        :open="item.visible"
      >
        <summary>
          <strong>电机 {{ item.id }}</strong>
          <span class="motor-parameter-model">{{ item.model || '型号待识别' }}</span>
          <span class="pill" :class="item.pillClass" :title="item.pillTitle">{{ item.view.lifecycle }}</span>
          <span class="pill" :class="item.hasDeviceParams ? (item.availability.verified ? 'mid' : 'off') : 'mid'">{{ item.srcText }}</span>
        </summary>
        <div class="motor-parameter-body">
          <p v-if="!item.hasDeviceParams" class="micro">
            电机 {{ item.id }}（{{ item.model }}）仅支持软件侧限位，无驱动板参数对象；当前仅显示该协议支持的状态与维护操作（单圈绝对值编码器零点断电不保持）。
          </p>
          <p v-else-if="!item.availability.usable" class="panel-error">
            电机 {{ item.id }} {{ !item.model ? '型号尚未识别，固件尚未绑定型号；' : '' }}未返回有效参数，不能视为读取成功。
          </p>
          <p v-if="item.unprotected" class="panel-error">保护已关：该关节无任何限位。</p>
          <h3>电机参数</h3>
          <p v-if="item.hasDeviceParams" class="micro">除方向、电机 ID、T_max、Kp_max、Kd_max、P_max、V_max 外参数值只读；设置和设零须先失能，完成后核对实际位置与机械行程。</p>
          <p v-else class="micro">该协议仅支持状态查看与失能态设零，不显示不支持的驱动板参数；设零后请核对实际位置与机械行程。</p>
          <dl>
            <template v-if="item.hasDeviceParams">
              <div>
                <dt>电机 ID</dt>
                <dd>
                  <input
                    aria-label="电机 ID"
                    :data-nodeid="item.id"
                    type="number"
                    min="1"
                    max="64"
                    step="1"
                    placeholder="未读取"
                    :value="item.nodeIdInputValue"
                    :disabled="!connected || Boolean(item.devError)"
                    :title="fieldHint(item.v, item.row, 'node_id') || undefined"
                    @input="onNodeIdInput(item.id, $event)"
                  />
                  <button
                    class="tiny-btn"
                    :data-setnodeid="item.id"
                    :disabled="!connected || Boolean(item.devError) || !item.nodeIdValid"
                    :title="item.devError || item.nodeIdConflictHint || '设置 0x2530 电机 ID 并回读核验'"
                    @click="onSetNodeId(item.id)"
                  >
                    设置 ID
                  </button>
                  <span v-if="item.nodeIdConflictHint" class="rawval muted tiny">{{ item.nodeIdConflictHint }}</span>
                  <span v-else-if="rawValue(item.row, 'node_id', item.pick.node_id)" class="rawval muted tiny">{{ rawValue(item.row, 'node_id', item.pick.node_id) }}</span>
                </dd>
              </div>
              <div>
                <dt>T_max（N·m）</dt>
                <dd>
                  <input
                    aria-label="T_max（N·m）"
                    :data-tmax="item.id"
                    type="number"
                    min="1"
                    max="500"
                    step="1"
                    placeholder="未读取"
                    :value="item.tMaxInputValue"
                    :disabled="!connected || Boolean(item.devError)"
                    :title="fieldHint(item.v, item.row, 't_max') || undefined"
                    @input="onTMaxInput(item.id, $event)"
                  />
                  <button
                    class="tiny-btn"
                    :data-settmax="item.id"
                    :disabled="!connected || Boolean(item.devError) || !item.tMaxValid"
                    :title="item.devError || '设置 0x2546 T_max 量程并回读核验'"
                    @click="onSetTMax(item.id)"
                  >
                    设置 T_max
                  </button>
                </dd>
              </div>
              <div>
                <dt>Kp_max（N·m/rad）</dt>
                <dd>
                  <input
                    aria-label="Kp_max（N·m/rad）"
                    :data-kpmax="item.id"
                    type="number"
                    min="1"
                    max="5000"
                    step="1"
                    placeholder="未读取"
                    :value="item.kpMaxInputValue"
                    :disabled="!connected || Boolean(item.devError)"
                    :title="fieldHint(item.v, item.row, 'kp_max') || undefined"
                    @input="onKpMaxInput(item.id, $event)"
                  />
                  <button
                    class="tiny-btn"
                    :data-setkpmax="item.id"
                    :disabled="!connected || Boolean(item.devError) || !item.kpMaxValid"
                    :title="item.devError || '设置 0x2544 Kp_max 量程并回读核验'"
                    @click="onSetKpMax(item.id)"
                  >
                    设置 Kp_max
                  </button>
                </dd>
              </div>
              <div>
                <dt>Kd_max（N·m·s/rad）</dt>
                <dd>
                  <input
                    aria-label="Kd_max（N·m·s/rad）"
                    :data-kdmax="item.id"
                    type="number"
                    min="1"
                    max="500"
                    step="1"
                    placeholder="未读取"
                    :value="item.kdMaxInputValue"
                    :disabled="!connected || Boolean(item.devError)"
                    :title="fieldHint(item.v, item.row, 'kd_max') || undefined"
                    @input="onKdMaxInput(item.id, $event)"
                  />
                  <button
                    class="tiny-btn"
                    :data-setkdmax="item.id"
                    :disabled="!connected || Boolean(item.devError) || !item.kdMaxValid"
                    :title="item.devError || '设置 0x2545 Kd_max 量程并回读核验'"
                    @click="onSetKdMax(item.id)"
                  >
                    设置 Kd_max
                  </button>
                </dd>
              </div>
              <div>
                <dt>P_max（rad）</dt>
                <dd>
                  <input
                    aria-label="P_max（rad）"
                    :data-pmax="item.id"
                    type="number"
                    min="0.01"
                    max="10"
                    step="0.01"
                    placeholder="未读取"
                    :value="item.pMaxInputValue"
                    :disabled="!connected || Boolean(item.devError)"
                    :title="fieldHint(item.v, item.row, 'p_max') || undefined"
                    @input="onPMaxInput(item.id, $event)"
                  />
                  <button
                    class="tiny-btn"
                    :data-setpmax="item.id"
                    :disabled="!connected || Boolean(item.devError) || !item.pMaxValid"
                    :title="item.devError || '设置 0x2542 P_max 量程并回读核验'"
                    @click="onSetPMax(item.id)"
                  >
                    设置 P_max
                  </button>
                </dd>
              </div>
              <div>
                <dt>V_max（rad/s）</dt>
                <dd>
                  <input
                    aria-label="V_max（rad/s）"
                    :data-vmax="item.id"
                    type="number"
                    min="0.01"
                    max="10"
                    step="0.01"
                    placeholder="未读取"
                    :value="item.vMaxInputValue"
                    :disabled="!connected || Boolean(item.devError)"
                    :title="fieldHint(item.v, item.row, 'v_max') || undefined"
                    @input="onVMaxInput(item.id, $event)"
                  />
                  <button
                    class="tiny-btn"
                    :data-setvmax="item.id"
                    :disabled="!connected || Boolean(item.devError) || !item.vMaxValid"
                    :title="item.devError || '设置 0x2543 V_max 量程并回读核验'"
                    @click="onSetVMax(item.id)"
                  >
                    设置 V_max
                  </button>
                </dd>
              </div>
            </template>
            <div>
              <dt>当前通信 ID</dt>
              <dd>{{ item.id }}{{ item.hasDeviceParams && Number.isFinite(item.pick.node_id) && item.pick.node_id !== item.id ? '（新 ID 重启电机后生效）' : '' }}</dd>
            </div>
            <template v-if="item.hasDeviceParams">
              <div>
                <dt>位置下限（rad）</dt>
                <dd>
                  <input
                    aria-label="位置下限（rad）"
                    type="number"
                    readonly
                    placeholder="未读取"
                    :value="fmtParam(item.pick.pos_min)"
                    :title="fieldHint(item.v, item.row, 'pos_min') || undefined"
                  />
                  <span v-if="rawValue(item.row, 'pos_min', item.pick.pos_min)" class="rawval muted tiny">{{ rawValue(item.row, 'pos_min', item.pick.pos_min) }}</span>
                </dd>
              </div>
              <div>
                <dt>位置上限（rad）</dt>
                <dd>
                  <input
                    aria-label="位置上限（rad）"
                    type="number"
                    readonly
                    placeholder="未读取"
                    :value="fmtParam(item.pick.pos_max)"
                    :title="fieldHint(item.v, item.row, 'pos_max') || undefined"
                  />
                  <span v-if="rawValue(item.row, 'pos_max', item.pick.pos_max)" class="rawval muted tiny">{{ rawValue(item.row, 'pos_max', item.pick.pos_max) }}</span>
                </dd>
              </div>
            </template>
            <div>
              <dt>当前位置（rad）</dt>
              <dd class="curpos" :data-cur="item.id">{{ currentPositionText(item.id) }}</dd>
            </div>
            <template v-if="item.hasDeviceParams">
              <div>
                <dt>速度上限（rad/s）</dt>
                <dd>
                  <input
                    aria-label="速度上限（rad/s）"
                    type="number"
                    readonly
                    placeholder="未读取"
                    :value="fmtParam(item.pick.vel_limit)"
                    :title="fieldHint(item.v, item.row, 'vel_limit') || undefined"
                  />
                  <span v-if="rawValue(item.row, 'vel_limit', item.pick.vel_limit)" class="rawval muted tiny">{{ rawValue(item.row, 'vel_limit', item.pick.vel_limit) }}</span>
                </dd>
              </div>
              <div>
                <dt>力矩上限（N·m）</dt>
                <dd>
                  <input
                    aria-label="力矩上限（N·m）"
                    type="number"
                    readonly
                    placeholder="未读取"
                    :value="fmtParam(item.pick.torque_limit)"
                    :title="fieldHint(item.v, item.row, 'torque_limit') || undefined"
                  />
                  <span v-if="rawValue(item.row, 'torque_limit', item.pick.torque_limit)" class="rawval muted tiny">{{ rawValue(item.row, 'torque_limit', item.pick.torque_limit) }}</span>
                </dd>
              </div>
              <div>
                <dt>限位保护</dt>
                <dd>{{ item.protectCell }}</dd>
              </div>
              <div>
                <dt>电机方向</dt>
                <dd>
                  <select
                    :aria-label="`电机 ${item.id} 方向`"
                    :data-direction="item.id"
                    :value="item.dirSelectValue"
                    :disabled="!connected || Boolean(item.devError)"
                    @change="onDirectionChange(item.id, $event)"
                  >
                    <option value="">未读取</option>
                    <option value="0">CW</option>
                    <option value="1">CCW</option>
                  </select>
                  <button
                    class="tiny-btn"
                    :data-setdirection="item.id"
                    :disabled="!connected || Boolean(item.devError) || item.dirSelectValue === ''"
                    :title="item.devError || '设置驱动力矩方向并回读核验'"
                    @click="onSetDirection(item.id)"
                  >
                    设置方向
                  </button>
                  <span class="micro">仅改变驱动力矩方向；易失，驱动板保存不固化方向。</span>
                </dd>
              </div>
            </template>
            <div>
              <dt>维护操作</dt>
              <dd>
                <button
                  class="tiny-btn"
                  :data-zero="item.id"
                  :disabled="!connected || Boolean(item.zeroError)"
                  :title="item.zeroError || '把该台当前位置设为设备零点（仅失能态受理）'"
                  @click="setMotorZero(item.id)"
                >
                  设零
                </button>
                <button
                  v-if="item.hasDeviceParams"
                  class="tiny-btn"
                  :data-clearfault="item.id"
                  :disabled="!connected"
                  title="清除故障锁存（仅非运动态受理；身份冲突锁存不可解除）"
                  @click="clearMotorFault(item.id)"
                >
                  清错
                </button>
              </dd>
            </div>
          </dl>
        </div>
      </details>
    </div>
  </section>
</template>

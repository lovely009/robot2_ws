<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from "vue";
import { bffClient } from "../api/bff_client";
import type { NeckServiceRequest } from "../api/bff";
import { neckJointNames } from "../core/joint_control";
import { playbackSnapshot, returnToZero, stopPlayback } from "../core/playback";
import { DIRTY, MODEL, markDirty, store } from "../core/store";
import { useLeaseStore } from "../stores/lease";
import { useWorkbenchStore } from "../stores/workbench";

const props = defineProps<{ active: boolean }>();

const leaseStore = useLeaseStore();
const workbenchStore = useWorkbenchStore();

const NECK_OP = {
  ENABLE: 1,
  DISABLE: 2,
  SCAN: 3,
  CLEAR_FAULT: 4,
  OFFSET_GET: 5,
  OFFSET_SET: 6,
  STATUS_SINGLE: 9,
  PING: 10,
} as const;

const FLAG_ASYNC = 4;

const FAULT_LABELS: Record<number, string> = {
  0: "无故障",
  1: "上电自检超时",
  2: "关闭力矩未确认",
  3: "意外带载上力",
  4: "清圈配置失败",
  5: "清圈零位漂移",
  6: "清圈位置越界",
  7: "清圈被拒",
  8: "清圈无应答",
  9: "舵机离线",
  10: "反馈无效",
  11: "运动超限",
  12: "启动阶段检测到运动",
  13: "堵转/卡滞",
  14: "指令超时",
  15: "使能失败",
  16: "运动发送失败",
  17: "校准力矩异常",
};

const SRV_STATUS_LABELS: Record<number, string> = {
  0: "OK",
  1: "已受理(异步)",
  2: "参数错误",
  3: "服务忙",
  4: "禁止操作",
  5: "等待超时",
  6: "执行失败",
  7: "不支持",
};

const selectedServoId = ref<number>(1);
const offsetDraft = ref<number>(0);
const busy = ref(false);
const centering = ref(false);
const statusNotice = ref<{ text: string; warn: boolean } | null>(null);
const lastServiceResult = ref<Record<string, any> | null>(null);
const nowMs = ref(Date.now());
let timer: ReturnType<typeof setInterval> | undefined;

onMounted(() => {
  timer = setInterval(() => {
    nowMs.value = Date.now();
  }, 500);
});

onBeforeUnmount(() => {
  if (timer !== undefined) clearInterval(timer);
});

const connected = computed(() => {
  void workbenchStore.statusRevision;
  return store.conn.connected;
});

const neckSnapshot = computed(() => {
  void workbenchStore.neckRevision;
  void workbenchStore.statusRevision;
  return store.neckState;
});

const ageMs = computed(() => {
  const ns = neckSnapshot.value;
  if (!ns?.data || !ns.at) return null;
  return Math.max(0, nowMs.value - ns.at);
});

const isFresh = computed(() => ageMs.value !== null && ageMs.value <= 1500);
const data = computed<Record<string, any> | null>(() => neckSnapshot.value?.data ?? null);
const canMutate = computed(() => connected.value && leaseStore.isOwner && !busy.value);
const canRead = computed(() => connected.value && !busy.value);
const playbackRunning = computed(() => {
  void workbenchStore.trajRevision;
  return playbackSnapshot().phase === "running";
});
const canCenter = computed(() => canMutate.value && !centering.value && !playbackRunning.value);

const startupBadge = computed(() => {
  if (!connected.value) return { text: "未连接", cls: "warn" };
  const d = data.value;
  if (!d) return { text: "等待 /neck/state", cls: "warn" };
  if (!isFresh.value) return { text: `状态超时 (${ageMs.value} ms)`, cls: "warn" };
  const s = Number(d.startup_state);
  if (s === 0) return { text: "自检中 (0)", cls: "warn" };
  if (s === 1) return d.fault_latched ? { text: "就绪但有故障锁存", cls: "err" } : { text: "就绪 (1)", cls: "ok" };
  if (s === 2) return { text: "故障 (2)", cls: "err" };
  return { text: `未知 (${s})`, cls: "warn" };
});

const faultSummary = computed(() => {
  const d = data.value;
  if (!d) return "";
  const code = Number(d.fault_code || 0);
  if (!code && !d.fault_latched) return "";
  const label = FAULT_LABELS[code] || `CODE_${code}`;
  return `axis=${d.fault_axis ?? 0} · ${label} (${code})${d.fault_latched ? " [已锁存]" : ""}`;
});

const servoRows = computed(() => {
  const d = data.value;
  const rows = [];
  for (let id = 1; id <= 8; id++) {
    const idx = id - 1;
    const bit = 1 << idx;
    const online = d ? (Number(d.online_mask ?? 0) & bit) !== 0 : false;
    const detected = d ? (Number(d.detected_mask ?? 0) & bit) !== 0 : false;
    const checked = d ? (Number(d.checked_mask ?? 0) & bit) !== 0 : false;
    const enabled = d ? (Number(d.enabled_mask ?? 0) & bit) !== 0 : false;
    const moving = d ? (Number(d.moving_mask ?? 0) & bit) !== 0 : false;
    const posValid = d ? (Number(d.position_valid_mask ?? 0) & bit) !== 0 : false;
    const curValid = d ? (Number(d.current_valid_mask ?? 0) & bit) !== 0 : false;
    const released = d ? (Number(d.released_mask ?? 0) & bit) !== 0 : false;
    const posRaw = Array.isArray(d?.position_raw) ? d.position_raw[idx] : null;
    const tgtRaw = Array.isArray(d?.target_raw) ? d.target_raw[idx] : null;
    const curRaw = Array.isArray(d?.current_raw) ? d.current_raw[idx] : null;
    const posAge = Array.isArray(d?.position_age_ms) ? d.position_age_ms[idx] : null;
    const err = Array.isArray(d?.servo_error) ? d.servo_error[idx] : null;
    rows.push({
      id,
      detected,
      online,
      checked,
      enabled,
      moving,
      posValid,
      curValid,
      released,
      posRaw,
      tgtRaw,
      curRaw,
      posAge,
      err,
    });
  }
  return rows;
});

function formatErr(err: unknown): string {
  return err instanceof Error ? err.message : String(err);
}

async function refreshSnapshot() {
  if (!connected.value || busy.value) return;
  busy.value = true;
  statusNotice.value = null;
  try {
    const res = await bffClient.getNeckState();
    if (res.available && res.data) {
      store.neckState = { at: Date.now(), data: res.data };
      markDirty(DIRTY.NECK, DIRTY.STATUS);
      statusNotice.value = { text: "已手动刷新 /neck/state 快照", warn: false };
    } else {
      statusNotice.value = { text: "BFF 尚无 /neck/state 快照", warn: true };
    }
  } catch (err) {
    statusNotice.value = { text: formatErr(err), warn: true };
  } finally {
    busy.value = false;
  }
}

async function runService(label: string, req: NeckServiceRequest) {
  if (!connected.value || busy.value) return;
  busy.value = true;
  statusNotice.value = null;
  try {
    const payload: NeckServiceRequest = {
      session_id: Number(data.value?.session_id ?? 0),
      ...req,
    };
    const resp = await bffClient.callNeckService(payload);
    const res = resp.result || {};
    lastServiceResult.value = res;
    const code = Number(res.status ?? -1);
    const statusText = SRV_STATUS_LABELS[code] || `status=${code}`;
    const ok = code === 0 || code === 1;
    statusNotice.value = {
      text: `${label}：${statusText}${code === 0 && req.op === NECK_OP.OFFSET_GET ? ` (offset=${res.value ?? "--"}, raw=${res.raw_value ?? "--"})` : ""}`,
      warn: !ok,
    };
    if (req.op === NECK_OP.OFFSET_GET && code === 0 && Number.isFinite(Number(res.value))) {
      offsetDraft.value = Number(res.value);
    }
  } catch (err) {
    statusNotice.value = { text: `${label} 失败：${formatErr(err)}`, warn: true };
  } finally {
    busy.value = false;
  }
}

function enableAll(enable: boolean) {
  if (!enable && centering.value) {
    stopPlayback();
  }
  void runService(enable ? "8 轴使能" : "8 轴卸力", {
    op: enable ? NECK_OP.ENABLE : NECK_OP.DISABLE,
    servo_id: 0,
    axis_mask: 0xff,
  });
}

async function centerNeck() {
  if (!canCenter.value) return;
  const joints = neckJointNames(store, MODEL);
  if (!joints.length) {
    statusNotice.value = { text: "当前模型未配置颈部传动关节，无法回中", warn: true };
    return;
  }
  centering.value = true;
  statusNotice.value = { text: "颈部 8 轴回中：正在平滑归零…", warn: false };
  try {
    await returnToZero({ jointNames: joints, label: "颈部回中" });
    const snap = playbackSnapshot();
    if (snap.phase === "done") {
      statusNotice.value = { text: snap.detail || "已颈部回中并保持", warn: false };
    } else if (snap.phase === "error") {
      statusNotice.value = { text: `颈部回中失败：${snap.error}`, warn: true };
    }
  } finally {
    centering.value = false;
  }
}

function enableSingle(enable: boolean) {
  const id = selectedServoId.value;
  void runService(`舵机 ${id} ${enable ? "使能" : "卸力"}`, {
    op: enable ? NECK_OP.ENABLE : NECK_OP.DISABLE,
    servo_id: id,
    axis_mask: 1 << (id - 1),
  });
}

function rescanBus() {
  void runService("重扫 1~8 舵机", {
    op: NECK_OP.SCAN,
    flags: FLAG_ASYNC,
  });
}

function clearFault() {
  void runService("清除锁存故障", {
    op: NECK_OP.CLEAR_FAULT,
    flags: FLAG_ASYNC,
  });
}

function pingSelected() {
  const id = selectedServoId.value;
  void runService(`Ping 舵机 ${id}`, {
    op: NECK_OP.PING,
    servo_id: id,
  });
}

function statusSingleSelected() {
  const id = selectedServoId.value;
  void runService(`读取舵机 ${id} 单轴状态`, {
    op: NECK_OP.STATUS_SINGLE,
    servo_id: id,
  });
}

function readOffsetSelected() {
  const id = selectedServoId.value;
  void runService(`读取舵机 ${id} 偏移`, {
    op: NECK_OP.OFFSET_GET,
    servo_id: id,
  });
}

function writeOffsetSelected() {
  const id = selectedServoId.value;
  const val = Math.trunc(Number(offsetDraft.value));
  if (!Number.isFinite(val) || val < -2047 || val > 2047) {
    statusNotice.value = { text: "偏移值必须在 -2047 ~ 2047 之间", warn: true };
    return;
  }
  void runService(`写入舵机 ${id} 偏移 (${val})`, {
    op: NECK_OP.OFFSET_SET,
    servo_id: id,
    value: val,
  });
}
</script>

<template>
  <section v-show="active" class="neck-servo-panel" aria-label="颈部 8 轴舵机面板">
    <div class="card neck-card">
      <div class="neck-head">
        <div class="neck-title-row">
          <strong>颈部 HLS3640M 舵机 (UART7 · ID 1..8)</strong>
          <span class="neck-badge" :class="startupBadge.cls">{{ startupBadge.text }}</span>
        </div>
        <div class="micro neck-meta-row">
          <span>session: {{ data?.session_id ?? "--" }}</span>
          <span>seq: {{ data?.sequence ?? "--" }}</span>
          <span>{{ ageMs === null ? "无快照" : `${ageMs} ms` }}</span>
          <span v-if="data?.service_busy" class="neck-warn">服务执行中</span>
        </div>
        <div v-if="faultSummary" class="neck-fault-alert" role="alert">
          故障：{{ faultSummary }}
        </div>
        <div v-if="data" class="micro neck-counters">
          <span>TX err: {{ data.bus_tx_errors ?? 0 }}</span>
          <span>Timeout: {{ data.bus_timeouts ?? 0 }}</span>
          <span>Bad reply: {{ data.bus_bad_replies ?? 0 }}</span>
          <span>RX OVF: {{ data.uart_rx_overflows ?? 0 }}</span>
          <span>UART err: {{ data.uart_errors ?? 0 }}</span>
        </div>
      </div>

      <div class="ctrl-row neck-actions">
        <button type="button" class="compact" :disabled="!canMutate || centering" @click="enableAll(true)">
          8 轴使能
        </button>
        <button type="button" class="secondary compact" :disabled="!canMutate" @click="enableAll(false)">
          8 轴卸力
        </button>
        <button
          type="button"
          class="secondary compact"
          :disabled="!canCenter"
          title="经 ros2_control 轨迹将颈部关节 (neck_yaw/pitch/roll) 平滑归零并保持"
          @click="centerNeck"
        >
          {{ centering ? "回中中…" : "8 轴回中" }}
        </button>
        <button type="button" class="secondary compact" :disabled="!canMutate || centering" @click="rescanBus">
          重扫
        </button>
        <button type="button" class="secondary compact" :disabled="!canMutate || centering" @click="clearFault">
          清错
        </button>
        <button type="button" class="secondary compact" :disabled="!canRead" @click="refreshSnapshot">
          刷新快照
        </button>
      </div>
      <p v-if="!leaseStore.isOwner" class="micro neck-warn">
        未持有控制权：仅可查看状态及执行 Ping / 单轴状态 / 读偏移，写操作已锁定。
      </p>
      <p v-if="statusNotice" class="result" :class="statusNotice.warn ? 'err' : 'ok'" role="status">
        {{ statusNotice.text }}
      </p>
    </div>

    <div class="card neck-card">
      <div class="neck-table-wrap">
        <table class="neck-table">
          <thead>
            <tr>
              <th>ID</th>
              <th>状态</th>
              <th>当前</th>
              <th>目标</th>
              <th>电流</th>
              <th>错/龄</th>
            </tr>
          </thead>
          <tbody>
            <tr
              v-for="row in servoRows"
              :key="row.id"
              :class="{ selected: selectedServoId === row.id, offline: !row.online }"
              @click="selectedServoId = row.id"
            >
              <td class="num">
                S{{ row.id }}
                <small class="muted">(m{{ 37 + row.id }})</small>
              </td>
              <td>
                <span class="neck-pill" :class="row.online ? 'ok' : 'err'">{{ row.online ? "在线" : "离线" }}</span>
                <span class="neck-pill" :class="row.checked ? 'ok' : 'dim'">{{ row.checked ? "已检" : "未检" }}</span>
                <span class="neck-pill" :class="row.enabled ? 'ok' : 'dim'">{{ row.enabled ? "使能" : "卸力" }}</span>
                <span v-if="row.moving" class="neck-pill warn">动</span>
              </td>
              <td class="num">{{ row.posRaw ?? "--" }}</td>
              <td class="num">{{ row.tgtRaw ?? "--" }}</td>
              <td class="num">{{ row.curRaw ?? "--" }}</td>
              <td class="num">{{ row.err ?? 0 }} / {{ row.posAge ?? "--" }}</td>
            </tr>
          </tbody>
        </table>
      </div>
    </div>

    <div class="card neck-card">
      <div class="ctrl-row">
        <label class="micro">
          目标舵机
          <select v-model.number="selectedServoId" aria-label="目标舵机 ID">
            <option v-for="id in 8" :key="id" :value="id">ID {{ id }} (m{{ 37 + id }})</option>
          </select>
        </label>
        <button type="button" class="secondary compact" :disabled="!canRead" @click="pingSelected">
          Ping
        </button>
        <button type="button" class="secondary compact" :disabled="!canRead" @click="statusSingleSelected">
          单轴状态
        </button>
        <button type="button" class="compact" :disabled="!canMutate" @click="enableSingle(true)">
          单轴使能
        </button>
        <button type="button" class="secondary compact" :disabled="!canMutate" @click="enableSingle(false)">
          单轴卸力
        </button>
      </div>

      <div class="ctrl-row">
        <label class="micro">
          位置偏移
          <input
            v-model.number="offsetDraft"
            type="number"
            min="-2047"
            max="2047"
            step="1"
            class="neck-num-input"
            aria-label="舵机位置偏移"
          />
        </label>
        <button type="button" class="secondary compact" :disabled="!canRead" @click="readOffsetSelected">
          读偏移
        </button>
        <button type="button" class="secondary compact" :disabled="!canMutate || centering" @click="writeOffsetSelected">
          写偏移
        </button>
      </div>

      <div v-if="lastServiceResult" class="neck-srv-result micro num">
        <div>
          结果：{{ SRV_STATUS_LABELS[Number(lastServiceResult.status)] ?? lastServiceResult.status }}
          · enabled_mask=0x{{ Number(lastServiceResult.enabled_mask ?? 0).toString(16).padStart(2, '0') }}
          · unconfirmed=0x{{ Number(lastServiceResult.unconfirmed_mask ?? 0).toString(16).padStart(2, '0') }}
        </div>
        <div>
          pos={{ lastServiceResult.position_raw ?? "--" }}
          · spd={{ lastServiceResult.speed_raw ?? "--" }}
          · load={{ lastServiceResult.load_raw ?? "--" }}
          · val={{ lastServiceResult.value ?? "--" }} (raw={{ lastServiceResult.raw_value ?? "--" }})
        </div>
        <div>
          V={{ lastServiceResult.voltage_0p1v != null ? (Number(lastServiceResult.voltage_0p1v) / 10).toFixed(1) : "--" }} V
          · T={{ lastServiceResult.temperature_c ?? "--" }} °C
          · err={{ lastServiceResult.servo_error ?? 0 }}
          · fault=({{ lastServiceResult.fault_axis ?? 0 }}, {{ lastServiceResult.fault_code ?? 0 }})
        </div>
      </div>
    </div>
  </section>
</template>

<style scoped>
.neck-servo-panel {
  display: flex;
  flex-direction: column;
  gap: var(--gap-sm);
}
.neck-card {
  margin-bottom: 0;
  padding: 9px 10px;
}
.neck-head {
  display: flex;
  flex-direction: column;
  gap: 4px;
}
.neck-title-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.neck-meta-row,
.neck-counters {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
  font-family: var(--mono);
  color: var(--dim);
}
.neck-badge {
  padding: 1px 6px;
  border-radius: 4px;
  font-size: var(--fs-xs);
  font-family: var(--mono);
  border: 1px solid var(--line-2);
}
.neck-badge.ok {
  color: var(--ok);
  border-color: var(--ok);
}
.neck-badge.warn {
  color: var(--warn);
  border-color: var(--warn);
}
.neck-badge.err {
  color: var(--err);
  border-color: var(--err);
}
.neck-warn {
  color: var(--warn);
}
.neck-fault-alert {
  padding: 4px 7px;
  border: 1px solid var(--err);
  border-radius: var(--radius-sm);
  color: var(--err);
  font-size: var(--fs-xs);
  font-family: var(--mono);
}
.neck-table-wrap {
  overflow-x: auto;
}
.neck-table {
  width: 100%;
  border-collapse: collapse;
  font-size: var(--fs-xs);
}
.neck-table th,
.neck-table td {
  padding: 3px 5px;
  border-bottom: 1px solid var(--line);
  text-align: left;
  white-space: nowrap;
}
.neck-table td.num,
.neck-table th:nth-child(n+3) {
  text-align: right;
  font-family: var(--mono);
}
.neck-table tbody tr {
  cursor: pointer;
}
.neck-table tbody tr:hover {
  background: var(--panel-2);
}
.neck-table tbody tr.selected {
  background: #14243c;
}
.neck-table tbody tr.offline {
  opacity: 0.72;
}
.neck-pill {
  display: inline-block;
  margin-right: 3px;
  padding: 0 4px;
  border-radius: 3px;
  font-size: 10px;
  border: 1px solid var(--line);
}
.neck-pill.ok {
  color: var(--ok);
  border-color: #2f6b57;
}
.neck-pill.err {
  color: var(--err);
  border-color: #6b3333;
}
.neck-pill.warn {
  color: var(--warn);
  border-color: #6e592d;
}
.neck-pill.dim {
  color: var(--dim-2);
}
.neck-num-input {
  width: 84px;
  text-align: right;
}
.neck-srv-result {
  margin-top: 6px;
  padding: 6px 8px;
  background: var(--bg);
  border: 1px solid var(--line);
  border-radius: var(--radius-sm);
  color: var(--dim);
  display: flex;
  flex-direction: column;
  gap: 2px;
}
</style>

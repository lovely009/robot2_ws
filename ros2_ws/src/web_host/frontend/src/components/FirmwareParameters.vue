<script setup lang="ts">
import { computed, ref, watch } from 'vue';
import { FIRMWARE_FIELD_DEFAULTS, FIRMWARE_FIELD_OPTIONS } from '../core/device';
import { initialized, runtime, snapshot } from '../runtime';

const props = defineProps<{active: boolean}>();
const fields = [
  ['system.agent_ping_hz', 'Agent 链路探测'],
  ['system.motor_command_hz', '电机控制频率'],
  ['system.motion_report_hz', '电机运动反馈'],
  ['system.status_report_hz', '电机与控制状态'],
  ['system.imu_report_hz', 'IMU 姿态'],
  ['system.temperature_report_hz', 'IMU 温度'],
] as const;
type FieldName = (typeof fields)[number][0];
const values = ref<Record<string, number>>({});
const drafts = ref<Record<string, number>>({});
const busy = ref(false);
const message = ref('等待控制板状态');
let generation = 0;

function optionsFor(name: FieldName): number[] {
  const base = [...FIRMWARE_FIELD_OPTIONS[name]];
  const cur = values.value[name];
  if (typeof cur === 'number' && Number.isFinite(cur) && !base.includes(cur)) {
    base.push(cur);
    base.sort((a, b) => a - b);
  }
  return base;
}

const hasChanges = computed(() => fields.some(
  ([name]) => typeof values.value[name] === 'number' && drafts.value[name] !== values.value[name],
));

const derivedSyncHz = computed(() => {
  const reportHz = drafts.value['system.motion_report_hz'] ?? values.value['system.motion_report_hz'];
  return typeof reportHz === 'number' && Number.isFinite(reportHz)
    ? Math.min(200, Math.max(50, reportHz))
    : null;
});

async function read() {
  if (busy.value) return;
  const current = generation;
  busy.value = true;
  try {
    const entries = await Promise.all(
      fields.map(async ([name]) => [name, Number(await runtime.readFirmwareParameter(name))] as const),
    );
    const next: Record<string, number> = Object.fromEntries(entries);
    if (current !== generation) return;
    values.value = next;
    drafts.value = { ...next };
    message.value = '已读取控制板当前运行频率';
  } catch (error) {
    if (current === generation) message.value = error instanceof Error ? error.message : String(error);
  } finally { busy.value = false; }
}

async function applyChanges() {
  if (busy.value || !hasChanges.value) return;
  const updates: Record<string, number> = {};
  for (const [name] of fields) {
    if (drafts.value[name] !== values.value[name] && typeof drafts.value[name] === 'number') {
      updates[name] = drafts.value[name];
    }
  }
  const current = generation;
  busy.value = true;
  try {
    const fresh = await runtime.writeFirmwareParameters(updates);
    if (current !== generation) return;
    values.value = fresh;
    drafts.value = { ...fresh };
    message.value = '已应用固件频率并完成回读核验（重启恢复编译默认）';
  } catch (error) {
    if (current === generation) message.value = error instanceof Error ? error.message : String(error);
  } finally { busy.value = false; }
}

async function resetDefaults() {
  if (busy.value) return;
  const current = generation;
  busy.value = true;
  try {
    const fresh = await runtime.writeFirmwareParameters({ ...FIRMWARE_FIELD_DEFAULTS });
    if (current !== generation) return;
    values.value = fresh;
    drafts.value = { ...fresh };
    message.value = '已恢复固件编译默认频率';
  } catch (error) {
    if (current === generation) message.value = error instanceof Error ? error.message : String(error);
  } finally { busy.value = false; }
}

watch(() => snapshot.value.firmwareConnectionKey, () => {
  generation++; values.value = {}; drafts.value = {};
});
watch(() => props.active && initialized.value && snapshot.value.connected, active => {
  if (active) void read();
  else { generation++; values.value = {}; drafts.value = {}; message.value = '等待控制板状态'; }
}, {immediate: true});
</script>

<template>
  <section v-show="active" class="firmware-parameters" aria-label="固件系统参数" :aria-busy="busy">
    <p class="firmware-config-notice">运行期支持调整固件控制与上报频率（即时生效，重启恢复编译默认；调整「电机控制频率」需先失能全部电机）。</p>
    <div style="display:flex;gap:8px;flex-wrap:wrap;align-items:center;">
      <button class="secondary compact" :disabled="!initialized || !snapshot.connected || busy" @click="read">读取固件参数</button>
      <button class="compact" :disabled="!initialized || !snapshot.connected || busy || !hasChanges" @click="applyChanges">应用修改</button>
      <button class="secondary compact" :disabled="!initialized || !snapshot.connected || busy" @click="resetDefaults">恢复默认</button>
    </div>
    <p class="micro" role="status">{{ message }}</p>
    <dl>
      <div><dt>主机通信</dt><dd>micro-ROS / USB CDC</dd></div>
      <div><dt>电机总线</dt><dd>CAN FD · BRS · 1000 / 5000 kbps</dd></div>
      <div><dt>CERB SYNC 反馈采集</dt><dd>{{ derivedSyncHz === null ? '未读取' : `${derivedSyncHz} Hz（随运动反馈频率自动适配，下限 50 Hz / 上限 200 Hz）` }}</dd></div>
      <div v-for="[name, label] in fields" :key="name"><dt>{{ label }}</dt>
        <dd>
          <span v-if="values[name] === undefined">未读取</span>
          <select v-else :aria-label="label" v-model.number="drafts[name]" :disabled="busy">
            <option v-for="opt in optionsFor(name)" :key="opt" :value="opt">{{ opt }} Hz</option>
          </select>
        </dd>
      </div>
    </dl>
  </section>
</template>

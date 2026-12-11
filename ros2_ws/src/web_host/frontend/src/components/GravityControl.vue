<script setup lang="ts">
import {computed, ref, watch} from 'vue';
import {runtime, snapshot} from '../runtime';

const busy = ref(false);
const motorBusy = ref(false);
const error = ref('');
const motorError = ref('');
const state = computed(() => snapshot.value.gravity);
const motorEnable = computed(() => snapshot.value.motorEnable);
const modeLabel = computed(() => state.value.mode === 'zero_gravity' ? (state.value.partial ? '局部零重力' : '零重力')
  : state.value.mode === 'return' ? '回正中'
  : state.value.mode === 'feedforward' ? (state.value.partial ? '局部前馈' : '前馈中')
  : state.value.mode === 'waiting' ? '待命' : '');
const partialHint = computed(() => {
  if (!state.value.partial) return '';
  const skipped = state.value.skippedJoints?.length
    ? `，未补偿：${state.value.skippedJoints.join('、')}`
    : '';
  return `局部（${state.value.controlledCount}/${state.value.totalCount} 关节，未接入关节按零位计算${skipped}）`;
});
const message = computed(() => busy.value ? '等待主机确认' : error.value
  || (state.value.pending ? '等待主机确认'
    : state.value.mode === 'zero_gravity' ? (partialHint.value ? `${partialHint.value} · 零重力模式（kp=0 · 轻阻尼）` : '零重力模式（kp=0 · 轻阻尼）')
    : state.value.mode === 'return' ? (partialHint.value ? `${partialHint.value} · 标准姿态回正（柔顺分组+位置锁定）` : '标准姿态回正（柔顺分组+位置锁定）')
    : state.value.mode === 'feedforward' ? (partialHint.value ? `${partialHint.value} · 补偿中（叠加重力前馈）` : '补偿中（叠加重力前馈）')
    : state.value.enabled === true ? (partialHint.value ? `${partialHint.value} · 已开启 · 待命` : '已开启 · 待命')
    : state.value.blocked || (partialHint.value ? `${partialHint.value} · 已关闭` : '已关闭')));
const motorTitle = computed(() => motorError.value || motorEnable.value.statusText || motorEnable.value.title);
const context = computed(() => `${snapshot.value.firmwareConnectionKey}:${snapshot.value.model}`);
watch(context, () => { error.value = ''; motorError.value = ''; });

async function change(event: Event) {
  const input = event.target as HTMLInputElement;
  const enabled = input.checked;
  const startedIn = context.value;
  input.checked = state.value.enabled === true;
  busy.value = true; error.value = '';
  try { await runtime.setGravityEnabled(enabled); }
  catch (cause) {
    if (context.value === startedIn) error.value = cause instanceof Error ? cause.message : String(cause);
  }
  finally { busy.value = false; }
}

async function onMotorEnableChange(event: Event) {
  const input = event.target as HTMLInputElement;
  const enabled = input.checked;
  const startedIn = context.value;
  input.checked = motorEnable.value.checked;
  motorBusy.value = true; motorError.value = '';
  try { await runtime.setMotorEnabled(enabled); }
  catch (cause) {
    if (context.value === startedIn) motorError.value = cause instanceof Error ? cause.message : String(cause);
  }
  finally { motorBusy.value = false; }
}

async function onMotorDisable() {
  const startedIn = context.value;
  motorBusy.value = true; motorError.value = '';
  try { await runtime.setMotorEnabled(false); }
  catch (cause) {
    if (context.value === startedIn) motorError.value = cause instanceof Error ? cause.message : String(cause);
  }
  finally { motorBusy.value = false; }
}

function onReleaseHold() {
  runtime.releaseHold();
}
</script>

<template>
  <div class="topbar-controls">
    <label v-show="!motorEnable.hidden" class="topbar-toggle" :title="motorTitle">
      <input
        id="motorControlEnabled"
        type="checkbox"
        :checked="motorEnable.checked"
        :indeterminate.prop="motorEnable.indeterminate"
        :disabled="motorBusy || motorEnable.disabled"
        @change="onMotorEnableChange"
      >整机使能
    </label>
    <button
      v-if="motorEnable.showDisableButton"
      id="motorControlDisable"
      type="button"
      class="tiny-btn secondary"
      :disabled="motorBusy || motorEnable.disableDisabled"
      @click="onMotorDisable"
    >失能电机</button>
    <div class="gravity-control" :aria-busy="busy || state.pending">
      <label title="开启后：空闲进入零重力模式（kp=0+轻阻尼），运动时叠加重力前馈；关闭整机使能或软停时自动关闭">
        <input type="checkbox" :checked="state.enabled === true" :indeterminate="state.enabled === null"
          :disabled="busy || state.pending || state.enabled === null || (state.enabled === false && !!state.blocked)"
          aria-describedby="gravityStatus" @change="change">重力补偿
      </label>
      <span v-if="modeLabel" class="gravity-pill" :class="state.mode">{{ modeLabel }}</span>
      <span id="gravityStatus" class="gravity-status info-badge" :class="{ warn: Boolean(error || state.blocked), active: state.enabled === true }" role="status" tabindex="0" :title="message" :aria-label="message">!</span>
    </div>
    <button
      v-show="state.canReleaseHold"
      id="btnReleaseHold"
      type="button"
      class="tiny-btn secondary"
      title="退出当前位置保持（重力补偿开启时立即切回零重力模式）"
      @click="onReleaseHold"
    >释放保持</button>
  </div>
</template>

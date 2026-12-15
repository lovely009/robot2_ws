<script setup lang="ts">
import {computed, ref, watch} from 'vue';
import {runtime, snapshot} from '../runtime';

const busy = ref(false);
const collisionBusy = ref(false);
const motorBusy = ref(false);
const error = ref('');
const collisionError = ref('');
const motorError = ref('');
const state = computed(() => snapshot.value.gravity);
const collisionState = computed(() => snapshot.value.collision);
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
const collisionModeLabel = computed(() => collisionState.value.mode === 'active' ? '保护中'
  : collisionState.value.mode === 'armed' ? '待命' : '');
const collisionMessage = computed(() => collisionBusy.value ? '等待主机确认'
  : collisionError.value
  || (collisionState.value.mode === 'active'
    ? 'L1 实时自碰撞排斥力场保护中（200Hz · 20mm 缓冲层；L2 规划与跟随校验 25mm 常开）'
    : collisionState.value.mode === 'armed'
      ? 'L1 实时自碰撞排斥力场已开启 · 待命（20mm 缓冲层，运动或零重力激活后生效；L2 规划与跟随校验 25mm 常开）'
      : collisionState.value.blocked
        || 'L1 实时自碰撞排斥力场已关闭（L2 规划与跟随自碰撞校验 25mm 仍保持开启）'));
const motorTitle = computed(() => motorError.value || motorEnable.value.statusText || motorEnable.value.title);
const context = computed(() => `${snapshot.value.firmwareConnectionKey}:${snapshot.value.model}`);
watch(context, () => { error.value = ''; collisionError.value = ''; motorError.value = ''; });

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

async function onCollisionChange(event: Event) {
  const input = event.target as HTMLInputElement;
  const enabled = input.checked;
  const startedIn = context.value;
  input.checked = collisionState.value.enabled === true;
  collisionBusy.value = true; collisionError.value = '';
  try { await runtime.setCollisionEnabled(enabled); }
  catch (cause) {
    if (context.value === startedIn) collisionError.value = cause instanceof Error ? cause.message : String(cause);
  }
  finally { collisionBusy.value = false; }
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
      >{{ motorEnable.label }}
    </label>
    <span
      v-if="!motorEnable.hidden && (motorError || motorEnable.warn)"
      id="motorEnableStatus"
      class="gravity-status info-badge warn"
      role="status"
      tabindex="0"
      :title="motorTitle"
      :aria-label="motorTitle"
    >!</span>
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
    <div class="gravity-control collision-control" :aria-busy="collisionBusy">
      <label title="200Hz 实时自碰撞排斥力场（L1，20mm 缓冲层）；L2 规划与跟随自碰撞校验（25mm 软推离）始终保持开启">
        <input
          id="collisionControlEnabled"
          type="checkbox"
          :checked="collisionState.enabled === true"
          :indeterminate.prop="collisionState.enabled === null"
          :disabled="collisionBusy || collisionState.enabled === null || (collisionState.enabled ? !collisionState.canDisable : Boolean(collisionState.blocked))"
          aria-describedby="collisionStatus"
          @change="onCollisionChange"
        >碰撞检测
      </label>
      <span v-if="collisionModeLabel" class="gravity-pill" :class="collisionState.mode === 'active' ? 'collision_active' : 'waiting'">{{ collisionModeLabel }}</span>
      <span id="collisionStatus" class="gravity-status info-badge" :class="{ warn: Boolean(collisionError || collisionState.blocked), active: collisionState.enabled === true }" role="status" tabindex="0" :title="collisionMessage" :aria-label="collisionMessage">!</span>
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

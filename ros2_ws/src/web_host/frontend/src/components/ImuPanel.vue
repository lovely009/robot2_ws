<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from "vue";
import { fmt, rad2deg } from "../core/format";
import { store } from "../core/store";
import { drawHorizon, drawImu3d } from "../renderers/imuCanvas";
import { useWorkbenchStore } from "../stores/workbench";

const props = defineProps<{ active: boolean }>();
const workbenchStore = useWorkbenchStore();

const imu3dCanvas = ref<HTMLCanvasElement | null>(null);
const horizonCanvas = ref<HTMLCanvasElement | null>(null);
const hzText = ref("-- Hz");
const ageNow = ref(Date.now());

let hzAnchor = 0;
let hzCount = 0;
let hzTimer: ReturnType<typeof setInterval> | undefined;

const degText = (v: number) => {
  void workbenchStore.imuRevision;
  return store.imu.count > 0 ? `${fmt(rad2deg(v), 1)} °` : "--";
};

const imuRollText = computed(() => degText(store.imu.roll));
const imuPitchText = computed(() => degText(store.imu.pitch));
const imuYawText = computed(() => degText(store.imu.yaw));
const imuTempText = computed(() => {
  void workbenchStore.imuRevision;
  return store.temp !== undefined ? `${fmt(store.temp, 1)} °C` : "--";
});
const imuQuatText = computed(() => {
  void workbenchStore.imuRevision;
  const q = store.imu.q;
  return q ? `${fmt(q.x, 3)} ${fmt(q.y, 3)} ${fmt(q.z, 3)} ${fmt(q.w, 3)}` : "--";
});
const imuAgeText = computed(() => {
  void workbenchStore.imuRevision;
  const last = store.imu.last;
  if (!last) return "--";
  const ageMs = Math.max(0, ageNow.value - last);
  return ageMs < 3000 ? `${ageMs} ms` : "超时";
});

function redrawCanvases() {
  drawImu3d(imu3dCanvas.value, store.imu.q);
  drawHorizon(horizonCanvas.value, store.imu.q, store.imu.roll, store.imu.pitch);
}

watch(
  [() => workbenchStore.imuRevision, () => props.active],
  () => {
    if (props.active) redrawCanvases();
  },
);

onMounted(() => {
  redrawCanvases();
  hzTimer = setInterval(() => {
    ageNow.value = Date.now();
    if (!store.conn.connected) {
      hzText.value = "-- Hz";
      hzAnchor = 0;
      return;
    }
    const now = performance.now();
    if (!hzAnchor) {
      hzAnchor = now;
      hzCount = store.imu.count;
      return;
    }
    const hz = ((store.imu.count - hzCount) * 1000) / (now - hzAnchor);
    hzAnchor = now;
    hzCount = store.imu.count;
    hzText.value = `${hz.toFixed(0)} Hz`;
  }, 1000);
});

onBeforeUnmount(() => {
  if (hzTimer !== undefined) clearInterval(hzTimer);
});
</script>

<template>
  <section v-show="active" data-workbench-panel="imu" class="workbench-panel">
    <div class="panel-content">
      <details class="card" data-fold="imu" open>
        <summary>IMU<span class="spacer" /><span id="imuHz" class="sum">{{ hzText }}</span></summary>
        <div class="imu-wrap">
          <div class="kv">
            <div><span>Roll</span><b id="imuRoll">{{ imuRollText }}</b></div>
            <div><span>Pitch</span><b id="imuPitch">{{ imuPitchText }}</b></div>
            <div><span>Yaw</span><b id="imuYaw">{{ imuYawText }}</b></div>
            <div><span>温度</span><b id="imuTemp">{{ imuTempText }}</b></div>
            <div><span>更新</span><b id="imuAge">{{ imuAgeText }}</b></div>
            <div><span>四元数</span><b id="imuQuat" class="muted">{{ imuQuatText }}</b></div>
          </div>
          <canvas id="imu3d" ref="imu3dCanvas" width="200" height="200" class="imu3d" title="3D 姿态" />
          <canvas id="attitudeHorizon" ref="horizonCanvas" width="260" height="150" class="horizon" title="人工地平仪" />
        </div>
      </details>
    </div>
  </section>
</template>

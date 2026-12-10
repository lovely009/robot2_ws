<script setup lang="ts">
import { nextTick, onBeforeUnmount, onMounted, ref, watch } from "vue";
import { availableModels, DIRTY, markDirty, MODEL, selectGroups, store } from "../core/store";
import { initialized, runtime } from "../runtime";
import * as armScene from "../renderers/armScene";
import { useWorkbenchStore } from "../stores/workbench";

const props = defineProps<{ active: boolean }>();
const workbenchStore = useWorkbenchStore();

const stageEl = ref<HTMLElement | null>(null);
const canvasEl = ref<HTMLCanvasElement | null>(null);
const canvasKey = ref(0);
const modelOptions = ref<string[]>([MODEL]);
const selectedModel = ref<string>(MODEL);
const hudText = ref("臂视图加载中…");
const hudError = ref(false);
const hudFaded = ref(false);

let ready = false;
let loadedModel: string | null = null;
let loadSeq = 0;
let hudFadeTimer = 0;
let sizeObserver: ResizeObserver | undefined;
const mounted = ref(false);

function fillModelOptions(names: string[]) {
  modelOptions.value = names.includes(MODEL) ? names : [MODEL, ...names];
  selectedModel.value = MODEL;
}

function pickJoint(jointName: string) {
  const groups = store.modelTransmissions.groups
    .filter((g: any) => g.joints.includes(jointName))
    .map((g: any) => g.name);
  store.selectedJoint = jointName;
  selectGroups(groups);
}

async function startLoad() {
  const seq = ++loadSeq;
  loadedModel = MODEL;
  selectedModel.value = MODEL;
  ready = false;
  window.clearTimeout(hudFadeTimer);
  hudError.value = false;
  hudFaded.value = false;
  hudText.value = "臂视图加载中…";

  if (armScene.getSceneObjects().scene) {
    armScene.disposeScene();
    canvasKey.value += 1;
    await nextTick();
  }
  if (seq !== loadSeq) return;
  const canvas = canvasEl.value;
  if (!canvas) return;

  const simulationVisual = MODEL === "full_body_robot" || MODEL === "full_body_with_neck";
  const modelUrl = `/robot_sim/models/${MODEL}`;
  const urdfName = simulationVisual ? `${MODEL}.standing.urdf` : `${MODEL}.urdf`;
  armScene.init(canvas, {
    urdfUrl: `${modelUrl}/urdf/${urdfName}`,
    initialPositionsUrl: simulationVisual ? `${modelUrl}/config/standing.json` : undefined,
    packages: { robot_description: "/robot_sim" },
    onSelect: pickJoint,
    onProgress: (_url, loaded, total) => {
      if (Number.isFinite(loaded) && Number.isFinite(total) && total > 0) {
        hudText.value = `臂视图加载中 ${Math.round((loaded / total) * 100)}%`;
      }
    },
    onReady: (joints) => {
      const names = joints.map((j) => j.name);
      const mapped = new Set(armScene.groupJointNames());
      const extra = simulationVisual ? [] : names.filter((j) => !mapped.has(j));
      hudText.value = `${simulationVisual ? "整机仿真模型" : "臂视图"}就绪 · ${names.length} 个关节`
        + (extra.length ? ` · 未映射：${extra.join(" ")}` : "")
        + " · 几何已加载";
      ready = true;
      armScene.setSelected(null);
      markDirty(DIRTY.MOTION);
      hudFadeTimer = window.setTimeout(() => {
        hudFaded.value = true;
      }, 5000);
    },
    onError: (err) => {
      hudError.value = true;
      hudText.value = `臂视图加载失败：${err && err.message ? err.message : err}（查 bff_server 是否挂载 /robot_sim 及服务日志）`;
    },
  });
  armScene.setPanelActive(props.active);
  armScene.setRunning(props.active && !document.hidden);
}

function onModelChange() {
  if (selectedModel.value) runtime.setModel(selectedModel.value);
}

watch(
  () => props.active,
  (active) => {
    armScene.setPanelActive(active);
    armScene.setRunning(active && !document.hidden);
    if (active) {
      armScene.requestRender();
      armScene.resize();
    }
  },
);

watch(
  [mounted, initialized, () => workbenchStore.modelRevision],
  ([isMounted, readyInit]) => {
    if (!isMounted || !readyInit) return;
    fillModelOptions(modelOptions.value);
    if (loadedModel !== MODEL) void startLoad();
  },
  { immediate: true },
);

watch(
  () => workbenchStore.fastMotionRevision,
  () => {
    if (!ready) return;
    armScene.armSyncJoints();
    armScene.armSyncGhost();
    armScene.armSyncColors();
  },
);

watch(
  () => workbenchStore.statusRevision,
  () => {
    if (!ready) return;
    armScene.armSyncColors();
  },
);

watch(
  () => workbenchStore.paramRevision,
  () => {
    if (!ready) return;
    const joint = store.modelTransmissions.groups
      .find((g: any) => g.name === store.selectedGroup)?.joints[0] || null;
    armScene.setSelected(joint);
  },
);

onMounted(() => {
  fillModelOptions([]);
  availableModels().then(fillModelOptions).catch(() => {});
  mounted.value = true;
  window.addEventListener("resize", armScene.onWindowResize);
  document.addEventListener("visibilitychange", armScene.onVisibilityChange);
  if (stageEl.value) {
    sizeObserver = new ResizeObserver(() => armScene.resize());
    sizeObserver.observe(stageEl.value);
  }
});

onBeforeUnmount(() => {
  window.clearTimeout(hudFadeTimer);
  armScene.setPanelActive(false);
  armScene.setRunning(false);
  armScene.disposeScene();
  window.removeEventListener("resize", armScene.onWindowResize);
  sizeObserver?.disconnect();
  document.removeEventListener("visibilitychange", armScene.onVisibilityChange);
  ready = false;
});
</script>

<template>
  <section v-show="active" data-workbench-panel="arm" class="workbench-panel">
    <div class="panel-content">
      <div class="arm-topbar">
        <select
          id="armModel"
          v-model="selectedModel"
          class="arm-model"
          title="臂视图与关节映射使用的模型；选择会记住（刷新后保持），不影响仿真屏的模型选择"
          @change="onModelChange"
        >
          <option v-for="name in modelOptions" :key="name" :value="name">{{ name }}</option>
        </select>
        <div id="armGravityControl"><slot /></div>
        <span class="spacer" />
        <div class="arm-cam-views" role="group" aria-label="预设视角">
          <button type="button" class="tiny-btn secondary" data-cam-view="front" aria-label="正视图" @click="armScene.setCameraView('front')">正</button>
          <button type="button" class="tiny-btn secondary" data-cam-view="side" aria-label="侧视图" @click="armScene.setCameraView('side')">侧</button>
          <button type="button" class="tiny-btn secondary" data-cam-view="top" aria-label="顶视图" @click="armScene.setCameraView('top')">顶</button>
          <button type="button" class="tiny-btn secondary" data-cam-view="reset" aria-label="复位视角" @click="armScene.setCameraView('reset')">复位</button>
        </div>
      </div>
      <div id="armStage" ref="stageEl" class="stage">
        <canvas :key="canvasKey" ref="canvasEl" class="arm3d" />
        <div
          class="hud"
          :class="{ err: hudError }"
          :style="{ opacity: hudFaded ? '0.3' : '' }"
          tabindex="0"
          aria-label="模型加载与映射诊断"
        >
          {{ hudText }}
        </div>
        <div class="legend">
          <span><i class="sw" style="background:#3d9bff" />实际</span>
          <span><i class="sw ghost" />目标</span>
          <span><i class="dt" style="background:#2fd07a" />就绪</span>
          <span><i class="dt" style="background:#e0a93a" />过渡</span>
          <span><i class="dt" style="background:#ff5f5f" />故障</span>
          <span class="info-badge" tabindex="0" title="拖拽旋转 · 滚轮缩放 · 点击关节选中" aria-label="视图操作说明">!</span>
        </div>
      </div>
    </div>
  </section>
</template>

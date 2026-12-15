<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref, watch } from "vue";
import type { MotionLibraryItem, MotionLibraryResponse } from "../api/bff";
import { BffHttpError, bffClient } from "../api/bff_client";
import { bvhModelText, bvhSelection } from "../core/bvh_playback";
import { controlGroups, neckJointNames } from "../core/joint_control";
import {
  classifyJointRegion,
  REGION_LABELS,
  REGION_PRESETS,
  selectActiveFollowJoints,
  type BodyRegion,
  type RegionPresetId,
} from "../core/live_robot_follow";
import { loadSeries, playAction, playbackSnapshot, returnToStandard, returnToZero, stopPlayback } from "../core/playback";
import { MODEL, setSelectedRegions, store } from "../core/store";
import { initialized } from "../runtime";
import { useLeaseStore } from "../stores/lease";
import { useWorkbenchStore } from "../stores/workbench";

const PREVIEW_MAX_ROWS = 40;
const MAX_BVH_BYTES = 20 * 1024 * 1024;
const HINT_TEXT =
  "播放：请先在「关节」栏使能电机（动作库不下发策略与增益）"
  + " → 就绪检查 → 已自动解析的 BVH 关节轨迹 / JSON 按文件插值 → JTC 播放（含起点引导，末点验收）；"
  + "支持直接导入 .bvh（后台自动解算）与 .json，放入 action_library/ 目录的 .bvh 也会自动检测解析；点 JSON 文件名展开内容";

const PAUSED_LABELS: Record<string, string> = {
  playback_active: "后台解析已暂停：真机轨迹播放中",
  live_stream: "后台解析已暂停：实时动捕预览中",
  manual_job: "后台解析已暂停：动作工作台转换中",
};

const props = defineProps<{ active: boolean }>();
const leaseStore = useLeaseStore();
const workbenchStore = useWorkbenchStore();

const loop = ref(false);
const returnZero = ref(true);
const speed = ref("1");
const fileInput = ref<HTMLInputElement | null>(null);
const actions = ref<any[]>([]);
const bvhItems = ref<MotionLibraryItem[]>([]);
const pausedReason = ref("");
const expandedName = ref("");
const expandedWarnName = ref("");
const previewCache = reactive(new Map<string, any>());
const localResult = ref<{ text: string; kind: "" | "err" | "ok" }>({ text: "", kind: "" });
const selectedRegions = computed<Set<BodyRegion>>(() => {
  void workbenchStore.statusRevision;
  return store.selectedRegions;
});

let catalogKey: string | undefined;
let catalogRequest: AbortController | undefined;
let lastJsonVersion: number | null = null;

const canManageFiles = computed(() => {
  void workbenchStore.statusRevision;
  return store.runtimeMode === "bench" && leaseStore.isOwner;
});

const deleteButtonTitle = computed(() => {
  if (store.runtimeMode !== "bench") return "只读模式不支持删除动作";
  if (!leaseStore.isOwner) return "请先获取控制权后再删除动作";
  if (running.value) return "动作播放期间禁止删除";
  return "从动作库删除该文件";
});

const retryButtonTitle = computed(() => {
  if (store.runtimeMode !== "bench") return "只读模式不支持重试解析";
  if (!leaseStore.isOwner) return "请先获取控制权后再重试";
  return "重新加入后台解析队列";
});

const pausedBannerText = computed(() => {
  if (!pausedReason.value) return "";
  const hasPending = bvhItems.value.some((i) => i.state === "queued" || i.state === "parsing");
  if (!hasPending) return "";
  return PAUSED_LABELS[pausedReason.value] || `后台解析已暂停（${pausedReason.value}）`;
});

const player = computed(() => {
  void workbenchStore.trajRevision;
  void workbenchStore.statusRevision;
  void workbenchStore.modelRevision;
  return playbackSnapshot();
});

const running = computed(() => player.value.phase === "running");

const actionSummaryText = computed(() => {
  const p = player.value;
  if (p.phase === "running" || p.phase === "done") {
    const srcTag = p.source && p.source !== "web" ? ` [${p.source.toUpperCase()}]` : "";
    return `${p.name}${p.speed !== 1 ? ` · ${p.speed}x` : ""}${p.loop ? " · 循环" : ""}${srcTag}`;
  }
  if (p.phase === "error") return "错误";
  const totalBvh = bvhItems.value.length;
  const readyBvh = bvhItems.value.filter((i) => i.state === "ready").length;
  const parsingBvh = bvhItems.value.filter((i) => i.state === "parsing" || i.state === "queued").length;
  const bvhText = totalBvh > 0 && readyBvh !== totalBvh
    ? `${readyBvh}/${totalBvh} BVH${parsingBvh ? `（${parsingBvh} 解析中）` : ""}`
    : `${totalBvh} BVH`;
  return `${bvhText} · ${actions.value.length} JSON`;
});

const resultDisplay = computed(() => {
  const p = player.value;
  if (p.phase === "error") return { text: p.error, kind: "err" as const };
  if (p.detail) return { text: p.detail, kind: (running.value ? "" : "ok") as "" | "ok" };
  return localResult.value;
});

const regionInfo = computed(() => {
  void workbenchStore.modelRevision;
  void workbenchStore.statusRevision;
  void workbenchStore.neckRevision;
  const controlledNames: string[] = Array.isArray(store.transmissionStatus?.data?.joint_names)
    ? store.transmissionStatus.data.joint_names
    : [];
  const fallbackNames: string[] = (store.modelTransmissions?.groups || [])
    .flatMap((g: any) => (Array.isArray(g?.joints) ? g.joints : []));
  const bodyBasisNames = controlledNames.length ? controlledNames : fallbackNames;
  const neckNames = neckJointNames(store, MODEL);
  const basisNames = [...new Set([...bodyBasisNames, ...neckNames])];
  const present = new Set(basisNames.map(classifyJointRegion));
  const ordered: BodyRegion[] = ["left_arm", "right_arm", "waist_hips", "left_leg", "right_leg", "neck", "other"];
  const available = ordered.filter((r) => (r !== "other" && r !== "neck") || present.has(r));
  const controlledSet = new Set(bodyBasisNames);
  const groups = [
    ...(controlGroups(store) || store.modelTransmissions?.groups || [])
      .filter((g: any) => Array.isArray(g?.joints) && g.joints.length > 0
        && g.joints.every((n: string) => controlledSet.has(n))),
    ...(neckNames.length ? [{ name: "neck", joints: neckNames }] : []),
  ];
  const activeJoints = selectActiveFollowJoints(groups, selectedRegions.value);
  return { available, total: basisNames.length, activeCount: activeJoints.length };
});

function isPresetActive(presetId: RegionPresetId): boolean {
  const preset = REGION_PRESETS.find((p) => p.id === presetId);
  if (!preset) return false;
  const available = regionInfo.value.available;
  const target = preset.regions.filter((r) => available.includes(r));
  const visibleSelected = available.filter((r) => selectedRegions.value.has(r));
  return target.length > 0
    && target.length === visibleSelected.length
    && target.every((r) => selectedRegions.value.has(r));
}

function togglePreset(presetId: RegionPresetId) {
  const preset = REGION_PRESETS.find((p) => p.id === presetId);
  if (!preset) return;
  const next = new Set<BodyRegion>(preset.regions.filter((r) => regionInfo.value.available.includes(r)));
  if (!next.size) return;
  setSelectedRegions(next);
}

function toggleRegion(region: BodyRegion) {
  const available = regionInfo.value.available;
  const next = new Set(selectedRegions.value);
  if (next.has(region)) {
    const visibleRemaining = available.filter((r) => r !== region && next.has(r));
    if (!visibleRemaining.length) return;
    next.delete(region);
  } else {
    next.add(region);
  }
  setSelectedRegions(next);
}

function isRowPlaying(name: string): boolean {
  return player.value.phase !== "idle" && player.value.name === name;
}

function formatActionMeta(action: any): string {
  return action.error
    ? `不可用：${action.error}`
    : `${action.target_count} 台 · ${action.point_count} 点 · ${(action.duration_ms / 1000).toFixed(1)} s`;
}

function formatBvhMeta(item: MotionLibraryItem): string {
  const parts: string[] = ["BVH"];
  if (item.frames && item.frames > 0) parts.push(`${item.frames} 帧`);
  if (item.duration_s && item.duration_s > 0) parts.push(`${item.duration_s.toFixed(1)} s`);
  if (parts.length === 1) parts.push("关节轨迹");
  return parts.join(" · ");
}

function applyMotionLibrarySnapshot(snap: MotionLibraryResponse | null | undefined) {
  if (!snap || typeof snap !== "object") return;
  if (snap.model && MODEL && snap.model !== MODEL) return;
  bvhItems.value = Array.isArray(snap.items) ? snap.items : [];
  pausedReason.value = String(snap.paused_reason || "");
  if (typeof snap.json_version === "number") {
    if (lastJsonVersion !== null && snap.json_version !== lastJsonVersion) {
      void bffClient.listActions().then((value) => {
        actions.value = value.actions || [];
      }).catch(() => {});
    }
    lastJsonVersion = snap.json_version;
  }
}

function buildPreviewData(parsed: any) {
  if (parsed === undefined) return { loading: true as const };
  if (parsed.error) return { error: String(parsed.error) };
  const { ids, steps } = parsed;
  const duration = steps[steps.length - 1].t - steps[0].t;
  const stride = Math.max(1, Math.ceil(steps.length / PREVIEW_MAX_ROWS));
  const summary =
    `${parsed.interpolation === "linear" ? "原始线性" : "单调插值"} · 目标 m${ids.join(", m")} · ${steps.length} 时刻`
    + `（${steps.length * ids.length} 点）· ${(duration / 1000).toFixed(1)} s`
    + ` · ${duration > 0 ? ((steps.length - 1) / (duration / 1000)).toFixed(1) : "--"} Hz`
    + (stride > 1 ? ` · 表内每 ${stride} 时刻取 1 行` : "");
  const rangeText = ids.map((id: number) => {
    let low = Infinity;
    let high = -Infinity;
    for (const step of steps) {
      const [position] = step.vals[id] || [0, 0, 0];
      if (position < low) low = position;
      if (position > high) high = position;
    }
    return `m${id} 位置 ${low.toFixed(2)}..${high.toFixed(2)}`;
  }).join(" · ");
  const indices: number[] = [];
  for (let index = 0; index < steps.length; index += stride) indices.push(index);
  if (indices[indices.length - 1] !== steps.length - 1) {
    indices.push(steps.length - 1);
  }
  const rows = indices.map((index) => ({
    t: String(steps[index].t),
    values: ids.map((id: number) => (steps[index].vals[id] || [0, 0, 0])[0].toFixed(3)),
  }));
  return { loading: false as const, ids, summary, rangeText, rows };
}

async function togglePreview(name: string) {
  if (expandedName.value === name) {
    expandedName.value = "";
    return;
  }
  expandedName.value = name;
  if (previewCache.has(name)) return;
  try {
    const rawText = await bffClient.readActionText(name);
    previewCache.set(name, loadSeries(JSON.parse(rawText)));
  } catch (error: any) {
    previewCache.set(name, { error: `解析失败：${error?.message || String(error)}` });
  }
}

async function refreshActions() {
  const selection = bvhSelection(MODEL);
  const key = JSON.stringify(selection);
  if (key !== catalogKey && bvhItems.value.length) {
    bvhItems.value = [];
  }
  catalogKey = key;
  catalogRequest?.abort();
  const request = new AbortController();
  catalogRequest = request;

  const failures: string[] = [];
  const jsonTask = bffClient.listActions(request.signal).then(
    (value) => {
      if (request.signal.aborted) return;
      actions.value = value.actions || [];
    },
    (reason: any) => {
      if (!request.signal.aborted) failures.push(reason?.message || String(reason));
    },
  );
  const bvhTask = (async () => {
    try {
      const snap = await bffClient.getMotionLibrary(selection.model, request.signal);
      if (request.signal.aborted) return;
      applyMotionLibrarySnapshot(snap);
      return;
    } catch (err: any) {
      if (request.signal.aborted) return;
      if (!(err instanceof BffHttpError && err.status === 404)) {
        bvhItems.value = [];
        failures.push(err?.message || String(err));
        return;
      }
    }
    // 兼容仅实现旧 /api/motion/sources/status 接口的测试夹具。
    try {
      const urdf_text = await bvhModelText(selection.model, request.signal);
      const value = await bffClient.getMotionSourcesStatus({ ...selection, urdf_text }, request.signal);
      if (request.signal.aborted) return;
      bvhItems.value = (value.sources || [])
        .filter((source: any) => source.saved === true && typeof source.name === "string")
        .map((source: any) => ({
          name: source.name,
          state: "ready" as const,
          progress: 100,
          warnings: [],
        }));
      pausedReason.value = "";
    } catch (reason: any) {
      if (!request.signal.aborted) {
        bvhItems.value = [];
        failures.push(reason?.message || String(reason));
      }
    }
  })();
  await Promise.all([jsonTask, bvhTask]);
  if (request.signal.aborted) return;
  if (failures.length) {
    localResult.value = { text: `读取部分动作库失败：${failures.join("；")}`, kind: "err" };
  }
}

async function onImport() {
  const file = fileInput.value?.files?.[0];
  if (!file) {
    localResult.value = { text: "先选择一个 .bvh 或 .json 动作文件", kind: "err" };
    return;
  }
  const lower = file.name.toLowerCase();
  const isBvh = lower.endsWith(".bvh") || lower.endsWith(".bhv");
  if (isBvh) {
    if (file.size > MAX_BVH_BYTES) {
      localResult.value = { text: "BVH 文件不能超过 20 MB", kind: "err" };
      return;
    }
    let text: string;
    try {
      text = await file.text();
    } catch (error: any) {
      localResult.value = { text: `读取 BVH 失败：${error?.message || String(error)}`, kind: "err" };
      return;
    }
    let payload: any;
    try {
      payload = await bffClient.uploadBvhAction({ name: file.name, text, overwrite: false });
    } catch (error: any) {
      const exists = Boolean(error instanceof BffHttpError && (error.payload?.detail?.exists ?? error.payload?.exists));
      if (error instanceof BffHttpError && error.status === 409 && exists) {
        if (!window.confirm(`动作库已有 ${file.name}，覆盖并重新解析吗？`)) {
          localResult.value = { text: "已取消导入", kind: "" };
          return;
        }
        try {
          payload = await bffClient.uploadBvhAction({ name: file.name, text, overwrite: true });
        } catch (overwriteError: any) {
          localResult.value = {
            text: `上传 BVH 失败：${overwriteError?.message || String(overwriteError)}`,
            kind: "err",
          };
          return;
        }
      } else {
        localResult.value = { text: `上传 BVH 失败：${error?.message || String(error)}`, kind: "err" };
        return;
      }
    }
    localResult.value = {
      text: `已上传 ${payload.action.name}，已加入后台自动解析队列`,
      kind: "ok",
    };
    if (fileInput.value) fileInput.value.value = "";
    await refreshActions();
    return;
  }

  let text: string;
  try {
    text = await file.text();
    JSON.parse(text);
  } catch (error: any) {
    localResult.value = { text: `不是合法 JSON：${error?.message || String(error)}`, kind: "err" };
    return;
  }
  let payload: any;
  try {
    payload = await bffClient.saveAction({ name: file.name, text, overwrite: false });
  } catch (error: any) {
    const exists = Boolean(error instanceof BffHttpError && (error.payload?.detail?.exists ?? error.payload?.exists));
    if (error instanceof BffHttpError && error.status === 409 && exists) {
      if (!window.confirm(`动作库已有 ${file.name}，覆盖它吗？`)) {
        localResult.value = { text: "已取消导入", kind: "" };
        return;
      }
      try {
        payload = await bffClient.saveAction({ name: file.name, text, overwrite: true });
      } catch (overwriteError: any) {
        localResult.value = {
          text: `导入失败：${overwriteError?.message || String(overwriteError)}`,
          kind: "err",
        };
        return;
      }
    } else {
      localResult.value = { text: `导入失败：${error?.message || String(error)}`, kind: "err" };
      return;
    }
  }
  localResult.value = {
    text: `已导入 ${payload.action.name}（${payload.action.target_count} 台 · ${payload.action.point_count} 点）`,
    kind: "ok",
  };
  if (fileInput.value) fileInput.value.value = "";
  await refreshActions();
}

async function onDelete(name: string) {
  if (!window.confirm(`确认从动作库永久删除 ${name} 吗？`)) return;
  try {
    await bffClient.deleteAction(name);
    previewCache.delete(name);
    if (expandedName.value === name) expandedName.value = "";
    localResult.value = { text: `已删除 ${name}`, kind: "ok" };
    await refreshActions();
  } catch (error: any) {
    localResult.value = { text: `删除失败：${error?.message || String(error)}`, kind: "err" };
  }
}

async function onRetry(name: string) {
  try {
    const snap = await bffClient.retryMotionLibrary({ name });
    applyMotionLibrarySnapshot(snap);
    localResult.value = { text: `已重新排队解析 ${name}`, kind: "ok" };
  } catch (error: any) {
    localResult.value = { text: `重试失败：${error?.message || String(error)}`, kind: "err" };
  }
}

function onOpenWorkbench(name: string) {
  sessionStorage.setItem("robot2.motionPlaySource", name);
  location.hash = "#/motion";
}

function toggleWarnDetail(name: string) {
  expandedWarnName.value = expandedWarnName.value === name ? "" : name;
}

function formatBvhWarnMetrics(item: MotionLibraryItem): string {
  const parts: string[] = [];
  if (typeof item.direction_mean_deg === "number" || typeof item.direction_max_deg === "number") {
    const mean = typeof item.direction_mean_deg === "number" ? `均值 ${item.direction_mean_deg.toFixed(1)}°` : "";
    const max = typeof item.direction_max_deg === "number" ? `峰值 ${item.direction_max_deg.toFixed(1)}°` : "";
    parts.push(`骨段方向 ${[mean, max].filter(Boolean).join(" / ")}`);
  }
  if (typeof item.orientation_mean_deg === "number" || typeof item.orientation_max_deg === "number") {
    const mean = typeof item.orientation_mean_deg === "number" ? `均值 ${item.orientation_mean_deg.toFixed(1)}°` : "";
    const max = typeof item.orientation_max_deg === "number" ? `峰值 ${item.orientation_max_deg.toFixed(1)}°` : "";
    parts.push(`末端朝向 ${[mean, max].filter(Boolean).join(" / ")}`);
  }
  if (item.nonconverged_solves && item.nonconverged_solves > 0) {
    parts.push(`逆解未收敛 ${item.nonconverged_solves} 帧`);
  }
  return parts.join(" · ");
}

function onPlay(name: string) {
  void playAction(name, {
    loop: loop.value,
    returnToZero: returnZero.value,
    speed: Number(speed.value || 1),
    regions: new Set(selectedRegions.value),
  });
}

function onReturnZero() {
  void returnToZero({ regions: new Set(selectedRegions.value), label: "标定零位" });
}

function onReturnStandard() {
  void returnToStandard({ regions: new Set(selectedRegions.value), label: "标准姿态" });
}

function refreshOnRun() {
  if (location.hash === "#/run") void refreshActions();
}

watch(
  [initialized, () => props.active, () => workbenchStore.modelRevision],
  ([readyInit, active]) => {
    if (readyInit && active && (!catalogKey || catalogKey !== JSON.stringify(bvhSelection(MODEL)))) {
      void refreshActions();
    }
  },
  { immediate: true },
);

watch(
  () => workbenchStore.motionLibraryRevision,
  () => {
    applyMotionLibrarySnapshot(workbenchStore.motionLibrary);
  },
);

onMounted(() => {
  globalThis.addEventListener?.("hashchange", refreshOnRun);
});

onBeforeUnmount(() => {
  catalogRequest?.abort();
  globalThis.removeEventListener?.("hashchange", refreshOnRun);
});
</script>

<template>
  <section v-show="active" data-workbench-panel="actionLibrary" class="workbench-panel">
    <div class="panel-content">
      <details class="card" data-fold="actionLibrary" open>
        <summary>
          动作库<span id="actHint" class="info-badge" tabindex="0" :title="HINT_TEXT" :aria-label="HINT_TEXT">!</span>
          <span class="spacer" />
          <span id="actionSummary" class="sum">{{ actionSummaryText }}</span>
        </summary>
        <div class="sim-panel">
          <div class="ctrl-row wrap">
            <label class="check" title="播完自动从头再播，直到点停止">
              <input id="actLoop" v-model="loop" type="checkbox" /> 循环
            </label>
            <label class="check" title="动作正常播完后平滑回到标准姿态（standing.json）并保持（手动停止或异常时不会自动回位）">
              <input id="actReturnZero" v-model="returnZero" type="checkbox" /> 播完回标准姿态
            </label>
            <label class="check" title="调整动作播放倍速（不会突破主机关节速度限位；起点引导在降速时同步放慢，加速时不缩短）">
              速度
              <select id="actSpeed" v-model="speed" aria-label="播放速度" :disabled="running">
                <option value="0.25">0.25x</option>
                <option value="0.5">0.5x</option>
                <option value="0.75">0.75x</option>
                <option value="1">1.0x</option>
                <option value="1.25">1.25x</option>
                <option value="1.5">1.5x</option>
                <option value="2">2.0x</option>
              </select>
            </label>
            <span class="spacer" />
            <input id="actFile" ref="fileInput" type="file" accept=".bvh,.bhv,.BHV,.json,application/json" />
            <button id="btnActImport" type="button" class="secondary" @click="onImport">导入到动作库</button>
            <button
              id="btnActZero"
              type="button"
              class="secondary"
              title="仅用于卡扣标定与模型/实机对零：按安全速度平滑回到标定零位（全轴 0°）并保持"
              :disabled="running"
              @click="onReturnZero"
            >
              标定零位
            </button>
            <button
              id="btnActStandard"
              type="button"
              class="secondary"
              title="按安全速度平滑回到标准姿态（standing.json，起始运动姿态）并保持"
              :disabled="running"
              @click="onReturnStandard"
            >
              标准姿态
            </button>
            <button
              id="btnActStop"
              type="button"
              class="danger"
              title="JTC cancel 并保持位置；全部软停请使用停止控件"
              :disabled="!(running || player.phase === 'done')"
              @click="stopPlayback"
            >
              取消轨迹
            </button>
          </div>
          <div id="actRegionBar" class="act-region-group">
            <span id="actRegionLabel" class="act-region-label">播放部位（{{ regionInfo.activeCount }} / {{ regionInfo.total }} 轴）</span>
            <div id="actRegionPresets" class="act-region-presets">
              <button
                v-for="preset in REGION_PRESETS"
                :key="preset.id"
                type="button"
                class="act-chip"
                :class="{ active: isPresetActive(preset.id) }"
                :data-preset="preset.id"
                :disabled="running"
                @click="togglePreset(preset.id)"
              >
                {{ preset.label }}
              </button>
            </div>
            <span class="act-region-divider" aria-hidden="true" />
            <div id="actRegionChips" class="act-region-chips">
              <button
                v-for="region in regionInfo.available"
                :key="region"
                type="button"
                class="act-chip"
                :class="{ active: selectedRegions.has(region) }"
                :data-region="region"
                :aria-pressed="selectedRegions.has(region)"
                :disabled="running"
                @click="toggleRegion(region)"
              >
                {{ REGION_LABELS[region] }}
              </button>
            </div>
          </div>
          <div
            id="actResult"
            class="result tiny"
            :class="resultDisplay.kind"
            role="status"
            aria-live="polite"
          >
            {{ resultDisplay.text }}
          </div>
          <div v-if="pausedBannerText" class="act-paused-banner tiny" role="status">
            {{ pausedBannerText }}
          </div>
          <div id="actList" class="act-list">
            <div v-if="!actions.length && !bvhItems.length" class="tiny muted">
              动作库暂无动作。可直接上传 .bvh / .json，或将 .bvh 放入 action_library/ 目录自动解析。
            </div>
            <template v-for="action in actions" :key="`json:${action.name}`">
              <div class="act-row" :class="{ playing: isRowPlaying(action.name) }" :data-name="action.name">
                <button
                  type="button"
                  class="secondary"
                  data-action="play"
                  :data-name="action.name"
                  :disabled="Boolean(action.error)"
                  @click="onPlay(action.name)"
                >
                  播放
                </button>
                <span
                  class="act-name"
                  data-action="preview"
                  :data-name="action.name"
                  title="点击展开 / 收起文件内容"
                  @click="togglePreview(action.name)"
                >{{ action.name }}</span>
                <span class="tiny muted act-meta">{{ formatActionMeta(action) }}</span>
                <button
                  type="button"
                  class="act-del-btn"
                  data-action="delete"
                  :data-name="action.name"
                  :disabled="!canManageFiles || running"
                  :title="deleteButtonTitle"
                  @click="onDelete(action.name)"
                >
                  删除
                </button>
              </div>
              <div v-if="expandedName === action.name" class="act-preview" :data-name="action.name">
                <template v-for="pv in [buildPreviewData(previewCache.get(action.name))]" :key="action.name">
                  <template v-if="pv.loading">加载中…</template>
                  <template v-else-if="pv.error">{{ pv.error }}</template>
                  <template v-else>
                    <div class="act-preview-sum">{{ pv.summary }}</div>
                    <div class="act-preview-sum">{{ pv.rangeText }}</div>
                    <table class="act-preview-table">
                      <thead>
                        <tr>
                          <th>t/ms</th>
                          <th v-for="id in pv.ids" :key="id">m{{ id }}</th>
                        </tr>
                      </thead>
                      <tbody>
                        <tr v-for="(row, idx) in pv.rows" :key="idx">
                          <td>{{ row.t }}</td>
                          <td v-for="(val, cIdx) in row.values" :key="cIdx">{{ val }}</td>
                        </tr>
                      </tbody>
                    </table>
                  </template>
                </template>
              </div>
            </template>
            <template v-for="item in bvhItems" :key="`bvh:${item.name}`">
              <div
                class="act-row"
                :class="{ playing: isRowPlaying(item.name), 'act-row-warn': item.state === 'ready' && Boolean(item.warnings?.length) }"
                :data-name="item.name"
                :data-state="item.state"
              >
                <button
                  v-if="item.state === 'ready'"
                  type="button"
                  class="secondary"
                  data-action="play"
                  :data-name="item.name"
                  @click="onPlay(item.name)"
                >
                  播放
                </button>
                <button
                  v-else-if="item.state === 'needs_mapping'"
                  type="button"
                  class="secondary"
                  data-action="map"
                  :data-name="item.name"
                  @click="onOpenWorkbench(item.name)"
                >
                  去工作台确认
                </button>
                <button
                  v-else-if="item.state === 'failed'"
                  type="button"
                  class="secondary"
                  data-action="retry"
                  :data-name="item.name"
                  :disabled="!canManageFiles"
                  :title="retryButtonTitle"
                  @click="onRetry(item.name)"
                >
                  重试
                </button>
                <button
                  v-else
                  type="button"
                  class="secondary"
                  disabled
                >
                  {{ item.state === "parsing" ? `解析 ${item.progress ?? 0}%` : "排队中" }}
                </button>
                <span class="act-name" :data-name="item.name">{{ item.name }}</span>
                <button
                  v-if="item.state === 'ready' && item.warnings?.length"
                  type="button"
                  class="act-badge warn act-badge-btn"
                  :title="`${item.warnings.join('；')}（点击展开详情）`"
                  :aria-expanded="expandedWarnName === item.name"
                  @click="toggleWarnDetail(item.name)"
                >
                  告警 {{ item.warnings.length }} {{ expandedWarnName === item.name ? "▴" : "▾" }}
                </button>
                <span
                  v-if="item.state === 'needs_mapping'"
                  class="act-badge info"
                  :title="item.error || '未命中模型预设或骨架模板，请到动作工作台确认映射'"
                >
                  待确认映射
                </span>
                <progress
                  v-if="item.state === 'parsing'"
                  class="act-progress"
                  :value="item.progress ?? 0"
                  max="100"
                  :aria-label="`${item.name} 解析进度`"
                />
                <span
                  v-if="item.state === 'failed'"
                  class="tiny act-err-meta"
                  :title="item.error"
                >
                  失败：{{ item.error || "解析异常" }}
                </span>
                <span
                  v-else-if="item.state === 'queued' || item.state === 'parsing'"
                  class="tiny muted act-meta"
                >
                  {{ item.state === "parsing" ? "后台解算中…" : "等待后台解算" }}
                </span>
                <span v-else-if="item.state === 'ready'" class="tiny muted act-meta">
                  {{ formatBvhMeta(item) }}
                </span>
                <button
                  type="button"
                  class="act-del-btn"
                  data-action="delete"
                  :data-name="item.name"
                  :disabled="!canManageFiles || running"
                  :title="deleteButtonTitle"
                  @click="onDelete(item.name)"
                >
                  删除
                </button>
              </div>
              <div
                v-if="expandedWarnName === item.name && item.state === 'ready' && item.warnings?.length"
                class="act-warn-detail"
                :data-name="item.name"
              >
                <ul class="act-warn-list">
                  <li v-for="(w, idx) in item.warnings" :key="idx">{{ w }}</li>
                </ul>
                <div v-if="formatBvhWarnMetrics(item)" class="tiny muted">
                  {{ formatBvhWarnMetrics(item) }}
                </div>
                <div class="tiny muted">
                  仅提示重定向姿态与原动捕的偏差，播放仍严格受关节与耦合限位保护。
                </div>
              </div>
            </template>
          </div>
        </div>
      </details>
    </div>
  </section>
</template>

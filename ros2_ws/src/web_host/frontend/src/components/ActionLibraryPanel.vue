<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref, watch } from "vue";
import { BffHttpError, bffClient } from "../api/bff_client";
import { bvhModelText, bvhSelection } from "../core/bvh_playback";
import { controlGroups } from "../core/joint_control";
import {
  classifyJointRegion,
  REGION_LABELS,
  REGION_PRESETS,
  selectActiveFollowJoints,
  type BodyRegion,
  type RegionPresetId,
} from "../core/live_robot_follow";
import { loadSeries, playAction, playbackSnapshot, returnToZero, stopPlayback } from "../core/playback";
import { MODEL, store } from "../core/store";
import { initialized } from "../runtime";
import { useWorkbenchStore } from "../stores/workbench";

const PREVIEW_MAX_ROWS = 40;
const HINT_TEXT =
  "播放：请先在「关节」栏使能电机（动作库不下发策略与增益）"
  + " → 就绪检查 → 已保存的 BVH 关节轨迹 / JSON 按文件插值 → JTC 播放（含起点引导，末点验收）；取消保持位置，全部软停请使用停止控件；点 JSON 文件名展开内容";

const props = defineProps<{ active: boolean }>();
const workbenchStore = useWorkbenchStore();

const loop = ref(false);
const returnZero = ref(true);
const speed = ref("1");
const fileInput = ref<HTMLInputElement | null>(null);
const actions = ref<any[]>([]);
const bvhSources = ref<string[]>([]);
const expandedName = ref("");
const previewCache = reactive(new Map<string, any>());
const localResult = ref<{ text: string; kind: "" | "err" | "ok" }>({ text: "", kind: "" });
const selectedRegions = ref<Set<BodyRegion>>(
  new Set(["left_arm", "right_arm", "waist_hips", "left_leg", "right_leg", "other"]),
);

let catalogKey: string | undefined;
let catalogRequest: AbortController | undefined;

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
    return `${p.name}${p.speed !== 1 ? ` · ${p.speed}x` : ""}${p.loop ? " · 循环" : ""}`;
  }
  if (p.phase === "error") return "错误";
  return `${bvhSources.value.length} BVH · ${actions.value.length} JSON`;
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
  const controlledNames: string[] = Array.isArray(store.transmissionStatus?.data?.joint_names)
    ? store.transmissionStatus.data.joint_names
    : [];
  const fallbackNames: string[] = (store.modelTransmissions?.groups || [])
    .flatMap((g: any) => (Array.isArray(g?.joints) ? g.joints : []));
  const basisNames = controlledNames.length ? controlledNames : fallbackNames;
  const present = new Set(basisNames.map(classifyJointRegion));
  const ordered: BodyRegion[] = ["left_arm", "right_arm", "waist_hips", "left_leg", "right_leg", "other"];
  const available = ordered.filter((r) => r !== "other" || present.has("other"));
  const controlledSet = new Set(basisNames);
  const groups = (controlGroups(store) || store.modelTransmissions?.groups || [])
    .filter((g: any) => Array.isArray(g?.joints) && g.joints.length > 0
      && g.joints.every((n: string) => controlledSet.has(n)));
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
  selectedRegions.value = next;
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
  selectedRegions.value = next;
}

function isRowPlaying(name: string): boolean {
  return player.value.phase !== "idle" && player.value.name === name;
}

function formatActionMeta(action: any): string {
  return action.error
    ? `不可用：${action.error}`
    : `${action.target_count} 台 · ${action.point_count} 点 · ${(action.duration_ms / 1000).toFixed(1)} s`;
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
  if (key !== catalogKey && bvhSources.value.length) {
    bvhSources.value = [];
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
    const urdf_text = await bvhModelText(selection.model, request.signal);
    return bffClient.getMotionSourcesStatus({ ...selection, urdf_text }, request.signal);
  })().then(
    (value) => {
      if (request.signal.aborted) return;
      bvhSources.value = (value.sources || [])
        .filter((source: any) => source.saved === true && typeof source.name === "string")
        .map((source: any) => source.name);
    },
    (reason: any) => {
      if (request.signal.aborted) return;
      bvhSources.value = [];
      failures.push(reason?.message || String(reason));
    },
  );
  await Promise.all([jsonTask, bvhTask]);
  if (request.signal.aborted) return;
  if (failures.length) {
    localResult.value = { text: `读取部分动作库失败：${failures.join("；")}`, kind: "err" };
  }
}

async function onImport() {
  const file = fileInput.value?.files?.[0];
  if (!file) {
    localResult.value = { text: "先选择一个 JSON 文件（MotorTrajectory 载荷）", kind: "err" };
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

function onPlay(name: string) {
  void playAction(name, {
    loop: loop.value,
    returnToZero: returnZero.value,
    speed: Number(speed.value || 1),
    regions: new Set(selectedRegions.value),
  });
}

function onReturnZero() {
  void returnToZero({ regions: new Set(selectedRegions.value) });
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
            <label class="check" title="动作正常播完后平滑回到全零初始位并保持（手动停止或异常时不会自动回零）">
              <input id="actReturnZero" v-model="returnZero" type="checkbox" /> 播完回零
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
            <input id="actFile" ref="fileInput" type="file" accept=".json,application/json" />
            <button id="btnActImport" type="button" class="secondary" @click="onImport">导入到动作库</button>
            <button
              id="btnActZero"
              type="button"
              class="secondary"
              title="按安全速度平滑回到初始零位并保持"
              :disabled="running"
              @click="onReturnZero"
            >
              回初始位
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
          <div id="actList" class="act-list">
            <div v-if="!actions.length && !bvhSources.length" class="tiny muted">
              当前模型没有已保存的动作。可在动作工作台转换并保存 BVH。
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
            <div
              v-for="source in bvhSources"
              :key="`bvh:${source}`"
              class="act-row"
              :class="{ playing: isRowPlaying(source) }"
              :data-name="source"
            >
              <button
                type="button"
                class="secondary"
                data-action="play"
                :data-name="source"
                @click="onPlay(source)"
              >
                播放
              </button>
              <span class="act-name" :data-name="source">{{ source }}</span>
              <span class="tiny muted act-meta">BVH · 关节轨迹</span>
            </div>
          </div>
        </div>
      </details>
    </div>
  </section>
</template>

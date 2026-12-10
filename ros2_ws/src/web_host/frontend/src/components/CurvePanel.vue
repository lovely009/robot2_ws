<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, shallowRef, watch } from "vue";
import { fmt } from "../core/format";
import { store } from "../core/store";
import {
  buildChartEntries,
  buildCurveCsv,
  CHART_CHANNELS,
  clampChartWindowMs,
  DEFAULT_CHART_MOTOR_IDS,
  drawCurveCanvas,
  mergeMotorChoices,
  nextChartWindowMs,
  selectionSummary,
  seriesLegendText,
  type ChartEntry,
} from "../renderers/curveCanvas";
import { useWorkbenchStore } from "../stores/workbench";

const props = defineProps<{ active: boolean }>();
const workbenchStore = useWorkbenchStore();

const canvasEl = ref<HTMLCanvasElement | null>(null);
const motorDetailsEl = ref<HTMLDetailsElement | null>(null);
const channelDetailsEl = ref<HTMLDetailsElement | null>(null);

const selectedMotors = ref<number[]>([...DEFAULT_CHART_MOTOR_IDS]);
const selectedChannels = ref<string[]>(["position"]);
const running = ref<boolean>(store.chart.running);
const legendEntries = shallowRef<ChartEntry[]>([]);
const hintText = ref("10 s · 滚轮调整 1–60 s");
const hintTitle = ref("10 s · 滚轮调整 1–60 s");

let hoverX: number | null = null;
let pausedAt: number | null = null;
let lastEntries: ChartEntry[] = [];
let sizeObserver: ResizeObserver | undefined;

const motorChoices = computed(() => {
  void workbenchStore.fastMotionRevision;
  void workbenchStore.statusRevision;
  void workbenchStore.paramRevision;
  return mergeMotorChoices(store.motors.keys(), selectedMotors.value);
});

const orderedChannels = computed(() => {
  const set = new Set(selectedChannels.value);
  return CHART_CHANNELS.filter((channel) => set.has(channel.key));
});

const summary = computed(() =>
  selectionSummary(selectedMotors.value, orderedChannels.value),
);

function renderChart() {
  const canvas = canvasEl.value;
  if (!canvas) return;
  const windowMs = clampChartWindowMs(store.chart.windowMs);
  store.chart.windowMs = windowMs;
  const now = running.value ? Date.now() : (pausedAt ?? Date.now());
  const entries = buildChartEntries(
    store.chartBuf,
    selectedMotors.value,
    orderedChannels.value.map((c) => c.key),
    now,
    windowMs,
  );
  legendEntries.value = entries;
  lastEntries = entries;

  const { min, max, hasData } = drawCurveCanvas(canvas, entries, { now, windowMs, hoverX });
  const seconds = Math.round(windowMs / 1000);
  if (!hasData) {
    const suffix = running.value ? "" : " · 暂停";
    hintText.value = `${seconds} s · ${entries.length} 个组合${suffix}`;
    hintTitle.value = `${seconds} s · ${entries.length} 个组合 · 滚轮调整 1–60 s`;
    return;
  }
  const withData = entries.filter((entry) => entry.hasData).length;
  hintText.value = `${seconds} s · ${entries.length} 个组合 · 范围 [${fmt(min, 2)}, ${fmt(max, 2)}]${running.value ? "" : " · 暂停"}`;
  let title = `${seconds} s · ${entries.length} 个组合 · 范围 [${fmt(min, 2)}, ${fmt(max, 2)}] · 滚轮调整 1–60 s`;
  if (withData < entries.length) title += ` · ${withData} 个有数据`;
  if (!running.value) title += " · 已暂停";
  hintTitle.value = title;
}

function onMotorToggle(id: number, event: Event) {
  const checked = (event.target as HTMLInputElement).checked;
  const next = new Set(selectedMotors.value);
  if (checked) next.add(id);
  else next.delete(id);
  if (!next.size) {
    next.add(id);
    (event.target as HTMLInputElement).checked = true;
  }
  selectedMotors.value = [...next].sort((a, b) => a - b);
  renderChart();
}

function onChannelToggle(key: string, event: Event) {
  const checked = (event.target as HTMLInputElement).checked;
  const next = new Set(selectedChannels.value);
  if (checked) next.add(key);
  else next.delete(key);
  if (!next.size) {
    next.add(key);
    (event.target as HTMLInputElement).checked = true;
  }
  selectedChannels.value = [...next];
  renderChart();
}

function togglePause() {
  store.chart.running = !store.chart.running;
  running.value = store.chart.running;
  pausedAt = running.value ? null : Date.now();
  renderChart();
}

function clearChart() {
  store.chartBuf.clear();
  renderChart();
}

function exportCsv() {
  const csv = buildCurveCsv(lastEntries);
  const blob = new Blob([csv], { type: "text/csv;charset=utf-8" });
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = `curve_${Date.now()}.csv`;
  a.click();
  URL.revokeObjectURL(a.href);
}

function exportPng() {
  if (!canvasEl.value) return;
  const a = document.createElement("a");
  a.href = canvasEl.value.toDataURL("image/png");
  a.download = `curve_${Date.now()}.png`;
  a.click();
}

function onCanvasWheel(event: WheelEvent) {
  store.chart.windowMs = nextChartWindowMs(store.chart.windowMs, event.deltaY);
  renderChart();
}

function onPointerMove(event: PointerEvent) {
  const canvas = canvasEl.value;
  if (!canvas) return;
  const rect = canvas.getBoundingClientRect();
  hoverX = rect.width > 0 ? ((event.clientX - rect.left) / rect.width) * canvas.width : null;
  renderChart();
}

function onPointerLeave() {
  hoverX = null;
  renderChart();
}

function closeMenus() {
  if (motorDetailsEl.value) motorDetailsEl.value.open = false;
  if (channelDetailsEl.value) channelDetailsEl.value.open = false;
}

function onDocumentPointerDown(event: PointerEvent) {
  if (!(event.target instanceof Node)) return;
  if (motorDetailsEl.value?.open && !motorDetailsEl.value.contains(event.target)) {
    motorDetailsEl.value.open = false;
  }
  if (channelDetailsEl.value?.open && !channelDetailsEl.value.contains(event.target)) {
    channelDetailsEl.value.open = false;
  }
}

function onKeydown(event: KeyboardEvent) {
  if (event.key === "Escape" && (motorDetailsEl.value?.open || channelDetailsEl.value?.open)) {
    closeMenus();
    event.stopPropagation();
  }
}

watch(
  () => props.active,
  (active) => {
    if (!active) closeMenus();
    else renderChart();
  },
);

watch(
  [
    () => workbenchStore.fastMotionRevision,
    () => workbenchStore.statusRevision,
    () => workbenchStore.paramRevision,
  ],
  () => {
    if (props.active && running.value) renderChart();
  },
);

onMounted(() => {
  store.chart.windowMs = clampChartWindowMs(store.chart.windowMs);
  document.addEventListener("pointerdown", onDocumentPointerDown);
  if (canvasEl.value) {
    sizeObserver = new ResizeObserver(() => {
      const canvas = canvasEl.value;
      if (!canvas) return;
      const bounds = canvas.getBoundingClientRect();
      if (bounds.width < 1 || bounds.height < 1) return;
      const width = Math.round(bounds.width);
      const height = Math.round(bounds.height);
      if (canvas.width !== width || canvas.height !== height) {
        canvas.width = width;
        canvas.height = height;
        renderChart();
      }
    });
    sizeObserver.observe(canvasEl.value);
  }
  renderChart();
});

onBeforeUnmount(() => {
  sizeObserver?.disconnect();
  document.removeEventListener("pointerdown", onDocumentPointerDown);
});
</script>

<template>
  <section v-show="active" data-workbench-panel="curve" class="workbench-panel" @keydown="onKeydown">
    <div class="panel-content">
      <div class="ctrl-row curve-controls">
        <div class="curve-field">
          <span id="chartMotorLabel" class="curve-field-label">电机</span>
          <details id="chartMotor" ref="motorDetailsEl" class="curve-multiselect">
            <summary aria-labelledby="chartMotorLabel" aria-haspopup="true" :title="summary.motorText">
              <span data-chart-motor-summary>{{ summary.motorText }}</span>
            </summary>
            <div class="curve-multiselect-menu" data-chart-motor-options role="group" aria-labelledby="chartMotorLabel">
              <label v-for="id in motorChoices" :key="id" class="curve-option">
                <input
                  type="checkbox"
                  name="chart-motor"
                  :value="id"
                  :data-motor-id="id"
                  :checked="selectedMotors.includes(id)"
                  @change="onMotorToggle(id, $event)"
                />
                <span>电机 {{ id }}</span>
              </label>
            </div>
          </details>
        </div>
        <div class="curve-field">
          <span id="chartChannelLabel" class="curve-field-label">通道</span>
          <details id="chartCh" ref="channelDetailsEl" class="curve-multiselect">
            <summary aria-labelledby="chartChannelLabel" aria-haspopup="true" :title="summary.channelText">
              <span data-chart-channel-summary>{{ summary.channelText }}</span>
            </summary>
            <div class="curve-multiselect-menu" role="group" aria-labelledby="chartChannelLabel">
              <label v-for="ch in CHART_CHANNELS" :key="ch.key" class="curve-option">
                <input
                  type="checkbox"
                  name="chart-channel"
                  :value="ch.key"
                  :checked="selectedChannels.includes(ch.key)"
                  @change="onChannelToggle(ch.key, $event)"
                />
                <span>{{ ch.label }}</span><span class="curve-unit">{{ ch.unit }}</span>
              </label>
            </div>
          </details>
        </div>
        <span id="chartHint" class="muted tiny" :title="hintTitle">{{ hintText }}</span>
        <span class="spacer" />
        <button id="btnChartPause" type="button" class="tiny-btn" @click="togglePause">
          {{ running ? '暂停' : '继续' }}
        </button>
        <button id="btnChartClear" type="button" class="tiny-btn secondary" @click="clearChart">清空</button>
        <button id="btnChartCsv" type="button" class="tiny-btn secondary" @click="exportCsv">导出 CSV</button>
        <button id="btnChartPng" type="button" class="tiny-btn secondary" @click="exportPng">保存图</button>
      </div>
      <canvas
        id="chart"
        ref="canvasEl"
        width="980"
        height="380"
        class="chart"
        tabindex="0"
        aria-label="电机通道曲线，滚轮调整 1 到 60 秒时间范围"
        @wheel.prevent="onCanvasWheel"
        @pointermove="onPointerMove"
        @pointerleave="onPointerLeave"
      />
      <div id="chartLegend" class="chart-legend" aria-label="曲线图例">
        <span
          v-for="entry in legendEntries"
          :key="`${entry.series.id}:${entry.series.channel}`"
          class="curve-legend-item"
          :title="seriesLegendText(entry.series)"
        >
          <i class="curve-legend-swatch" :style="{ background: entry.color }" />
          <span>电机 {{ entry.series.id }} · {{ entry.series.label }}</span>
          <span class="curve-unit">{{ entry.series.unit }}</span>
          <span v-if="!entry.hasData" class="curve-legend-empty">无数据</span>
        </span>
      </div>
    </div>
  </section>
</template>

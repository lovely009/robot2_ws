import { CHART_COLORS, fmt } from "../core/format";
import { ChartChannelBuffer } from "../core/store";

export const CHART_WINDOW_MIN_MS = 1000;
export const CHART_WINDOW_MAX_MS = 60000;
export const DEFAULT_CHART_WINDOW_MS = 10000;
export const DEFAULT_CHART_MOTOR_IDS = Object.freeze([1]);
export const CHART_CHANNELS = Object.freeze([
  Object.freeze({ key: "position", label: "位置", unit: "rad" }),
  Object.freeze({ key: "velocity", label: "速度", unit: "rad/s" }),
  Object.freeze({ key: "effort", label: "力矩", unit: "N·m" }),
  Object.freeze({ key: "current", label: "电流", unit: "A" }),
]);

export interface ChartSeries {
  id: number;
  channel: string;
  label: string;
  unit: string;
  bucket: any;
}

export interface ChartEntry {
  series: ChartSeries;
  points: { t: number; value: number }[];
  hasData: boolean;
  color: string;
}

export function clampChartWindowMs(value: unknown): number {
  const numeric = Number(value);
  if (!Number.isFinite(numeric)) return DEFAULT_CHART_WINDOW_MS;
  const seconds = Math.round(numeric / 1000);
  return Math.min(
    CHART_WINDOW_MAX_MS,
    Math.max(CHART_WINDOW_MIN_MS, seconds * 1000),
  );
}

export function nextChartWindowMs(currentMs: number, deltaY: number): number {
  const current = clampChartWindowMs(currentMs);
  if (deltaY < 0) return clampChartWindowMs(current - 1000);
  if (deltaY > 0) return clampChartWindowMs(current + 1000);
  return current;
}

export function mergeMotorChoices(
  motorIds: Iterable<number>,
  selectedIds: Iterable<number>,
  requiredIds: readonly number[] = DEFAULT_CHART_MOTOR_IDS,
): number[] {
  const ids = new Set<number>();
  for (const value of [...motorIds, ...selectedIds, ...requiredIds]) {
    const id = Number(value);
    if (Number.isInteger(id) && id > 0) ids.add(id);
  }
  return [...ids].sort((a, b) => a - b);
}

export function collectChartSeries(
  chartBuf: Map<number, any>,
  motorIds: number[],
  channelKeys: string[],
): ChartSeries[] {
  const ids = mergeMotorChoices(motorIds, [], [])
    .filter((id, index, all) => all.indexOf(id) === index);
  const wantedChannels = new Set(channelKeys);
  const channels = CHART_CHANNELS.filter((channel) => wantedChannels.has(channel.key));
  const series: ChartSeries[] = [];
  for (const id of ids) {
    const buckets = chartBuf.get(id) || {};
    for (const channel of channels) {
      const bucket = buckets[channel.key];
      const valid = bucket instanceof ChartChannelBuffer
        || (bucket && Array.isArray(bucket.t) && Array.isArray(bucket.values));
      series.push({
        id,
        channel: channel.key,
        label: channel.label,
        unit: channel.unit,
        bucket: valid ? bucket : null,
      });
    }
  }
  return series;
}

export function seriesLegendText(series: { id: number; label: string; unit: string }): string {
  return `电机 ${series.id} · ${series.label} (${series.unit})`;
}

export function selectionSummary(
  motorIds: Iterable<number>,
  channels: { label: string; unit: string }[],
) {
  const motors = [...motorIds].sort((a, b) => a - b);
  const motorText = motors.length === 1
    ? `电机 ${motors[0]}`
    : `电机 ${motors.join(", ")}（${motors.length}）`;
  const channelText = channels.length === 1
    ? `${channels[0]!.label} ${channels[0]!.unit}`
    : `${channels.map((channel) => channel.label).join(" + ")}（${channels.length}）`;
  return { motorText, channelText };
}

export function buildChartEntries(
  chartBuf: Map<number, any>,
  motorIds: number[],
  channelKeys: string[],
  now: number,
  windowMs: number,
): ChartEntry[] {
  const start = now - windowMs;
  const series = collectChartSeries(chartBuf, motorIds, channelKeys);
  return series.map((item, index) => {
    const points: { t: number; value: number }[] = [];
    const bucket = item.bucket;
    if (bucket instanceof ChartChannelBuffer) {
      const len = bucket.length;
      for (let i = 0; i < len; i++) {
        const t = bucket.tAt(i);
        const value = bucket.valueAt(i);
        if (t >= start && t <= now && Number.isFinite(value)) points.push({ t, value });
      }
    } else if (bucket) {
      for (let i = 0; i < bucket.t.length; i++) {
        const t = bucket.t[i];
        const value = bucket.values[i];
        if (t >= start && t <= now && Number.isFinite(value)) points.push({ t, value });
      }
    }
    return {
      series: item,
      points,
      hasData: points.length > 0,
      color: CHART_COLORS[index % CHART_COLORS.length]!,
    };
  });
}

export function drawCurveCanvas(
  canvas: HTMLCanvasElement,
  entries: ChartEntry[],
  opts: { now: number; windowMs: number; hoverX: number | null },
): { min: number; max: number; hasData: boolean } {
  const ctx = canvas.getContext("2d");
  if (!ctx) return { min: NaN, max: NaN, hasData: false };

  const W = canvas.width;
  const H = canvas.height;
  const padL = 52;
  const padR = 10;
  const padT = 12;
  const padB = 22;
  const plotW = W - padL - padR;
  const plotH = H - padT - padB;
  const { now, windowMs, hoverX } = opts;
  const start = now - windowMs;

  ctx.fillStyle = "#0a0f1e";
  ctx.fillRect(0, 0, W, H);
  ctx.strokeStyle = "#1c2540";
  ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const y = padT + (plotH * i) / 4;
    ctx.beginPath();
    ctx.moveTo(padL, y);
    ctx.lineTo(W - padR, y);
    ctx.stroke();
  }
  for (let i = 0; i <= 6; i++) {
    const x = padL + (plotW * i) / 6;
    ctx.beginPath();
    ctx.moveTo(x, padT);
    ctx.lineTo(x, padT + plotH);
    ctx.stroke();
  }

  let min = Infinity;
  let max = -Infinity;
  for (const entry of entries) {
    for (const point of entry.points) {
      if (point.value < min) min = point.value;
      if (point.value > max) max = point.value;
    }
  }

  ctx.font = "12px sans-serif";
  ctx.textAlign = "center";
  ctx.fillStyle = "#7e8bab";
  for (let i = 0; i <= 2; i++) {
    const x = padL + (plotW * i) / 2;
    const offset = Math.round((windowMs * (1 - i / 2)) / 1000);
    ctx.fillText(`-${offset}s`, x, H - 6);
  }

  if (!entries.length || !Number.isFinite(min)) {
    ctx.textAlign = "left";
    ctx.font = "12px sans-serif";
    ctx.fillStyle = "#7e8bab";
    ctx.fillText(
      entries.length ? "暂无数据（等待所选电机/通道的数据流）" : "请选择至少一台电机和一个通道",
      padL + 8,
      padT + 18,
    );
    return { min: NaN, max: NaN, hasData: false };
  }

  if (min === max) {
    min -= 1;
    max += 1;
  }
  const span = max - min;
  min -= span * 0.08;
  max += span * 0.08;
  ctx.textAlign = "right";
  for (let i = 0; i <= 4; i++) {
    const value = max - ((max - min) * i) / 4;
    ctx.fillText(fmt(value, 2), padL - 6, padT + (plotH * i) / 4 + 4);
  }

  const px = (t: number) => padL + ((t - start) / windowMs) * plotW;
  const py = (value: number) => padT + ((max - value) / (max - min)) * plotH;
  for (const entry of entries) {
    if (!entry.points.length) continue;
    ctx.strokeStyle = entry.color;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    entry.points.forEach((point, index) => {
      const x = px(point.t);
      const y = py(point.value);
      if (index) ctx.lineTo(x, y);
      else ctx.moveTo(x, y);
    });
    ctx.stroke();
  }

  if (hoverX !== null && hoverX >= padL && hoverX <= W - padR) {
    const hoverT = start + ((hoverX - padL) / plotW) * windowMs;
    ctx.save();
    ctx.strokeStyle = "#9aa8c7";
    ctx.lineWidth = 1;
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(hoverX, padT);
    ctx.lineTo(hoverX, padT + plotH);
    ctx.stroke();
    ctx.restore();

    const lines: string[] = [`-${((now - hoverT) / 1000).toFixed(2)}s`];
    for (const entry of entries) {
      if (!entry.points.length) continue;
      let nearest = entry.points[0]!;
      let best = Math.abs(nearest.t - hoverT);
      for (const p of entry.points) {
        const d = Math.abs(p.t - hoverT);
        if (d < best) {
          best = d;
          nearest = p;
        }
      }
      ctx.fillStyle = entry.color;
      ctx.beginPath();
      ctx.arc(px(nearest.t), py(nearest.value), 3.2, 0, Math.PI * 2);
      ctx.fill();
      lines.push(`m${entry.series.id} ${entry.series.label}: ${fmt(nearest.value, 3)}`);
    }
    ctx.font = "11px monospace";
    const boxW = Math.max(...lines.map((l) => ctx.measureText(l).width)) + 14;
    const boxH = lines.length * 15 + 8;
    const boxX = hoverX + 10 + boxW > W - padR ? hoverX - boxW - 10 : hoverX + 10;
    const boxY = padT + 4;
    ctx.fillStyle = "rgba(15, 21, 26, 0.9)";
    ctx.strokeStyle = "#33414a";
    ctx.fillRect(boxX, boxY, boxW, boxH);
    ctx.strokeRect(boxX, boxY, boxW, boxH);
    ctx.textAlign = "left";
    ctx.fillStyle = "#e2eceb";
    lines.forEach((line, idx) => {
      ctx.fillText(line, boxX + 7, boxY + 15 + idx * 15);
    });
  }

  return { min, max, hasData: true };
}

export function buildCurveCsv(entries: ChartEntry[]): string {
  const rows = ["motor_id,channel,timestamp_ms,value"];
  for (const entry of entries) {
    for (const p of entry.points) {
      rows.push(`${entry.series.id},${entry.series.channel},${p.t},${p.value}`);
    }
  }
  return rows.join("\n");
}

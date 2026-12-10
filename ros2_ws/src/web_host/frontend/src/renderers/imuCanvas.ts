export interface Quaternion {
  x: number;
  y: number;
  z: number;
  w: number;
}

export function drawImu3d(canvas: HTMLCanvasElement | null, q: Quaternion | null): void {
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  const W = canvas.width;
  const H = canvas.height;
  const cx = W / 2;
  const cy = H / 2;
  ctx.fillStyle = "#0a0f1e";
  ctx.fillRect(0, 0, W, H);
  ctx.textAlign = "center";
  if (!q) {
    ctx.fillStyle = "#7e8bab";
    ctx.font = "11px sans-serif";
    ctx.fillText("等待 IMU…", cx, cy);
    return;
  }
  const { x, y, z, w } = q;
  const R = [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
  const r = 42;
  const verts: number[][] = [];
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      for (const sz of [-1, 1]) {
        verts.push([sx * r, sy * r, sz * r]);
      }
    }
  }
  const proj = (v: number[]): [number, number, number] => {
    const xw = R[0]![0]! * v[0]! + R[0]![1]! * v[1]! + R[0]![2]! * v[2]!;
    const yw = R[1]![0]! * v[0]! + R[1]![1]! * v[1]! + R[1]![2]! * v[2]!;
    const zw = R[2]![0]! * v[0]! + R[2]![1]! * v[1]! + R[2]![2]! * v[2]!;
    return [cx + xw, cy - yw, zw];
  };
  const p = verts.map(proj);
  const edges = [
    [0, 1], [0, 2], [0, 4], [1, 3], [1, 5], [2, 3], [2, 6],
    [3, 7], [4, 5], [4, 6], [5, 7], [6, 7],
  ];
  const sorted = edges
    .map(([a, b]) => ({ a: a!, b: b!, z: (p[a!]![2] + p[b!]![2]) / 2 }))
    .sort((m, n) => m.z - n.z);
  ctx.strokeStyle = "#4da3ff";
  ctx.lineWidth = 1.5;
  for (const { a, b } of sorted) {
    ctx.beginPath();
    ctx.moveTo(p[a]![0], p[a]![1]);
    ctx.lineTo(p[b]![0], p[b]![1]);
    ctx.stroke();
  }
  ctx.fillStyle = "#dce4f5";
  for (const pt of p) {
    ctx.beginPath();
    ctx.arc(pt[0], pt[1], 1.6, 0, Math.PI * 2);
    ctx.fill();
  }
  const axes: [number[], number[]][] = [
    [[1, 0, 0], [255, 107, 107]],
    [[0, 1, 0], [107, 255, 122]],
    [[0, 0, 1], [107, 168, 255]],
  ];
  const o = proj([0, 0, 0]);
  for (const [v, col] of axes) {
    const tip = proj([v[0]! * r * 1.25, v[1]! * r * 1.25, v[2]! * r * 1.25]);
    ctx.strokeStyle = `rgb(${col.join(",")})`;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(o[0], o[1]);
    ctx.lineTo(tip[0], tip[1]);
    ctx.stroke();
  }
}

export function drawHorizon(
  canvas: HTMLCanvasElement | null,
  q: Quaternion | null,
  roll: number,
  pitch: number,
): void {
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  const W = canvas.width;
  const H = canvas.height;
  const cx = W / 2;
  const cy = H / 2;
  ctx.fillStyle = "#0a0f1e";
  ctx.fillRect(0, 0, W, H);
  if (!q) {
    ctx.fillStyle = "#7e8bab";
    ctx.font = "11px sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("等待 IMU…", cx, cy);
    return;
  }
  const pitchPx = (pitch / Math.PI) * H * 0.9;
  const grad = ctx.createLinearGradient(0, 0, 0, H);
  grad.addColorStop(0, "#12223f");
  grad.addColorStop(1, "#22303f");
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, W, H);
  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(roll);
  ctx.strokeStyle = "#f5b94a";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(-W, -pitchPx);
  ctx.lineTo(W, -pitchPx);
  ctx.stroke();
  ctx.strokeStyle = "#7e8bab";
  ctx.lineWidth = 1;
  for (let deg = -30; deg <= 30; deg += 10) {
    if (deg === 0) continue;
    const yy = (-deg / 45) * H * 0.35 - pitchPx;
    ctx.beginPath();
    ctx.moveTo(-46, yy);
    ctx.lineTo(46, yy);
    ctx.stroke();
  }
  ctx.restore();
  ctx.strokeStyle = "#ff6b6b";
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  ctx.moveTo(cx - 32, cy);
  ctx.lineTo(cx + 32, cy);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(cx, cy - 16);
  ctx.lineTo(cx, cy + 16);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(cx, cy - 16);
  ctx.lineTo(cx - 5, cy - 8);
  ctx.moveTo(cx, cy - 16);
  ctx.lineTo(cx + 5, cy - 8);
  ctx.stroke();
  ctx.fillStyle = "#37d67a";
  ctx.beginPath();
  ctx.arc(cx, cy, 3, 0, Math.PI * 2);
  ctx.fill();
}

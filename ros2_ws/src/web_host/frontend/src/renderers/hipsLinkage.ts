// Closed-form kinematics for robot2's hips parallel linkage in Base_link local frame.
// Drives the 4 split URDF visuals (hips_{plus,minus}_{flange,rod}_vis) from pelvis_roll
// and pelvis_pitch so the rods stay locked to the platform ball studs at any pose.

export type Vec3 = readonly [number, number, number];
export type QuatXYZW = readonly [number, number, number, number];

export interface Pose3 {
  position: [number, number, number];
  quaternion: [number, number, number, number]; // [x, y, z, w] matching THREE.Quaternion
}

export interface HipsLinkageSolution {
  thetaPlus: number;
  thetaMinus: number;
  visuals: {
    hips_plus_flange_vis: Pose3;
    hips_plus_rod_vis: Pose3;
    hips_minus_flange_vis: Pose3;
    hips_minus_rod_vis: Pose3;
  };
}

interface HipsSideSpec {
  origin: Vec3;
  q0: QuatXYZW;
  axis: Vec3;
  motorBallLocal: Vec3;
  rodQ0Local: QuatXYZW;
  rodLength: number;
  platformBallLocal: Vec3;
  midTheta: number;
}

const PELVIS_ROLL_POS: Vec3 = [0.02533228107, 0, -0.06899638699];
const PELVIS_ROLL_Q0: QuatXYZW = [0.409362111905, -0.409362111905, -0.576561064707, 0.576561064707];
const PELVIS_ROLL_AXIS: Vec3 = [0, 0, -1];

const PELVIS_PITCH_Q0: QuatXYZW = [0.0509781832698, -0.705266775597, -0.0509781832498, 0.705266775697];
const PELVIS_PITCH_AXIS: Vec3 = [0, 0, 1];

const HIPS_PLUS: HipsSideSpec = {
  origin: [0.04968676653, -0.07199933543, 0.03000969432],
  q0: [0.122285290093, 0, 0.350171293581, 0.928669140749],
  axis: [0.329690645294, 0, 0.944089020382],
  motorBallLocal: [0.008202994877, -0.03274252103, -0.002864614052],
  rodQ0Local: [0.761094266178, -0.411034474488, 0.501449287585, 0.0182972881495],
  rodLength: 0.06499999981,
  platformBallLocal: [-0.09159813742, 0.0746746907, -0.07151999325],
  midTheta: -0.5,
};

const HIPS_MINUS: HipsSideSpec = {
  origin: [0.04968676629, 0.07199933543, 0.03000969364],
  q0: [-0.122278684395, 0, -0.350152377786, 0.928677142862],
  axis: [0.329690645294, 0, 0.944089020382],
  motorBallLocal: [0.00820361165, 0.03274363489, -0.002864829439],
  rodQ0Local: [-0.761097775191, -0.411034098495, -0.501445636194, 0.0182598032798],
  rodLength: 0.06499999803,
  platformBallLocal: [-0.09159813365, 0.07467469026, 0.07152000815],
  midTheta: 0.5,
};

function dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function cross(a: Vec3, b: Vec3): [number, number, number] {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function sub(a: Vec3, b: Vec3): [number, number, number] {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function add(a: Vec3, b: Vec3): [number, number, number] {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

function scale(a: Vec3, s: number): [number, number, number] {
  return [a[0] * s, a[1] * s, a[2] * s];
}

function norm(a: Vec3): number {
  return Math.hypot(a[0], a[1], a[2]);
}

function normalize(a: Vec3): [number, number, number] {
  const n = norm(a);
  return n > 1e-15 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 1];
}

function quatNormalize(q: QuatXYZW): [number, number, number, number] {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  return n > 1e-15 ? [q[0] / n, q[1] / n, q[2] / n, q[3] / n] : [0, 0, 0, 1];
}

function quatMul(a: QuatXYZW, b: QuatXYZW): [number, number, number, number] {
  const [ax, ay, az, aw] = a;
  const [bx, by, bz, bw] = b;
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ];
}

function quatFromAxisAngle(axis: Vec3, angle: number): [number, number, number, number] {
  const half = angle * 0.5;
  const s = Math.sin(half);
  return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(half)];
}

function quatRotateVec(q: QuatXYZW, v: Vec3): [number, number, number] {
  const [qx, qy, qz, qw] = q;
  const tx = 2 * (qy * v[2] - qz * v[1]);
  const ty = 2 * (qz * v[0] - qx * v[2]);
  const tz = 2 * (qx * v[1] - qy * v[0]);
  return [
    v[0] + qw * tx + (qy * tz - qz * ty),
    v[1] + qw * ty + (qz * tx - qx * tz),
    v[2] + qw * tz + (qx * ty - qy * tx),
  ];
}

function quatFromUnitVectors(from: Vec3, to: Vec3): [number, number, number, number] {
  const r = dot(from, to) + 1;
  if (r < 1e-12) {
    // 180 deg turn: pick any orthogonal axis
    const ortho: Vec3 = Math.abs(from[0]) > Math.abs(from[2])
      ? [-from[1], from[0], 0]
      : [0, -from[2], from[1]];
    const u = normalize(ortho);
    return [u[0], u[1], u[2], 0];
  }
  const c = cross(from, to);
  return quatNormalize([c[0], c[1], c[2], r]);
}

function wrapPi(angle: number): number {
  let a = (angle + Math.PI) % (2 * Math.PI);
  if (a < 0) a += 2 * Math.PI;
  return a - Math.PI;
}

function solveSide(spec: HipsSideSpec, qPelvisPitch: QuatXYZW): {
  theta: number;
  flange: Pose3;
  rod: Pose3;
} {
  const pPlatform = add(PELVIS_ROLL_POS, quatRotateVec(qPelvisPitch, spec.platformBallLocal));
  const r0 = quatRotateVec(spec.q0, spec.motorBallLocal);
  const rPar = scale(spec.axis, dot(r0, spec.axis));
  const rPerp = sub(r0, rPar);
  const rCross = cross(spec.axis, rPerp);
  const rCrankSq = dot(rPerp, rPerp);

  const w = sub(sub(pPlatform, spec.origin), rPar);
  const A = dot(w, rPerp);
  const B = dot(w, rCross);
  const C = 0.5 * (dot(w, w) + rCrankSq - spec.rodLength * spec.rodLength);
  const M = Math.hypot(A, B);

  let theta = 0;
  if (M > 1e-12) {
    const phi = Math.atan2(B, A);
    const cosDelta = Math.max(-1, Math.min(1, C / M));
    const delta = Math.acos(cosDelta);
    const t1 = wrapPi(phi + delta);
    const t2 = wrapPi(phi - delta);
    theta = Math.abs(t1 - spec.midTheta) < Math.abs(t2 - spec.midTheta) ? t1 : t2;
  }

  const qTheta = quatFromAxisAngle(spec.axis, theta);
  const qFlange = quatNormalize(quatMul(qTheta, spec.q0));
  const pMotorBall = add(spec.origin, quatRotateVec(qTheta, r0));

  const qRodBase = quatNormalize(quatMul(qFlange, spec.rodQ0Local));
  const z0 = normalize(quatRotateVec(qRodBase, [0, 0, 1]));
  const zTarget = normalize(sub(pPlatform, pMotorBall));
  const qSwing = quatFromUnitVectors(z0, zTarget);
  const qRod = quatNormalize(quatMul(qSwing, qRodBase));

  return {
    theta,
    flange: {
      position: [spec.origin[0], spec.origin[1], spec.origin[2]],
      quaternion: qFlange,
    },
    rod: {
      position: pMotorBall,
      quaternion: qRod,
    },
  };
}

export function solveHipsLinkage(pelvisRoll: number, pelvisPitch: number): HipsLinkageSolution {
  const pr = Number.isFinite(pelvisRoll) ? pelvisRoll : 0;
  const pp = Number.isFinite(pelvisPitch) ? pelvisPitch : 0;

  const qRoll = quatNormalize(quatMul(PELVIS_ROLL_Q0, quatFromAxisAngle(PELVIS_ROLL_AXIS, pr)));
  const qPitch0 = quatNormalize(quatMul(qRoll, PELVIS_PITCH_Q0));
  const qPitch = quatNormalize(quatMul(qPitch0, quatFromAxisAngle(PELVIS_PITCH_AXIS, pp)));

  const plus = solveSide(HIPS_PLUS, qPitch);
  const minus = solveSide(HIPS_MINUS, qPitch);

  return {
    thetaPlus: plus.theta,
    thetaMinus: minus.theta,
    visuals: {
      hips_plus_flange_vis: plus.flange,
      hips_plus_rod_vis: plus.rod,
      hips_minus_flange_vis: minus.flange,
      hips_minus_rod_vis: minus.rod,
    },
  };
}

const VISUAL_NAMES = [
  'hips_plus_flange_vis',
  'hips_plus_rod_vis',
  'hips_minus_flange_vis',
  'hips_minus_rod_vis',
] as const;

export function syncHipsLinkage(robot: any): boolean {
  if (!robot || !robot.links || !robot.joints) return false;
  // Standalone URDFs (e.g. robot2.standalone.urdf in motionPreview) already model the hips
  // cranks & rods as dedicated kinematic joints driven directly by MuJoCo qpos; touching
  // their nested visual nodes would double-transform them.
  if (robot.joints.hips_flange_plus_x || robot.joints.hips_flange_minus_x) {
    return false;
  }
  const baseLink = robot.links.Base_link;
  const jRoll = robot.joints.pelvis_roll;
  const jPitch = robot.joints.pelvis_pitch;
  if (!baseLink || !jRoll || !jPitch) {
    return false;
  }

  // Only match direct <visual> children of Base_link (never recursively descend into child links).
  const directChildren: any[] = Array.isArray(baseLink.children) ? baseLink.children : [];
  const nodes = VISUAL_NAMES.map((name) => directChildren.find((child) => child && child.name === name));
  if (nodes.some((n) => !n)) return false;

  const pr = Number(jRoll.angle ?? jRoll.jointValue?.[0] ?? 0);
  const pp = Number(jPitch.angle ?? jPitch.jointValue?.[0] ?? 0);
  const sol = solveHipsLinkage(pr, pp);

  for (let i = 0; i < VISUAL_NAMES.length; i++) {
    const node = nodes[i];
    const pose = sol.visuals[VISUAL_NAMES[i]];
    node.position.set(pose.position[0], pose.position[1], pose.position[2]);
    node.quaternion.set(
      pose.quaternion[0],
      pose.quaternion[1],
      pose.quaternion[2],
      pose.quaternion[3],
    );
  }
  return true;
}

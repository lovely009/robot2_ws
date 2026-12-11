import { describe, expect, it } from 'vitest';
import { solveHipsLinkage, syncHipsLinkage } from '../src/renderers/hipsLinkage';

function rotateVec(q: [number, number, number, number], v: [number, number, number]): [number, number, number] {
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

describe('hipsLinkage', () => {
  it('matches robot2.urdf baked zero pose at pelvis=(0, 0)', () => {
    const sol = solveHipsLinkage(0, 0);
    expect(sol.thetaPlus).toBeCloseTo(0, 5);
    expect(sol.thetaMinus).toBeCloseTo(0, 5);

    expect(sol.visuals.hips_plus_rod_vis.position[0]).toBeCloseTo(0.076928025, 6);
    expect(sol.visuals.hips_plus_rod_vis.position[1]).toBeCloseTo(-0.089747098, 6);
    expect(sol.visuals.hips_plus_rod_vis.position[2]).toBeCloseTo(0.020496621, 6);

    expect(sol.visuals.hips_minus_rod_vis.position[0]).toBeCloseTo(0.076928473, 6);
    expect(sol.visuals.hips_minus_rod_vis.position[1]).toBeCloseTo(0.089748701, 6);
    expect(sol.visuals.hips_minus_rod_vis.position[2]).toBeCloseTo(0.020496464, 6);
  });

  it('matches live bench initial pose motor_04/05 angles and keeps exact rod length', () => {
    // Live measurements: pelvis_roll = -0.010804 rad, pelvis_pitch = -0.258149 rad
    const sol = solveHipsLinkage(-0.010804, -0.258149);
    expect(sol.thetaPlus).toBeCloseTo(-0.735255, 5);
    expect(sol.thetaMinus).toBeCloseTo(0.772839, 5);

    // Rod tip along local +Z (0.065 m) stays rigid at exact rod length
    for (const key of ['hips_plus_rod_vis', 'hips_minus_rod_vis'] as const) {
      const rod = sol.visuals[key];
      const delta = rotateVec(rod.quaternion, [0, 0, 0.065]);
      const len = Math.hypot(delta[0], delta[1], delta[2]);
      expect(len).toBeCloseTo(0.065, 9);
    }
  });

  it('syncs Base_link direct visual nodes and never double-transforms standalone URDF nested links', () => {
    const makeNode = (name: string) => ({
      name,
      pos: [0, 0, 0],
      quat: [0, 0, 0, 1],
      position: { set(x: number, y: number, z: number) { this.parent.pos = [x, y, z]; }, parent: null as any },
      quaternion: { set(x: number, y: number, z: number, w: number) { this.parent.quat = [x, y, z, w]; }, parent: null as any },
    });
    const nodes: Record<string, ReturnType<typeof makeNode>> = {};
    for (const name of ['hips_plus_flange_vis', 'hips_plus_rod_vis', 'hips_minus_flange_vis', 'hips_minus_rod_vis']) {
      const n = makeNode(name);
      n.position.parent = n;
      n.quaternion.parent = n;
      nodes[name] = n;
    }

    const robot = {
      links: { Base_link: { children: Object.values(nodes) } },
      joints: { pelvis_roll: { angle: -0.010804 }, pelvis_pitch: { angle: -0.258149 } },
    };

    expect(syncHipsLinkage(robot)).toBe(true);
    // Motor ball should have rotated outward compared to zero pose (-0.0897 -> ~ -0.1047)
    expect(nodes.hips_plus_rod_vis.pos[1]).toBeLessThan(-0.10);
    expect(nodes.hips_minus_rod_vis.pos[1]).toBeGreaterThan(0.10);

    // Standalone URDF: visuals live nested inside dedicated kinematic child links (hips_plus_flange/rod)
    // and must NEVER be double-transformed even if a recursive getObjectByName would find them.
    const nested: Record<string, ReturnType<typeof makeNode>> = {};
    for (const name of ['hips_plus_flange_vis', 'hips_plus_rod_vis', 'hips_minus_flange_vis', 'hips_minus_rod_vis']) {
      const n = makeNode(name);
      n.position.parent = n;
      n.quaternion.parent = n;
      nested[name] = n;
    }
    const standaloneRobot = {
      links: {
        Base_link: {
          children: [{ name: 'hips_plus_flange', children: [nested.hips_plus_flange_vis] }],
          getObjectByName: (name: string) => nested[name] ?? null,
        },
      },
      joints: {
        pelvis_roll: { angle: -0.010804 },
        pelvis_pitch: { angle: -0.258149 },
        hips_flange_plus_x: { angle: -0.7351 },
        hips_flange_minus_x: { angle: 0.7727 },
      },
    };
    expect(syncHipsLinkage(standaloneRobot)).toBe(false);
    for (const n of Object.values(nested)) {
      expect(n.pos).toEqual([0, 0, 0]);
      expect(n.quat).toEqual([0, 0, 0, 1]);
    }
    // Even without flange joints, nested visuals (not direct children of Base_link) must be skipped
    expect(syncHipsLinkage({ links: standaloneRobot.links, joints: robot.joints })).toBe(false);

    // Non-robot2 models without split visuals should safely no-op
    expect(syncHipsLinkage({ links: { Base_link: { children: [] } }, joints: robot.joints })).toBe(false);
  });
});

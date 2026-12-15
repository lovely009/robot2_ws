import { describe, expect, it } from 'vitest';
import {
  applyControlPositionsToDisplay,
  applyMirrorToControlPose,
  classifyJointRegion,
  detectLiveFollowTarget,
  LiveFollowController,
  mirrorRootQuaternion,
  REGION_LABELS,
  REGION_PRESETS,
  selectActiveFollowJoints,
} from '../src/core/live_robot_follow';

function makeHostState(now = 10_000, overrides: Partial<Record<string, any>> = {}) {
  const model = 'full_body_robot';
  const groups = [
    { name: 'left_wrist', joints: ['left_wrist_pitch', 'left_wrist_roll'], motors: [{ id: 13 }, { id: 14 }] },
    { name: 'left_arm_direct', joints: ['left_shoulder_pitch', 'left_elbow_pitch'], motors: [{ id: 8 }, { id: 11 }] },
    { name: 'right_arm_direct', joints: ['right_shoulder_pitch', 'right_elbow_pitch'], motors: [{ id: 17 }, { id: 20 }] },
    { name: 'waist', joints: ['waist_pitch', 'waist_roll'], motors: [{ id: 2 }, { id: 3 }] },
    { name: 'left_leg', joints: ['left_hip_pitch', 'left_knee_pitch'], motors: [{ id: 24 }, { id: 27 }] },
  ];
  const allJoints = groups.flatMap(g => g.joints);
  const jointLimits = Object.fromEntries(allJoints.map(j => [j, { lower: -1.5, upper: 1.5 }]));
  const byName = Object.fromEntries(allJoints.map(j => [j, { position: 0.0, at: now }]));
  const motors = new Map<number, any>();
  const policy = new Map<number, any>();
  const controlById = new Map<number, any>();
  for (const g of groups) {
    for (const m of g.motors) {
      motors.set(m.id, { status: { online: true, lifecycle: 4, unified_fault_code: 0 } });
      policy.set(m.id, { enabled: true, receipt: 0 });
      controlById.set(m.id, {
        motor_id: m.id,
        control_lifecycle: 3,
        execution_state: 2,
        online: true,
        policy_enabled: true,
        motion_enabled: true,
        state_age_ms: 10,
        unified_fault_code: 0,
        vendor_fault_code: 0,
        last_failure_reason: 0,
        policy_generation: 1,
      });
    }
  }
  return {
    conn: { connected: true },
    runtimeMode: 'bench',
    modelTransmissions: { model, hardware_ready: true, groups },
    modelJoints: allJoints.map(name => ({ name, lower: -1.5, upper: 1.5, velocity: 2.0 })),
    transmissionStatus: {
      last: now,
      data: {
        model,
        trajectory_enabled: true,
        joint_names: allJoints,
        joint_limits: jointLimits,
        dynamic_joint_names: [],
      },
    },
    commandStatus: {
      last: now,
      data: {
        model,
        output_topic: '/motor/command',
        trajectory_output_topic: '/host_control/trajectory_controller/follow_joint_trajectory',
        feedback_fresh: true,
        controllers_ready: true,
        joint_names: allJoints,
      },
    },
    jointStates: { byName },
    motors,
    policy,
    controlStates: { seen: true, valid: true, at: now, session: 1, sourceTimeNs: 1, sequence: 1, byId: controlById },
    bench: { simulation: { state: 'stopped', config: { model, backend: 'mujoco', controller_mode: 'firmware' } } },
    simPositionStatus: { last: 0, data: null },
    ...overrides,
  };
}

describe('live_robot_follow', () => {
  it('classifies body regions and never splits coupled groups', () => {
    const presetLabels = new Set(REGION_PRESETS.map(p => p.label));
    for (const regionLabel of Object.values(REGION_LABELS)) {
      expect(presetLabels.has(regionLabel)).toBe(false);
    }
    expect(classifyJointRegion('left_scapula_yaw')).toBe('left_arm');
    expect(classifyJointRegion('right_wrist_roll')).toBe('right_arm');
    expect(classifyJointRegion('waist_pitch')).toBe('waist_hips');
    expect(classifyJointRegion('pelvis_roll')).toBe('waist_hips');
    expect(classifyJointRegion('left_ankle_pitch')).toBe('left_leg');
    expect(classifyJointRegion('right_knee_pitch')).toBe('right_leg');
    expect(classifyJointRegion('neck_yaw')).toBe('neck');
    expect(classifyJointRegion('neck_pitch')).toBe('neck');

    const readyGroups = [
      { name: 'waist', joints: ['waist_pitch', 'waist_roll'] },
      { name: 'mixed_coupled', joints: ['left_wrist_pitch', 'right_wrist_pitch'] },
      { name: 'left_arm', joints: ['left_shoulder_pitch', 'left_elbow_pitch'] },
    ];
    const selected = selectActiveFollowJoints(readyGroups, new Set(['left_arm', 'waist_hips']));
    expect(selected).toEqual(['waist_pitch', 'waist_roll', 'left_shoulder_pitch', 'left_elbow_pitch']);
  });

  it('detects host readiness, blocks without lease, and excludes unready groups atomically', () => {
    const now = 10_000;
    const state = makeHostState(now);
    const controlJoints = state.modelJoints.map((j: any) => j.name);

    const noLease = detectLiveFollowTarget(state, 'full_body_robot', 'full_body_robot', controlJoints, {
      isOwner: false, now,
    });
    expect(noLease.ready).toBe(false);
    expect(noLease.reason).toContain('控制权');

    const mismatch = detectLiveFollowTarget(state, 'full_body_robot', 'other_model', controlJoints, {
      isOwner: true, now,
    });
    expect(mismatch.ready).toBe(false);

    // Disable motor 14 in coupled left_wrist group -> entire left_wrist group excluded atomically.
    state.controlStates.byId.get(14).policy_enabled = false;
    state.controlStates.byId.get(14).control_lifecycle = 2;
    const partial = detectLiveFollowTarget(state, 'full_body_robot', 'full_body_robot', controlJoints, {
      isOwner: true, now,
    });
    expect(partial.ready).toBe(true);
    expect(partial.mode).toBe('host');
    expect(partial.readyJoints).not.toContain('left_wrist_pitch');
    expect(partial.readyJoints).not.toContain('left_wrist_roll');
    expect(partial.readyJoints).toContain('left_shoulder_pitch');
  });

  it('detects MuJoCo external simulation mode when running and leased', () => {
    const now = 10_000;
    const state = {
      conn: { connected: true },
      runtimeMode: 'bench',
      bench: {
        simulation: {
          state: 'running',
          config: { model: 'full_body_robot', backend: 'mujoco', controller_mode: 'external' },
        },
      },
      simPositionStatus: {
        last: now,
        data: {
          model: 'full_body_robot',
          session: 'sim-session-1',
          limits: {
            left_shoulder_pitch: [-1.2, 1.2],
            waist_yaw: [-0.8, 0.8],
          },
        },
      },
    };
    const res = detectLiveFollowTarget(
      state,
      'full_body_robot',
      'full_body_robot',
      ['left_shoulder_pitch', 'waist_yaw'],
      { isOwner: true, now },
    );
    expect(res.ready).toBe(true);
    expect(res.mode).toBe('sim_external');
    expect(res.sessionId).toBe('sim-session-1');
    expect(res.readyJoints).toEqual(['left_shoulder_pitch', 'waist_yaw']);
  });

  it('mirrors left/right and midline joints accurately and mirrors root quaternion', () => {
    const names = [
      'left_shoulder_pitch',
      'right_shoulder_pitch',
      'left_shoulder_roll',
      'right_shoulder_roll',
      'waist_pitch',
      'waist_yaw',
    ];
    const positions = [0.5, -0.2, 0.4, -0.1, 0.3, 0.25];
    const mirrorMap: Record<string, [string, number]> = {
      left_shoulder_pitch: ['right_shoulder_pitch', 1],
      right_shoulder_pitch: ['left_shoulder_pitch', 1],
      left_shoulder_roll: ['right_shoulder_roll', -1],
      right_shoulder_roll: ['left_shoulder_roll', -1],
      waist_pitch: ['waist_pitch', 1],
      waist_yaw: ['waist_yaw', -1],
    };
    expect(applyMirrorToControlPose(names, positions, mirrorMap, true)).toEqual([
      -0.2, 0.5, 0.1, -0.4, 0.3, -0.25,
    ]);
    expect(mirrorRootQuaternion([0.1, 0.2, 0.3, 0.9], true)).toEqual([-0.1, 0.2, -0.3, 0.9]);
  });

  it('ramps in smoothly, clamps limits, rate-limits by speedScale, and handles pause/timeout/restart', () => {
    const ctrl = new LiveFollowController();
    ctrl.rampDurationSec = 2.0;
    ctrl.speedScale = 0.5;

    const names = ['left_shoulder_pitch', 'waist_yaw'];
    const bounds = {
      left_shoulder_pitch: { lower: -1.0, upper: 1.0 },
      waist_yaw: { lower: -0.5, upper: 0.5 },
    };
    const velocityLimits = { left_shoulder_pitch: 2.0, waist_yaw: 2.0 };

    // Disarmed by default: no publish.
    const idleStep = ctrl.stepFrame({
      now: 1000,
      controlJointNames: names,
      rawControlPositions: [0.8, 0.4],
      velocityLimits,
      restart: false,
      activeJoints: names,
      boundsByJoint: bounds,
      measuredPose: { left_shoulder_pitch: 0, waist_yaw: 0 },
      sessionId: '',
    });
    expect(idleStep.publish).toBeNull();
    expect(ctrl.armed).toBe(false);

    ctrl.engage({
      mode: 'host',
      activeJoints: names,
      measuredPose: { left_shoulder_pitch: 0.0, waist_yaw: 0.0 },
      boundsByJoint: bounds,
      now: 1000,
    });
    expect(ctrl.armed).toBe(true);
    expect(ctrl.phase).toBe('ramping');

    // Step across 2 seconds at 40 Hz (25ms): target is out-of-range [2.0, 0.2], should clamp to ~1.0!
    let lastPos = [0, 0];
    let lastPub: any = null;
    for (let t = 1025; t <= 3200; t += 25) {
      const res = ctrl.stepFrame({
        now: t,
        controlJointNames: names,
        rawControlPositions: [2.0, 0.2],
        velocityLimits,
        restart: false,
        activeJoints: names,
        boundsByJoint: bounds,
        measuredPose: { left_shoulder_pitch: 0, waist_yaw: 0 },
        sessionId: '',
      });
      if (res.publish) {
        lastPub = res.publish;
        const nextPos = res.publish.message.position as number[];
        // Velocity limit * speedScale * dt = 2.0 * 0.5 * 0.025 = 0.025 rad/step
        expect(Math.abs(nextPos[0]! - lastPos[0]!)).toBeLessThanOrEqual(0.025 + 1e-6);
        expect(nextPos[0]!).toBeLessThanOrEqual(1.0);
        lastPos = nextPos;
      }
    }
    expect(ctrl.phase).toBe('tracking');
    expect(ctrl.clampedCount).toBe(1);
    expect(lastPub.topic).toBe('jointTarget');
    expect(lastPos[0]!).toBeCloseTo(1.0 - 1e-5, 4);
    expect(lastPos[1]!).toBeCloseTo(0.2, 4);

    // Pause -> holds and disarms after 2000ms with shouldReleaseHold = true.
    const p1 = ctrl.onStreamState('paused', 3300);
    expect(p1.disarmed).toBe(false);
    expect(ctrl.phase).toBe('paused');
    const p2 = ctrl.onStreamState('paused', 5350);
    expect(p2.disarmed).toBe(true);
    expect(p2.shouldReleaseHold).toBe(true);
    expect(ctrl.armed).toBe(false);

    // Re-engage in sim_external mode and verify restart=true immediately disarms without releaseHold.
    ctrl.engage({
      mode: 'sim_external',
      activeJoints: ['waist_yaw'],
      measuredPose: { waist_yaw: 0.1 },
      boundsByJoint: bounds,
      now: 6000,
    });
    const simStep = ctrl.stepFrame({
      now: 6025,
      controlJointNames: names,
      rawControlPositions: [0.3, 0.3],
      velocityLimits,
      restart: false,
      activeJoints: ['waist_yaw'],
      boundsByJoint: bounds,
      measuredPose: { left_shoulder_pitch: 0.4, waist_yaw: 0.1 },
      sessionId: 'sim-42',
    });
    expect(simStep.publish?.topic).toBe('simJointTarget');
    expect(simStep.publish?.message.header.frame_id).toBe('sim-42');
    // Unselected joint in preview holds measured pose (0.4), not raw target (0.3).
    expect(simStep.previewControlPositions[0]).toBeCloseTo(0.4, 6);

    const restartStep = ctrl.stepFrame({
      now: 6050,
      controlJointNames: names,
      rawControlPositions: [0.3, 0.3],
      velocityLimits,
      restart: true,
      activeJoints: ['waist_yaw'],
      boundsByJoint: bounds,
      measuredPose: { left_shoulder_pitch: 0.4, waist_yaw: 0.1 },
      sessionId: 'sim-42',
    });
    expect(restartStep.disarmed).toBe(true);
    expect(restartStep.shouldReleaseHold).toBe(false);
    expect(ctrl.armed).toBe(false);
  });

  it('overlays control positions onto 67-DOF display array without mutating input', () => {
    const displayNames = ['left_shoulder_pitch', 'aux_rod_1', 'waist_yaw'];
    const displayPos = [0.1, 0.9, 0.2];
    const out = applyControlPositionsToDisplay(
      displayNames,
      displayPos,
      ['left_shoulder_pitch', 'waist_yaw'],
      [-0.5, 0.4],
    );
    expect(out).toEqual([-0.5, 0.9, 0.4]);
    expect(displayPos).toEqual([0.1, 0.9, 0.2]);
  });
});

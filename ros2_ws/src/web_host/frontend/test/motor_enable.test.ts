import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

const mocks = vi.hoisted(() => ({
  generation: vi.fn(),
  submitPolicy: vi.fn(),
  callService: vi.fn(),
  pub: vi.fn(),
  startGravity: vi.fn(),
  stopGravity: vi.fn(),
  setGravityGain: vi.fn(),
  callNeckService: vi.fn(),
  triggerStop: vi.fn(),
}));

vi.mock('../src/core/ros.ts', () => ({
  getConnectionGeneration: mocks.generation,
  submitPolicy: mocks.submitPolicy,
  callService: mocks.callService,
  pub: mocks.pub,
}));
vi.mock('../src/core/agent.ts', () => ({
  startGravityFeedforward: mocks.startGravity,
  stopGravityFeedforward: mocks.stopGravity,
  setGravityFeedforwardGain: mocks.setGravityGain,
}));
vi.mock('../src/api/bff_client.ts', () => ({
  bffClient: {
    callNeckService: mocks.callNeckService,
    triggerStop: mocks.triggerStop,
  },
}));

beforeEach(() => {
  vi.resetModules();
  vi.useFakeTimers();
  vi.setSystemTime(10000);
  vi.clearAllMocks();
  vi.stubGlobal('location', { search: '' });
  vi.stubGlobal('localStorage', { getItem: () => null, setItem: () => {} });
  mocks.generation.mockReturnValue(1);
  mocks.callService.mockResolvedValue({ result: { successful: true, reason: '' } });
  mocks.pub.mockReturnValue(true);
  mocks.startGravity.mockResolvedValue(undefined);
  mocks.stopGravity.mockResolvedValue(undefined);
  mocks.setGravityGain.mockResolvedValue(undefined);
  mocks.triggerStop.mockResolvedValue({ accepted: true, published: true });
});

afterEach(() => {
  vi.useRealTimers();
  vi.unstubAllGlobals();
});

async function setupFixture() {
  const data = await import('../src/core/store.ts');
  const api = await import('../src/core/motor_enable.ts');
  const s = data.store;
  const model = data.MODEL;
  s.conn.connected = true;
  s.runtimeMode = 'bench';
  s.selectedRegions = new Set(['left_arm', 'right_arm', 'waist_hips', 'left_leg', 'right_leg', 'neck', 'other']);
  s.modelTransmissions = {
    model,
    groups: [
      { name: 'left_arm_g', joints: ['left_shoulder_pitch_joint'], motors: [{ id: 1 }] },
      { name: 'right_arm_g', joints: ['right_shoulder_pitch_joint'], motors: [{ id: 2 }] },
      { name: 'left_leg_g', joints: ['left_hip_pitch_joint'], motors: [{ id: 3 }] },
    ],
    policy_defaults: {
      1: { kp: 20, kd: 1 },
      2: { kp: 20, kd: 1 },
      3: { kp: 30, kd: 2 },
    },
  };
  s.transmissionStatus = {
    last: 10000,
    data: {
      model,
      joint_names: ['left_shoulder_pitch_joint', 'right_shoulder_pitch_joint', 'left_hip_pitch_joint'],
      policy_defaults: s.modelTransmissions.policy_defaults,
    },
  };
  s.neckConfig = {
    model,
    available: true,
    joints: ['neck_yaw', 'neck_pitch', 'neck_roll'],
    servos: [],
    servo_ids: [1, 2, 3, 4, 5, 6, 7, 8],
    joint_limits: {},
    coupled_limits: {},
    bus: {},
    motion_limits: {},
  };
  s.neckState = {
    at: 10000,
    data: {
      session_id: 77,
      startup_state: 1,
      fault_latched: false,
      online_mask: 0xff,
      enabled_mask: 0x00,
    },
  };
  s.controlStates.seen = true;
  s.controlStates.valid = true;
  s.controlStates.at = 10000;
  for (const id of [1, 2, 3]) {
    s.motors.set(id, { id, seen: 10000, status: { lifecycle: 3 } });
    s.controlStates.byId.set(id, {
      motor_id: id,
      online: true,
      policy_enabled: false,
      control_lifecycle: 2,
      unified_fault_code: 0,
      at: 10000,
    });
  }
  return { data, api, s, model };
}

describe('motor_enable region consistency and atomic enable', () => {
  it('shows indeterminate when full body is selected, CAN is enabled, and neck is unloaded', async () => {
    const { api, s, model } = await setupFixture();
    for (const id of [1, 2, 3]) {
      s.controlStates.byId.get(id).policy_enabled = true;
    }
    s.neckState.data.enabled_mask = 0x00;

    const view = api.describeMotorEnable(s, model, 10000);
    expect(view.label).toBe('整机使能');
    expect(view.checked).toBe(true);
    expect(view.indeterminate).toBe(true);
    expect(view.warn).toBe(true);
    expect(view.statusText).toContain('颈部未使能');

    // Once neck is all enabled, solid checked without indeterminate
    s.neckState.data.enabled_mask = 0xff;
    const fullView = api.describeMotorEnable(s, model, 10000);
    expect(fullView.checked).toBe(true);
    expect(fullView.indeterminate).toBe(false);
    expect(fullView.warn).toBe(false);
  });

  it('enables only selected regions (arms) without enabling legs or neck, and matches checkbox state', async () => {
    const { data, api, s, model } = await setupFixture();
    data.setSelectedRegions(['left_arm', 'right_arm']);
    mocks.submitPolicy.mockResolvedValue({ ticket: 1, policy_seq: 1 });

    const before = api.describeMotorEnable(s, model, 10000);
    expect(before.label).toBe('使能(双臂)');
    expect(before.checked).toBe(false);

    await api.setMotorEnabled(true);
    expect(mocks.callNeckService).not.toHaveBeenCalled();
    expect(mocks.submitPolicy).toHaveBeenCalledTimes(1);
    const submittedIds = mocks.submitPolicy.mock.calls[0][0].map((t: any) => t.motor_id);
    expect(submittedIds).toEqual([1, 2]);

    // Confirm motors 1 & 2 enabled (3 and neck remain disabled)
    s.controlStates.byId.get(1).policy_enabled = true;
    s.controlStates.byId.get(2).policy_enabled = true;
    s.controlStates.byId.get(1).applied_policy_seq = 1;
    s.controlStates.byId.get(2).applied_policy_seq = 1;
    const after = api.describeMotorEnable(s, model, 10050);
    expect(after.checked).toBe(true);
    expect(after.indeterminate).toBe(false);
  });

  it('enables neck FIRST then CAN when full body is selected, and never half-enables if neck fails', async () => {
    const { api } = await setupFixture();
    const order: string[] = [];
    mocks.callNeckService.mockImplementation(async (req: any) => {
      order.push(`neck:${req.op}`);
      return { result: { status: 0, enabled_mask: 0xff } };
    });
    mocks.submitPolicy.mockImplementation(async (targets: any[]) => {
      order.push(`can:${targets.map(t => t.motor_id).join(',')}`);
      return { ticket: 2, policy_seq: 2 };
    });

    await api.setMotorEnabled(true);
    expect(order).toEqual(['neck:1', 'can:1,2,3']);
  });

  it('aborts without enabling CAN when neck enable fails on full body', async () => {
    const { api } = await setupFixture();
    mocks.callNeckService.mockResolvedValue({
      result: { status: 6, enabled_mask: 0x00, fault_axis: 7, fault_code: 15 },
    });

    await expect(api.setMotorEnabled(true)).rejects.toThrow(/fault=\(7,15\)/);
    expect(mocks.submitPolicy).not.toHaveBeenCalled();
  });

  it('rolls back neck when CAN submitPolicy fails after neck was enabled', async () => {
    const { api } = await setupFixture();
    mocks.callNeckService
      .mockResolvedValueOnce({ result: { status: 0, enabled_mask: 0xff } })
      .mockResolvedValueOnce({ result: { status: 0, enabled_mask: 0x00 } });
    mocks.submitPolicy.mockRejectedValue(new Error('CAN policy rejected'));

    await expect(api.setMotorEnabled(true)).rejects.toThrow('CAN policy rejected');
    expect(mocks.callNeckService).toHaveBeenCalledTimes(2);
    expect(mocks.callNeckService.mock.calls[0][0].op).toBe(1);
    expect(mocks.callNeckService.mock.calls[1][0].op).toBe(2);
  });

  it('supports neck-only selection and always disables all motors+neck when turning off', async () => {
    const { data, api, s, model } = await setupFixture();
    data.setSelectedRegions(['neck']);
    mocks.callNeckService.mockResolvedValue({ result: { status: 0, enabled_mask: 0xff } });

    expect(api.describeMotorEnable(s, model, 10000).label).toBe('使能(颈部)');
    await api.setMotorEnabled(true);
    expect(mocks.callNeckService).toHaveBeenCalledWith(expect.objectContaining({ op: 1, axis_mask: 0xff }));
    expect(mocks.submitPolicy).not.toHaveBeenCalled();

    mocks.submitPolicy.mockResolvedValue({ ticket: 3, policy_seq: 3 });
    const stopPromise = api.setMotorEnabled(false);
    await vi.advanceTimersByTimeAsync(80);
    await stopPromise;
    expect(mocks.callNeckService).toHaveBeenLastCalledWith(expect.objectContaining({ op: 2, axis_mask: 0xff }));
    expect(mocks.submitPolicy.mock.calls[0][0].map((t: any) => t.motor_id)).toEqual([1, 2, 3]);
  });

  it('auto-enables collision detection and gravity compensation by default after CAN enable', async () => {
    const { api, s, model } = await setupFixture();
    s.transmissionStatus.data.trajectory_enabled = true;
    s.commandStatus = {
      last: 10000,
      data: {
        model,
        mode: 'follow',
        controllers_ready: true,
        feedback_fresh: true,
        gravity_enabled: false,
        effort_gain: 0,
        collision_enabled: false,
        collision_available: true,
        joint_names: ['left_shoulder_pitch_joint', 'right_shoulder_pitch_joint', 'left_hip_pitch_joint'],
        active_controllers: ['follow_controller'],
        gravity_model_error: '',
        output_topic: '/motor/command',
        trajectory_output_topic: '/host_control/trajectory_controller/follow_joint_trajectory',
      },
    };
    s.bench.gravity_feedforward_last = 10000;
    s.bench.gravity_feedforward = { fresh: true, pending: '', config: { model }, error: '' };
    mocks.callNeckService.mockResolvedValue({ result: { status: 0, enabled_mask: 0xff } });
    mocks.submitPolicy.mockResolvedValue({ ticket: 9, policy_seq: 9 });
    mocks.callService.mockImplementation(async () => {
      s.commandStatus.data.collision_enabled = true;
      s.commandStatus.last = Date.now() + 1;
      return { result: { successful: true, reason: '' } };
    });
    mocks.startGravity.mockImplementation(async () => {
      s.commandStatus.data.gravity_enabled = true;
      s.commandStatus.data.effort_gain = 1;
      s.commandStatus.last = Date.now() + 1;
      s.bench.gravity_feedforward_last = Date.now() + 1;
    });

    await api.setMotorEnabled(true);
    // Simulate MCU confirming policy_enabled shortly after submitPolicy
    for (const id of [1, 2, 3]) {
      s.controlStates.byId.get(id).policy_enabled = true;
      s.controlStates.byId.get(id).applied_policy_seq = 9;
    }
    await vi.advanceTimersByTimeAsync(300);

    expect(mocks.callService).toHaveBeenCalledWith(
      '/host_control/gravity_controller/set_parameters_atomically',
      'rcl_interfaces/srv/SetParametersAtomically',
      { parameters: [{ name: 'collision_enabled', value: { type: 1, bool_value: true } }] },
    );
    expect(mocks.startGravity).toHaveBeenCalledWith({
      model,
      joint_map: '',
      effort_gain: 1,
    });
  });
});

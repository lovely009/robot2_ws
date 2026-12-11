import { afterEach, beforeEach, expect, it, vi } from 'vitest';

const mocks = vi.hoisted(() => ({
  start: vi.fn(),
  stop: vi.fn(),
  setGain: vi.fn(),
  generation: vi.fn(),
  pub: vi.fn(),
  callService: vi.fn(),
}));

vi.mock('../src/core/agent.ts', () => ({
  startGravityFeedforward: mocks.start,
  stopGravityFeedforward: mocks.stop,
  setGravityFeedforwardGain: mocks.setGain,
}));
vi.mock('../src/core/ros.ts', () => ({
  getConnectionGeneration: mocks.generation,
  pub: mocks.pub,
  callService: mocks.callService,
}));

beforeEach(() => {
  vi.resetModules();
  vi.useFakeTimers();
  vi.setSystemTime(10000);
  vi.clearAllMocks();
  vi.stubGlobal('location', { search: '' });
  vi.stubGlobal('localStorage', { getItem: () => null, setItem: () => {} });
  mocks.generation.mockReturnValue(1);
});

afterEach(() => {
  vi.useRealTimers();
  vi.unstubAllGlobals();
});

async function fixture() {
  const data = await import('../src/core/store.ts');
  const api = await import('../src/core/gravity_control.ts');
  const s = data.store;
  const model = data.MODEL;
  s.conn.connected = true;
  s.runtimeMode = 'bench';
  s.modelTransmissions = { model, groups: [{ name: 'arm', joints: ['joint'], motors: [{ id: 1 }] }] };
  s.transmissionStatus = {
    last: 10000,
    data: {
      model,
      joint_names: ['joint'],
      trajectory_enabled: true,
      control_service: '/workbench_control/set_parameters_atomically',
    },
  };
  s.commandStatus = {
    last: 10000,
    data: {
      model,
      joint_names: ['joint'],
      mode: 'gravity',
      gravity_enabled: true,
      effort_gain: 1.0,
      joint_effort_gains: {},
      locked_joints: [],
      return_mode: null,
      active_controllers: ['gravity_controller'],
      feedback_fresh: true,
      controllers_ready: true,
      output_topic: '/motor/command',
      trajectory_output_topic: '/host_control/trajectory_controller/follow_joint_trajectory',
    },
  };
  s.bench.gravity_feedforward = { fresh: true, pending: null, error: '', config: { model, effort_gain: 1 } };
  s.bench.gravity_feedforward_last = 10000;
  return { data, s, model, api };
}

it('supports [0, 2] global gravity gain and per-joint overrides', async () => {
  const { s, model, api } = await fixture();
  mocks.setGain.mockImplementation(async (g: number) => {
    s.bench.gravity_feedforward.pending = 'gain';
    setTimeout(() => {
      s.commandStatus.last = Date.now();
      s.commandStatus.data.effort_gain = g;
      s.bench.gravity_feedforward.pending = null;
      s.bench.gravity_feedforward_last = Date.now();
    }, 30);
  });

  const pending = api.setGravityGain(1.75);
  await vi.advanceTimersByTimeAsync(100);
  await pending;
  expect(mocks.setGain).toHaveBeenCalledWith(1.75);

  await expect(api.setGravityGain(2.1)).rejects.toThrow('[0, 2]');

  mocks.callService.mockResolvedValue({ result: { successful: true, reason: '' } });
  await api.setJointGravityGain('joint', 0.4);
  expect(mocks.callService).toHaveBeenCalledWith(
    '/host_control/gravity_controller/set_parameters_atomically',
    'rcl_interfaces/srv/SetParametersAtomically',
    { parameters: [{ name: 'joint_effort_gains.joint', value: { type: 3, double_value: 0.4 } }] },
  );

  await api.setJointGravityGain('joint', null);
  expect(mocks.callService).toHaveBeenLastCalledWith(
    '/host_control/gravity_controller/set_parameters_atomically',
    'rcl_interfaces/srv/SetParametersAtomically',
    { parameters: [{ name: 'joint_effort_gains.joint', value: { type: 3, double_value: -1.0 } }] },
  );

  s.commandStatus.data.effort_gain = 1.75;
  s.commandStatus.data.joint_effort_gains = { joint: 0.4 };
  s.commandStatus.data.mode = 'return';
  s.commandStatus.data.active_controllers = ['follow_controller', 'gravity_controller'];
  s.commandStatus.data.return_mode = {
    enabled: true,
    max_error_deg: 5.0,
    max_return_torque_nm: 2.0,
    kd_scale: 0.0,
    locked_groups: ['arm'],
  };
  const view = api.describeGravityControl(s, model);
  expect(view.mode).toBe('return');
  expect(view.active).toBe(true);
  expect(view.canReleaseHold).toBe(true);
  expect(view.effortGain).toBe(1.75);
  expect(view.jointEffortGains).toEqual({ joint: 0.4 });
  expect(view.returnMode?.locked_groups).toEqual(['arm']);
});

it('submits and exits return mode via workbench_control parameters', async () => {
  const { api } = await fixture();
  mocks.callService.mockResolvedValue({ result: { successful: true, reason: '' } });
  const cfg = {
    enabled: true,
    max_error_deg: 5.0,
    max_return_torque_nm: 2.0,
    kd_scale: 0.1,
    locked_groups: [],
    standard_angles_rad: { joint: 0.0 },
  };
  await api.applyReturnMode(cfg);
  expect(mocks.callService).toHaveBeenCalledWith(
    '/workbench_control/set_parameters_atomically',
    'rcl_interfaces/srv/SetParametersAtomically',
    {
      parameters: [{
        name: 'return_mode_json',
        value: { type: 4, string_value: JSON.stringify(cfg) },
      }],
    },
  );
  await api.exitReturnMode();
  const lastCall = mocks.callService.mock.calls.at(-1)!;
  expect(JSON.parse(lastCall[2].parameters[0].value.string_value).enabled).toBe(false);
});

it('allows presetting effort_gain before enabling and preserves it on enable', async () => {
  const { s, model, api } = await fixture();
  s.commandStatus.data.mode = 'stopped';
  s.commandStatus.data.gravity_enabled = false;
  s.commandStatus.data.effort_gain = 1.0;
  s.commandStatus.data.active_controllers = [];

  mocks.setGain.mockImplementation(async (g: number) => {
    s.bench.gravity_feedforward.pending = 'gain';
    setTimeout(() => {
      s.commandStatus.last = Date.now();
      s.commandStatus.data.effort_gain = g;
      s.bench.gravity_feedforward.pending = null;
      s.bench.gravity_feedforward_last = Date.now();
    }, 30);
  });
  mocks.start.mockImplementation(async ({ effort_gain }: { effort_gain: number }) => {
    s.bench.gravity_feedforward.pending = 'start';
    setTimeout(() => {
      s.commandStatus.last = Date.now();
      s.commandStatus.data.gravity_enabled = true;
      s.commandStatus.data.effort_gain = effort_gain;
      s.bench.gravity_feedforward.pending = null;
      s.bench.gravity_feedforward_last = Date.now();
    }, 30);
  });
  mocks.stop.mockImplementation(async () => {
    s.bench.gravity_feedforward.pending = 'stop';
    setTimeout(() => {
      s.commandStatus.last = Date.now();
      s.commandStatus.data.gravity_enabled = false;
      s.commandStatus.data.effort_gain = 0;
      s.bench.gravity_feedforward.pending = null;
      s.bench.gravity_feedforward_last = Date.now();
    }, 30);
  });

  const preset = api.setGravityGain(0.4);
  await vi.advanceTimersByTimeAsync(100);
  await preset;
  expect(mocks.setGain).toHaveBeenCalledWith(0.4);

  const enablePreset = api.setGravityEnabled(true);
  await vi.advanceTimersByTimeAsync(100);
  await enablePreset;
  expect(mocks.start).toHaveBeenLastCalledWith({ model, joint_map: '', effort_gain: 0.4 });

  const disable = api.setGravityEnabled(false);
  await vi.advanceTimersByTimeAsync(100);
  await disable;

  const presetZero = api.setGravityGain(0);
  await vi.advanceTimersByTimeAsync(100);
  await presetZero;
  const enableZero = api.setGravityEnabled(true);
  await vi.advanceTimersByTimeAsync(100);
  await enableZero;
  expect(mocks.start).toHaveBeenLastCalledWith({ model, joint_map: '', effort_gain: 0 });

  const disableAgain = api.setGravityEnabled(false);
  await vi.advanceTimersByTimeAsync(100);
  await disableAgain;
  const enableFallback = api.setGravityEnabled(true);
  await vi.advanceTimersByTimeAsync(100);
  await enableFallback;
  expect(mocks.start).toHaveBeenLastCalledWith({ model, joint_map: '', effort_gain: 1 });

  s.commandStatus.last = 1;
  await expect(api.setGravityGain(0.4)).rejects.toThrow('主机重力配置未就绪');
});

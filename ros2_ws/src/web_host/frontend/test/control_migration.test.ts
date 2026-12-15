import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { BffHttpError } from '../src/api/bff_client';

const { pub, startPlayback, returnToZeroPlayback, returnToStandardPlayback, cancelPlayback, connection } = vi.hoisted(() => ({
  pub: vi.fn((..._args: any[]) => true),
  startPlayback: vi.fn(),
  returnToZeroPlayback: vi.fn(),
  returnToStandardPlayback: vi.fn(),
  cancelPlayback: vi.fn(),
  connection: { connected: true },
}));

vi.mock('../src/core/ros.ts', () => ({
  pub,
  isConnected: () => connection.connected,
}));

vi.mock('../src/api/bff_client.ts', async (importOriginal) => {
  const actual = await importOriginal<typeof import('../src/api/bff_client')>();
  return {
    ...actual,
    bffClient: {
      ...actual.bffClient,
      startPlayback,
      returnToZeroPlayback,
      returnToStandardPlayback,
      cancelPlayback,
    },
  };
});

beforeEach(() => {
  connection.connected = true;
  vi.resetModules();
  pub.mockReset();
  pub.mockReturnValue(true);
  startPlayback.mockReset();
  returnToZeroPlayback.mockReset();
  returnToStandardPlayback.mockReset();
  cancelPlayback.mockReset();
  cancelPlayback.mockResolvedValue({ accepted: true, run_id: '', error_code: '', error_message: '' });
  vi.stubGlobal('location', { search: '' });
  vi.stubGlobal('localStorage', { getItem: () => null });
  vi.stubGlobal('document', { getElementById: () => null });
  vi.stubGlobal('window', { confirm: vi.fn(() => true) });
});

afterEach(() => {
  vi.unstubAllGlobals();
});

it('BVH 按三次曲线段内峰值延长时间，保留全部位置帧和连续切矢', async () => {
  const { store, MODEL } = await import('../src/core/store.ts');
  const { buildBvhPlan } = await import('../src/core/bvh_playback.ts');
  store.conn.connected = true;
  store.modelTransmissions = {
    model: MODEL,
    groups: [{ name: 'wrist', motors: [{ id: 1 }, { id: 2 }], joints: ['yaw', 'pitch'] }],
    error: '',
  };
  store.modelJoints = ['yaw', 'pitch'].map((name) => ({ name, lower: -1, upper: 1 }));
  store.transmissionStatus = {
    last: Date.now(),
    data: {
      model: MODEL,
      joint_names: ['yaw', 'pitch'],
      trajectory_enabled: true,
      joint_limits: { yaw: { lower: -1, upper: 1 }, pitch: { lower: -1, upper: 1 } },
      joint_velocity_limits: { yaw: 3.14, pitch: 2 },
    },
  };
  store.commandStatus = {
    last: Date.now(),
    data: {
      model: MODEL,
      joint_names: ['yaw', 'pitch'],
      output_topic: '/motor/command',
      feedback_fresh: true,
      controllers_ready: true,
      joint_trajectory_ids: true,
      trajectory_output_topic: '/host_control/trajectory_controller/follow_joint_trajectory',
    },
  };
  const motion = {
    joint_names: ['yaw', 'pitch'],
    positions: [[0, 0], [0.12, 0.01], [0.24, 0.02], [0.12, 0.02]],
    frame_time: 0.042,
  };
  const plan = buildBvhPlan(motion, store, MODEL, 2500);
  expect(plan.points.map((p) => p.positions)).toEqual(motion.positions);
  expect(plan.points[0]!.time_from_start).toEqual({ sec: 2, nanosec: 500000000 });
  expect(plan.timeScale).toBeGreaterThan(1);
});

it('playAction 向后端下发意图，并在收到 unprotected_motors(409) 时弹窗二次确认后重试', async () => {
  const actions = await import('../src/core/playback.ts');
  startPlayback
    .mockRejectedValueOnce(new BffHttpError(409, '无保护电机', {
      detail: { code: 'unprotected_motors', error: 'm1 无保护', unprotected_motor_ids: [1] },
    }))
    .mockResolvedValueOnce({
      accepted: true,
      run_id: 'r-ok',
      status: { run_id: 'r-ok', phase: 'playing', action_name: '打招呼.bvh', source: 'web', detail: '播放中' },
    });

  await actions.playAction('打招呼.bvh', { loop: false, returnToZero: true, speed: 1.25 });
  expect(window.confirm).toHaveBeenCalledTimes(1);
  expect(startPlayback).toHaveBeenCalledTimes(2);
  expect(startPlayback.mock.calls[0]![0]).toMatchObject({
    action_name: '打招呼.bvh',
    speed: 1.25,
    loop: false,
    return_to_zero: true,
    confirm_unprotected: false,
  });
  expect(startPlayback.mock.calls[1]![0]).toMatchObject({
    confirm_unprotected: true,
  });
  expect(actions.playbackSnapshot()).toMatchObject({
    runId: 'r-ok',
    phase: 'running',
    name: '打招呼.bvh',
  });
});

it('用户取消 unprotected_motors 确认弹窗时中止播放且不重试', async () => {
  vi.stubGlobal('window', { confirm: vi.fn(() => false) });
  const actions = await import('../src/core/playback.ts');
  startPlayback.mockRejectedValueOnce(new BffHttpError(409, '无保护电机', {
    detail: { code: 'unprotected_motors', error: 'm2 无保护', unprotected_motor_ids: [2] },
  }));

  await actions.playAction('wave.json', { loop: false });
  expect(startPlayback).toHaveBeenCalledTimes(1);
  expect(actions.playbackSnapshot().phase).toBe('error');
  expect(actions.playbackSnapshot().error).toContain('限位保护未确认');
});

it('returnToZero 透传精确 jointNames（不扩大为整部位）并提交后端意图', async () => {
  const actions = await import('../src/core/playback.ts');
  returnToZeroPlayback.mockResolvedValueOnce({
    accepted: true,
    run_id: 'rz-1',
    status: { run_id: 'rz-1', phase: 'returning', kind: 'return_to_zero', detail: '回初始位中' },
  });

  await actions.returnToZero({ jointNames: ['neck_yaw', 'neck_pitch'], label: '颈部回中' });
  expect(returnToZeroPlayback).toHaveBeenCalledWith(expect.objectContaining({
    regions: [],
    joint_names: ['neck_yaw', 'neck_pitch'],
    confirm_unprotected: false,
  }));
  expect(actions.playbackSnapshot().phase).toBe('running');
});

it('returnToStandard 调用 /api/playback/return-to-standard 并标注标准姿态', async () => {
  const actions = await import('../src/core/playback.ts');
  returnToStandardPlayback.mockResolvedValueOnce({
    accepted: true,
    run_id: 'rs-1',
    status: { run_id: 'rs-1', phase: 'returning', kind: 'return_to_standard', detail: '回到标准姿态中' },
  });

  await actions.returnToStandard({ regions: new Set(['waist_hips', 'left_leg']) });
  expect(returnToStandardPlayback).toHaveBeenCalledWith(expect.objectContaining({
    regions: ['waist_hips', 'left_leg'],
    joint_names: [],
    confirm_unprotected: false,
  }));
  expect(actions.playbackSnapshot().phase).toBe('running');
  expect(actions.playbackSnapshot().name).toBe('标准姿态');
});

it('stopPlayback 免租约调用 cancelPlayback，拒绝时上报错误，stopAll 同时触发软停', async () => {
  const actions = await import('../src/core/playback.ts');
  actions.ingestPlaybackStatus({
    run_id: 'ext-1', phase: 'playing', action_name: '打招呼.bvh', source: 'http', detail: 'HTTP 播放中',
  });
  expect(actions.playbackSnapshot().source).toBe('http');

  actions.stopPlayback();
  expect(cancelPlayback).toHaveBeenCalledWith({ run_id: '', reason: 'operator_cancel' });

  cancelPlayback.mockResolvedValueOnce({ accepted: false, run_id: 'other', error_code: 'not_found', error_message: '任务不匹配' });
  actions.stopPlayback();
  await Promise.resolve();
  expect(actions.playbackSnapshot().phase).toBe('error');
  expect(actions.playbackSnapshot().error).toContain('任务不匹配');

  expect(actions.stopAll()).toBe(true);
  expect(pub).toHaveBeenCalledWith('stop', {});
});

it('loadSeries 解析 JSON 预览并拒绝非法插值模式', async () => {
  const { loadSeries, computeReturnZeroDurationMs } = await import('../src/core/playback.ts');
  const parsed = loadSeries({
    target_ids: [1],
    interpolation: 'linear',
    points: [{ motor_id: 1, time_from_start_ms: 100, position: 0.2 }],
  });
  expect(parsed.interpolation).toBe('linear');
  expect(parsed.ids).toEqual([1]);
  expect(() => loadSeries({ target_ids: [1], interpolation: 'bad', points: [] })).toThrow();
  expect(computeReturnZeroDurationMs([0.001])).toBe(1000);
  expect(computeReturnZeroDurationMs([1.2])).toBe(3000);
});

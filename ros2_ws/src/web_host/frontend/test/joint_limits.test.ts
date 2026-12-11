import { afterEach, beforeEach, expect, it, vi } from 'vitest';

beforeEach(() => {
  const values = new Map<string, string>();
  vi.stubGlobal('localStorage', {
    getItem: (key: string) => values.get(key) ?? null,
    setItem: (key: string, value: string) => values.set(key, value),
  });
});
afterEach(() => vi.unstubAllGlobals());
const api = await import(/* @vite-ignore */ new URL('../src/core/joint_limits.ts', import.meta.url).href);
const joint = {name: 'elbow', type: 'revolute', lower: -0.17, upper: 0.52};

function state() {
  return {modelJoints: [joint], transmissionStatus: {data: {model:'arm',joint_names:['elbow'],
    joint_limits:{elbow:{lower:-.1,upper:.4}}}}};
}

it('uses host readback and ignores old unconfirmed or corrupt browser drafts', () => {
  localStorage.setItem('web_host.joint_limits.v1.arm', JSON.stringify({elbow:{lower:-9,upper:9}}));
  expect(api.getJointLimits(state(),'arm',joint)).toEqual({lower:-.1,upper:.4,error:''});
  localStorage.setItem('web_host.joint_limits.v1.arm','{bad json');
  expect(api.jointLimitSyncError(state(),'arm','elbow')).toBe('');
  expect(api.getJointLimits({},'arm',joint)).toMatchObject({lower:-.17,upper:.52});
});

it('prepares explicitly widened overrides without saving or changing the effective range', () => {
  const s=state();
  const parameter=api.jointLimitsParameter(s,'arm',{name:'elbow',side:'lower',value:-.5});
  expect(JSON.parse(parameter.value.string_value)).toEqual({model:'arm',
    joint_limits:{elbow:{lower:-.5,upper:.4}}});
  expect(localStorage.getItem('web_host.joint_limits.v1.arm')).toBeNull();
  expect(api.getJointLimits(s,'arm',joint).lower).toBe(-.1);
  s.transmissionStatus.data.joint_limits.elbow.lower=-.5;
  api.saveJointLimits('arm',joint,api.getJointLimits(s,'arm',joint));
  expect(JSON.parse(localStorage.getItem('web_host.joint_limits.v1.arm')!)).toEqual({elbow:{lower:-.5,upper:.4}});
});

it('rejects invalid bounds and unconnected joints before any host submission', () => {
  const s=state();
  for (const value of [NaN,Infinity,.4,.5])
    expect(()=>api.jointLimitsParameter(s,'arm',{name:'elbow',side:'lower',value})).toThrow(/限位/);
  expect(()=>api.jointLimitsParameter(s,'arm',{name:'missing',side:'lower',value:-1})).toThrow(/未接入/);
  expect(()=>api.jointLimitsParameter(s,'other',{name:'elbow',side:'lower',value:-1})).toThrow(/模型/);
  expect(localStorage.getItem('web_host.joint_limits.v1.arm')).toBeNull();
});

it('requires valid host limits for controlled joints and keeps target validation', () => {
  const s=state();
  expect(api.jointTargetLimitError(s,'arm','elbow',.45)).toMatch(/超出/);
  expect(api.jointTargetLimitError(s,'arm','elbow',.3)).toBe('');
  delete (s.transmissionStatus.data as any).joint_limits;
  expect(api.jointLimitSyncError(s,'arm','elbow')).toMatch(/主机.*限位/);
});

it('clamps joint targets to host limits without throwing', () => {
  const s = state();
  expect(api.clampJointTarget(s, 'arm', 'elbow', .6)).toEqual({
    value: .4, clamped: true, lower: -.1, upper: .4, error: '',
  });
  expect(api.clampJointTarget(s, 'arm', 'elbow', -.5)).toEqual({
    value: -.1, clamped: true, lower: -.1, upper: .4, error: '',
  });
  expect(api.clampJointTarget(s, 'arm', 'elbow', .2)).toEqual({
    value: .2, clamped: false, lower: -.1, upper: .4, error: '',
  });
});

it('uses dynamic host bounds, locks zero-width ranges, and reports missing feedback', () => {
  const s = state();
  const runtime = s.transmissionStatus.data as any;
  runtime.dynamic_joint_names = ['elbow'];
  expect(api.getJointLimits(s, 'arm', joint)).toMatchObject({lower: -.1, upper: .4, dynamic: true});
  runtime.joint_limits.elbow = {lower: -.05, upper: .05};
  expect(api.getJointLimits(s, 'arm', joint)).toMatchObject({lower: -.05, upper: .05});
  expect(api.jointTargetLimitError(s, 'arm', 'elbow', .3)).toMatch(/超出/);
  runtime.joint_limits.elbow = {lower: 0, upper: 0};
  expect(api.getJointLimits(s, 'arm', joint)).toMatchObject({lower: 0, upper: 0, error: expect.stringMatching(/锁定/)});
  runtime.joint_limits.elbow = {lower: null, upper: null};
  runtime.joint_limit_error = '缺少新鲜关节反馈';
  expect(api.getJointLimits(s, 'arm', joint).error).toMatch(/新鲜关节反馈/);
});

it('allows editing coupled/dynamic axes using configured_joint_limits without snapshotting other dynamic axes', () => {
  const s = state();
  const runtime = s.transmissionStatus.data as any;
  const wrist = {name: 'wrist', type: 'revolute', lower: -1, upper: 1};
  s.modelJoints.push(wrist);
  runtime.joint_names.push('wrist');
  runtime.joint_limits.wrist = {lower: -.05, upper: .05};
  runtime.configured_joint_limits = {elbow: {lower: -.1, upper: .4}, wrist: {lower: -.8, upper: .8}};
  runtime.dynamic_joint_names = ['wrist'];
  runtime.custom_joint_limit_names = ['wrist'];

  expect(api.isJointLimitCustomized(s, 'arm', 'wrist')).toBe(true);
  expect(api.isJointLimitCustomized(s, 'arm', 'elbow')).toBe(false);
  expect(api.hasAnyCustomJointLimits(s, 'arm')).toBe(true);

  const wristParam = api.jointLimitsParameter(s, 'arm', {name: 'wrist', side: 'lower', value: -.5});
  expect(JSON.parse(wristParam.value.string_value)).toEqual({
    model: 'arm',
    joint_limits: {elbow: {lower: -.1, upper: .4}, wrist: {lower: -.5, upper: .8}},
  });

  const resetWrist = api.resetJointLimitParameter(s, 'arm', 'wrist');
  expect(JSON.parse(resetWrist.value.string_value)).toEqual({
    model: 'arm',
    joint_limits: {elbow: {lower: -.1, upper: .4}},
  });

  const resetAll = api.resetAllJointLimitsParameter(s, 'arm');
  expect(JSON.parse(resetAll.value.string_value)).toEqual({
    model: 'arm',
    joint_limits: {},
  });
});

it('isolates a different coupled group error from this joint', () => {
  const s = state();
  const runtime = s.transmissionStatus.data as any;
  runtime.dynamic_joint_names = ['elbow', 'wrist'];
  runtime.joint_limit_error = 'wrist 两轴组合超出 CAD 可动区域';
  runtime.joint_limit_errors = {wrist: runtime.joint_limit_error};
  expect(api.getJointLimits(s, 'arm', joint).error).toBe('');
  expect(api.jointTargetLimitError(s, 'arm', 'elbow', .2)).toBe('');
});

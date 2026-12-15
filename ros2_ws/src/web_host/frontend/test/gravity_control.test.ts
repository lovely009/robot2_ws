import {afterEach, beforeEach, expect, it, vi} from 'vitest';

const mocks = vi.hoisted(() => ({start:vi.fn(), stop:vi.fn(), setGain:vi.fn(), generation:vi.fn(), pub:vi.fn(), callService:vi.fn()}));
vi.mock('../src/core/agent.ts', () => ({startGravityFeedforward:mocks.start, stopGravityFeedforward:mocks.stop, setGravityFeedforwardGain:mocks.setGain}));
vi.mock('../src/core/ros.ts', () => ({getConnectionGeneration:mocks.generation, pub:mocks.pub, callService:mocks.callService}));

beforeEach(() => {
  vi.resetModules(); vi.useFakeTimers(); vi.setSystemTime(10000); vi.clearAllMocks();
  vi.stubGlobal('location', {search:''});
  vi.stubGlobal('localStorage', {getItem:()=>null, setItem:()=>{}});
  mocks.generation.mockReturnValue(1);
});
afterEach(() => {vi.useRealTimers(); vi.unstubAllGlobals();});

async function fixture() {
  const data = await import('../src/core/store.ts');
  const api = await import('../src/core/gravity_control.ts');
  const s = data.store, model = data.MODEL;
  s.conn.connected = true; s.runtimeMode = 'bench';
  s.modelTransmissions = {model,groups:[{name:'arm',joints:['joint'],motors:[{id:1}]}]};
  s.transmissionStatus = {last:10000,data:{model,joint_names:['joint'],trajectory_enabled:true}};
  s.commandStatus = {last:10000,data:{model,joint_names:['joint'],mode:'stopped',
    gravity_enabled:false,effort_gain:1,active_controllers:[],feedback_fresh:true,controllers_ready:true,
    output_topic:'/motor/command',trajectory_output_topic:'/host_control/trajectory_controller/follow_joint_trajectory'}};
  s.bench.gravity_feedforward = {fresh:true,pending:null,error:'',config:{model,effort_gain:1}};
  s.bench.gravity_feedforward_last=10000;
  mocks.start.mockImplementation(async () => {s.bench.gravity_feedforward.pending='start';});
  mocks.stop.mockImplementation(async () => {s.bench.gravity_feedforward.pending='stop';});
  const confirm = (enabled:boolean) => {
    s.commandStatus.last=Date.now();s.commandStatus.data.gravity_enabled=enabled;
    s.commandStatus.data.effort_gain=enabled?1:0;
    s.bench.gravity_feedforward.pending=null;
    s.bench.gravity_feedforward_last=Date.now();
  };
  return {data,s,model,api,confirm};
}

it('distinguishes configured, active, zero_gravity, unknown and incomplete model feedback', async () => {
  const {s,model,api} = await fixture();
  expect(api.describeGravityControl(s,model)).toMatchObject({enabled:false,active:false,mode:'off',blocked:'',canReleaseHold:false});
  s.commandStatus.data.mode='follow';
  s.commandStatus.data.active_controllers=['follow_controller'];
  expect(api.describeGravityControl(s,model)).toMatchObject({enabled:false,active:false,mode:'off',canReleaseHold:false});
  s.commandStatus.data.mode='stopped';
  s.commandStatus.data.active_controllers=[];
  s.commandStatus.data.gravity_enabled=true;
  expect(api.describeGravityControl(s,model)).toMatchObject({enabled:true,active:false,mode:'waiting',canReleaseHold:false});
  s.commandStatus.data.mode='gravity';
  s.commandStatus.data.active_controllers=['gravity_controller'];
  expect(api.describeGravityControl(s,model)).toMatchObject({enabled:true,active:true,mode:'zero_gravity',canReleaseHold:false});
  for (const mode of ['follow','trajectory']) {
    s.commandStatus.data.mode=mode;
    s.commandStatus.data.active_controllers=[mode+'_controller','gravity_controller'];
    expect(api.describeGravityControl(s,model)).toMatchObject({active:true,mode:'feedforward',canReleaseHold:true});
    s.commandStatus.data.active_controllers=[mode+'_controller'];
    expect(api.describeGravityControl(s,model)).toMatchObject({active:false,mode:'waiting',canReleaseHold:true});
  }
  s.controlStates.seen = true;
  s.controlStates.valid = true;
  s.controlStates.at = 10000;
  expect(api.describeGravityControl(s,model).blocked).toContain('整机使能');
  s.controlStates.seen = false;
  expect(api.describeGravityControl(s,model,12501).enabled).toBeNull();
  s.bench.gravity_feedforward.pending='start';
  expect(api.describeGravityControl(s,model,12501).pending).toBe(false);
  expect(api.describeGravityControl(s,'other').enabled).toBeNull();
  s.modelTransmissions.groups.push({name:'missing',joints:['missing'],motors:[{id:2}]});
  expect(api.describeGravityControl(s,model).blocked).toContain('全部关节');
  s.conn.connected=false;
  expect(api.describeGravityControl(s,model).enabled).toBeNull();

  mocks.pub.mockReturnValue(true);
  expect(api.releaseHold()).toBe(true);
  expect(mocks.pub).toHaveBeenCalledWith('trajectory', {
    header: { frame_id: api.RELEASE_HOLD_FRAME_ID },
    joint_names: [],
    points: [],
  });
});
it('topology-only mappings cannot start gravity compensation', async () => {
  const {s,model,api} = await fixture();
  Object.assign(s.modelTransmissions,{hardware_ready:false,hardware_block_reason:'传动参数待标定'});
  expect(api.describeGravityControl(s,model).blocked).toContain('待标定');
  await expect(api.setGravityEnabled(true)).rejects.toThrow('待标定');
  expect(mocks.start).not.toHaveBeenCalled();
});

it('only explicit changes write parameters and acceptance alone is not success', async () => {
  const {s,model,api,confirm} = await fixture();
  api.describeGravityControl(s,model);
  expect(mocks.start).not.toHaveBeenCalled();
  let done=false;
  const pending=api.setGravityEnabled(true).then(()=>{done=true;});
  await vi.advanceTimersByTimeAsync(100);
  expect(mocks.start).toHaveBeenCalledExactlyOnceWith({model,joint_map:'',effort_gain:1});
  expect(done).toBe(false);
  s.commandStatus.last=Date.now();s.commandStatus.data.gravity_enabled=true;
  await vi.advanceTimersByTimeAsync(100);
  expect(done).toBe(false);
  confirm(true);await vi.advanceTimersByTimeAsync(50);await pending;
  const stopping=api.setGravityEnabled(false);
  await vi.advanceTimersByTimeAsync(100);
  expect(mocks.stop).toHaveBeenCalledTimes(1);
  confirm(false);await vi.advanceTimersByTimeAsync(50);await stopping;
});

it.each(['stale','model','subset','readonly','not_ready'])('rejects unsafe enable before calling services: %s', async kind => {
  const {s,api} = await fixture();
  if(kind==='stale') s.commandStatus.last=1;
  if(kind==='model') s.commandStatus.data.model='other';
  if(kind==='subset') s.modelTransmissions.groups.push({name:'missing',joints:['missing'],motors:[{id:2}]});
  if(kind==='readonly') s.runtimeMode='readonly';
  if(kind==='not_ready') s.commandStatus.data.controllers_ready=false;
  await expect(api.setGravityEnabled(true)).rejects.toThrow();
  expect(mocks.start).not.toHaveBeenCalled();
});

it.each(['rejection','timeout','disconnect','model','identity'])('never retries or confirms an interrupted request: %s', async kind => {
  const {s,api,confirm} = await fixture();
  const result=api.setGravityEnabled(true).catch(error=>error.message);
  await vi.advanceTimersByTimeAsync(100);
  if(kind==='rejection') s.bench.gravity_feedforward.error='controller refused';
  if(kind==='disconnect') {s.conn.connected=false;mocks.generation.mockReturnValue(2);}
  if(kind==='model') s.commandStatus.data.model='other';
  if(kind==='identity') s.commandStatus.data.joint_names=['other'];
  await vi.advanceTimersByTimeAsync(4100);
  expect(await result).toContain(kind==='rejection' ? 'controller refused'
    : kind==='timeout' ? '超时' : '控制会话已更换');
  confirm(true);await vi.advanceTimersByTimeAsync(100);
  expect(mocks.start).toHaveBeenCalledTimes(1);
});

it('allows valid partial gravity compensation when host confirms gravity_model_error is empty', async () => {
  const {s,model,api,confirm} = await fixture();
  s.modelTransmissions.groups.push({name:'other_limb',joints:['other_joint'],motors:[{id:2}]});
  s.commandStatus.data.gravity_model_error = '';
  s.controlStates.seen = true;
  s.controlStates.valid = true;
  s.controlStates.at = 10000;
  s.controlStates.byId.set(1, {
    motor_id: 1, online: true, policy_enabled: true, motion_enabled: true,
    control_lifecycle: 3, execution_state: 1, unified_fault_code: 0, vendor_fault_code: 0,
    policy_generation: 1, last_failure_reason: 0, device_protect_known: false,
    device_protect_enabled: false, device_direction_known: false, device_direction: 0,
  });

  const view = api.describeGravityControl(s, model);
  expect(view).toMatchObject({blocked: '', partial: true, controlledCount: 1, totalCount: 2});

  const pending = api.setGravityEnabled(true);
  await vi.advanceTimersByTimeAsync(100);
  expect(mocks.start).toHaveBeenCalledExactlyOnceWith({model, joint_map: '', effort_gain: 1});
  confirm(true);
  await vi.advanceTimersByTimeAsync(50);
  await pending;
});

it('blocks partial gravity compensation with host gravity_model_error when subtree is incomplete', async () => {
  const {s,model,api} = await fixture();
  s.modelTransmissions.groups.push({name:'other_limb',joints:['other_joint'],motors:[{id:2}]});
  s.commandStatus.data.gravity_model_error = '局部重力补偿缺少下游关节：left_wrist_pitch';

  const view = api.describeGravityControl(s, model);
  expect(view.blocked).toBe('局部重力补偿缺少下游关节：left_wrist_pitch');
  await expect(api.setGravityEnabled(true)).rejects.toThrow('left_wrist_pitch');
  expect(mocks.start).not.toHaveBeenCalled();
});

it('surfaces eligible count and skippedJoints when some controlled joints are skipped', async () => {
  const {s, model, api} = await fixture();
  s.modelTransmissions.groups.push({name:'other_limb',joints:['skipped_joint'],motors:[{id:2}]});
  s.transmissionStatus.data.joint_names = ['joint', 'skipped_joint'];
  s.commandStatus.data.joint_names = ['joint', 'skipped_joint'];
  s.commandStatus.data.gravity_model_error = '';
  s.commandStatus.data.gravity_eligible_joints = ['joint'];
  s.commandStatus.data.gravity_skipped_joints = ['skipped_joint'];

  const view = api.describeGravityControl(s, model);
  expect(view).toMatchObject({
    blocked: '',
    partial: true,
    controlledCount: 1,
    totalCount: 2,
    skippedJoints: ['skipped_joint'],
  });
});

it('describes L1 collision control states (off, armed, active, unavailable, stale, readonly)', async () => {
  const {s, model, api} = await fixture();
  expect(api.describeCollisionControl(s, model)).toMatchObject({
    enabled: null, active: false, available: false, mode: 'off', canDisable: false,
  });

  s.commandStatus.data.collision_enabled = false;
  s.commandStatus.data.collision_available = true;
  expect(api.describeCollisionControl(s, model)).toMatchObject({
    enabled: false, active: false, available: true, mode: 'off', blocked: '', canDisable: true,
  });

  s.commandStatus.data.collision_enabled = true;
  expect(api.describeCollisionControl(s, model)).toMatchObject({
    enabled: true, active: false, available: true, mode: 'armed', blocked: '', canDisable: true,
  });

  s.commandStatus.data.active_controllers = ['follow_controller', 'gravity_controller'];
  expect(api.describeCollisionControl(s, model)).toMatchObject({
    enabled: true, active: true, available: true, mode: 'active', blocked: '', canDisable: true,
  });

  s.commandStatus.data.collision_available = false;
  expect(api.describeCollisionControl(s, model)).toMatchObject({
    enabled: true, available: false, blocked: '当前模型未配置自碰撞几何体', canDisable: true,
  });

  s.runtimeMode = 'readonly';
  expect(api.describeCollisionControl(s, model)).toMatchObject({
    blocked: '当前页面只读', canDisable: false,
  });
  s.runtimeMode = 'bench';

  expect(api.describeCollisionControl(s, model, 12501).enabled).toBeNull();
  expect(api.describeCollisionControl(s, 'other').enabled).toBeNull();
});

it('toggles L1 collision_enabled via gravity_controller set_parameters_atomically and waits for status confirmation', async () => {
  const {s, model, api} = await fixture();
  s.commandStatus.data.collision_enabled = false;
  s.commandStatus.data.collision_available = true;
  mocks.callService.mockResolvedValue({result: {successful: true, reason: ''}});

  let done = false;
  const enabling = api.setCollisionEnabled(true).then(() => { done = true; });
  await vi.advanceTimersByTimeAsync(100);
  expect(mocks.callService).toHaveBeenCalledExactlyOnceWith(
    '/host_control/gravity_controller/set_parameters_atomically',
    'rcl_interfaces/srv/SetParametersAtomically',
    {parameters: [{name: 'collision_enabled', value: {type: 1, bool_value: true}}]},
  );
  expect(done).toBe(false);

  s.commandStatus.last = Date.now();
  s.commandStatus.data.collision_enabled = true;
  await vi.advanceTimersByTimeAsync(50);
  await enabling;
  expect(done).toBe(true);

  const disabling = api.setCollisionEnabled(false);
  await vi.advanceTimersByTimeAsync(100);
  expect(mocks.callService).toHaveBeenLastCalledWith(
    '/host_control/gravity_controller/set_parameters_atomically',
    'rcl_interfaces/srv/SetParametersAtomically',
    {parameters: [{name: 'collision_enabled', value: {type: 1, bool_value: false}}]},
  );
  s.commandStatus.last = Date.now();
  s.commandStatus.data.collision_enabled = false;
  await vi.advanceTimersByTimeAsync(50);
  await disabling;
});

it.each(['unavailable', 'readonly', 'not_ready', 'rejected', 'timeout', 'disconnect'])(
  'rejects invalid or failed L1 collision toggle: %s',
  async kind => {
    const {s, api} = await fixture();
    s.commandStatus.data.collision_enabled = false;
    s.commandStatus.data.collision_available = true;
    mocks.callService.mockResolvedValue({
      result: {successful: kind !== 'rejected', reason: kind === 'rejected' ? 'collision_urdf_file is not configured' : ''},
    });
    if (kind === 'unavailable') s.commandStatus.data.collision_available = false;
    if (kind === 'readonly') s.runtimeMode = 'readonly';
    if (kind === 'not_ready') s.commandStatus.data.controllers_ready = false;

    const promise = api.setCollisionEnabled(true).catch(err => err.message);
    if (kind === 'disconnect') {
      await vi.advanceTimersByTimeAsync(100);
      s.conn.connected = false;
      mocks.generation.mockReturnValue(2);
    }
    await vi.advanceTimersByTimeAsync(4100);
    const msg = await promise;
    if (kind === 'unavailable') expect(msg).toContain('未配置自碰撞几何体');
    else if (kind === 'readonly') expect(msg).toContain('只读');
    else if (kind === 'not_ready') expect(msg).toContain('未就绪');
    else if (kind === 'rejected') expect(msg).toContain('collision_urdf_file');
    else if (kind === 'timeout') expect(msg).toContain('超时');
    else expect(msg).toContain('控制会话已更换');
  },
);

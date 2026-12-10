import { afterEach, beforeEach, expect, it, vi } from 'vitest';

const { pub, submitPolicy, connection } = vi.hoisted(() => ({pub: vi.fn((..._args:any[]) => true),
  submitPolicy:vi.fn(),
  connection:{generation:1,connected:true}}));
vi.mock('../src/core/ros.ts', () => ({
  pub,
  publishTrajectory: async (message: any) => pub('trajectory', message),
  isConnected: () => connection.connected,
  getConnectionGeneration: () => connection.generation,
  submitPolicy,
}));
beforeEach(() => {
  connection.generation=1;connection.connected=true;
  vi.resetModules(); pub.mockReset(); pub.mockReturnValue(true);
  submitPolicy.mockReset();submitPolicy.mockResolvedValue({accepted:true,session_id:12,intent_id:'host:1',request_id:7,policy_generation:1});vi.useFakeTimers(); vi.setSystemTime(10000);
  vi.stubGlobal('location', {search: ''});
  vi.stubGlobal('localStorage', {getItem: () => null});
  vi.stubGlobal('document', {getElementById: () => null});
  vi.stubGlobal('window', {confirm: () => true});
});
afterEach(() => {vi.useRealTimers();vi.unstubAllGlobals();});

async function fixture() {
  const data = await import('../src/core/store.ts');
  const {store, MODEL} = data;
  store.conn.connected = true;
  store.controlStates.sourceTimeNs=9000000000;
  store.modelTransmissions = {model: MODEL, groups: [
    {name:'direct',motors:[{id:1}],joints:['elbow'],direct_mapping:true}],error:''};
  store.transmissionStatus={last:Date.now(),data:{model:MODEL,joint_names:['elbow'],trajectory_enabled:true}};
  data.applyCommandStatus({model:MODEL,joint_names:['elbow'],mode:'trajectory',
    output_topic:'/motor/command',
    feedback_fresh:true,controllers_ready:true,active_controllers:[],trajectory_output_topic:'/host_control/trajectory_controller/follow_joint_trajectory',
    gravity_enabled:false,effort_gain:1});
  store.motors.set(1,{status:{online:true,lifecycle:4},motion:{position:.1}});
  const action = {target_ids:[1],points:Array.from({length:700},(_,i) =>
    ({motor_id:1,time_from_start_ms:i*10,position:.1+i*.0001}))};
  vi.stubGlobal('fetch', async () => ({ok:true,json:async () => action}));
  return {data, store, actions:await import('../src/core/playback.ts'),
    command:await import('../src/core/playback.ts')};
}

async function bvhFixture() {
  const context = await fixture();
  const { store, data } = context;
  store.modelTransmissions.groups = [{
    name: 'wrist', motors: [{id: 1}, {id: 2}], joints: ['yaw', 'pitch'],
  }];
  store.transmissionStatus.data.joint_names = ['yaw', 'pitch'];
  store.modelJoints = ['yaw', 'pitch'].map(name => ({name, lower: -1, upper: 1}));
  store.transmissionStatus.data.joint_limits = {
    yaw: {lower: -1, upper: 1}, pitch: {lower: -1, upper: 1},
  };
  store.transmissionStatus.data.joint_velocity_limits = {yaw: 2, pitch: 2};
  store.commandStatus.data.joint_names = ['yaw', 'pitch'];
  store.commandStatus.data.joint_trajectory_ids = true;
  store.motors.set(2, {status: {online: true, lifecycle: 4}});
  vi.stubGlobal('sessionStorage', {getItem: () => null});
  const requests: string[] = [];
  vi.stubGlobal('fetch', async (path: string) => {
    requests.push(path);
    if (path.endsWith('.urdf')) return {ok: true, text: async () => '<robot/>'};
    if (path === '/api/motion/jobs') return {ok: true, json: async () => ({id: 'converted', state: 'done'})};
    return {ok: true, json: async () => ({joint_names: ['pitch', 'yaw'],
      positions: [[.1, .2], [.11, .21], [.12, .22]], frame_time: .1})};
  });
  return {...context, requests, model: data.MODEL};
}

it('BVH 按三次曲线段内峰值延长时间，保留全部位置帧和连续切矢', async () => {
  const {store, model} = await bvhFixture();
  const {buildBvhPlan} = await import('../src/core/bvh_playback.ts');
  store.transmissionStatus.data.joint_velocity_limits = {yaw: 3.14, pitch: 2};
  const motion = {joint_names: ['yaw', 'pitch'], positions: [
    [0, 0], [.12, .01], [.24, .02], [.12, .02],
  ], frame_time: .042};
  const plan = buildBvhPlan(motion, store, model, 2500);
  expect(plan.points.map(point => point.positions)).toEqual(motion.positions);
  expect(plan.points[0].time_from_start).toEqual({sec: 2, nanosec: 500000000});
  expect(plan.timeScale).toBeGreaterThan(1);
  expect(plan.points[1].velocities[0]).toBeGreaterThan(0);
  expect(plan.points[2].velocities[0]).toBe(0);
  const seconds = (point: any) => point.time_from_start.sec + point.time_from_start.nanosec / 1e9;
  for (let i = 1; i < plan.points.length; i++) {
    const before = plan.points[i - 1], after = plan.points[i];
    const dt = seconds(after) - seconds(before);
    expect(dt).toBeCloseTo(.042 * plan.timeScale, 8);
    for (let joint = 0; joint < 2; joint++) {
      const p = before.positions[joint], q = after.positions[joint];
      const a = 2*p - 2*q + dt*(before.velocities[joint] + after.velocities[joint]);
      const b = -3*p + 3*q - dt*(2*before.velocities[joint] + after.velocities[joint]);
      const c = dt*before.velocities[joint];
      const limit = joint === 0 ? 3.14 : 2;
      for (let sample = 0; sample <= 500; sample++) {
        const s = sample / 500;
        expect(Math.abs((3*a*s*s + 2*b*s + c) / dt)).toBeLessThanOrEqual(limit + 1e-7);
        expect(((a*s+b)*s+c)*s+p).toBeGreaterThanOrEqual(Math.min(p,q) - 1e-9);
        expect(((a*s+b)*s+c)*s+p).toBeLessThanOrEqual(Math.max(p,q) + 1e-9);
      }
    }
  }
  expect(plan.durationMs).toBe(Math.floor(seconds(plan.points.at(-1)) * 1000));
});

it.each([undefined, {yaw: 0, pitch: 2}, {yaw: NaN, pitch: 2}])(
  'BVH 缺少有效主机速度回读时在使能前提示更新主机', async limits => {
    const {store, actions} = await bvhFixture();
    store.transmissionStatus.data.joint_velocity_limits = limits;
    await actions.playAction('wrist.bvh', {loop: false});
    expect(actions.playbackSnapshot().error).toContain('速度限位');
    expect(submitPolicy).not.toHaveBeenCalled();
    expect(pub).not.toHaveBeenCalled();
  });

it('BVH 播放向主机提交全帧关节轨迹并等待相同编号的 JTC 结果', async () => {
  const {store, actions, requests} = await bvhFixture();
  const running = actions.playAction('wrist.bvh', {loop: false});
  await vi.advanceTimersByTimeAsync(900);
  const sent = pub.mock.calls.find(([key, msg]) => key === 'trajectory' && msg.points?.length > 0)?.[1];
  expect(sent).toBeDefined();
  expect(sent.joint_names).toEqual(['yaw', 'pitch']);
  expect(sent.points.map((point: any) => point.positions)).toEqual([[.2, .1], [.21, .11], [.22, .12]]);
  expect(sent.points[2].time_from_start).toEqual({sec: 2, nanosec: 700000000});
  expect(requests.at(-1)).toBe('/api/motion/jobs/converted/trajectory');
  expect(requests.some(path => path.endsWith('preview.json'))).toBe(false);
  const id = Number(sent.header.frame_id.split('/')[1]);
  store.traj.state = {trajectory_id: id + 1, active: false, completed: true, elapsed_ms: 2700};
  await vi.advanceTimersByTimeAsync(50);
  store.traj.state = {trajectory_id: id, active: false, completed: true, elapsed_ms: 2700};
  await vi.advanceTimersByTimeAsync(50);
  await running;
});

it('BVH 转换中取消后即使转换完成也不再使能或发送动作', async () => {
  const {actions} = await bvhFixture();
  let complete: (value: any) => void = () => {};
  vi.stubGlobal('fetch', (path: string) => path.endsWith('.urdf')
    ? Promise.resolve({ok: true, text: async () => '<robot/>'})
    : new Promise(resolve => {complete = resolve;}));
  const running = actions.playAction('wrist.bvh', {loop: false});
  await vi.advanceTimersByTimeAsync(1);
  actions.stopPlayback();
  complete({ok: true, json: async () => ({id: 'converted', state: 'done'})});
  await running;
  expect(submitPolicy).not.toHaveBeenCalled();
  expect(pub.mock.calls.some(([key, msg]) => key === 'trajectory' && msg.points?.length > 0)).toBe(false);
});

it('BVH 只在 JTC 成功后循环，失败终态取消并结束', async () => {
  const {store, actions} = await bvhFixture();
  const running = actions.playAction('wrist.bvh', {loop: true});
  await vi.advanceTimersByTimeAsync(900);
  const sent = () => pub.mock.calls.filter(([key, msg]) => key === 'trajectory' && msg.points?.length > 0).map(([, msg]) => msg);
  const firstId = Number(sent()[0].header.frame_id.split('/')[1]);
  store.traj.state = {trajectory_id: firstId, active: false, completed: true, elapsed_ms: 2700};
  await vi.advanceTimersByTimeAsync(50);
  expect(sent()).toHaveLength(2);
  const secondId = Number(sent()[1].header.frame_id.split('/')[1]);
  expect(secondId).not.toBe(firstId);
  store.traj.state = {trajectory_id: secondId, active: false, completed: false, elapsed_ms: 100};
  await vi.advanceTimersByTimeAsync(50);
  await running;
  expect(sent()).toHaveLength(2);
  expect(pub.mock.calls.at(-1)).toEqual(['trajectory', expect.objectContaining({joint_names: [], points: []})]);
});

it('BVH 播放与回初始位在电机未使能时拒绝并提示先在关节栏使能，绝不自动调用 submitPolicy', async () => {
  const {store, actions} = await bvhFixture();
  store.controlStates = {seen: true, valid: true, at: Date.now(), sourceTimeNs: 9000000000,
    session: 12, sequence: 1, byId: new Map([1, 2].map(motor_id => [motor_id, {
      motor_id, online: true, control_lifecycle: 2, policy_enabled: false,
      state_age_ms: 0, unified_fault_code: 0, policy_generation: 0,
    }]))};
  await actions.playAction('wrist.bvh', {loop: false});
  expect(submitPolicy).not.toHaveBeenCalled();
  expect(pub).not.toHaveBeenCalled();
  expect(actions.playbackSnapshot().phase).toBe('error');
  expect(actions.playbackSnapshot().error).toContain('请先在「关节」栏使能电机');

  await actions.returnToZero();
  expect(submitPolicy).not.toHaveBeenCalled();
  expect(pub).not.toHaveBeenCalled();
  expect(actions.playbackSnapshot().phase).toBe('error');
  expect(actions.playbackSnapshot().error).toContain('请先在「关节」栏使能电机');

  // 电机已在关节栏使能后，直接下发轨迹且不调用 submitPolicy
  const feedback = setInterval(() => { store.controlStates.at = Date.now(); }, 100);
  try {
    for (const state of store.controlStates.byId.values()) {
      Object.assign(state, {control_lifecycle: 3, policy_enabled: true, policy_generation: 1});
    }
    const running = actions.playAction('wrist.bvh', {loop: false});
    await vi.advanceTimersByTimeAsync(900);
    expect(submitPolicy).not.toHaveBeenCalled();
    const sent = pub.mock.calls.find(([key, msg]) => key === 'trajectory' && msg.points?.length > 0)![1];
    expect(sent).toBeDefined();
    store.traj.state = {trajectory_id: Number(sent.header.frame_id.split('/')[1]),
      active: false, completed: true, elapsed_ms: 2700};
    await vi.advanceTimersByTimeAsync(50);
    await running;
    expect(actions.playbackSnapshot().phase).toBe('done');
  } finally {
    clearInterval(feedback);
  }
});

it.each(['missing', 'nonfinite', 'mapping', 'uncalibrated'])(
  'BVH 在 %s 情况下拒绝使能和轨迹下发', async reason => {
    const {store, actions} = await bvhFixture();
    if (reason === 'uncalibrated') {
      store.modelTransmissions.hardware_ready = false;
    } else {
      vi.stubGlobal('fetch', async (path: string) => {
        if (path.endsWith('.urdf')) return {ok: true, text: async () => '<robot/>'};
        if (path === '/api/motion/jobs') return {ok: true, json: async () =>
          ({id: 'converted', state: reason === 'mapping' ? 'mapping' : 'done'})};
        return {ok: true, json: async () => ({
          joint_names: reason === 'missing' ? ['yaw'] : ['yaw', 'pitch'],
          positions: reason === 'missing' ? [[0]] : [[NaN, 0]], frame_time: .1,
        })};
      });
    }
    await actions.playAction('wrist.bvh', {loop: false});
    expect(submitPolicy).not.toHaveBeenCalled();
    expect(pub).not.toHaveBeenCalled();
  });

async function policyFixture() {
  const context = await fixture();
  const {store}=context;
  store.controlStates={seen:true,valid:true,at:Date.now(),sourceTimeNs:9000000000,session:12,sequence:1,
    byId:new Map([[1,{motor_id:1,online:true,control_lifecycle:2,execution_state:1,
      policy_enabled:false,motion_enabled:false,state_age_ms:0,unified_fault_code:0,
      vendor_fault_code:0,last_failure_reason:0,policy_generation:0}]])};
  const sent=()=>pub.mock.calls.filter(([key,msg])=>key==='trajectory' && msg.points?.length>0);
  const text=()=>context.actions.playbackSnapshot().error;
  const confirm=(changes={})=>{
    store.controlStates.at=Date.now();
    Object.assign(store.controlStates.byId.get(1),{control_lifecycle:3,policy_enabled:true,
      policy_generation:1,...changes});
  };
  return {...context,sent,text,confirm};
}

it.each(['pending','failed'])('动作播放不能绕过本页%s策略意图',async phase=>{
  const {store,actions,sent,text,confirm}=await policyFixture();
  confirm(phase==='pending'?{policy_generation:0}:{});
  const {describeMotorState}=await import('../src/core/motor_state.ts');
  store.policy.set(1,{enabled:true,intent:{ids:[1],enabled:true,confirmed:false,
    error:phase==='failed'?'之前策略已失败':'',ticket:{session_id:12,intent_id:'host:1',request_id:7,policy_generation:1}}});
  const feedback=setInterval(()=>{store.controlStates.at=Date.now()},20);
  try {
    const running=actions.playAction('long.json',{loop:false});
    await vi.advanceTimersByTimeAsync(1000);await running;
    expect(describeMotorState(store,1).canCommand).toBe(true);
    expect(sent()).toHaveLength(0);
    expect(submitPolicy).not.toHaveBeenCalled();
    expect(text()).toContain(phase==='failed'?'之前策略已失败':'本次使能/失能尚未确认');
  } finally {clearInterval(feedback);}
});

it('uploads one continuous timeline including the approach as a single JointTrajectory', async () => {
  const {store,actions} = await fixture();
  const running=actions.playAction('long.json',{loop:false});
  await vi.advanceTimersByTimeAsync(1000);
  const sent=pub.mock.calls.filter(([key,msg])=>key==='trajectory' && msg.points?.length>0).map(([,msg])=>msg);
  expect(sent).toHaveLength(1);
  const first=sent[0], points=first.points;
  const tid=Number(first.header.frame_id.split('/')[1]);
  expect(first.joint_names).toEqual(['elbow']);
  expect(points).toHaveLength(700);
  expect(points[0]).toMatchObject({time_from_start:{sec:2,nanosec:500000000},positions:[.1],velocities:[0]});
  expect(points.at(-1)).toMatchObject({time_from_start:{sec:9,nanosec:490000000},positions:[.1699]});
  // The approach and packet boundaries remain interior points, not extra final-goal checks.
  store.traj.state={trajectory_id:tid,active:true,completed:false,elapsed_ms:2500};
  await vi.advanceTimersByTimeAsync(100);
  expect(pub.mock.calls.filter(([key,msg])=>key==='trajectory' && msg.points?.length>0)).toHaveLength(1);
  store.traj.state={trajectory_id:tid,active:false,completed:true,elapsed_ms:9490};
  await vi.advanceTimersByTimeAsync(50);await running;
});

it('loops only after success of the entire trajectory and never after final failure',async()=>{
  const {store,actions}=await fixture();
  const running=actions.playAction('long.json',{loop:true});
  await vi.advanceTimersByTimeAsync(1000);
  const sent=()=>pub.mock.calls.filter(([key,msg])=>key==='trajectory' && msg.points?.length>0).map(([,msg])=>msg);
  expect(sent()).toHaveLength(1);
  const firstId=Number(sent()[0].header.frame_id.split('/')[1]);
  store.traj.state={trajectory_id:firstId,active:false,completed:true,elapsed_ms:9490};
  await vi.advanceTimersByTimeAsync(50);
  expect(sent()).toHaveLength(2);
  const secondId=Number(sent()[1].header.frame_id.split('/')[1]);
  expect(secondId).not.toBe(firstId);
  store.traj.state={trajectory_id:secondId,active:false,completed:false,elapsed_ms:9490};
  await vi.advanceTimersByTimeAsync(50);await running;
  expect(sent()).toHaveLength(2);
});

it('rejects oversized plans before enabling motors or sending any segment',async()=>{
  const {actions}=await fixture();
  vi.stubGlobal('fetch',async()=>({ok:true,json:async()=>({target_ids:[1],points:Array.from({length:8193},(_,i)=>
    ({motor_id:1,time_from_start_ms:i*10,position:.1}))})}));
  await actions.playAction('oversized.json',{loop:false});
  expect(pub).not.toHaveBeenCalled();
});

it.each(['spline',null,false])('rejects unknown interpolation %s before enabling or publishing',async interpolation=>{
  const {actions}=await fixture();
  const action={interpolation,target_ids:[1],points:[{motor_id:1,time_from_start_ms:0,position:.1}]};
  vi.stubGlobal('fetch',async()=>({ok:true,json:async()=>action}));
  expect(()=>actions.loadSeries(action)).toThrow(/插值/);
  await actions.playAction('unknown.json',{loop:false});
  expect(pub).not.toHaveBeenCalled();
});

it('cancels trajectory when publish returns false',async()=>{
  const {actions}=await fixture();
  pub.mockImplementation((key:any,msg:any)=>!(key==='trajectory' && msg.points?.length>0));
  const running=actions.playAction('long.json',{loop:false});
  await vi.advanceTimersByTimeAsync(1000);await running;
  expect(pub.mock.calls.filter(([key,msg])=>key==='trajectory' && msg.points?.length>0)).toHaveLength(1);
  expect(pub.mock.calls.at(-1)).toEqual(['trajectory',expect.objectContaining({joint_names:[],points:[]})]);
});

it('首段发布前校验失败不追加取消，避免撤销其他客户端轨迹',async()=>{
  const {store,actions}=await fixture();
  const running=actions.playAction('long.json',{loop:false});
  await vi.advanceTimersByTimeAsync(700);
  store.controlStates.sourceTimeNs=0;
  await vi.advanceTimersByTimeAsync(300);await running;
  expect(pub.mock.calls).toHaveLength(1);
  expect(pub.mock.calls[0]).toEqual(['trajectory',expect.objectContaining({joint_names:[],points:[]})]);
});

it.each(['monotone','linear'])('结果回执超时后撤销已提交的 %s 轨迹，不发送全部软停',async interpolation=>{
  const {store,actions}=await fixture();
  vi.stubGlobal('fetch',async()=>({ok:true,json:async()=>({interpolation,target_ids:[1],
    points:[{motor_id:1,time_from_start_ms:0,position:.1}]})}));
  const running=actions.playAction('short.json',{loop:true});
  await vi.advanceTimersByTimeAsync(1000);
  const sent=pub.mock.calls.find(([key,msg])=>key==='trajectory' && msg.points?.length>0)![1];
  const expectedPrefix=interpolation==='linear'?'workbench-trajectory-linear/':'workbench-trajectory/';
  expect(sent.header.frame_id.startsWith(expectedPrefix)).toBe(true);
  const tid=Number(sent.header.frame_id.split('/')[1]);
  store.traj.state={trajectory_id:tid,active:true,completed:false,elapsed_ms:2500};
  const heartbeat=setInterval(()=>{
    store.commandStatus.last=store.transmissionStatus.last=Date.now();
  },100);
  try {await vi.advanceTimersByTimeAsync(6000);await running;}
  finally {clearInterval(heartbeat);}
  expect(pub.mock.calls.filter(([,msg])=>msg.points?.length>0)).toHaveLength(1);
  expect(pub.mock.calls.at(-1)).toEqual(['trajectory',expect.objectContaining({joint_names:[],points:[]})]);
  expect(pub.mock.calls.filter(([key,msg])=>key==='trajectory' && msg.points?.length===0)).toHaveLength(2);
  expect(pub.mock.calls.some(([key])=>key==='stop')).toBe(false);
});

it.each(['rejected','throws'])('异常撤销发送失败（%s）仍结束播放并显示原始错误',async failure=>{
  const {actions,text,confirm}=await policyFixture();
  confirm();
  pub.mockImplementation((key:any,msg:any)=>{
    if(key==='trajectory' && msg.points?.length>0) throw new Error('轨迹传输异常');
    if(pub.mock.calls.some(([,message])=>message.points?.length>0)) {
      if(failure==='throws') throw new Error('取消传输异常');
      return false;
    }
    return true;
  });
  const running=actions.playAction('long.json',{loop:false});
  await vi.advanceTimersByTimeAsync(700);confirm();
  await vi.advanceTimersByTimeAsync(300);
  await expect(running).resolves.toBeUndefined();
  expect(pub.mock.calls.at(-1)).toEqual(['trajectory',expect.objectContaining({joint_names:[],points:[]})]);
  expect(text()).toContain('轨迹传输异常');
  expect(text()).toContain('取消未发送');
});

it('异常路径取消会等待异步 publishTrajectory 完成后再结束并报告失败',async()=>{
  const {actions,text,confirm}=await policyFixture();
  confirm();
  let resolveCancel!: (ok: boolean) => void;
  const ros=await import('../src/core/ros.ts');
  const spy=vi.spyOn(ros,'publishTrajectory').mockImplementation(async (message:any)=>{
    pub('trajectory',message);
    if(message.points?.length>0) throw new Error('轨迹传输异常');
    if(pub.mock.calls.some(([,m])=>m.points?.length>0)) {
      return await new Promise<boolean>(resolve=>{resolveCancel=resolve;});
    }
    return true;
  });
  let settled=false;
  const running=actions.playAction('long.json',{loop:false}).then(()=>{settled=true;});
  await vi.advanceTimersByTimeAsync(700);confirm();
  await vi.advanceTimersByTimeAsync(300);
  expect(settled).toBe(false);
  expect(resolveCancel).toBeTypeOf('function');
  resolveCancel(false);
  await running;
  expect(settled).toBe(true);
  expect(text()).toContain('轨迹传输异常');
  expect(text()).toContain('取消未发送');
  spy.mockRestore();
});

it('JTC cancel holds through the adapter without a manual target or global stop', async () => {
  const {actions} = await fixture();
  actions.stopPlayback();
  expect(pub.mock.calls).toEqual([['trajectory',expect.objectContaining({joint_names:[],points:[]})]]);
});

it('explicit soft stop stops the controllers and prevents playback from restarting', async () => {
  const {actions,command} = await fixture();
  const running=actions.playAction('long.json',{loop:false});
  await vi.advanceTimersByTimeAsync(1000);
  expect(pub.mock.calls.some(([key,msg])=>key==='trajectory' && msg.points?.length>0)).toBe(true);
  expect(command.stopAll()).toBe(true);
  expect(pub.mock.calls).toContainEqual(['stop',{}]);
  const count=pub.mock.calls.length;
  await vi.runAllTimersAsync(); await running;
  expect(pub).toHaveBeenCalledTimes(count);
  expect(pub.mock.calls.filter(([key,msg])=>key==='trajectory' && msg.points?.length>0)).toHaveLength(1);
  expect(pub.mock.calls.some(([key])=>key==='setpoint')).toBe(false);
});

it('a JTC failure or rejection never starts another trajectory', async () => {
  const {actions,store} = await fixture();
  const running=actions.playAction('long.json',{loop:false});
  await vi.advanceTimersByTimeAsync(1000);
  const windows=()=>pub.mock.calls.filter(([key,msg])=>key==='trajectory' && msg.points?.length>0);
  const tid=Number(windows()[0][1].header.frame_id.split('/')[1]);
  store.traj.state={trajectory_id:tid,active:false,completed:false,elapsed_ms:0};
  await vi.advanceTimersByTimeAsync(50);await running;
  expect(windows()).toHaveLength(1);
});

it.each(['reject','reason'])('shows the host %s when the complete trajectory fails', async field => {
  const {actions,store} = await fixture();
  const running=actions.playAction('long.json',{loop:false});
  await vi.advanceTimersByTimeAsync(1000);
  const alignment=pub.mock.calls.find(([key,msg])=>key==='trajectory' && msg.points?.length>0)![1];
  const tid=Number(alignment.header.frame_id.split('/')[1]);
  const reason='JTC 中止/失败 -5: joint_link2 position error 0.027 exceeds 0.020';
  store.commandStatus.data={...store.commandStatus.data,[field]:reason};
  store.traj.state={trajectory_id:tid,active:false,completed:false,elapsed_ms:2500};
  await vi.advanceTimersByTimeAsync(50);await running;
  expect(actions.playbackSnapshot().error).toContain(reason);
  expect(pub.mock.calls.filter(([key,msg])=>key==='trajectory' && msg.points?.length>0)).toHaveLength(1);
});

it.each(['commandStatus','transmissionStatus'])('rejects model B with the same motor ID for manual input and playback: %s',async key=>{
  const {store,actions}=await fixture();
  store[key].data.model='model_B';
  await actions.playAction('long.json',{loop:false});
  expect(pub).not.toHaveBeenCalled();
});

it.each(['page','controlStatus','metadata'])('invalidating the active model cancels its complete trajectory: %s',async source=>{
  const {data,store,actions}=await fixture();
  const running=actions.playAction('long.json',{loop:true});
  await vi.advanceTimersByTimeAsync(1000);
  const first=pub.mock.calls.find(([key,msg])=>key==='trajectory' && msg.points?.length>0)![1];
  const tid=Number(first.header.frame_id.split('/')[1]);
  const published=pub.mock.calls.length;
  vi.stubGlobal('fetch',async()=>({ok:false,status:404}));
  vi.spyOn(console,'warn').mockImplementation(()=>{});
  if(source==='page') data.setModel('model_B');
  else if(source==='metadata') store.modelTransmissions={...store.modelTransmissions};
  else store.commandStatus.data.model='model_B';
  store.traj.state={trajectory_id:tid,active:true,completed:false,elapsed_ms:2500};
  await vi.advanceTimersByTimeAsync(50);await running;
  expect(pub).toHaveBeenCalledTimes(published+1);
  expect(pub.mock.calls.at(-1)).toEqual(['trajectory',expect.objectContaining({joint_names:[],points:[]})]);
  vi.restoreAllMocks();
});

it.each(['reconnected','disconnected'])('an old trajectory never sends cancel into a changed connection: %s',async mode=>{
  const {actions}=await fixture();
  const running=actions.playAction('long.json',{loop:true});
  await vi.advanceTimersByTimeAsync(1000);
  const published=pub.mock.calls.length;
  if(mode==='reconnected') connection.generation++;
  else connection.connected=false;
  await vi.advanceTimersByTimeAsync(50);await running;
  expect(pub).toHaveBeenCalledTimes(published);
});

it.each([1,62])('single-point and short actions include every sample on a single timeline: %s samples',async length=>{
  const {store,actions}=await fixture();
  vi.stubGlobal('fetch',async()=>({ok:true,json:async()=>({target_ids:[1],points:Array.from({length},(_,i)=>
    ({motor_id:1,time_from_start_ms:100+i*10,position:.1+i*.0001,velocity:i===0?.05:0}))})}));
  const running=actions.playAction('short.json',{loop:false});
  await vi.advanceTimersByTimeAsync(1000);
  const sent=pub.mock.calls.filter(([key,msg])=>key==='trajectory' && msg.points?.length>0).map(([,msg])=>msg);
  expect(sent).toHaveLength(1);
  const plan=sent[0];
  const tid=Number(plan.header.frame_id.split('/')[1]);
  expect(plan.points).toHaveLength(length);
  expect(plan.points[0].time_from_start).toEqual({sec:2,nanosec:500000000});
  expect(plan.points[0].velocities).toEqual([0]);
  const lastMs=2500+(length-1)*10;
  expect(plan.points.at(-1).time_from_start).toEqual({sec:Math.floor(lastMs/1000),nanosec:(lastMs%1000)*1e6});
  store.traj.state={trajectory_id:tid,active:false,completed:true,elapsed_ms:lastMs};
  await vi.advanceTimersByTimeAsync(50);await running;
});

it('invalid status clears the identity and cannot refresh an old controller session', async () => {
  const {data,store}=await fixture();
  data.applyCommandStatus({model:data.MODEL,joint_names:['elbow'],mode:'trajectory',
    output_topic:'/motor/command',
    feedback_fresh:true,controllers_ready:true,active_controllers:[],trajectory_output_topic:'/host_control/trajectory_controller/follow_joint_trajectory',
    gravity_enabled:true,effort_gain:.8});
  expect(store.commandStatus.last).toBe(10000);
  data.applyCommandStatus({...store.commandStatus.data,gravity_enabled:null,effort_gain:null});
  expect(store.commandStatus.data?.mode).toBe('trajectory');
  data.applyCommandStatus({output_topic:'/motor/command_array'});
  expect(store.commandStatus).toEqual({last:0,data:null});
});


it('浏览器时钟偏移时，整条动作仍只使用缓存MCU同步源时间',async()=>{
  vi.setSystemTime(777000);
  const {store,actions}=await fixture();
  const sourceTime=store.controlStates.sourceTimeNs;
  const running=actions.playAction('long.json',{loop:false});
  await vi.advanceTimersByTimeAsync(1000);
  const sent=pub.mock.calls.filter(([key,message])=>key==='trajectory' && message.points?.length>0).map(([,message])=>message);
  expect(sent).toHaveLength(1);
  expect(sent[0].header.stamp).toEqual({sec:Math.floor(sourceTime/1e9),nanosec:Math.round(sourceTime%1e9)});
  expect(sent[0].header.stamp.sec).not.toBe(Math.floor(Date.now()/1000));
  actions.stopPlayback();await vi.advanceTimersByTimeAsync(50);await running;
});

it('没有MCU同步源时间时拒发非空动作，取消与STOP仍可发送',async()=>{
  const {store,actions}=await fixture();
  store.controlStates.sourceTimeNs=0;
  const running=actions.playAction('long.json',{loop:false});
  await vi.advanceTimersByTimeAsync(1000);
  try {expect(pub.mock.calls.filter(([key,message])=>key==='trajectory' && message.points?.length>0)).toHaveLength(0);}
  finally {actions.stopAll();await vi.advanceTimersByTimeAsync(50);await running;}
  expect(actions.stopAll()).toBe(true);
  expect(pub.mock.calls.some(([key])=>key==='stop')).toBe(true);
  expect(pub.mock.calls.filter(([key])=>key==='trajectory').every(([,message])=>message.points.length===0)).toBe(true);
});

it('computeReturnZeroDurationMs scales safely with max joint angle', async () => {
  const { computeReturnZeroDurationMs } = await import('../src/core/playback.ts');
  expect(computeReturnZeroDurationMs([0.001, -0.002])).toBe(1000);
  expect(computeReturnZeroDurationMs([0.2])).toBe(2000);
  expect(computeReturnZeroDurationMs([-1.2, 0.4])).toBe(3000);
  expect(computeReturnZeroDurationMs([10])).toBe(10000);
});

it('returnToZero sends smooth zero trajectory from current joint states and holds', async () => {
  const { store, actions } = await fixture();
  store.jointStates.byName = { elbow: { position: -1.2, velocity: 0, effort: 0 } };
  const running = actions.returnToZero();
  await vi.advanceTimersByTimeAsync(900);
  const sent = pub.mock.calls
    .filter(([key, message]) => key === 'trajectory' && message.points?.length > 0)
    .map(([, message]) => message);
  expect(sent).toHaveLength(1);
  expect(sent[0].joint_names).toEqual(['elbow']);
  expect(sent[0].points).toHaveLength(1);
  expect(sent[0].points[0].positions).toEqual([0]);
  expect(sent[0].points[0].velocities).toEqual([0]);
  expect(sent[0].points[0].time_from_start).toEqual({ sec: 3, nanosec: 0 });
  const tid = Number(sent[0].header.frame_id.split('/')[1]);
  store.traj.state = { trajectory_id: tid, active: false, completed: true, elapsed_ms: 3000 };
  await vi.advanceTimersByTimeAsync(50);
  await running;
  expect(actions.playbackSnapshot().detail).toBe('已回初始位并保持');
  expect(submitPolicy).not.toHaveBeenCalled();
});

it('playAction with returnToZero appends zero hold only on normal non-zero finish, never on stop', async () => {
  const { store, actions } = await fixture();
  const running = actions.playAction('long.json', { loop: false, returnToZero: true });
  await vi.advanceTimersByTimeAsync(900);
  const sent1 = pub.mock.calls.filter(([k, m]) => k === 'trajectory' && m.points?.length > 0).map(([, m]) => m);
  expect(sent1).toHaveLength(1);
  const tid1 = Number(sent1[0].header.frame_id.split('/')[1]);
  store.traj.state = { trajectory_id: tid1, active: false, completed: true, elapsed_ms: 9490 };
  await vi.advanceTimersByTimeAsync(100);
  const sent2 = pub.mock.calls.filter(([k, m]) => k === 'trajectory' && m.points?.length > 0).map(([, m]) => m);
  expect(sent2).toHaveLength(2);
  expect(sent2[1].points[0].positions).toEqual([0]);
  const tid2 = Number(sent2[1].header.frame_id.split('/')[1]);
  store.traj.state = { trajectory_id: tid2, active: false, completed: true, elapsed_ms: 2000 };
  await vi.advanceTimersByTimeAsync(100);
  await running;
  expect(actions.playbackSnapshot().detail).toBe('播放完成（已回初始位并保持）');

  // Stop mid-action must never trigger return-to-zero
  pub.mockClear();
  const stopped = actions.playAction('long.json', { loop: false, returnToZero: true });
  await vi.advanceTimersByTimeAsync(900);
  actions.stopPlayback();
  await vi.advanceTimersByTimeAsync(50);
  await stopped;
  const sentAfterStop = pub.mock.calls.filter(([k, m]) => k === 'trajectory' && m.points?.length > 0);
  expect(sentAfterStop).toHaveLength(1);
  expect(submitPolicy).not.toHaveBeenCalled();
});

it('buildBvhPlan supports speed scaling and clamps speedup to joint_velocity_limits', async () => {
  const { store, model } = await bvhFixture();
  const { buildBvhPlan } = await import('../src/core/bvh_playback.ts');
  store.transmissionStatus.data.joint_velocity_limits = { yaw: 3.14, pitch: 2 };
  const motion = {
    joint_names: ['yaw', 'pitch'],
    positions: [[0, 0], [0.04, 0.01], [0.08, 0.02], [0.04, 0.02]],
    frame_time: 0.1,
  };
  const slow = buildBvhPlan(motion, store, model, 2500, 0.5);
  expect(slow.timeScale).toBe(2);
  expect(slow.limitClamped).toBe(false);
  expect(slow.points[1].time_from_start).toEqual({ sec: 2, nanosec: 700000000 });
  expect(slow.points[3].time_from_start).toEqual({ sec: 3, nanosec: 100000000 });

  const fast = buildBvhPlan(motion, store, model, 2500, 2);
  expect(fast.timeScale).toBe(0.5);
  expect(fast.limitClamped).toBe(false);
  expect(fast.points[1].time_from_start).toEqual({ sec: 2, nanosec: 550000000 });

  store.transmissionStatus.data.joint_velocity_limits = { yaw: 0.5, pitch: 2 };
  const clamped = buildBvhPlan(motion, store, model, 2500, 2);
  expect(clamped.limitClamped).toBe(true);
  expect(clamped.timeScale).toBeGreaterThan(0.5);
  const seconds = (p: any) => p.time_from_start.sec + p.time_from_start.nanosec / 1e9;
  for (let i = 1; i < clamped.points.length; i++) {
    const before = clamped.points[i - 1], after = clamped.points[i];
    const dt = seconds(after) - seconds(before);
    const p = before.positions[0], q = after.positions[0];
    const a = 2 * p - 2 * q + dt * (before.velocities[0] + after.velocities[0]);
    const b = -3 * p + 3 * q - dt * (2 * before.velocities[0] + after.velocities[0]);
    const c = dt * before.velocities[0];
    for (let sample = 0; sample <= 200; sample++) {
      const s = sample / 200;
      expect(Math.abs((3 * a * s * s + 2 * b * s + c) / dt)).toBeLessThanOrEqual(0.5 + 1e-7);
    }
  }
});

it('playAction scales BVH and JSON timing, velocities, and slow initial alignment by speed', async () => {
  const bvhCtx = await bvhFixture();
  const runningBvh = bvhCtx.actions.playAction('wrist.bvh', { loop: false, speed: 0.5 });
  await vi.advanceTimersByTimeAsync(900);
  const sentBvh = pub.mock.calls.find(([k, m]) => k === 'trajectory' && m.points?.length > 0)?.[1];
  expect(sentBvh).toBeDefined();
  expect(sentBvh.points[0].time_from_start).toEqual({ sec: 5, nanosec: 0 });
  expect(sentBvh.points[2].time_from_start).toEqual({ sec: 5, nanosec: 400000000 });
  expect(bvhCtx.actions.playbackSnapshot().detail).toContain('0.5x');
  expect(bvhCtx.actions.playbackSnapshot().detail).not.toContain('按速度限位降至');
  const bvhTid = Number(sentBvh.header.frame_id.split('/')[1]);
  bvhCtx.store.traj.state = { trajectory_id: bvhTid, active: false, completed: true, elapsed_ms: 5400 };
  await vi.advanceTimersByTimeAsync(50);
  await runningBvh;

  pub.mockClear();
  const jsonCtx = await fixture();
  const runningJson = jsonCtx.actions.playAction('long.json', { loop: false, speed: 0.5 });
  await vi.advanceTimersByTimeAsync(900);
  const sentJson = pub.mock.calls.find(([k, m]) => k === 'trajectory' && m.points?.length > 0)?.[1];
  expect(sentJson).toBeDefined();
  expect(sentJson.points[0].time_from_start).toEqual({ sec: 5, nanosec: 0 });
  expect(sentJson.points[1].time_from_start).toEqual({ sec: 5, nanosec: 20000000 });
  expect(jsonCtx.actions.playbackSnapshot().detail).toContain('0.5x');
  const jsonTid = Number(sentJson.header.frame_id.split('/')[1]);
  jsonCtx.store.traj.state = { trajectory_id: jsonTid, active: false, completed: true, elapsed_ms: 20000 };
  await vi.advanceTimersByTimeAsync(50);
  await runningJson;
});

it('buildBvhPlan filters joints by selected regions and ignores unselected velocity limits', async () => {
  const { store, model } = await bvhFixture();
  const { buildBvhPlan } = await import('../src/core/bvh_playback.ts');
  store.modelTransmissions.groups = [
    { name: 'arm', motors: [{ id: 1 }], joints: ['left_shoulder_pitch'] },
    { name: 'leg', motors: [{ id: 2 }], joints: ['left_hip_yaw'] },
  ];
  store.transmissionStatus.data.joint_names = ['left_shoulder_pitch', 'left_hip_yaw'];
  store.commandStatus.data.joint_names = ['left_shoulder_pitch', 'left_hip_yaw'];
  store.modelJoints = ['left_shoulder_pitch', 'left_hip_yaw'].map(name => ({ name, lower: -1, upper: 1 }));
  store.transmissionStatus.data.joint_limits = {
    left_shoulder_pitch: { lower: -1, upper: 1 },
    left_hip_yaw: { lower: -1, upper: 1 },
  };
  store.transmissionStatus.data.joint_velocity_limits = { left_shoulder_pitch: 3.14, left_hip_yaw: 0.2 };
  const motion = {
    joint_names: ['left_shoulder_pitch', 'left_hip_yaw'],
    positions: [[0, 0], [0.02, 0.2], [0.04, 0.4]],
    frame_time: 0.1,
  };
  const armOnly = buildBvhPlan(motion, store, model, 2500, 1, new Set(['left_arm']));
  expect(armOnly.names).toEqual(['left_shoulder_pitch']);
  expect(armOnly.ids).toEqual([1]);
  expect(armOnly.totalJointCount).toBe(2);
  expect(armOnly.timeScale).toBe(1);
  expect(armOnly.limitClamped).toBe(false);
  expect(armOnly.points.map(p => p.positions)).toEqual([[0], [0.02], [0.04]]);

  expect(() => buildBvhPlan(motion, store, model, 2500, 1, new Set(['right_arm']))).toThrow('当前所选播放部位没有可控制的关节');
});

it('playAction and returnToZero filter joints by selected regions for BVH and JSON', async () => {
  const bvhCtx = await bvhFixture();
  bvhCtx.store.modelTransmissions.groups = [
    { name: 'left_arm_grp', motors: [{ id: 1 }], joints: ['left_shoulder_pitch'] },
    { name: 'right_arm_grp', motors: [{ id: 2 }], joints: ['right_shoulder_pitch'] },
  ];
  bvhCtx.store.transmissionStatus.data.joint_names = ['left_shoulder_pitch', 'right_shoulder_pitch'];
  bvhCtx.store.modelJoints = ['left_shoulder_pitch', 'right_shoulder_pitch'].map(name => ({ name, lower: -1, upper: 1 }));
  bvhCtx.store.transmissionStatus.data.joint_limits = {
    left_shoulder_pitch: { lower: -1, upper: 1 },
    right_shoulder_pitch: { lower: -1, upper: 1 },
  };
  bvhCtx.store.transmissionStatus.data.joint_velocity_limits = { left_shoulder_pitch: 2, right_shoulder_pitch: 2 };
  bvhCtx.store.commandStatus.data.joint_names = ['left_shoulder_pitch', 'right_shoulder_pitch'];
  vi.stubGlobal('fetch', async (path: string) => {
    if (path.endsWith('.urdf')) return { ok: true, text: async () => '<robot/>' };
    if (path === '/api/motion/jobs') return { ok: true, json: async () => ({ id: 'converted', state: 'done' }) };
    return {
      ok: true,
      json: async () => ({
        joint_names: ['left_shoulder_pitch', 'right_shoulder_pitch'],
        positions: [[0.1, 0.2], [0.15, 0.25]],
        frame_time: 0.1,
      }),
    };
  });
  const runningBvh = bvhCtx.actions.playAction('wrist.bvh', {
    loop: false,
    returnToZero: true,
    regions: new Set(['left_arm']),
  });
  await vi.advanceTimersByTimeAsync(900);
  const sent1 = pub.mock.calls.filter(([k, m]) => k === 'trajectory' && m.points?.length > 0).map(([, m]) => m);
  expect(sent1).toHaveLength(1);
  expect(sent1[0].joint_names).toEqual(['left_shoulder_pitch']);
  expect(bvhCtx.actions.playbackSnapshot().detail).toContain('1/2 轴');
  const tid1 = Number(sent1[0].header.frame_id.split('/')[1]);
  bvhCtx.store.traj.state = { trajectory_id: tid1, active: false, completed: true, elapsed_ms: 2600 };
  await vi.advanceTimersByTimeAsync(100);
  const sent2 = pub.mock.calls.filter(([k, m]) => k === 'trajectory' && m.points?.length > 0).map(([, m]) => m);
  expect(sent2).toHaveLength(2);
  expect(sent2[1].joint_names).toEqual(['left_shoulder_pitch']);
  const tid2 = Number(sent2[1].header.frame_id.split('/')[1]);
  bvhCtx.store.traj.state = { trajectory_id: tid2, active: false, completed: true, elapsed_ms: 2000 };
  await vi.advanceTimersByTimeAsync(100);
  await runningBvh;

  pub.mockClear();
  const runningZero = bvhCtx.actions.returnToZero({ regions: new Set(['right_arm']) });
  await vi.advanceTimersByTimeAsync(900);
  const sentZero = pub.mock.calls.find(([k, m]) => k === 'trajectory' && m.points?.length > 0)?.[1];
  expect(sentZero).toBeDefined();
  expect(sentZero.joint_names).toEqual(['right_shoulder_pitch']);
  const zeroTid = Number(sentZero.header.frame_id.split('/')[1]);
  bvhCtx.store.traj.state = { trajectory_id: zeroTid, active: false, completed: true, elapsed_ms: 1000 };
  await vi.advanceTimersByTimeAsync(50);
  await runningZero;

  pub.mockClear();
  const jsonCtx = await fixture();
  jsonCtx.store.modelTransmissions.groups = [
    { name: 'arm_l', motors: [{ id: 1 }], joints: ['left_shoulder_pitch'] },
    { name: 'arm_r', motors: [{ id: 2 }], joints: ['right_shoulder_pitch'] },
  ];
  jsonCtx.store.transmissionStatus.data.joint_names = ['left_shoulder_pitch', 'right_shoulder_pitch'];
  jsonCtx.store.commandStatus.data.joint_names = ['left_shoulder_pitch', 'right_shoulder_pitch'];
  jsonCtx.store.motors.set(2, { status: { online: true, lifecycle: 4 }, motion: { position: 0.2 } });
  const twoMotorAction = {
    target_ids: [1, 2],
    points: [
      { motor_id: 1, time_from_start_ms: 0, position: 0.1 },
      { motor_id: 2, time_from_start_ms: 0, position: 0.2 },
      { motor_id: 1, time_from_start_ms: 500, position: 0.3 },
      { motor_id: 2, time_from_start_ms: 500, position: 0.4 },
    ],
  };
  vi.stubGlobal('fetch', async () => ({ ok: true, json: async () => twoMotorAction }));
  const runningJson = jsonCtx.actions.playAction('two.json', {
    loop: false,
    regions: new Set(['right_arm']),
  });
  await vi.advanceTimersByTimeAsync(900);
  const sentJson = pub.mock.calls.find(([k, m]) => k === 'trajectory' && m.points?.length > 0)?.[1];
  expect(sentJson).toBeDefined();
  expect(sentJson.joint_names).toEqual(['right_shoulder_pitch']);
  expect(sentJson.points[1].positions).toEqual([0.4]);
  const jtid = Number(sentJson.header.frame_id.split('/')[1]);
  jsonCtx.store.traj.state = { trajectory_id: jtid, active: false, completed: true, elapsed_ms: 3000 };
  await vi.advanceTimersByTimeAsync(50);
  await runningJson;
});

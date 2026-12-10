import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { installBffTestHarness } from "./helpers/bff_mock";

let harness: ReturnType<typeof installBffTestHarness>;
const Topic = { get published() { return harness.published; } };
const Service = {
  get calls() { return harness.serviceCalls; },
  complete: (response: any) => harness.completeLast(response),
};

beforeEach(async () => {
  vi.resetModules();
  harness = installBffTestHarness();
  const { bffClient } = await import("../src/api/bff_client.ts");
  harness.attach(bffClient);
  const ros = await import("../src/core/ros.ts");
  ros.configureControl({ control_mode: "bench" });
});

const action = {
  target_ids: [1],
  points: [
    { motor_id: 1, time_from_start_ms: 0, position: 0.1 },
    { motor_id: 1, time_from_start_ms: 100, position: 0.2 },
  ],
};

function controlSnapshot(generations: number[], sequence = 1) {
  return {schema_version: 8, session_id: 42, header: {stamp: {sec: 9, nanosec: 0}, frame_id: ''}, sequence,
    motors: generations.map((policy_generation, index) => ({
      motor_id: index + 1, online: true, control_lifecycle: 2, execution_state: 1,
      policy_enabled: false, motion_enabled: false, state_age_ms: 0,
      unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0,
      policy_generation,
    }))};
}

const policyTarget = {motor_id:1, enabled:true, kp:30, kd:1, confirm_unprotected:false};
const policyTicket = (changes = {}) => ({accepted:true,session_id:42,intent_id:'host:1',
  policy_generation:900,request_id:7,reason:'',...changes});
async function policyConnection() {
  const ros=await import('../src/core/ros.ts');
  const {store}=await import('../src/core/store.ts');
  ros.connect();
  const socket = harness.Socket.instances[0]!;
  socket.emitHello('bench');
  socket.emitTelemetry('telemetry:motor_state', controlSnapshot([800]));
  return {ros,store,socket};
}

it('浏览器只提交目标与最新MCU源时间，序号由主机返回且不直发policy话题',async()=>{
  const {ros}=await policyConnection();
  const pending=ros.submitPolicy([policyTarget]);
  const sent=Service.calls.at(-1)!;
  expect(sent.name).toBe('/motor/submit_policy');
  expect(sent.request).toEqual({
    header: {stamp: {sec: 9, nanosec: 0}, frame_id: ''},
    session_id: 42,
    targets: [policyTarget],
  });
  expect(sent.request).not.toHaveProperty('request_id');
  expect(sent.request).not.toHaveProperty('policy_generation');
  sent.complete(policyTicket());
  await expect(pending).resolves.toMatchObject(policyTicket());
  expect(ros.pub('policy',{targets:[policyTarget]})).toBe(false);
  expect(Topic.published).toEqual([]);
  ros.disconnect();
});

it('多次人工使能使用主机返回的不同intent与序号，网页不自行递增',async()=>{
  const {ros}=await policyConnection();
  for(const ticket of [policyTicket(),policyTicket({intent_id:'host:2',request_id:11,policy_generation:1900})]) {
    const pending=ros.submitPolicy([policyTarget]);
    Service.calls.at(-1)!.complete(ticket);
    await expect(pending).resolves.toMatchObject(ticket);
  }
  expect(Service.calls).toHaveLength(2);expect(Topic.published).toEqual([]);
  ros.disconnect();
});

it.each([37,38])('策略提交与服务的37个目标容量一致：%s',async count=>{
  const {ros}=await policyConnection();
  const pending=ros.submitPolicy(Array.from({length:count},(_,index)=>({...policyTarget,motor_id:index+1})));
  if(count===37) {
    expect(Service.calls).toHaveLength(1);
    expect(Service.calls[0].request.targets).toHaveLength(37);
    Service.complete(policyTicket());
    await expect(pending).resolves.toMatchObject(policyTicket());
  } else {
    await expect(pending).rejects.toThrow('使能目标无效');
    expect(Service.calls).toHaveLength(0);
  }
  ros.disconnect();
});

it('同页面任一入口发起使能后，MCU先ACTIVE也不能越过本intent的票据确认',async()=>{
  const {ros,store,socket}=await policyConnection();
  const {controlTargetsError}=await import('../src/core/motor_state.ts');
  const pending=ros.submitPolicy([policyTarget]);
  socket.emitTelemetry('telemetry:motor_state', {...controlSnapshot([900],2),motors:controlSnapshot([900]).motors.map(s=>
    ({...s,policy_enabled:true,control_lifecycle:3}))});
  expect(controlTargetsError(store,[1])).toBeTruthy();
  Service.complete(policyTicket());await pending;
  expect(controlTargetsError(store,[1])).toBe('');
  ros.disconnect();
});

it.each(['stale','session','time','readonly'])('使能拒绝缺失或陈旧源授权：%s',async change=>{
  const {ros,store}=await policyConnection();
  if(change==='stale')store.controlStates.at=Date.now()-251;
  if(change==='session')store.controlStates.session=0;
  if(change==='time')store.controlStates.sourceTimeNs=0;
  if(change==='readonly')ros.configureControl({control_mode:'readonly'});
  await expect(ros.submitPolicy([policyTarget])).rejects.toThrow();
  expect(Service.calls).toHaveLength(0);expect(Topic.published).toEqual([]);
  ros.disconnect();
});

it('使能允许状态周期和传输延迟，并保留原始MCU源时间供主机复核',async()=>{
  const {ros,store}=await policyConnection();
  store.controlStates.at=Date.now()-250;
  const source=store.controlStates.sourceTimeNs;
  const pending=ros.submitPolicy([policyTarget]);
  expect(Service.calls).toHaveLength(1);
  expect(Service.calls[0].request.header.stamp.sec * 1e9 + Service.calls[0].request.header.stamp.nanosec).toBe(source);
  Service.calls[0].complete(policyTicket());
  await expect(pending).resolves.toMatchObject(policyTicket());
  ros.disconnect();
});

it('失能允许无快照和零代数票据，不等待新的ACK或generation',async()=>{
  const {ros,store}=await policyConnection();
  store.controlStates.valid=false;store.controlStates.session=0;store.controlStates.sourceTimeNs=0;
  const pending=ros.submitPolicy([{...policyTarget,enabled:false}]);
  expect(Service.calls.at(-1)!.request).toMatchObject({session_id:0,header:{stamp:{sec:0,nanosec:0},frame_id:''}});
  const ticket=policyTicket({session_id:0,request_id:0,policy_generation:0});
  Service.calls.at(-1)!.complete(ticket);
  await expect(pending).resolves.toMatchObject(ticket);
  ros.disconnect();
});

it.each(['connection','session'])('旧RPC成功响应不能跨越%s边界',async change=>{
  const {ros,socket}=await policyConnection();
  const pending=ros.submitPolicy([policyTarget]);
  const rejected=expect(pending).rejects.toThrow();
  if(change==='connection'){ros.connect();harness.Socket.instances[1]!.emitHello('bench');}
  else socket.emitTelemetry('telemetry:motor_state', {...controlSnapshot([800],2),session_id:43});
  Service.complete(policyTicket());await rejected;
  expect(Topic.published).toEqual([]);ros.disconnect();
});

it.each([{accepted:false,reason:'expired'},{intent_id:''},{request_id:0},{policy_generation:0},{session_id:43}])(
  '拒绝错误或不完整的主机使能票据：%j',async changes=>{
    const {ros}=await policyConnection();
    const pending=ros.submitPolicy([policyTarget]);
    const rejected=expect(pending).rejects.toThrow();
    Service.complete(policyTicket(changes));await rejected;
    ros.disconnect();
  });

it("读取动作期间换连接，旧播放不得在新会话下发控制", async () => {
  vi.useFakeTimers();
  let respond!: (value: unknown) => void;
  vi.stubGlobal("fetch", () => new Promise((resolve) => (respond = resolve)));
  const ros = await import("../src/core/ros.ts");
  const { store } = await import("../src/core/store.ts");
  const { playAction } = await import("../src/core/playback.ts");
  ros.connect();
  harness.Socket.instances[0]!.emitHello('bench');
  const pending = playAction("old.json", {
    loop: false,
  });
  ros.connect();
  harness.Socket.instances[1]!.emitHello('bench');
  store.motors.set(1, {
    status: { online: true, lifecycle: 3 },
    motion: { position: 0.15 },
  });
  respond({ ok: true, json: async () => action });
  await vi.advanceTimersByTimeAsync(200);
  await pending;
  expect(Topic.published).toEqual([]);
  ros.disconnect();
});

it("轨迹取消等待期间换连接，旧播放不得在新会话下发轨迹", async () => {
  vi.useFakeTimers();
  vi.stubGlobal("fetch", async () => ({ ok: true, json: async () => action }));
  const ros = await import("../src/core/ros.ts");
  const { store, MODEL } = await import("../src/core/store.ts");
  const { playAction } = await import("../src/core/playback.ts");
  store.modelTransmissions = {
    model: MODEL,
    driver_file: '',
    groups: [{
      name: 'direct_m1',
      motors: [{ name: 'm1', id: 1 }],
      joints: ['joint_link1'],
      direct_mapping: true,
    }],
    error: '',
    direct_mapping: { 1: 'joint_link1' },
  };
  ros.connect();
  harness.Socket.instances[0]!.emitHello('bench');
  store.transmissionStatus={last:Date.now(),data:{model:MODEL,joint_names:['joint_link1'],trajectory_enabled:true}};
  store.commandStatus={last:Date.now(),data:{model:MODEL,joint_names:['joint_link1'],
    output_topic:'/motor/command',
    feedback_fresh:true,controllers_ready:true,active_controllers:[],trajectory_output_topic:'/host_control/trajectory_controller/follow_joint_trajectory'}};
  store.motors.set(1, {
    status: { online: true, lifecycle: 4 },
    motion: { position: 0.15 },
  });
  store.controlStates={seen:true,valid:true,at:Date.now(),sourceTimeNs:9000000000,session:42,byId:new Map([[1,{motor_id:1,online:true,control_lifecycle:3,policy_enabled:true,state_age_ms:0,unified_fault_code:0,policy_generation:1}]])};
  const pending = playAction("old.json", {
    loop: false,
  });
  await vi.advanceTimersByTimeAsync(20);
  expect(Topic.published).toHaveLength(1);
  expect(Topic.published[0]!.message).toMatchObject({ joint_names: [], points: [] });
  ros.connect();
  harness.Socket.instances[1]!.emitHello('bench');
  store.motors.set(1, {
    status: { online: true, lifecycle: 4 },
    motion: { position: 0.15 },
  });
  await vi.advanceTimersByTimeAsync(2000);
  await pending;
  expect(Topic.published).toHaveLength(1);
  ros.disconnect();
});
afterEach(async () => {
  const ros = await import("../src/core/ros.ts");
  ros.disconnect();
  vi.useRealTimers();
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
});

it('原始动作通过标准JointTrajectory发布到/control/trajectory，取消走空轨迹',async()=>{
  vi.useFakeTimers();
  const ros=await import('../src/core/ros.ts');
  const {store,MODEL}=await import('../src/core/store.ts');
  const actions=await import('../src/core/playback.ts');
  ros.connect();harness.Socket.instances[0]!.emitHello('bench');
  store.controlStates.sourceTimeNs=9000000000;
  const now=Date.now();
  store.modelTransmissions={model:MODEL,groups:[1,2].map(id=>({name:`m${id}`,
    motors:[{id}],joints:[`joint${id}`],direct_mapping:true})),error:''};
  store.transmissionStatus={last:now,data:{model:MODEL,joint_names:['joint1','joint2'],trajectory_enabled:true}};
  store.commandStatus={last:now,data:{model:MODEL,joint_names:['joint1','joint2'],
    output_topic:'/motor/command',feedback_fresh:true,controllers_ready:true,active_controllers:[],trajectory_output_topic:'/host_control/trajectory_controller/follow_joint_trajectory'}};
  for(const id of [1,2])store.motors.set(id,{status:{online:true,lifecycle:4},motion:{position:.1}});
  const points=Array.from({length:10},(_,frame)=>[1,2].map(motor_id=>({motor_id,
    time_from_start_ms:Math.round(frame*100),position:motor_id*.1+frame*.001,
    velocity:0,effort:0}))).flat();
  vi.stubGlobal('fetch',async()=>({ok:true,json:async()=>({interpolation:'linear',target_ids:[1,2],points})}));
  const running=actions.playAction('raw.json',{enable:false,loop:false,kp:30,kd:1});
  await vi.advanceTimersByTimeAsync(1000);
  const published=Topic.published.filter(p=>p.topic==='/control/trajectory').map(p=>p.message as any);
  expect(published.some(m=>m.joint_names?.length===2 && m.header?.frame_id?.startsWith('workbench-trajectory-linear/'))).toBe(true);
  expect(Topic.published.some(p=>p.topic==='/motor/policy_array')).toBe(false);
  actions.stopPlayback();
  await vi.advanceTimersByTimeAsync(50);await running;
  const last=Topic.published.at(-1)!;
  expect(last.topic).toBe('/control/trajectory');
  expect(last.message).toMatchObject({joint_names:[],points:[]});
  ros.disconnect();
});

it("手动重连后晚到的旧 socket 关闭与错误事件不关闭新连接", async () => {
  const ros = await import("../src/core/ros.ts");
  const data = await import("../src/core/store.ts");
  ros.connect();
  const old = harness.Socket.instances[0]!;
  old.emitHello("bench");
  ros.connect();
  const current = harness.Socket.instances[1]!;
  current.emitHello("bench");
  old.emitClose();
  old.emit("error");
  expect(current.readyState).toBe(harness.Socket.OPEN);
  expect(data.store.conn.connected).toBe(true);
  ros.disconnect();
});

it("显式销毁连接取消已经排队的自动重连", async () => {
  vi.useFakeTimers();
  const ros = await import("../src/core/ros.ts");
  ros.connect();
  harness.Socket.instances[0]!.emitHello("bench");
  harness.Socket.instances[0]!.emitClose();
  ros.disconnect();
  vi.advanceTimersByTime(3000);
  expect(harness.Socket.instances).toHaveLength(1);
});

it("手动切换连接复位参数基线、台架和命令去向", async () => {
  const ros = await import("../src/core/ros.ts");
  const { store } = await import("../src/core/store.ts");
  ros.connect();
  harness.Socket.instances[0]!.emitHello("bench");
  store.sysStatus.seen = true;
  store.conn.autoLoaded = true;
  store.conn.benchLoaded = true;
  store.paramCache.set(1, {});
  store.bench.simulation = { state: "running" };
  store.commandStatus.data = { output_topic: "/old/session" };
  ros.connect();
  expect(store.conn.connected).toBe(false);
  expect(store.sysStatus.seen).toBe(false);
  expect(store.conn.autoLoaded).toBe(false);
  expect(store.conn.benchLoaded).toBe(false);
  expect(store.paramCache.size).toBe(0);
  expect(store.bench.simulation).toBeNull();
  expect(store.commandStatus.data).toBeNull();
  ros.disconnect();
});

it("换连接后旧 socket 遥测不再写入当前状态", async () => {
  const ros = await import("../src/core/ros.ts");
  const { store } = await import("../src/core/store.ts");
  ros.connect();
  const first = harness.Socket.instances[0]!;
  first.emitHello("bench");
  ros.connect();
  harness.Socket.instances[1]!.emitHello("bench");
  first.emitTelemetry("telemetry:motor_motion", { states: [{ motor_id: 99, position: 1 }] });
  expect(store.motors.has(99)).toBe(false);
  ros.disconnect();
});

it("BFF 连接仅订阅允许的遥测通道并路由下行控制", async () => {
  const ros = await import("../src/core/ros.ts");
  ros.connect();
  const socket = harness.Socket.instances[0]!;
  socket.emitHello("bench");
  ros.setActiveChannels([
    "telemetry:motor_motion",
    "telemetry:events",
    "telemetry:control",
    "telemetry:motor_state",
    "telemetry:imu",
    "telemetry:imu_temp",
  ]);
  const subscribed = socket.sent
    .filter((m) => m.op === "subscribe")
    .flatMap((m) => m.channels);
  expect(subscribed).toEqual(expect.arrayContaining([
    "lease:state",
    "telemetry:motor_motion",
    "telemetry:events",
    "telemetry:control",
    "telemetry:motor_state",
    "telemetry:imu",
    "telemetry:imu_temp",
  ]));
  expect(subscribed.some((c: string) => c.startsWith("/micro_ros_up/"))).toBe(false);
  expect(ros.pub("jointTarget", { name: ["j1"], position: [0.2] })).toBe(true);
  expect(ros.pub("trajectory", { joint_names: ["j1"], points: [] })).toBe(true);
  expect(ros.pub("stop", {})).toBe(true);
  expect(Topic.published.map((p) => p.topic)).toEqual([
    "/control/joint_target",
    "/control/trajectory",
    "/control/stop",
  ]);
  ros.disconnect();
});

it("旧连接的服务响应不能被当作当前会话成功回执", async () => {
  const ros = await import("../src/core/ros.ts");
  ros.connect();
  harness.Socket.instances[0]!.emitHello("bench");
  const pending = ros.callService(
    "/bench/agent_status",
    "bench_msgs/srv/GetAgentStatus",
    {},
  );
  ros.connect();
  harness.Socket.instances[1]!.emitHello("bench");
  Service.complete({ ok: true });
  await expect(pending).rejects.toThrow("连接已更换");
  ros.disconnect();
});

it("切换模型清空旧关节值，主机模型同步完成前拒收旧反馈", async () => {
  vi.stubGlobal('fetch', async () => ({ok: false, status: 404}));
  vi.spyOn(console, 'warn').mockImplementation(() => {});
  const ros = await import('../src/core/ros.ts');
  const data = await import('../src/core/store.ts');
  ros.connect();
  const socket = harness.Socket.instances[0]!;
  socket.emitHello('bench');
  data.store.bench.feedback = {source: 'firmware', state: 'running',
    model: data.MODEL, desired_model: data.MODEL};
  socket.emitTelemetry('telemetry:joints', {name: ['elbow'], position: [0.1], velocity: [0.2], effort: [0.3]});
  expect(data.store.jointStates.byName.elbow.position).toBe(0.1);
  data.store.modelJoints = [{name: 'elbow', lower: -1, upper: 1}];
  data.setModel('new_arm');
  expect(data.store.jointStates.byName).toEqual({});
  expect(data.store.modelJoints).toEqual([]);
  socket.emitTelemetry('telemetry:joints', {name: ['elbow'], position: [9]});
  expect(data.store.jointStates.byName).toEqual({});
  data.applyBenchStatus({feedback: {source: 'firmware', state: 'running',
    model: 'new_arm', desired_model: 'new_arm'}});
  socket.emitTelemetry('telemetry:joints', {name: ['elbow'], position: [0.4], velocity: [0.5], effort: [0.6]});
  expect(data.store.jointStates.byName.elbow).toMatchObject({position: 0.4, velocity: 0.5, effort: 0.6});
  ros.disconnect();
});

it('external 关节反馈必须等当前模型的新鲜主机状态，缺失或过期时拒收', async () => {
  const ros = await import('../src/core/ros.ts');
  const data = await import('../src/core/store.ts');
  ros.connect();
  const socket = harness.Socket.instances[0]!;
  socket.emitHello('bench');
  data.store.bench.feedback={source:'external'};
  socket.emitTelemetry('telemetry:joints', {name:['elbow'],position:[9]});
  expect(data.store.jointStates.byName).toEqual({});
  data.store.transmissionStatus={last:Date.now()-3000,data:{model:data.MODEL}};
  socket.emitTelemetry('telemetry:joints', {name:['elbow'],position:[9]});
  expect(data.store.jointStates.byName).toEqual({});
  data.store.transmissionStatus={last:Date.now(),data:{model:data.MODEL}};
  socket.emitTelemetry('telemetry:joints', {name:['elbow'],position:[.4]});
  expect(data.store.jointStates.byName.elbow.position).toBe(.4);
  ros.disconnect();
});

it.each([null, NaN, '0.2', undefined])('无效关节位置 %s 清除旧读数，不伪造零或保留假新鲜反馈', async position => {
  const ros = await import('../src/core/ros.ts');
  const data = await import('../src/core/store.ts');
  ros.connect();
  const socket = harness.Socket.instances[0]!;
  socket.emitHello('bench');
  data.store.bench.feedback = {source:'firmware',state:'running',
    model:data.MODEL,desired_model:data.MODEL};
  socket.emitTelemetry('telemetry:joints', {name:['elbow','wrist'],position:[.4,.6],velocity:[0,0],effort:[0,0]});
  expect(data.store.jointStates.byName.elbow.position).toBe(.4);
  socket.emitTelemetry('telemetry:joints', {name:['elbow','wrist'],position:[position,.7],velocity:[0,0],effort:[0,0]});
  expect(data.store.jointStates.byName.elbow).toBeUndefined();
  expect(data.store.jointStates.byName.wrist.position).toBe(.7);
  ros.disconnect();
});

it('真实关节零位置仍有效，缺失速度和力矩保持未知而非零', async () => {
  const ros = await import('../src/core/ros.ts');
  const data = await import('../src/core/store.ts');
  ros.connect();
  const socket = harness.Socket.instances[0]!;
  socket.emitHello('bench');
  data.store.bench.feedback = {source:'firmware',state:'running',
    model:data.MODEL,desired_model:data.MODEL};
  for (const value of [null, NaN, '0.2', undefined]) {
    socket.emitTelemetry('telemetry:joints', {name:['elbow'],position:[0],velocity:[value],effort:[value]});
    expect(data.store.jointStates.byName.elbow.position).toBe(0);
    expect(data.store.jointStates.byName.elbow.velocity).toBeNaN();
    expect(data.store.jointStates.byName.elbow.effort).toBeNaN();
  }
  ros.disconnect();
});

it('BFF 遥测通道正确写入运动、事件、传动与 IMU 状态', async () => {
  const ros = await import('../src/core/ros.ts');
  const data = await import('../src/core/store.ts');
  ros.connect();
  const socket = harness.Socket.instances[0]!;
  socket.emitHello('bench');
  socket.emitTelemetry('telemetry:motor_motion', { states: [{ motor_id: 1, position: 0.25, velocity: 0.1, effort: 0.05 }] });
  socket.emitTelemetry('telemetry:events', { event_type: 3, motor_id: 1, reason: 0, request_id: 7 });
  socket.emitTelemetry('telemetry:imu', { orientation: { x: 0, y: 0, z: 0, w: 1 } });
  expect(data.store.motors.get(1)?.motion?.position).toBe(0.25);
  expect(data.store.events[0]).toMatchObject({ id: 1, name: 'READY', request_id: 7 });
  expect(data.store.imu.count).toBe(1);
  ros.disconnect();
});

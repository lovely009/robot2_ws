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

it("播放意图走 /api/playback/start，取消走 /api/playback/cancel，并消费 telemetry:playback", async () => {
  const requests: { url: string; body: any }[] = [];
  vi.stubGlobal("fetch", async (url: string, init?: RequestInit) => {
    const body = init?.body ? JSON.parse(String(init.body)) : null;
    requests.push({ url, body });
    if (url === "/api/playback/start") {
      return {
        ok: true,
        status: 202,
        headers: new Headers({ "content-type": "application/json" }),
        json: async () => ({
          accepted: true,
          run_id: "run-42",
          status: {
            run_id: "run-42",
            phase: "playing",
            kind: "action",
            action_name: "raw.json",
            source: "web",
            owner_id: "web-1",
            speed: 1,
            loop: false,
            detail: "JTC 播放中",
          },
        }),
      };
    }
    if (url === "/api/playback/cancel") {
      return {
        ok: true,
        status: 200,
        headers: new Headers({ "content-type": "application/json" }),
        json: async () => ({ accepted: true, run_id: "run-42", error_code: "", error_message: "" }),
      };
    }
    return {
      ok: true,
      status: 200,
      headers: new Headers({ "content-type": "application/json" }),
      json: async () => ({}),
    };
  });
  const ros = await import("../src/core/ros.ts");
  const actions = await import("../src/core/playback.ts");
  ros.connect();
  const sock = harness.Socket.instances[0]!;
  sock.emitHello("bench");

  await actions.playAction("raw.json", { loop: false, returnToZero: true, speed: 1.5 });
  expect(requests.some((r) => r.url === "/api/playback/start" && r.body.action_name === "raw.json" && r.body.speed === 1.5)).toBe(true);
  expect(actions.playbackSnapshot().phase).toBe("running");
  expect(actions.playbackSnapshot().runId).toBe("run-42");

  // External telemetry:playback updates snapshot reactively (including ROS/HTTP source)
  sock.emitTelemetry("telemetry:playback", {
    run_id: "ext-99",
    phase: "playing",
    kind: "action",
    action_name: "打招呼.bvh",
    source: "ros",
    owner_id: "ros:action_player",
    speed: 1,
    loop: false,
    detail: "ROS 外部播放中",
  });
  expect(actions.playbackSnapshot()).toMatchObject({
    runId: "ext-99",
    phase: "running",
    name: "打招呼.bvh",
    source: "ros",
  });

  actions.stopPlayback();
  await Promise.resolve();
  expect(requests.some((r) => r.url === "/api/playback/cancel" && r.body.run_id === "")).toBe(true);
  ros.disconnect();
});
afterEach(async () => {
  const ros = await import("../src/core/ros.ts");
  ros.disconnect();
  vi.useRealTimers();
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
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

it('关节快照的小数 age_ms 取整为整数毫秒时间戳且 ageText 只显示整数 ms', async () => {
  const ros = await import('../src/core/ros.ts');
  const data = await import('../src/core/store.ts');
  const { ageText } = await import('../src/core/format.ts');
  const fixedNow = 1797298237321;
  vi.spyOn(Date, 'now').mockReturnValue(fixedNow);
  ros.connect();
  const socket = harness.Socket.instances[0]!;
  socket.emitHello('bench');
  data.store.bench.feedback = {
    source: 'firmware', state: 'running',
    model: data.MODEL, desired_model: data.MODEL,
  };
  socket.emitTelemetry(
    'telemetry:joints',
    { names: ['elbow'], positions: [0.1], velocities: [0], efforts: [0], ages_ms: [0.4] },
    { age_ms: 4.321 },
  );
  expect(data.store.jointStates.byName.elbow.at).toBe(fixedNow - 5);
  expect(Number.isInteger(data.store.jointStates.byName.elbow.at)).toBe(true);
  expect(ageText(4.321044921875)).toBe('4 ms');
  expect(ageText(999.6)).toBe('1.0 s');
  expect(ageText(1540.2)).toBe('1.5 s');
  ros.disconnect();
});

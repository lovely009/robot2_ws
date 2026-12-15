import { afterEach, beforeEach, expect, it, vi } from "vitest";

beforeEach(() => {
  vi.resetModules();
  vi.stubGlobal("location", { search: "" });
  vi.stubGlobal("localStorage", { getItem: () => null, setItem() {} });
  vi.spyOn(console, "warn").mockImplementation(() => {});
});
afterEach(() => {
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
});

it("保留拓扑只读状态及差动组，不生成旧版一对一映射", async () => {
  vi.stubGlobal('fetch', vi.fn().mockResolvedValue({ok:true,json:async()=>({
    model:'robot2', mapping_kind:'topology', hardware_ready:false,
    hardware_block_reason:'传动参数待标定', driver_file:'', direct_joints:{},
    groups:[{name:'waist',motors:[{id:2},{id:3}],joints:['pitch','roll'],direct_mapping:false}],
  })}));
  const {store, loadModelJoints, jointMapSource, JOINT_OF_MOTOR} = await import('../src/core/store.ts');
  await loadModelJoints();
  expect(jointMapSource.kind).toBe('topology');
  expect(store.modelTransmissions.hardware_ready).toBe(false);
  expect(store.modelTransmissions.groups[0].motors.map((m:any)=>m.id)).toEqual([2,3]);
  expect(JOINT_OF_MOTOR).toEqual({});
});

it("电机出现后汇总持续使用 MCU 状态更新，不停留在空列表", async () => {
  vi.spyOn(Date, "now").mockReturnValue(1000);
  const { countMotors, store } = await import("../src/core/store.ts");
  const { applyControlState } = await import("../src/core/motor_state.ts");
  expect(countMotors()).toMatchObject({ total: 0, online: 0 });
  const states = [1, 2].map(motor_id => ({
    motor_id, online: true, control_lifecycle: 2, execution_state: 1,
    policy_enabled: false, motion_enabled: false, state_age_ms: 5,
    unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0,
    policy_generation: 1,
  }));
  store.conn.connected = true;
  for (const { motor_id } of states) store.motors.set(motor_id, {});
  expect(applyControlState(store.controlStates,
    { schema_version: 8, session_id: 100, sequence: 1, motors: states })).toBe(true);
  expect(countMotors()).toEqual({ total: 2, online: 2, active: 0, fault: 0, conflict: 0 });
  states[1]!.online = false;
  expect(applyControlState(store.controlStates,
    { schema_version: 8, session_id: 100, sequence: 2, motors: states })).toBe(true);
  expect(countMotors()).toMatchObject({ total: 2, online: 1, active: 0 });
});

it("曲线持续接收不同频率的通道时保留各自最新的有界样本", async () => {
  const { chartPush, store } = await import("../src/core/store.ts");
  for (let i = 0; i < 2000; i++) {
    chartPush(1, 'position', i, i * 20);
    chartPush(1, 'velocity', i + 0.1, i * 20);
    chartPush(1, 'effort', i + 0.2, i * 20);
    if (i % 5 === 0) chartPush(1, 'current', i + 0.3, i * 20 + 1);
  }
  const channels = store.chartBuf.get(1);
  expect(channels.position.t).toHaveLength(1500);
  expect(channels.position.t[0]).toBe(10000);
  expect(channels.position.values[0]).toBe(500);
  expect(channels.position.values.at(-1)).toBe(1999);
  expect(channels.current.t).toHaveLength(400);
  expect(channels.current.t.at(-1)).toBe(39901);
  expect(channels.current.values.at(-1)).toBe(1995.3);
});

it("模型无映射时清除上一模型映射，不将上一模型设备配给新模型", async () => {
  const fetcher = vi.fn(async (url: string) => {
    if (String(url).includes("/api/neck/config")) {
      return { ok: true, json: async () => ({ available: false }) };
    }
    if (String(url).includes("model=robot2")) {
      return {
        ok: true,
        json: async () => ({ model: "robot2", direct_joints: { 1: "joint_a" }, groups: [] }),
      };
    }
    return { ok: false, status: 404 };
  });
  vi.stubGlobal("fetch", fetcher);
  const store = await import("../src/core/store.ts");
  await store.loadModelJoints();
  expect(store.JOINT_OF_MOTOR).toEqual({ 1: "joint_a" });
  store.setModel("preview_only");
  await vi.waitFor(() => expect(store.jointMapSource.kind).toBe("unavailable"));
  expect(store.JOINT_OF_MOTOR).toEqual({});
});

it("晚到的旧模型响应不覆盖当前模型映射", async () => {
  let first!: (response: unknown) => void;
  const fetcher = vi
    .fn()
    .mockImplementationOnce(() => new Promise((resolve) => (first = resolve)))
    .mockResolvedValue({
      ok: true,
      json: async () => ({ model: store.MODEL, direct_joints: { 9: "new_joint" }, groups: [] }),
    });
  vi.stubGlobal("fetch", fetcher);
  const store = await import("../src/core/store.ts");
  const pending = store.loadModelJoints();
  store.setModel("new_model");
  await vi.waitFor(() =>
    expect(store.JOINT_OF_MOTOR).toEqual({ 9: "new_joint" }),
  );
  first({ ok: true, json: async () => ({ model: "robot2", direct_joints: { 1: "old_joint" }, groups: [] }) });
  await pending;
  expect(store.JOINT_OF_MOTOR).toEqual({ 9: "new_joint" });
});

it("传动组 metadata 保留耦合关系，选择不被压平成 motor 对 joint", async () => {
  const groups = [
    {
      name: "wrist",
      motors: [{ name: "m8", id: 8 }, { name: "m9", id: 9 }],
      joints: ["yaw", "pitch"],
      direct_mapping: false,
    },
    {
      name: "elbow",
      motors: [{ name: "m2", id: 2 }],
      joints: ["elbow_joint"],
      direct_mapping: true,
    },
  ];
  vi.stubGlobal("fetch", vi.fn().mockResolvedValue({
    ok: true,
    json: async () => ({
      model: "robot2",
      driver_file: "/tmp/motor_driver.yaml",
      groups,
      direct_joints: { 2: "elbow_joint" },
    }),
  }));
  const store = await import("../src/core/store.ts");
  await store.loadModelJoints();
  expect(store.JOINT_OF_MOTOR).toEqual({ 2: "elbow_joint" });
  expect(store.store.modelTransmissions).toMatchObject({
    model: "robot2",
    driver_file: "/tmp/motor_driver.yaml",
    direct_mapping: { 2: "elbow_joint" },
    error: "",
  });
  expect(store.store.modelTransmissions.groups).toEqual(groups);
  store.selectGroups(["wrist"]);
  store.selectJoint("pitch");
  expect(store.store.selectedGroup).toBe("wrist");
  expect(store.store.selectedJoint).toBe("pitch");
  store.selectJoint("invented_joint");
  expect(store.store.selectedJoint).toBe("");
});

const commandFrame = () => ({model:'robot2',joint_names:['elbow'],mode:'stopped',
  output_topic:'/motor/command',
  trajectory_output_topic:'/host_control/trajectory_controller/follow_joint_trajectory',
  gravity_enabled:null,effort_gain:null,feedback_fresh:false,controllers_ready:false,active_controllers:[]});

it.each([
  {feedback_fresh:1}, {controllers_ready:'true'}, {active_controllers:[1]},
  {joint_names:['elbow','elbow']}, {joint_names:['']}, {gravity_enabled:0}, {effort_gain:NaN},
])('坏控制帧撤销身份且不刷新时间 %j', async patch => {
  const {store,applyCommandStatus} = await import('../src/core/store.ts');
  applyCommandStatus(commandFrame());
  expect(store.commandStatus.last).toBeGreaterThan(0);
  applyCommandStatus({...commandFrame(), clamp_notice: '位置已钳位至软限（elbow）'});
  expect(store.commandStatus.data?.clamp_notice).toBe('位置已钳位至软限（elbow）');
  applyCommandStatus({...commandFrame(),...patch});
  expect(store.commandStatus).toEqual({data:null,last:0});
});

it('传动状态接受未知扩展、null限位和未知重力，拒绝坏业务字段', async () => {
  const data = await import('../src/core/store.ts');
  const frame = {...commandFrame(),trajectory_enabled:true,
    control_groups:[{name:'direct',joints:['elbow'],motors:[{id:1}]}],
    dynamic_joint_names:['elbow'],joint_limits:{elbow:{lower:null,upper:null}},
    joint_limit_errors:{elbow:'反馈未知'},joint_limit_error:'反馈未知',future_extension:{v:1}};
  const legacy={model:'arm',joint_names:['elbow'],trajectory_enabled:false,
    joint_limits:{elbow:{lower:null,upper:null}}};
  data.applyTransmissionStatus(legacy);
  expect(data.store.transmissionStatus.data).toEqual(legacy);
  data.applyTransmissionStatus(frame);
  expect(data.store.transmissionStatus.data).toEqual(frame);
  for (const patch of [{joint_names:['']},{control_groups:[{name:'bad',joints:['elbow'],motors:[{id:'1'}]}]},
    {dynamic_joint_names:['other']},{joint_limits:{elbow:{lower:'0',upper:1}}},
    {joint_limit_errors:{elbow:false}},{trajectory_enabled:1},{feedback_fresh:1},
    {controllers_ready:'true'},{active_controllers:[1]}]) {
    data.applyTransmissionStatus({...frame,...patch});
    expect(data.store.transmissionStatus).toEqual({data:null,last:0});
  }
});

it.each([null,'start','stop','gain'])('台架重力合法 pending=%j 保留状态和接收时间', async pending => {
  vi.spyOn(Date, 'now').mockReturnValue(1000);
  const {store,applyBenchStatus} = await import('../src/core/store.ts');
  const gravity = {pending,fresh:true,error:'',config:{model:'arm'},extra:42};
  applyBenchStatus({gravity_feedforward:gravity});
  expect(store.bench.gravity_feedforward).toEqual(gravity);
  expect(store.bench.gravity_feedforward_last).toBe(1000);
});

it.each([{pending:false},{pending:true},{pending:'false'},{pending:'unknown'},{fresh:1},{fresh:'true'}])(
  '坏台架重力帧 %j 撤销确认资格且清空时间', async patch => {
    vi.spyOn(Date, 'now').mockReturnValue(1000);
    const {store,applyBenchStatus} = await import('../src/core/store.ts');
    const gravity = {pending:null,fresh:true,error:'',config:{model:'arm'}};
    applyBenchStatus({gravity_feedforward:gravity});
    expect(store.bench.gravity_feedforward_last).toBe(1000);
    applyBenchStatus({gravity_feedforward:{...gravity,...patch}});
    expect(store.bench.gravity_feedforward).toBeNull();
    expect(store.bench.gravity_feedforward_last).toBe(0);
  },
);

it.each([{}, {fresh:false}, {pending:null}, {config:null}])('台架重力可选字段兼容 %j', async gravity => {
  vi.spyOn(Date, 'now').mockReturnValue(1000);
  const {store,applyBenchStatus} = await import('../src/core/store.ts');
  applyBenchStatus({gravity_feedforward:gravity});
  expect(store.bench.gravity_feedforward).toEqual(gravity);
  expect(store.bench.gravity_feedforward_last).toBe(1000);
});

it("ChartChannelBuffer 环形覆盖保留最新样本且 consumeDirty 按 500ms 补发状态脏标记", async () => {
  const { ChartChannelBuffer, consumeDirty, markDirty, DIRTY } = await import("../src/core/store.ts");
  const ring = new ChartChannelBuffer(4);
  for (let i = 1; i <= 6; i++) ring.push(i * 10, i * 0.5);
  expect(ring.length).toBe(4);
  expect(ring.t).toEqual([30, 40, 50, 60]);
  expect(ring.values).toEqual([1.5, 2.0, 2.5, 3.0]);
  expect(ring.tAt(0)).toBe(30);
  expect(ring.valueAt(3)).toBe(3.0);

  consumeDirty(1000);
  markDirty(DIRTY.MOTION);
  const first = consumeDirty(1100);
  expect(first?.has(DIRTY.MOTION)).toBe(true);
  expect(first?.has(DIRTY.STATUS)).toBe(false);
  const idle = consumeDirty(1200);
  expect(idle).toBeNull();
  const heartbeat = consumeDirty(1600);
  expect(heartbeat?.has(DIRTY.STATUS)).toBe(true);
});

it("collectModelJoints 填充 modelJoints 并同时触发 TF、MODEL 与 STATUS 脏标记", async () => {
  const { store, consumeDirty, DIRTY } = await import("../src/core/store.ts");
  const { collectModelJoints } = await import("../src/core/tf.ts");
  consumeDirty(1000);
  const el = (name: string, attrs: Record<string, string>) => ({
    nodeName: name,
    getAttribute: (k: string) => attrs[k] ?? null,
  });
  const joints = collectModelJoints({
    joints: {
      waist_yaw: {
        name: "waist_yaw",
        jointType: "revolute",
        urdfNode: {
          getAttribute: () => null,
          children: [
            el("parent", { link: "base_link" }),
            el("child", { link: "torso" }),
            el("limit", { lower: "-1.5", upper: "1.5", velocity: "5" }),
          ],
        },
      },
    },
  });
  expect(joints).toHaveLength(1);
  expect(store.modelJoints).toEqual(joints);
  const dirty = consumeDirty(1100);
  expect(dirty?.has(DIRTY.TF)).toBe(true);
  expect(dirty?.has(DIRTY.MODEL)).toBe(true);
  expect(dirty?.has(DIRTY.STATUS)).toBe(true);
});

it("loadModelTransmissions 保持纯 CAN 传动元数据并同步加载独立 neckConfig", async () => {
  const { bffClient } = await import("../src/api/bff_client.ts");
  const { store, setModel, loadModelTransmissions } = await import("../src/core/store.ts");
  setModel("robot2");
  const spy = vi.spyOn(bffClient, "getModelTransmissions").mockResolvedValue({
    model: "robot2",
    driver_file: "motor_driver.yaml",
    groups: [],
    direct_joints: {},
    mapping_kind: "real",
    hardware_ready: true,
    hardware_block_reason: "",
    policy_defaults: {},
    disabled_groups: [],
    disabled_motor_ids: [],
    gravity_excluded_groups: [],
    gravity_excluded_motor_ids: [],
  } as any);
  const neckSpy = vi.spyOn(bffClient, "getNeckConfig").mockResolvedValue({
    model: "robot2",
    available: true,
    joints: ["neck_yaw", "neck_pitch", "neck_roll"],
    servos: [],
    servo_ids: [1, 2, 3, 4, 5, 6, 7, 8],
    joint_limits: { neck_yaw: [-0.8, 0.8] },
    coupled_limits: {},
    bus: {},
    motion_limits: {},
  });
  try {
    const result = await loadModelTransmissions("robot2");
    expect("neck_motor_ids" in result).toBe(false);
    expect("neck_servo_map" in result).toBe(false);
    expect(store.neckConfig.available).toBe(true);
    expect(store.neckConfig.joints).toEqual(["neck_yaw", "neck_pitch", "neck_roll"]);
    expect(store.neckConfig.joint_limits.neck_yaw).toEqual([-0.8, 0.8]);
  } finally {
    spy.mockRestore();
    neckSpy.mockRestore();
  }
});

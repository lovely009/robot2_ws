import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { installBffTestHarness } from "./helpers/bff_mock";

let harness: ReturnType<typeof installBffTestHarness>;
const Topic = { get published() { return harness.published; } };
const Service = { get calls() { return harness.serviceCalls; } };

beforeEach(async () => {
  vi.resetModules();
  harness = installBffTestHarness();
  const { bffClient } = await import("../src/api/bff_client.ts");
  harness.attach(bffClient);
});

afterEach(async () => {
  const ros = await import("../src/core/ros.ts");
  ros.disconnect();
  vi.useRealTimers();
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
});

async function connected() {
  const ros = await import("../src/core/ros.ts");
  ros.configureControl({ control_mode: "bench" });
  ros.connect();
  harness.Socket.instances[0]!.emitHello("bench");
  const { store } = await import("../src/core/store.ts");
  store.controlStates.sourceTimeNs = 9000000000;
  return { ros };
}

const result = (request_id: number, status: number, session_id = 9) => ({
  session_id, request_id, kind: 1, command: 0, status,
  error_code: 0, completed_targets: 1, failed_targets: 0,
});

it("executeConfig 调用 /motor/execute_config 并返回 ConfigResult", async () => {
  const { ros } = await connected();
  const pending = ros.executeConfig({ kind: 1, command: 4, motor_id: 65535, request_id: 42 }, 1000);
  const call = Service.calls.at(-1)!;
  expect(call.name).toBe("/motor/execute_config");
  expect(call.request.timeout_ms).toBe(1000);
  call.complete({ result: result(42, 1) });
  await expect(pending).resolves.toMatchObject({ status: 1, request_id: 42 });
  ros.disconnect();
});

it("已移除的参数写入与旧话题发布不创建下行请求", async () => {
  const { ros } = await connected();
  const before = Topic.published.length;
  expect(ros.pub("paramSet", { count: 1, targets: [{ motor_id: 1, field: 0, value: 1 }] })).toBe(false);
  expect(ros.pub("firmwareConfig", { count: 1, targets: [{ motor_id: 65535, field: 0, value: 50 }] })).toBe(false);
  expect(ros.pub("sysCmd", { command: 0, motor_id: 1 })).toBe(false);
  expect(Topic.published).toHaveLength(before);
  ros.disconnect();
});

function zeroReady(store: any, id = 2) {
  store.controlStates = {
    seen: true, valid: true, at: Date.now(), sourceTimeNs: 9000000000, session: 9, sequence: 1,
    byId: new Map([[id, {
      motor_id: id, online: true, control_lifecycle: 2, execution_state: 1,
      policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0,
      vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1,
    }]]),
  };
}

it("设零只发所选电机一次，并等待对应服务终态，不恢复使能或目标", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  vi.stubGlobal("window", { confirm: vi.fn(() => true) });
  zeroReady(store, 64);
  const pending = device.setMotorZero(64);
  expect(Service.calls).toHaveLength(1);
  const call = Service.calls[0]!;
  expect(call.name).toBe("/motor/execute_config");
  expect(call.request.request).toMatchObject({ kind: 1, command: 2, motor_id: 64 });
  await device.setMotorZero(64);
  expect(Service.calls).toHaveLength(1);
  call.complete({ result: { ...result(call.request.request.request_id, 1), command: 2 } });
  await pending;
  expect(store.results.get("paramResult")).toMatchObject({ ok: true });
  expect(store.results.get("paramResult").text).toContain("设备已确认");
  expect(Topic.published).toHaveLength(0);
  ros.disconnect();
});

it.each(["enabled", "motion", "offline", "stale", "fault", "vendor_fault", "transition", "host_active", "host_pending", "readonly", "invalid", "canceled"])("设零拒绝 %s，不下发请求", async (change) => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  vi.stubGlobal("window", { confirm: vi.fn(() => change !== "canceled") });
  zeroReady(store);
  const state = store.controlStates.byId.get(2)!;
  if (change === "enabled") state.policy_enabled = true;
  if (change === "motion") state.motion_enabled = true;
  if (change === "offline") state.online = false;
  if (change === "stale") store.controlStates.at = Date.now() - 3000;
  if (change === "fault") state.unified_fault_code = 5;
  if (change === "vendor_fault") state.vendor_fault_code = 257;
  if (change === "transition") state.execution_state = 6;
  if (change === "host_active") store.commandStatus.data = { mode: "trajectory", active_controllers: ["trajectory_controller"] };
  if (change === "host_pending") store.commandStatus.data = { mode: "stopped", pending_goal_ids: [1] };
  if (change === "readonly") ros.configureControl({ control_mode: "readonly" });
  await device.setMotorZero(change === "invalid" ? 0 : 2);
  expect(Service.calls).toHaveLength(0);
  ros.disconnect();
});

it.each([10, 5])("设零失败显示设备错误 %s，不误报成功", async (error_code) => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  vi.stubGlobal("window", { confirm: () => true });
  zeroReady(store);
  const pending = device.setMotorZero(2);
  const call = Service.calls[0]!;
  call.complete({ result: { ...result(call.request.request.request_id, 2), command: 2, error_code, failed_targets: 1 } });
  await pending;
  expect(store.results.get("paramResult")).toMatchObject({ ok: false });
  expect(store.results.get("paramResult").text).toContain(`error_code=${error_code}`);
  if (error_code === 5) expect(store.results.get("paramResult").text).toContain("设备零位可能已改变");
  ros.disconnect();
});

it("收到全 NaN 参数报告不能判为读取成功或已核对", async () => {
  const { ros } = await connected();
  const { store, paramReadState } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  const pending = device.loadParams();
  const call = Service.calls[0]!;
  expect(call.name).toBe("/motor/get_device_info");
  call.complete({
    info: {
      params: [{
        motor_id: 1, dev_init_state: 0, rec_pos_min: null, rec_pos_max: null,
        rec_vel_limit: null, rec_torque_limit: null, rec_safety: null, rec_direction: null,
        dev_pos_min: null, dev_pos_max: null, dev_vel_limit: null, dev_torque_limit: null,
        dev_safety: null, dev_direction: null,
      }],
    },
  });
  await pending;
  expect(paramReadState(1)).toEqual({ device: 0, record: 0, usable: 0, verified: false });
  expect(store.results.get("paramResult")).toMatchObject({ ok: false });
  expect(store.results.get("paramResult").text).toContain("0/12 项");
  ros.disconnect();
});

it("手动读取发只读 REFRESH，未绑定时显示拒绝原因且不伪装成功", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  store.motors.set(1, { topo: { model_name: "" } });
  const pending = device.refreshMotorParams();
  const call = Service.calls[0]!;
  expect(call.request.request).toMatchObject({ kind: 1, command: 1, motor_id: 1 });
  call.complete({ result: { ...result(call.request.request.request_id, 2), command: 1, error_code: 12 } });
  await pending;
  expect(store.results.get("paramResult")).toMatchObject({ ok: false });
  expect(store.results.get("paramResult").text).toContain("尚未识别型号或未绑定");
  expect(Service.calls).toHaveLength(1);
  ros.disconnect();
});

it("REFRESH 成功后请求参数快照，完整有效回读才显示成功", async () => {
  const { ros } = await connected();
  const { store, paramReadState } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  store.motors.set(1, { topo: { model_name: "cerb_r48_101" } });
  const pending = device.refreshMotorParams();
  expect(Service.calls[0]!.name).toBe("/motor/execute_config");
  Service.calls[0]!.complete({ result: { ...result(Service.calls[0]!.request.request.request_id, 1), command: 1 } });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(2));
  expect(Service.calls[1]!.name).toBe("/motor/get_device_info");
  Service.calls[1]!.complete({
    info: {
      params: [{
        motor_id: 1, dev_init_state: 2, rec_pos_min: -1, rec_pos_max: 1,
        rec_vel_limit: 2, rec_torque_limit: 3, rec_safety: 0, rec_direction: 0,
        dev_pos_min: -1, dev_pos_max: 1, dev_vel_limit: 2, dev_torque_limit: 3,
        dev_safety: 0, dev_direction: 0, rec_t_max: 300, dev_t_max: 300, rec_node_id: 1, dev_node_id: 1,
        rec_kp_max: 2500, dev_kp_max: 2500, rec_kd_max: 500, dev_kd_max: 500,
        rec_p_max: 3.14, dev_p_max: 3.14, rec_v_max: 3.14, dev_v_max: 3.14,
      }],
    },
  });
  await pending;
  expect(paramReadState(1).verified).toBe(true);
  expect(store.results.get("paramResult")).toMatchObject({ ok: true });
  ros.disconnect();
});

it("浏览器时钟偏移时，系统维护写只携带缓存MCU同步源时间", async () => {
  vi.useFakeTimers();
  vi.setSystemTime(777000);
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  zeroReady(store);
  vi.stubGlobal("window", { confirm: () => true });
  const p1 = device.setMotorZero(2);
  Service.calls.at(-1)!.complete({ result: result(Service.calls.at(-1)!.request.request.request_id, 1) });
  await p1;
  const p2 = device.clearMotorFault(2);
  Service.calls.at(-1)!.complete({ result: result(Service.calls.at(-1)!.request.request.request_id, 2) });
  await p2;
  expect(Service.calls).toHaveLength(2);
  expect(Service.calls.every((entry) => entry.request.request.header.stamp.sec === 9 && entry.request.request.header.stamp.nanosec === 0)).toBe(true);
  ros.disconnect();
});

it("没有MCU同步源时间不发维护写，但get_device_info只读请求仍可发送", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  zeroReady(store);
  store.controlStates.sourceTimeNs = 0;
  vi.stubGlobal("window", { confirm: () => true });
  await device.setMotorZero(2);
  await device.clearMotorFault(2);
  expect(Service.calls).toHaveLength(0);
  const p = device.loadParams();
  expect(Service.calls).toHaveLength(1);
  expect(Service.calls[0]!.name).toBe("/motor/get_device_info");
  Service.calls[0]!.complete({ info: { params: [] } });
  await p;
  ros.disconnect();
});

it("混合 CERB 与 Vaxor 时 loadParams 跳过无驱动板参数的 Vaxor 且不误报 0/8", async () => {
  const { ros } = await connected();
  const { store, motorHasDeviceParams } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  const pending = device.loadParams();
  expect(Service.calls[0]!.name).toBe("/motor/get_device_info");
  Service.calls[0]!.complete({
    info: {
      topology: [
        { motor_id: 17, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9 },
        { motor_id: 22, protocol: 0, model_name: "vaxor_2550", capability_flags: 49 },
      ],
      params: [
        {
          motor_id: 17, dev_init_state: 2, rec_pos_min: -1, rec_pos_max: 1,
          rec_vel_limit: 2, rec_torque_limit: 3, rec_safety: 0, rec_direction: 0,
          dev_pos_min: -1, dev_pos_max: 1, dev_vel_limit: 2, dev_torque_limit: 3,
          dev_safety: 0, dev_direction: 0, rec_t_max: 300, dev_t_max: 300, rec_node_id: 17, dev_node_id: 17,
          rec_kp_max: 2500, dev_kp_max: 2500, rec_kd_max: 500, dev_kd_max: 500,
          rec_p_max: 3.14, dev_p_max: 3.14, rec_v_max: 3.14, dev_v_max: 3.14,
        },
        {
          motor_id: 22, dev_init_state: 0, rec_pos_min: null, rec_pos_max: null,
          rec_vel_limit: null, rec_torque_limit: null, rec_safety: null, rec_direction: null,
          dev_pos_min: null, dev_pos_max: null, dev_vel_limit: null, dev_torque_limit: null,
          dev_safety: null, dev_direction: null, rec_t_max: null, dev_t_max: null, rec_node_id: null, dev_node_id: null,
        },
      ],
    },
  });
  await pending;
  expect(motorHasDeviceParams(17)).toBe(true);
  expect(motorHasDeviceParams(22)).toBe(false);
  expect(store.results.get("paramResult")).toMatchObject({ ok: true });
  expect(store.results.get("paramResult").text).toContain("已收到 1 台有效参数");
  expect(store.results.get("paramResult").text).toContain("1 台无驱动板参数");
  expect(store.results.get("paramResult").text).not.toContain("0/8 项");
  ros.disconnect();
});

it("选中 Vaxor 时 refreshMotorParams 不发 REFRESH，仅刷新 get_device_info", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  store.motors.set(22, { topo: { motor_id: 22, protocol: 0, model_name: "vaxor_2550", capability_flags: 49 } });
  store.selectedId = 22;
  const pending = device.refreshMotorParams();
  expect(Service.calls).toHaveLength(1);
  expect(Service.calls[0]!.name).toBe("/motor/get_device_info");
  Service.calls[0]!.complete({
    info: {
      topology: [{ motor_id: 22, protocol: 0, model_name: "vaxor_2550", capability_flags: 49 }],
      params: [{
        motor_id: 22, dev_init_state: 0, rec_pos_min: null, rec_pos_max: null,
        rec_vel_limit: null, rec_torque_limit: null, rec_safety: null, rec_direction: null,
        dev_pos_min: null, dev_pos_max: null, dev_vel_limit: null, dev_torque_limit: null,
        dev_safety: null, dev_direction: null, rec_t_max: null, dev_t_max: null, rec_node_id: null, dev_node_id: null,
      }],
    },
  });
  await pending;
  expect(store.results.get("paramResult")).toMatchObject({ ok: true });
  expect(store.results.get("paramResult").text).toContain("无需驱动板回读");
  ros.disconnect();
});

it("未识别型号（model_name 为空）在 loadParams 中仍报 0/8 项不完整", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  const pending = device.loadParams();
  Service.calls[0]!.complete({
    info: {
      topology: [{ motor_id: 1, protocol: 0, model_name: "", capability_flags: 0 }],
      params: [{
        motor_id: 1, dev_init_state: 0, rec_pos_min: null, rec_pos_max: null,
        rec_vel_limit: null, rec_torque_limit: null, rec_safety: null, rec_direction: null,
        dev_pos_min: null, dev_pos_max: null, dev_vel_limit: null, dev_torque_limit: null,
        dev_safety: null, dev_direction: null, rec_t_max: null, dev_t_max: null, rec_node_id: null, dev_node_id: null,
      }],
    },
  });
  await pending;
  expect(store.results.get("paramResult")).toMatchObject({ ok: false });
  expect(store.results.get("paramResult").text).toContain("电机 1（0/12 项）");
  ros.disconnect();
});

it("setMotorTMax / setMotorKpMax / setMotorKdMax 校验范围、发送 field=6/8/9 并刷新参数", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  zeroReady(store);
  store.motors.set(2, { topo: { motor_id: 2, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 } });
  store.configSessionId = "9";
  store.controlStates.session = 9;
  store.commandStatus = { last: Date.now(), data: { mode: "stopped", active_controllers: [], pending_goal_ids: [] } };
  vi.stubGlobal("window", { confirm: () => true });

  expect(await device.setMotorTMax(2, 0)).toBe(false);
  expect(await device.setMotorTMax(2, 1.5)).toBe(false);
  expect(await device.setMotorTMax(2, 501)).toBe(false);
  expect(await device.setMotorKpMax(2, 0)).toBe(false);
  expect(await device.setMotorKpMax(2, 5001)).toBe(false);
  expect(await device.setMotorKdMax(2, 1.5)).toBe(false);
  expect(await device.setMotorKdMax(2, 501)).toBe(false);
  expect(await device.setMotorPMax(2, 0)).toBe(false);
  expect(await device.setMotorPMax(2, 10.01)).toBe(false);
  expect(await device.setMotorPMax(2, 3.145)).toBe(false);
  expect(await device.setMotorVMax(2, 0)).toBe(false);
  expect(await device.setMotorVMax(2, 10.01)).toBe(false);
  expect(Service.calls).toHaveLength(0);

  const pT = device.setMotorTMax(2, 45);
  await vi.waitFor(() => expect(Service.calls).toHaveLength(1));
  expect(Service.calls[0]!.name).toBe("/motor/execute_config");
  expect(Service.calls[0]!.request.request).toMatchObject({
    kind: 0, targets: [{ motor_id: 2, field: 6, value: 45 }],
  });
  Service.calls[0]!.complete({ result: result(Service.calls[0]!.request.request.request_id, 1) });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(2));
  expect(Service.calls[1]!.name).toBe("/motor/get_device_info");
  Service.calls[1]!.complete({
    info: {
      topology: [{ motor_id: 2, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 }],
      params: [{
        motor_id: 2, dev_init_state: 2, rec_pos_min: -1, rec_pos_max: 1,
        rec_vel_limit: 2, rec_torque_limit: 3, rec_safety: 0, rec_direction: 0,
        dev_pos_min: -1, dev_pos_max: 1, dev_vel_limit: 2, dev_torque_limit: 3,
        dev_safety: 0, dev_direction: 0, rec_t_max: 45, dev_t_max: 45, rec_node_id: 2, dev_node_id: 2,
        rec_kp_max: 2500, dev_kp_max: 2500, rec_kd_max: 500, dev_kd_max: 500,
        rec_p_max: 3.14, dev_p_max: 3.14, rec_v_max: 3.14, dev_v_max: 3.14,
      }],
    },
  });
  expect(await pT).toBe(true);
  expect(store.results.get("paramResult").text).toContain("T_max已回读核验（45");

  const pKp = device.setMotorKpMax(2, 1200);
  await vi.waitFor(() => expect(Service.calls).toHaveLength(3));
  expect(Service.calls[2]!.name).toBe("/motor/execute_config");
  expect(Service.calls[2]!.request.request).toMatchObject({
    kind: 0, targets: [{ motor_id: 2, field: 8, value: 1200 }],
  });
  Service.calls[2]!.complete({ result: result(Service.calls[2]!.request.request.request_id, 1) });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(4));
  expect(Service.calls[3]!.name).toBe("/motor/get_device_info");
  Service.calls[3]!.complete({
    info: {
      topology: [{ motor_id: 2, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 }],
      params: [{
        motor_id: 2, dev_init_state: 2, rec_pos_min: -1, rec_pos_max: 1,
        rec_vel_limit: 2, rec_torque_limit: 3, rec_safety: 0, rec_direction: 0,
        dev_pos_min: -1, dev_pos_max: 1, dev_vel_limit: 2, dev_torque_limit: 3,
        dev_safety: 0, dev_direction: 0, rec_t_max: 45, dev_t_max: 45, rec_node_id: 2, dev_node_id: 2,
        rec_kp_max: 1200, dev_kp_max: 1200, rec_kd_max: 500, dev_kd_max: 500,
        rec_p_max: 3.14, dev_p_max: 3.14, rec_v_max: 3.14, dev_v_max: 3.14,
      }],
    },
  });
  expect(await pKp).toBe(true);
  expect(store.results.get("paramResult").text).toContain("Kp_max已回读核验（1200");

  const pKd = device.setMotorKdMax(2, 250);
  await vi.waitFor(() => expect(Service.calls).toHaveLength(5));
  expect(Service.calls[4]!.request.request).toMatchObject({
    kind: 0, targets: [{ motor_id: 2, field: 9, value: 250 }],
  });
  Service.calls[4]!.complete({ result: result(Service.calls[4]!.request.request.request_id, 1) });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(6));
  Service.calls[5]!.complete({
    info: {
      topology: [{ motor_id: 2, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 }],
      params: [{
        motor_id: 2, dev_init_state: 2, rec_pos_min: -1, rec_pos_max: 1,
        rec_vel_limit: 2, rec_torque_limit: 3, rec_safety: 0, rec_direction: 0,
        dev_pos_min: -1, dev_pos_max: 1, dev_vel_limit: 2, dev_torque_limit: 3,
        dev_safety: 0, dev_direction: 0, rec_t_max: 45, dev_t_max: 45, rec_node_id: 2, dev_node_id: 2,
        rec_kp_max: 1200, dev_kp_max: 1200, rec_kd_max: 250, dev_kd_max: 250,
        rec_p_max: 3.14, dev_p_max: 3.14, rec_v_max: 3.14, dev_v_max: 3.14,
      }],
    },
  });
  expect(await pKd).toBe(true);
  expect(store.results.get("paramResult").text).toContain("Kd_max已回读核验（250");

  const pP = device.setMotorPMax(2, 6.28);
  await vi.waitFor(() => expect(Service.calls).toHaveLength(7));
  expect(Service.calls[6]!.request.request).toMatchObject({
    kind: 0, targets: [{ motor_id: 2, field: 10, value: 6.28 }],
  });
  Service.calls[6]!.complete({ result: result(Service.calls[6]!.request.request.request_id, 1) });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(8));
  Service.calls[7]!.complete({
    info: {
      topology: [{ motor_id: 2, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 }],
      params: [{
        motor_id: 2, dev_init_state: 2, rec_pos_min: -1, rec_pos_max: 1,
        rec_vel_limit: 2, rec_torque_limit: 3, rec_safety: 0, rec_direction: 0,
        dev_pos_min: -1, dev_pos_max: 1, dev_vel_limit: 2, dev_torque_limit: 3,
        dev_safety: 0, dev_direction: 0, rec_t_max: 45, dev_t_max: 45, rec_node_id: 2, dev_node_id: 2,
        rec_kp_max: 1200, dev_kp_max: 1200, rec_kd_max: 250, dev_kd_max: 250,
        rec_p_max: 6.28, dev_p_max: 6.28, rec_v_max: 3.14, dev_v_max: 3.14,
      }],
    },
  });
  expect(await pP).toBe(true);
  expect(store.results.get("paramResult").text).toContain("P_max已回读核验（6.28");

  const pV = device.setMotorVMax(2, 5);
  await vi.waitFor(() => expect(Service.calls).toHaveLength(9));
  expect(Service.calls[8]!.request.request).toMatchObject({
    kind: 0, targets: [{ motor_id: 2, field: 11, value: 5 }],
  });
  Service.calls[8]!.complete({ result: result(Service.calls[8]!.request.request.request_id, 1) });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(10));
  Service.calls[9]!.complete({
    info: {
      topology: [{ motor_id: 2, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 }],
      params: [{
        motor_id: 2, dev_init_state: 2, rec_pos_min: -1, rec_pos_max: 1,
        rec_vel_limit: 2, rec_torque_limit: 3, rec_safety: 0, rec_direction: 0,
        dev_pos_min: -1, dev_pos_max: 1, dev_vel_limit: 2, dev_torque_limit: 3,
        dev_safety: 0, dev_direction: 0, rec_t_max: 45, dev_t_max: 45, rec_node_id: 2, dev_node_id: 2,
        rec_kp_max: 1200, dev_kp_max: 1200, rec_kd_max: 250, dev_kd_max: 250,
        rec_p_max: 6.28, dev_p_max: 6.28, rec_v_max: 5, dev_v_max: 5,
      }],
    },
  });
  expect(await pV).toBe(true);
  expect(store.results.get("paramResult").text).toContain("V_max已回读核验（5");
  ros.disconnect();
});

it("setAllMotorsZero 仅在全员失能时顺序下发设零（含 CERB 与 Vaxor）", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  store.configSessionId = "9";
  store.commandStatus = { last: Date.now(), data: { mode: "stopped", active_controllers: [], pending_goal_ids: [] } };
  store.motors.set(1, { topo: { motor_id: 1, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9, online: true } });
  store.motors.set(2, { topo: { motor_id: 2, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9, online: true } });
  store.motors.set(3, { topo: { motor_id: 3, protocol: 0, model_name: "vaxor_2550", capability_flags: 49, online: true } });
  store.controlStates = {
    seen: true, valid: true, at: Date.now(), sourceTimeNs: 9000000000, session: 9, sequence: 1,
    byId: new Map([
      [1, { motor_id: 1, online: true, control_lifecycle: 2, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 }],
      [2, { motor_id: 2, online: true, control_lifecycle: 3, execution_state: 2, policy_enabled: true, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 }],
      [3, { motor_id: 3, online: true, control_lifecycle: 2, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 }],
    ]),
  };
  vi.stubGlobal("window", { confirm: () => true });

  expect(device.motorZeroError(3)).toBe("");
  expect(await device.setAllMotorsZero()).toBe(false);
  expect(Service.calls).toHaveLength(0);

  store.controlStates.byId.get(2)!.control_lifecycle = 2;
  store.controlStates.byId.get(2)!.execution_state = 1;
  store.controlStates.byId.get(2)!.policy_enabled = false;

  const p = device.setAllMotorsZero();
  for (const [idx, expectedId] of [1, 2, 3].entries()) {
    await vi.waitFor(() => expect(Service.calls).toHaveLength(idx + 1));
    expect(Service.calls[idx]!.request.request).toMatchObject({ kind: 1, command: 2, motor_id: expectedId });
    Service.calls[idx]!.complete({ result: result(Service.calls[idx]!.request.request.request_id, 1) });
  }

  expect(await p).toBe(true);
  expect(store.results.get("paramResult").text).toContain("一键设零成功（已确认 3/3 台）");
  ros.disconnect();
});

it("applyDefaultMitScalesToAllMotors 按型号下发默认量程(58:45/100/20, 48:12/50/10)、写入 Flash 并刷新参数", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  store.configSessionId = "9";
  store.commandStatus = { last: Date.now(), data: { mode: "stopped", active_controllers: [], pending_goal_ids: [] } };
  const byId = new Map<number, any>();
  for (const id of [1, 2, 3]) {
    store.motors.set(id, { topo: { motor_id: id, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9, online: true } });
    byId.set(id, { motor_id: id, online: true, control_lifecycle: 2, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 });
  }
  for (const id of [4, 5, 6]) {
    store.motors.set(id, { topo: { motor_id: id, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9, online: true } });
    byId.set(id, { motor_id: id, online: true, control_lifecycle: 2, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 });
  }
  store.motors.set(13, { topo: { motor_id: 13, protocol: 2, model_name: "vaxor_2550", capability_flags: 0, online: true } });
  byId.set(13, { motor_id: 13, online: true, control_lifecycle: 2, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 });
  store.controlStates = { seen: true, valid: true, at: Date.now(), sourceTimeNs: 9000000000, session: 9, sequence: 1, byId };
  vi.stubGlobal("window", { confirm: () => true });

  const p = device.applyDefaultMitScalesToAllMotors();
  await vi.waitFor(() => expect(Service.calls).toHaveLength(1));
  expect(Service.calls[0]!.request.request).toMatchObject({ kind: 0 });
  expect(Service.calls[0]!.request.request.targets).toHaveLength(16);
  expect(Service.calls[0]!.request.request.targets.slice(0, 5)).toEqual([
    { motor_id: 1, field: 6, value: 45 },
    { motor_id: 1, field: 8, value: 100 },
    { motor_id: 1, field: 9, value: 20 },
    { motor_id: 1, field: 10, value: 3.14 },
    { motor_id: 1, field: 11, value: 3.14 },
  ]);
  expect(Service.calls[0]!.request.request.targets.slice(15, 16)).toEqual([
    { motor_id: 4, field: 6, value: 12 },
  ]);
  Service.calls[0]!.complete({
    result: { ...result(Service.calls[0]!.request.request.request_id, 1), completed_targets: 16 },
  });

  await vi.waitFor(() => expect(Service.calls).toHaveLength(2));
  expect(Service.calls[1]!.request.request).toMatchObject({
    kind: 0,
    targets: [
      { motor_id: 4, field: 8, value: 50 },
      { motor_id: 4, field: 9, value: 10 },
      { motor_id: 4, field: 10, value: 3.14 },
      { motor_id: 4, field: 11, value: 3.14 },
      { motor_id: 5, field: 6, value: 12 },
      { motor_id: 5, field: 8, value: 50 },
      { motor_id: 5, field: 9, value: 10 },
      { motor_id: 5, field: 10, value: 3.14 },
      { motor_id: 5, field: 11, value: 3.14 },
      { motor_id: 6, field: 6, value: 12 },
      { motor_id: 6, field: 8, value: 50 },
      { motor_id: 6, field: 9, value: 10 },
      { motor_id: 6, field: 10, value: 3.14 },
      { motor_id: 6, field: 11, value: 3.14 },
    ],
  });
  Service.calls[1]!.complete({
    result: { ...result(Service.calls[1]!.request.request.request_id, 1), completed_targets: 14 },
  });

  for (let idx = 0; idx < 6; idx++) {
    const callIdx = 2 + idx;
    const expectedId = idx + 1;
    await vi.waitFor(() => expect(Service.calls).toHaveLength(callIdx + 1));
    expect(Service.calls[callIdx]!.request.request).toMatchObject({
      kind: 1,
      command: 5,
      motor_id: expectedId,
    });
    Service.calls[callIdx]!.complete({
      result: { ...result(Service.calls[callIdx]!.request.request.request_id, 1), completed_targets: 1 },
    });
  }

  await vi.waitFor(() => expect(Service.calls).toHaveLength(9));
  expect(Service.calls[8]!.name).toBe("/motor/get_device_info");
  Service.calls[8]!.complete({
    info: {
      topology: [1, 2, 3, 4, 5, 6].map(id => ({
        motor_id: id, protocol: 1, model_name: id <= 3 ? "cerb_r58_101" : "cerb_r48_101", capability_flags: 9,
      })),
      params: [1, 2, 3, 4, 5, 6].map(id => ({
        motor_id: id, dev_init_state: 2, rec_pos_min: -1, rec_pos_max: 1,
        rec_vel_limit: 2, rec_torque_limit: 3, rec_safety: 0, rec_direction: 0,
        dev_pos_min: -1, dev_pos_max: 1, dev_vel_limit: 2, dev_torque_limit: 3,
        dev_safety: 0, dev_direction: 0,
        rec_t_max: id <= 3 ? 45 : 12, dev_t_max: id <= 3 ? 45 : 12,
        rec_node_id: id, dev_node_id: id,
        rec_kp_max: id <= 3 ? 100 : 50, dev_kp_max: id <= 3 ? 100 : 50,
        rec_kd_max: id <= 3 ? 20 : 10, dev_kd_max: id <= 3 ? 20 : 10,
        rec_p_max: 3.14, dev_p_max: 3.14,
        rec_v_max: 3.14, dev_v_max: 3.14,
      })),
    },
  });

  expect(await p).toBe(true);
  expect(store.results.get("paramResult").text).toContain("已一键下发默认量程并写入 Flash（6 台 CERB 电机");
  expect(store.results.get("paramResult").text).toContain("已跳过 1 台非 CERB 58/48 电机");
  ros.disconnect();
});

it("无 /control/status 或其已过期时仍允许设零与下发默认量程，仅新鲜主机忙态拦截", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  store.configSessionId = "9";
  store.motors.set(6, { topo: { motor_id: 6, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9, online: true } });
  store.controlStates = {
    seen: true, valid: true, at: Date.now(), sourceTimeNs: 9000000000, session: 9, sequence: 1,
    byId: new Map([
      [6, { motor_id: 6, online: true, control_lifecycle: 2, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 }],
    ]),
  };
  vi.stubGlobal("window", { confirm: () => true });

  // Case 1: /control/status 缺失
  store.commandStatus = { last: 0, data: null };
  expect(device.motorZeroError(6)).toBe("");
  expect(device.allMotorsZeroError([6])).toBe("");
  expect(device.motorDeviceParameterError(6)).toBe("");
  expect(device.globalMitScaleError([6])).toBe("");

  // Case 2: /control/status 已过期（例如反馈进程退出前遗留的 error/active 状态）
  store.commandStatus = {
    last: Date.now() - 5000,
    data: { mode: "error", active_controllers: ["follow_controller"], pending_goal_ids: [1] },
  };
  expect(device.motorZeroError(6)).toBe("");
  expect(device.allMotorsZeroError([6])).toBe("");
  expect(device.motorDeviceParameterError(6)).toBe("");
  expect(device.globalMitScaleError([6])).toBe("");

  // 一键设零可正常完成
  const pZero = device.setAllMotorsZero();
  await vi.waitFor(() => expect(Service.calls).toHaveLength(1));
  Service.calls[0]!.complete({ result: result(Service.calls[0]!.request.request.request_id, 1) });
  expect(await pZero).toBe(true);

  // 一键下发默认量程可正常完成
  const pMit = device.applyDefaultMitScalesToAllMotors();
  await vi.waitFor(() => expect(Service.calls).toHaveLength(2));
  Service.calls[1]!.complete({ result: { ...result(Service.calls[1]!.request.request.request_id, 1), completed_targets: 5 } });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(3));
  Service.calls[2]!.complete({ result: { ...result(Service.calls[2]!.request.request.request_id, 1), completed_targets: 1 } });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(4));
  Service.calls[3]!.complete({ info: { topology: [{ motor_id: 6, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9 }], params: [] } });
  expect(await pMit).toBe(true);

  // Case 3: 新鲜主机控制忙态仍应拦截
  store.commandStatus = {
    last: Date.now(),
    data: { mode: "error", active_controllers: ["follow_controller"], pending_goal_ids: [] },
  };
  expect(device.motorZeroError(6)).toContain("请先停止主机关节控制");
  expect(device.motorDeviceParameterError(6)).toContain("请先停止主机关节控制");
  ros.disconnect();
});

it("confirm 阻塞超过 2.5s 后等待最新 /motor/state 到达再完成默认量程下发", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  store.configSessionId = "9";
  store.commandStatus = { last: 0, data: null };
  store.motors.set(6, { topo: { motor_id: 6, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9, online: true } });
  store.controlStates = {
    seen: true, valid: true, at: Date.now(), sourceTimeNs: 9000000000, session: 9, sequence: 1,
    byId: new Map([
      [6, { motor_id: 6, online: true, control_lifecycle: 2, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 }],
    ]),
  };
  vi.stubGlobal("window", {
    confirm: () => {
      // 模拟用户阅读弹窗导致主线程阻塞，使现有快照暂时过期
      store.controlStates.at = Date.now() - 3000;
      setTimeout(() => {
        store.controlStates.at = Date.now();
      }, 60);
      return true;
    },
  });

  // 伪造 confirm 耗时 >= 300ms：通过 spy Date.now 仅在 confirm 调用期间推进时间
  const origNow = Date.now;
  let offset = 0;
  vi.spyOn(Date, "now").mockImplementation(() => origNow() + offset);
  vi.stubGlobal("window", {
    confirm: () => {
      const staleAt = origNow();
      store.controlStates.at = staleAt;
      offset = 3000;
      setTimeout(() => {
        store.controlStates.at = origNow() + offset;
      }, 60);
      return true;
    },
  });

  const pMit = device.applyDefaultMitScalesToAllMotors();
  await vi.waitFor(() => expect(Service.calls).toHaveLength(1));
  Service.calls[0]!.complete({ result: { ...result(Service.calls[0]!.request.request.request_id, 1), completed_targets: 5 } });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(2));
  Service.calls[1]!.complete({ result: { ...result(Service.calls[1]!.request.request.request_id, 1), completed_targets: 1 } });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(3));
  Service.calls[2]!.complete({ info: { topology: [{ motor_id: 6, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9 }], params: [] } });
  expect(await pMit).toBe(true);
  vi.restoreAllMocks();
  ros.disconnect();
});

it("全局设零与默认量程自动跳过 disabled_motor_ids，不因禁用电机的故障锁死全局操作", async () => {
  const { ros } = await connected();
  const { MODEL, store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  store.configSessionId = "9";
  store.commandStatus = { last: Date.now(), data: { mode: "stopped", active_controllers: [], pending_goal_ids: [] } };
  store.modelTransmissions = { model: MODEL, disabled_motor_ids: [2], groups: [] };
  store.transmissionStatus = { last: Date.now(), data: { model: MODEL, disabled_motor_ids: [3] } };
  store.motors.set(1, { topo: { motor_id: 1, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9, online: true } });
  store.motors.set(2, { topo: { motor_id: 2, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9, online: true } });
  store.motors.set(3, { topo: { motor_id: 3, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9, online: true } });
  store.motors.set(4, { topo: { motor_id: 4, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9, online: true } });
  store.controlStates = {
    seen: true, valid: true, at: Date.now(), sourceTimeNs: 9000000000, session: 9, sequence: 1,
    byId: new Map([
      [1, { motor_id: 1, online: true, control_lifecycle: 2, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 }],
      [2, { motor_id: 2, online: true, control_lifecycle: 2, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 }],
      [3, { motor_id: 3, online: true, control_lifecycle: 4, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 1, vendor_fault_code: 9, last_failure_reason: 0, policy_generation: 1 }],
      [4, { motor_id: 4, online: true, control_lifecycle: 2, execution_state: 1, policy_enabled: false, motion_enabled: false, state_age_ms: 5, unified_fault_code: 0, vendor_fault_code: 0, last_failure_reason: 0, policy_generation: 1 }],
    ]),
  };
  vi.stubGlobal("window", { confirm: () => true });

  expect(device.zeroEligibleMotorIds()).toEqual({ eligible: [1, 4], skipped: [], disabled: [2, 3] });
  expect(device.allMotorsZeroError()).toBe("");
  expect(device.globalMitTargetIds().eligible.map(e => e.id)).toEqual([1, 4]);
  expect(device.globalMitTargetIds().disabled).toEqual([2, 3]);
  expect(device.globalMitScaleError()).toBe("");

  const pZero = device.setAllMotorsZero();
  for (const [idx, expectedId] of [1, 4].entries()) {
    await vi.waitFor(() => expect(Service.calls).toHaveLength(idx + 1));
    expect(Service.calls[idx]!.request.request).toMatchObject({ kind: 1, command: 2, motor_id: expectedId });
    Service.calls[idx]!.complete({ result: result(Service.calls[idx]!.request.request.request_id, 1) });
  }
  expect(await pZero).toBe(true);
  expect(store.results.get("paramResult").text).toContain("已跳过 2 台配置禁用电机");

  const pMit = device.applyDefaultMitScalesToAllMotors();
  await vi.waitFor(() => expect(Service.calls).toHaveLength(3));
  expect(Service.calls[2]!.request.request.targets).toEqual([
    { motor_id: 1, field: 6, value: 45 },
    { motor_id: 1, field: 8, value: 100 },
    { motor_id: 1, field: 9, value: 20 },
    { motor_id: 1, field: 10, value: 3.14 },
    { motor_id: 1, field: 11, value: 3.14 },
    { motor_id: 4, field: 6, value: 12 },
    { motor_id: 4, field: 8, value: 50 },
    { motor_id: 4, field: 9, value: 10 },
    { motor_id: 4, field: 10, value: 3.14 },
    { motor_id: 4, field: 11, value: 3.14 },
  ]);
  Service.calls[2]!.complete({ result: { ...result(Service.calls[2]!.request.request.request_id, 1), completed_targets: 10 } });

  for (const [idx, expectedId] of [1, 4].entries()) {
    const callIdx = 3 + idx;
    await vi.waitFor(() => expect(Service.calls).toHaveLength(callIdx + 1));
    expect(Service.calls[callIdx]!.request.request).toMatchObject({ kind: 1, command: 5, motor_id: expectedId });
    Service.calls[callIdx]!.complete({ result: { ...result(Service.calls[callIdx]!.request.request.request_id, 1), completed_targets: 1 } });
  }
  await vi.waitFor(() => expect(Service.calls).toHaveLength(6));
  Service.calls[5]!.complete({
    info: {
      topology: [
        { motor_id: 1, protocol: 1, model_name: "cerb_r58_101", capability_flags: 9 },
        { motor_id: 4, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 },
      ],
      params: [],
    },
  });
  expect(await pMit).toBe(true);
  expect(store.results.get("paramResult").text).toContain("已跳过 2 台配置禁用电机");

  ros.disconnect();
});

it("setMotorNodeId 校验范围与 ID 冲突、发送 field=7 并刷新与切换选中电机", async () => {
  const { ros } = await connected();
  const { store } = await import("../src/core/store.ts");
  const device = await import("../src/core/device.ts");
  zeroReady(store);
  store.motors.set(2, { topo: { motor_id: 2, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 } });
  store.motors.set(5, { topo: { motor_id: 5, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 } });
  store.paramCache.set(2, { rec: { node_id: 2 }, dev: { node_id: 2 }, pick: { node_id: 2 }, state: 2, dirty: false, mask: 0 });
  store.selectedId = 2;
  store.configSessionId = "9";
  store.controlStates.session = 9;
  store.commandStatus = { last: Date.now(), data: { mode: "stopped", active_controllers: [], pending_goal_ids: [] } };
  vi.stubGlobal("window", { confirm: () => true });

  expect(await device.setMotorNodeId(2, 0)).toBe(false);
  expect(await device.setMotorNodeId(2, 65)).toBe(false);
  expect(await device.setMotorNodeId(2, 3.5)).toBe(false);
  expect(await device.setMotorNodeId(2, 5)).toBe(false);
  expect(store.results.get("paramResult").text).toContain("已被当前已发现电机占用");
  expect(Service.calls).toHaveLength(0);

  const pId = device.setMotorNodeId(2, 7);
  await vi.waitFor(() => expect(Service.calls).toHaveLength(1));
  expect(Service.calls[0]!.name).toBe("/motor/execute_config");
  expect(Service.calls[0]!.request.request).toMatchObject({
    kind: 0, targets: [{ motor_id: 2, field: 7, value: 7 }],
  });
  Service.calls[0]!.complete({ result: result(Service.calls[0]!.request.request.request_id, 1) });
  await vi.waitFor(() => expect(Service.calls).toHaveLength(2));
  expect(Service.calls[1]!.name).toBe("/motor/get_device_info");
  Service.calls[1]!.complete({
    info: {
      topology: [
        { motor_id: 5, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 },
        { motor_id: 7, protocol: 1, model_name: "cerb_r48_101", capability_flags: 9 },
      ],
      params: [{
        motor_id: 7, dev_init_state: 2, rec_pos_min: -1, rec_pos_max: 1,
        rec_vel_limit: 2, rec_torque_limit: 3, rec_safety: 0, rec_direction: 0,
        dev_pos_min: -1, dev_pos_max: 1, dev_vel_limit: 2, dev_torque_limit: 3,
        dev_safety: 0, dev_direction: 0, rec_t_max: 45, dev_t_max: 45, rec_node_id: 7, dev_node_id: 7,
        rec_kp_max: 100, dev_kp_max: 100, rec_kd_max: 20, dev_kd_max: 20,
        rec_p_max: 3.14, dev_p_max: 3.14, rec_v_max: 3.14, dev_v_max: 3.14,
      }],
    },
  });
  expect(await pId).toBe(true);
  expect(store.selectedId).toBe(7);
  expect(store.paramCache.has(2)).toBe(false);
  expect(store.paramCache.has(7)).toBe(true);
  expect(store.results.get("paramResult").text).toContain("电机 2 ID 已修改为 7 并回读核验");

  ros.disconnect();
});

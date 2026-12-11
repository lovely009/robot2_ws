import { test, expect, type Page } from "@playwright/test";
import { installBffRouteMock } from "./helpers/bff_mock";

function makeUrdf(jointNames: string[]): string {
  const links = ['<link name="base_link"/>', ...jointNames.map((n) => `<link name="${n}_link"/>`)].join("");
  const joints = jointNames
    .map(
      (n) =>
        `<joint name="${n}" type="revolute"><parent link="base_link"/><child link="${n}_link"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>`,
    )
    .join("");
  return `<robot name="control_fixture">${links}${joints}</robot>`;
}

async function setupControlFixture(page: Page, jointCount = 1) {
  const errors: string[] = [];
  page.on("pageerror", (e) => errors.push(e.message));
  const jointNames = jointCount === 1
    ? ["elbow"]
    : ["elbow", ...Array.from({ length: jointCount - 1 }, (_, i) => `unplugged_${i + 2}`)];

  await page.route("**/robot_sim/models/control_fixture/urdf/control_fixture.urdf", (route) =>
    route.fulfill({ contentType: "text/xml", body: makeUrdf(jointNames) }),
  );

  const groups = jointNames.map((name, idx) => ({
    name,
    motors: [{ id: idx + 1 }],
    joints: [name],
  }));

  const controlStatus = {
    model: "control_fixture",
    joint_names: ["elbow"],
    mode: "trajectory",
    reason: "ok",
    reject: "",
    output_topic: "/motor/command",
    trajectory_output_topic: "/host_control/trajectory_controller/follow_joint_trajectory",
    feedback_fresh: true,
    controllers_ready: true,
    active_controllers: [],
    gravity_enabled: true,
    effort_gain: 0.8,
  };

  const transmissionStatus = {
    model: "control_fixture",
    joint_names: ["elbow"],
    joint_limits: { elbow: { lower: -1, upper: 1 } },
    trajectory_enabled: true,
    last_error: "",
  };

  const now = Date.now();
  const mock = await installBffRouteMock(page, {
    controlMode: "bench",
    robotModel: "control_fixture",
    models: ["control_fixture"],
    transmissions: {
      model: "control_fixture",
      policy_defaults: { 1: { kp: 30, kd: 1 } },
      groups,
    },
    fixtures: {
      "/motor/state": {
        schema_version: 8,
        session_id: 7001,
        sync_time_ns: now * 1e6,
        sequence: 1,
        motors: [
          {
            motor_id: 1,
            online: true,
            control_lifecycle: 3,
            execution_state: 1,
            policy_enabled: true,
            motion_enabled: false,
            state_age_ms: 5,
            unified_fault_code: 0,
            vendor_fault_code: 0,
            last_failure_reason: 0,
            policy_generation: 1,
          },
        ],
      },
      "/motor/motion": {
        states: [{ motor_id: 1, position: 0.1, velocity: 0, effort: 0, state_age_ms: 5 }],
      },
      "/joint_states": { name: ["elbow"], position: [0.1], velocity: [0], effort: [0] },
      "/control/status": controlStatus,
      "/robot_transmission/status": transmissionStatus,
      "/bench/status": {
        agent: { state: "stopped" },
        simulation: { state: "stopped" },
        motor_backend: { state: "stopped" },
      },
    },
    onWsConnect: () => {
      let seq = 1;
      const timer = setInterval(() => {
        mock.sendTelemetry("/motor/state", {
          schema_version: 8,
          session_id: 7001,
          sync_time_ns: Date.now() * 1e6,
          sequence: ++seq,
          motors: [
            {
              motor_id: 1,
              online: true,
              control_lifecycle: 3,
              execution_state: 1,
              policy_enabled: true,
              motion_enabled: false,
              state_age_ms: 5,
              unified_fault_code: 0,
              vendor_fault_code: 0,
              last_failure_reason: 0,
              policy_generation: 1,
            },
          ],
        });
        mock.sendTelemetry("/joint_states", {
          name: ["elbow"],
          position: [0.1],
          velocity: [0],
          effort: [0],
        });
        mock.sendTelemetry("/robot_transmission/status", transmissionStatus);
      }, 150);
      page.once("close", () => clearInterval(timer));
      return true;
    },
  });

  await page.goto("/workbench/#/run");
  const unlock = page.locator("#jointSliderUnlock");
  await expect(unlock).toBeEnabled();
  await unlock.check();
  return { errors, mock, controlStatus, transmissionStatus };
}

test("关节门禁拒绝旧模型、缺少同组关节和过期控制状态", async ({ page }) => {
  const { errors, mock, controlStatus } = await setupControlFixture(page);
  const send = page.locator('[data-joint="elbow"] input[type="range"]');
  await expect(send).toBeEnabled();

  for (const patch of [{ model: "old_arm" }, { joint_names: [] }]) {
    mock.sendTelemetry("/control/status", { ...controlStatus, ...patch });
    await expect(send).toBeDisabled();
  }

  // Simulate stale commandStatus (> 2500ms)
  await page.evaluate(() => {
    const wb = (window as any).__workbench;
    wb.store.commandStatus = { last: Date.now() - 3500, data: wb.store.commandStatus.data };
    wb.markDirty(wb.DIRTY.COMMAND);
  });
  await expect(send).toBeDisabled();

  expect(mock.publishes.filter((p) => p.topic === "/control/joint_target")).toEqual([]);
  expect(errors).toEqual([]);
});

test("滑块提交连续位置目标，由主机生成平滑指令", async ({ page }) => {
  const { errors, mock } = await setupControlFixture(page);
  const slider = page.locator('[data-joint="elbow"] input[type="range"]');
  await expect(slider).toBeEnabled();
  await slider.evaluate((element: HTMLInputElement) => {
    element.value = "0.3";
    element.dispatchEvent(new Event("input", { bubbles: true }));
  });
  await expect
    .poll(() => mock.publishes.filter((p) => p.topic === "/control/joint_target").length)
    .toBe(1);
  const pub = mock.publishes.find((p) => p.topic === "/control/joint_target")!;
  expect(pub.msg.name).toEqual(["elbow"]);
  expect(pub.msg.position).toEqual([0.3]);
  expect(pub.msg.velocity ?? []).toEqual([]);
  expect(pub.msg).not.toHaveProperty("points");
  expect(errors).toEqual([]);
});

test("HIL 动态限位更新保留合法拖动目标，端点只读且零范围锁定", async ({ page }) => {
  const { errors, mock, transmissionStatus } = await setupControlFixture(page);
  const row = page.locator('[data-joint="elbow"]');
  const slider = row.locator('input[type="range"]');
  const lower = row.locator('[data-bound="lower"]');
  await expect(lower).toBeEnabled();

  Object.assign(transmissionStatus, {
    dynamic_joint_names: ["elbow"],
    joint_limits: { elbow: { lower: -0.2, upper: 0.3 } },
  });
  mock.sendTelemetry("/robot_transmission/status", transmissionStatus);

  await expect(lower).toHaveText("-0.200");
  await expect(row.locator('[data-bound="upper"]')).toHaveText("0.300");
  await expect(lower).toHaveAttribute("title", /耦合碰撞|交集/);
  await expect(slider).toBeEnabled();
  await expect(slider).toHaveAttribute("min", "-0.2");
  await expect(slider).toHaveAttribute("max", "0.3");

  await slider.evaluate((element: HTMLInputElement) => {
    element.value = "0.2";
    element.dispatchEvent(new Event("input", { bubbles: true }));
  });

  Object.assign(transmissionStatus, {
    joint_limits: { elbow: { lower: -0.1, upper: 0.25 } },
  });
  mock.sendTelemetry("/robot_transmission/status", transmissionStatus);
  await expect(slider).toHaveAttribute("max", "0.25");
  await expect(slider).toHaveValue("0.2");

  Object.assign(transmissionStatus, {
    joint_limits: { elbow: { lower: 0, upper: 0 } },
  });
  mock.sendTelemetry("/robot_transmission/status", transmissionStatus);
  await expect(slider).toBeDisabled();
  await expect(slider).toHaveAttribute("title", /锁定/);

  expect(
    mock.services.filter(
      (s) =>
        s.service.endsWith("set_parameters_atomically")
        && !s.service.startsWith("/bench_manager/"),
    ),
  ).toEqual([]);
  expect(errors).toEqual([]);
});

test("18关节模型仅接入一个完整组时，只开放该关节", async ({ page }) => {
  const { errors } = await setupControlFixture(page, 18);
  await expect(page.locator("#sumJoints")).toHaveText("1/18 关节");
  await expect(page.locator("#jointSliderUnlock")).toBeEnabled();
  await expect(page.locator('[data-joint="elbow"] input[type="range"]')).toBeEnabled();
  await expect(page.locator('[data-joint="unplugged_2"] input[type="range"]')).toBeDisabled();
  expect(errors).toEqual([]);
});

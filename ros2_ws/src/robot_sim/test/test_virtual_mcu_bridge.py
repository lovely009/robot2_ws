"""虚拟 MCU 协议桥与混合执行器 MuJoCo 桥的单元测试（无硬件、无 GUI）。"""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest


def _load_virtual_mcu_module():
    script = Path(__file__).resolve().parents[1] / "scripts" / "virtual_mcu_bridge.py"
    spec = importlib.util.spec_from_file_location("virtual_mcu_bridge_test", script)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _robot2_paths() -> tuple[Path, Path, Path]:
    base = (
        Path(__file__).resolve().parents[2]
        / "robot_description"
        / "models"
        / "robot2"
        / "config"
    )
    return (
        base / "motor_driver.simulation.yaml",
        base / "motor_driver.yaml",
        base / "simulation_topology.yaml",
    )


def _load_virtual_neck_module():
    script = Path(__file__).resolve().parents[1] / "scripts" / "virtual_neck_bridge.py"
    spec = importlib.util.spec_from_file_location("virtual_neck_bridge_test", script)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_virtual_mcu_core_loads_robot2_pure_37_can() -> None:
    pytest.importorskip("robot_transmission")
    vmod = _load_virtual_mcu_module()
    sim_drv, full_drv, topo = _robot2_paths()

    core = vmod.VirtualMcuCore(
        sim_driver_file=sim_drv,
        full_driver_file=full_drv,
        topology_file=topo,
        session_id=4242,
    )
    assert core.session_id == 4242
    assert len(core.motors) == 37
    assert not hasattr(core, "has_neck")
    assert len(core.command_joint_names) == 37

    # 未收到 /joint_states 前无反馈
    assert not core.has_feedback()
    names = list(core.command_joint_names)
    pos = [0.0] * len(names)
    vel = [0.0] * len(names)
    eff = [0.0] * len(names)
    # motor_09 (left_shoulder_roll) 在 transmissions.simulation.yaml 中 actuator_reduction = -1
    idx_m9 = names.index("left_shoulder_roll")
    pos[idx_m9] = 0.25
    assert core.update_joint_states(names, pos, vel, eff, now_mono=10.0)
    assert core.has_feedback()
    assert math.isclose(core.motors[9].pos_fb, -0.25, abs_tol=1e-6)

    # 未使能时 37 路电机输出均为 0 力矩
    out = core.compute_plant_command(now_mono=10.01)
    assert len(out) == 37
    assert all(out[i] == 0.0 for i in range(37))

    # 开启首次使能前台架托持（standby_hold=True）时，位移偏离初态会产生托持恢复力矩，
    # 且首次使能后托持永久释放，后续失能回归 0 力矩。
    core_hold = vmod.VirtualMcuCore(
        sim_driver_file=sim_drv,
        full_driver_file=full_drv,
        topology_file=topo,
        session_id=4243,
        standby_hold=True,
    )
    core_hold.update_joint_states(names, [0.0] * len(names), vel, eff, now_mono=10.0)
    pos_droop = [0.0] * len(names)
    pos_droop[names.index("left_shoulder_pitch")] = 0.2
    core_hold.update_joint_states(names, pos_droop, vel, eff, now_mono=10.1)
    out_hold = core_hold.compute_plant_command(now_mono=10.11)
    assert out_hold[names.index("left_shoulder_pitch")] < -1.0
    assert core_hold.motors[8].applied_torque_nm == 0.0
    core_hold.apply_policy(
        session_id=4243,
        targets=[{"motor_id": 8, "enabled": True, "kp": 30.0, "kd": 1.0, "max_spring_torque_nm": 0.0}],
    )
    core_hold.apply_policy(
        session_id=4243,
        targets=[{"motor_id": 8, "enabled": False, "kp": 0.0, "kd": 0.0, "max_spring_torque_nm": 0.0}],
    )
    assert core_hold.compute_plant_command(now_mono=10.12)[names.index("left_shoulder_pitch")] == 0.0


def test_virtual_mcu_policy_spring_budget_zero_gravity_and_soft_stop() -> None:
    pytest.importorskip("robot_transmission")
    vmod = _load_virtual_mcu_module()
    sim_drv, full_drv, topo = _robot2_paths()

    core = vmod.VirtualMcuCore(
        sim_driver_file=sim_drv,
        full_driver_file=full_drv,
        topology_file=topo,
        session_id=777,
    )
    names = list(core.command_joint_names)
    pos = [0.0] * len(names)
    vel = [0.0] * len(names)
    eff = [0.0] * len(names)
    idx_m8 = names.index("left_shoulder_pitch")
    idx_m9 = names.index("left_shoulder_roll")
    vel[idx_m8] = 0.5
    core.update_joint_states(names, pos, vel, eff, now_mono=1.0)

    # 错误 session 被拒绝
    bad = core.apply_policy(
        session_id=999,
        targets=[{"motor_id": 8, "enabled": True, "kp": 30.0, "kd": 1.0, "max_spring_torque_nm": 1.5}],
    )
    assert bad["accepted"] is False

    # 正常使能（带独立弹簧限幅 1.5 Nm）
    ok = core.apply_policy(
        session_id=777,
        targets=[
            {"motor_id": 8, "enabled": True, "kp": 30.0, "kd": 1.0, "max_spring_torque_nm": 1.5},
            {"motor_id": 9, "enabled": True, "kp": 30.0, "kd": 1.0, "max_spring_torque_nm": 0.0},
        ],
    )
    assert ok["accepted"] is True
    assert ok["policy_generation"] == 1
    assert ok["request_id"] == 1
    assert ok["intent_id"].startswith("vsim-")

    # 下发 MIT 命令：m8 位差 1.0 rad -> kp*err=30 被弹簧上限 1.5 截断，+ kd*(0-0.5)=-0.5 + tau_ff=2.0 -> 3.0 Nm
    # m9 actuator_reduction = -1：电机侧正向 3.0 Nm 映射到 MJCF 关节侧应为 -3.0 Nm
    assert core.apply_motor_command(
        session_id=777,
        sequence=1,
        targets=[
            {"motor_id": 8, "position": 1.0, "velocity": 0.0, "effort": 2.0},
            {"motor_id": 9, "position": 0.1, "velocity": 0.0, "effort": 0.0},
        ],
        now_mono=1.02,
    )
    out = core.compute_plant_command(now_mono=1.03)
    assert math.isclose(out[idx_m8], 3.0, abs_tol=1e-5)
    assert math.isclose(out[idx_m9], -3.0, abs_tol=1e-5)

    # 零重力切换（kp=0, kd=0.3, max_spring_torque_nm=-1 保持原值 1.5）
    zg = core.apply_policy(
        session_id=777,
        targets=[{"motor_id": 8, "enabled": True, "kp": 0.0, "kd": 0.3, "max_spring_torque_nm": -1.0}],
    )
    assert zg["accepted"] is True
    assert math.isclose(core.motors[8].max_spring_torque_nm, 1.5, abs_tol=1e-6)
    out_zg = core.compute_plant_command(now_mono=1.04)
    # kp=0 -> 纯前馈 2.0 + 阻尼 0.3*(0-0.5) = 1.85 Nm
    assert math.isclose(out_zg[idx_m8], 1.85, abs_tol=1e-5)

    # /control/stop 触发软停：仅阻尼制动，无弹簧与前馈
    core.apply_stop()
    assert core.stop_generation == 1
    out_stop = core.compute_plant_command(now_mono=1.05)
    assert math.isclose(out_stop[idx_m8], -0.15, abs_tol=1e-5)

    # 显式失能：generation/request_id 均为 0，输出清零
    dis = core.apply_policy(
        session_id=0,
        targets=[{"motor_id": 8, "enabled": False, "kp": 0.0, "kd": 0.0, "max_spring_torque_nm": 0.0}],
    )
    assert dis["accepted"] is True
    assert dis["policy_generation"] == 0
    assert dis["request_id"] == 0
    out_dis = core.compute_plant_command(now_mono=1.06)
    assert out_dis[idx_m8] == 0.0


def test_virtual_neck_bridge_service_rbf_roundtrip_and_estop_unload() -> None:
    pytest.importorskip("robot_transmission")
    nmod = _load_virtual_neck_module()
    neck_yaml = _robot2_paths()[0].parent / "neck.yaml"

    core = nmod.VirtualNeckCore(neck_yaml, session_id=101)
    assert list(core.joints) == ["neck_yaw", "neck_pitch", "neck_roll"]
    assert core.update_joint_states(["neck_yaw", "neck_pitch", "neck_roll"], [0.0, 0.0, 0.0], now_mono=2.0)

    # 使能全部 8 路颈部舵机
    resp = core.handle_service(op=1, servo_id=0, axis_mask=0xFF)
    assert resp["status"] == 0
    assert resp["enabled_mask"] == 0xFF

    # 反算目标 (yaw=0.15, pitch=-0.10, roll=0.05) 对应的 8 舵机 raw 并闭环
    cmd_raw = list(core.neck_config.model.joint_positions_to_raw({
        "neck_yaw": 0.15,
        "neck_pitch": -0.10,
        "neck_roll": 0.05,
    }))
    assert core.apply_command(session_id=101, axis_mask=0xFF, position_raw=cmd_raw, sequence=5, now_mono=2.05)
    # 重复或回退序号必须被拒收（与 STM32 neck_bridge 一致）
    assert not core.apply_command(session_id=101, axis_mask=0xFF, position_raw=cmd_raw, sequence=5, now_mono=2.06)
    enabled, targets = core.compute_neck_targets()
    assert enabled is True
    assert math.isclose(targets["neck_yaw"], 0.15, abs_tol=5e-3)
    assert math.isclose(targets["neck_pitch"], -0.10, abs_tol=5e-3)
    assert math.isclose(targets["neck_roll"], 0.05, abs_tol=5e-3)

    # /control/stop 必须与 STM32 真机一致：立即 8 轴卸力（enabled_mask == 0）且输出显式禁用标记
    core.apply_stop()
    assert core.enabled_mask == 0
    assert core.has_command is False
    en_stop, tgt_stop = core.compute_neck_targets()
    assert en_stop is False
    assert all(math.isnan(v) for v in tgt_stop.values())


def test_mujoco_effort_bridge_handles_mixed_torque_and_position_actuators(tmp_path, monkeypatch) -> None:
    pytest.importorskip("mujoco")
    pytest.importorskip("rclpy")
    scripts = Path(__file__).resolve().parents[1] / "scripts"
    monkeypatch.syspath_prepend(str(scripts))
    spec = importlib.util.spec_from_file_location("mixed_bridge_test", scripts / "mujoco_effort_bridge.py")
    bridge = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(bridge)

    xml_path = tmp_path / "mixed.xml"
    xml_path.write_text(
        """<mujoco>
          <worldbody>
            <body><joint name="arm_j" type="hinge"/><geom type="sphere" size="0.1"/></body>
            <body><joint name="neck_j" type="hinge"/><geom type="sphere" size="0.1"/></body>
          </worldbody>
          <actuator>
            <motor name="m1" joint="arm_j" ctrllimited="true" ctrlrange="-10 10"/>
            <position name="p1" joint="neck_j" kp="20" kv="1.0" ctrlrange="-0.5 0.5"/>
          </actuator>
        </mujoco>""",
        encoding="utf-8",
    )
    params = {"mujoco_model": str(xml_path), "headless": True, "joint_names": "arm_j,neck_j"}
    monkeypatch.setattr(bridge.Node, "__init__", lambda *args: None)
    monkeypatch.setattr(
        bridge.Node,
        "declare_parameter",
        lambda self, name, default: SimpleNamespace(value=params.get(name, default)),
    )
    monkeypatch.setattr(bridge.Node, "create_subscription", lambda *args: Mock())
    monkeypatch.setattr(bridge.Node, "create_publisher", lambda *args: Mock())
    monkeypatch.setattr(bridge.Node, "create_timer", lambda *args: None)
    monkeypatch.setattr(bridge.Node, "get_logger", lambda self: Mock())

    node = bridge.MujocoEffortBridge()
    assert node.command_is_position == [False, True]
    node._apply_effort(np.array([4.0, 0.8]))
    assert math.isclose(float(node.data.ctrl[0]), 4.0, abs_tol=1e-6)
    # 位置执行器被 ctrlrange [-0.5, 0.5] 裁剪
    assert math.isclose(float(node.data.ctrl[1]), 0.5, abs_tol=1e-6)

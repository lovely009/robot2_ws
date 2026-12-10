"""无硬件端到端测试：SLCAN MIT 指令 → 简易力矩换算 → MuJoCo 力矩闭环与协议反馈。"""

from __future__ import annotations

import math
import os
import pty
import select
import signal
import struct
import subprocess
import sys
import termios
import time
from pathlib import Path

import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

TOOLS_DIR = Path(__file__).resolve().parents[1] / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))
import fdcan_motor_sim as fsim  # noqa: E402


def _encode_cerb_mit(
    pos_rad: float,
    vel_rad_s: float,
    kp: float,
    kd: float,
    tau_nm: float,
    *,
    enabled: bool = True,
    pos_lim: float = 3.14,
    vel_lim: float = 3.14,
    kp_lim: float = 2500.0,
    kd_lim: float = 500.0,
    tau_lim: float = 300.0,
) -> bytes:
    def sym(val: float, lim: float, bits: int) -> int:
        mx = (1 << bits) - 1
        return max(0, min(mx, int(round(((val + lim) / (2.0 * lim)) * mx))))

    def uns(val: float, lim: float, bits: int) -> int:
        mx = (1 << bits) - 1
        return max(0, min(mx, int(round((val / lim) * mx))))

    p = sym(pos_rad, pos_lim, 16)
    v = sym(vel_rad_s, vel_lim, 12)
    kp_c = uns(kp, kp_lim, 12)
    kd_c = uns(kd, kd_lim, 12)
    t = sym(tau_nm, tau_lim, 12)
    b = bytearray(12)
    b[0] = (0x80 if enabled else 0x00) | 0x0C
    b[1] = (p >> 8) & 0xFF
    b[2] = p & 0xFF
    b[3] = (v >> 4) & 0xFF
    b[4] = ((v & 0x0F) << 4) | ((kp_c >> 8) & 0x0F)
    b[5] = kp_c & 0xFF
    b[6] = (kd_c >> 4) & 0xFF
    b[7] = ((kd_c & 0x0F) << 4) | ((t >> 8) & 0x0F)
    b[8] = t & 0xFF
    return bytes(b)


def _encode_vaxor_mit(
    pos_joint_rad: float,
    vel_joint_rad_s: float,
    kp_wire: float,
    kd_wire: float,
    iq_a: float,
) -> bytes:
    kp_raw = int(round(kp_wire / fsim.VAXOR_KP_SCALE))
    kd_raw = int(round(kd_wire / fsim.VAXOR_KD_SCALE))
    return (
        fsim.vaxor_pos_code(pos_joint_rad * fsim.VAXOR_GEAR_RATIO)
        + fsim.vaxor_vel_code(vel_joint_rad_s * fsim.VAXOR_GEAR_RATIO)
        + kp_raw.to_bytes(2, "little", signed=False)
        + kd_raw.to_bytes(2, "little", signed=False)
        + fsim.vaxor_cur_code(iq_a)
    )


def test_slcan_mit_to_mujoco_torque_closed_loop(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    master_fd, slave_fd = pty.openpty()
    for fd in (master_fd, slave_fd):
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] |= termios.CS8
        attrs[3] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    slave_path = os.ttyname(slave_fd)

    monkeypatch.setenv("ROS_DOMAIN_ID", "227")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    env = dict(os.environ)
    log_path = tmp_path / "launch.log"
    sock_path = tmp_path / "sim.sock"

    log_file = log_path.open("w", encoding="utf-8")
    proc = subprocess.Popen(
        [
            "ros2",
            "launch",
            "robot_sim",
            "simulation.launch.py",
            "controller_mode:=firmware",
            "transport:=slcan",
            f"sim_tty:={slave_path}",
            f"sim_control_socket:={sock_path}",
            "backend:=mujoco",
            "model:=full_body_robot",
            "headless:=true",
            "start_web_host:=false",
            "start_micro_ros_agent:=false",
            "start_host_control:=false",
        ],
        env=env,
        stdout=log_file,
        stderr=subprocess.STDOUT,
        preexec_fn=os.setsid,
    )

    rclpy.init()
    node = Node("test_mujoco_mit_torque_loop")
    latest_js: dict[str, tuple[float, float, float]] = {}
    latest_effort: list[float] | None = None

    qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )

    def on_js(msg: JointState) -> None:
        for i, name in enumerate(msg.name):
            latest_js[name] = (
                msg.position[i] if i < len(msg.position) else 0.0,
                msg.velocity[i] if i < len(msg.velocity) else 0.0,
                msg.effort[i] if i < len(msg.effort) else 0.0,
            )

    def on_eff(msg: Float64MultiArray) -> None:
        nonlocal latest_effort
        latest_effort = list(msg.data)

    node.create_subscription(JointState, "/joint_states", on_js, qos)
    node.create_subscription(Float64MultiArray, "/arm_effort_controller/commands", on_eff, 10)

    rx_buf = bytearray()
    rx_frames: list[tuple[int, bytes, bool]] = []
    slcan_opened = False

    def poll_pty() -> None:
        nonlocal slcan_opened
        while True:
            ready, _, _ = select.select([master_fd], [], [], 0.0)
            if not ready:
                break
            chunk = os.read(master_fd, 4096)
            if not chunk:
                break
            rx_buf.extend(chunk)
            while b"\r" in rx_buf:
                idx = rx_buf.index(b"\r")
                line = bytes(rx_buf[:idx]).decode("ascii", errors="ignore").strip()
                del rx_buf[: idx + 1]
                if line == "O":
                    slcan_opened = True
                parsed = fsim.parse_slcan(line)
                if parsed:
                    rx_frames.append(parsed)

    def send_can(can_id: int, payload: bytes, *, is_fd: bool = True, brs: bool = True) -> None:
        os.write(master_fd, fsim.slcan_line(can_id, payload, is_fd, brs))

    def spin_for(sec: float) -> None:
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            rclpy.spin_once(node, timeout_sec=0.01)
            poll_pty()

    try:
        # 1. 等待 ROS 桥与 SLCAN 总线就绪（以首个 SYNC 换回 CERB 反馈 0x301 为准）
        t0 = time.monotonic()
        while time.monotonic() - t0 < 12.0:
            if slcan_opened:
                send_can(0x080, b"", is_fd=False, brs=False)
            rclpy.spin_once(node, timeout_sec=0.05)
            poll_pty()
            if (
                slcan_opened
                and "waist_yaw" in latest_js
                and latest_effort is not None
                and any(f[0] == 0x301 for f in rx_frames)
            ):
                break
        assert slcan_opened, f"SLCAN simulator did not open PTY (log: {log_path})"
        assert "waist_yaw" in latest_js and latest_effort is not None, f"Bridge not ready (log: {log_path})"
        assert any(f[0] == 0x301 for f in rx_frames), f"No CERB SYNC feedback received (log: {log_path})"
        assert len(latest_effort) == 37

        # 使能 VAXOR 13 (left_wrist_flange_proximal, actuator_reduction=+1)
        send_can(0x502 + 4 * 13, bytes([1, 0, 0, 0, 0, 0, 0, 0]), is_fd=False, brs=False)
        spin_for(0.05)
        rx_frames.clear()

        # 2. 纯前馈：核对符号、单位、单次方向变换与协议反馈
        for _ in range(15):
            send_can(0x080, b"", is_fd=False, brs=False)
            send_can(0x110 | 1, _encode_cerb_mit(0.0, 0.0, 0.0, 0.0, 5.0))
            send_can(0x110 | 2, _encode_cerb_mit(0.0, 0.0, 0.0, 0.0, 5.0))
            send_can(0x501 + 4 * 13, _encode_vaxor_mit(0.0, 0.0, 0.0, 0.0, 0.5))
            spin_for(0.02)

        assert latest_effort[0] == pytest.approx(5.05, abs=0.15)
        assert latest_effort[1] == pytest.approx(5.05, abs=0.15)
        assert latest_effort[12] == pytest.approx(0.6825, abs=0.05)
        assert latest_js["waist_yaw"][2] == pytest.approx(latest_effort[0], abs=0.1)
        assert latest_js["waist_flange_plus_x"][2] == pytest.approx(latest_effort[1], abs=0.1)
        assert latest_js["left_wrist_flange_proximal"][2] == pytest.approx(latest_effort[12], abs=0.05)

        cerb1_fb = [f for f in rx_frames if f[0] == 0x301]
        cerb2_fb = [f for f in rx_frames if f[0] == 0x302]
        vax13_fb = [f for f in rx_frames if f[0] == 0x701 + 4 * 13]
        assert cerb1_fb and cerb2_fb and vax13_fb
        _, _, iq1_raw = struct.unpack(">hhh", cerb1_fb[-1][1][0:6])
        assert iq1_raw * fsim.CERB_CURRENT_CODE_A == pytest.approx(1.0, abs=0.05)
        assert fsim.vaxor_decode_current(vax13_fb[-1][1][8:10]) == pytest.approx(0.5, abs=0.03)

        # 3. 物理峰值力矩饱和：超限前馈须被钳位到型号峰值（R58=45 Nm，VAXOR=1.8 Nm）
        for _ in range(10):
            send_can(0x080, b"", is_fd=False, brs=False)
            send_can(0x110 | 1, _encode_cerb_mit(0.0, 0.0, 0.0, 0.0, 100.0))
            send_can(0x501 + 4 * 13, _encode_vaxor_mit(0.0, 0.0, 0.0, 0.0, 2.0))
            spin_for(0.02)
        assert latest_effort[0] == pytest.approx(45.0, abs=0.1)
        assert latest_js["waist_yaw"][2] == pytest.approx(45.0, abs=0.1)
        assert latest_effort[12] == pytest.approx(1.8, abs=0.02)
        assert latest_js["left_wrist_flange_proximal"][2] == pytest.approx(1.8, abs=0.02)

        # 4. PD 双向力矩符号：在当前执行器位置两侧分别给目标（kd=0），验证力矩反向
        def pd_efforts(delta_act_rad: float) -> tuple[float, float]:
            # m2 (red=+1): act_pos = +joint_pos; m13 (red=+1): act_pos = +joint_pos
            m2_tgt = latest_js["waist_flange_plus_x"][0] + delta_act_rad
            m13_tgt = latest_js["left_wrist_flange_proximal"][0] + delta_act_rad
            for _ in range(3):
                send_can(0x080, b"", is_fd=False, brs=False)
                send_can(0x110 | 2, _encode_cerb_mit(m2_tgt, 0.0, 40.0, 0.0, 0.0))
                send_can(0x501 + 4 * 13, _encode_vaxor_mit(m13_tgt, 0.0, 0.008, 0.0, 0.0))
                spin_for(0.02)
            return latest_effort[1], latest_effort[12]

        eff2_pos, eff13_pos = pd_efforts(+0.5)
        eff2_neg, eff13_neg = pd_efforts(-0.5)
        assert eff2_pos > 1.0 and eff2_neg < -1.0, (eff2_pos, eff2_neg)
        assert eff13_pos > 0.1 and eff13_neg < -0.1, (eff13_pos, eff13_neg)
        assert all(math.isfinite(x) for x in latest_effort)

        # 5. 断流超时（>0.5s）清零
        spin_for(0.8)
        assert latest_effort[0] == pytest.approx(0.0, abs=1e-6)
        assert latest_effort[1] == pytest.approx(0.0, abs=1e-6)
        assert latest_effort[12] == pytest.approx(0.0, abs=1e-6)
        assert latest_js["waist_yaw"][2] == pytest.approx(0.0, abs=1e-6)
        assert latest_js["waist_flange_plus_x"][2] == pytest.approx(0.0, abs=1e-6)
        assert latest_js["left_wrist_flange_proximal"][2] == pytest.approx(0.0, abs=1e-6)
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=5)
        except Exception:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        log_file.close()
        os.close(master_fd)
        os.close(slave_fd)
        node.destroy_node()
        rclpy.try_shutdown()

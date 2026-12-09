#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FDCAN 台架电机模拟器（默认 4 节点：CERB 1=R58、2-4=R48）。

主机可经创芯 USB-CAN FD、CANable2（SLCAN 串口）或 Linux CAN-FD SocketCAN 接口，在控制板物理
电机总线上模拟电机，用于验证「固件 motor runtime ⇄ micro-ROS 话题」全通路。
总线上无真机。SLCAN 仲裁段 1M（S8）、数据段 5M；SocketCAN 位率由系统预先配置。
CANable2 的数据位率索引按 V 查询自动选择；
**两只已知版本（自定义 16e7497-dirty 与上游 b158aa7）的 5Mbps 索引都是 Y5**
（2026-10-12 实测修正了 16e7497-dirty=Y7 的旧说法，判据见 SLCAN_VERSION_DATA_BITRATE）。
也可通过 --data-bitrate-index 显式覆盖。

线协议字节布局严格对齐固件：
  micro_ros_firmware/lib/motor/src/motor_protocol.c
  micro_ros_firmware/lib/motor/src/{cerb,vaxor}_adapter.c

上行（本脚本 → 固件）：
  CERB  feedback  0x300+id        FD/BRS 12B 大端：deg(32768/180 count/°) / rpm / mA，
                                    data[11] bit5=0（故障位）；由 0x080 SYNC 或 0x210/0x110+id MIT 触发
  VAXOR status    0x702+4*id      FD/BRS 20B 小端（见 motor_protocol_pack_vaxor_status）
  VAXOR reply     0x701+4*id      FD/BRS 12B，收到 0x501+4*id MIT 命令后逐帧应答

上行（本脚本 → 固件，身份识别应答）：
  CERB  SDO 应答 0x580+id        FD/BRS 8B；0x1008 分段上传（41 → 000 t nnn c）
        ——固件发现建档后读 0x1008 自报身份串并按串绑定型号，本脚本按
        --cerb-r58 分配 R58LITE_V2 / R48LITE_V2

下行（固件 → 本脚本，仅记录/驱动趋近）：
  CERB  SYNC 0x080（FD+BRS 0B，默认 20ms）；MIT 0x110+id（FD 12B）/多轴 0x210（FD 64B）
  CERB  SDO 请求 0x600+id（FD 8B；40 08 10 00 上传发起 → 60/70 取分段）
  VAXOR 控制 0x502+4*id（经典 8B）；MIT 0x501+4*id（FD 12B）

用法：
  # 多路：bus=MCU 索引，device/channel=创芯设备及通道索引，ids=* 接收其余节点
  python3 fdcan_motor_sim.py --cerb 1,2 --channels '[{"bus":0,"transport":"usbcanfd","device":0,"channel":0,"ids":"1"},{"bus":1,"transport":"usbcanfd","device":0,"channel":1,"ids":"2"}]'
  python3 fdcan_motor_sim.py                 # 默认 /dev/ttyACM1，自动 V/S8/Y*/M0/A1/O 开通道
  python3 fdcan_motor_sim.py --tty /dev/ttyACM1 --log /tmp/sim.jsonl
  python3 fdcan_motor_sim.py --interface can0 --gazebo --joint-map 1:joint_link1
  # 默认自动 V 探测选索引；已知两只 CANable 版本都落到 Y5。--data-bitrate-index
  # 只在自动探测失败时手工覆盖（2026-10-12 起没有任何已知版本需要 Y7）。
  # 与 Gazebo effort 控制器做真实 MIT 等效力矩端到端验证：
  python3 fdcan_motor_sim.py --gazebo --gazebo-control-mode effort \
    --joint-map 7:joint_link1,8:joint_link2,9:joint_link3,10:joint_link4
  # 需要真实 effort 动力学时，Gazebo 也必须用 control_mode:=effort：
  python3 fdcan_motor_sim.py --gazebo --gazebo-control-mode effort \
    --effort-topic /arm_effort_controller/commands
节点清单与节奏可调：--cerb/--vaxor（默认 CERB 1-4 / 无 VAXOR）、--period-ms（板端 SYNC
周期）、--fb-period-ms/--stagger-ms（台架降载用的反馈周期/错峰，默认 0 = 照真机每个 SYNC
都回）、--no-brs（数据段不切 5M）。力矩两套：--tau-limits 是物理饱和（型号库
peak_torque_nm），--mit-torque-limits 是 τ_ff 的量化满量程（拓扑逐台
parameters 覆盖型号库默认值，必须与固件编码一致）。
运行期控制（可选）：--control-socket <path> 开一条 Unix socket JSON 行协议，
支持 status/add/remove/link（加电机、移除、断开/恢复），供 web 上位机仿真页使用。
开场时序要求：先开本脚本（成为 ACK 节点），再复位控制板。Ctrl-C 收尾；SLCAN 关闭
通道，SocketCAN 关闭 raw socket。
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack, nullcontext
from collections import deque
import fcntl
import glob
import json
import math
import os
import queue
import re
import select
import signal
import socket
import struct
import subprocess
import sys
import termios
import threading
import time
import tty
from typing import NamedTuple

PI = 3.141592653589793
DEFAULT_DATA_BITRATE_INDEX = 5
AUTO_DATA_BITRATE_INDEX = None
# CANable 非标准 E 查询的应答形如 "CANable Error Register: 4"，但**没有 \r 结尾**，
# 会与紧随其后的帧行粘在一起，故按前缀+数字取，不依赖行边界。
_CANABLE_ERR_RE = re.compile(r"CANable Error Register:\s*([0-9]+)")
# 缓冲里未成行时也要认得出 E 应答，故另备字节版（见 _consume_control_reply）。
_CANABLE_ERR_RE_B = re.compile(rb"CANable Error Register:\s*([0-9]+)")
# SLCAN 帧行首字符；不以这些开头的文本是命令应答（V 的版本串、E 的错误码行）。
# r/R 是远程帧，漏了会把帧行当应答文本吃掉（见 _consume_control_reply）。
_SLCAN_FRAME_HEADS = b"tTdDrRbB"
# CERB MIT 力矩量程逐台传入（R58/R48 均为 300 N·m）；缺型号时才用此兜底。
CERB_MIT_TORQUE_FALLBACK = 300.0
# CERB 反馈 [4..5]（Iq）：实测 20.0 mA/码，与厂家文档的 1 mA/码不同。
CERB_CURRENT_CODE_A = 0.020
# SDO 中止码：设备是**分层**的——索引不在字典里回"对象不存在"，索引在而子索引没有
# 回"子索引不存在"（2026-10-15 真机 node 1 实测：0x9999:00 → 0x06020000、
# 0x6080:01 → 0x06090011）。一律回后者就复现不出对端的这一层语义。
CERB_SDO_ABORT_NO_OBJECT = 0x06020000
CERB_SDO_ABORT_NO_SUBINDEX = 0x06090011
# 设备对象字典里**存在**的主索引（厂家 PR0002/TN0002 + 2026-10-15 实测）。只用来
# 选上面两个中止码，不表示本模拟器实现了它们——没实现的对象仍按"只有这些子索引"答。
CERB_OBJECT_INDICES = frozenset({
    0x1000,          # 设备类型
    0x1008,          # 设备名（身份串，分段上传）
    0x1009, 0x100A,  # 硬件 / 软件版本
    0x1011,          # 恢复默认参数
    0x1017,          # 心跳时间
    0x1018,          # 厂商识别对象
    0x1800,          # TPDO1 通信参数
    0x2530,          # 设备 ID
    0x2531,          # 设置零位
    0x2538,          # 电机最大电流
    0x2539,          # Flash 保存码
    0x2540,          # CAN 通信速率
    0x2542,          # MIT 位置编码量程 P_max (0.01 rad/LSB)
    0x2543,          # MIT 速度编码量程 V_max (0.01 rad/s/LSB)
    0x2544,          # MIT 刚度编码量程 Kp_max
    0x2545,          # MIT 阻尼编码量程 Kd_max
    0x2546,          # MIT 力矩编码量程 T_max
    0x2541,          # 方向
    0x2650,          # 看门狗 / 限位保护开关
    0x2654,          # 故障项控制
    0x3100,          # Boot / 主线版本
    0x4500,          # 最近故障诊断 ID
    0x603F,          # 当前错误码
    0x6041,          # 状态字
    0x6060, 0x6061,  # 模式命令 / 模式显示
    0x6064,          # 负载端实际位置
    0x607D,          # 位置限位
    0x6080,          # 电机最大转速
})
# 设备出厂值（对端真值，**不是**固件假设）：0x6080 电机端最大转速 RPM、
# 0x2538 电机端最大电流 mA。2026-10-15 真机 node 1 实测 R58 = 3325/13300、
# R48 = 3325/5000。**0x6080 两台相同**——它是模块侧共用值，不是逐型号额定；
# 真正逐型号的是 0x2538。这两个量在固件侧会换算成关节侧 rad/s 与 N·m，用错会把
# 台架的速度/力矩天花板整体缩放。
CERB_DEVICE_DEFAULTS = {
    "r48": {"max_speed_rpm": 3325, "max_current_ma": 5000},
    "r58": {"max_speed_rpm": 3325, "max_current_ma": 13300},
}
# 固件生命周期九态里的"运行"（与 firmware_msgs/MotorState.msg 对齐）。
LIFECYCLE_ACTIVE = 4
SLCAN_VERSION_DATA_BITRATE = {
    # 两个已知版本的 5 Mbps 索引均为 Y5，不能按 USB 描述符推断自定义固件。
    # DLC=0 的 SYNC 无数据相位；位率须用带载荷的 FD 帧（DLC 8/12/20）验证。
    "16e7497": 5,
    "b158aa7": 5,
}

# ---- SLCAN -------------------------------------------------------------

FD_LEN_CODE = {0: "0", 1: "1", 2: "2", 3: "3", 4: "4", 5: "5", 6: "6",
               7: "7", 8: "8", 12: "9", 16: "A", 20: "B", 24: "C",
               32: "D", 48: "E", 64: "F"}
_CODE_LEN = {v: k for k, v in FD_LEN_CODE.items()}

# ---- SocketCAN ---------------------------------------------------------

CAN_MTU = 16
CANFD_MTU = 72
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_SFF_MASK = 0x7FF
CANFD_BRS = 0x01
CAN_RAW_FD_FRAMES = 5


def pack_socketcan_frame(can_id: int, payload: bytes, is_fd: bool,
                         brs: bool) -> bytes:
    """编码 Linux CAN_RAW 帧；本模拟器只发送标准 11 bit CAN ID。"""
    if not 0 <= can_id <= CAN_SFF_MASK:
        raise ValueError(f"standard CAN ID out of range: 0x{can_id:X}")
    if is_fd:
        if len(payload) not in FD_LEN_CODE:
            raise ValueError(
                f"invalid CAN FD payload length {len(payload)}; "
                f"valid lengths are {sorted(FD_LEN_CODE)}"
            )
        flags = CANFD_BRS if brs else 0
        return struct.pack("=IBBBB64s", can_id, len(payload), flags, 0, 0,
                           payload.ljust(64, bytes(1)))
    if len(payload) > 8:
        raise ValueError("classical CAN payload exceeds 8 bytes")
    return struct.pack("=IBBBB8s", can_id, len(payload), 0, 0, 0,
                       payload.ljust(8, bytes(1)))


def parse_socketcan_frame(frame: bytes):
    """解析 CAN_RAW recv() 数据 -> (id, payload, is_fd)，忽略错误帧。"""
    if len(frame) not in (CAN_MTU, CANFD_MTU):
        return None
    can_id, length, _flags, _res0, _res1 = struct.unpack_from("=IBBBB", frame)
    if can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG | CAN_EFF_FLAG):
        return None
    normalized_id = can_id & CAN_SFF_MASK
    if len(frame) == CAN_MTU:
        if length > 8:
            return None
        return normalized_id, frame[8:8 + length], False
    if length > 64:
        return None
    return normalized_id, frame[8:8 + length], True


def slcan_config_commands(
        data_bitrate_index: int = DEFAULT_DATA_BITRATE_INDEX) -> tuple[bytes, ...]:
    """构造关闭、位率、正常模式、自动重发和开通道命令。"""
    if not 0 <= data_bitrate_index <= 9:
        raise ValueError("SLCAN data bitrate index must be one decimal digit")
    return (b"C\r", b"S8\r", f"Y{data_bitrate_index}\r".encode(),
            b"M0\r", b"A1\r", b"O\r")


class HostEpochClock:
    """将收发单调时钟映射到同机 micro-ROS Agent 使用的系统 epoch。"""

    def __init__(self, monotonic_ns=time.monotonic_ns, realtime_ns=time.time_ns):
        self.monotonic_ns = monotonic_ns
        self.realtime_ns = realtime_ns
        self.mapping = (0, 0)
        self.calibrations = 0
        self.step_count = 0
        self.last_correction_ns = 0
        self.calibrated_at_ns = None
        self.read_uncertainty_ns = 0
        self.refresh()

    def refresh(self):
        before = self.monotonic_ns()
        if (self.calibrated_at_ns is not None
                and before - self.calibrated_at_ns < 1_000_000_000):
            return
        epoch = self.realtime_ns()
        after = self.monotonic_ns()
        midpoint = (before + after) // 2
        offset = epoch - midpoint
        old_offset, generation = self.mapping
        correction = offset - old_offset if self.calibrations else 0
        # 大步进单独标记。历史帧保留原映射，耗时始终用单调时钟相减。
        if abs(correction) > 5_000_000:
            self.step_count += 1
            generation += 1
        self.mapping = (offset, generation)
        self.last_correction_ns = correction
        self.calibrated_at_ns = midpoint
        self.read_uncertainty_ns = (after - before + 1) // 2
        self.calibrations += 1

    def stamp(self, monotonic_ns=None):
        now = self.monotonic_ns() if monotonic_ns is None else monotonic_ns
        offset, generation = self.mapping
        return {'monotonic_ns': now, 'epoch_ns': now + offset,
                'clock_generation': generation}

    def status(self):
        return {
            'source': 'host_realtime',
            'epoch_ns': self.stamp()['epoch_ns'],
            'calibrations': self.calibrations,
            'age_ms': (self.monotonic_ns() - self.calibrated_at_ns) / 1e6,
            'read_uncertainty_ns': self.read_uncertainty_ns,
            'last_correction_ns': self.last_correction_ns,
            'step_count': self.step_count,
            'generation': self.mapping[1],
        }


class TimingMetric:
    """累计计数/最大值以及最近 512 个样本的延迟分布。"""

    def __init__(self):
        self.samples = deque(maxlen=512)
        self.count = 0
        self.maximum = 0

    def add(self, nanoseconds):
        self.samples.append(nanoseconds / 1e6)
        self.count += 1
        self.maximum = max(self.maximum, nanoseconds / 1e6)

    def measure(self, operation, *args, monotonic_ns=time.monotonic_ns, **kwargs):
        started = monotonic_ns()
        try:
            return operation(*args, **kwargs)
        finally:
            self.add(monotonic_ns() - started)

    def status(self):
        values = sorted(self.samples)
        return {
            'count': self.count, 'window_count': len(values),
            'last': self.samples[-1] if values else None,
            'mean': sum(values) / len(values) if values else None,
            'p95': values[math.ceil(len(values) * .95) - 1] if values else None,
            'window_max': values[-1] if values else None,
            'max': self.maximum if values else None,
        }


class FeedbackDeadline(NamedTuple):
    due: float
    trigger: dict | None = None


def schedule_feedback_window(pending: dict[int, list[FeedbackDeadline]], motor_ids,
                             window_start: float, stagger: float,
                             trigger=None) -> None:
    """登记本轮反馈 deadline，保留尚未消费的上一轮 deadline。"""
    for slot, motor_id in enumerate(motor_ids):
        pending.setdefault(motor_id, []).append(FeedbackDeadline(
            window_start + slot * stagger, trigger))


def parse_joint_map(spec: str) -> dict[int, str]:
    """解析 --joint-map（"id:关节名,id:关节名"）→ {motor_id: 关节名}。

    ⚠ **重复 motor_id 静默取后者**：dict 赋值天然覆盖，不给任何提示。这与
    固件侧"重号进 CONFIG_CONFLICT"完全不同——模拟器这一侧不报，接线错位只会
    表现为"某台电机不跟"，不会报错。测试固化此行为（见
    tools 测试 test_fdcan_motor_sim.py 的 test_joint_map_duplicate_*），
    要改成报警或硬失败请先想清楚会不会打断既有台架命令。
    """
    out: dict[int, str] = {}
    for item in spec.split(","):
        if item.strip():
            mid, jname = item.split(":")
            out[int(mid)] = jname.strip()
    return out


def parse_id_floats(spec: str) -> dict[int, float]:
    """解析 "id:值,id:值" → {motor_id: 值}。空串 → 空字典。

    重复 motor_id 取后者、不报错（同 parse_joint_map 的约定，见那里的理由）。
    """
    out: dict[int, float] = {}
    for item in spec.split(","):
        if item.strip():
            mid, value = item.split(":")
            out[int(mid)] = float(value)
    return out


def parse_tau_limits(spec: str) -> dict[int, float]:
    """解析 --tau-limits（"id:Nm,id:Nm"）→ {motor_id: 关节侧饱和力矩}。

    与 --tau-limit（全局兜底）并存：型号库里写了 peak_torque_nm 的电机走逐台值，
    其余（如 vaxor 未给峰值力矩）退回全局值。
    """
    return parse_id_floats(spec)


def slcan_line(can_id: int, payload: bytes, is_fd: bool, brs: bool) -> bytes:
    """标准 11bit ID 的 SLCAN 行（CANable2 方言），以 \\r 结尾。"""
    if can_id > 0x7FF:
        raise ValueError("standard ID out of range")
    cmd = "t" if not is_fd else ("b" if brs else "d")
    # 查表失败要报得清楚：隐式 KeyError 只留下一个数字，定位不到是哪条帧
    # （曾因此把整个模拟器打死而看不出原因）。合法长度见 FD_LEN_CODE。
    code = FD_LEN_CODE.get(len(payload))
    if code is None:
        raise ValueError(
            f"CAN FD 非法负载长度 {len(payload)}（id=0x{can_id:03X}，"
            f"合法：{sorted(FD_LEN_CODE)}）")
    return f"{cmd}{can_id:03X}{code}".encode() \
        + payload.hex().upper().encode() + b"\r"


def parse_slcan(line: str):
    """解析固件上报帧 -> (id, data, is_fd)；非数据帧返回 None。"""
    line = line.strip()
    if len(line) < 5:
        return None
    cmd, rest = line[0], line[1:]
    if cmd in "tT":
        is_fd, id_len = False, 3 if cmd == "t" else 8
    elif cmd in "dDbB":
        is_fd, id_len = True, 3 if cmd in "db" else 8
    else:
        return None  # a/w/f/错误状态等忽略
    try:
        can_id = int(rest[:id_len], 16)
        n = _CODE_LEN[rest[id_len]]
        data = bytes.fromhex(rest[id_len + 1:id_len + 1 + 2 * n])
    except (ValueError, KeyError):
        return None
    if len(data) != n:
        return None
    return can_id, data, is_fd


# ---- 线协议码值（与固件 codec 同常量） -----------------------------------

VAXOR_TICKS_PER_REV = 2_097_152
VAXOR_POS_LIMIT = 0x7CFFFFFF
VAXOR_VEL_LIMIT = 30_000
VAXOR_CUR_SCALE = 11.0 / 4096.0
VAXOR_KP_SCALE = 0.00001
VAXOR_KD_SCALE = 0.01
VAXOR_KP_FROM_CURRENT_GAIN_SCALE = 0.001115
VAXOR_KD_FROM_CURRENT_GAIN_SCALE = 85.636
VAXOR_GEAR_RATIO = 50.0
VAXOR_TORQUE_PER_AMP = 0.042 * VAXOR_GEAR_RATIO * 0.65

# CERB 反馈里的线圈温度上报值（℃）。本模拟器不建模热学，报名义值——与 C++
# motor_sim 的 kCerbNominalTemperatureDeciDegC = 250（25.0 ℃）同值，两个后端
# 在页面上必须给出同一个数。
CERB_NOMINAL_TEMPERATURE_C = 25.0

# 启动期开通道命令的串口写重试预算（秒）。运行期数据帧不在收包路径里阻塞，
# 统一进入发送队列，由主循环泵出；否则 SDO 应答遇到 USB CDC 背压会卡住反馈，
# CERB 100ms 心跳门会把所有节点判成 OFFLINE。
TX_RETRY_S = 0.25
TX_QUEUE_MAX = 512
TX_PUMP_BUDGET = 8192
# 控制 socket 单条请求的读取上限（超出的部分截断后按非法 JSON 处理）
CONTROL_MAX_REQUEST_BYTES = 4096


_CLAMP_WARNED: set[str] = set()


def clamp_i16(value: float, what: str) -> int:
    """把值夹进 int16 再交给 struct.pack。

    CERB 反馈帧把位置/转速/Iq/温度都塞进 int16，越界时 struct.pack 抛
    struct.error，**打死整个模拟器进程**——2026-10-13 台架实测：武装后关节
    瞬时摆过 ±180°，pos_deg*(32768/180) 溢出，模拟器崩溃，launch 连同 MuJoCo 一起
    关掉，台架全下线（固件侧 18 台全 OFFLINE、fault=5，mujoco 桥 exit -11）。
    vaxor 那三个编码函数一直有 clamp，CERB 这条路漏了。

    夹取而非抛错：真机上报的是有符号 16 位量，越界在物理上就是"到量程端点"，
    崩溃不是它的语义。但**首次**越界必须响一声——静默夹取会把"关节真的跑出
    量程"这个建模/限位问题藏起来。
    """
    rounded = int(round(value))
    if -32768 <= rounded <= 32767:
        return rounded
    if what not in _CLAMP_WARNED:
        _CLAMP_WARNED.add(what)
        print(f"[sim] ⚠ {what} 越界 {value:.1f}，已夹取到 int16 端点"
              f"（后续同类不再重复打印）——真实电机到量程端也会这样，"
              f"但若常态出现说明关节确实跑出了 ±180° 量程", file=sys.stderr)
    return -32768 if rounded < 0 else 32767


def vaxor_pos_code(motor_rad: float) -> bytes:
    ticks = round(motor_rad / (2 * PI) * VAXOR_TICKS_PER_REV)
    ticks = max(-VAXOR_POS_LIMIT, min(VAXOR_POS_LIMIT, ticks))
    return int(ticks + 0x80000000).to_bytes(4, "little", signed=False)


def vaxor_vel_code(motor_rad_s: float) -> bytes:
    rpm10 = round(motor_rad_s * 60.0 / (2 * PI) * 10.0)
    rpm10 = max(-VAXOR_VEL_LIMIT, min(VAXOR_VEL_LIMIT, rpm10))
    return int(rpm10 + 0x8000).to_bytes(2, "little")


def vaxor_cur_code(current_a: float) -> bytes:
    raw = max(-32768, min(32767, round(current_a / VAXOR_CUR_SCALE)))
    return int(raw + 0x8000).to_bytes(2, "little")


def vaxor_decode_pos(code4: bytes) -> float:
    return (int.from_bytes(code4, "little", signed=False) - 0x80000000) \
        / VAXOR_TICKS_PER_REV * 2 * PI


def vaxor_decode_vel(code2: bytes) -> float:
    rpm10 = int.from_bytes(code2, "little", signed=False) - 0x8000
    return rpm10 / 10.0 * 2 * PI / 60.0


def vaxor_decode_current(code2: bytes) -> float:
    raw = int.from_bytes(code2, "little", signed=False) - 0x8000
    return raw * VAXOR_CUR_SCALE


def vaxor_decode_command(data: bytes):
    """固件下行 VAXOR MIT（12B）-> 关节侧控制量。

    固件先把位置/速度从关节侧换算到电机轴，再按协议写入：
    position[0:4]、velocity[4:6]、kp[6:8]、kd[8:10]、Iq[10:12]。
    旧代码从 data[2:6] 取位置且没有增益，导致目标角和力矩都失真。
    """
    if len(data) != 12:
        return None
    position_motor = vaxor_decode_pos(data[0:4])
    velocity_motor = vaxor_decode_vel(data[4:6])
    kp = int.from_bytes(data[6:8], "little", signed=False) * VAXOR_KP_SCALE
    kd = int.from_bytes(data[8:10], "little", signed=False) * VAXOR_KD_SCALE
    feedforward_a = vaxor_decode_current(data[10:12])
    return {
        "position_motor_rad": position_motor,
        "velocity_motor_rad_s": velocity_motor,
        "pos_rad": position_motor / VAXOR_GEAR_RATIO,
        "vel_rad_s": velocity_motor / VAXOR_GEAR_RATIO,
        "kp": kp,
        "kd": kd,
        "tau_nm": feedforward_a * VAXOR_TORQUE_PER_AMP,
    }


def cerb_symmetric(code: int, limit: float, bits: int) -> float:
    return (code / float((1 << bits) - 1)) * 2.0 * limit - limit


def cerb_decode_command(data: bytes, torque_limit: float = CERB_MIT_TORQUE_FALLBACK,
                        position_limit: float = 3.14, velocity_limit: float = 3.14,
                        kp_limit: float = 2500.0, kd_limit: float = 500.0):
    """解码控制字 + MIT payload；五项线协议满量程不代表物理保护限值。"""
    for limit in (torque_limit, position_limit, velocity_limit, kp_limit, kd_limit):
        if not math.isfinite(limit) or limit <= 0:
            raise ValueError("CERB MIT limits must be positive and finite")
    if len(data) not in (9, 12) or (data[0] & 0x1F) != 0x0C or not any(data[1:9]):
        return None
    pos = cerb_symmetric((data[1] << 8) | data[2], position_limit, 16)
    vel = cerb_symmetric((data[3] << 4) | (data[4] >> 4), velocity_limit, 12)
    kp_raw = ((data[4] & 0x0F) << 8) | data[5]
    kd_raw = (data[6] << 4) | (data[7] >> 4)
    tau = cerb_symmetric(((data[7] & 0x0F) << 8) | data[8], torque_limit, 12)
    return {"enabled": bool(data[0] & 0x80), "pos_rad": pos, "vel_rad_s": vel,
            "kp": kp_raw * kp_limit / 4095.0, "kd": kd_raw * kd_limit / 4095.0,
            "tau_nm": tau}


def motor_joint_pd_gains(motor, cmd: dict) -> tuple[float, float]:
    """Convert wire MIT gains to joint-side (Nm/rad, Nm*s/rad) PD gains.

    CERB wire kp/kd are already joint-side physical gains.
    VAXOR wire kp/kd are motor-side current-loop protocol scales:
      k_act_kp (A/rad) = kp_wire / 0.001115
      k_act_kd (A*s/rad) = kd_wire / 85.636
      kp_joint = k_act_kp * gear_ratio * joint_nm_per_amp
      kd_joint = k_act_kd * gear_ratio * joint_nm_per_amp
    """
    if getattr(motor, "kind", None) == "vaxor":
        gear = motor.gear_ratio or VAXOR_GEAR_RATIO
        nm_per_amp = motor.joint_nm_per_amp or VAXOR_TORQUE_PER_AMP
        kp_joint = (cmd["kp"] / VAXOR_KP_FROM_CURRENT_GAIN_SCALE) * gear * nm_per_amp
        kd_joint = (cmd["kd"] / VAXOR_KD_FROM_CURRENT_GAIN_SCALE) * gear * nm_per_amp
        return kp_joint, kd_joint
    return cmd["kp"], cmd["kd"]


def sim_joint_pd_gains(motor, cmd: dict, tau_limit: float | None = None) -> tuple[float, float]:
    """Return discrete-time stable PD gains for the 100 Hz MuJoCo simulation loop.

    VAXOR wire kp=0.008 maps to ~489.7 Nm/rad, which exceeds the zero-order-hold
    stability limit on small-inertia wrist/ankle joints (armature ~0.01) at 100 Hz.
    Clamp VAXOR simulation gains to deliver full rated torque at 0.05 rad without
    discrete-time oscillation while keeping motor_joint_pd_gains() exact.
    """
    kp_joint, kd_joint = motor_joint_pd_gains(motor, cmd)
    if getattr(motor, "kind", None) == "vaxor":
        limit = tau_limit if (tau_limit is not None and tau_limit > 0) else 1.15
        kp_eff = min(kp_joint, max(limit / 0.05, 10.0))
        kd_eff = min(kd_joint, 0.8)
        return kp_eff, kd_eff
    return kp_joint, kd_joint


# ---- 节点模型 -----------------------------------------------------------

class MotorModel:
    def __init__(self, motor_id: int, kind: str, gear_ratio: float | None = None,
                 joint_nm_per_amp: float | None = None, zero_init: bool = False):
        self.id = motor_id
        self.kind = kind  # "cerb" | "vaxor"
        self.tx_count = 0
        self.rx_count = 0
        self.enabled = False
        self.last_cmd = None
        # 传动与 Kt（关节侧 N·m/A）。反馈里的电流与转速都由它们换算，值来自型号库
        # （launch 逐台传入），模拟器不自带第二个真相源——重复定义正是两边漂移的成因。
        self.gear_ratio = gear_ratio or (VAXOR_GEAR_RATIO if kind == "vaxor" else None)
        self.joint_nm_per_amp = joint_nm_per_amp
        # 本拍**实际施加**给被控对象的关节力矩（N·m）。反馈的 Iq 由它反算——这是
        # 「台架告诉固件的电流」与「假电机真出了多少力」之间唯一的联系。纯台架
        # （无 --gazebo）没有被控对象，恒为 0。
        self.applied_joint_nm = 0.0
        # 关节侧速度（rad/s）。两种模式各有来源：桥模式取真实关节速度，纯台架取
        # 玩具模型一阶趋近的导数。反馈帧按各自协议换算成电机侧量。
        self.vel_joint_rad_s = 0.0
        # 链路开关（运行期控制通道）：False = 完全静默（不发反馈、不回 SDO、
        # 忽略下行帧），对固件等价于设备掉电；恢复时按"重新上电"清命令状态。
        self.linked = True
        if kind == "cerb":
            # 位置按 id 区分上电初值（zero_init=True 时归零，避免并联连杆装配合界外溢）。
            self.pos_deg = 0.0 if zero_init else float(10 * motor_id)
            self.tgt_deg = self.pos_deg
            # 线圈温度：名义值，与 C++ motor_sim 的 kCerbNominalTemperatureDeciDegC
            # 同值。模拟器不建模热学，报一个常量比报一条按 id 递增的假升温曲线诚实。
            self.temp_c = CERB_NOMINAL_TEMPERATURE_C
            # 设备自报身份（SDO 0x1008 回串），由 --cerb-r58 分配；固件据此
            # 自动绑定型号，模拟器必须实现同一对象否则台架全是不绑定电机。
            self.identity = b"R48LITE_V2"
            self.sdo_offset = 0
            # 厂家管理对象（CANopen 字典）：位置限幅 cnt（±180°）、
            # 最大转速 RPM、峰值电流 mA。固件写后读回/REFRESH 上传的对端。
            # 0x2650:00 保护开关：0 = 看门狗 + 限位保护开（出厂默认），1 = 关。
            # 仅 :00 存在，:01/:02 返回 ABORT 0x06090011。
            # 0x2541 方向：0 = CW，1 = CCW。
            # 0x6064 负载端位置当前值：设零后应为 0（设零生效核验用；固件暂未读）。
            # 实测上电初值：0x2650:00=1（保护关）、0x2541:00=0（CW），两者易失。
            # 重启复现掉电；固件须在回读比对前写入保护生效与记录方向。
            self.sdo_params = {
                (0x607D, 1): -32768,
                (0x607D, 2): 32768,
                (0x6080, 0): CERB_DEVICE_DEFAULTS["r48"]["max_speed_rpm"],
                (0x2538, 0): CERB_DEVICE_DEFAULTS["r48"]["max_current_ma"],
                (0x2650, 0x00): 1,
                (0x2541, 0x00): 0,
                (0x6064, 0x00): 0,
                (0x2542, 0x00): 314,
                (0x2543, 0x00): 314,
                (0x2544, 0x00): 2500,
                (0x2545, 0x00): 500,
                (0x2546, 0x00): int(CERB_MIT_TORQUE_FALLBACK),
            }
        else:
            # VAXOR 反馈为电机轴量；关节初值 0.1*(id-6) rad。速度与电流同 CERB：
            # 状态导出，不设写死初值。
            self.pos_motor_rad = 0.0 if zero_init else 0.1 * (motor_id - 6) * self.gear_ratio
            self.tgt_motor_rad = self.pos_motor_rad

    def approach(self, dt_s: float):
        # 极简一阶趋近，仅用于演示「命令影响反馈」，不模拟真实动力学。
        rate = 2.0 * dt_s
        if self.kind == "cerb":
            self.pos_deg += (self.tgt_deg - self.pos_deg) * min(1.0, rate)
            # 上报速度取本模型位置律的导数（连续形式），而不是另编一个常量：
            # 否则纯台架会出现「位置在动、转速恒 0」的自相矛盾。
            self.vel_joint_rad_s = (self.tgt_deg - self.pos_deg) * 2.0 * PI / 180.0
        else:
            self.pos_motor_rad += (self.tgt_motor_rad - self.pos_motor_rad) \
                * min(1.0, rate)
            gear = self.gear_ratio or VAXOR_GEAR_RATIO
            self.vel_joint_rad_s = \
                (self.tgt_motor_rad - self.pos_motor_rad) * 2.0 / gear

    def report_current_a(self) -> float:
        """反馈电流（电机侧 A）＝ 实际施加的关节力矩经传动与 Kt 反算。

        与 C++ `motor_sim` 的 `frame_router.cpp` 同式：
        `joint_nm / (Kt × 速比 × 效率)`。未施加的场合（未使能 / 无命令 / 固件未
        授权 / 纯台架无被控对象）`applied_joint_nm` 为 0，于是报 0——真机未使能
        就是没有电流，不发指令不该看到力矩。

        不另设电流上限钳位：力矩已在上游按 `peak_torque_nm` 饱和，电流天然有界；
        编码层另有 `clamp_i16` 兜底。缺 `joint_nm_per_amp`（型号未知，如控制通道
        动态 add 进来的电机）时报 0 而不是猜一个系数。
        """
        if not self.joint_nm_per_amp:
            return 0.0
        return self.applied_joint_nm / self.joint_nm_per_amp

    def report_motor_rpm(self) -> float:
        """反馈转速（电机侧 RPM）：CERB 帧按此编码，固件解码后除速比回关节侧。"""
        if not self.gear_ratio:
            return 0.0
        return self.vel_joint_rad_s * self.gear_ratio * 60.0 / (2.0 * PI)

    def report_motor_rad_s(self) -> float:
        """反馈速度（电机侧 rad/s）：VAXOR 帧按此编码。"""
        if not self.gear_ratio:
            return 0.0
        return self.vel_joint_rad_s * self.gear_ratio

    def cerb_frame(self) -> bytes:
        """12B 周期状态帧（0x300+n）：位置 / 转速 / Iq / 错误码 / 线圈温度 / 模式 / 状态位。

        温度在 data[8..9]（大端 int16，0.1 °C），固件 cerb_adapter 会读它填
        MotorStatusArray.temperature——曾经这里是 6 字节零填充，页面上恒显示
        "--"，看着像 UI 缺字段，实为台架不发。
        """
        data = struct.pack(">hhh", clamp_i16(self.pos_deg * 32768.0 / 180.0, "CERB 位置"),
                           clamp_i16(self.report_motor_rpm(), "CERB 转速"),
                           clamp_i16(self.report_current_a() / CERB_CURRENT_CODE_A,
                                     "CERB Iq"))
        data += struct.pack(">h", 0)                      # data[6..7] 错误代码
        data += struct.pack(">h",
                            clamp_i16(self.temp_c * 10, "CERB 温度"))  # data[8..9]
        # data[10] 控制模式反馈、data[11] 状态位（使能/抱闸/报错/到位）本模拟器
        # 不建模，保持 0；固件目前也只读 data[11] bit5（故障）。bit5=0 → 无故障。
        return data + bytes([0x00, 0x00])

    def vaxor_status_frame(self) -> bytes:
        cmd_id = 0x501 + 4 * self.id
        out = cmd_id.to_bytes(2, "little")
        out += vaxor_pos_code(self.pos_motor_rad)
        out += vaxor_vel_code(self.report_motor_rad_s())
        out += vaxor_cur_code(self.report_current_a())
        out += struct.pack("<h", 150)          # 15.0 V
        out += (0).to_bytes(4, "little")       # fault=0
        out += bytes([4, 0, 0, 0x02])          # motor_state/calib/mode(MIT)/25mm
        return out

    def vaxor_reply_frame(self) -> bytes:
        """12B 回显帧（0x701+4n）——必须补满 12，不能只发内容那 10 字节。

        固件侧 motor_protocol_pack_vaxor_reply 写的是 uint8_t[12]，解码
        （motor_protocol.c 的 unpack_vaxor_feedback）认 size == 12 或 20，
        11/13 直接拒（test_motor_protocol.cpp 有断言），并且只读字节 2..9
        （位置 4B / 速度 2B / 电流 2B）——尾 2 字节固件不读。

        而且 10 在 CAN FD 里根本不是合法长度（只有 0-8/12/16/20/24/32/48/64），
        真硬件也发不出来：漏补会让 slcan_line 的 FD_LEN_CODE 查表 KeyError，
        把整个模拟器打死在半路上（2026-09-20 踩过：武装 m7/m8 后第一条 VAXOR
        回显就崩，之前所有台架轮次跑的都是 CERB，这条路从没被走到）。
        """
        cmd_id = 0x501 + 4 * self.id
        return cmd_id.to_bytes(2, "little") + \
            vaxor_pos_code(self.pos_motor_rad) + \
            vaxor_vel_code(self.report_motor_rad_s()) + \
            vaxor_cur_code(self.report_current_a()) + b"\x00\x00"


# ---- 运行期控制（--control-socket） --------------------------------------

# 各族 id 上限：CERB 状态帧 0x300+id 与 SDO 0x580+node 都要求 ≤127；
# VAXOR 命令帧 0x501+4n 到 0x600 之前，n ≤ 63。
SIM_CONTROL_ID_LIMITS = {"cerb": 127, "vaxor": 63}


def feedback_cadence(period_ms: int, fb_period_ms: int, stagger_ms: float):
    """反馈节拍 → (device_sync_feedback, sync_interval, stagger_s, fb_period_s)。

    `fb_period_ms = 0`（默认）是**对端保真**：真机 TPDO 传输类型 = 1，每个 SYNC 立即
    回一帧，不错峰、无墙钟兜底。2026-10-15 单机 R58 实测 50Hz 下 48 发 48 收、延迟约
    124us，无 SYNC 时零帧。`> 0` 是台架降载模式（历史默认 60ms）：按周期出窗口 +
    stagger 错峰，墙钟兜底把该周期变成**上界**（SYNC 慢于假定值时仍按时出窗口）。
    """
    if period_ms <= 0 or fb_period_ms < 0:
        raise ValueError(
            "SYNC period must be positive and feedback period non-negative")
    if fb_period_ms == 0:
        return True, 1, 0.0, float("inf")
    return (False, max(1, round(fb_period_ms / period_ms)),
            stagger_ms / 1000.0, fb_period_ms / 1000.0)


def apply_cerb_device_model(model: MotorModel, name: str) -> None:
    """把型号落到一台 CERB 上：身份串 + 该型号的出厂值。

    身份串是固件绑定型号的依据，0x6080/0x2538 是它回读比对的依据——**必须同源**，
    否则会出现"自报 R58、参数却是 R48"这种真机上不存在的组合。
    """
    defaults = CERB_DEVICE_DEFAULTS[name]
    model.identity = b"R58LITE_V2" if name == "r58" else b"R48LITE_V2"
    model.sdo_params[(0x6080, 0)] = defaults["max_speed_rpm"]
    model.sdo_params[(0x2538, 0)] = defaults["max_current_ma"]


def _control_motor_info(motor_id: int, model: MotorModel,
                        joint_map: dict[int, str] | None) -> dict:
    return {
        "id": motor_id,
        "kind": model.kind,
        "model": ("r58" if model.identity == b"R58LITE_V2" else "r48")
        if model.kind == "cerb" else None,
        "joint": (joint_map or {}).get(motor_id),
        "linked": model.linked,
        "enabled": bool(model.enabled),
        "rx": model.rx_count,
        "tx": model.tx_count,
    }


def apply_sim_control(models: dict[int, MotorModel], command,
                      joint_map: dict[int, str] | None = None,
                      joint_nm_per_amp=None, gear_ratios=None) -> dict:
    """应用一条控制命令，返回响应 dict（纯逻辑，不碰 IO 与调度）。

    命令：{"cmd": "status"}；{"cmd": "add", "id", "kind", "model"?}（model 只对
    cerb 有意义：r48/r58）；{"cmd": "remove", "id"}；{"cmd": "link", "id", "up"}。
    add 的 id 若在 joint_map 里（--gazebo 的拓扑电机）自动挂对应关节；否则是
    只走线协议的裸假节点（反馈取内部假 plant）。

    joint_nm_per_amp / gear_ratios 是型号库的逐台投影（见 CanMotorSim.__init__），
    add 出来的电机在这里挂上，否则它会上报 0 电流、0 转速——不是"没使能"，
    而是压根不知道自己的 Kt 与速比。
    """
    joint_nm_per_amp = joint_nm_per_amp or {}
    gear_ratios = gear_ratios or {}
    if not isinstance(command, dict):
        return {"ok": False, "error": "命令必须是 JSON 对象"}
    action = command.get("cmd")
    if action == "status":
        return {
            "ok": True,
            "motors": [_control_motor_info(mid, m, joint_map)
                       for mid, m in sorted(models.items())],
        }
    if action not in ("add", "remove", "link"):
        return {"ok": False, "error": f"未知命令 {action!r}"}
    motor_id = command.get("id")
    if not isinstance(motor_id, int) or isinstance(motor_id, bool) or motor_id <= 0:
        return {"ok": False, "error": "id 必须是正整数"}
    if action == "add":
        kind = command.get("kind")
        if not isinstance(kind, str) or kind not in SIM_CONTROL_ID_LIMITS:
            return {"ok": False, "error": "kind 必须是 cerb 或 vaxor"}
        if motor_id in models:
            return {"ok": False, "error": f"id {motor_id} 已在模拟集合中"}
        if motor_id > SIM_CONTROL_ID_LIMITS[kind]:
            return {"ok": False, "error":
                    f"{kind} 的 id 上限是 {SIM_CONTROL_ID_LIMITS[kind]}"}
        model_name = command.get("model")
        if kind == "cerb" and model_name not in (None, "r48", "r58"):
            return {"ok": False, "error": "model 必须是 r48 或 r58"}
        model = MotorModel(motor_id, kind,
                           gear_ratio=gear_ratios.get(motor_id),
                           joint_nm_per_amp=joint_nm_per_amp.get(motor_id))
        if kind == "cerb":
            apply_cerb_device_model(model, model_name or "r48")
        models[motor_id] = model
        return {"ok": True, "id": motor_id,
                "motor": _control_motor_info(motor_id, model, joint_map)}
    if motor_id not in models:
        return {"ok": False, "error": f"id {motor_id} 不在模拟集合中"}
    if action == "remove":
        del models[motor_id]
        return {"ok": True, "id": motor_id}
    up = command.get("up")
    if not isinstance(up, bool):
        return {"ok": False, "error": "up 必须是布尔值"}
    model = models[motor_id]
    model.linked = up
    if up:
        # 重新上线 = 重新上电：丢弃旧命令状态，等固件重识别后重新使能
        model.enabled = False
        model.last_cmd = None
    return {"ok": True, "id": motor_id,
            "motor": _control_motor_info(motor_id, model, joint_map)}


# ---- 主循环 -------------------------------------------------------------

class GazeboBridge:
    """--gazebo：把仿真电机命令接到 Gazebo 的关节上。

    `position` 是端到端功能验证的默认模式：把固件已经解码出的关节目标
    交给 Gazebo 的 position controller，反馈仍然来自真实 Gazebo 关节状态，
    因而可稳定验证 ID/单位/关节顺序/轨迹时序，不把未建模的重力补偿误判为
    通信故障。`effort` 是显式动力学模式，按 MIT 律计算力矩；使用它时必须
    自己提供足够的增益/前馈来对抗模型重力。

    未映射的电机照旧走原来的假 plant（--joint-map 决定谁接 Gazebo）。
    """

    def __init__(self, joint_map, control_mode, position_topic, effort_topic,
                 tau_limit, tau_limits=None, publish_interval_s=0.015,
                 driver_file=None, joint_names=None):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64MultiArray
        try:
            from firmware_msgs.msg import MotorSystemState
        except ImportError:
            # 只在 HIL 用得上；纯台架可能没构建电机栈，缺了就跳过固件镜像。
            MotorSystemState = None
            print("[sim] 未找到 firmware_msgs：不镜像固件生命周期——HIL 场合"
                  "应当没装电机栈，请先 source 两个工作区", file=sys.stderr)
        if control_mode not in ("position", "effort"):
            raise ValueError("Gazebo control mode must be position or effort")
        self._rclpy = rclpy
        self._msg_type = Float64MultiArray
        rclpy.init()
        self.node = Node("fdcan_sim_gazebo_bridge")
        self._rx_seq = 0
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        if not hasattr(self, "transmission_lock"):
            self.transmission_lock = threading.RLock()
        self.joint_map = dict(joint_map)          # {motor_id: joint_name}
        # 按拓扑声明顺序去重，须与 Gazebo/MuJoCo 的命令数组一致；字典序会错配力矩。
        self.joints = list(dict.fromkeys(joint_map.values()))
        self.pos = {j: 0.0 for j in self.joints}
        self.vel = {j: 0.0 for j in self.joints}
        # 当前模型的 ros2_control 初始位置契约是 0 rad。position 模式在
        # 控制器启动稍晚于模型生成时仍要把关节拉回这个已知安全姿态，不能把
        # 启动窗口里因尚未收到命令而坠落的反馈当成新的 hold 目标。
        self.hold_pos = {joint: 0.0 for joint in self.joints}
        self.control_mode = control_mode
        self.tau_limit = tau_limit
        # 逐台饱和力矩（关节侧 N·m），由型号库 peak_torque_nm 经 launch 传入。
        # 不可统一限幅：R58 为 45 N·m、R48 为 11 N·m，限幅过小会使 PD 持续饱和。
        self.tau_limits = dict(tau_limits or {})
        # 力矩发布间隔影响 MIT 环路死区与相位裕度；200 Hz 配合 100 Hz 反馈约为 15 ms。
        # 不宜随 50 Hz CAN 主循环发布，否则约 30 ms 死区可能使 PD 振荡。
        self.publish_interval = publish_interval_s
        self.last_pub = 0.0
        # JointState is a complete snapshot. Use BEST_EFFORT depth=1 so a busy
        # CAN loop never locks into FastDDS RELIABLE retransmit lag.
        joint_state_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.node.create_subscription(JointState, "/joint_states",
                                      self._on_state, joint_state_qos)
        # HIL 授权以固件为准：OFFLINE/FAULT/冻结时主机不得继续出力（ARD §36）。
        # 收到固件状态话题后才启用镜像；纯台架无此话题。
        self.fw_lifecycle = {}
        if MotorSystemState is not None:
            self.node.create_subscription(MotorSystemState,
                                          "/motor/state",
                                          self._on_fw_status, joint_state_qos)
        topic = position_topic if control_mode == "position" else effort_topic
        self.pub = self.node.create_publisher(Float64MultiArray, topic, 10)
        # 注册表：把当前动态注册集合（models.keys()）映射成 MJCF 输入轴名字，定期
        # 发布给被控对象。MuJoCo 只据此释放已注册输入，其余输入保持固定。后端继续
        # 使用原输入轴 driver（joint_map 的值就是 MJCF 输入轴），与后续 host 换用
        # 另一份输出驱动无关。header.stamp 用宿主时间，供下游做过期判定。
        self._joint_state_type = JointState
        self.registry_topic = "/robot_sim/registered_input_joints"
        self.registry_pub = self.node.create_publisher(
            JointState, self.registry_topic, 10)
        self.registry_interval = 0.02
        self._last_registry = 0.0
        if driver_file:
            self.enable_transmission(driver_file, joint_names=joint_names)
        elif control_mode == "position":
            self.position_holding_groups = set()

    def _transmission_lock(self):
        return getattr(self, "transmission_lock", None) or nullcontext()

    def _on_fw_status(self, msg):
        with self._transmission_lock():
            self._rx_seq = getattr(self, "_rx_seq", 0) + 1
            self.fw_lifecycle = {s.motor_id: s.lifecycle for s in msg.motors}
            self.fw_status_at = time.monotonic()

    def registered_input_names(self, models):
        """当前注册电机对应的 MJCF 输入轴名（joint_map 的值），按 id 排序去重。"""
        names = []
        seen = set()
        for motor_id in sorted(models):
            name = self.joint_map.get(motor_id)
            if name is None or name in seen:
                continue
            seen.add(name)
            names.append(name)
        return names

    def publish_registry(self, models):
        """定期发布注册输入轴集合；晚订阅者每拍都能拿到最新表。"""
        pub = getattr(self, "registry_pub", None)
        if pub is None:
            return
        now = time.monotonic()
        if now - getattr(self, "_last_registry", 0.0) < getattr(
                self, "registry_interval", 0.02):
            return
        self._last_registry = now
        message = self._joint_state_type()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.name = self.registered_input_names(models)
        pub.publish(message)

    def _on_state(self, msg):
        with self._transmission_lock():
            self._rx_seq = getattr(self, "_rx_seq", 0) + 1
            self._feedback_snapshot = None
            for i, name in enumerate(msg.name):
                if name not in self.pos:
                    continue
                if (i >= len(msg.position) or i >= len(msg.velocity) or
                        not math.isfinite(msg.position[i]) or
                        not math.isfinite(msg.velocity[i])):
                    if hasattr(self, "state_at"):
                        self.state_at.pop(name, None)
                    continue
                self.pos[name] = msg.position[i]
                self.vel[name] = msg.velocity[i]
                if hasattr(self, "state_at"):
                    self.state_at[name] = time.monotonic()

    def mapped(self, motor_id) -> bool:
        return motor_id in self.joint_map

    def joint_deg(self, motor_id) -> float:
        return self.joint_position(motor_id) * 180.0 / PI

    def joint_position(self, motor_id) -> float:
        with self._transmission_lock():
            if not hasattr(self, "transmission"):
                return self.pos[self.joint_map[motor_id]]
            sample = self._feedback_axis(motor_id)
            return sample.position if sample is not None else 0.0

    def joint_velocity(self, motor_id) -> float:
        with self._transmission_lock():
            if not hasattr(self, "transmission"):
                return self.vel[self.joint_map[motor_id]]
            sample = self._feedback_axis(motor_id)
            return sample.velocity if sample is not None else 0.0

    def feedback_available(self, motor_id):
        if not hasattr(self, "transmission") or not self.mapped(motor_id):
            return True
        return self._feedback_axis(motor_id) is not None

    def _feedback_snapshot_at(self, now):
        if self._feedback_snapshot is None or now > self._feedback_snapshot_until:
            # The CAN loop reads position, velocity and availability for
            # every axis. Convert each ROS snapshot once, with the same
            # 500 ms freshness cutoff as the uncached transform.
            self._feedback_snapshot = self._actuator_feedback(now)
            self._feedback_snapshot_until = min(
                (stamp + 0.5 for stamp in self.state_at.values()
                 if 0 <= now - stamp <= 0.5),
                default=math.inf,
            )
        return self._feedback_snapshot

    def _feedback_axis(self, motor_id):
        with self._transmission_lock():
            return self._feedback_snapshot_at(time.monotonic()).get(
                self.motor_actuators[motor_id])

    def spin(self):
        executor = getattr(self, "_executor", None)
        if executor is None:
            self._rclpy.spin_once(self.node, timeout_sec=0.0)
            return
        for _ in range(4):
            before = getattr(self, "_rx_seq", 0)
            executor.spin_once(timeout_sec=0.0)
            if getattr(self, "_rx_seq", 0) == before:
                break

    def enable_transmission(self, driver_file, model_type=None, joint_names=None):
        from robot_transmission import Axis, Model
        self.transmission = (model_type or Model).load(str(driver_file))
        self.axis_type = Axis
        if not hasattr(self, "transmission_lock"):
            self.transmission_lock = threading.RLock()
        ids = dict(self.transmission.actuator_ids)
        if len(set(ids.values())) != len(ids):
            raise ValueError("HIL transmission requires unique motor IDs")
        if set(ids.values()) != set(self.joint_map):
            raise ValueError("HIL joint-map IDs must match driver_file motor IDs")
        self.motor_actuators = {mid: name for name, mid in ids.items()}
        self.actuator_motor_ids = ids
        self.transmission_groups = list(self.transmission.groups)
        order = list(joint_names or self.joints)
        expected = set(self.transmission.joint_names)
        if not joint_names and set(order) != expected:
            order = list(self.transmission.joint_names)
        if set(order) != expected or len(set(order)) != len(order):
            raise ValueError("HIL joint-names must cover transmission joints exactly once")
        self.joints = order
        self.pos = {j: 0.0 for j in order}
        self.vel = {j: 0.0 for j in order}
        self.hold_pos = {j: 0.0 for j in order}
        self.position_holding_groups = set()
        self.state_at = {}
        self._feedback_snapshot = None
        self._feedback_snapshot_until = -math.inf

    def _actuator_feedback(self, now):
        complete = {}
        for group in self.transmission_groups:
            stamps = [self.state_at.get(j) for j in group.joints]
            if (any(t is None or now-t < 0 or now-t > 0.5 for t in stamps)
                    or max(stamps)-min(stamps) > 0.05):
                continue
            for joint in group.joints:
                complete[joint] = self.axis_type(self.pos[joint], self.vel[joint], 0.0)
        return self.transmission.joint_to_actuator(complete)

    @staticmethod
    def _has_position_target(motor):
        # CERB zero-Kp enable and damping frames cannot drive position,
        # even though their payload contains a position field.
        return motor.kind != "cerb" or motor.last_cmd.get("kp", 0.0) > 0.0

    def publish_transmission_commands(self, models, now):
        with self._transmission_lock():
            for motor in models.values():
                motor.applied_joint_nm = 0.0
            axes = self._feedback_snapshot_at(now)
            efforts = {}
            positions = {}
            position_targets = {}
            for group in self.transmission_groups:
                members = [(a, models.get(self.actuator_motor_ids[a])) for a in group.actuators]
                healthy = all(
                    motor is not None and motor.linked and motor.enabled and motor.last_cmd
                    and all(k in motor.last_cmd and math.isfinite(motor.last_cmd[k])
                            for k in ("pos_rad", "vel_rad_s", "kp", "kd", "tau_nm"))
                    and (self.control_mode != "position" or self._has_position_target(motor))
                    and a in axes and 0 <= now-getattr(motor, "last_cmd_at", 0) <= 0.5
                    and (not self.fw_lifecycle or
                         (self.fw_lifecycle.get(motor.id) == LIFECYCLE_ACTIVE and
                          now-getattr(self, "fw_status_at", 0) <= 0.5))
                    for a, motor in members)
                if not healthy:
                    if self.control_mode == 'position':
                        key = tuple(group.joints)
                        if key not in self.position_holding_groups:
                            for joint in group.joints:
                                self.hold_pos[joint] = self.pos[joint]
                            self.position_holding_groups.add(key)
                    continue
                if self.control_mode == "position":
                    self.position_holding_groups.discard(tuple(group.joints))
                    for a, motor in members:
                        position_targets[a] = self.axis_type(motor.last_cmd["pos_rad"])
                else:
                    torques = {}
                    for a, motor in members:
                        cmd = motor.last_cmd
                        limit = self.tau_limits.get(motor.id, self.tau_limit)
                        kp_joint, kd_joint = sim_joint_pd_gains(motor, cmd, limit)
                        torque = (kp_joint*(cmd["pos_rad"]-axes[a].position)
                                  + kd_joint*(cmd["vel_rad_s"]-axes[a].velocity)
                                  + cmd["tau_nm"])
                        torques[a] = max(-limit, min(limit, torque))
                    if group.position_dependent:
                        actuator_positions = {a: axes[a].position for a, _ in members}
                        converted = self.transmission.actuator_effort_to_joint(
                            torques, actuator_positions=actuator_positions)
                    else:
                        converted = self.transmission.actuator_effort_to_joint(torques)
                    efforts.update(converted)
                    for a, motor in members:
                        motor.applied_joint_nm = torques[a]
            if self.control_mode == "position" and position_targets:
                positions.update({j: axis.position for j, axis in
                                  self.transmission.actuator_to_joint(position_targets).items()})
            out = self._msg_type()
            if self.control_mode == "position":
                out.data = [positions.get(j, self.hold_pos[j]) for j in self.joints]
            else:
                out.data = [efforts.get(j, 0.0) for j in self.joints]
            self.pub.publish(out)

    def publish_commands(self, models):
        now = time.monotonic()
        with self._transmission_lock():
            if now - self.last_pub < self.publish_interval:
                return
            self.last_pub = now
            models = dict(models)
            if hasattr(self, "transmission"):
                self.publish_transmission_commands(models, now)
                return
            # 本拍**实际施加**的力矩先全部清零，再只给真正下发的那几台赋值——反馈电流
            # 从这里反算（见 MotorModel.report_current_a）。不能只清"这一拍被跳过的"，
            # 未使能 / 无命令 / 固件未授权的电机也在此一并归零：真机在这些状态下就是
            # 没电流。限频提前 return 的那几拍不动它，因为被控对象仍在吃上一次的力矩，
            # 反馈跟着保持才与台架现场一致。
            for m in models.values():
                m.applied_joint_nm = 0.0
            out = self._msg_type()
            # 没有有效下行命令时保持仿真器启动时的姿态；不能每拍把当前反馈
            # 重新当成目标，否则模型会在重力下自由下落后锁存新姿态。
            out.data = [self.hold_pos.get(joint, self.pos[joint])
                        for joint in self.joints]
            for mid, joint in self.joint_map.items():
                m = models.get(mid)
                cmd = m.last_cmd if m is not None else None
                authorized = not self.fw_lifecycle or self.fw_lifecycle.get(mid) == LIFECYCLE_ACTIVE
                if self.control_mode == "position":
                    index = self.joints.index(joint)
                    if m is not None and m.enabled and cmd and authorized and self._has_position_target(m):
                        target = cmd.get("pos_rad")
                        if target is not None and math.isfinite(target):
                            self.position_holding_groups.discard(joint)
                            out.data[index] = target
                            continue
                    if joint not in self.position_holding_groups:
                        self.hold_pos[joint] = self.pos[joint]
                        self.position_holding_groups.add(joint)
                    out.data[index] = self.hold_pos[joint]
                    continue
                if m is None or not m.enabled or not cmd:
                    continue
                # 固件没把这台放在运行态 ⇒ 真机上它就是没力矩（无抱闸，关节会塌）。
                # 主机侧照做：不发这一路，让它保持 0，别用幽灵力矩把机构顶住。
                if not authorized:
                    continue
                index = self.joints.index(joint)
                if "kp" not in cmd:
                    continue
                limit = self.tau_limits.get(mid, self.tau_limit)
                kp_joint, kd_joint = sim_joint_pd_gains(m, cmd, limit)
                driver = kp_joint * (cmd["pos_rad"] - self.pos[joint])
                damp = kd_joint * (cmd["vel_rad_s"] - self.vel[joint])
                torque = driver + damp + cmd["tau_nm"]
                out.data[index] = max(-limit, min(limit, torque))
                m.applied_joint_nm = out.data[index]
            self.pub.publish(out)

class CanMotorSim:
    bridge = None   # 由 main() 在 --gazebo 时注入 GazeboBridge
    # 型号库的逐台投影，由 __init__ 覆盖。类级缺省是给 `__new__` 造出来的测试替身
    # 用的——host 测试用 __new__ 跳过 __init__ 来单测某个方法，apply_control 会把
    # 这两个转交给 apply_sim_control（它自己就把 None 当"没配"）。
    joint_nm_per_amp = None
    gear_ratios = None
    def __init__(self, tty: str | None, cerb_ids, vaxor_ids, period_ms: int,
                 log_path: str | None, use_brs: bool = True,
                 data_bitrate_index: int | None = AUTO_DATA_BITRATE_INDEX,
                 fb_period_ms: int = 0, stagger_ms: float = 2.2,
                 r58_ids=(), safety_off_ids=(), dir_ccw_ids=(),
                 can_interface: str | None = None,
                 setup_can: bool = True,
                 control_socket_path: str | None = None,
                 probe_adapter: bool = False,
                 mit_torque_limits=None,
                 joint_nm_per_amp=None, gear_ratios=None,
                 mit_position_limits=None, mit_velocity_limits=None,
                 mit_kp_limits=None, mit_kd_limits=None, bus_transport=None,
                 clock=None, zero_init: bool = False):
        self.clock = clock or HostEpochClock()
        self.sync_period_ns = round(period_ms * 1_000_000)
        self.timing_metrics = {name: TimingMetric() for name in (
            'sync_period_ms', 'sync_jitter_ms', 'rx_queue_ms',
            'feedback_lateness_ms', 'feedback_queue_ms', 'trigger_to_tx_ms',
            'feedback_gap_ms', 'transport_send_ms', 'transport_receive_ms',
            'loop_work_ms', 'bridge_spin_ms', 'bridge_publish_ms',
            'control_service_ms')}
        self.response_metrics = {source: TimingMetric()
                                 for source in ('sync', 'fallback', 'command')}
        self.last_sync_stamp = None
        self.last_feedback = {}
        self.out_of_order_sync = 0
        self.feedback_over_period = 0
        # {motor_id: N·m/A}——**关节侧**「力矩 ÷ 电流」= Kt × 速比 × 效率。
        # 反馈电流由它反算（见 MotorModel.report_current_a），因而必须与真机
        # 型号库同源；launch 逐台传入。查不到的电机报 0 电流而不是猜系数。
        self.joint_nm_per_amp = dict(joint_nm_per_amp or {})
        # {motor_id: 速比}——反馈转速按它换算到电机侧。缺省时 vaxor 退回
        # VAXOR_GEAR_RATIO、cerb 无从可退（报 0 转速）。
        self.gear_ratios = dict(gear_ratios or {})
        # {motor_id: N·m}：MIT 解码量程，须匹配 Profile.mit_torque_limit_nm。
        # R58/R48 均为 300 N·m；不同于桥的 tau_limits 饱和钳位，混用会缩放 τ_ff。
        self.mit_torque_limits = dict(mit_torque_limits or {})
        self.mit_position_limits = dict(mit_position_limits or {})
        self.mit_velocity_limits = dict(mit_velocity_limits or {})
        self.mit_kp_limits = dict(mit_kp_limits or {})
        self.mit_kd_limits = dict(mit_kd_limits or {})
        for limits in (self.mit_torque_limits, self.mit_position_limits,
                       self.mit_velocity_limits, self.mit_kp_limits, self.mit_kd_limits):
            for node, value in limits.items():
                if not 1 <= node <= 127 or not math.isfinite(value) or value <= 0:
                    raise ValueError("CERB MIT scale needs node 1..127 and positive finite value")
        # V/E 诊断可能干扰适配器，默认关闭，仅取证时显式启用。
        self.probe_adapter = probe_adapter
        self.tty_path = tty
        self.can_interface = can_interface
        self.setup_can = setup_can
        self.bus_socket = bus_transport
        self._external_transport = bus_transport is not None
        self.use_brs = use_brs
        self.data_bitrate_index = data_bitrate_index
        (self.device_sync_feedback, self.feedback_sync_interval,
         self.stagger, self.fb_period) = feedback_cadence(
            period_ms, fb_period_ms, stagger_ms)
        # 仅 --fb-period-ms > 0 的降载模式启用墙钟兜底，保证反馈窗口间隔上界。
        # SYNC 可能慢于假定周期，单靠计数会越过固件 100 ms 离线门。
        # 保真模式 fb_period=inf，不触发兜底。
        self.last_window_at = 0.0
        self.window_count = 0          # 累计反馈窗口数（含 SYNC 驱动与兜底）
        self.sync_window_count = 0     # 其中由 SYNC 驱动的部分
        self.last_stats_at = 0.0
        self._stats_sync_mark = 0      # 体检差分的上一次采样基准
        self._stats_window_mark = 0
        self.tx_dropped = 0   # 发送队列满/串口错误丢帧
        self.bridge_stale_skips = 0  # 被控对象 /joint_states 缺失或陈旧导致的反馈跳过
        self._tx_error_reported = False
        self._tx_fail_streak = 0
        self._tx_stall_since = None
        self._tx_stall_sync_start = None
        self._last_socketcan_recovery_at = None
        self._socketcan_recoveries = 0
        self._tx_control = deque()   # SDO/应答/管理帧：优先于周期反馈
        self._tx_feedback = deque()  # 周期反馈：队列满时允许丢弃
        self._tx_active = None
        self.models_lock = threading.RLock()
        self.models = {i: MotorModel(i, "cerb",
                                     gear_ratio=self.gear_ratios.get(i),
                                     joint_nm_per_amp=self.joint_nm_per_amp.get(i),
                                     zero_init=zero_init)
                       for i in cerb_ids}
        self.models.update({i: MotorModel(i, "vaxor",
                                          gear_ratio=self.gear_ratios.get(i),
                                          joint_nm_per_amp=self.joint_nm_per_amp.get(i),
                                          zero_init=zero_init)
                            for i in vaxor_ids})
        for mid in r58_ids:
            if mid in self.models and self.models[mid].kind == "cerb":
                apply_cerb_device_model(self.models[mid], "r58")
        for mid, model in self.models.items():
            if model.kind == 'cerb' and mid in self.mit_torque_limits:
                limit = self.mit_torque_limits[mid]
                if not float(limit).is_integer() or not 0 < limit <= 500:
                    raise ValueError('CERB T_max must be an integer in 1..500')
                model.sdo_params[(0x2546, 0)] = int(limit)
            if model.kind == 'cerb' and mid in self.mit_kp_limits:
                limit = self.mit_kp_limits[mid]
                if not float(limit).is_integer() or not 0 < limit <= 5000:
                    raise ValueError('CERB Kp_max must be an integer in 1..5000')
                model.sdo_params[(0x2544, 0)] = int(limit)
            if model.kind == 'cerb' and mid in self.mit_kd_limits:
                limit = self.mit_kd_limits[mid]
                if not float(limit).is_integer() or not 0 < limit <= 500:
                    raise ValueError('CERB Kd_max must be an integer in 1..500')
                model.sdo_params[(0x2545, 0)] = int(limit)
            if model.kind == 'cerb' and mid in getattr(self, "mit_position_limits", {}):
                raw = round(float(self.mit_position_limits[mid]) * 100.0)
                if not 1 <= raw <= 1000:
                    raise ValueError('CERB P_max raw must be in 1..1000')
                model.sdo_params[(0x2542, 0)] = int(raw)
            if model.kind == 'cerb' and mid in getattr(self, "mit_velocity_limits", {}):
                raw = round(float(self.mit_velocity_limits[mid]) * 100.0)
                if not 1 <= raw <= 1000:
                    raise ValueError('CERB V_max raw must be in 1..1000')
                model.sdo_params[(0x2543, 0)] = int(raw)
        # 故意制造与固件记录不一致的场景：保护关 / 方向 CCW。
        for mid in safety_off_ids:
            if mid in self.models and self.models[mid].kind == "cerb":
                self.models[mid].sdo_params[(0x2650, 0x00)] = 1
        for mid in dir_ccw_ids:
            if mid in self.models and self.models[mid].kind == "cerb":
                self.models[mid].sdo_params[(0x2541, 0x00)] = 1
        # 请求的 id 若没匹配到任何 CERB 节点，两个开关都静默无效——操作员会拿到
        # 一次"匹配"的运行并误判固件的不一致门没触发（安全属性假阴性）。显式报出。
        for flag, ids in (("--safety-off", safety_off_ids),
                          ("--dir-ccw", dir_ccw_ids)):
            missed = [i for i in ids if i not in self.models
                      or self.models[i].kind != "cerb"]
            if missed:
                print(f"[sim] 警告：{flag} 的 id {missed} 未匹配任何 CERB 节点，"
                      f"不会产生不一致场景", file=sys.stderr)
        self.rx_buf = b""
        self._rxq = queue.Queue()   # 读线程 -> 主循环的已解析帧
        self._reader = None
        self.sync_seen = False
        self.sync_count = 0
        self.last_sync_at = None
        self.max_sync_gap = 0.0
        self.next_send = {}
        # ── 链路健康监测 ─────────────────────────────────────────────
        # 两侧一起静默时根因完全隐形：固件 TX FIFO（16 深）被自动重传占满后不再发
        # SYNC，而模拟器反馈是 SYNC 驱动的、也没活干。这里补两件事：长时间无帧自动
        # 重开通道（自愈；重开前先取一次 E 留判据），读线程猝死自动重启。
        self.canable_error = ""      # 最近一次 E 查询的应答值（仅静默期查）
        # 读线程留下的非帧文本行（V 的版本串等）——静默期没有帧行，不靠队列就只能
        # 靠 fd 直读，那会和读线程抢；故由读线程留痕、主线程消费。
        self._reply_lines = deque(maxlen=4)
        # V 探针的阳性对照是否已取得（configure() 里打基线）。没有它，静默期的
        # "V 无应答"分不清是适配器死了还是探针路径本身不工作。
        self._adapter_baseline = False
        self.last_rx_at = None       # 最近一次收到**有效 CAN 帧**的时刻
        self._recovery = None
        self.stall_recoveries = 0    # 自动重开通道次数
        self._reader_restarts = 0
        self.last_cerb_emit = 0.0
        self.control_socket_path = control_socket_path
        self._control_srv = None
        self.stop = False
        self.log_f = open(log_path, "w") if log_path else None
        self.fd = None
        if can_interface is None and bus_transport is None:
            if tty is None:
                raise ValueError("SLCAN transport requires a tty")
            self.fd = os.open(tty, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            # 独占锁：两个实例同时开同一个 CANable，会各自下发 SLCAN 配置并互相
            # 打断 → 表现为随机总线错乱、SYNC 间隔异常、某些电机不跟。宁可第二个
            # 实例立刻失败。
            try:
                fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                os.close(self.fd)
                self.fd = None
                if self.log_f:
                    self.log_f.close()
                raise SystemExit(
                    f"{tty} 已被另一个进程占用（很可能是残留的模拟器实例）；"
                    "先停掉它再启动，否则两条 SLCAN 流会互相打断。")

    def _ensure_socketcan_config(self):
        """SocketCAN 的前置条件归本模拟器负责——它是这条口唯一的消费者。

        SLCAN 那条路位时序在**适配器**里，本脚本能无权限自配（`S8/Y5/M0/A1/O`）；
        SocketCAN 的位时序在**内核**里、只有 root 能设，这就是两者的不对称。

        先 `--check` 与标定比对：**符合就一个字节都不碰**（与 udev/networkd 配好的
        情况共存，也不打断已经跑着的控制板）。不符才调 can_up.sh 施加；拿不到权限时
        拒绝启动并打印那一行命令——绝不"打开了就当能用"：2026-10-16 就是 bind 成功、
        打印 opened，然后 40 分钟发不出帧，页面表现为"一台电机都没有"。
        """
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "can_up.sh")
        if not os.path.isfile(script):
            print(f"[sim] 警告：找不到 {script}，跳过 CAN 配置校验", file=sys.stderr)
            return
        check = subprocess.run([script, "--check", self.can_interface],
                               capture_output=True, text=True)
        if check.returncode == 0:
            print(f"[sim] {self.can_interface} 配置符合台架标定（未改动接口）")
            return
        why = (check.stdout + check.stderr).strip() or "与标定不符"
        print(f"[sim] {self.can_interface} 配置不符台架标定（{why}），"
              f"调 can_up.sh 施加…")
        fix = subprocess.run([script, self.can_interface],
                             capture_output=True, text=True)
        if fix.returncode != 0:
            raise RuntimeError(
                f"{self.can_interface} 的位时序/txqueuelen 不符台架标定，自动施加也"
                f"失败：{(fix.stderr or fix.stdout).strip()}；请手动执行 "
                f"{script} {self.can_interface}")
        print(f"[sim] {self.can_interface} 已按标定重配——若控制板此前已在运行，"
              f"这次 down/up 会打断链路，需要复位控制板")

    def _open_socketcan(self):
        protocol = getattr(socket, "CAN_RAW", 1)
        level = getattr(socket, "SOL_CAN_RAW", 101)
        try:
            self.bus_socket = socket.socket(
                socket.PF_CAN, socket.SOCK_RAW, protocol
            )
            self.bus_socket.setsockopt(
                level, CAN_RAW_FD_FRAMES, struct.pack("=I", 1)
            )
            self.bus_socket.bind((self.can_interface,))
            self.bus_socket.setblocking(False)
        except OSError as error:
            if self.bus_socket is not None:
                self.bus_socket.close()
            self.bus_socket = None
            raise RuntimeError(
                f"cannot open CAN FD SocketCAN interface "
                f"'{self.can_interface}': {error}; check that it exists, is UP, "
                "and has CAN-FD bitrates configured"
            ) from error
        self._reader = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader.start()

    def configure(self):
        if self._external_transport:
            self._reader = threading.Thread(target=self._reader_loop, daemon=True)
            self._reader.start()
            return
        if self.can_interface is not None:
            if self.setup_can:
                self._ensure_socketcan_config()
            self._open_socketcan()
            return

        tty.setraw(self.fd, when=termios.TCSANOW)
        attrs = termios.tcgetattr(self.fd)
        # tty.setraw 不会修正继承的字符宽度。手工查询 CANable 时若把 tty
        # 留在 CS5/CS7，后续 SLCAN 命令会被截断，表现为“设备已打开但无帧”。
        attrs[2] = ((attrs[2] & ~termios.CSIZE) | termios.CS8
                    | termios.CLOCAL | termios.CREAD)
        attrs[2] &= ~(termios.PARENB | termios.CSTOPB)
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        if self.data_bitrate_index is None:
            version = self._probe_version()
            self.data_bitrate_index = self._bitrate_for_version(version)
            if version:
                print(f"[sim] CANable V={version}; 自动选择 Y{self.data_bitrate_index}")
            else:
                print(f"[sim] 未读到 CANable V 响应；回退 Y{self.data_bitrate_index}，"
                      "如仍 ACK error 请显式指定 --data-bitrate-index")
        # CANable SLCAN 配置命令按 150 ms 间隔发送；
        # 非上游 CANable2 固件可用 CLI 覆盖其 Y 索引。
        for cmd in slcan_config_commands(self.data_bitrate_index):
            self._write(cmd, drop_ok=False)
            time.sleep(0.15)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        # 配置期（含 V 探测）不用读线程；配置完再起，避免与探测抢 fd。
        self._reader = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader.start()
        # 基线：此刻总线健康，走**读线程那条路**再问一次 V。它同时验证探针路径
        # 本身可用——静默期的 "V 无应答" 只有在这条基线存在时才是判据。
        if self.probe_adapter:
            baseline = self._probe_adapter_alive()
            self._adapter_baseline = baseline is not None
            print(f"[sim] CANable V 基线={baseline!r}" if baseline is not None else
                  "[sim] ⚠ CANable V 基线未取到（探针路径不工作，静默期的无应答"
                  "不可作判据）")

    def _probe_version(self) -> str | None:
        """读取 CANable 的 V 响应；只用于选择数据位率，不消费 CAN 帧。"""
        self._write(b"V\r", drop_ok=False)
        deadline = time.monotonic() + 0.6
        buf = b""
        while time.monotonic() < deadline:
            wait = max(0.0, min(0.05, deadline - time.monotonic()))
            readable, _, _ = select.select([self.fd], [], [], wait)
            if not readable:
                continue
            try:
                buf += os.read(self.fd, 256)
            except BlockingIOError:
                continue
            for raw in buf.split(b"\r"):
                line = raw.decode("ascii", errors="ignore").strip()
                if line and not line.startswith(("t", "T", "d", "D", "b", "B")):
                    return line
        return None

    @staticmethod
    def _bitrate_for_version(version: str | None) -> int:
        if version:
            for prefix, index in SLCAN_VERSION_DATA_BITRATE.items():
                if version.startswith(prefix):
                    return index
        return DEFAULT_DATA_BITRATE_INDEX

    def _write(self, data: bytes, drop_ok: bool) -> bool:
        """带 EAGAIN 重试的串口写。

        drop_ok=False（开通道的配置命令）——重试超时后照旧抛出：启动期写不进去
        是配置错误，要立刻暴露。
        drop_ok=True（周期反馈/回显）——超时则丢这一帧并计数，绝不退出。
        """
        deadline = time.monotonic() + TX_RETRY_S
        while True:
            try:
                os.write(self.fd, data)
                return True
            except BlockingIOError:
                if not drop_ok:
                    raise
                if time.monotonic() >= deadline:
                    self.tx_dropped += 1
                    return False
                time.sleep(0.001)

    def _note_tx_failure(self, now=None):
        now = time.monotonic() if now is None else now
        self._tx_fail_streak = getattr(self, "_tx_fail_streak", 0) + 1
        if getattr(self, "_tx_stall_since", None) is None:
            self._tx_stall_since = now
            self._tx_stall_sync_start = getattr(self, "sync_count", 0)

    def _pump_tx(self, now=None):
        """非阻塞发送 CAN 帧；控制响应优先于可丢弃的周期反馈。"""
        if self.bus_socket is not None:
            budget = TX_PUMP_BUDGET
            if hasattr(self.bus_socket, 'send_batch'):
                while budget > 0:
                    batch = []
                    batch_bytes = 0
                    expected_len = None
                    while len(batch) < 64:
                        if not batch and self._tx_active is not None:
                            origin, item = 'active', self._tx_active
                        elif self._tx_control:
                            origin, item = 'control', self._tx_control[0]
                        elif self._tx_feedback:
                            origin, item = 'feedback', self._tx_feedback[0]
                        else:
                            break
                        line_len = len(item["line"])
                        if expected_len is None:
                            expected_len = line_len
                        elif line_len != expected_len:
                            break
                        if batch and batch_bytes + line_len > budget:
                            break
                        if origin == 'active':
                            self._tx_active = None
                        elif origin == 'control':
                            self._tx_control.popleft()
                        else:
                            self._tx_feedback.popleft()
                        batch.append((origin, item))
                        batch_bytes += line_len
                    if not batch:
                        return
                    try:
                        sent = self.timing_metrics['transport_send_ms'].measure(
                            self.bus_socket.send_batch, [it["line"] for _, it in batch],
                            monotonic_ns=self.clock.monotonic_ns)
                    except BlockingIOError:
                        self._tx_active = batch[0][1]
                        for origin, item in reversed(batch[1:]):
                            if origin == 'control':
                                self._tx_control.appendleft(item)
                            else:
                                self._tx_feedback.appendleft(item)
                        return
                    except OSError as error:
                        self.tx_dropped += 1
                        if not self._tx_error_reported:
                            label = getattr(self.bus_socket, 'label', None) or self.can_interface
                            print(
                                f"[sim] SocketCAN send on {label} failed "
                                f"(errno={error.errno}: {error}); "
                                "check interface state and CAN-FD configuration",
                                file=sys.stderr,
                            )
                            self._tx_error_reported = True
                        self._tx_active = None
                        for origin, item in reversed(batch[1:]):
                            if origin == 'control':
                                self._tx_control.appendleft(item)
                            else:
                                self._tx_feedback.appendleft(item)
                        return
                    for _, item in batch[:sent]:
                        self._record_tx(item)
                        budget -= len(item["line"])
                    for origin, item in reversed(batch[sent:]):
                        if origin == 'active':
                            self._tx_active = item
                        elif origin == 'control':
                            self._tx_control.appendleft(item)
                        else:
                            self._tx_feedback.appendleft(item)
                return
            while budget > 0:
                if self._tx_active is None:
                    if self._tx_control:
                        self._tx_active = self._tx_control.popleft()
                    elif self._tx_feedback:
                        self._tx_active = self._tx_feedback.popleft()
                    else:
                        return
                item = self._tx_active
                try:
                    written = self.timing_metrics['transport_send_ms'].measure(
                        self.bus_socket.send, item["line"],
                        monotonic_ns=self.clock.monotonic_ns)
                except BlockingIOError:
                    self._note_tx_failure(now)
                    return
                except OSError as error:
                    self.tx_dropped += 1
                    self._note_tx_failure(now)
                    if not self._tx_error_reported:
                        label = getattr(self.bus_socket, 'label', None) or self.can_interface
                        print(
                            f"[sim] SocketCAN send on {label} failed "
                            f"(errno={error.errno}: {error}); "
                            "check interface state and CAN-FD configuration",
                            file=sys.stderr,
                        )
                        self._tx_error_reported = True
                    self._tx_active = None
                    return
                if written != len(item["line"]):
                    self.tx_dropped += 1
                    self._tx_active = None
                    continue
                self._record_tx(item)
                self._tx_active = None
                budget -= written
            return

        budget = TX_PUMP_BUDGET
        while budget > 0:
            if self._tx_active is None:
                if self._tx_control:
                    self._tx_active = self._tx_control.popleft()
                elif self._tx_feedback:
                    self._tx_active = self._tx_feedback.popleft()
                else:
                    return
            item = self._tx_active
            try:
                written = self.timing_metrics['transport_send_ms'].measure(
                    os.write, self.fd, item["line"][item["offset"]:],
                    monotonic_ns=self.clock.monotonic_ns)
            except BlockingIOError:
                return
            except OSError:
                self.tx_dropped += 1
                self._tx_active = None
                return
            if written <= 0:
                return
            item["offset"] += written
            budget -= written
            if item["offset"] != len(item["line"]):
                return
            self._record_tx(item)
            self._tx_active = None

    def _record_tx(self, item) -> None:
        self._tx_fail_streak = 0
        self._tx_stall_since = None
        self._tx_stall_sync_start = None
        sent = self.clock.stamp()
        model = item["model"]
        if model:
            model.tx_count += 1
        timing = item.get('timing')
        if timing is not None:
            timing = {**timing, 'sent': sent}
            previous = self.last_feedback.get(model.id)
            if previous is not None:
                gap = sent['monotonic_ns'] - previous['sent']['monotonic_ns']
                timing['gap_ms'] = gap / 1e6
                self.timing_metrics['feedback_gap_ms'].add(gap)
            self.last_feedback[model.id] = timing
            self.timing_metrics['feedback_queue_ms'].add(
                sent['monotonic_ns'] - timing['encoded']['monotonic_ns'])
            trigger = timing['trigger']
            if trigger is not None:
                delay = sent['monotonic_ns'] - trigger['monotonic_ns']
                self.timing_metrics['trigger_to_tx_ms'].add(delay)
                self.response_metrics[trigger['source']].add(delay)
                period_ns = (round(self.fb_period * 1e9)
                             if math.isfinite(self.fb_period) else self.sync_period_ns)
                if delay > period_ns:
                    self.feedback_over_period += 1
        if self.log_f:
            self.log_f.write(json.dumps({
                "t": round(sent['monotonic_ns'] / 1e9, 4), "dir": "tx",
                "time": sent, "timing": timing,
                "bus": getattr(self, "bus_index", 0),
                "tag": item["tag"], "id": item["can_id"],
                "data": item["payload"].hex()}) + "\n")

    def send(self, can_id: int, payload: bytes, is_fd: bool = True,
             brs: bool = True, model: "MotorModel | None" = None,
             tag: str = "", *, trigger=None, deadline=None):
        encoded = self.clock.stamp()
        frame = (
            pack_socketcan_frame(can_id, payload, is_fd, brs)
            if self.bus_socket is not None
            else slcan_line(can_id, payload, is_fd, brs)
        )
        # 周期反馈可丢；SDO/控制回显不能被反馈队列长期挤压。
        queue = (self._tx_feedback if tag in ("cerb_fb", "vaxor_status")
                 else self._tx_control)
        timing = None
        if tag in ("cerb_fb", "cerb_reply", "vaxor_status", "vaxor_reply"):
            timing = {'encoded': encoded, 'trigger': trigger, 'tag': tag}
            if deadline is not None:
                self.timing_metrics['feedback_lateness_ms'].add(max(
                    0, encoded['monotonic_ns'] - round(deadline * 1e9)))
        new_item = {"line": frame, "offset": 0, "model": model,
                    "tag": tag, "can_id": can_id, "payload": payload,
                    "timing": timing}
        if tag in ("vaxor_reply", "cerb_reply") and model is not None:
            for idx in range(len(self._tx_control) - 1, -1, -1):
                existing = self._tx_control[idx]
                if existing["tag"] == tag and existing["model"] is model:
                    self._tx_control[idx] = new_item
                    return
        if len(queue) >= TX_QUEUE_MAX:
            self.tx_dropped += 1
            return
        queue.append(new_item)

    def log_rx(self, can_id: int, data: bytes, tag: str, received=None):
        m = self._model_for_downlink(can_id)
        if m:
            m.rx_count += 1
        if self.log_f:
            handled = self.clock.stamp()
            self.log_f.write(json.dumps({
                "t": round(handled['monotonic_ns'] / 1e9, 4),
                "time": handled, "received": received, "dir": "rx", "tag": tag,
                "bus": getattr(self, "bus_index", 0),
                "id": can_id, "data": data.hex()}) + "\n")

    def _reply_cerb_command(self, m: "MotorModel", received=None):
        # 单元测试可能通过 __new__ 构造轻量实例，未初始化 clock/_tx_control 时跳过发送。
        if getattr(self, "clock", None) is None or not hasattr(self, "_tx_control"):
            return
        bridge = getattr(self, "bridge", None)
        if bridge is not None and not bridge.feedback_available(m.id):
            self.bridge_stale_skips += 1
            return
        self.send(0x300 + m.id, m.cerb_frame(), True,
                  getattr(self, "use_brs", True), m, "cerb_reply",
                  trigger={**(received or self.clock.stamp()), 'source': 'command'})

    def _decode_cerb_command(self, node: int, data: bytes):
        return cerb_decode_command(
            data,
            self.models[node].sdo_params[(0x2546, 0)],
            self.models[node].sdo_params[(0x2542, 0)] * 0.01,
            self.models[node].sdo_params[(0x2543, 0)] * 0.01,
            self.models[node].sdo_params[(0x2544, 0)],
            self.models[node].sdo_params[(0x2545, 0)])

    def _model_for_downlink(self, can_id: int):
        # CERB MIT 0x110|id(1..15)；VAXOR 命令 0x501+4n / 控制 0x502+4n
        node = can_id - 0x110
        if 1 <= node <= 15 and node in self.models \
                and self.models[node].kind == "cerb" \
                and self.models[node].linked:
            return self.models[node]
        for base, kind in ((0x501, "vaxor"), (0x502, "vaxor")):
            delta = can_id - base
            if delta >= 4 and delta % 4 == 0 and (delta // 4) in self.models \
                    and self.models[delta // 4].kind == kind \
                    and self.models[delta // 4].linked:
                return self.models[delta // 4]
        return None

    def send_sdo_abort(self, node: int, data: bytes, index: int,
                       model) -> None:
        """回一条 SDO 中止，**码分层**：索引不在字典 → 对象不存在；索引在而子索引
        没有 → 子索引不存在（2026-10-15 真机实测）。"""
        code = (CERB_SDO_ABORT_NO_SUBINDEX if index in CERB_OBJECT_INDICES
                else CERB_SDO_ABORT_NO_OBJECT)
        self.send(0x580 + node,
                  bytes([0x80, data[1], data[2], data[3],
                         code & 0xFF, (code >> 8) & 0xFF,
                         (code >> 16) & 0xFF, (code >> 24) & 0xFF]),
                  True, self.use_brs, model, "sdo_abort")

    def handle_sdo(self, node: int, data: bytes) -> None:
        """SDO 从站：身份串（0x1008:00 分段上传）+ 易失管理对象（快速读/写）。

        厂家属具书 §4.3：上传发起 40 08 10 00 → 应答 41 08 10 00 + 总字节数；
        随后 60/70 交替取段 → 应答 000 t nnn c + 7 字节数据。
        """
        m = self.models.get(node)
        if m is None or m.kind != "cerb" or not m.linked:
            return
        m.rx_count += 1
        command = data[0]
        index = data[1] | (data[2] << 8)
        sub = data[3]
        key = (index, sub)
        if command == 0x23:
            # 4 字节快速写：0x2539:00 为 Flash 保存码，其余对象存起来并回写成功 ack（0x60）。
            if key == (0x2539, 0x00):
                self.send(0x580 + node,
                          bytes([0x60, data[1], data[2], data[3], 0, 0, 0, 0]),
                          True, self.use_brs, m, "sdo_write_ack")
                return
            if key in m.sdo_params:
                val = int.from_bytes(data[4:8], "little", signed=True)
                if ((key in ((0x2542, 0), (0x2543, 0)) and not (1 <= val <= 1000)) or
                        (key == (0x2544, 0) and not (1 <= val <= 5000)) or
                        (key in ((0x2545, 0), (0x2546, 0)) and not (1 <= val <= 500))):
                    self.send_sdo_abort(node, data, index, m)
                    return
                m.sdo_params[key] = val
                self.send(0x580 + node,
                          bytes([0x60, data[1], data[2], data[3], 0, 0, 0, 0]),
                          True, self.use_brs, m, "sdo_write_ack")
            else:
                self.send_sdo_abort(node, data, index, m)
            return
        if command == 0x40:
            if key == (0x2530, 0):
                self.send(0x580 + node, bytes([0x43, data[1], data[2], 0]) +
                          node.to_bytes(4, 'little'), True, self.use_brs, m, 'sdo_read')
                return
            if key in m.sdo_params:
                # 快速上传（0x43）+ 当前值（小端有符号 32 位）。
                raw = int(m.sdo_params[key]).to_bytes(4, "little", signed=True)
                self.send(0x580 + node,
                          bytes([0x43, data[1], data[2], data[3]]) + raw,
                          True, self.use_brs, m, "sdo_read")
                return
            # 身份串只挂在 :00（真机 :01/:02 回"子索引不存在"）。
            if index != 0x1008 or sub != 0x00:
                self.send_sdo_abort(node, data, index, m)
                return
            m.sdo_offset = 0
            size = len(m.identity)
            self.send(0x580 + node,
                      bytes([0x41, 0x08, 0x10, 0x00, size & 0xFF,
                             (size >> 8) & 0xFF, 0, 0]),
                      True, self.use_brs, m, "sdo_initiate")
            return
        if (command & 0xE0) == 0x60:  # 分段上传请求（bit4 = 切换位）
            chunk = m.identity[m.sdo_offset:m.sdo_offset + 7]
            m.sdo_offset += len(chunk)
            last = m.sdo_offset >= len(m.identity)
            unused = (7 - len(chunk)) if last else 0
            head = ((command >> 4) & 1) << 4 | (unused << 1) | (1 if last else 0)
            self.send(0x580 + node, bytes([head]) + chunk.ljust(7, b"\x00"),
                      True, self.use_brs, m, "sdo_segment")

    def handle_downlink(self, can_id: int, data: bytes, is_fd: bool, *, received=None):
        if can_id == 0x080:  # CERB SYNC（经典 0B），链路存活探针与调度基准
            received = received or self.clock.stamp()
            if (self.last_sync_stamp is not None
                    and received['monotonic_ns'] < self.last_sync_stamp['monotonic_ns']):
                self.out_of_order_sync += 1
                return
            now = received['monotonic_ns'] / 1e9
            if self.last_sync_stamp is not None:
                period = received['monotonic_ns'] - self.last_sync_stamp['monotonic_ns']
                self.timing_metrics['sync_period_ms'].add(period)
                self.timing_metrics['sync_jitter_ms'].add(abs(period - self.sync_period_ns))
            if self.last_sync_at is not None:
                gap = now - self.last_sync_at
                self.max_sync_gap = max(self.max_sync_gap, gap)
                if gap > 0.1:
                    print(f"[sim] SYNC 间隔异常：{gap:.3f}s（可能是控制帧负载/总线错误）")
            self.last_sync_at = now
            if not self.sync_seen:
                self.sync_seen = True
                print("[sim] 收到首个 SYNC，链路已通，开始 SYNC 对齐错峰上报")
            self.sync_count += 1
            self.last_sync_stamp = {**received, 'source': 'sync',
                                    'sequence': self.sync_count}
            # 真实设备在 SYNC 后窗口上报：按反馈周期折算 SYNC 间隔，9 帧从
            # 窗口起点按 stagger 错峰，跨窗口的末槽 deadline 进入队列而不覆盖。
            if (self.sync_count - 1) % self.feedback_sync_interval == 0:
                self.register_feedback_window(now, self.last_sync_stamp)
                self.sync_window_count += 1
            return
        if can_id == 0x210:
            if not is_fd or len(data) != 64:
                return
            nodes = [node for node in data[56:62] if node]
            if (any(data[54:56]) or any(data[62:64]) or any(n > 127 for n in nodes)
                    or len(nodes) != len(set(nodes))):
                return
            for slot in range(6):
                node = data[56 + slot]
                m = self.models.get(node)
                if m is None or m.kind != "cerb" or not m.linked:
                    continue
                subframe = data[slot * 9:slot * 9 + 9]
                cmd = self._decode_cerb_command(m.id, subframe)
                if cmd is None:
                    continue
                m.enabled = cmd["enabled"]
                m.last_cmd_at = time.monotonic()
                m.last_cmd = cmd
                if cmd["enabled"]:
                    m.tgt_deg = cmd["pos_rad"] * 180.0 / PI
                m.rx_count += 1
                self._reply_cerb_command(m, received)
            self.log_rx(can_id, data, "cerb_multi_mit", received)
            return
        if 0x601 <= can_id <= 0x67F and len(data) >= 8:  # SDO 请求 0x600+node
            self.handle_sdo(can_id - 0x600, data)
            return
        m = self._model_for_downlink(can_id)
        if m is None:
            return
        if (m.kind == "cerb" and 1 <= m.id <= 15
                and can_id == (0x110 | m.id) and is_fd and len(data) == 12):
            cmd = self._decode_cerb_command(m.id, data)
            if cmd is None:
                return
            m.enabled = cmd["enabled"]
            m.last_cmd_at = time.monotonic()
            m.last_cmd = cmd
            if cmd["enabled"]:
                m.tgt_deg = cmd["pos_rad"] * 180.0 / PI
            self.log_rx(can_id, data, "cerb_mit", received)
            self._reply_cerb_command(m, received)
        elif m.kind == "vaxor" and can_id == 0x502 + 4 * m.id:
            m.enabled = bool(data[0])
            m.last_cmd_at = time.monotonic()
            m.last_cmd = {"run": bool(data[0]), "set_zero": bool(data[1]),
                          "mode": data[2]}
            self.log_rx(can_id, data, "vaxor_ctrl", received)
        elif m.kind == "vaxor" and can_id == 0x501 + 4 * m.id:
            cmd = vaxor_decode_command(data)
            if cmd is None:
                return
            m.tgt_motor_rad = cmd["position_motor_rad"]
            m.last_cmd_at = time.monotonic()
            m.last_cmd = cmd
            self.log_rx(can_id, data, "vaxor_mit", received)
            # 没有完整被控对象反馈时不伪造上电零位。
            if self.bridge is not None and not self.bridge.feedback_available(m.id):
                self.bridge_stale_skips += 1
                return
            # 手册：MIT 命令逐帧应答。
            self.send(0x701 + 4 * m.id, m.vaxor_reply_frame(), True,
                      self.use_brs, m, "vaxor_reply",
                      trigger={**(received or self.clock.stamp()), 'source': 'command'})

    def register_feedback_window(self, now: float, trigger=None) -> None:
        """登记一轮反馈窗口（按 stagger 错峰），并记账。"""
        schedule_feedback_window(
            self.next_send,
            sorted(mid for mid, m in self.models.items() if m.linked),
            now, self.stagger,
            trigger or {**self.clock.stamp(round(now * 1e9)), 'source': 'fallback'})
        self.last_window_at = now
        self.window_count += 1

    def maybe_fallback_window(self, now: float) -> bool:
        """墙钟兜底：距上次窗口已达 fb_period 就补一轮，返回是否补了。

        窗口原本**只**由 SYNC 计数驱动，周期 = interval × **实际** SYNC 周期；
        而 SYNC 是固件侧事件，实际节拍可能远慢于 --period-ms 假定值（本台架
        2026-10-13 实测仅 12~24Hz），窗口被拉长到 3×SYNC ≈ 120ms，越过固件
        100ms 离线门 → 全台架 OFFLINE↔重连抖动 → 重连清空 profile → NaN。
        兜底让 --fb-period-ms 成为反馈周期的**上界**，与 SYNC 快慢解耦。
        """
        if now - self.last_window_at < self.fb_period:
            return False
        self.register_feedback_window(now)
        return True

    def emit_one(self, mid: int, deadline: FeedbackDeadline):
        m = self.models[mid]
        if not m.linked:
            return
        if self.bridge is not None and not self.bridge.feedback_available(mid):
            self.bridge_stale_skips += 1
            return
        # --no-brs：FD 帧数据段也走仲裁 1M，用于隔离 BRS 数据相位问题。
        if m.kind == "cerb":
            self.send(0x300 + mid, m.cerb_frame(), True, self.use_brs, m,
                      "cerb_fb", trigger=deadline.trigger, deadline=deadline.due)
        else:
            self.send(0x702 + 4 * mid, m.vaxor_status_frame(), True,
                      self.use_brs, m, "vaxor_status",
                      trigger=deadline.trigger, deadline=deadline.due)

    def emit_cerb(self):
        for mid, m in self.models.items():
            if m.kind == "cerb":
                self.send(0x300 + mid, m.cerb_frame(), True, True, m,
                          "cerb_fb")
        self.last_cerb_emit = time.monotonic()

    def emit_vaxor(self):
        for mid, m in self.models.items():
            if m.kind == "vaxor":
                self.send(0x702 + 4 * mid, m.vaxor_status_frame(), True, True,
                          m, "vaxor_status")

    def _reader_loop(self):
        """独立读取线程：尽快读取物理总线，并把帧交给主循环处理。"""
        sock = self.bus_socket
        if sock is not None:
            while not self.stop:
                if getattr(sock, 'polling', False) is not True:
                    try:
                        readable, _, _ = select.select([sock], [], [], 0.05)
                    except (OSError, ValueError):
                        return
                    if not readable:
                        continue
                try:
                    frame = self.timing_metrics['transport_receive_ms'].measure(
                        sock.recv, CANFD_MTU,
                        monotonic_ns=self.clock.monotonic_ns)
                except BlockingIOError:
                    if getattr(sock, 'polling', False) is True:
                        time.sleep(0.002)
                    continue
                except OSError:
                    return
                parsed = parse_socketcan_frame(frame)
                if parsed:
                    self._enqueue_rx(parsed)
            return

        # SLCAN 串口接收与 rclpy/Gazebo 桥隔离，避免串口压力令 CANable 停发 ACK。
        while not self.stop:
            try:
                r, _, _ = select.select([self.fd], [], [], 0.05)
            except (OSError, ValueError):
                return
            if not r:
                continue
            try:
                chunk = self.timing_metrics['transport_receive_ms'].measure(
                    os.read, self.fd, 4096,
                    monotonic_ns=self.clock.monotonic_ns)
            except BlockingIOError:
                continue
            except OSError:
                return
            if not chunk:
                continue
            self.rx_buf += chunk
            while b"\r" in self.rx_buf:
                line, self.rx_buf = self.rx_buf.split(b"\r", 1)
                self._classify_line(line)
            self._consume_control_reply()

    def _classify_line(self, line: bytes):
        """一条以 \\r 收尾的输入：CAN 帧入队，命令应答（V/E）留痕。

        命令应答不是 CAN 帧，parse_slcan 会返回 None——此前被静默丢掉，那正是
        本工具长期看不见适配器状态的原因。
        """
        text = line.decode(errors="replace").strip()
        match = _CANABLE_ERR_RE.search(text)
        if match:
            self.canable_error = match.group(1)
            return
        if "CANable Error Register" in text:
            return
        parsed = parse_slcan(text)
        if parsed:
            self._enqueue_rx(parsed)
        elif text:
            self._reply_lines.append(text)

    def _consume_control_reply(self):
        """取出缓冲里**未成行**的命令应答。

        ⚠ V/E 的应答都不以 \\r 结尾（2026-10-12 实测：E 应答会与下一条帧粘成
        一行）。正常有帧流时下一条帧的 \\r 会把它们顶出来；但**静默期正是要问
        V/E 的时候**，没有帧流 ⇒ 应答会一直留在 rx_buf 里读不到。判据：帧行必
        以 t/T/d/D/b/B 开头，否则就是应答文本。
        """
        if not self.rx_buf:
            return
        match = _CANABLE_ERR_RE_B.search(self.rx_buf)
        if match:
            self.canable_error = match.group(1).decode()
            self.rx_buf = self.rx_buf[match.end():]
            return
        if self.rx_buf[:1] and self.rx_buf[:1] not in _SLCAN_FRAME_HEADS:
            text = self.rx_buf.decode(errors="replace").strip()
            if text:
                self._reply_lines.append(text)
            self.rx_buf = b""

    def _enqueue_rx(self, parsed):
        # 在接收线程打点，保留主循环排队时间。此处是主机收到帧的时刻。
        self._rxq.put((*parsed, self.clock.stamp()))

    def _drain_rx(self):
        """主循环侧：把读线程已入队的帧全部处理掉。"""
        while True:
            try:
                can_id, data, is_fd, received = self._rxq.get_nowait()
                self.last_rx_at = received['monotonic_ns'] / 1e9
            except queue.Empty:
                return
            self.timing_metrics['rx_queue_ms'].add(
                self.clock.monotonic_ns() - received['monotonic_ns'])
            self.handle_downlink(can_id, data, is_fd, received=received)

    def timing_status(self):
        return {
            'clock': self.clock.status(),
            'rx_timestamp_source': 'host_receive',
            'tx_timestamp_source': 'transport_send_return',
            'last_sync': self.last_sync_stamp,
            'sync_age_ms': ((self.clock.monotonic_ns() - self.last_sync_stamp['monotonic_ns']) / 1e6
                            if self.last_sync_stamp is not None else None),
            'out_of_order_sync': self.out_of_order_sync,
            'feedback_over_period': self.feedback_over_period,
            'response_by_source_ms': {name: metric.status()
                                      for name, metric in self.response_metrics.items()},
            'last_feedback': {str(mid): frame for mid, frame in self.last_feedback.items()},
            **{name: metric.status() for name, metric in self.timing_metrics.items()},
        }

    def report(self):
        print("\n=== 模拟器节点状态 ===")
        for mid in sorted(self.models):
            m = self.models[mid]
            if m.kind == "cerb":
                extra = f"pos={m.pos_deg:.1f}deg tgt={m.tgt_deg:.1f}"
            else:
                extra = f"pos={m.pos_motor_rad:.2f}rad_m tgt={m.tgt_motor_rad:.2f}"
            print(f"  {m.kind:5s} id={mid:d} tx={m.tx_count:5d} "
                  f"rx={m.rx_count:4d} en={int(m.enabled)} {extra} "
                  f"last={m.last_cmd}")
        print(f"  SYNC(0x080) seen: {self.sync_seen}")
        print(f"  SYNC max gap: {self.max_sync_gap:.4f}s")
        if self.tx_dropped:
            print(f"  发送背压丢帧: {self.tx_dropped}（周期反馈可丢，控制响应应检查总线负载）")
        print(f"  TX queue: control={len(self._tx_control)} "
              f"feedback={len(self._tx_feedback)}")
        if self.log_f:
            self.log_f.flush()

    def _probe_adapter_alive(self, timeout: float = 0.6) -> str | None:
        """问一次 V（版本）判断适配器**串口侧**是否还活着；无应答返回 None。

        V 有阳性对照：开通道时 _probe_version 用同一条命令读到过版本串，且
        configure() 会把基线打进日志。所以"静默期问 V 无应答"只可能是适配器真的
        哑了，不是这条命令不被支持——这正是 E 做不到的（E 是非标准命令，且曾有
        周期轮询加剧锁存的观察，见 __init__ 的健康监测注释）。
        """
        self._reply_lines.clear()
        try:
            self._write(b"V\r", drop_ok=True)
        except OSError:
            return None
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._reply_lines:
                return self._reply_lines[-1]
            time.sleep(0.01)
        return None

    def _query_canable_error(self, timeout: float = 0.5) -> str | None:
        """问一次 CANable 的 E（错误寄存器）；无应答返回 None。

        E 读的是适配器**CAN 控制器**的错误态，与 V 的串口侧存活是两件事——只有
        V 答得出来时这个读数才有意义。非标准命令，只在静默期问。
        """
        self.canable_error = ""
        try:
            self._write(b"E\r", drop_ok=True)
        except OSError:
            return None
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.canable_error:
                return self.canable_error
            time.sleep(0.01)
        return None

    def _recover_latched_bus(self):
        """长时间收不到帧：先取适配器判据，再重下发整条 SLCAN 配置序列。

        实测（2026-10-12）：单独 C（关通道）清不掉；必须重走
        C→S8→Y<n>→M0→A1→O。重开后固件**不用复位**就能把被重传占住的 TX FIFO
        排空，SYNC 自动回到 50Hz。

        适配器是否真的"锁存"是**未决**问题（2026-10-14 的数据相位结论与之冲突）。
        加了 --probe-adapter 时，重开前先问 V/E 留判据：V 无应答 ⇒ 适配器串口侧已
        死（锁存说成立）；V 有应答而 E≠0 ⇒ 适配器活着但它的 CAN 控制器在错误态。
        默认**不问**——诊断不应改变被测对象，理由见 __init__ 的 probe_adapter。
        """
        self.stall_recoveries += 1
        if getattr(self, 'nonblocking_recovery', False):
            commands = []
            if self.probe_adapter:
                self._reply_lines.clear()
                self.canable_error = ''
                commands.extend([('V', b'V\r', 0.6), ('E', b'E\r', 0.5)])
            commands.extend(('config', cmd, 0.15)
                            for cmd in slcan_config_commands(self.data_bitrate_index))
            self._recovery = {'commands': deque(commands), 'pending': None,
                              'offset': 0, 'ready_at': time.monotonic(), 'version': None}
            self._tx_control.clear(); self._tx_feedback.clear(); self.next_send.clear()
            self._tx_active = None
            print(f'[sim] bus {self.bus_index} 静默，逐步重开通道（其他通道继续服务）')
            return
        if not self.probe_adapter:
            print(f"[sim] ⚠ 总线静默 >3s（第 {self.stall_recoveries} 次）：重开通道…"
                  "（加 --probe-adapter 可在重开前取适配器 V/E 判据）")
            self._reopen_channel()
            return
        alive = self._probe_adapter_alive()
        if alive is None:
            # 基线由 configure() 打印；无基线时（老进程/异常启动）不下结论。
            verdict = ("无应答 ⇒ 适配器串口侧已死" if self._adapter_baseline
                       else "无应答（无基线，不能作判据）")
            error_text = ""
        else:
            error = self._query_canable_error()
            verdict = f"应答={alive!r} ⇒ 适配器串口侧存活"
            error_text = f"；E={error if error is not None else '无应答'}"
        print(f"[sim] ⚠ 总线静默 >3s（第 {self.stall_recoveries} 次）：V={verdict}"
              f"{error_text}；重开通道…")
        self._reopen_channel()

    def _service_recovery(self, now):
        now = time.monotonic()
        state = self._recovery
        if now < state['ready_at']:
            return
        if state.get('last_phase') == 'V':
            state['version'] = self._reply_lines[-1] if self._reply_lines else None
            state['last_phase'] = None
        if state['pending'] is None:
            if state['commands'] and state['commands'][0][0] == 'E' and state['version'] is None:
                state['commands'].popleft()
            if not state['commands']:
                self._recovery = None
                self.rx_buf = b''; self.last_rx_at = None; self.sync_seen = False
                self._last_step = self._gate_start = now; self._warned = False
                while not self._rxq.empty():
                    try: self._rxq.get_nowait()
                    except queue.Empty: break
                print(f'[sim] bus {self.bus_index} 通道已重开，等待新 SYNC')
                return
            state['pending'] = state['commands'].popleft()
            state['offset'] = 0
            state['write_by'] = now + 0.5
        if now > state['write_by']:
            raise TimeoutError(f'SLCAN recovery write timed out on bus {self.bus_index}')
        phase, command, pause = state['pending']
        try:
            count = os.write(self.fd, command[state['offset']:])
        except BlockingIOError:
            return
        state['offset'] += count
        if state['offset'] == len(command):
            state['pending'] = None
            state['last_phase'] = phase
            state['ready_at'] = time.monotonic() + pause

    def _reopen_channel(self):
        """关通道再整条重配；成功后重新走 SYNC 门控。"""
        try:
            for cmd in slcan_config_commands(self.data_bitrate_index):
                self._write(cmd, drop_ok=True)
                time.sleep(0.15)
        except OSError as error:
            print(f"[sim] ✗ 重开通道失败：{error}")
            return
        self.rx_buf = b""
        self.last_rx_at = None
        self.sync_seen = False      # 重新走门控，等板子的下一个 SYNC
        print("[sim] 通道已重开，等待 SYNC 恢复")

    def _maybe_recover_socketcan_tx(self, now: float) -> bool:
        """持续收到 SYNC 但发送零进展时，限频重置故障 SocketCAN 接口并重开 socket。"""
        if (self.can_interface is None
                or getattr(self, "_external_transport", False)
                or not getattr(self, "setup_can", False)):
            return False
        if not self.sync_seen or self.last_sync_at is None or now - self.last_sync_at > 0.5:
            return False
        stall_since = getattr(self, "_tx_stall_since", None)
        sync_start = getattr(self, "_tx_stall_sync_start", None)
        if stall_since is None or sync_start is None:
            return False
        if now - stall_since < 2.0:
            return False
        if getattr(self, "_tx_fail_streak", 0) < 10:
            return False
        if self.sync_count - sync_start < 10:
            return False
        last_recovery = getattr(self, "_last_socketcan_recovery_at", None)
        if last_recovery is not None and now - last_recovery < 10.0:
            return False

        self._last_socketcan_recovery_at = now
        self._socketcan_recoveries = getattr(self, "_socketcan_recoveries", 0) + 1
        self.stall_recoveries += 1
        print(
            f"[sim] ⚠ SocketCAN {self.can_interface} 持续收到 SYNC 但发送无进展"
            f"（连续失败 {self._tx_fail_streak} 次，{now - stall_since:.1f}s），"
            f"重置接口恢复（第 {self._socketcan_recoveries} 次）…",
            file=sys.stderr,
        )
        old_sock = self.bus_socket
        self.bus_socket = None
        if old_sock is not None:
            old_sock.close()
        old_reader = self._reader
        self._reader = None
        if old_reader is not None:
            old_reader.join(timeout=0.5)

        script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "can_up.sh")
        if os.path.isfile(script):
            try:
                fix = subprocess.run(
                    [script, self.can_interface],
                    capture_output=True, text=True, timeout=5.0,
                )
            except (OSError, subprocess.TimeoutExpired) as error:
                print(f"[sim] ✗ 重置 {self.can_interface} 失败：{error}", file=sys.stderr)
            else:
                if fix.returncode != 0:
                    detail = (fix.stderr or fix.stdout).strip()
                    print(f"[sim] ✗ 重置 {self.can_interface} 失败：{detail}", file=sys.stderr)

        self._tx_control.clear()
        self._tx_feedback.clear()
        self._tx_active = None
        self.next_send.clear()
        self._tx_error_reported = False
        self._tx_fail_streak = 0
        self._tx_stall_since = None
        self._tx_stall_sync_start = None
        self.sync_seen = False
        self._open_socketcan()
        print(f"[sim] SocketCAN {self.can_interface} 已重开，等待新 SYNC")
        return True

    # ---- 运行期控制 socket ---------------------------------------------

    def _setup_control_socket(self):
        """开 Unix socket 控制通道（0600）。路径被真正占用时报错退出。

        残留的**死** socket 文件（异常退出留下的）直接清掉复用；但如果有人
        在监听，说明另一个模拟器实例活着——两个实例会互相打断总线，宁可拒绝。
        """
        path = self.control_socket_path
        if not path:
            return
        if os.path.exists(path):
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                probe.settimeout(0.3)
                probe.connect(path)
            except OSError:
                os.unlink(path)
            else:
                raise SystemExit(
                    f"控制 socket {path} 已在监听（另一个模拟器实例？）；"
                    "先停掉它，否则两个实例会互相打断总线。")
            finally:
                probe.close()
        server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        server.bind(path)
        os.chmod(path, 0o600)
        server.listen(4)
        server.setblocking(False)
        self._control_srv = server
        print(f"[sim] 控制通道就绪: {path}")

    def _teardown_control_socket(self):
        connection = getattr(self, '_control_conn', None)
        if connection is not None:
            connection.close()
            self._control_conn = None
        owned = self._control_srv is not None
        if owned:
            self._control_srv.close()
            self._control_srv = None
        if owned and self.control_socket_path:
            try:
                os.unlink(self.control_socket_path)
            except OSError:
                pass

    def apply_control(self, command: dict) -> dict:
        """控制命令入口：应用后清掉被撤销电机的待发调度。"""
        joint_map = self.bridge.joint_map if self.bridge is not None else None
        lock = getattr(self, "models_lock", None) or nullcontext()
        with lock:
            response = apply_sim_control(self.models, command, joint_map,
                                         self.joint_nm_per_amp, self.gear_ratios)
            if response.get("ok") and command.get("cmd") == "status":
                response['timing'] = self.timing_status()
            if response.get("ok") and command.get("cmd") in ("remove", "link"):
                motor_id = response.get("id")
                if isinstance(motor_id, int):
                    # 未链接/已移除电机的残留 deadline 一并清掉，避免恢复后
                    # 补发一串旧窗口的反馈。
                    self.next_send.pop(motor_id, None)
                    last_feedback = getattr(self, "last_feedback", None)
                    if last_feedback is not None:
                        last_feedback.pop(motor_id, None)
            return response

    def _service_control_socket(self):
        """Advance one bounded nonblocking control read/write per CAN tick."""
        if self._control_srv is None:
            return
        conn = getattr(self, '_control_conn', None)
        if conn is None:
            try:
                conn, _ = self._control_srv.accept()
            except (BlockingIOError, OSError):
                return
            conn.setblocking(False)
            self._control_conn = conn
            self._control_rx = bytearray()
            self._control_tx = None
            self._control_offset = 0
            self._control_deadline = time.monotonic() + 0.2
        if time.monotonic() > self._control_deadline:
            conn.close(); self._control_conn = None
            return
        try:
            if self._control_tx is None:
                try:
                    chunk = conn.recv(4096)
                except BlockingIOError:
                    return
                if not chunk:
                    conn.close(); self._control_conn = None
                    return
                self._control_rx.extend(chunk)
                if len(self._control_rx) >= CONTROL_MAX_REQUEST_BYTES:
                    response = {'ok': False, 'error': '控制请求过长'}
                elif b'\n' not in self._control_rx:
                    return
                else:
                    line = bytes(self._control_rx).split(b'\n', 1)[0]
                    try:
                        response = self.apply_control(json.loads(line.decode('utf-8')))
                    except (ValueError, UnicodeDecodeError):
                        response = {'ok': False, 'error': '请求不是合法 JSON'}
                self._control_tx = json.dumps(
                    response, ensure_ascii=False, separators=(',', ':')).encode() + b'\n'
            try:
                count = conn.send(self._control_tx[self._control_offset:self._control_offset + 4096])
            except BlockingIOError:
                return
            self._control_offset += count
            if self._control_offset == len(self._control_tx):
                conn.close(); self._control_conn = None
        except OSError:
            conn.close(); self._control_conn = None

    def start_loop(self):
        self._setup_control_socket()
        cerb_ids = sorted(i for i, m in self.models.items() if m.kind == "cerb")
        vaxor_ids = sorted(i for i, m in self.models.items() if m.kind == "vaxor")
        if self.bus_socket is not None:
            print(f"[sim] bus {getattr(self, 'bus_index', 0)} {getattr(self.bus_socket, 'label', self.can_interface)} CAN-FD opened; "
                  f"CERB {cerb_ids} VAXOR {vaxor_ids}")
        else:
            print(f"[sim] {self.tty_path} S8/Y{self.data_bitrate_index}/M0/A1/O opened; "
                  f"CERB {cerb_ids} VAXOR {vaxor_ids}")
        print("[sim] 总线已开、静默监听中（电机响应暂不发送）。请复位控制板；"
              "收到首个 0x080 SYNC 后开始错峰上报。Ctrl-C 结束。")
        self._gate_start = time.monotonic()
        self._last_step = self._gate_start
        self._last_bridge = 0.0
        self._warned = False
        self.last_stats_at = self._gate_start   # 体检从门控起点开始计

    def tick(self, now, service_bridge=True):
        self.clock.refresh()
        if self._recovery is not None:
            self._service_recovery(now)
            return
        if (self.bus_socket is not None and self._reader is not None
                and not self._reader.is_alive() and not self.stop):
            raise RuntimeError(f'CAN reader stopped on bus {getattr(self, "bus_index", 0)}')
        self._pump_tx(now)
        # 总线由 _reader_loop 独占读取；这里只消费队列。
        self._drain_rx()
        self.timing_metrics['control_service_ms'].measure(
            self._service_control_socket, monotonic_ns=self.clock.monotonic_ns)
        self._pump_tx(now)
        if self._maybe_recover_socketcan_tx(now):
            return
        # ── 健康巡检：只跑 SLCAN、且没有半条 TX 行在飞时（避免把帧行截断）──
        if self.bus_socket is None and self._tx_active is None:
            # ⚠ 2026-10-12 起**停用**周期性 E 轮询：E 是非标准命令，现场
            # 这只 -dirty CANable 疑似处理它有副作用（加轮询后锁存频率从
            # "偶发"变成"90 秒 5 次"）。E 只在需要时手工查，不自动发。
            if (self.last_rx_at is not None
                    and now - self.last_rx_at > 3.0):
                self._recover_latched_bus()
                if self._recovery is not None:
                    return
        # 读线程遇 OSError 会直接 return（旧代码无人发现，模拟器"看着活、
        # 其实聋了"）——这里发现即重启。
        if (self.bus_socket is None and self._reader is not None
                and not self._reader.is_alive() and not self.stop):
            self._reader_restarts += 1
            print(f"[sim] ⚠ 串口读线程已退出，重启（第 {self._reader_restarts} 次）")
            self._reader = threading.Thread(
                target=self._reader_loop, daemon=True)
            self._reader.start()
        if not self.sync_seen:
            # 门控：板子上线前不发电机反馈帧，避免启动次序错误时总线没有
            # ACK 节点而进入 bus-off；收到 SYNC 代表控制板已进入总线。
            if not self._warned and now - self._gate_start > 3.0:
                print("[sim] 警告：3s 未收到 SYNC，请确认板子已复位且接线正确")
                self._warned = True
            return
        dt = now - self._last_step
        # 桥的 spin 限到 100Hz（Gazebo 控制器 update_rate 就是 100），让 CAN
        # 收发在每轮主循环里优先完成。
        if service_bridge and self.bridge is not None and now - self._last_bridge >= 0.01:
            self.timing_metrics['bridge_spin_ms'].measure(
                self.bridge.spin, monotonic_ns=self.clock.monotonic_ns)
            self._last_bridge = now
            with self.models_lock:
                models_snapshot = dict(self.models)
            self.timing_metrics['bridge_publish_ms'].measure(
                self.bridge.publish_commands, models_snapshot,
                monotonic_ns=self.clock.monotonic_ns)
            self.bridge.publish_registry(models_snapshot)
        for m in self.models.values():
            if self.bridge is not None and self.bridge.mapped(m.id):
                # Gazebo 模式：该台的反馈取自真实关节角，假 plant 不参与
                if m.kind == "cerb":
                    m.pos_deg = self.bridge.joint_deg(m.id)
                else:
                    # VAXOR 反馈为电机轴量，按本台自己的速比换算
                    m.pos_motor_rad = (self.bridge.joint_position(m.id)
                                       * (m.gear_ratio or VAXOR_GEAR_RATIO))
                # 速度同样取自被控对象。两个 kind 都要设：CERB 反馈里的转速
                # 是电机侧量（report_motor_rpm 里再乘速比），缺了它这一路恒 0。
                m.vel_joint_rad_s = self.bridge.joint_velocity(m.id)
            else:
                m.approach(dt)
        self._last_step = now
        # 墙钟兜底（理由见 maybe_fallback_window）：SYNC 驱动的窗口若迟迟
        # 不来，这里按 fb_period 补一轮，保证反馈周期不超过 --fb-period-ms。
        self.maybe_fallback_window(now)
        # 错峰：周期由 --fb-period-ms 决定（默认每节点约 16.7Hz）。
        for mid in sorted(self.models):
            deadlines = self.next_send.get(mid)
            if deadlines and now >= deadlines[0].due:
                self.emit_one(mid, deadlines[0])
                deadlines.pop(0)
                if not deadlines:
                    del self.next_send[mid]
        # 周期体检（每 5s 一行）：把链路健康从"退出时才打印"变成在线可见。
        # SYNC 实际节拍 = sync_count 差分，窗口里 SYNC 驱动占比 = sync_window，
        # 两者一起就能分辨「窗口被 SYNC 拉长」与「发送队列丢帧」。
        if now - self.last_stats_at >= 5.0:
            sync_hz = (self.sync_count - self._stats_sync_mark) / (now - self.last_stats_at)
            win_hz = (self.window_count - self._stats_window_mark) / (now - self.last_stats_at)
            stale_part = (f" bridge_stale={self.bridge_stale_skips}"
                          if self.bridge_stale_skips else "")
            print(f"[sim] 体检 SYNC={sync_hz:.1f}Hz 窗口={win_hz:.2f}/s "
                  f"(SYNC驱动 {self.sync_window_count}/{self.window_count}) "
                  f"错峰跨度={(len(self.models) - 1) * self.stagger * 1000:.1f}ms "
                  f"tx_dropped={self.tx_dropped}{stale_part} "
                  f"queue=ctrl{len(self._tx_control)}/fb{len(self._tx_feedback)} "
                  f"SYNC最大间隔={self.max_sync_gap * 1000:.0f}ms")
            self.last_stats_at = now
            self._stats_sync_mark = self.sync_count
            self._stats_window_mark = self.window_count
        self._pump_tx(now)

    def run(self):
        try:
            self.start_loop()
            while not self.stop:
                started = time.monotonic()
                self.timing_metrics['loop_work_ms'].measure(
                    self.tick, started, monotonic_ns=self.clock.monotonic_ns)
                time.sleep(max(0.0005, 0.002 - (time.monotonic() - started)))
        finally:
            self.close()

    def close(self):
        self.stop = True
        self._teardown_control_socket()
        if self._reader is not None:
            self._reader.join(timeout=0.5)
        if self.bus_socket is not None:
            self.bus_socket.close()
            self.bus_socket = None
        if self.fd is not None:
            try:
                os.write(self.fd, b"C\r")
            except OSError:
                pass
            os.close(self.fd)
            self.fd = None
        if self.log_f:
            self.log_f.close()
            self.log_f = None


class CanMotorSimGroup:
    _setup_control_socket = CanMotorSim._setup_control_socket
    _teardown_control_socket = CanMotorSim._teardown_control_socket
    _service_control_socket = CanMotorSim._service_control_socket

    def __init__(self, buses, control_socket_path=None, pool=None):
        self.buses = dict(sorted(buses.items()))
        self.models_lock = threading.RLock()
        self.models = {}
        for bus, sim in self.buses.items():
            if set(self.models) & set(sim.models):
                raise ValueError('duplicate motor IDs across buses')
            sim.bus_index = bus
            sim.nonblocking_recovery = True
            self.models.update(sim.models)
        self.control_socket_path = control_socket_path
        self._control_srv = None
        self.bridge = None
        self.pool = pool
        self.failed_buses = {}
        self._last_bridge = 0.0
        self.timing_metrics = {name: TimingMetric() for name in (
            'loop_work_ms', 'bridge_spin_ms', 'bridge_publish_ms',
            'control_service_ms')}
        self.stop = False
        self._closed = False

    def configure(self):
        try:
            for sim in self.buses.values():
                sim.bridge = self.bridge
                sim.configure()
        except BaseException:
            self.close()
            raise

    def apply_control(self, command):
        if not isinstance(command, dict):
            return {'ok': False, 'error': '命令必须是 JSON 对象'}
        if command.get('cmd') == 'status':
            joint_map = self.bridge.joint_map if self.bridge else None
            result = apply_sim_control(self.models, command, joint_map)
            result['loop_timing'] = {name: metric.status()
                                     for name, metric in self.timing_metrics.items()}
            for motor in result['motors']:
                motor['bus'] = next(bus for bus, sim in self.buses.items() if motor['id'] in sim.models)
            result['channels'] = [{'bus': bus, 'sync_seen': sim.sync_seen,
                'sync_count': sim.sync_count, 'tx_dropped': sim.tx_dropped,
                'timing': sim.timing_status(),
                'nodes': sorted(sim.models), 'error': self.failed_buses.get(bus, ''),
                'state': ('failed' if bus in self.failed_buses else 'recovering'
                          if sim._recovery is not None else 'online' if sim.sync_seen else 'waiting_sync')
                } for bus, sim in self.buses.items()]
            return result
        mid = command.get('id')
        if type(mid) is not int or mid <= 0:
            return {'ok': False, 'error': 'id 必须是正整数'}
        if command.get('cmd') == 'add':
            if mid in self.models:
                return {'ok': False, 'error': f'id {mid} 已在模拟集合中'}
            if 'bus' not in command or command['bus'] is None:
                healthy = [b for b in sorted(self.buses) if b not in self.failed_buses]
                if not healthy:
                    return {'ok': False, 'error': '没有可用的健康 CAN 通道'}
                bus = min(healthy, key=lambda b: (len(self.buses[b].models), b))
            else:
                bus = command['bus']
        else:
            bus = next((bus for bus, sim in self.buses.items() if mid in sim.models), None)
            if 'bus' in command and command['bus'] != bus:
                return {'ok': False, 'error': '节点不属于所选通道'}
        if type(bus) is not int or bus not in self.buses:
            return {'ok': False, 'error': '请选择有效 CAN 通道（bus）'}
        if bus in self.failed_buses and (command.get('cmd') == 'add' or
                command.get('cmd') == 'link' and command.get('up') is True):
            return {'ok': False, 'error': f'CAN{bus + 1} 故障：请停止并重新启动后端'}
        response = self.buses[bus].apply_control(command)
        if response.get('ok'):
            response['bus'] = bus
            with self.models_lock:
                if command.get('cmd') == 'add':
                    self.models[mid] = self.buses[bus].models[mid]
                elif command.get('cmd') == 'remove':
                    self.models.pop(mid, None)
            if 'motor' in response:
                response['motor']['bus'] = bus
        return response

    def tick(self, now):
        self.timing_metrics['control_service_ms'].measure(self._service_control_socket)
        now = time.monotonic()
        if self.bridge is not None and now - self._last_bridge >= 0.01:
            self.timing_metrics['bridge_spin_ms'].measure(self.bridge.spin)
            with self.models_lock:
                models_snapshot = dict(self.models)
            self.timing_metrics['bridge_publish_ms'].measure(
                self.bridge.publish_commands, models_snapshot)
            self.bridge.publish_registry(models_snapshot)
            self._last_bridge = now
        for bus, sim in self.buses.items():
            if bus in self.failed_buses:
                continue
            try:
                sim.timing_metrics['loop_work_ms'].measure(
                    sim.tick, time.monotonic(), service_bridge=False,
                    monotonic_ns=sim.clock.monotonic_ns)
            except (OSError, RuntimeError) as error:
                self.failed_buses[bus] = str(error)
                sim.stop = True
                for model in sim.models.values():
                    model.enabled = False
                # Keep the failed endpoint owned until group shutdown; closing a
                # broken driver synchronously could stall the healthy buses.
                print(f'[sim] CAN{bus + 1} 故障，其他通道继续运行：{error}', file=sys.stderr)

    def run(self):
        try:
            self._setup_control_socket()
            for sim in self.buses.values():
                sim.start_loop()
            while not self.stop:
                started = time.monotonic()
                self.timing_metrics['loop_work_ms'].measure(self.tick, started)
                time.sleep(max(0.0005, 0.002 - (time.monotonic() - started)))
        finally:
            self.close()

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.stop = True
        self._teardown_control_socket()
        for sim in self.buses.values():
            sim.stop = True
        with ExitStack() as cleanup:
            if self.pool is not None:
                cleanup.callback(self.pool.close)
            for sim in self.buses.values():
                cleanup.callback(sim.close)


def build_multibus_sim(rows, cerb_ids, vaxor_ids, **options):
    try:
        from bench_manager.motor_sim_routes import assign_nodes
    except ImportError:
        from motor_sim_routes import assign_nodes
    from canfd_transports import CxPool
    routes = assign_nodes(rows, [*cerb_ids, *vaxor_ids])
    pool = CxPool(options.pop('usbcanfd_library', None))
    control = options.pop('control_socket_path', None)
    log_path = options.pop('log_path', None)
    buses = {}
    try:
        for route in routes:
            nodes = set(route['node_ids'])
            settings = dict(options)
            for name in ('r58_ids', 'safety_off_ids', 'dir_ccw_ids'):
                settings[name] = [mid for mid in settings.get(name, ()) if mid in nodes]
            settings['control_socket_path'] = None
            settings['can_interface'] = route.get('endpoint') if route['transport'] == 'socketcan' else None
            settings['bus_transport'] = (pool.channel(route['device'], route['channel'])
                                         if route['transport'] == 'usbcanfd' else None)
            buses[route['bus']] = CanMotorSim(
                route.get('endpoint') if route['transport'] == 'slcan' else None,
                [mid for mid in cerb_ids if mid in nodes],
                [mid for mid in vaxor_ids if mid in nodes],
                log_path=f'{log_path}.bus{route["bus"]}.jsonl' if log_path else None,
                **settings)
        return CanMotorSimGroup(buses, control, pool)
    except BaseException:
        with ExitStack() as cleanup:
            cleanup.callback(pool.close)
            for sim in buses.values():
                cleanup.callback(sim.close)
        raise


def default_canable_tty():
    """按 by-id 找 CANable 的 tty。

    **不要硬编码 /dev/ttyACM1**：USB 重新枚举（拔插、HUB 复位、板子重上电）后
    ACM 编号会交换——2026-09-22 就因为模拟器硬编码 ttyACM1 而开到了别的节点，
    总线上没有 ACK 节点 → 固件 FDCAN1 bus-off → 现象是"总线全死"，查了很久。
    """
    hits = sorted(glob.glob("/dev/serial/by-id/*CANable*"))
    if hits:
        return hits[0]
    print("[sim] 警告：未在 /dev/serial/by-id/ 找到 CANable，回退 /dev/ttyACM1；"
          "若总线无 ACK 节点，先核对设备节点（ACM 编号会交换）。", file=sys.stderr)
    return "/dev/ttyACM1"


def main():
    ap = argparse.ArgumentParser()
    endpoint = ap.add_mutually_exclusive_group()
    endpoint.add_argument("--channels", default=None,
                          help='JSON 通道列表：bus/transport/ids + endpoint 或 device/channel')
    ap.add_argument("--usbcanfd-library", default=None,
                    help="创芯 Linux libcontrolcanfd.so 路径；默认从用户安装目录查找")
    endpoint.add_argument("--tty", default=None,
                          help="SLCAN 设备；默认按 /dev/serial/by-id/ 解析 CANable")
    endpoint.add_argument("--interface", default=None,
                          help="CAN-FD SocketCAN 接口，例如 can0")
    ap.add_argument("--no-can-setup", action="store_true",
                    help="不校验/施加 SocketCAN 位时序——给接口由 udev/networkd 等"
                         "外部机制管理的情况（正常路径下 --check 通过就不会动手）")
    ap.add_argument("--cerb", default="1,2,3,4")
    ap.add_argument("--vaxor", default="")
    ap.add_argument("--cerb-r58", default="1",
                    help="自报 R58LITE_V2 身份的 CERB 节点（其余 CERB 节点"
                         "自报 R48LITE_V2；固件按身份串自动绑定型号）")
    ap.add_argument("--safety-off", type=int, nargs="*", default=[],
                    help="把这些 CERB 节点的 0x2650:00 置 1（关闭看门狗+限位保护），"
                         "用于制造与固件记录不一致的场景")
    ap.add_argument("--dir-ccw", type=int, nargs="*", default=[],
                    help="把这些 CERB 节点的 0x2541 置 1（CCW），用于制造方向不一致")
    ap.add_argument("--period-ms", type=int, default=20,
                    help="板端 SYNC 周期，用于换算反馈窗口（默认 20ms）")
    ap.add_argument("--data-bitrate-index", type=int, choices=range(10),
                    default=AUTO_DATA_BITRATE_INDEX,
                    help="SLCAN Y 命令索引；省略时先发 V 自动识别（16e7497→7，b158aa7→5）")
    ap.add_argument("--no-brs", action="store_true",
                    help="FD 帧不切 5M 数据段（全程 1M），用于 BRS 数据相位对照")
    ap.add_argument("--fb-period-ms", type=int, default=0,
                    help="台架降载用的每电机反馈周期；0（默认）= 照真机每个 SYNC 都回"
                         "（真机 TPDO 传输类型=1）。>0 时按该周期出窗口并带墙钟兜底，"
                         "必须小于固件离线阈值（100ms）")
    ap.add_argument("--stagger-ms", type=float, default=2.2,
                    help="多节点反馈相位错开间隔；仅 --fb-period-ms > 0 时生效"
                         "（真机不错峰，回帧在 SYNC 后约 124us）")
    ap.add_argument("--log", default=None)
    ap.add_argument("--ready-file", default=None,
                    help="CAN 接口打开且读线程就绪后创建该文件，供总启动器排序")
    ap.add_argument("--probe-adapter", action="store_true",
                    help="总线静默时向适配器问 V/E 取证（默认关：问 E 在本台架有"
                         "加剧静默的记录，诊断不应改变被测对象）")
    ap.add_argument("--control-socket", default=None,
                    help="运行期控制通道：Unix socket 路径（JSON 行协议，"
                         "status/add/remove/link），供 web 上位机的仿真页使用；"
                         "省略 = 不开控制通道")
    ap.add_argument("--effort-rate-hz", type=float, default=200.0,
                    help="假电机发力矩的频率（Hz）；它是被控对象回路的执行器更新率，"
                         "不是 CAN 节拍。0 = 关（退回随 CAN 主循环，约 50 Hz）。"
                         "200 Hz 是为了把 MIT 律的死区压到 ~15ms：50 Hz 时配置的 "
                         "(kp=30, kd=1) 会越过稳定边界、静止目标下也振荡")
    ap.add_argument("--gazebo", action="store_true",
                    help="把下行电机命令接到 Gazebo；反馈取自 /joint_states")
    ap.add_argument("--gazebo-control-mode", choices=("position", "effort"),
                    default="effort",
                    help="Gazebo 接口：effort（默认，MIT 动力学）或 position（仅通信对照）")
    ap.add_argument("--joint-map",
                    default="1:joint_link1,2:joint_link2,3:joint_link3,"
                            "4:joint_link4",
                    help="电机 id → Gazebo 关节名，逗号分隔")
    ap.add_argument("--joint-names", default="", help="被控对象命令数组的关节顺序，逗号分隔")
    ap.add_argument("--driver-file", default="",
                    help="传动 Model 的 driver YAML；按 actuator/joint 名映射 HIL 反馈与命令")
    ap.add_argument("--position-topic", default="/arm_position_controller/commands")
    ap.add_argument("--effort-topic", default="/arm_effort_controller/commands")
    ap.add_argument("--tau-limit", type=float, default=10.0,
                    help="未被 --tau-limits 覆盖的电机用的力矩饱和兜底 N·m；"
                         "10.0 是照抄 URDF 关节 effort 限幅的历史值，只对 Gazebo "
                         "ros2_control 那条路成立")
    ap.add_argument("--tau-limits", default="",
                    help="逐电机**物理饱和** N·m（关节侧），形如 1:11,3:45；"
                         "取值来自型号库 peak_torque_nm（真机峰值），只管出力钳位，"
                         "不参与 MIT 解码；未列出的电机退回 --tau-limit")
    ap.add_argument("--mit-torque-limits", default="",
                    help="逐电机 MIT τ_ff 的量化满量程 N·m，形如 1:300,3:300；"
                         "取值继承型号库并允许拓扑逐台覆盖，必须与固件编码一致。"
                         f"未列出的电机按 {CERB_MIT_TORQUE_FALLBACK:g} 解码")
    for field, default in (("position", 3.14), ("velocity", 3.14),
                           ("kp", 2500.0), ("kd", 500.0)):
        ap.add_argument(f"--mit-{field}-limits", default="",
                        help=f"逐电机 MIT {field} 量化满量程，ID:value；默认 {default:g}")
    ap.add_argument("--joint-nm-per-amp", default="",
                    help="逐电机关节侧 Kt×速比×效率（N·m/A），形如 1:5.0753,7:1.365；"
                         "反馈电流由「实际施加力矩 ÷ 它」反算。取值来自型号库，"
                         "未列出的电机上报 0 电流")
    ap.add_argument("--gear", default="",
                    help="逐电机速比，形如 1:101,7:50；反馈转速按它换算到电机侧。"
                         "未列出的 vaxor 退回内置 50，cerb 上报 0 转速")
    ap.add_argument("--zero-init", action="store_true",
                    help="将所有模拟电机上电初始位置设为 0 deg（用于 37 轴全身并联连杆 HIL）")
    args = ap.parse_args()
    if args.channels is None and args.interface is None and args.tty is None:
        args.tty = default_canable_tty()
        print(f"[sim] 设备: {args.tty}")
    cerb_ids = [int(x) for x in args.cerb.split(",") if x]
    vaxor_ids = [int(x) for x in args.vaxor.split(",") if x]
    r58_ids = [int(x) for x in args.cerb_r58.split(",") if x]
    # 两条力矩参数先解析：mit_torque_limits 进 CanMotorSim，tau_limits 进下面的
    # GazeboBridge；不要放进条件分支，避免作用域陷阱。
    tau_limits = parse_tau_limits(args.tau_limits)
    mit_torque_limits = parse_id_floats(args.mit_torque_limits)
    joint_nm_per_amp = parse_id_floats(args.joint_nm_per_amp)
    gear_ratios = parse_id_floats(args.gear)
    sim_options = dict(
                   use_brs=not args.no_brs,
                   data_bitrate_index=args.data_bitrate_index,
                   fb_period_ms=args.fb_period_ms,
                   stagger_ms=args.stagger_ms,
                   r58_ids=r58_ids,
                   safety_off_ids=args.safety_off,
                   dir_ccw_ids=args.dir_ccw,
                   setup_can=not args.no_can_setup,
                   control_socket_path=args.control_socket,
                   probe_adapter=args.probe_adapter,
                   mit_torque_limits=mit_torque_limits,
                   mit_position_limits=parse_id_floats(args.mit_position_limits),
                   mit_velocity_limits=parse_id_floats(args.mit_velocity_limits),
                   mit_kp_limits=parse_id_floats(args.mit_kp_limits),
                   mit_kd_limits=parse_id_floats(args.mit_kd_limits),
                   joint_nm_per_amp=joint_nm_per_amp,
                   zero_init=args.zero_init,
                   gear_ratios=gear_ratios)

    if args.channels is not None:
        sim = build_multibus_sim(json.loads(args.channels), cerb_ids, vaxor_ids,
                                 period_ms=args.period_ms, log_path=args.log,
                                 usbcanfd_library=args.usbcanfd_library, **sim_options)
    else:
        sim = CanMotorSim(args.tty, cerb_ids, vaxor_ids, args.period_ms, args.log,
                          can_interface=args.interface, **sim_options)

    try:
        if args.gazebo:
            jm = parse_joint_map(args.joint_map)
            effort_rate = (args.effort_rate_hz
                           if args.gazebo_control_mode == "effort" and args.effort_rate_hz > 0
                           else 0.0)
            publish_interval_s = (1.0 / effort_rate if effort_rate
                                  else (0.01 if args.gazebo_control_mode == "position" else 0.015))
            sim.bridge = GazeboBridge(jm, args.gazebo_control_mode,
                                      args.position_topic, args.effort_topic,
                                      args.tau_limit, tau_limits,
                                      publish_interval_s=publish_interval_s,
                                      driver_file=(args.driver_file or None),
                                      joint_names=([j for j in args.joint_names.split(",") if j]
                                                   or None))
            topic = (args.position_topic if args.gazebo_control_mode == "position"
                     else args.effort_topic)
            print("[sim] Gazebo 桥已接：%s → %s (%s)；力矩饱和：%s（兜底 %.1f N·m）；"
                  "发力矩 %s" %
                  (jm, topic, args.gazebo_control_mode,
                   ", ".join(f"{k}:{v:g}" for k, v in sorted(tau_limits.items())) or "无",
                   args.tau_limit,
                   f"{effort_rate:g} Hz（独立线程）" if effort_rate
                   else ("100 Hz（随 CAN 主循环）" if args.gazebo_control_mode == "position"
                         else "随 CAN 主循环")))
            print("[sim] 反馈换算：Kt×速比×效率 %s；速比 %s" %
                  (", ".join(f"{k}:{v:g}" for k, v in sorted(joint_nm_per_amp.items()))
                   or "无（反馈电流恒 0）",
                   ", ".join(f"{k}:{v:g}" for k, v in sorted(gear_ratios.items()))
                   or "无（vaxor 用内置 50，cerb 转速恒 0）"))
            # 缺 --joint-nm-per-amp 的后果是"页面显示 0 A，胳膊照样动"——比不模拟更误导，
            # 且与本次修复的初衷（不发指令才该是 0）恰好反向。宁可吵一句。
            missing = sorted(set(jm) - set(joint_nm_per_amp))
            if missing:
                print("[sim] 警告：电机 %s 没给 --joint-nm-per-amp，其反馈电流将恒报 0，"
                      "即使正在出力。取值 = 型号库的 Kt×速比×效率（motor.yaml）；"
                      "simulation.launch.py 已按拓扑自动生成。"
                      % ",".join(str(i) for i in missing))
            # MIT 律跑在独立线程里，与 CAN 主循环（SYNC 20ms）解耦：主循环里那份
            # 调用留着做兜底，但会被 publish_interval 节流掉，实际生效的是本线程。
            if effort_rate:
                def _effort_loop():
                    while not sim.stop:
                        with sim.models_lock:
                            models_snapshot = dict(sim.models)
                        sim.bridge.publish_commands(models_snapshot)
                        time.sleep(1.0 / effort_rate * 0.5)
                threading.Thread(target=_effort_loop, name="effort-publish",
                                 daemon=True).start()

        def _sig(_a, _b):
            sim.stop = True
        signal.signal(signal.SIGTERM, _sig)
        signal.signal(signal.SIGINT, _sig)

        sim.configure()
        if args.ready_file:
            ready_parent = os.path.dirname(os.path.abspath(args.ready_file))
            os.makedirs(ready_parent, exist_ok=True)
            with open(args.ready_file, "w", encoding="utf-8") as ready_handle:
                ready_handle.write(f"{os.getpid()}\n")
                ready_handle.flush()
                os.fsync(ready_handle.fileno())
            print(f"[sim] CAN 接口已就绪: {args.ready_file}")
        sim.run()
    finally:
        sim.close()



if __name__ == "__main__":
    main()

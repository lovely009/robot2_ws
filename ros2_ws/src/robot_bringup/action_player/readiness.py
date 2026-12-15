"""Hardware readiness, explicit-enable, and unprotected-motor safety gates for action_player."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True, slots=True)
class GateResult:
    ok: bool
    error_code: str = ''
    error_message: str = ''
    unprotected_motor_ids: tuple[int, ...] = ()


def control_groups_for(model_meta: dict[str, Any] | None, runtime_tx: dict[str, Any] | None) -> list[dict[str, Any]]:
    if model_meta and model_meta.get('hardware_ready') is False:
        return list((runtime_tx or {}).get('control_groups') or [])
    if model_meta and isinstance(model_meta.get('groups'), list):
        return list(model_meta['groups'])
    return list((runtime_tx or {}).get('control_groups') or [])


def check_control_session(
    *,
    model: str,
    model_meta: dict[str, Any] | None,
    tx_data: dict[str, Any] | None,
    tx_age_ms: float | None,
    ctrl_data: dict[str, Any] | None,
    ctrl_age_ms: float | None,
) -> GateResult:
    if not model:
        return GateResult(False, 'not_ready', '当前未检测到活跃控制模型')
    if tx_data is None or tx_age_ms is None or tx_age_ms < 0 or tx_age_ms > 2500.0:
        return GateResult(False, 'not_ready', '主机传动桥状态未收到或已过期')
    if tx_data.get('model') != model:
        return GateResult(False, 'not_ready', f"请求模型 ({model}) 与主机传动模型 ({tx_data.get('model')}) 不一致")
    if tx_data.get('trajectory_enabled') is not True:
        return GateResult(False, 'not_ready', '主机传动桥为只读模式')
    if (
        ctrl_data is None
        or ctrl_age_ms is None
        or ctrl_age_ms < 0
        or ctrl_age_ms > 2500.0
        or ctrl_data.get('output_topic') != '/motor/command'
        or ctrl_data.get('trajectory_output_topic') != '/host_control/trajectory_controller/follow_joint_trajectory'
    ):
        return GateResult(False, 'not_ready', '主机轨迹路由未就绪')
    if ctrl_data.get('model') != model:
        return GateResult(False, 'not_ready', '模型与 ros2_control 模型不一致')
    if ctrl_data.get('feedback_fresh') is not True:
        return GateResult(False, 'not_ready', '主机关节反馈未就绪，请检查主机控制会话')
    if ctrl_data.get('controllers_ready') is not True:
        return GateResult(False, 'not_ready', '主机控制器未就绪')
    if ctrl_data.get('joint_trajectory_ids') is not True:
        return GateResult(False, 'not_ready', '主机控制程序不支持轨迹编号回执')
    groups = control_groups_for(model_meta, tx_data)
    if not groups:
        return GateResult(False, 'not_ready', '主机控制传动组无效或模型传动配置未就绪')
    return GateResult(True)


def check_neck_ready(
    *,
    neck_joints: list[str],
    neck_data: dict[str, Any] | None,
    neck_age_ms: float | None,
    neck_status: dict[str, Any] | None = None,
    neck_status_age_ms: float | None = None,
) -> GateResult:
    if not neck_joints:
        return GateResult(True)
    hint = '（可在部位中取消勾选「颈部」仅播放机身）'
    if (
        neck_status is None
        or neck_status_age_ms is None
        or neck_status_age_ms < 0
        or neck_status_age_ms > 2500.0
    ):
        return GateResult(False, 'not_ready', f'颈部控制节点未就绪或状态已过期{hint}')
    if neck_status.get('available') is False:
        return GateResult(False, 'not_ready', f'当前模型未启用独立颈部控制器{hint}')
    if neck_data is None or neck_age_ms is None or neck_age_ms < 0 or neck_age_ms > 1500.0:
        return GateResult(False, 'not_ready', f'颈部舵机状态未收到或已过期{hint}')
    if int(neck_data.get('startup_state', -1)) != 1:
        return GateResult(False, 'not_ready', f'颈部舵机尚未完成上电自检与就绪{hint}')
    if bool(neck_data.get('fault_latched', False)):
        return GateResult(
            False,
            'not_ready',
            f"颈部舵机存在锁存故障（axis={neck_data.get('fault_axis')}, code={neck_data.get('fault_code')}），请先清错{hint}",
        )
    online_mask = int(neck_data.get('online_mask', 0))
    enabled_mask = int(neck_data.get('enabled_mask', 0))
    for sid in range(1, 9):
        bit = 1 << (sid - 1)
        if (online_mask & bit) == 0:
            return GateResult(False, 'not_ready', f'颈部舵机 ID {sid} 离线{hint}')
        if (enabled_mask & bit) == 0:
            return GateResult(False, 'not_enabled', f'颈部舵机 ID {sid} 未使能，请先使能颈部舵机{hint}')
    if neck_status.get('ready') is not True:
        reject = str(neck_status.get('reject') or '').strip()
        detail = f'颈部控制器未就绪（{reject}）' if reject else '颈部控制器未就绪'
        return GateResult(False, 'not_ready', f'{detail}{hint}')
    return GateResult(True)


def check_motors_ready(
    *,
    target_ids: list[int],
    motor_state_data: dict[str, Any] | None,
    motor_state_age_ms: float | None,
    confirm_unprotected: bool,
) -> GateResult:
    if not target_ids:
        return GateResult(False, 'not_ready', '缺少可控关节到 CAN 电机的映射')
    target_can = sorted({int(mid) for mid in target_ids if int(mid) > 0})
    if not target_can:
        return GateResult(False, 'not_ready', '缺少可控关节到 CAN 电机的映射')

    if (
        motor_state_data is None
        or motor_state_age_ms is None
        or motor_state_age_ms < 0
        or motor_state_age_ms > 2500.0
    ):
        return GateResult(False, 'not_ready', 'MCU 电机状态未收到或已过期')

    by_id: dict[int, dict[str, Any]] = {}
    for item in motor_state_data.get('motors') or []:
        by_id[int(item['motor_id'])] = item

    not_ready_msgs: list[str] = []
    not_enabled_ids: list[int] = []
    unprotected_ids: list[int] = []

    for mid in target_can:
        m = by_id.get(mid)
        if m is None:
            not_ready_msgs.append(f'm{mid}(未发现)')
            continue
        online = bool(m.get('online', False))
        fault = int(m.get('unified_fault_code', 0) or 0)
        vendor_fault = int(m.get('vendor_fault_code', 0) or 0)
        ctrl_lc = int(m.get('control_lifecycle', 0) or 0)
        policy_enabled = bool(m.get('policy_enabled', False))
        state_age_ms = float(m.get('state_age_ms', 0) or 0)
        if not online:
            not_ready_msgs.append(f'm{mid}(离线)')
            continue
        if fault or vendor_fault:
            not_ready_msgs.append(f'm{mid}(故障 {fault}/{vendor_fault})')
            continue
        if ctrl_lc not in (2, 3):
            not_ready_msgs.append(f'm{mid}(生命周期={ctrl_lc})')
            continue
        if state_age_ms + motor_state_age_ms > 500.0:
            not_ready_msgs.append(f'm{mid}(反馈超时)')
            continue
        if ctrl_lc != 3 or not policy_enabled:
            not_enabled_ids.append(mid)
            continue
        if bool(m.get('device_protect_known', False)) and not bool(m.get('device_protect_enabled', True)):
            unprotected_ids.append(mid)

    if not_ready_msgs:
        return GateResult(False, 'not_ready', f"电机未就绪：{'、'.join(not_ready_msgs)}")
    if not_enabled_ids:
        joined = '、'.join(f'm{i}' for i in not_enabled_ids)
        return GateResult(False, 'not_enabled', f'目标电机未使能：{joined}；请先显式使能电机')
    if unprotected_ids and not confirm_unprotected:
        joined = '、'.join(f'm{i}' for i in unprotected_ids)
        return GateResult(
            False,
            'unprotected_motors',
            f'{joined} 的设备侧限位保护当前关闭，须显式传 confirm_unprotected=true 确认后方可播放',
            unprotected_motor_ids=tuple(unprotected_ids),
        )
    return GateResult(True)

"""launch 与静态测试共用的配置辅助。

驱动侧 position controller 的 joints 列表由权威电机拓扑配置生成，
不再在 driver_controllers.yaml 里手抄，避免"关节顺序多处副本"漂移。
"""

from collections import deque
import math
from pathlib import Path
from typing import Dict, List, Sequence
import xml.etree.ElementTree as ET

import yaml


def motor_joints_from_config(config_path) -> List[str]:
    """按 motor_driver.yaml 的 motors 声明顺序返回关节名列表。

    PyYAML 的 dict 保持插入顺序，因此返回顺序即配置中的电机顺序，
    与模拟器/Gazebo 的关节顺序约定一致。
    """

    from robot_transmission import Model
    return list(Model.load(str(config_path)).joint_names)


def resolve_gravity_urdf(urdf_file: str, joints: Sequence[str]) -> str:
    """HIL / standalone 使用辅助连杆 URDF 时，只要存在物理受控关节即优先解析同目录物理 URDF。"""
    path = Path(urdf_file).resolve()
    for suffix in ('.hil.urdf', '.standalone.urdf'):
        if path.name.endswith(suffix):
            sibling = path.with_name(path.name.replace(suffix, '.urdf'))
            if sibling.is_file():
                joint_nodes = {
                    j.get('name'): j
                    for j in ET.parse(sibling).getroot().findall('joint')
                }
                if any(
                    (j := joint_nodes.get(name)) is not None
                    and j.get('type') in ('revolute', 'prismatic', 'continuous')
                    and j.find('mimic') is None
                    for name in joints
                ):
                    return str(sibling.resolve())
            break
    return str(path)


def gravity_ignored_joints(urdf_file: str, gravity_urdf: str, joints: Sequence[str]) -> List[str]:
    """返回存在于控制 URDF 但不属于物理重力 URDF 标量关节的辅助关节列表。"""
    if Path(urdf_file).resolve() == Path(gravity_urdf).resolve():
        return []
    root = ET.parse(gravity_urdf).getroot()
    scalar_joints = {
        joint.get('name')
        for joint in root.findall('joint')
        if joint.get('name')
        and joint.get('type') in ('revolute', 'prismatic')
        and joint.find('mimic') is None
    }
    return [name for name in joints if name not in scalar_joints]


def disabled_config_metadata(config_file: str) -> Dict[str, List]:
    """Read disabled_groups and derive disabled joints/motor_ids from motor_driver.yaml."""
    path = Path(config_file)
    if not path.is_file():
        return {'groups': [], 'joints': [], 'motor_ids': []}
    document = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    hardware = document.get('motor_hardware') or {}
    raw_groups = hardware.get('disabled_groups') or []
    disabled_groups = sorted({str(g) for g in raw_groups if isinstance(g, str) and g})

    raw_joints = hardware.get('disabled_joints')
    raw_ids = hardware.get('disabled_motor_ids')
    disabled_joints = (
        sorted({str(j) for j in raw_joints if isinstance(j, str) and j})
        if isinstance(raw_joints, list) else None
    )
    disabled_motor_ids = (
        sorted({int(m) for m in raw_ids if type(m) is int})
        if isinstance(raw_ids, list) else None
    )

    if disabled_groups and (disabled_joints is None or disabled_motor_ids is None):
        from robot_transmission import Model
        model = Model.load(str(path))
        group_set = set(disabled_groups)
        if disabled_joints is None:
            disabled_joints = sorted({
                str(joint)
                for group in model.groups
                if group.name in group_set
                for joint in group.joints
            })
        if disabled_motor_ids is None:
            disabled_motor_ids = sorted({
                int(model.actuator_ids[actuator])
                for group in model.groups
                if group.name in group_set
                for actuator in group.actuators
            })

    return {
        'groups': disabled_groups,
        'joints': disabled_joints or [],
        'motor_ids': disabled_motor_ids or [],
    }


def disabled_gravity_joints(config_file: str) -> List[str]:
    """Return joint names belonging to disabled_groups in motor_driver.yaml."""
    return list(disabled_config_metadata(config_file)['joints'])


def coupled_gravity_joints(config_file: str) -> List[str]:
    """Return joint names belonging to multi-joint coupled linkage groups."""
    from robot_transmission import Model
    model = Model.load(str(config_file))
    return list(dict.fromkeys(
        joint
        for group in model.groups
        if len(group.joints) > 1
        for joint in group.joints
    ))


def gravity_excluded_metadata(config_file: str) -> Dict[str, List]:
    """Return groups, joints, and motor IDs excluded from gravity compensation."""
    path = Path(config_file)
    if not path.is_file():
        return {'groups': [], 'joints': [], 'motor_ids': [], 'configured_motor_ids': []}
    document = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    hardware = document.get('motor_hardware') or {}
    raw_ids = hardware.get('gravity_excluded_motor_ids')
    if raw_ids is None:
        raw_ids = []
    if not isinstance(raw_ids, list):
        raise ValueError('gravity_excluded_motor_ids must be a list of motor IDs in 1..64')
    configured_ids = set()
    for item in raw_ids:
        if type(item) is not int or not 1 <= item <= 64:
            raise ValueError(f'invalid gravity_excluded_motor_ids entry: {item!r}')
        configured_ids.add(item)

    from robot_transmission import Model
    model = Model.load(str(path))
    actuator_ids = model.actuator_ids
    groups: List[str] = []
    joints: List[str] = []
    motor_ids: List[int] = []
    for group in model.groups:
        group_ids = [int(actuator_ids[actuator]) for actuator in group.actuators]
        is_coupled = len(group.joints) > 1 or len(group.actuators) > 1
        is_excluded = any(mid in configured_ids for mid in group_ids)
        if is_coupled or is_excluded:
            groups.append(str(group.name))
            joints.extend(str(joint) for joint in group.joints)
            motor_ids.extend(group_ids)

    return {
        'groups': list(dict.fromkeys(groups)),
        'joints': list(dict.fromkeys(joints)),
        'motor_ids': list(dict.fromkeys(motor_ids)),
        'configured_motor_ids': sorted(configured_ids),
    }


def gravity_excluded_joints(config_file: str) -> List[str]:
    """Return joint names excluded from gravity compensation by coupling or motor ID."""
    return list(gravity_excluded_metadata(config_file)['joints'])


def _load_joint_float_map(
    config_file: str,
    joints: Sequence[str],
    field_name: str,
    range_desc: str,
    validator,
) -> Dict[str, float]:
    path = Path(config_file)
    if not path.is_file():
        return {}
    document = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    hardware = document.get('motor_hardware') or {}
    raw_map = hardware.get(field_name)
    if raw_map is None:
        return {}
    if not isinstance(raw_map, dict):
        raise ValueError(f'{field_name} must be a mapping of joint name to {range_desc}')
    from robot_transmission import Model
    known_joints = set(Model.load(str(path)).joint_names)
    active_joints = set(joints)
    filtered: Dict[str, float] = {}
    for name, value in raw_map.items():
        if not isinstance(name, str) or name not in known_joints:
            raise ValueError(f'{field_name} contains unknown joint: {name}')
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{field_name}.{name} must be a finite number {range_desc}')
        num = float(value)
        if not math.isfinite(num) or not validator(num):
            raise ValueError(f'{field_name}.{name} must be a finite number {range_desc}')
        if name in active_joints:
            filtered[name] = num
    return filtered


def default_gravity_joint_effort_gains(config_file: str, joints: Sequence[str]) -> Dict[str, float]:
    """Return per-joint default gravity effort gains from motor_driver.yaml filtered to active joints."""
    return _load_joint_float_map(
        config_file,
        joints,
        'gravity_joint_effort_gains',
        'in [0, 2]',
        lambda gain: 0.0 <= gain <= 2.0,
    )


def default_follow_velocity_limits(config_file: str, joints: Sequence[str]) -> Dict[str, float]:
    """Return per-joint follow velocity caps from motor_driver.yaml filtered to active joints."""
    return _load_joint_float_map(
        config_file,
        joints,
        'follow_velocity_limits',
        '> 0',
        lambda vel: vel > 0.0,
    )


def analyze_gravity_subset(
    urdf_file: str,
    controlled_joints: Sequence[str],
    ignored_joints: Sequence[str] = (),
    assumed_zero_joints: Sequence[str] = (),
) -> Dict[str, object]:
    """逐关节校验重力补偿资格：未接入标量关节（含下游）按零位计算，不阻塞上游关节。"""
    controlled_list = list(controlled_joints)
    if not controlled_list:
        return {'eligible_joints': [], 'skipped_joints': [], 'error': '重力补偿缺少受控关节'}
    controlled = set(controlled_list)
    ignored = set(ignored_joints)
    assumed_zero = set(assumed_zero_joints)
    root = ET.parse(urdf_file).getroot()
    joint_type = {}
    is_scalar = {}
    parent_link = {}
    child_link = {}
    children_of_link = {}
    joint_of_child_link = {}
    for joint in root.findall('joint'):
        name = joint.get('name')
        if not name:
            continue
        jtype = joint.get('type') or ''
        joint_type[name] = jtype
        is_scalar[name] = jtype in ('revolute', 'prismatic') and joint.find('mimic') is None
        parent_el = joint.find('parent')
        child_el = joint.find('child')
        par = parent_el.get('link') if parent_el is not None else None
        ch = child_el.get('link') if child_el is not None else None
        if par:
            parent_link[name] = par
            children_of_link.setdefault(par, []).append(name)
        if ch:
            child_link[name] = ch
            joint_of_child_link[ch] = name

    def descendants(name: str) -> List[str]:
        result: List[str] = []
        start = child_link.get(name)
        if not start:
            return result
        queue = deque([start])
        visited_links = {start}
        while queue:
            link = queue.popleft()
            for child_joint in children_of_link.get(link, ()):
                if joint_type.get(child_joint) != 'fixed':
                    result.append(child_joint)
                next_link = child_link.get(child_joint)
                if next_link and next_link not in visited_links:
                    visited_links.add(next_link)
                    queue.append(next_link)
        return result

    def ancestors(name: str) -> List[str]:
        result: List[str] = []
        visited_links = set()
        link = parent_link.get(name)
        while link and link not in visited_links:
            visited_links.add(link)
            parent_joint = joint_of_child_link.get(link)
            if parent_joint is None:
                break
            if joint_type.get(parent_joint) != 'fixed':
                result.append(parent_joint)
            link = parent_link.get(parent_joint)
        return result

    fatal_controlled: List[str] = []
    unsupported_descendants: List[str] = []
    unsupported_ancestors: List[str] = []
    seen = {'fc': set(), 'ud': set(), 'ua': set()}

    def add_unique(bucket: List[str], key: str, item: str) -> None:
        if item not in seen[key]:
            seen[key].add(item)
            bucket.append(item)

    eligible_joints: List[str] = []
    skipped_joints: List[str] = []
    for name in controlled_list:
        if name in ignored or name in assumed_zero:
            skipped_joints.append(name)
            continue
        if not is_scalar.get(name, False):
            add_unique(fatal_controlled, 'fc', name)
            continue
        joint_ok = True
        for desc in descendants(name):
            if not is_scalar.get(desc, False):
                joint_ok = False
                add_unique(unsupported_descendants, 'ud', desc)
        for anc in ancestors(name):
            if not is_scalar.get(anc, False):
                joint_ok = False
                add_unique(unsupported_ancestors, 'ua', anc)
        if joint_ok:
            eligible_joints.append(name)
        else:
            skipped_joints.append(name)

    error = ''
    if fatal_controlled:
        error = '受控关节不支持重力补偿：' + '、'.join(fatal_controlled)
    elif not eligible_joints:
        parts: List[str] = []
        if unsupported_descendants:
            parts.append('下游关节不支持重力补偿：' + '、'.join(unsupported_descendants))
        if unsupported_ancestors:
            parts.append('上游关节不支持重力补偿：' + '、'.join(unsupported_ancestors))
        error = '；'.join(parts) if parts else '当前受控关节均不满足重力补偿条件'
    return {
        'eligible_joints': eligible_joints,
        'skipped_joints': skipped_joints,
        'error': error,
    }


def gravity_subset_error(
    urdf_file: str,
    controlled_joints: Sequence[str],
    ignored_joints: Sequence[str] = (),
    assumed_zero_joints: Sequence[str] = (),
) -> str:
    """校验局部/全身重力补偿关节集合是否至少存在有效关节且无非法标量关节。"""
    return str(analyze_gravity_subset(
        urdf_file, controlled_joints, ignored_joints, assumed_zero_joints)['error'])

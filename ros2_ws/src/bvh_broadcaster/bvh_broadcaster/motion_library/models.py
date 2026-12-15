"""模型目录、传动元数据与电机型号库的只读文件接口。"""

import importlib
import math
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import yaml

# motor_id → 关节映射的来源文件，按 simulation_model_joints 的解析优先级排列。
_DRIVER_CONFIG = "config/motor_driver.yaml"
_TOPOLOGY_CONFIG = "config/simulation_topology.yaml"


def _models_root():
    """默认读取 robot_description 安装树；调用方可用 root 覆盖。"""
    try:
        return Path(get_package_share_directory("robot_description")) / "models"
    except Exception:
        return None


def enumerate_arm_models(root=None):
    """列出具有主 URDF 的模型；几何预览不要求电机映射或仿真配置。"""
    models_root = Path(root) if root is not None else _models_root()
    if models_root is None or not models_root.is_dir():
        return []
    return sorted(
        entry.name
        for entry in models_root.iterdir()
        if entry.is_dir()
        and not (entry / "COLCON_IGNORE").exists()
        and (entry / "urdf" / f"{entry.name}.urdf").is_file()
    )


def model_transmissions(model, root=None):
    """返回驱动传动元数据；无驱动时可展示不可执行的电机拓扑。"""
    models_root = Path(root) if root is not None else _models_root()
    if models_root is None or not models_root.is_dir():
        raise ValueError("找不到模型根目录（models/ 不存在或安装树不完整？）")
    if not model or model != Path(model).name or model in (".", ".."):
        raise ValueError(f"非法模型名：{model!r}")
    driver_file = models_root / model / _DRIVER_CONFIG
    if not driver_file.is_file():
        topology = models_root / model / 'config/model_motor_topology.yaml'
        if not topology.is_file():
            topology = topology.with_name('motor_topology.yaml')
        if topology.is_file():
            return _topology_metadata(model, models_root / model, topology)
        raise ValueError(f"模型 {model!r} 没有 {_DRIVER_CONFIG}")
    try:
        model_class = importlib.import_module("robot_transmission").Model
        parsed = model_class.load(str(driver_file))
        ids = dict(parsed.actuator_ids)
        if len(set(ids.values())) != len(ids):
            raise ValueError("Web 设备与传动接口要求裸 motor_id 唯一")
        groups = list(parsed.groups)
    except (ImportError, RuntimeError, OSError, ValueError) as exc:
        raise ValueError(f"无法读取模型 {model!r} 的传动组：{exc}") from exc
    hardware = yaml.safe_load(driver_file.read_text(encoding="utf-8"))["motor_hardware"]
    disabled_groups = {
        str(g) for g in (hardware.get("disabled_groups") or [])
        if isinstance(g, str) and g
    }
    raw_excluded = hardware.get("gravity_excluded_motor_ids")
    if raw_excluded is None:
        raw_excluded = []
    if not isinstance(raw_excluded, list):
        raise ValueError("gravity_excluded_motor_ids 必须是电机 ID 数组")
    gravity_excluded_ids = set()
    for item in raw_excluded:
        if type(item) is not int or not 1 <= item <= 64:
            raise ValueError(f"gravity_excluded_motor_ids 包含无效电机 ID: {item!r}")
        gravity_excluded_ids.add(item)
    policy_defaults = {}
    for name, motor in hardware.get("motors", {}).items():
        command = motor.get("command", {})
        if name in ids and all(key in command for key in ("kp", "kd")):
            entry = {key: float(command[key]) for key in ("kp", "kd")}
            raw_spring = command.get("max_spring_torque_nm")
            if (isinstance(raw_spring, (int, float))
                    and not isinstance(raw_spring, bool)
                    and math.isfinite(raw_spring) and raw_spring >= 0):
                entry["max_spring_torque_nm"] = float(raw_spring)
            policy_defaults[int(ids[name])] = entry
    encoded = []
    for group in groups:
        motors = []
        for actuator in group.actuators:
            if actuator not in ids:
                raise ValueError(
                    f"传动组 {group.name!r} 的电机 {actuator!r} 没有 motor id")
            motors.append({"name": actuator, "id": int(ids[actuator])})
        entry = {
            "name": str(group.name),
            "plugin": str(group.plugin),
            "motors": motors,
            "joints": [str(joint) for joint in group.joints],
        }
        if str(group.name) in disabled_groups:
            entry["disabled"] = True
        if (len(motors) > 1 or len(entry["joints"]) > 1
                or any(m["id"] in gravity_excluded_ids for m in motors)):
            entry["gravity_excluded"] = True
        encoded.append(entry)
    direct = {}
    for group in encoded:
        if len(group["motors"]) != 1 or len(group["joints"]) != 1:
            continue
        motor, joint = group["motors"][0], group["joints"][0]
        old = direct.get(motor["id"])
        if old is not None and old != joint:
            raise ValueError(
                f"电机 {motor['name']!r} 在多个单电机组中关联不同关节")
        direct[motor["id"]] = joint
    for group in encoded:
        motor, joint = group["motors"], group["joints"]
        group["direct_mapping"] = (len(motor) == 1 and len(joint) == 1
                                   and direct.get(motor[0]["id"]) == joint[0])
        if group["direct_mapping"]:
            group["legacy_mapping_reason"] = None
        else:
            group["legacy_mapping_reason"] = "coupled_group_not_flattened"
    disabled_motor_ids = sorted({
        int(motor["id"])
        for group in encoded
        if group["name"] in disabled_groups
        for motor in group["motors"]
    })
    gravity_excluded_groups = [
        group["name"] for group in encoded if group.get("gravity_excluded")
    ]
    gravity_excluded_motor_ids = sorted({
        int(motor["id"])
        for group in encoded
        if group.get("gravity_excluded")
        for motor in group["motors"]
    })
    return {
        "model": model,
        "driver_file": str(driver_file),
        "policy_defaults": policy_defaults,
        "disabled_groups": sorted(disabled_groups),
        "disabled_motor_ids": disabled_motor_ids,
        "gravity_excluded_groups": gravity_excluded_groups,
        "gravity_excluded_motor_ids": gravity_excluded_motor_ids,
        "groups": encoded,
        "direct_joints": dict(sorted(direct.items())),
    }


def model_neck_config(model, root=None):
    """返回模型独立的颈部配置（config/neck.yaml）；不含颈部的模型返回 available=False。"""
    models_root = Path(root) if root is not None else _models_root()
    if models_root is None or not models_root.is_dir():
        raise ValueError("找不到模型根目录（models/ 不存在或安装树不完整？）")
    if not model or model != Path(model).name or model in (".", ".."):
        raise ValueError(f"非法模型名：{model!r}")
    neck_file = models_root / model / "config" / "neck.yaml"
    if not neck_file.is_file():
        return {
            "model": model,
            "available": False,
            "joints": [],
            "servos": [],
            "servo_ids": [],
            "joint_limits": {},
            "coupled_limits": {},
            "bus": {},
            "motion_limits": {},
        }
    from robot_transmission.neck_config import load_neck_config
    payload = load_neck_config(neck_file).to_public_dict()
    payload["model"] = model
    return payload


def _topology_metadata(model, directory, topology):
    """Expose confirmed wiring without treating an uncalibrated topology as a driver."""
    try:
        document = yaml.safe_load(topology.read_text(encoding='utf-8'))
        motors = document['motors']
        differentials = document.get('differential_groups', {})
        if not isinstance(motors, dict) or not motors or not isinstance(differentials, dict):
            raise ValueError('电机与差动组必须为非空电机表和分组表')
        ids = {}
        for number, entry in motors.items():
            if type(number) is not int or number < 1 or not isinstance(entry, dict):
                raise ValueError('电机编号无效')
            node_id = entry.get('can_node_id')
            if type(node_id) is not int or not 1 <= node_id <= 64 or node_id in ids.values():
                raise ValueError('CAN 节点 ID 未确认、重复或超出 1～64')
            ids[number] = node_id
        groups, used = [], set()
        def group(name, numbers, joints, kind):
            if (not isinstance(numbers, list) or not numbers
                    or any(type(n) is not int or n not in ids or n in used for n in numbers)
                    or len(set(numbers)) != len(numbers)
                    or not isinstance(joints, list) or not joints
                    or any(not isinstance(j, str) or not j for j in joints)):
                raise ValueError('传动组电机或关节无效、重复分配')
            used.update(numbers)
            groups.append({'name': name, 'plugin': '', 'kind': kind,
                           'motors': [{'name': f'motor_{n}', 'id': ids[n], 'number': n} for n in numbers],
                           'joints': joints, 'direct_mapping': False,
                           'legacy_mapping_reason': 'uncalibrated_transmission'})
        for number, entry in motors.items():
            if entry.get('joint'):
                group(f'direct_{number}', [number], [entry['joint']], 'direct')
        for name, entry in differentials.items():
            if not isinstance(name, str) or not isinstance(entry, dict):
                raise ValueError('差动组格式无效')
            numbers, joints = entry.get('motor_numbers'), entry.get('joints')
            if not isinstance(numbers, list) or len(numbers) != 2 or not isinstance(joints, list) or len(joints) != 2:
                raise ValueError('差动组须包含两台电机和两个关节')
            group(name, numbers, joints, 'differential')
        robot = ET.parse(directory / 'urdf' / f'{model}.urdf').getroot()
        expected = {j.get('name') for j in robot.findall('joint') if j.get('type') != 'fixed'}
        actual = [j for g in groups for j in g['joints']]
        if used != set(motors) or len(actual) != len(set(actual)) or set(actual) != expected:
            raise ValueError('电机须完整分组，且拓扑须唯一覆盖 URDF 全部活动关节')
    except (OSError, KeyError, TypeError, yaml.YAMLError, ET.ParseError) as exc:
        raise ValueError(f'无法读取电机拓扑：{exc}') from exc
    return {'model': model, 'driver_file': '', 'topology_file': str(topology),
            'mapping_kind': 'topology', 'hardware_ready': False,
            'hardware_block_reason': '电机映射已加载；传动方向、零位及差动参数待标定，真机控制未开放',
            'groups': groups, 'direct_joints': {}, 'policy_defaults': {}}


def has_joint_mapping_source(model, root=None):
    """检查模型是否声明驱动或拓扑文件；已声明但解析失败应由调用方报错。"""
    models_root = Path(root) if root is not None else _models_root()
    if (models_root is None or not model or model != Path(model).name
            or model in (".", "..")):
        return False
    return any((models_root / model / rel).is_file()
               for rel in (_DRIVER_CONFIG, 'config/model_motor_topology.yaml',
                           'config/motor_topology.yaml', _TOPOLOGY_CONFIG))


def simulation_model_joints(model, root=None):
    """读取电机 id → 关节名：优先模型驱动配置，否则用拓扑关联权威驱动配置。

    非法模型名、配置缺失、条目不完整或 id 重复时抛出 ValueError。"""
    models_root = Path(root) if root is not None else _models_root()
    if models_root is None or not models_root.is_dir():
        raise ValueError("找不到模型根目录（models/ 不存在或安装树不完整？）")
    # 防目录穿越：模型名只允许是单层目录名
    if not model or model != Path(model).name or model in (".", ".."):
        raise ValueError(f"非法模型名：{model!r}")

    driver_config = models_root / model / _DRIVER_CONFIG
    simulation_driver = driver_config.with_name('motor_driver.simulation.yaml')
    if simulation_driver.is_file():
        return _joints_from_driver_config(simulation_driver)
    if driver_config.is_file():
        return _joints_from_driver_config(driver_config)
    return _joints_from_topology(model, models_root / model)


def _joints_from_driver_config(config):
    """一路：驱动配置里每个电机带 `id:`，直接关节带 `joint:`；耦联电机可由传动组覆盖。"""
    with config.open("r", encoding="utf-8") as handle:
        doc = yaml.safe_load(handle) or {}
    hardware = doc.get("motor_hardware") or {}
    motors = hardware.get("motors")
    if not isinstance(motors, dict) or not motors:
        raise ValueError(f"{config} 里没有 motor_hardware.motors")
    has_transmissions = bool(hardware.get("transmissions_file"))

    joints = {}
    motor_ids = {}
    missing_joint = []
    for name, spec in motors.items():
        if not isinstance(spec, dict):
            raise ValueError(f"电机 {name!r} 的条目不是映射")
        motor_id, joint = spec.get("id"), spec.get("joint")
        if motor_id is None:
            raise ValueError(f"电机 {name!r} 缺 id 或 joint")
        motor_ids[name] = int(motor_id)
        if joint is None:
            if not has_transmissions:
                raise ValueError(f"电机 {name!r} 缺 id 或 joint")
            missing_joint.append(name)
        else:
            _register_joint(joints, motor_id, joint)

    if missing_joint:
        try:
            model_class = importlib.import_module("robot_transmission").Model
            parsed = model_class.load(str(config))
        except (ImportError, RuntimeError, OSError, ValueError) as exc:
            raise ValueError(f"{config} 无法解析传动组：{exc}") from exc
        covered = {act for g in parsed.groups for act in g.actuators}
        uncovered = [name for name in missing_joint if name not in covered]
        if uncovered:
            raise ValueError(f"电机 {uncovered[0]!r} 缺 id 或 joint")
        for g in parsed.groups:
            if len(g.actuators) == 1 and len(g.joints) == 1:
                act = g.actuators[0]
                if act in motor_ids and motor_ids[act] not in joints:
                    _register_joint(joints, motor_ids[act], g.joints[0])
        if not joints:
            for g in parsed.groups:
                if g.joints:
                    for act in g.actuators:
                        if act in motor_ids and motor_ids[act] not in joints:
                            _register_joint(joints, motor_ids[act], g.joints[0])
    return dict(sorted(joints.items()))


def _joints_from_topology(model, model_dir):
    """二路：拓扑给 (电机名 → 关节)，id 由电机名回查权威驱动配置。"""
    topology_file = model_dir / _TOPOLOGY_CONFIG
    if not topology_file.is_file():
        raise ValueError(
            f"模型 {model!r} 既没有 config/motor_driver.yaml，"
            f"也没有 config/simulation_topology.yaml")
    try:
        driver_config = (
            Path(get_package_share_directory("motor_hardware_interface"))
            / "config" / "motor_driver.yaml")
    except Exception as exc:
        raise ValueError(
            f"找不到 motor_hardware_interface 的权威驱动配置：{exc}") from exc
    if not driver_config.is_file():
        raise ValueError(f"权威驱动配置不存在：{driver_config}")

    with topology_file.open("r", encoding="utf-8") as handle:
        topology = yaml.safe_load(handle) or {}
    entries = (topology.get("simulation") or {}).get("motors")
    if not isinstance(entries, list) or not entries:
        raise ValueError(f"{topology_file} 里没有 simulation.motors")

    with driver_config.open("r", encoding="utf-8") as handle:
        driver = yaml.safe_load(handle) or {}
    motors = (driver.get("motor_hardware") or {}).get("motors")
    if not isinstance(motors, dict):
        raise ValueError(f"{driver_config} 里没有 motor_hardware.motors")

    joints = {}
    for entry in entries:
        if not isinstance(entry, dict):
            raise ValueError(f"{topology_file} 的 motors 条目不是映射：{entry!r}")
        name, joint = entry.get("motor"), entry.get("joint")
        if name is None or joint is None:
            raise ValueError(f"拓扑条目缺 motor 或 joint：{entry!r}")
        spec = motors.get(name)
        if not isinstance(spec, dict) or spec.get("id") is None:
            raise ValueError(f"拓扑电机 {name!r} 在 {driver_config} 里没有 id")
        _register_joint(joints, spec["id"], joint)
    return dict(sorted(joints.items()))


def _register_joint(joints, motor_id, joint):
    motor_id = int(motor_id)
    if motor_id in joints:
        raise ValueError(
            f"电机 id {motor_id} 重复（{joints[motor_id]!r} 与 {joint!r}）："
            f"固件注册表以裸 motor_id 为键，重号会锁存 CONFIG_CONFLICT")
    joints[motor_id] = str(joint)


def _motor_config_dir():
    """权威型号库所在目录（安装树的 robot_description/config）。"""
    try:
        return (Path(get_package_share_directory("robot_description"))
                / "config")
    except Exception:
        return None


def motor_library(root=None):
    """读取 motor.yaml，返回型号参数及协议；缺失时返回空表。

    gear_ratio 用于将关节速度换算为设备对象 0x6080 的电机端 RPM。"""
    config_dir = Path(root) if root is not None else _motor_config_dir()
    if config_dir is None:
        return {}
    path = config_dir / "motor.yaml"
    if not path.is_file():
        return {}
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    types = data.get("motor_types") or {}
    out = {}
    for name, spec in types.items():
        spec = spec or {}
        params = spec.get("parameters") or {}
        out[str(name)] = {"protocol": str(spec.get("protocol") or name), **params}
    return out


def model_motor_params(model, root=None):
    """读取模型的 3 模板 + 37 电机差异参数表（motor_params.yaml）。"""
    models_root = Path(root) if root is not None else _models_root()
    if models_root is None or not models_root.is_dir():
        raise ValueError("找不到模型根目录")
    if not model or model != Path(model).name or model in (".", ".."):
        raise ValueError(f"非法模型名：{model!r}")
    path = models_root / model / "config" / "motor_params.yaml"
    if not path.is_file():
        raise ValueError(f"模型 {model!r} 缺少 config/motor_params.yaml")
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    templates = data.get("templates") or {}
    motors = []
    for entry in data.get("motors") or []:
        tpl_name = entry.get("template")
        if tpl_name not in templates:
            raise ValueError(f"未知电机模板：{tpl_name!r}")
        merged = dict(templates[tpl_name])
        merged.update(entry.get("overrides") or {})
        merged["id"] = int(entry["id"])
        merged["joint"] = str(entry["joint"])
        merged["template"] = str(tpl_name)
        if "group" in entry:
            merged["group"] = str(entry["group"])
        motors.append(merged)
    return {
        "model": model,
        "schema_version": int(data.get("schema_version", 1)),
        "templates": templates,
        "motors": motors,
    }


_PARAM_FIELD_MAP = {
    0: ("pos_min", float),
    1: ("pos_max", float),
    2: ("vel_limit", float),
    3: ("torque_limit", float),
    4: ("limit_protect", bool),
    5: ("direction", int),
    6: ("t_max", float),
    8: ("kp_max", float),
    9: ("kd_max", float),
    10: ("p_max", float),
    11: ("v_max", float),
}


def _mirror_src_motor_params_path(install_path: Path, model: str) -> Path | None:
    parts = install_path.parts
    if "install" not in parts:
        return None
    idx = len(parts) - 1 - parts[::-1].index("install")
    ws_root = Path(*parts[:idx])
    candidate = ws_root / "src" / "robot_description" / "models" / model / "config" / "motor_params.yaml"
    if candidate.is_file() and candidate.resolve() != install_path.resolve():
        return candidate
    return None


def _values_match(a, b, kind):
    if kind is bool:
        return bool(a) is bool(b)
    if kind is int:
        return int(round(float(a))) == int(round(float(b)))
    return abs(float(a) - float(b)) <= 1e-5


def _format_motor_params_yaml(original_text: str, data: dict) -> str:
    header_lines = []
    for line in original_text.splitlines():
        if line.startswith("#") or not line.strip():
            header_lines.append(line)
        else:
            break
    doc_head = {
        "schema_version": int(data.get("schema_version", 1)),
        "templates": data.get("templates") or {},
    }
    head_yaml = yaml.safe_dump(doc_head, sort_keys=False, allow_unicode=True).rstrip()
    motor_lines = ["motors:"]
    for entry in data.get("motors") or []:
        compact = {"id": int(entry["id"]), "joint": str(entry["joint"])}
        if "group" in entry:
            compact["group"] = str(entry["group"])
        compact["template"] = str(entry["template"])
        compact["overrides"] = entry.get("overrides") or {}
        dumped = yaml.safe_dump(
            [compact], default_flow_style=True, sort_keys=False,
            allow_unicode=True, width=4096,
        ).strip()
        # yaml.safe_dump([dict], default_flow_style=True) emits "[{...}]"
        inner = dumped[1:-1].strip() if dumped.startswith("[") and dumped.endswith("]") else dumped
        motor_lines.append(f"  - {inner}")
    sections = []
    if header_lines:
        sections.append("\n".join(header_lines).rstrip())
    sections.append(head_yaml)
    sections.append("\n".join(motor_lines))
    return "\n".join(sections) + "\n"


def _atomic_write_text(path: Path, text: str) -> None:
    fd, tmp_name = tempfile.mkstemp(prefix=".motor_params_", suffix=".yaml", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(text)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_name, path)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


def sync_motor_params_yaml(model: str, targets: list[dict], root=None) -> dict:
    """将控制台下发的 PARAM_SET 目标同步写回模型 motor_params.yaml 的 overrides。"""
    if not model or model != Path(model).name or model in (".", ".."):
        return {"synced": False, "updated": 0, "paths": []}
    models_root = Path(root) if root is not None else _models_root()
    if models_root is None or not models_root.is_dir():
        return {"synced": False, "updated": 0, "paths": []}
    primary = models_root / model / "config" / "motor_params.yaml"
    if not primary.is_file():
        return {"synced": False, "updated": 0, "paths": []}

    parsed_targets = []
    for t in targets or []:
        if not isinstance(t, dict):
            continue
        try:
            field_code = int(t.get("field"))
            motor_id = int(t.get("motor_id"))
            raw_value = float(t.get("value"))
        except (TypeError, ValueError):
            continue
        spec = _PARAM_FIELD_MAP.get(field_code)
        if spec is None:
            continue
        key, kind = spec
        if kind is bool:
            norm_val = bool(round(raw_value) != 0)
        elif kind is int:
            norm_val = int(round(raw_value))
        else:
            norm_val = round(raw_value, 6)
        parsed_targets.append((motor_id, key, kind, norm_val))

    if not parsed_targets:
        return {"synced": False, "updated": 0, "paths": []}

    candidate_paths = [primary]
    src_mirror = _mirror_src_motor_params_path(primary, model)
    if src_mirror is not None:
        candidate_paths.append(src_mirror)

    updated_count = 0
    written_paths = []
    for path in candidate_paths:
        original_text = path.read_text(encoding="utf-8")
        data = yaml.safe_load(original_text) or {}
        templates = data.get("templates") or {}
        motors_by_id = {
            int(m["id"]): m
            for m in (data.get("motors") or [])
            if isinstance(m, dict) and m.get("id") is not None
        }
        changed = False
        file_updates = 0
        for motor_id, key, kind, norm_val in parsed_targets:
            entry = motors_by_id.get(motor_id)
            if entry is None:
                continue
            tpl = templates.get(entry.get("template")) or {}
            overrides = entry.get("overrides")
            if not isinstance(overrides, dict):
                overrides = {}
                entry["overrides"] = overrides
            if key in tpl and _values_match(norm_val, tpl[key], kind):
                if key in overrides:
                    del overrides[key]
                    changed = True
                    file_updates += 1
            else:
                if key not in overrides or not _values_match(overrides[key], norm_val, kind):
                    overrides[key] = norm_val
                    changed = True
                    file_updates += 1
        if changed:
            _atomic_write_text(path, _format_motor_params_yaml(original_text, data))
            written_paths.append(str(path))
            if path == primary:
                updated_count = file_updates

    return {
        "synced": bool(written_paths),
        "updated": updated_count,
        "paths": written_paths,
    }

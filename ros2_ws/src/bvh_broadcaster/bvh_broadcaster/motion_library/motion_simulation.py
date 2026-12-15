"""Registered simulation constraints and CAD poses for offline motion jobs."""

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from robot_transmission.coupled_limits import CoupledLimits

_YAML_LOADER = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)
_SIMULATION_CACHE: dict = {}
_SIMULATION_CACHE_LIMIT = 8


def _bound_pair(bound):
    """Return (lower, upper) floats from either {lower, upper} dict or [lo, hi] list."""
    if isinstance(bound, dict):
        return float(bound['lower']), float(bound['upper'])
    return float(bound[0]), float(bound[1])


def _load_reference_pose(directory: Path) -> dict[str, float] | None:
    """Load config/standing.json (standard starting pose) when present for the model."""
    path = directory / 'config' / 'standing.json'
    if not path.is_file():
        return None
    raw = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(raw, dict):
        raise ValueError('standing.json 格式错误（须为关节角度映射对象）')
    pose: dict[str, float] = {}
    for k, v in raw.items():
        fv = float(v)
        if not math.isfinite(fv):
            raise ValueError(f'standing.json 关节 {k} 角度非法')
        pose[str(k)] = fv
    return pose


def _constraints_sha256(
    limits: dict,
    velocity_limit: float,
    reference_pose: dict[str, float] | None = None,
) -> str:
    """Hash only semantic retargeting constraints (ignore flange_limits & YAML formatting)."""
    canonical = {
        'joint_limits': {
            name: list(_bound_pair(bound))
            for name, bound in sorted(limits['joint_limits'].items())
        },
        'coupled_limits': limits.get('coupled_limits', {}),
        'velocity_limit_rad_s': float(velocity_limit),
    }
    if reference_pose:
        canonical['reference_pose'] = {
            name: float(val) for name, val in sorted(reference_pose.items())
        }
    return hashlib.sha256(
        json.dumps(canonical, sort_keys=True, allow_nan=False).encode()
    ).hexdigest()


def _limits_config_path(directory):
    for filename in ('coupled_limits.yaml', 'simulation_limits.yaml', 'motion_preview_limits.yaml'):
        path = directory / 'config' / filename
        if path.is_file():
            return path
    return None


def _load_merged_limits(directory: Path, config_path: Path) -> dict:
    """Load joint/coupled limits YAML and merge optional independent config/neck.yaml."""
    limits = yaml.load(config_path.read_bytes(), Loader=_YAML_LOADER)
    neck_path = directory / 'config' / 'neck.yaml'
    if neck_path.is_file():
        neck_doc = (yaml.load(neck_path.read_bytes(), Loader=_YAML_LOADER) or {}).get('neck') or {}
        if isinstance(neck_doc.get('joint_limits'), dict):
            limits.setdefault('joint_limits', {}).update(neck_doc['joint_limits'])
        if isinstance(neck_doc.get('coupled_limits'), dict):
            limits.setdefault('coupled_limits', {}).update(neck_doc['coupled_limits'])
    return limits


def registered_simulation(request, models_root):
    name = request.get('model')
    if name is None:
        return None
    if not isinstance(name, str) or not name or name != Path(name).name or name in ('.', '..') or '\\' in name:
        raise ValueError('模型名称无效')
    if models_root is None:
        from .models import _models_root
        models_root = _models_root()
    if models_root is None:
        return None
    directory = Path(models_root) / name
    config_path = _limits_config_path(directory)
    if config_path is None:
        return None
    source = (directory / 'urdf' / f'{name}.urdf').read_text()
    if request['urdf_text'].replace('\r\n', '\n') != source:
        raise ValueError('模型已更新或与模型库不一致，请重新导入')
    config_bytes = config_path.read_bytes()
    neck_path = directory / 'config' / 'neck.yaml'
    neck_bytes = neck_path.read_bytes() if neck_path.is_file() else b''
    standing_path = directory / 'config' / 'standing.json'
    standing_bytes = standing_path.read_bytes() if standing_path.is_file() else b''
    cache_key = (
        str(directory),
        config_path.name,
        hashlib.sha256(config_bytes).digest(),
        hashlib.sha256(neck_bytes).digest(),
        hashlib.sha256(standing_bytes).digest(),
        hashlib.sha256(source.encode('utf-8')).digest(),
    )
    cached = _SIMULATION_CACHE.get(cache_key)
    if cached is not None:
        return copy.deepcopy(cached)
    limits = _load_merged_limits(directory, config_path)
    reference_pose = _load_reference_pose(directory)
    robot = ET.fromstring(source)
    joints = [joint for joint in robot.findall('joint') if joint.get('type') != 'fixed']
    if set(limits['joint_limits']) != {joint.get('name') for joint in joints}:
        raise ValueError('仿真位置限位须覆盖模型的全部关节')
    for joint in joints:
        lower, upper = _bound_pair(limits['joint_limits'][joint.get('name')])
        if (joint.get('type') != 'revolute' or joint.find('mimic') is not None
                or not np.isfinite([lower, upper]).all() or not lower <= 0 <= upper or lower >= upper):
            raise ValueError(f"{joint.get('name')} 的仿真范围无效")
        element = joint.find('limit')
        if element is None:
            element = ET.SubElement(joint, 'limit')
        # This rate is an offline preview cap, not a calibrated motor specification.
        element.attrib.update(lower=str(lower), upper=str(upper), velocity=str(math.pi), effort='0')
    result = {'directory': directory, 'limits': limits,
              'reference_pose': reference_pose,
              'config_sha256': _constraints_sha256(limits, math.pi, reference_pose),
              'urdf_text': ET.tostring(robot, encoding='unicode'), 'velocity_limit_rad_s': math.pi}
    _SIMULATION_CACHE[cache_key] = copy.deepcopy(result)
    while len(_SIMULATION_CACHE) > _SIMULATION_CACHE_LIMIT:
        _SIMULATION_CACHE.pop(next(iter(_SIMULATION_CACHE)))
    return result


def position_filter(simulation, names):
    limits = {name: _bound_pair(bound)
              for name, bound in simulation['limits']['joint_limits'].items()}
    workspace = CoupledLimits(simulation['limits'].get('coupled_limits', {}), names)
    workspace.validate(dict.fromkeys(names, 0.))
    ref_pose = simulation.get('reference_pose')
    if isinstance(ref_pose, dict):
        workspace.validate({name: float(ref_pose.get(name, 0.0)) for name in names})

    def project(previous, requested, max_step):
        result = workspace.project_step(limits, dict(zip(names, previous)),
                                        dict(zip(names, requested)), dict(zip(names, max_step)))
        return np.array([result[name] for name in names])
    return project


def validate_positions(simulation, names, positions):
    workspace = CoupledLimits(simulation['limits'].get('coupled_limits', {}), names)
    for row in positions:
        workspace.validate(dict(zip(names, row)))


def load_mujoco():
    os.environ.setdefault('MUJOCO_GL', 'disable')
    try:
        import mujoco
    except ModuleNotFoundError:
        # The installed MuJoCo launcher uses this environment; keep the ROS NumPy already loaded.
        sys.path.append(str(Path.home() / '.ros/ros2_control/.venv/lib' /
                            f'python{sys.version_info.major}.{sys.version_info.minor}/site-packages'))
        import mujoco
    return mujoco


def cad_preview(simulation, names, positions):
    directory = simulation['directory']
    config_path = _limits_config_path(directory)
    if config_path is None:
        raise ValueError('仿真限位已更新，请重新导入动作')
    current = _load_merged_limits(directory, config_path)
    current_ref = _load_reference_pose(directory)
    if _constraints_sha256(current, simulation['velocity_limit_rad_s'], current_ref) != simulation['config_sha256']:
        raise ValueError('仿真限位或标准姿态已更新，请重新导入动作')
    model_path = directory / 'mujoco' / f'{directory.name}.xml'
    if not model_path.is_file():
        return None
    try:
        mujoco = load_mujoco()
    except ModuleNotFoundError:
        return None
    from robot_transmission.mujoco_positions import JointPositionTargets
    root = ET.parse(model_path).getroot()
    config = json.loads(root.find("custom/text[@name='robot_sim_joint_position']").get('data'))
    model = mujoco.MjModel.from_xml_path(str(model_path))
    controller = JointPositionTargets(model, config)
    if set(names) != set(controller.joints):
        raise ValueError('仿真显示模型与动作关节不一致')
    indices = [names.index(name) for name in controller.joints]
    data = mujoco.MjData(model)
    frames = []
    for row in positions:
        controller.set_configuration(data, row[indices])
        frames.append(data.qpos[model.jnt_qposadr].tolist())
    return {'urdf': (directory / 'urdf' / f'{directory.name}.standalone.urdf').read_text(),
            'joint_names': [model.joint(index).name for index in range(model.njnt)],
            'joint_positions': frames, 'ignore_limits': False}

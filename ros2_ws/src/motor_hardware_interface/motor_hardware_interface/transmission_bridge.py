"""传动组反馈换算，使用主机单调时间和 MCU 报文年龄。"""
import json
import math
import os
from pathlib import Path
import tempfile
from typing import Iterable
import xml.etree.ElementTree as ET

from robot_transmission import Axis, Model
from .topic_bridge import BridgeError


def parse_joint_limits(value: str, model_name: str, defaults: dict) -> dict:
    if not isinstance(value, str):
        raise BridgeError('joint_limits_json 必须是 JSON 字符串')
    try:
        data = json.loads(value) if value else {}
    except (ValueError, RecursionError) as exc:
        raise BridgeError('关节限位 JSON 格式无效') from exc
    limits = dict(defaults)
    if not isinstance(data, dict):
        raise BridgeError('关节限位必须是 JSON 对象')
    if not data:
        return limits
    if set(data) != {'model', 'joint_limits'} or data['model'] != model_name:
        raise BridgeError('关节限位模型与主机当前模型不一致或字段无效')
    if not isinstance(data['joint_limits'], dict):
        raise BridgeError('joint_limits 必须是关节范围对象')
    for name, bounds in data['joint_limits'].items():
        if name not in limits:
            raise BridgeError(f'关节 {name} 不属于当前主机传动模型')
        if not isinstance(bounds, dict) or set(bounds) != {'lower', 'upper'}:
            raise BridgeError(f'关节 {name} 限位必须包含 lower 和 upper')
        lower, upper = bounds['lower'], bounds['upper']
        try:
            valid = all(type(v) in (int, float) and math.isfinite(v) for v in (lower, upper))
        except OverflowError:
            valid = False
        if not valid or lower >= upper:
            raise BridgeError(f'关节 {name} 限位必须是有限数值，且下限小于上限')
        limits[name] = (lower, upper)
    return limits


def default_joint_limits_file(model_name: str) -> Path | None:
    """Return the host XDG persistence path for per-model custom joint limits."""
    if not isinstance(model_name, str) or not model_name or model_name in ('.', '..'):
        return None
    if '/' in model_name or '\\' in model_name or '..' in model_name:
        return None
    data_home = os.environ.get('XDG_DATA_HOME') or str(Path.home() / '.local/share')
    return Path(data_home) / 'robot2' / 'joint_limits' / f'{model_name}.json'


def _parse_persisted_doc(path: Path, model_name: str) -> dict[str, tuple[float, float]]:
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except (ValueError, RecursionError) as exc:
        raise BridgeError('持久化关节限位 JSON 格式无效') from exc
    if not isinstance(data, dict) or set(data) != {'model', 'joint_limits'} or data['model'] != model_name:
        raise BridgeError('持久化关节限位模型不一致或字段无效')
    raw_limits = data['joint_limits']
    if not isinstance(raw_limits, dict):
        raise BridgeError('持久化 joint_limits 必须是对象')
    parsed: dict[str, tuple[float, float]] = {}
    for name, bounds in raw_limits.items():
        if not isinstance(name, str) or not isinstance(bounds, dict) or set(bounds) != {'lower', 'upper'}:
            raise BridgeError(f'持久化关节 {name} 限位格式无效')
        lower, upper = bounds['lower'], bounds['upper']
        try:
            valid = all(type(v) in (int, float) and math.isfinite(v) for v in (lower, upper))
        except OverflowError:
            valid = False
        if not valid or lower >= upper:
            raise BridgeError(f'持久化关节 {name} 限位必须是有限数值，且下限小于上限')
        parsed[name] = (float(lower), float(upper))
    return parsed


def load_persisted_joint_limits(
    path: str | Path,
    model_name: str,
    allowed_joints: Iterable[str],
) -> dict[str, tuple[float, float]]:
    """Load persisted custom joint limits filtered to allowed_joints."""
    if not path:
        return {}
    parsed = _parse_persisted_doc(Path(path), model_name)
    allowed = set(allowed_joints)
    return {name: bounds for name, bounds in parsed.items() if name in allowed}


def save_persisted_joint_limits(
    path: str | Path,
    model_name: str,
    custom_limits: dict[str, tuple[float, float]],
    *,
    active_joints: Iterable[str] | None = None,
) -> None:
    """Atomically persist custom joint limits, preserving entries outside active_joints."""
    if not path:
        return
    target = Path(path)
    merged: dict[str, tuple[float, float]] = {}
    if active_joints is not None and target.is_file():
        active_set = set(active_joints)
        try:
            existing = _parse_persisted_doc(target, model_name)
            merged.update({name: bounds for name, bounds in existing.items() if name not in active_set})
        except (BridgeError, OSError):
            merged = {}
    for name, (lower, upper) in custom_limits.items():
        if not (math.isfinite(lower) and math.isfinite(upper) and lower < upper):
            raise BridgeError(f'关节 {name} 限位必须是有限数值，且下限小于上限')
        merged[name] = (float(lower), float(upper))
    if not merged:
        target.unlink(missing_ok=True)
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(
        {
            'model': model_name,
            'joint_limits': {
                name: {'lower': lo, 'upper': hi}
                for name, (lo, hi) in sorted(merged.items())
            },
        },
        ensure_ascii=False,
        indent=2,
    )
    fd, tmp_name = tempfile.mkstemp(prefix='.joint_limits_', suffix='.tmp', dir=str(target.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as handle:
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_path, target)
    except Exception:
        tmp_path.unlink(missing_ok=True)
        raise


class TransmissionBridge:
    def __init__(self, driver_file: str, transmissions_file: str = '',
                 urdf_file: str = '', feedback_timeout: float = .5,
                 max_skew: float = .05):
        self.model = Model.load(driver_file, transmissions_file)
        self.ids = dict(self.model.actuator_ids)
        if len(set(self.ids.values())) != len(self.ids):
            raise BridgeError('固件传动映射的裸 motor_id 不能重复')
        self.names_by_id = {v: k for k, v in self.ids.items()}
        if not math.isfinite(feedback_timeout) or feedback_timeout <= 0:
            raise BridgeError('feedback_timeout 必须为有限正值')
        if not math.isfinite(max_skew) or max_skew < 0:
            raise BridgeError('max_skew 必须为有限非负值')
        self.timeout, self.max_skew = feedback_timeout, max_skew
        self.samples = {}
        self.state_stamp = None
        self.joint_limits = {}
        if urdf_file:
            joints = {j.get('name'): j for j in ET.parse(Path(urdf_file)).getroot().findall('joint')}
            for name in self.model.joint_names:
                joint = joints.get(name)
                if joint is None or joint.get('type') == 'fixed' or joint.find('mimic') is not None:
                    raise BridgeError(f'传动输出 {name} 必须是 URDF 中独立的活动关节')
                limit = joint.find('limit')
                if limit is not None and joint.get('type') != 'continuous':
                    self.joint_limits[name] = (float(limit.get('lower', '-inf')),
                                               float(limit.get('upper', 'inf')))

    def joint_limits_from_json(self, value: str, model_name: str) -> dict:
        return parse_joint_limits(value, model_name,
            {name: self.joint_limits.get(name, (-math.inf, math.inf))
             for name in self.model.joint_names})

    def _fresh(self, now: float) -> dict:
        samples = {name: sample for name, (stamp, sample) in self.samples.items()
                   if 0 <= now-stamp <= self.timeout}
        result = {}
        for group in self.model.groups:
            if not all(a in samples for a in group.actuators):
                continue
            stamps = [self.samples[a][0] for a in group.actuators]
            if max(stamps)-min(stamps) > self.max_skew:
                continue
            result.update({a: samples[a] for a in group.actuators})
        return result

    def update(self, states: list[dict], now: float) -> dict:
        for state in states:
            name = self.names_by_id.get(state.get('motor_id'))
            if name is None:
                continue
            values = [state.get(k) for k in ('position', 'velocity', 'effort')]
            age = state.get('state_age_ms', 0xFFFFFFFF)
            if (not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)
                    or not isinstance(age, (int, float)) or not math.isfinite(age)
                    or age < 0 or age/1000 > self.timeout):
                self.samples.pop(name, None)
                continue
            self.samples[name] = (now-age/1000, Axis(*values))
        fresh = self._fresh(now)
        result = {}
        for group in self.model.groups:
            if not all(a in fresh for a in group.actuators):
                continue
            try:
                result.update(self.model.actuator_to_joint({a: fresh[a] for a in group.actuators}))
            except (ValueError, RuntimeError):
                for actuator in group.actuators:
                    self.samples.pop(actuator, None)
                    fresh.pop(actuator, None)
        self.state_stamp = min((self.samples[a][0] for a in fresh), default=None)
        return result

"""Independent neck configuration loader (models/<model>/config/neck.yaml)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any
import math
import yaml

from ._core import NeckModel
from .coupled_limits import CoupledLimits


@dataclass(frozen=True)
class NeckConfig:
    path: Path
    model: NeckModel
    joints: tuple[str, ...]
    servos: tuple[dict[str, Any], ...]
    joint_limits: dict[str, tuple[float, float]]
    coupled_limits: CoupledLimits
    coupled_limits_raw: dict[str, Any]
    bus: dict[str, Any]
    command_defaults: dict[str, int]
    motion_limits: dict[str, float]

    def validate_targets(self, targets: dict[str, float]) -> None:
        for joint in self.joints:
            value = float(targets[joint])
            if not math.isfinite(value):
                raise ValueError(f'{joint} 目标位置无效: {value}')
            lo, hi = self.joint_limits[joint]
            if value < lo - 1e-6 or value > hi + 1e-6:
                raise ValueError(f'{joint} 目标 {value:.4f} rad 超出限位 [{lo:.4f}, {hi:.4f}]')
        self.coupled_limits.validate(targets)

    def clamp_targets(self, targets: dict[str, float], *,
                      previous: dict[str, float] | None = None) -> dict[str, float]:
        """Clamp neck targets into scalar + coupled workspace."""
        clamped = {}
        for joint in self.joints:
            value = float(targets[joint])
            if not math.isfinite(value):
                raise ValueError(f'{joint} 目标位置无效: {value}')
            lo, hi = self.joint_limits[joint]
            clamped[joint] = min(hi, max(lo, value))
        try:
            self.coupled_limits.validate(clamped)
            return clamped
        except ValueError:
            anchor = {j: 0.0 for j in self.joints} if previous is None else {
                j: float(previous.get(j, 0.0)) for j in self.joints
            }
            try:
                self.coupled_limits.validate(anchor)
            except ValueError:
                anchor = {j: 0.0 for j in self.joints}
            big_step = {j: 10.0 for j in self.joints}
            return self.coupled_limits.project_step(
                self.joint_limits, anchor, clamped, big_step,
            )

    def to_public_dict(self) -> dict[str, Any]:
        return {
            'available': True,
            'joints': list(self.joints),
            'servos': [dict(s) for s in self.servos],
            'servo_ids': list(self.model.servo_ids),
            'joint_limits': {j: [float(lo), float(hi)] for j, (lo, hi) in self.joint_limits.items()},
            'coupled_limits': self.coupled_limits_raw,
            'bus': dict(self.bus),
            'motion_limits': dict(self.motion_limits),
        }


def find_neck_config(model_dir: str | Path, model_name: str) -> Path | None:
    if not model_dir or not model_name:
        return None
    candidate = Path(model_dir) / 'models' / model_name / 'config' / 'neck.yaml'
    return candidate if candidate.is_file() else None


def load_neck_config(path: str | Path) -> NeckConfig:
    neck_path = Path(path)
    doc = yaml.safe_load(neck_path.read_text(encoding='utf-8')) or {}
    neck = doc.get('neck')
    if not isinstance(neck, dict):
        raise ValueError(f'无效的 neck.yaml（缺少顶层 neck 字段）: {neck_path}')
    model = NeckModel.load(str(neck_path))
    joints = tuple(model.joint_names)
    servos = tuple(dict(entry) for entry in neck.get('servos') or ())
    raw_limits = neck.get('joint_limits') or {}
    joint_limits: dict[str, tuple[float, float]] = {}
    for joint in joints:
        pair = raw_limits.get(joint)
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            raise ValueError(f'neck.yaml 缺少关节限位 {joint}')
        lo, hi = float(pair[0]), float(pair[1])
        if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
            raise ValueError(f'neck.yaml 关节限位无效 {joint}: {pair}')
        joint_limits[joint] = (lo, hi)
    coupled_raw = neck.get('coupled_limits') or {}
    coupled = CoupledLimits(coupled_raw, joints)
    cmd_defaults_raw = neck.get('command_defaults') or {}
    command_defaults = {
        'speed': int(cmd_defaults_raw.get('speed', 0)),
        'acceleration': int(cmd_defaults_raw.get('acceleration', 0)),
        'torque_limit': int(cmd_defaults_raw.get('torque_limit', 0)),
    }
    motion_raw = neck.get('motion_limits') or {}
    motion_limits = {
        'max_velocity_rad_s': float(motion_raw.get('max_velocity_rad_s', 1.5)),
        'max_acceleration_rad_s2': float(motion_raw.get('max_acceleration_rad_s2', 4.0)),
        'late_enable_jump_rad': float(motion_raw.get('late_enable_jump_rad', 0.15)),
    }
    return NeckConfig(
        path=neck_path,
        model=model,
        joints=joints,
        servos=servos,
        joint_limits=joint_limits,
        coupled_limits=coupled,
        coupled_limits_raw=coupled_raw,
        bus=dict(neck.get('bus') or {}),
        command_defaults=command_defaults,
        motion_limits=motion_limits,
    )

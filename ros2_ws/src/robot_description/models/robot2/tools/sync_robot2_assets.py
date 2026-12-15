#!/usr/bin/env python3
"""Self-contained maintenance & sync tool for the 40-DOF robot2 model.

Ensures robot2 has zero external dependency on any legacy model directory and keeps
all URDF, xacro, SRDF, MJCF, and YAML assets synchronized:
  - Rewrites all URDF / MJCF / YAML asset paths to robot2-local paths
  - Replaces heavy visual STL collisions in robot2.urdf with lightweight collision/self/c_*.STL
  - Enforces geometry-accurate inertials for neck_base_link & neck_head_link and composes config/payloads.yaml
  - Computes parallel-linkage Jacobian equivalent effort & velocity limits and per-motor-class dynamics
    (damping, friction, armature) across URDF, RL MJCF, and torque MJCF
  - Adds semantic sensor/end-effector fixed frames (foot soles, IMUs, hand TCPs, head camera/optical)
  - Syncs neck.yaml limits & torque*.xml neck ctrlrange/forcerange (4.0 Nm / 1.5 rad/s)
  - Syncs simulation_topology.yaml 37-axis command/hard limits (strict hard < command inequality)
  - Renames all 37 body MuJoCo actuators to motor_01..motor_37 (and updates flanges map)
  - Enforces human-like + collision-free joint & flange limits across URDF, MJCF, and YAML
  - Upgrades robot2.xml & robot2.torque.xml (fixed chest waist_roll root) with floor/skybox,
    self-collision (incl. head), real motor forcerange, named cameras, IMU/COM/foot/force
    sensors, and solved keyframes
  - Generates pelvis-rooted (Base_link) floating-base scenes robot2.floating.xml and
    robot2.torque.floating.xml (with <freejoint/>, ground/foot contact, live COM/Perturb,
    and balanced Standing keyframe)
  - Generates dedicated high-throughput RL training models urdf/robot2.rl.urdf and
    mujoco/robot2.rl.xml (pelvis Base_link root, pure serial 40-DOF, primitive collisions)
  - Generates semantic urdf/robot2.srdf, Gazebo/ros2_control urdf/robot2.urdf.xacro + config/controllers.yaml,
    and syncs bvh_broadcaster/config/generic_profiles.yaml SHA256 hashes
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

PKG_ROOT = Path(__file__).resolve().parents[3]
MODEL_DIR = Path(__file__).resolve().parents[1]
GENERIC_PROFILES = PKG_ROOT.parent / "bvh_broadcaster" / "config" / "generic_profiles.yaml"

# Canonical 1..37 motor ID -> MJCF actuated joint name
ACTUATOR_ID_BY_JOINT: dict[str, str] = {
    "waist_yaw": "motor_01",
    "waist_flange_plus_x": "motor_02",
    "waist_flange_minus_x": "motor_03",
    "hips_flange_plus_x": "motor_04",
    "hips_flange_minus_x": "motor_05",
    "left_shoulder_flange_linkage": "motor_06",
    "left_scapula_yaw": "motor_07",
    "left_shoulder_pitch": "motor_08",
    "left_shoulder_roll": "motor_09",
    "left_shoulder_yaw": "motor_10",
    "left_elbow_pitch": "motor_11",
    "left_forearm_yaw": "motor_12",
    "left_wrist_flange_proximal": "motor_13",
    "left_wrist_flange_distal": "motor_14",
    "right_shoulder_flange_linkage": "motor_15",
    "right_scapula_yaw": "motor_16",
    "right_shoulder_pitch": "motor_17",
    "right_shoulder_roll": "motor_18",
    "right_shoulder_yaw": "motor_19",
    "right_elbow_pitch": "motor_20",
    "right_forearm_yaw": "motor_21",
    "right_wrist_flange_proximal": "motor_22",
    "right_wrist_flange_distal": "motor_23",
    "left_hip_pitch": "motor_24",
    "left_hip_roll": "motor_25",
    "left_hip_yaw": "motor_26",
    "left_knee_pitch": "motor_27",
    "left_shank_yaw": "motor_28",
    "left_ankle_pitch": "motor_29",
    "left_ankle_roll": "motor_30",
    "right_hip_pitch": "motor_31",
    "right_hip_roll": "motor_32",
    "right_hip_yaw": "motor_33",
    "right_knee_pitch": "motor_34",
    "right_shank_yaw": "motor_35",
    "right_ankle_pitch": "motor_36",
    "right_ankle_roll": "motor_37",
}

FLANGE_TENDON_BY_MOTOR_ID: dict[str, str] = {
    "motor_02": "waist_plus_rod",
    "motor_03": "waist_minus_rod",
    "motor_04": "hips_plus_rod",
    "motor_05": "hips_minus_rod",
    "motor_06": "left_shoulder_flange_linkage_rod",
    "motor_13": "left_wrist_flange_proximal_rod",
    "motor_14": "left_wrist_flange_distal_rod",
    "motor_15": "right_shoulder_flange_linkage_rod",
    "motor_22": "right_wrist_flange_proximal_rod",
    "motor_23": "right_wrist_flange_distal_rod",
}

# Authoritative 40-DOF human-like + collision-free joint limits (degrees).
HUMAN_COLLISION_LIMITS_DEG: dict[str, tuple[float, float]] = {
    # Waist (coupled gimbal hard stops: pitch [-6, +45] deg, roll [-16, +16] deg)
    "waist_yaw": (-45.0, 45.0),
    "waist_pitch": (-6.0, 45.0),
    "waist_roll": (-16.0, 16.0),
    # Pelvis / Hips (coupled arrowhead: roll [-10, +10] deg, pitch [-18, +1] deg)
    "pelvis_roll": (-10.0, 10.0),
    "pelvis_pitch": (-18.0, 1.0),
    # Left Arm (coupled shoulder trimmed against neck_base with 1 deg margin; diagonally trimmed at yaw > 0 by pushrod)
    "left_scapula_yaw": (-23.0, 22.0),
    "left_scapula_roll": (-19.0, 14.0),
    "left_shoulder_pitch": (-165.0, 50.0),
    "left_shoulder_roll": (-5.0, 160.0),
    "left_shoulder_yaw": (-85.0, 85.0),
    "left_elbow_pitch": (-135.0, 0.0),
    "left_forearm_yaw": (-85.0, 85.0),
    "left_wrist_pitch": (-21.0, 21.0),
    "left_wrist_roll": (-55.0, 39.0),
    # Right Arm (mirror symmetric)
    "right_scapula_yaw": (-22.0, 23.0),
    "right_scapula_roll": (-14.0, 19.0),
    "right_shoulder_pitch": (-165.0, 50.0),
    "right_shoulder_roll": (-160.0, 5.0),
    "right_shoulder_yaw": (-85.0, 85.0),
    "right_elbow_pitch": (-135.0, 0.0),
    "right_forearm_yaw": (-85.0, 85.0),
    "right_wrist_pitch": (-21.0, 21.0),
    "right_wrist_roll": (-39.0, 55.0),
    # Left Leg
    "left_hip_pitch": (-85.0, 30.0),
    "left_hip_roll": (-8.0, 45.0),
    "left_hip_yaw": (-45.0, 45.0),
    "left_knee_pitch": (0.0, 125.0),
    "left_shank_yaw": (-25.0, 25.0),
    "left_ankle_pitch": (-25.0, 35.0),
    "left_ankle_roll": (-25.0, 25.0),
    # Right Leg (mirror symmetric)
    "right_hip_pitch": (-85.0, 30.0),
    "right_hip_roll": (-45.0, 8.0),
    "right_hip_yaw": (-45.0, 45.0),
    "right_knee_pitch": (0.0, 125.0),
    "right_shank_yaw": (-25.0, 25.0),
    "right_ankle_pitch": (-25.0, 35.0),
    "right_ankle_roll": (-25.0, 25.0),
    # Neck
    "neck_yaw": (-30.0, 30.0),
    "neck_pitch": (-30.0, 30.0),
    "neck_roll": (-25.0, 25.0),
}

# Tightened MuJoCo flange actuator ranges (rad) spanning the exact CAD-verified 2D coupled workspaces (+0.01 rad margin).
FLANGE_LIMITS_RAD: dict[str, tuple[float, float]] = {
    "waist_flange_plus_x": (-0.754224, 0.420816),
    "waist_flange_minus_x": (-0.754224, 0.420816),
    "hips_flange_plus_x": (-1.083882, 0.186567),
    "hips_flange_minus_x": (-0.186567, 1.083882),
    "left_shoulder_flange_linkage": (-0.524204, 0.873243),
    "right_shoulder_flange_linkage": (-0.524204, 0.873243),
    "left_wrist_flange_proximal": (-1.222826, 1.239020),
    "left_wrist_flange_distal": (-1.156553, 1.176132),
    "right_wrist_flange_proximal": (-1.239020, 1.222826),
    "right_wrist_flange_distal": (-1.176132, 1.156553),
}

# Authoritative per-motor-type joint dynamics: (damping [Nm*s/rad], coulomb_friction [Nm], armature [kg*m^2]).
# Viscous damping and Coulomb friction for CERB R58/R48 align with config/motor.yaml measured values;
# armature models reflected rotor inertia (I_rotor * N^2) by actuator class.
JOINT_DYNAMICS_BY_MOTOR_TYPE: dict[str, tuple[float, float, float]] = {
    "cerb_r58_101": (1.42, 1.84, 0.04),
    "cerb_r48_101": (1.34, 0.64, 0.02),
    "vaxor_2550": (0.10, 0.05, 0.003),
    "hls3640m": (0.15, 0.05, 0.005),
}

# Coupled simultaneous-load derating factor (1 / sqrt(2)) for 2-DOF parallel linkages in serial URDF/RL models.
PARALLEL_COUPLED_EFFORT_FACTOR = 1.0 / math.sqrt(2.0)

# Semantic massless fixed frames attached to robot2.urdf & robot2.rl.urdf (represented as sites in robot2.rl.xml).
SEMANTIC_FRAME_LINKS: tuple[str, ...] = (
    "left_foot_sole",
    "right_foot_sole",
    "torso_imu_link",
    "pelvis_imu_link",
    "left_hand_tcp",
    "right_hand_tcp",
    "head_camera_link",
    "head_camera_optical_frame",
)

# Geometry-accurate inertials for neck_base_link & neck_head_link (scaled to real CAD masses).
# Format: (mass_kg, (cx, cy, cz), (ixx, iyy, izz, ixy, ixz, iyz))
INERTIAL_OVERRIDES: dict[str, tuple[float, tuple[float, float, float], tuple[float, ...]]] = {
    "neck_base_link": (
        0.450000,
        (0.019586, 0.000074, -0.087893),
        (0.001154388, 0.001119578, 0.000655745, 0.000001092, 0.000085035, 0.000006702),
    ),
    "neck_head_link": (
        0.903942,
        (0.028083, 0.000048, 0.116425),
        (0.003547038, 0.004235297, 0.002560646, 0.000000679, 0.000032202, -0.000001684),
    ),
}

# Exact flush foot-sole contact box & touch-site parameters in ankle_roll local frame.
FOOT_SOLE_PARAMS: dict[str, dict[str, str]] = {
    "left_ankle_roll": {
        "geom": "left_foot_sole",
        "site": "left_foot_sole_site",
        "pos": "0.001389 -0.020527 0.037662",
        "size": "0.082978 0.024592 0.005000",
        "quat": "0.523373 -0.499897 -0.481224 -0.494578",
        "touch_size": "0.084 0.026 0.007",
    },
    "right_ankle_roll": {
        "geom": "right_foot_sole",
        "site": "right_foot_sole_site",
        "pos": "0.001238 -0.018289 -0.071877",
        "size": "0.082877 0.021583 0.005000",
        "quat": "-0.500000 0.500000 -0.500000 -0.500000",
        "touch_size": "0.084 0.023 0.007",
    },
}

# Balanced upright standing pose (degrees) verified to hold static equilibrium >5s
# under -9.81 m/s^2 gravity in robot2.floating.xml with real motor torque limits.
STANDING_POSE_DEG: dict[str, float] = {
    "waist_pitch": 0.5,
    "left_ankle_pitch": -1.5,
    "right_ankle_pitch": -1.5,
    "left_shoulder_pitch": -10.0,
    "right_shoulder_pitch": -10.0,
    "left_elbow_pitch": -15.0,
    "right_elbow_pitch": -15.0,
}

# Position-servo gains per motor torque class (balanced between accurate tracking and Perturb usability).
SERVO_GAINS_BY_TORQUE: dict[float, tuple[float, float]] = {
    45.0: (280.0, 14.0),  # CERB R58
    11.0: (140.0, 6.0),   # CERB R48
    1.8: (25.0, 1.2),     # VAXOR 2550
}

# Floating-base standing-stability PD gains (still bounded by real ±45 / ±11 / ±1.8 Nm forcerange).
# Total ankle_pitch stiffness (2 * 360 = 720 Nm/rad) exceeds m*g*h (~281 Nm/rad) for passive balance.
FLOATING_STANDING_GAINS: dict[str, tuple[float, float]] = {
    "motor_02": (360.0, 24.0),
    "motor_03": (360.0, 24.0),
    "motor_04": (360.0, 24.0),
    "motor_05": (360.0, 24.0),
    "motor_24": (360.0, 24.0),
    "motor_27": (300.0, 20.0),
    "motor_29": (360.0, 28.0),
    "motor_31": (360.0, 24.0),
    "motor_34": (300.0, 20.0),
    "motor_36": (360.0, 28.0),
}

# Pure-serial RL standing-stability PD gains by canonical joint name.
RL_STANDING_GAINS: dict[str, tuple[float, float]] = {
    "waist_yaw": (280.0, 14.0),
    "waist_pitch": (360.0, 24.0),
    "waist_roll": (360.0, 24.0),
    "pelvis_roll": (360.0, 24.0),
    "pelvis_pitch": (360.0, 24.0),
    "left_hip_pitch": (360.0, 24.0),
    "left_hip_roll": (280.0, 16.0),
    "left_hip_yaw": (280.0, 14.0),
    "left_knee_pitch": (300.0, 20.0),
    "left_shank_yaw": (140.0, 6.0),
    "left_ankle_pitch": (360.0, 28.0),
    "left_ankle_roll": (40.0, 2.0),
    "right_hip_pitch": (360.0, 24.0),
    "right_hip_roll": (280.0, 16.0),
    "right_hip_yaw": (280.0, 14.0),
    "right_knee_pitch": (300.0, 20.0),
    "right_shank_yaw": (140.0, 6.0),
    "right_ankle_pitch": (360.0, 28.0),
    "right_ankle_roll": (40.0, 2.0),
    "neck_yaw": (30.0, 1.5),
    "neck_pitch": (30.0, 1.5),
    "neck_roll": (30.0, 1.5),
}

# Tight primitive collision geometries fitted to actual CAD STLs for dedicated RL models
# (robot2.rl.urdf & robot2.rl.xml). Each entry:
#   - box:     ("box", (cx, cy, cz), (hx, hy, hz))
#   - sphere:  ("sphere", (cx, cy, cz), (radius,))
#   - capsule: ("capsule", (x1, y1, z1), (x2, y2, z2), radius)
RL_PRIMITIVE_COLLISIONS: dict[str, tuple] = {
    "Base_link": ("box", (0.066, 0.000, -0.029), (0.068, 0.098, 0.056)),
    "pelvis_pitch": ("box", (-0.042, 0.013, 0.000), (0.050, 0.064, 0.140)),
    "waist_yaw": ("box", (0.000, -0.009, -0.061), (0.072, 0.044, 0.058)),
    "waist_roll": ("box", (0.000, 0.108, -0.019), (0.095, 0.118, 0.065)),
    "neck_base_link": ("box", (0.015, 0.000, -0.080), (0.0475, 0.0575, 0.0825)),
    "neck_head_link": ("capsule", (0.025, 0.000, 0.078), (0.025, 0.000, 0.148), 0.072),
    "left_hip_roll": ("capsule", (-0.007, -0.155, 0.037), (-0.007, -0.023, 0.037), 0.040),
    "right_hip_roll": ("capsule", (-0.013, -0.155, -0.037), (-0.013, -0.025, -0.037), 0.040),
    "left_hip_yaw": ("capsule", (0.000, 0.000, 0.035), (0.000, 0.000, 0.237), 0.038),
    "right_hip_yaw": ("capsule", (0.000, 0.000, 0.030), (0.000, 0.000, 0.232), 0.038),
    "left_shank_yaw": ("capsule", (0.000, 0.000, 0.020), (0.000, 0.000, 0.280), 0.031),
    "right_shank_yaw": ("capsule", (-0.001, 0.001, 0.020), (-0.001, 0.001, 0.280), 0.031),
    "left_ankle_pitch": ("box", (-0.003, -0.021, -0.010), (0.032, 0.048, 0.022)),
    "right_ankle_pitch": ("box", (-0.004, -0.021, 0.010), (0.033, 0.048, 0.022)),
    "left_shoulder_yaw": ("capsule", (-0.002, 0.006, 0.030), (-0.002, 0.006, 0.176), 0.027),
    "right_shoulder_yaw": ("capsule", (-0.005, 0.006, 0.030), (-0.005, 0.006, 0.174), 0.027),
    "left_forearm_yaw": ("capsule", (0.000, 0.002, 0.024), (0.000, 0.002, 0.122), 0.024),
    "right_forearm_yaw": ("capsule", (-0.002, 0.002, 0.024), (-0.002, 0.002, 0.120), 0.024),
    "left_wrist_roll": ("sphere", (-0.003, -0.007, 0.000), (0.024,)),
    "right_wrist_roll": ("sphere", (0.007, 0.003, 0.000), (0.024,)),
}

# Adjacent primitive-collision body pairs excluded from self-collision in robot2.rl.xml.
RL_CONTACT_EXCLUDES: list[tuple[str, str]] = [
    ("Base_link", "pelvis_pitch"),
    ("Base_link", "waist_yaw"),
    ("pelvis_pitch", "waist_yaw"),
    ("waist_yaw", "waist_roll"),
    ("waist_roll", "neck_base_link"),
    ("neck_base_link", "neck_head_link"),
    ("waist_roll", "neck_head_link"),
    ("waist_roll", "left_shoulder_yaw"),
    ("waist_roll", "right_shoulder_yaw"),
    ("pelvis_pitch", "left_hip_roll"),
    ("pelvis_pitch", "right_hip_roll"),
    ("Base_link", "left_hip_roll"),
    ("Base_link", "right_hip_roll"),
    ("left_hip_roll", "left_hip_yaw"),
    ("right_hip_roll", "right_hip_yaw"),
    ("left_hip_yaw", "left_shank_yaw"),
    ("right_hip_yaw", "right_shank_yaw"),
    ("left_shank_yaw", "left_ankle_pitch"),
    ("left_ankle_pitch", "left_ankle_roll"),
    ("left_shank_yaw", "left_ankle_roll"),
    ("right_shank_yaw", "right_ankle_pitch"),
    ("right_ankle_pitch", "right_ankle_roll"),
    ("right_shank_yaw", "right_ankle_roll"),
    ("left_shoulder_yaw", "left_forearm_yaw"),
    ("right_shoulder_yaw", "right_forearm_yaw"),
    ("left_forearm_yaw", "left_wrist_roll"),
    ("right_forearm_yaw", "right_wrist_roll"),
]


def _indent(elem: ET.Element, level: int = 0) -> None:
    indent = "\n" + level * "  "
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = indent + "  "
        for child in elem:
            _indent(child, level + 1)
        if not child.tail or not child.tail.strip():
            child.tail = indent
    if level and (not elem.tail or not elem.tail.strip()):
        elem.tail = indent


def _load_motor_specs() -> dict[str, dict]:
    doc = yaml.safe_load((PKG_ROOT / "config/motor.yaml").read_text(encoding="utf-8"))
    return {k: v.get("parameters", {}) for k, v in doc["motor_types"].items()}


def _load_motor_type_by_id() -> dict[str, str]:
    doc = yaml.safe_load((MODEL_DIR / "config/motor_params.yaml").read_text(encoding="utf-8"))
    return {f"motor_{int(entry['id']):02d}": str(entry["template"]) for entry in doc["motors"]}


def _load_motor_torque_limits() -> dict[str, float]:
    doc = yaml.safe_load((MODEL_DIR / "config/motor_params.yaml").read_text(encoding="utf-8"))
    templates = doc["templates"]
    out: dict[str, float] = {}
    for entry in doc["motors"]:
        mid = int(entry["id"])
        tlim = float(entry.get("overrides", {}).get("torque_limit", templates[entry["template"]]["torque_limit"]))
        out[f"motor_{mid:02d}"] = tlim
    return out


def _compute_joint_specs() -> dict[str, dict[str, float]]:
    """Compute authoritative effort, velocity, damping, friction, and armature for all 40 serial joints.

    Direct-drive joints take peak torque & rated speed from config/motor.yaml.
    Parallel-linkage joints (waist, hips, shoulders, wrists) use the conservative minimum across
    q=0 and standing.json of the numerical transmission Jacobian (with 1/sqrt(2) coupled derating
    on 2-motor coupled axes) so serial URDF & RL models never overestimate torque or speed.
    Neck joints align with motor.yaml peak_torque_nm (4.0 Nm) and neck.yaml max_velocity_rad_s (1.5 rad/s).
    """
    import numpy as np
    from robot_transmission import Axis, Model

    specs = _load_motor_specs()
    mtype_by_id = _load_motor_type_by_id()
    tlim_by_id = _load_motor_torque_limits()
    tr_groups = yaml.safe_load((MODEL_DIR / "config/transmissions.yaml").read_text(encoding="utf-8"))["transmissions"]
    neck_doc = yaml.safe_load((MODEL_DIR / "config/neck.yaml").read_text(encoding="utf-8"))["neck"]
    standing = json.loads((MODEL_DIR / "config/standing.json").read_text(encoding="utf-8"))
    tm = Model.load(str(MODEL_DIR / "config/motor_driver.yaml"))

    out: dict[str, dict[str, float]] = {}

    for gname, tg in tr_groups.items():
        acts = list(tg["actuators"])
        jnts = list(tg["joints"])
        if tg["plugin"] == "transmission_interface/SimpleTransmission":
            an = acts[0]
            jn = jnts[0]
            mt = mtype_by_id[an]
            damp, fric, arm = JOINT_DYNAMICS_BY_MOTOR_TYPE[mt]
            out[jn] = {
                "effort": round(float(tlim_by_id[an]), 4),
                "velocity": round(float(specs[mt]["rated_speed_rad_s"]), 4),
                "damping": damp,
                "friction": fric,
                "armature": arm,
            }
        else:
            # 2-DOF parallel linkage: evaluate numerical Jacobian at both q=0 and standing.json
            T_vec = np.array([tlim_by_id[a] for a in acts], dtype=float)
            V_vec = np.array([float(specs[mtype_by_id[a]]["rated_speed_rad_s"]) for a in acts], dtype=float)
            direct_first = str(tg.get("parameters", {}).get("direct_first", "0")) == "1"
            eps = 1e-4
            min_pure_tau = [1e9, 1e9]
            max_abs_j = [np.zeros(2), np.zeros(2)]
            for qbase in ({}, standing):
                J = np.zeros((2, 2), dtype=float)
                for col, jn in enumerate(jnts):
                    q0 = float(qbase.get(jn, 0.0))
                    qp = {n: Axis(float(qbase.get(n, 0.0))) for n in tm.joint_names}
                    qm = {n: Axis(float(qbase.get(n, 0.0))) for n in tm.joint_names}
                    qp[jn] = Axis(q0 + eps)
                    qm[jn] = Axis(q0 - eps)
                    ap, am = tm.joint_to_actuator(qp), tm.joint_to_actuator(qm)
                    for row, an in enumerate(acts):
                        J[row, col] = (ap[an].position - am[an].position) / (2.0 * eps)
                J_inv_T = np.linalg.inv(J).T
                for col in range(2):
                    e = np.zeros(2)
                    e[col] = 1.0
                    req = np.abs(J_inv_T @ e)
                    pure_max = float(np.min(T_vec / np.maximum(req, 1e-12)))
                    min_pure_tau[col] = min(min_pure_tau[col], pure_max)
                    max_abs_j[col] = np.maximum(max_abs_j[col], np.abs(J[:, col]))

            for col, jn in enumerate(jnts):
                mt = mtype_by_id[acts[col]]
                damp, fric, arm = JOINT_DYNAMICS_BY_MOTOR_TYPE[mt]
                if direct_first and col == 0:
                    eff = float(T_vec[0])
                    vel = float(V_vec[0])
                else:
                    eff = min_pure_tau[col] * PARALLEL_COUPLED_EFFORT_FACTOR
                    vel = float(np.min(V_vec / np.maximum(max_abs_j[col], 1.0)))
                out[jn] = {
                    "effort": round(eff, 2),
                    "velocity": round(vel, 4),
                    "damping": damp,
                    "friction": fric,
                    "armature": arm,
                }

    neck_eff = float(specs["hls3640m"]["peak_torque_nm"])
    neck_vel = float(neck_doc["motion_limits"]["max_velocity_rad_s"])
    ndamp, nfric, narm = JOINT_DYNAMICS_BY_MOTOR_TYPE["hls3640m"]
    for jn in ("neck_yaw", "neck_pitch", "neck_roll"):
        out[jn] = {
            "effort": round(neck_eff, 4),
            "velocity": round(neck_vel, 4),
            "damping": ndamp,
            "friction": nfric,
            "armature": narm,
        }
    return out


def _load_active_payloads() -> list[dict]:
    path = MODEL_DIR / "config/payloads.yaml"
    if not path.is_file():
        return []
    doc = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    active = []
    for entry in doc.get("payloads", []):
        mass = float(entry.get("mass_kg", 0.0))
        if mass > 0.0:
            active.append(entry)
    return active


def _compute_urdf_link_world_rotations(root: ET.Element) -> dict[str, "object"]:
    """Compute world-frame 3x3 rotation matrix of every link in a URDF tree at q = 0."""
    import numpy as np
    from scipy.spatial.transform import Rotation

    links = {l.get("name") for l in root.findall("link")}
    children: dict[str, list[ET.Element]] = {n: [] for n in links}
    child_set: set[str] = set()
    for j in root.findall("joint"):
        p = j.find("parent").get("link")
        c = j.find("child").get("link")
        if p in children:
            children[p].append(j)
        child_set.add(c)
    roots = sorted(links - child_set)
    assert len(roots) == 1, f"Expected single URDF root, got {roots}"
    R_world: dict[str, np.ndarray] = {roots[0]: np.eye(3)}

    def dfs(parent: str) -> None:
        R0 = R_world[parent]
        for j in children[parent]:
            ch = j.find("child").get("link")
            o = j.find("origin")
            rpy = _parse_vec(o.get("rpy") if o is not None else None, (0.0, 0.0, 0.0))
            R_world[ch] = R0 @ Rotation.from_euler("xyz", rpy).as_matrix()
            dfs(ch)

    dfs(roots[0])
    return R_world


def _ensure_urdf_semantic_frames(root: ET.Element) -> dict[str, tuple[list[float], list[float]]]:
    """Attach massless semantic sensor & end-effector fixed frames to URDF (idempotent).

    Returns {parent_link: (pos_local, quat_wxyz_local)} for torso/pelvis IMU & hand TCPs so MJCF sites align.
    """
    import numpy as np
    from scipy.spatial.transform import Rotation

    # Remove previously managed semantic frames before computing FK & reinserting
    managed_links = set(SEMANTIC_FRAME_LINKS)
    managed_joints = {f"{ln}_joint" for ln in managed_links}
    for j in list(root.findall("joint")):
        if j.get("name") in managed_joints:
            root.remove(j)
    for l in list(root.findall("link")):
        if l.get("name") in managed_links:
            root.remove(l)

    R_world = _compute_urdf_link_world_rotations(root)
    site_poses: dict[str, tuple[list[float], list[float]]] = {}

    def add_fixed_frame(parent: str, child: str, xyz: list[float], rpy: list[float]) -> None:
        ET.SubElement(root, "link", {"name": child})
        j = ET.SubElement(root, "joint", {"name": f"{child}_joint", "type": "fixed"})
        ET.SubElement(j, "origin", {"xyz": _fmt_vec(xyz, 6), "rpy": _fmt_vec(rpy, 6)})
        ET.SubElement(j, "parent", {"link": parent})
        ET.SubElement(j, "child", {"link": child})

    # 1. Foot soles (aligned identically with FOOT_SOLE_PARAMS)
    for ankle_link, sole_link in (("left_ankle_roll", "left_foot_sole"), ("right_ankle_roll", "right_foot_sole")):
        fp = FOOT_SOLE_PARAMS[ankle_link]
        pos = _parse_vec(fp["pos"], (0.0, 0.0, 0.0))
        q = _parse_vec(fp["quat"], (1.0, 0.0, 0.0, 0.0))
        rpy = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_euler("xyz").tolist()
        add_fixed_frame(ankle_link, sole_link, pos, rpy)

    # 2. Torso & pelvis IMU frames (world-aligned +X fwd, +Y left, +Z up at q=0)
    for parent, child, pos_local in (
        ("waist_roll", "torso_imu_link", [0.0, 0.10, 0.0]),
        ("Base_link", "pelvis_imu_link", [0.04, 0.0, 0.0]),
    ):
        R_local = R_world[parent].T
        rpy = Rotation.from_matrix(R_local).as_euler("xyz").tolist()
        add_fixed_frame(parent, child, pos_local, rpy)
        site_poses[child] = (pos_local, _R_to_quat_wxyz(R_local).tolist())

    # 3. Left & right hand TCP frames (6 cm below wrist along world -Z, world-aligned orientation at q=0)
    for parent, child in (("left_wrist_roll", "left_hand_tcp"), ("right_wrist_roll", "right_hand_tcp")):
        R_local = R_world[parent].T
        pos_local = (R_local @ np.array([0.0, 0.0, -0.06])).tolist()
        rpy = Rotation.from_matrix(R_local).as_euler("xyz").tolist()
        add_fixed_frame(parent, child, pos_local, rpy)
        site_poses[child] = (pos_local, _R_to_quat_wxyz(R_local).tolist())

    # 4. Head camera frame (+X fwd, +Y left, +Z up at forehead) & REP-103 optical frame (+Z fwd, +X right, +Y down)
    cam_pos = [0.115, 0.0, 0.145]
    add_fixed_frame("neck_head_link", "head_camera_link", cam_pos, [0.0, 0.0, 0.0])
    site_poses["head_camera_link"] = (cam_pos, [1.0, 0.0, 0.0, 0.0])
    add_fixed_frame(
        "head_camera_link",
        "head_camera_optical_frame",
        [0.0, 0.0, 0.0],
        [-math.pi / 2.0, 0.0, -math.pi / 2.0],
    )
    return site_poses


def _apply_urdf_payloads(root: ET.Element, payloads: list[dict]) -> None:
    """Attach active non-zero payloads from config/payloads.yaml as fixed child links (idempotent)."""
    for j in list(root.findall("joint")):
        if j.get("name", "").startswith("payload_") and j.get("name", "").endswith("_joint"):
            root.remove(j)
    for l in list(root.findall("link")):
        if l.get("name", "").startswith("payload_"):
            root.remove(l)
    for entry in payloads:
        pname = f"payload_{entry['name']}"
        parent = str(entry["parent_link"])
        mass = float(entry["mass_kg"])
        com = [float(x) for x in entry.get("com_m", [0.0, 0.0, 0.0])]
        iner = [float(x) for x in entry.get("inertia_kg_m2", [1e-6, 1e-6, 1e-6, 0.0, 0.0, 0.0])]
        # Guard positive-definite minimal inertia if user supplied only mass + COM
        if max(abs(x) for x in iner[:3]) < 1e-9:
            iso = max(1e-6, 0.001 * mass)
            iner = [iso, iso, iso, 0.0, 0.0, 0.0]
        link = ET.SubElement(root, "link", {"name": pname})
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "origin", {"xyz": _fmt_vec(com, 6), "rpy": "0 0 0"})
        ET.SubElement(inertial, "mass", {"value": f"{mass:.6f}"})
        ixx, iyy, izz, ixy, ixz, iyz = iner
        ET.SubElement(inertial, "inertia", {
            "ixx": f"{ixx:.9f}", "iyy": f"{iyy:.9f}", "izz": f"{izz:.9f}",
            "ixy": f"{ixy:.9f}", "ixz": f"{ixz:.9f}", "iyz": f"{iyz:.9f}",
        })
        j = ET.SubElement(root, "joint", {"name": f"{pname}_joint", "type": "fixed"})
        ET.SubElement(j, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(j, "parent", {"link": parent})
        ET.SubElement(j, "child", {"link": pname})


def _apply_mjcf_payloads(root: ET.Element, payloads: list[dict]) -> None:
    """Attach active non-zero payloads from config/payloads.yaml as child bodies in MJCF (idempotent)."""
    for b in root.iter("body"):
        for ch in list(b.findall("body")):
            if ch.get("name", "").startswith("payload_"):
                b.remove(ch)
    if not payloads:
        return
    body_by_name = {b.get("name"): b for b in root.iter("body")}
    for entry in payloads:
        parent = str(entry["parent_link"])
        if parent not in body_by_name:
            continue
        pname = f"payload_{entry['name']}"
        mass = float(entry["mass_kg"])
        com = [float(x) for x in entry.get("com_m", [0.0, 0.0, 0.0])]
        iner = [float(x) for x in entry.get("inertia_kg_m2", [1e-6, 1e-6, 1e-6, 0.0, 0.0, 0.0])]
        if max(abs(x) for x in iner[:3]) < 1e-9:
            iso = max(1e-6, 0.001 * mass)
            iner = [iso, iso, iso, 0.0, 0.0, 0.0]
        pb = ET.SubElement(body_by_name[parent], "body", {"name": pname, "pos": "0 0 0"})
        ET.SubElement(pb, "inertial", {
            "pos": _fmt_vec(com, 6),
            "mass": f"{mass:.6f}",
            "fullinertia": " ".join(f"{v:.9f}" for v in iner),
        })


def _deg_to_rad_bounds(jname: str) -> tuple[float, float]:
    lo_d, hi_d = HUMAN_COLLISION_LIMITS_DEG[jname]
    # Keep full precision (matching math.radians(deg) in coupled_limits.*.lower/step) so
    # URDF/MJCF/YAML endpoints pass both CoupledLimits.validate() and JointPositionTargets.apply()
    # without ~1e-7 rad rounding drift.
    lo = 0.0 if lo_d == 0.0 else math.radians(lo_d)
    hi = 0.0 if hi_d == 0.0 else math.radians(hi_d)
    assert lo <= 0.0 <= hi and lo < hi, f"Invalid range for {jname}: [{lo}, {hi}]"
    return lo, hi


def _target_limit(jname: str) -> tuple[float, float] | None:
    if jname in HUMAN_COLLISION_LIMITS_DEG:
        return _deg_to_rad_bounds(jname)
    if jname in FLANGE_LIMITS_RAD:
        return FLANGE_LIMITS_RAD[jname]
    return None


def _localize_urdf_mesh_uri(uri: str) -> str:
    for old in (
        "package://robot_description/models/full_body_robot/meshes/visual/native/",
        "package://robot_description/models/full_body_robot/mujoco/visual/native/",
    ):
        uri = uri.replace(old, "package://robot_description/models/robot2/meshes/visual/native/")
    uri = uri.replace(
        "package://robot_description/models/full_body_robot/mujoco/visual_split/",
        "package://robot_description/models/robot2/meshes/visual_split/",
    )
    return uri


def _localize_mjcf_mesh_file(path: str) -> str:
    path = path.replace("../full_body_robot/mujoco/visual/native/", "meshes/visual/native/")
    path = path.replace("../full_body_robot/mujoco/visual_split/", "meshes/visual_split/")
    path = path.replace("../full_body_robot/mujoco/collision/self/", "meshes/collision/self/")
    return path


def _apply_urdf_inertials(root: ET.Element) -> None:
    for link in root.findall("link"):
        lname = link.get("name", "")
        if lname not in INERTIAL_OVERRIDES:
            continue
        mass, com, iner = INERTIAL_OVERRIDES[lname]
        inertial = link.find("inertial")
        if inertial is None:
            inertial = ET.SubElement(link, "inertial")
        origin = inertial.find("origin")
        if origin is None:
            origin = ET.SubElement(inertial, "origin")
        origin.set("xyz", f"{com[0]:.6f} {com[1]:.6f} {com[2]:.6f}")
        origin.set("rpy", "0 0 0")
        mass_el = inertial.find("mass")
        if mass_el is None:
            mass_el = ET.SubElement(inertial, "mass")
        mass_el.set("value", f"{mass:.6f}")
        inertia_el = inertial.find("inertia")
        if inertia_el is None:
            inertia_el = ET.SubElement(inertial, "inertia")
        ixx, iyy, izz, ixy, ixz, iyz = iner
        inertia_el.set("ixx", f"{ixx:.9f}")
        inertia_el.set("iyy", f"{iyy:.9f}")
        inertia_el.set("izz", f"{izz:.9f}")
        inertia_el.set("ixy", f"{ixy:.9f}")
        inertia_el.set("ixz", f"{ixz:.9f}")
        inertia_el.set("iyz", f"{iyz:.9f}")


def _replace_urdf_collisions_with_lowpoly(root: ET.Element) -> None:
    """Replace heavy visual STL collisions in robot2.urdf with lightweight meshes/collision/self/c_*.STL."""
    self_col_dir = MODEL_DIR / "meshes/collision/self"
    for link in root.findall("link"):
        lname = link.get("name", "")
        lowpoly = self_col_dir / f"c_{lname}.STL"
        if lowpoly.is_file():
            for col in list(link.findall("collision")):
                link.remove(col)
            col = ET.SubElement(link, "collision", {"name": f"{lname}_collision"})
            ET.SubElement(col, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
            geom = ET.SubElement(col, "geometry")
            ET.SubElement(geom, "mesh", {
                "filename": f"package://robot_description/models/robot2/meshes/collision/self/c_{lname}.STL"
            })
        elif lname == "neck_base_link":
            for col in list(link.findall("collision")):
                link.remove(col)
            col = ET.SubElement(link, "collision", {"name": "neck_base_col"})
            ET.SubElement(col, "origin", {"xyz": "0.015 0.0 -0.080", "rpy": "0 0 0"})
            geom = ET.SubElement(col, "geometry")
            ET.SubElement(geom, "box", {"size": "0.095 0.115 0.165"})


def sync_urdfs(joint_specs: dict[str, dict[str, float]], payloads: list[dict]) -> dict[str, tuple[list[float], list[float]]]:
    site_poses: dict[str, tuple[list[float], list[float]]] = {}
    for rel in ("urdf/robot2.urdf", "urdf/robot2.standalone.urdf"):
        path = MODEL_DIR / rel
        root = ET.parse(path).getroot()
        for mesh in root.iter("mesh"):
            mesh.set("filename", _localize_urdf_mesh_uri(mesh.get("filename", "")))
        for j in root.findall("joint"):
            jname = j.get("name", "")
            lim = j.find("limit")
            bounds = _target_limit(jname)
            if lim is not None and bounds is not None:
                lo, hi = bounds
                lim.set("lower", f"{lo:.17g}")
                lim.set("upper", f"{hi:.17g}")
            if jname in joint_specs:
                js = joint_specs[jname]
                if lim is not None:
                    lim.set("effort", f"{js['effort']:g}")
                    lim.set("velocity", f"{js['velocity']:g}")
                dyn = j.find("dynamics")
                if dyn is None:
                    dyn = ET.SubElement(j, "dynamics")
                dyn.set("damping", f"{js['damping']:g}")
                dyn.set("friction", f"{js['friction']:g}")
        _apply_urdf_inertials(root)
        if rel == "urdf/robot2.urdf":
            _replace_urdf_collisions_with_lowpoly(root)
            site_poses = _ensure_urdf_semantic_frames(root)
        _apply_urdf_payloads(root, payloads)
        _indent(root)
        path.write_text('<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")
        print(f"Synced {path.relative_to(PKG_ROOT)}")

    return site_poses


def sync_coupled_limits() -> dict:
    from collections import deque

    path = MODEL_DIR / "config/coupled_limits.yaml"
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    for jname in list(doc["joint_limits"]):
        if jname in HUMAN_COLLISION_LIMITS_DEG:
            lo, hi = _deg_to_rad_bounds(jname)
            doc["joint_limits"][jname] = [lo, hi]
    # Validate every 2D coupled bitmap aligns with joint_limits and is 4-connected to (0, 0) without islands
    for gname, gspec in doc["coupled_limits"].items():
        j0, j1 = gspec["joints"]
        l0, l1 = float(gspec["lower"][0]), float(gspec["lower"][1])
        step = float(gspec["step"])
        rows = gspec["valid_rows"]
        h, w = len(rows), len(rows[0])
        u0, u1 = l0 + (h - 1) * step, l1 + (w - 1) * step
        jl0_lo, jl0_hi = [float(x) for x in doc["joint_limits"][j0]]
        jl1_lo, jl1_hi = [float(x) for x in doc["joint_limits"][j1]]
        assert abs(l0 - jl0_lo) < 1e-4 and abs(u0 - jl0_hi) < 1e-4, (gname, j0, (l0, u0), (jl0_lo, jl0_hi))
        assert abs(l1 - jl1_lo) < 1e-4 and abs(u1 - jl1_hi) < 1e-4, (gname, j1, (l1, u1), (jl1_lo, jl1_hi))
        r0 = int(round((0.0 - l0) / step))
        c0 = int(round((0.0 - l1) / step))
        assert 0 <= r0 < h and 0 <= c0 < w and rows[r0][c0] == "1", (gname, r0, c0)
        seen = {(r0, c0)}
        q = deque([(r0, c0)])
        while q:
            r, c = q.popleft()
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                nr, nc = r + dr, c + dc
                if 0 <= nr < h and 0 <= nc < w and rows[nr][nc] == "1" and (nr, nc) not in seen:
                    seen.add((nr, nc))
                    q.append((nr, nc))
        total_ones = sum(row.count("1") for row in rows)
        assert len(seen) == total_ones, f"{gname} has disconnected islands ({len(seen)} connected vs {total_ones} total)"
    path.write_text(yaml.safe_dump(doc, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"Synced {path.relative_to(PKG_ROOT)}")
    return doc


def _ensure_self_collision_assets_and_geoms(root: ET.Element, sc_template_root: ET.Element) -> None:
    """Ensure self_collision default class, 38 sc_* meshes + head_col geom exist."""
    default = root.find("default")
    assert default is not None
    if default.find("default[@class='self_collision']") is None:
        sc_def = ET.SubElement(default, "default", {"class": "self_collision"})
        ET.SubElement(sc_def, "geom", {
            "type": "mesh",
            "contype": "2",
            "conaffinity": "2",
            "group": "3",
            "rgba": "0.25 0.65 0.85 0",
            "density": "0",
            "friction": "0.9 0.01 0.001",
            "solref": "0.02 1",
            "solimp": "0.85 0.95 0.001",
        })

    asset = root.find("asset")
    assert asset is not None
    existing_meshes = {m.get("name") for m in asset.findall("mesh")}
    tpl_asset = sc_template_root.find("asset")
    assert tpl_asset is not None
    for m in tpl_asset.findall("mesh"):
        mname = m.get("name", "")
        if mname.startswith("sc_") and mname not in existing_meshes:
            asset.append(copy.deepcopy(m))
            existing_meshes.add(mname)

    # Map body name -> self_collision geom from torque template
    sc_geom_by_body: dict[str, ET.Element] = {}
    for body in sc_template_root.iter("body"):
        bname = body.get("name", "")
        for g in body.findall("geom"):
            if g.get("class") == "self_collision":
                sc_geom_by_body[bname] = copy.deepcopy(g)
                break

    for body in root.iter("body"):
        bname = body.get("name", "")
        has_sc = any(g.get("class") == "self_collision" for g in body.findall("geom"))
        if not has_sc and bname in sc_geom_by_body:
            body.append(copy.deepcopy(sc_geom_by_body[bname]))
        # Deduplicate head_col self-collision geom on neck_head_link (keep single canonical head_self_col)
        if bname == "neck_head_link":
            has_head_sc = any(g.get("name") == "head_self_col" for g in body.findall("geom"))
            for g in list(body.findall("geom")):
                if g.get("name") == "head_collision_0" and has_head_sc:
                    body.remove(g)
            if not any(g.get("mesh") == "head_col" and g.get("class") == "self_collision" for g in body.findall("geom")):
                ET.SubElement(body, "geom", {
                    "name": "head_self_col",
                    "class": "self_collision",
                    "mesh": "head_col",
                    "pos": "0 0 0",
                    "quat": "1 0 0 0",
                })
        # Ensure neck_base_col self-collision box on neck_base_link
        if bname == "neck_base_link":
            for g in list(body.findall("geom")):
                if g.get("name") == "neck_base_col":
                    body.remove(g)
            ET.SubElement(body, "geom", {
                "name": "neck_base_col",
                "class": "self_collision",
                "type": "box",
                "pos": "0.015 0.0 -0.080",
                "size": "0.0475 0.0575 0.0825",
            })

    # Sync <contact><exclude .../> pairs so adjacent-through-dummy bodies never false-collide
    tpl_contact = sc_template_root.find("contact")
    if tpl_contact is not None:
        old_contact = root.find("contact")
        if old_contact is not None:
            root.remove(old_contact)
        new_contact = copy.deepcopy(tpl_contact)
        existing_pairs = {
            tuple(sorted((el.get("body1", ""), el.get("body2", ""))))
            for el in new_contact.findall("exclude")
        }
        # neck_base_link is rigidly attached to waist_roll; mirror waist_roll's adjacent excludes
        for b1, b2 in (
            ("neck_base_link", "waist_roll"),
            ("neck_base_link", "neck_head_link"),
            ("neck_base_link", "left_scapula_yaw"),
            ("neck_base_link", "left_scapula_roll"),
            ("neck_base_link", "right_scapula_yaw"),
            ("neck_base_link", "right_scapula_roll"),
        ):
            key = tuple(sorted((b1, b2)))
            if key not in existing_pairs:
                ET.SubElement(new_contact, "exclude", {"body1": b1, "body2": b2})
                existing_pairs.add(key)
        # Insert before <tendon> (or <equality>)
        anchor = root.find("tendon") or root.find("equality")
        if anchor is not None:
            root.insert(list(root).index(anchor), new_contact)
        else:
            root.append(new_contact)


def _ensure_environment_and_cameras(root: ET.Element, *, floor_contact: bool, floating: bool) -> None:
    """Add skybox, checkered floor texture/plane, and named cameras (idempotent)."""
    asset = root.find("asset")
    assert asset is not None
    # Remove any previously managed skybox/grid textures & materials before reinserting cleanly
    for tag, names in (
        ("texture", {"skybox", "grid_tex"}),
        ("material", {"grid_mat"}),
    ):
        for el in list(asset.findall(tag)):
            if el.get("name") in names:
                asset.remove(el)
    asset.insert(0, ET.Element("material", {
        "name": "grid_mat",
        "texture": "grid_tex",
        "texrepeat": "8 8",
        "texuniform": "true",
        "reflectance": "0.15",
    }))
    asset.insert(0, ET.Element("texture", {
        "name": "grid_tex",
        "type": "2d",
        "builtin": "checker",
        "rgb1": "0.18 0.21 0.25",
        "rgb2": "0.24 0.28 0.33",
        "width": "512",
        "height": "512",
        "mark": "edge",
        "markrgb": "0.38 0.44 0.52",
    }))
    asset.insert(0, ET.Element("texture", {
        "name": "skybox",
        "type": "skybox",
        "builtin": "gradient",
        "rgb1": "0.16 0.20 0.26",
        "rgb2": "0.06 0.08 0.11",
        "width": "512",
        "height": "512",
    }))

    worldbody = root.find("worldbody")
    assert worldbody is not None
    # Remove previously managed floor/cameras in worldbody
    for el in list(worldbody.findall("geom")):
        if el.get("name") == "floor":
            worldbody.remove(el)
    for el in list(worldbody.findall("camera")):
        worldbody.remove(el)

    floor_attrs = {
        "name": "floor",
        "type": "plane",
        "pos": "0 0 0",
        "size": "6 6 0.05",
        "material": "grid_mat",
        "contype": "1" if floor_contact else "0",
        "conaffinity": "1" if floor_contact else "0",
        "friction": "1.0 0.005 0.0001",
        "solref": "0.015 1",
        "solimp": "0.9 0.95 0.001",
    }
    worldbody.insert(0, ET.Element("geom", floor_attrs))

    cameras = [
        {"name": "front", "pos": "2.45 0.0 0.92", "xyaxes": "0 1 0 -0.05 0 1"},
        {"name": "side", "pos": "0.08 -2.45 0.92", "xyaxes": "1 0 0 0 0.05 1"},
        {"name": "back", "pos": "-2.35 0.0 0.92", "xyaxes": "0 -1 0 0.05 0 1"},
        {"name": "top", "pos": "0.08 0.0 2.60", "xyaxes": "0 1 0 -1 0 0"},
        {"name": "head", "pos": "0.85 -0.25 1.52", "xyaxes": "0.28 0.96 0 -0.05 0.01 1"},
        {"name": "hips", "pos": "0.85 -0.55 0.98", "xyaxes": "0.54 0.84 0 -0.04 0.03 1"},
    ]
    for cam in reversed(cameras):
        worldbody.insert(1, ET.Element("camera", cam))

    # Add trackcom camera on root body for floating scene (Base_link when floating, waist_roll when fixed)
    for b in worldbody.iter("body"):
        if b.get("name") in ("waist_roll", "Base_link"):
            for el in list(b.findall("camera")):
                if el.get("name") == "track":
                    b.remove(el)
    root_body_name = "Base_link" if floating else "waist_roll"
    root_body = worldbody.find(f"body[@name='{root_body_name}']")
    assert root_body is not None, f"Missing root body {root_body_name}"
    if floating:
        ET.SubElement(root_body, "camera", {
            "name": "track",
            "mode": "trackcom",
            "pos": "1.8 -1.2 0.3",
            "xyaxes": "0.55 0.83 0 -0.15 0.10 0.98",
        })


def _ensure_sites_and_sensors(
    root: ET.Element,
    *,
    floating: bool,
    site_poses: dict[str, tuple[list[float], list[float]]] | None = None,
) -> None:
    """Attach IMU, hand TCP, head camera & foot sole sites and populate rich <sensor> block (idempotent)."""
    body_by_name = {b.get("name"): b for b in root.iter("body")}
    poses = site_poses or {}

    def upsert_site(bname: str, attrs: dict[str, str]) -> None:
        b = body_by_name[bname]
        sname = attrs["name"]
        for s in list(b.findall("site")):
            if s.get("name") == sname:
                b.remove(s)
        ET.SubElement(b, "site", attrs)

    torso_pos, torso_quat = poses.get("torso_imu_link", ([0.0, 0.10, 0.0], [1.0, 0.0, 0.0, 0.0]))
    upsert_site("waist_roll", {
        "name": "torso_imu_site",
        "pos": _fmt_vec(torso_pos, 6),
        "quat": _fmt_vec(torso_quat, 6),
        "size": "0.008",
        "rgba": "0.2 0.8 1.0 0.6",
        "group": "2",
    })
    pelvis_pos, pelvis_quat = poses.get("pelvis_imu_link", ([0.04, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]))
    upsert_site("Base_link", {
        "name": "pelvis_imu_site",
        "pos": _fmt_vec(pelvis_pos, 6),
        "quat": _fmt_vec(pelvis_quat, 6),
        "size": "0.008",
        "rgba": "0.2 1.0 0.5 0.6",
        "group": "2",
    })
    for bname, key, sname in (
        ("left_wrist_roll", "left_hand_tcp", "left_hand_tcp_site"),
        ("right_wrist_roll", "right_hand_tcp", "right_hand_tcp_site"),
        ("neck_head_link", "head_camera_link", "head_camera_site"),
    ):
        if bname in body_by_name and key in poses:
            sp, sq = poses[key]
            upsert_site(bname, {
                "name": sname,
                "pos": _fmt_vec(sp, 6),
                "quat": _fmt_vec(sq, 6),
                "size": "0.008",
                "rgba": "1.0 0.85 0.2 0.6",
                "group": "2",
            })

    for foot_body, fp in FOOT_SOLE_PARAMS.items():
        b = body_by_name[foot_body]
        # Clean previous sole geom/site
        for g in list(b.findall("geom")):
            if g.get("name") == fp["geom"]:
                b.remove(g)
        if floating:
            ET.SubElement(b, "geom", {
                "name": fp["geom"],
                "type": "box",
                "pos": fp["pos"],
                "size": fp["size"],
                "quat": fp["quat"],
                "contype": "1",
                "conaffinity": "1",
                "group": "3",
                "rgba": "0.9 0.5 0.2 0.35",
                "density": "0",
                "friction": "1.0 0.005 0.0001",
                "solref": "0.015 1",
                "solimp": "0.9 0.95 0.001",
            })
        upsert_site(foot_body, {
            "name": fp["site"],
            "type": "box",
            "pos": fp["pos"],
            "size": fp["touch_size"],
            "quat": fp["quat"],
            "rgba": "1.0 0.6 0.2 0.25",
            "group": "2",
        })

    # Rebuild <sensor> block cleanly
    old_sensor = root.find("sensor")
    if old_sensor is not None:
        root.remove(old_sensor)
    sensor = ET.Element("sensor")
    root_body_name = "Base_link" if floating else "waist_roll"
    # Whole-body COM & linear velocity
    ET.SubElement(sensor, "subtreecom", {"name": "whole_body_com", "body": root_body_name})
    ET.SubElement(sensor, "subtreelinvel", {"name": "whole_body_linvel", "body": root_body_name})
    # Torso & pelvis IMUs
    ET.SubElement(sensor, "gyro", {"name": "torso_gyro", "site": "torso_imu_site"})
    ET.SubElement(sensor, "accelerometer", {"name": "torso_acc", "site": "torso_imu_site"})
    ET.SubElement(sensor, "framequat", {"name": "torso_quat", "objtype": "site", "objname": "torso_imu_site"})
    ET.SubElement(sensor, "gyro", {"name": "pelvis_gyro", "site": "pelvis_imu_site"})
    ET.SubElement(sensor, "accelerometer", {"name": "pelvis_acc", "site": "pelvis_imu_site"})
    ET.SubElement(sensor, "framequat", {"name": "pelvis_quat", "objtype": "site", "objname": "pelvis_imu_site"})
    if floating:
        ET.SubElement(sensor, "framepos", {"name": "root_pos", "objtype": "body", "objname": root_body_name})
        ET.SubElement(sensor, "framelinvel", {"name": "root_linvel", "objtype": "body", "objname": root_body_name})
        ET.SubElement(sensor, "frameangvel", {"name": "root_angvel", "objtype": "body", "objname": root_body_name})
    # Feet position & ground contact force sensors
    ET.SubElement(sensor, "framepos", {"name": "left_foot_pos", "objtype": "site", "objname": "left_foot_sole_site"})
    ET.SubElement(sensor, "framepos", {"name": "right_foot_pos", "objtype": "site", "objname": "right_foot_sole_site"})
    ET.SubElement(sensor, "touch", {"name": "left_foot_touch", "site": "left_foot_sole_site"})
    ET.SubElement(sensor, "touch", {"name": "right_foot_touch", "site": "right_foot_sole_site"})
    # Load-bearing actuator torque monitors
    for mname in (
        "motor_01", "motor_02", "motor_03", "motor_04", "motor_05",
        "motor_24", "motor_27", "motor_29", "motor_31", "motor_34", "motor_36",
    ):
        ET.SubElement(sensor, "actuatorfrc", {"name": f"{mname}_frc", "actuator": mname})

    # Insert <sensor> right before <keyframe> (or at end)
    keyframe = root.find("keyframe")
    if keyframe is not None:
        idx = list(root).index(keyframe)
        root.insert(idx, sensor)
    else:
        root.append(sensor)


def _load_standing_pose_deg() -> dict[str, float]:
    """Load canonical standard starting pose (config/standing.json) in degrees."""
    path = MODEL_DIR / "config/standing.json"
    if not path.is_file():
        return {}
    doc = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(doc, dict):
        return {}
    return {k: math.degrees(float(v)) for k, v in doc.items() if float(v) != 0.0}


def _floating_standing_pose_deg() -> dict[str, float]:
    """Floating-base balanced stance adding upright balance trim on top of standing.json leg alignment."""
    merged = _load_standing_pose_deg()
    for jname, delta_deg in STANDING_POSE_DEG.items():
        merged[jname] = merged.get(jname, 0.0) + delta_deg
    return merged


def _populate_keyframes(xml_path: Path, *, torque_mode: bool, floating: bool) -> None:
    """Solve exact Neutral and balanced Standing keyframes using MuJoCo + JointPositionTargets."""
    import mujoco
    import numpy as np
    from scipy.spatial.transform import Rotation
    from robot_transmission.mujoco_positions import JointPositionTargets

    root = ET.parse(xml_path).getroot()
    pos_xml = MODEL_DIR / "mujoco/robot2.xml"
    pos_cfg = json.loads(
        ET.parse(pos_xml).getroot().find(".//custom/text[@name='robot_sim_joint_position']").get("data")
    )
    m_pos = mujoco.MjModel.from_xml_path(str(pos_xml))
    d_pos = mujoco.MjData(m_pos)
    jpt = JointPositionTargets(m_pos, pos_cfg)

    def solve_fixed_pose(deg_map: dict[str, float]) -> tuple[np.ndarray, np.ndarray]:
        pos = [math.radians(deg_map.get(j, 0.0)) for j in jpt.joints]
        jpt.set_configuration(d_pos, pos)
        mujoco.mj_forward(m_pos, d_pos)
        return d_pos.qpos.copy(), d_pos.ctrl.copy()

    q_neutral, c_neutral = solve_fixed_pose({})
    stand_deg = _floating_standing_pose_deg() if floating else _load_standing_pose_deg()
    q_stand, c_stand = solve_fixed_pose(stand_deg)

    def fmt(arr: np.ndarray) -> str:
        return " ".join(f"{float(x):.6f}" for x in arr)

    keyframe = root.find("keyframe")
    if keyframe is None:
        keyframe = ET.SubElement(root, "keyframe")
    keyframe.clear()

    if not floating:
        k_n = ET.SubElement(keyframe, "key", {"name": "Neutral", "qpos": fmt(q_neutral)})
        k_s = ET.SubElement(keyframe, "key", {"name": "Standing", "qpos": fmt(q_stand)})
        if not torque_mode:
            k_n.set("ctrl", fmt(c_neutral))
            k_s.set("ctrl", fmt(c_stand))
    else:
        # Compute exact root_freejoint [x, y, z, qw, qx, qy, qz] on Base_link so feet rest flat on Z = 0.
        # Map scalar joint positions & actuator controls by NAME (pelvis-rooted joint order differs from chest-rooted).
        m_fl = mujoco.MjModel.from_xml_path(str(xml_path))
        d_fl = mujoco.MjData(m_fl)
        root_pos0 = m_fl.qpos0[:3].copy()
        root_quat0 = m_fl.qpos0[3:7].copy()

        def map_joints_by_name(q_pos: np.ndarray) -> np.ndarray:
            q_full = m_fl.qpos0.copy()
            q_full[:3] = root_pos0
            q_full[3:7] = root_quat0
            for jid_fl in range(m_fl.njnt):
                if m_fl.jnt_type[jid_fl] == mujoco.mjtJoint.mjJNT_FREE:
                    continue
                jname = mujoco.mj_id2name(m_fl, mujoco.mjtObj.mjOBJ_JOINT, jid_fl)
                jid_pos = mujoco.mj_name2id(m_pos, mujoco.mjtObj.mjOBJ_JOINT, jname)
                if jid_pos < 0:
                    raise RuntimeError(f"Joint {jname} not found in fixed model")
                q_full[m_fl.jnt_qposadr[jid_fl]] = q_pos[m_pos.jnt_qposadr[jid_pos]]
            return q_full

        def map_ctrl_by_name(c_pos: np.ndarray) -> np.ndarray:
            c_out = np.zeros(m_fl.nu, dtype=float)
            for aid_fl in range(m_fl.nu):
                aname = mujoco.mj_id2name(m_fl, mujoco.mjtObj.mjOBJ_ACTUATOR, aid_fl)
                aid_pos = mujoco.mj_name2id(m_pos, mujoco.mjtObj.mjOBJ_ACTUATOR, aname)
                if aid_pos < 0:
                    raise RuntimeError(f"Actuator {aname} not found in fixed model")
                c_out[aid_fl] = c_pos[aid_pos]
            return c_out

        def align_floating_pose(q_pos: np.ndarray) -> np.ndarray:
            q_full = map_joints_by_name(q_pos)
            d_fl.qpos[:] = q_full
            mujoco.mj_forward(m_fl, d_fl)
            # Align dual feet flat to horizontal floor using left/right sole box X-forward vectors
            g_l = mujoco.mj_name2id(m_fl, mujoco.mjtObj.mjOBJ_GEOM, "left_foot_sole")
            g_r = mujoco.mj_name2id(m_fl, mujoco.mjtObj.mjOBJ_GEOM, "right_foot_sole")
            fwd_l = d_fl.geom_xmat[g_l].reshape(3, 3)[:, 0]
            fwd_r = d_fl.geom_xmat[g_r].reshape(3, 3)[:, 0]
            fwd = 0.5 * (fwd_l + fwd_r)
            pitch_corr = math.atan2(fwd[2], fwd[0])
            R_corr = Rotation.from_euler("y", pitch_corr).as_matrix()
            R_root0 = Rotation.from_quat([root_quat0[1], root_quat0[2], root_quat0[3], root_quat0[0]]).as_matrix()
            q_xyzw = Rotation.from_matrix(R_corr @ R_root0).as_quat()
            q_wxyz = np.array([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]])
            q_full[3:7] = q_wxyz
            d_fl.qpos[:] = q_full
            mujoco.mj_forward(m_fl, d_fl)
            # Lift/lower root Z so lowest corner of either foot sole sits flush at Z = 0.0005 m
            z_min = 1e9
            for gid in (g_l, g_r):
                R = d_fl.geom_xmat[gid].reshape(3, 3)
                p = d_fl.geom_xpos[gid]
                hs = m_fl.geom_size[gid]
                for sx in (-1.0, 1.0):
                    for sy in (-1.0, 1.0):
                        for sz in (-1.0, 1.0):
                            corner = p + R @ np.array([sx * hs[0], sy * hs[1], sz * hs[2]])
                            z_min = min(z_min, float(corner[2]))
            q_full[2] += (0.0005 - z_min)
            return q_full

        qf_stand = align_floating_pose(q_stand)
        qf_neutral = align_floating_pose(q_neutral)
        cf_stand = map_ctrl_by_name(c_stand)
        cf_neutral = map_ctrl_by_name(c_neutral)
        # Put Standing first so loading keyframe 0 starts in balanced stance
        k_s = ET.SubElement(keyframe, "key", {"name": "Standing", "qpos": fmt(qf_stand)})
        k_n = ET.SubElement(keyframe, "key", {"name": "Neutral", "qpos": fmt(qf_neutral)})
        if not torque_mode:
            k_s.set("ctrl", fmt(cf_stand))
            k_n.set("ctrl", fmt(cf_neutral))

    _indent(root)
    xml_path.write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")


def sync_mjcfs(
    coupled_doc: dict,
    joint_specs: dict[str, dict[str, float]],
    payloads: list[dict],
    site_poses: dict[str, tuple[list[float], list[float]]],
) -> None:
    joint_limits = coupled_doc["joint_limits"]
    neck_doc = yaml.safe_load((MODEL_DIR / "config/neck.yaml").read_text(encoding="utf-8"))["neck"]
    coupled_groups = {**coupled_doc["coupled_limits"], **neck_doc.get("coupled_limits", {})}
    torque_limits = _load_motor_torque_limits()
    mtype_by_id = _load_motor_type_by_id()
    mtype_by_joint = {jname: mtype_by_id[mname] for jname, mname in ACTUATOR_ID_BY_JOINT.items()}
    neck_effort = joint_specs["neck_yaw"]["effort"]
    torque_tpl_root = ET.parse(MODEL_DIR / "mujoco/robot2.torque.xml").getroot()

    for rel, torque_mode in (("mujoco/robot2.xml", False), ("mujoco/robot2.torque.xml", True)):
        path = MODEL_DIR / rel
        root = ET.parse(path).getroot()

        # 1. Localize mesh paths
        asset = root.find("asset")
        assert asset is not None
        for mesh in asset.findall("mesh"):
            mesh.set("file", _localize_mjcf_mesh_file(mesh.get("file", "")))

        # 2. Fix neck_base_link & neck_head_link inertials and attach active payloads
        for body in root.iter("body"):
            bname = body.get("name", "")
            if bname in INERTIAL_OVERRIDES:
                mass, com, iner = INERTIAL_OVERRIDES[bname]
                el = body.find("inertial")
                if el is None:
                    el = ET.SubElement(body, "inertial")
                el.set("pos", f"{com[0]:.6f} {com[1]:.6f} {com[2]:.6f}")
                el.set("mass", f"{mass:.6f}")
                el.set("fullinertia", " ".join(f"{v:.9f}" for v in iner))
                el.attrib.pop("diaginertia", None)
        _apply_mjcf_payloads(root, payloads)

        # 3. Enforce human + collision-free limits on all 40 joints and 10 flange joints;
        #    on torque_mode, also enforce per-motor-class damping, frictionloss, and armature.
        for j in root.iter("joint"):
            jname = j.get("name", "")
            bounds = _target_limit(jname)
            if bounds is not None and "range" in j.attrib:
                lo, hi = bounds
                j.set("range", f"{lo:.17g} {hi:.17g}")
            if torque_mode:
                if jname in mtype_by_joint:
                    damp, fric, arm = JOINT_DYNAMICS_BY_MOTOR_TYPE[mtype_by_joint[jname]]
                    j.set("damping", f"{damp:g}")
                    j.set("frictionloss", f"{fric:g}")
                    j.set("armature", f"{arm:g}")
                elif jname in ("neck_yaw", "neck_pitch", "neck_roll"):
                    damp, fric, arm = JOINT_DYNAMICS_BY_MOTOR_TYPE["hls3640m"]
                    j.set("damping", f"{damp:g}")
                    j.set("frictionloss", f"{fric:g}")
                    j.set("armature", f"{arm:g}")

        # 4. Rename all 37 body actuators to motor_01..motor_37, update ctrlranges,
        #    and set real peak torque forcerange & realistic gains on robot2.xml (plus neck on both)
        actuator = root.find("actuator")
        assert actuator is not None
        for act in actuator:
            jname = act.get("joint", "")
            if jname in ACTUATOR_ID_BY_JOINT:
                act.set("name", ACTUATOR_ID_BY_JOINT[jname])
            aname = act.get("name", "")
            bounds = _target_limit(jname)
            if act.tag == "position" and aname in ("neck_yaw", "neck_pitch", "neck_roll"):
                if bounds is not None:
                    lo, hi = bounds
                    act.set("ctrlrange", f"{lo:.17g} {hi:.17g}")
                act.set("forcelimited", "true")
                act.set("forcerange", f"{-neck_effort:g} {neck_effort:g}")
            elif not torque_mode and act.tag == "position":
                if bounds is not None and "ctrlrange" in act.attrib:
                    lo, hi = bounds
                    act.set("ctrlrange", f"{lo:.17g} {hi:.17g}")
                if aname in torque_limits:
                    tlim = torque_limits[aname]
                    kp, kv = SERVO_GAINS_BY_TORQUE[tlim]
                    act.set("kp", f"{kp:g}")
                    act.set("kv", f"{kv:g}")
                    act.set("forcelimited", "true")
                    act.set("forcerange", f"{-tlim:g} {tlim:g}")

        # 5. Update robot_sim_joint_position custom metadata (flanges + joint_limits + coupled_limits)
        custom = root.find("custom")
        if custom is not None:
            for text_el in custom.findall("text"):
                if text_el.get("name") == "robot_sim_joint_position":
                    cfg = json.loads(text_el.get("data", "{}"))
                    cfg["model"] = "robot2"
                    cfg["flanges"] = dict(FLANGE_TENDON_BY_MOTOR_ID)
                    for jname, bounds in joint_limits.items():
                        if jname in cfg.get("joint_limits", {}):
                            cfg["joint_limits"][jname] = [float(bounds[0]), float(bounds[1])]
                    for jname in ("neck_yaw", "neck_pitch", "neck_roll"):
                        if jname in cfg.get("joint_limits", {}):
                            lo, hi = _deg_to_rad_bounds(jname)
                            cfg["joint_limits"][jname] = [lo, hi]
                    cfg["coupled_limits"] = coupled_groups
                    text_el.set("data", json.dumps(cfg, separators=(",", ":")))

        # 6. Upgrade environment, self-collision (incl. head), cameras, sites, and sensors
        _ensure_self_collision_assets_and_geoms(root, torque_tpl_root)
        _ensure_environment_and_cameras(root, floor_contact=False, floating=False)
        _ensure_sites_and_sensors(root, floating=False, site_poses=site_poses)

        _indent(root)
        path.write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")

    # Populate real solved keyframes on fixed-base models (requires mujoco)
    try:
        _populate_keyframes(MODEL_DIR / "mujoco/robot2.xml", torque_mode=False, floating=False)
        _populate_keyframes(MODEL_DIR / "mujoco/robot2.torque.xml", torque_mode=True, floating=False)
        print("Synced models/robot2/mujoco/robot2.xml (with collision, sensors, cameras, keyframes)")
        print("Synced models/robot2/mujoco/robot2.torque.xml (with head collision, sensors, cameras, keyframes)")
    except ImportError:
        print("Synced models/robot2/mujoco/robot2.xml & robot2.torque.xml (skipped MuJoCo keyframe solve: no mujoco)")


def _parse_vec(s: str | None, default: tuple[float, ...]) -> list[float]:
    if not s:
        return list(default)
    return [float(x) for x in s.split()]


def _quat_wxyz_to_R(q: list[float]):
    import numpy as np
    from scipy.spatial.transform import Rotation
    return Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()


def _R_to_quat_wxyz(R):
    import numpy as np
    from scipy.spatial.transform import Rotation
    q = Rotation.from_matrix(R).as_quat()
    if q[3] < 0:
        q = -q
    return np.array([q[3], q[0], q[1], q[2]], dtype=float)


def _fmt_vec(arr, prec: int = 9) -> str:
    return " ".join(f"{(0.0 if abs(float(x)) < 1e-13 else float(x)):.{prec}g}" for x in arr)


def _reroot_mjcf_to_pelvis(root: ET.Element) -> tuple[list[float], list[float]]:
    """Invert the 5-link spine waist_roll -> ... -> Base_link so Base_link (pelvis) is root.

    Preserves 100% identical joint names, positive signs, limits, inertials, and all 10 parallel
    closed-loop linkages (verified to 1e-15 SE(3) equivalence). Returns Base_link world (pos, quat_wxyz).
    """
    import numpy as np

    worldbody = root.find("worldbody")
    assert worldbody is not None
    wb_root = worldbody.find("body[@name='waist_roll']")
    assert wb_root is not None

    # Locate chain waist_roll -> ... -> Base_link
    parent_map: dict[ET.Element, ET.Element] = {}
    target: ET.Element | None = None
    for b in worldbody.iter("body"):
        for ch in b.findall("body"):
            parent_map[ch] = b
        if b.get("name") == "Base_link":
            target = b
    assert target is not None

    chain: list[ET.Element] = []
    cur: ET.Element | None = target
    while cur is not None:
        chain.append(cur)
        cur = parent_map.get(cur)
    chain.reverse()
    assert chain[0] is wb_root and chain[-1] is target

    # Compute world pose of each link in chain at q = 0
    world_T: list[tuple[np.ndarray, np.ndarray]] = []
    p_w = np.zeros(3)
    R_w = np.eye(3)
    local_edges: list[tuple[np.ndarray, np.ndarray]] = []
    for b in chain:
        p = np.array(_parse_vec(b.get("pos"), (0.0, 0.0, 0.0)), dtype=float)
        R = _quat_wxyz_to_R(_parse_vec(b.get("quat"), (1.0, 0.0, 0.0, 0.0)))
        local_edges.append((p, R))
        p_w = p_w + R_w @ p
        R_w = R_w @ R
        world_T.append((p_w.copy(), R_w.copy()))

    # Remember insertion index of waist_roll inside worldbody
    wb_idx = list(worldbody).index(wb_root)
    worldbody.remove(wb_root)
    for k in range(1, len(chain)):
        chain[k - 1].remove(chain[k])

    # Invert each edge B_{k-1} -> B_k into B_k -> B_{k-1}
    for k in range(len(chain) - 1, 0, -1):
        b_parent = chain[k - 1]
        b_child = chain[k]
        p_k, R_k = local_edges[k]

        p_inv = -(R_k.T @ p_k)
        R_inv = R_k.T
        b_parent.set("pos", _fmt_vec(p_inv))
        b_parent.set("quat", _fmt_vec(_R_to_quat_wxyz(R_inv)))

        # Move hinge joint(s) from b_child onto b_parent with inverted axis
        joints = list(b_child.findall("joint"))
        for j in joints:
            b_child.remove(j)
            j_pos = np.array(_parse_vec(j.get("pos"), (0.0, 0.0, 0.0)), dtype=float)
            j_axis = np.array(_parse_vec(j.get("axis"), (0.0, 0.0, 1.0)), dtype=float)
            new_pos = p_k + R_k @ j_pos
            new_axis = -(R_k @ j_axis)
            if np.linalg.norm(new_pos) > 1e-12:
                j.set("pos", _fmt_vec(new_pos))
            else:
                j.attrib.pop("pos", None)
            j.set("axis", _fmt_vec(new_axis))
            b_parent.insert(0, j)

        b_child.append(b_parent)

    p_base, R_base = world_T[-1]
    q_base = _R_to_quat_wxyz(R_base)
    target.set("pos", _fmt_vec(p_base))
    target.set("quat", _fmt_vec(q_base))
    worldbody.insert(wb_idx, target)
    return p_base.tolist(), q_base.tolist()


def build_floating_mjcf(
    site_poses: dict[str, tuple[list[float], list[float]]],
) -> tuple[list[float], list[float]]:
    """Derive pelvis-rooted (Base_link) floating-base scenes robot2.floating.xml & robot2.torque.floating.xml."""
    base_world_pose: tuple[list[float], list[float]] | None = None
    for src_rel, dst_rel, torque_mode in (
        ("mujoco/robot2.xml", "mujoco/robot2.floating.xml", False),
        ("mujoco/robot2.torque.xml", "mujoco/robot2.torque.floating.xml", True),
    ):
        src_path = MODEL_DIR / src_rel
        dst_path = MODEL_DIR / dst_rel
        root = ET.parse(src_path).getroot()
        suffix = "torque, pelvis floating-base" if torque_mode else "pelvis floating-base"
        root.set("model", f"Robot2 40-DOF humanoid ({suffix})")

        # Enable body self-collision geoms to also collide with the floor (conaffinity=3: bit 1 floor + bit 2 self)
        sc_def = root.find("default/default[@class='self_collision']/geom")
        if sc_def is not None:
            sc_def.set("contype", "2")
            sc_def.set("conaffinity", "3")

        # Re-root tree from chest (waist_roll) to pelvis (Base_link) and attach <freejoint/>
        base_world_pose = _reroot_mjcf_to_pelvis(root)
        worldbody = root.find("worldbody")
        assert worldbody is not None
        root_body = worldbody.find("body[@name='Base_link']")
        assert root_body is not None
        if root_body.find("freejoint") is None:
            root_body.insert(0, ET.Element("freejoint", {"name": "root_freejoint"}))

        # Apply floating-base standing PD gains on position model (keeping real peak torque forcerange)
        if not torque_mode:
            actuator = root.find("actuator")
            if actuator is not None:
                for act in actuator:
                    aname = act.get("name", "")
                    if aname in FLOATING_STANDING_GAINS:
                        kp, kv = FLOATING_STANDING_GAINS[aname]
                        act.set("kp", f"{kp:g}")
                        act.set("kv", f"{kv:g}")

        _ensure_environment_and_cameras(root, floor_contact=True, floating=True)
        _ensure_sites_and_sensors(root, floating=True, site_poses=site_poses)

        _indent(root)
        dst_path.write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")

        try:
            _populate_keyframes(dst_path, torque_mode=torque_mode, floating=True)
            print(f"Synced {dst_path.relative_to(PKG_ROOT)} ({suffix} with balanced Standing keyframe)")
        except ImportError:
            print(f"Synced {dst_path.relative_to(PKG_ROOT)} (skipped MuJoCo keyframe solve: no mujoco)")

    assert base_world_pose is not None
    return base_world_pose


def _capsule_to_urdf_cylinder(p1: tuple[float, float, float], p2: tuple[float, float, float], radius: float):
    import numpy as np
    from scipy.spatial.transform import Rotation

    a = np.array(p1, dtype=float)
    b = np.array(p2, dtype=float)
    ctr = 0.5 * (a + b)
    vec = b - a
    length = float(np.linalg.norm(vec))
    z_axis = vec / max(length, 1e-12)
    # Build orthonormal rotation mapping local +Z to z_axis
    ref = np.array([1.0, 0.0, 0.0]) if abs(z_axis[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x_axis = np.cross(ref, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    R = np.column_stack([x_axis, y_axis, z_axis])
    rpy = Rotation.from_matrix(R).as_euler("xyz")
    # Include hemispherical endcaps slightly in cylinder length for URDF collision fidelity
    return ctr, rpy, length + radius


def build_rl_models(
    base_world_pose: tuple[list[float], list[float]],
    joint_specs: dict[str, dict[str, float]],
    site_poses: dict[str, tuple[list[float], list[float]]],
) -> None:
    """Generate dedicated high-throughput RL training models: urdf/robot2.rl.urdf & mujoco/robot2.rl.xml.

    - Pelvis (Base_link) floating root
    - Pure serial 40-DOF (zero closed-loop equality/tendon constraints)
    - Tight primitive collision geoms (flush foot boxes + fitted boxes/capsules/spheres)
    - Visual STLs preserved in non-colliding group for clear rendering
    - Real torque limits, pelvis-centric sensors, and balanced Standing / Neutral keyframes
    """
    import numpy as np
    from scipy.spatial.transform import Rotation

    # --- 1. Generate urdf/robot2.rl.urdf from urdf/robot2.urdf ---
    src_urdf = ET.parse(MODEL_DIR / "urdf/robot2.urdf").getroot()
    rl_urdf = copy.deepcopy(src_urdf)
    rl_urdf.set("name", "robot2_rl")

    # Remove world link & world_to_waist_roll fixed joint (floating pelvis Base_link is root)
    for l in list(rl_urdf.findall("link")):
        if l.get("name") == "world":
            rl_urdf.remove(l)
    for j in list(rl_urdf.findall("joint")):
        if j.get("name") == "world_to_waist_roll":
            rl_urdf.remove(j)

    # Invert the 5 spine joints so Base_link becomes the root link of the URDF tree
    spine_joints = {
        "waist_yaw_axis_to_link",
        "waist_yaw",
        "waist_pitch_axis_to_link",
        "waist_pitch",
        "waist_roll",
    }
    for j in rl_urdf.findall("joint"):
        if j.get("name") not in spine_joints:
            continue
        parent_el = j.find("parent")
        child_el = j.find("child")
        assert parent_el is not None and child_el is not None
        old_p, old_c = parent_el.get("link"), child_el.get("link")
        parent_el.set("link", old_c)
        child_el.set("link", old_p)

        orig = j.find("origin")
        p = np.array(_parse_vec(orig.get("xyz") if orig is not None else None, (0.0, 0.0, 0.0)), dtype=float)
        rpy = _parse_vec(orig.get("rpy") if orig is not None else None, (0.0, 0.0, 0.0))
        R = Rotation.from_euler("xyz", rpy).as_matrix()
        p_inv = -(R.T @ p)
        rpy_inv = Rotation.from_matrix(R.T).as_euler("xyz")
        if orig is None:
            orig = ET.SubElement(j, "origin")
        orig.set("xyz", _fmt_vec(p_inv))
        orig.set("rpy", _fmt_vec(rpy_inv))

        ax = j.find("axis")
        if ax is not None:
            a = np.array(_parse_vec(ax.get("xyz"), (0.0, 0.0, 1.0)), dtype=float)
            ax.set("xyz", _fmt_vec(-(R @ a)))

    # Replace STL <collision> elements with fitted primitive collisions
    for link in rl_urdf.findall("link"):
        lname = link.get("name", "")
        for col in list(link.findall("collision")):
            link.remove(col)
        if lname in FOOT_SOLE_PARAMS:
            fp = FOOT_SOLE_PARAMS[lname]
            pos = _parse_vec(fp["pos"], (0.0, 0.0, 0.0))
            hs = _parse_vec(fp["size"], (0.08, 0.024, 0.005))
            q = _parse_vec(fp["quat"], (1.0, 0.0, 0.0, 0.0))
            rpy = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_euler("xyz")
            col = ET.SubElement(link, "collision", {"name": fp["geom"]})
            ET.SubElement(col, "origin", {"xyz": _fmt_vec(pos, 6), "rpy": _fmt_vec(rpy, 6)})
            geom = ET.SubElement(col, "geometry")
            ET.SubElement(geom, "box", {"size": _fmt_vec([2 * hs[0], 2 * hs[1], 2 * hs[2]], 6)})
        elif lname in RL_PRIMITIVE_COLLISIONS:
            spec = RL_PRIMITIVE_COLLISIONS[lname]
            col = ET.SubElement(link, "collision", {"name": f"{lname}_col"})
            if spec[0] == "box":
                _, ctr, hs = spec
                ET.SubElement(col, "origin", {"xyz": _fmt_vec(ctr, 6), "rpy": "0 0 0"})
                geom = ET.SubElement(col, "geometry")
                ET.SubElement(geom, "box", {"size": _fmt_vec([2 * hs[0], 2 * hs[1], 2 * hs[2]], 6)})
            elif spec[0] == "sphere":
                _, ctr, (rad,) = spec
                ET.SubElement(col, "origin", {"xyz": _fmt_vec(ctr, 6), "rpy": "0 0 0"})
                geom = ET.SubElement(col, "geometry")
                ET.SubElement(geom, "sphere", {"radius": f"{rad:.6f}"})
            elif spec[0] == "capsule":
                _, p1, p2, rad = spec
                ctr, rpy, cyl_len = _capsule_to_urdf_cylinder(p1, p2, rad)
                ET.SubElement(col, "origin", {"xyz": _fmt_vec(ctr, 6), "rpy": _fmt_vec(rpy, 6)})
                geom = ET.SubElement(col, "geometry")
                ET.SubElement(geom, "cylinder", {"radius": f"{rad:.6f}", "length": f"{cyl_len:.6f}"})

    _indent(rl_urdf)
    rl_urdf_path = MODEL_DIR / "urdf/robot2.rl.urdf"
    rl_urdf_path.write_text('<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(rl_urdf, encoding="unicode") + "\n", encoding="utf-8")
    print(f"Synced {rl_urdf_path.relative_to(PKG_ROOT)} (pelvis-rooted pure-serial 40-DOF RL URDF)")

    # --- 2. Generate mujoco/robot2.rl.xml directly from urdf/robot2.rl.urdf ---
    links_by_name = {l.get("name"): l for l in rl_urdf.findall("link")}
    children_by_parent: dict[str, list[ET.Element]] = {n: [] for n in links_by_name}
    for j in rl_urdf.findall("joint"):
        children_by_parent[j.find("parent").get("link")].append(j)

    mj = ET.Element("mujoco", {"model": "Robot2 40-DOF humanoid (RL training, pelvis floating-base, pure serial)"})
    ET.SubElement(mj, "compiler", {"angle": "radian", "meshdir": "..", "fusestatic": "false", "autolimits": "true"})
    ET.SubElement(mj, "option", {
        "timestep": "0.002",
        "gravity": "0 0 -9.81",
        "integrator": "implicitfast",
        "iterations": "10",
        "ls_iterations": "10",
    })
    ET.SubElement(mj, "statistic", {"center": "0 0 0.90", "extent": "1.55"})
    vis_cfg = ET.SubElement(mj, "visual")
    ET.SubElement(vis_cfg, "global", {"azimuth": "120", "elevation": "-14"})

    default = ET.SubElement(mj, "default")
    ET.SubElement(default, "joint", {
        "type": "hinge",
        "damping": "0.2",
        "armature": "0.01",
        "solreflimit": "0.004 1",
        "solimplimit": "0.99 0.999 0.001",
    })
    ET.SubElement(default, "geom", {"contype": "0", "conaffinity": "0", "density": "0"})
    ET.SubElement(default, "site", {"size": "0.004", "group": "2"})
    vis_def = ET.SubElement(default, "default", {"class": "visual"})
    ET.SubElement(vis_def, "geom", {"type": "mesh", "group": "1", "contype": "0", "conaffinity": "0", "rgba": "0.78 0.80 0.84 1"})
    col_def = ET.SubElement(default, "default", {"class": "collision"})
    ET.SubElement(col_def, "geom", {
        "contype": "2",
        "conaffinity": "3",
        "group": "3",
        "rgba": "0.25 0.65 0.85 0.30",
        "density": "0",
        "friction": "0.8 0.01 0.001",
        "solref": "0.015 1",
        "solimp": "0.9 0.95 0.001",
    })

    asset = ET.SubElement(mj, "asset")
    mesh_name_by_file: dict[str, str] = {}

    def register_mesh(urdf_uri: str) -> str:
        rel_file = _localize_mjcf_mesh_file(urdf_uri.replace("package://robot_description/models/robot2/", ""))
        if rel_file not in mesh_name_by_file:
            stem = Path(rel_file).stem
            mname = f"rl_{stem}"
            idx = 1
            while mname in mesh_name_by_file.values():
                mname = f"rl_{stem}_{idx}"
                idx += 1
            mesh_name_by_file[rel_file] = mname
            ET.SubElement(asset, "mesh", {"name": mname, "file": rel_file})
        return mesh_name_by_file[rel_file]

    worldbody = ET.SubElement(mj, "worldbody")
    ET.SubElement(worldbody, "light", {
        "directional": "true",
        "pos": "0 0 4.0",
        "dir": "0 0 -1",
        "diffuse": "0.8 0.8 0.8",
        "specular": "0.2 0.2 0.2",
    })

    revolute_joints_info: list[tuple[str, float, float, float]] = []

    def build_body(link_name: str, pos_vec: list[float], quat_vec: list[float], joint_el: ET.Element | None) -> ET.Element:
        link = links_by_name[link_name]
        b = ET.Element("body", {"name": link_name, "pos": _fmt_vec(pos_vec), "quat": _fmt_vec(quat_vec)})

        if joint_el is None:
            ET.SubElement(b, "freejoint", {"name": "root_freejoint"})
        elif joint_el.get("type") == "revolute":
            jname = joint_el.get("name")
            ax = _parse_vec(joint_el.find("axis").get("xyz"), (0.0, 0.0, 1.0))
            lim = joint_el.find("limit")
            lo, hi = float(lim.get("lower")), float(lim.get("upper"))
            effort = float(lim.get("effort"))
            j_attrs = {
                "name": jname,
                "type": "hinge",
                "axis": _fmt_vec(ax),
                "range": f"{lo:.17g} {hi:.17g}",
            }
            if jname in joint_specs:
                js = joint_specs[jname]
                j_attrs["damping"] = f"{js['damping']:g}"
                j_attrs["frictionloss"] = f"{js['friction']:g}"
                j_attrs["armature"] = f"{js['armature']:g}"
            ET.SubElement(b, "joint", j_attrs)
            revolute_joints_info.append((jname, lo, hi, effort))

        # Inertial
        inert = link.find("inertial")
        if inert is not None:
            m_el = inert.find("mass")
            mass = float(m_el.get("value")) if m_el is not None else 0.0
            if mass > 0.0:
                io = inert.find("origin")
                ipos = _parse_vec(io.get("xyz") if io is not None else None, (0.0, 0.0, 0.0))
                irpy = _parse_vec(io.get("rpy") if io is not None else None, (0.0, 0.0, 0.0))
                ii = inert.find("inertia")
                ixx, iyy, izz = float(ii.get("ixx")), float(ii.get("iyy")), float(ii.get("izz"))
                ixy, ixz, iyz = float(ii.get("ixy")), float(ii.get("ixz")), float(ii.get("iyz"))
                i_attrs = {
                    "pos": _fmt_vec(ipos, 6),
                    "mass": f"{mass:.6f}",
                    "fullinertia": f"{ixx:.9f} {iyy:.9f} {izz:.9f} {ixy:.9f} {ixz:.9f} {iyz:.9f}",
                }
                if any(abs(v) > 1e-9 for v in irpy):
                    iq = _R_to_quat_wxyz(Rotation.from_euler("xyz", irpy).as_matrix())
                    i_attrs["quat"] = _fmt_vec(iq, 6)
                ET.SubElement(b, "inertial", i_attrs)

        # Visual STL geoms (non-colliding group 1)
        for v_idx, vis in enumerate(link.findall("visual")):
            m = vis.find("geometry/mesh")
            if m is None:
                continue
            mname = register_mesh(m.get("filename", ""))
            vo = vis.find("origin")
            vpos = _parse_vec(vo.get("xyz") if vo is not None else None, (0.0, 0.0, 0.0))
            vrpy = _parse_vec(vo.get("rpy") if vo is not None else None, (0.0, 0.0, 0.0))
            g_attrs = {"name": f"{link_name}_vis_{v_idx}", "class": "visual", "mesh": mname}
            if any(abs(v) > 1e-9 for v in vpos):
                g_attrs["pos"] = _fmt_vec(vpos, 6)
            if any(abs(v) > 1e-9 for v in vrpy):
                vq = _R_to_quat_wxyz(Rotation.from_euler("xyz", vrpy).as_matrix())
                g_attrs["quat"] = _fmt_vec(vq, 6)
            ET.SubElement(b, "geom", g_attrs)

        # Primitive collision geom (group 3; foot soles handled by _ensure_sites_and_sensors)
        if link_name in RL_PRIMITIVE_COLLISIONS:
            spec = RL_PRIMITIVE_COLLISIONS[link_name]
            if spec[0] == "box":
                _, ctr, hs = spec
                ET.SubElement(b, "geom", {
                    "name": f"{link_name}_col",
                    "class": "collision",
                    "type": "box",
                    "pos": _fmt_vec(ctr, 6),
                    "size": _fmt_vec(hs, 6),
                })
            elif spec[0] == "sphere":
                _, ctr, (rad,) = spec
                ET.SubElement(b, "geom", {
                    "name": f"{link_name}_col",
                    "class": "collision",
                    "type": "sphere",
                    "pos": _fmt_vec(ctr, 6),
                    "size": f"{rad:.6f}",
                })
            elif spec[0] == "capsule":
                _, p1, p2, rad = spec
                ET.SubElement(b, "geom", {
                    "name": f"{link_name}_col",
                    "class": "collision",
                    "type": "capsule",
                    "fromto": _fmt_vec(list(p1) + list(p2), 6),
                    "size": f"{rad:.6f}",
                })

        for ch_j in children_by_parent[link_name]:
            ch_name = ch_j.find("child").get("link")
            # Semantic sensor/TCP frames are represented as MuJoCo <site>s rather than massless child bodies
            if ch_name in SEMANTIC_FRAME_LINKS:
                continue
            jo = ch_j.find("origin")
            jpos = _parse_vec(jo.get("xyz") if jo is not None else None, (0.0, 0.0, 0.0))
            jrpy = _parse_vec(jo.get("rpy") if jo is not None else None, (0.0, 0.0, 0.0))
            jq = _R_to_quat_wxyz(Rotation.from_euler("xyz", jrpy).as_matrix()).tolist()
            b.append(build_body(ch_name, jpos, jq, ch_j))

        return b

    p_base, q_base = base_world_pose
    worldbody.append(build_body("Base_link", p_base, q_base, None))

    # Contact excludes for adjacent primitive collision bodies
    contact = ET.SubElement(mj, "contact")
    for b1, b2 in RL_CONTACT_EXCLUDES:
        ET.SubElement(contact, "exclude", {"body1": b1, "body2": b2})

    # 40 pure-serial <position> actuators named after canonical joints
    actuator = ET.SubElement(mj, "actuator")
    for jname, lo, hi, effort in revolute_joints_info:
        if jname in RL_STANDING_GAINS:
            kp, kv = RL_STANDING_GAINS[jname]
        else:
            kp, kv = SERVO_GAINS_BY_TORQUE.get(effort, (60.0, 3.0))
        ET.SubElement(actuator, "position", {
            "name": jname,
            "joint": jname,
            "kp": f"{kp:g}",
            "kv": f"{kv:g}",
            "ctrlrange": f"{lo:.17g} {hi:.17g}",
            "forcelimited": "true",
            "forcerange": f"{-effort:g} {effort:g}",
        })

    # Environment, cameras (with track on Base_link), IMU/hand/camera/foot sites & sensors
    _ensure_environment_and_cameras(mj, floor_contact=True, floating=True)
    _ensure_sites_and_sensors(mj, floating=True, site_poses=site_poses)
    # Remove motor_XX_frc sensors (RL actuators are named by canonical joint names, not motor_XX)
    sensor_el = mj.find("sensor")
    assert sensor_el is not None
    for s in list(sensor_el.findall("actuatorfrc")):
        sensor_el.remove(s)

    rl_xml_path = MODEL_DIR / "mujoco/robot2.rl.xml"
    _indent(mj)
    rl_xml_path.write_text(ET.tostring(mj, encoding="unicode") + "\n", encoding="utf-8")

    # Populate Standing & Neutral keyframes directly on pure-serial RL model
    try:
        import mujoco

        m_rl = mujoco.MjModel.from_xml_path(str(rl_xml_path))
        d_rl = mujoco.MjData(m_rl)
        root_pos0 = m_rl.qpos0[:3].copy()
        root_quat0 = m_rl.qpos0[3:7].copy()

        def build_rl_key(deg_map: dict[str, float]) -> tuple[np.ndarray, np.ndarray]:
            q_full = m_rl.qpos0.copy()
            q_full[:3] = root_pos0
            q_full[3:7] = root_quat0
            ctrl = np.zeros(m_rl.nu, dtype=float)
            for jname, deg in deg_map.items():
                val = math.radians(deg)
                jid = mujoco.mj_name2id(m_rl, mujoco.mjtObj.mjOBJ_JOINT, jname)
                aid = mujoco.mj_name2id(m_rl, mujoco.mjtObj.mjOBJ_ACTUATOR, jname)
                if jid >= 0:
                    q_full[m_rl.jnt_qposadr[jid]] = val
                if aid >= 0:
                    ctrl[aid] = val
            d_rl.qpos[:] = q_full
            mujoco.mj_forward(m_rl, d_rl)
            g_l = mujoco.mj_name2id(m_rl, mujoco.mjtObj.mjOBJ_GEOM, "left_foot_sole")
            g_r = mujoco.mj_name2id(m_rl, mujoco.mjtObj.mjOBJ_GEOM, "right_foot_sole")
            fwd = 0.5 * (d_rl.geom_xmat[g_l].reshape(3, 3)[:, 0] + d_rl.geom_xmat[g_r].reshape(3, 3)[:, 0])
            pitch_corr = math.atan2(fwd[2], fwd[0])
            R_corr = Rotation.from_euler("y", pitch_corr).as_matrix()
            R_root0 = Rotation.from_quat([root_quat0[1], root_quat0[2], root_quat0[3], root_quat0[0]]).as_matrix()
            q_xyzw = Rotation.from_matrix(R_corr @ R_root0).as_quat()
            q_full[3:7] = np.array([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]])
            d_rl.qpos[:] = q_full
            mujoco.mj_forward(m_rl, d_rl)
            z_min = 1e9
            for gid in (g_l, g_r):
                R = d_rl.geom_xmat[gid].reshape(3, 3)
                p = d_rl.geom_xpos[gid]
                hs = m_rl.geom_size[gid]
                for sx in (-1.0, 1.0):
                    for sy in (-1.0, 1.0):
                        for sz in (-1.0, 1.0):
                            z_min = min(z_min, float((p + R @ np.array([sx * hs[0], sy * hs[1], sz * hs[2]]))[2]))
            q_full[2] += (0.0005 - z_min)
            return q_full, ctrl

        def fmt(arr: np.ndarray) -> str:
            return " ".join(f"{float(x):.6f}" for x in arr)

        q_s, c_s = build_rl_key(_floating_standing_pose_deg())
        q_n, c_n = build_rl_key({})
        kf = ET.SubElement(mj, "keyframe")
        ET.SubElement(kf, "key", {"name": "Standing", "qpos": fmt(q_s), "ctrl": fmt(c_s)})
        ET.SubElement(kf, "key", {"name": "Neutral", "qpos": fmt(q_n), "ctrl": fmt(c_n)})
        _indent(mj)
        rl_xml_path.write_text(ET.tostring(mj, encoding="unicode") + "\n", encoding="utf-8")
        print(f"Synced {rl_xml_path.relative_to(PKG_ROOT)} (pelvis-rooted pure-serial 40-DOF RL MJCF with Standing keyframe)")
    except ImportError:
        print(f"Synced {rl_xml_path.relative_to(PKG_ROOT)} (skipped MuJoCo keyframe solve: no mujoco)")


def sync_neck_yaml() -> None:
    """Sync config/neck.yaml single-axis limits from HUMAN_COLLISION_LIMITS_DEG and validate its 2D bitmap."""
    path = MODEL_DIR / "config/neck.yaml"
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    neck = doc["neck"]
    for jname in ("neck_yaw", "neck_pitch", "neck_roll"):
        lo, hi = _deg_to_rad_bounds(jname)
        neck["joint_limits"][jname] = [lo, hi]
    cg = neck["coupled_limits"]["neck"]
    j0, j1 = cg["joints"]
    l0, l1 = float(cg["lower"][0]), float(cg["lower"][1])
    step = float(cg["step"])
    rows = cg["valid_rows"]
    u0, u1 = l0 + (len(rows) - 1) * step, l1 + (len(rows[0]) - 1) * step
    assert abs(l0 - neck["joint_limits"][j0][0]) < 1e-4 and abs(u0 - neck["joint_limits"][j0][1]) < 1e-4
    assert abs(l1 - neck["joint_limits"][j1][0]) < 1e-4 and abs(u1 - neck["joint_limits"][j1][1]) < 1e-4
    path.write_text(yaml.safe_dump(doc, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"Synced {path.relative_to(PKG_ROOT)}")


def sync_sim_topology() -> None:
    """Sync simulation_topology.yaml 37-axis command/hard limits, speeds, efforts, and BOM path.

    command_lower/upper_deg match zero-based limits (coupled_limits / FLANGE_LIMITS_RAD) in MJCF joint frame;
    hard_lower/upper_deg expand by +-0.05 rad (~2.865 deg) to align with motor_params.yaml while strictly
    satisfying C++ motor_sim's `hard_lower < command_lower < command_upper < hard_upper` invariant.
    """
    path = MODEL_DIR / "config/simulation_topology.yaml"
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    sim = doc["simulation"]
    ev = sim.get("cad_motor_evidence")
    if isinstance(ev, dict) and "file" in ev:
        ev["file"] = "config/cad_motor_bom.csv"

    specs = _load_motor_specs()
    mtype_by_id = _load_motor_type_by_id()
    tlim_by_id = _load_motor_torque_limits()
    pad_rad = 0.05
    profiles = sim["profiles"]

    for entry in sim["motors"]:
        mname = entry["motor"]
        jname = entry["joint"]
        pname = entry["profile"]
        prof = profiles[pname]
        bounds = _target_limit(jname)
        assert bounds is not None, f"Missing target limit for {mname} ({jname})"
        lo_rad, hi_rad = bounds
        cmd_lo_deg = math.degrees(lo_rad)
        cmd_hi_deg = math.degrees(hi_rad)
        hard_lo_deg = max(-180.0, math.degrees(lo_rad - pad_rad))
        hard_hi_deg = min(180.0, math.degrees(hi_rad + pad_rad))
        assert hard_lo_deg < cmd_lo_deg < cmd_hi_deg < hard_hi_deg, (
            mname, jname, hard_lo_deg, cmd_lo_deg, cmd_hi_deg, hard_hi_deg
        )
        mt = mtype_by_id[mname]
        prof["hard_lower_deg"] = round(hard_lo_deg, 6)
        prof["hard_upper_deg"] = round(hard_hi_deg, 6)
        prof["command_lower_deg"] = round(cmd_lo_deg, 6)
        prof["command_upper_deg"] = round(cmd_hi_deg, 6)
        prof["velocity_rad_s"] = float(specs[mt]["rated_speed_rad_s"])
        prof["effort_nm"] = float(tlim_by_id[mname])

    header = "# 40-DOF robot2 模型（37 轴 CAN 力矩仿真 + 3 节柔性颈部位置保持）；独立资产，无外部模型依赖。\n"
    path.write_text(header + yaml.safe_dump(doc, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"Synced {path.relative_to(PKG_ROOT)} (37 profile limits + hard margin)")


def sync_xacro_and_controllers() -> None:
    """Generate Gazebo/ros2_control urdf/robot2.urdf.xacro and config/controllers.yaml from urdf/robot2.urdf."""
    urdf_root = ET.parse(MODEL_DIR / "urdf/robot2.urdf").getroot()
    controllable_joints = [
        j.get("name") for j in urdf_root.findall("joint") if j.get("type") != "fixed"
    ]
    physical_links = [
        l.get("name")
        for l in urdf_root.findall("link")
        if l.get("name") != "world" and l.find("inertial") is not None
    ]

    # 1. Build robot2.urdf.xacro wrapping world/world_to_waist_roll in xacro:if fixed_base
    xacro_lines: list[str] = [
        '<?xml version="1.0" encoding="utf-8"?>',
        "<!-- robot2 Gazebo / ros2_control 仿真封装（由 tools/sync_robot2_assets.py 自动生成）。",
        "     fixed_base=true 时挂载 world -> waist_roll 固定关节；fixed_base=false 时移除 world 供自由基座仿真。",
        "     声明顺序严格对齐 urdf/robot2.urdf 全部 40 个可控关节。 -->",
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="robot2">',
        '  <xacro:arg name="controllers_file"',
        '             default="$(find robot_description)/models/robot2/config/controllers.yaml"/>',
        '  <xacro:arg name="fixed_base" default="true"/>',
        '  <xacro:arg name="gravity" default="true"/>',
        "",
        '  <xacro:if value="$(arg fixed_base)">',
    ]

    world_link = urdf_root.find("link[@name='world']")
    world_joint = urdf_root.find("joint[@name='world_to_waist_roll']")
    if world_link is not None:
        xacro_lines.append("    " + ET.tostring(world_link, encoding="unicode").strip())
    if world_joint is not None:
        wj = copy.deepcopy(world_joint)
        _indent(wj, 2)
        xacro_lines.append("    " + ET.tostring(wj, encoding="unicode").strip())
    xacro_lines.append("  </xacro:if>")
    xacro_lines.append("")

    for child in urdf_root:
        if child.tag == "link" and child.get("name") == "world":
            continue
        if child.tag == "joint" and child.get("name") == "world_to_waist_roll":
            continue
        el = copy.deepcopy(child)
        _indent(el, 1)
        xacro_lines.append("  " + ET.tostring(el, encoding="unicode").strip())

    xacro_lines.extend([
        "",
        '  <xacro:macro name="torque_control_joint" params="name">',
        '    <joint name="${name}">',
        '      <command_interface name="effort"/>',
        '      <state_interface name="position">',
        '        <param name="initial_value">0.0</param>',
        "      </state_interface>",
        '      <state_interface name="velocity"/>',
        '      <state_interface name="effort"/>',
        "    </joint>",
        "  </xacro:macro>",
        "",
        '  <ros2_control name="robot2_system" type="system">',
        "    <hardware>",
        "      <plugin>gz_ros2_control/GazeboSimSystem</plugin>",
        "    </hardware>",
    ])
    for jn in controllable_joints:
        xacro_lines.append(f'    <xacro:torque_control_joint name="{jn}"/>')
    xacro_lines.extend([
        "  </ros2_control>",
        "",
        "  <gazebo>",
        "    <self_collide>true</self_collide>",
        "  </gazebo>",
        "",
        '  <xacro:macro name="link_surface" params="link">',
        '    <gazebo reference="${link}">',
        "      <mu1>0.8</mu1>",
        "      <mu2>0.8</mu2>",
        "      <gravity>$(arg gravity)</gravity>",
        "    </gazebo>",
        "  </xacro:macro>",
    ])
    for ln in physical_links:
        xacro_lines.append(f'  <xacro:link_surface link="{ln}"/>')
    xacro_lines.extend([
        "",
        "  <gazebo>",
        '    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">',
        "      <parameters>$(arg controllers_file)</parameters>",
        "    </plugin>",
        "  </gazebo>",
        "</robot>",
        "",
    ])

    xacro_path = MODEL_DIR / "urdf/robot2.urdf.xacro"
    xacro_path.write_text("\n".join(xacro_lines), encoding="utf-8")
    print(f"Synced {xacro_path.relative_to(PKG_ROOT)} ({len(controllable_joints)} ros2_control joints)")

    # 2. Build config/controllers.yaml
    ctrl_doc = {
        "/**/controller_manager": {
            "ros__parameters": {
                "update_rate": 100,
                "use_sim_time": True,
                "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"},
                "arm_position_controller": {"type": "forward_command_controller/ForwardCommandController"},
                "arm_effort_controller": {"type": "effort_controllers/JointGroupEffortController"},
            }
        },
        "/**/arm_position_controller": {
            "ros__parameters": {
                "joints": list(controllable_joints),
                "interface_name": "position",
            }
        },
        "/**/arm_effort_controller": {
            "ros__parameters": {
                "joints": list(controllable_joints),
            }
        },
    }
    ctrl_header = (
        "# robot2（40 轴整机）gz_ros2_control 参数（由 tools/sync_robot2_assets.py 自动生成）。\n"
        "# joints 顺序严格对齐 urdf/robot2.urdf 与 urdf/robot2.urdf.xacro。\n"
    )
    ctrl_path = MODEL_DIR / "config/controllers.yaml"
    ctrl_path.write_text(ctrl_header + yaml.safe_dump(ctrl_doc, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"Synced {ctrl_path.relative_to(PKG_ROOT)}")


def sync_generic_profiles() -> None:
    if not GENERIC_PROFILES.is_file():
        return
    main_sha = hashlib.sha256((MODEL_DIR / "urdf/robot2.urdf").read_bytes()).hexdigest()
    standalone_sha = hashlib.sha256((MODEL_DIR / "urdf/robot2.standalone.urdf").read_bytes()).hexdigest()

    lines = GENERIC_PROFILES.read_text(encoding="utf-8").splitlines(keepends=True)
    updated = []
    for i, line in enumerate(lines):
        if line.startswith("- urdf_sha256:"):
            end = next((j for j in range(i + 1, len(lines)) if lines[j].startswith("- urdf_sha256:")), len(lines))
            block_text = "".join(lines[i:end])
            if "assembly: robot2 (robot2.urdf / standing)" in block_text:
                line = f"- urdf_sha256: {main_sha}\n"
            elif "assembly: robot2 (robot2.standalone.urdf)" in block_text:
                line = f"- urdf_sha256: {standalone_sha}\n"
        updated.append(line)
    GENERIC_PROFILES.write_text("".join(updated), encoding="utf-8")
    print(f"Synced {GENERIC_PROFILES.name}: main={main_sha[:12]}, standalone={standalone_sha[:12]}")


def sync_srdf() -> None:
    """Emit full semantic robot2.srdf: virtual_joint, groups, group_states, end_effectors & disable_collisions."""
    urdf_path = MODEL_DIR / "urdf/robot2.urdf"
    rl_urdf_path = MODEL_DIR / "urdf/robot2.rl.urdf"
    urdf_root = ET.parse(urdf_path).getroot()
    rl_root = ET.parse(rl_urdf_path).getroot()
    col_links = {l.get("name", "") for l in rl_root.findall("link") if l.findall("collision")}
    standing = json.loads((MODEL_DIR / "config/standing.json").read_text(encoding="utf-8"))
    all_rev_joints = [j.get("name", "") for j in urdf_root.findall("joint") if j.get("type") == "revolute"]

    pairs: dict[tuple[str, str], str] = {}
    for a, b in RL_CONTACT_EXCLUDES:
        key = (a, b) if a <= b else (b, a)
        pairs[key] = "Adjacent"
    for j in urdf_root.findall("joint"):
        parent_el = j.find("parent")
        child_el = j.find("child")
        if parent_el is None or child_el is None:
            continue
        p_name = parent_el.get("link", "")
        c_name = child_el.get("link", "")
        if p_name in col_links and c_name in col_links and p_name != c_name:
            key = (p_name, c_name) if p_name <= c_name else (c_name, p_name)
            pairs.setdefault(key, "Adjacent")

    srdf = ET.Element("robot", {"name": "robot2"})
    ET.SubElement(srdf, "virtual_joint", {
        "name": "virtual_joint",
        "type": "floating",
        "parent_frame": "world",
        "child_link": "Base_link",
    })

    groups: list[tuple[str, list[str]]] = [
        ("torso", ["waist_yaw", "waist_pitch", "waist_roll", "pelvis_roll", "pelvis_pitch"]),
        ("neck", ["neck_yaw", "neck_pitch", "neck_roll"]),
        ("left_arm", [
            "left_scapula_yaw", "left_scapula_roll", "left_shoulder_pitch", "left_shoulder_roll",
            "left_shoulder_yaw", "left_elbow_pitch", "left_forearm_yaw", "left_wrist_pitch", "left_wrist_roll",
        ]),
        ("right_arm", [
            "right_scapula_yaw", "right_scapula_roll", "right_shoulder_pitch", "right_shoulder_roll",
            "right_shoulder_yaw", "right_elbow_pitch", "right_forearm_yaw", "right_wrist_pitch", "right_wrist_roll",
        ]),
        ("left_leg", [
            "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "left_knee_pitch",
            "left_shank_yaw", "left_ankle_pitch", "left_ankle_roll",
        ]),
        ("right_leg", [
            "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "right_knee_pitch",
            "right_shank_yaw", "right_ankle_pitch", "right_ankle_roll",
        ]),
    ]
    for gname, jlist in groups:
        g_el = ET.SubElement(srdf, "group", {"name": gname})
        for jn in jlist:
            ET.SubElement(g_el, "joint", {"name": jn})

    wb_el = ET.SubElement(srdf, "group", {"name": "whole_body"})
    for gname, _ in groups:
        ET.SubElement(wb_el, "group", {"name": gname})

    # End-effector semantic links
    for eef_name, parent_group, parent_link, link_name in (
        ("left_hand", "left_arm", "left_wrist_roll", "left_hand_tcp"),
        ("right_hand", "right_arm", "right_wrist_roll", "right_hand_tcp"),
        ("left_foot", "left_leg", "left_ankle_roll", "left_foot_sole"),
        ("right_foot", "right_leg", "right_ankle_roll", "right_foot_sole"),
    ):
        eef_grp = ET.SubElement(srdf, "group", {"name": f"{eef_name}_eef"})
        ET.SubElement(eef_grp, "link", {"name": link_name})
        ET.SubElement(srdf, "end_effector", {
            "name": eef_name,
            "parent_link": parent_link,
            "group": f"{eef_name}_eef",
            "parent_group": parent_group,
        })

    # Group states (neutral & standing synced from standing.json)
    for state_name, val_map in (
        ("neutral", {jn: 0.0 for jn in all_rev_joints}),
        ("standing", {jn: float(standing.get(jn, 0.0)) for jn in all_rev_joints}),
    ):
        gs_el = ET.SubElement(srdf, "group_state", {"name": state_name, "group": "whole_body"})
        for jn in all_rev_joints:
            ET.SubElement(gs_el, "joint", {"name": jn, "value": f"{val_map[jn]:.6f}"})

    for (link1, link2), reason in sorted(pairs.items()):
        ET.SubElement(srdf, "disable_collisions", {
            "link1": link1,
            "link2": link2,
            "reason": reason,
        })
    _indent(srdf)
    srdf_path = MODEL_DIR / "urdf/robot2.srdf"
    srdf_path.write_text('<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(srdf, encoding="unicode") + "\n", encoding="utf-8")
    print(f"Synced {srdf_path.relative_to(PKG_ROOT)} (groups + states + end_effectors + {len(pairs)} disable_collisions pairs)")


def sync_motor_params(coupled_doc: dict) -> None:
    """Sync motor_params.yaml pos_min/pos_max for all 37 motors from zero-based coupled_limits & transmissions."""
    from robot_transmission import Axis, Model

    tr_path = MODEL_DIR / "config/transmissions.yaml"
    mp_path = MODEL_DIR / "config/motor_params.yaml"
    tr_groups = yaml.safe_load(tr_path.read_text(encoding="utf-8"))["transmissions"]
    tm = Model.load(str(MODEL_DIR / "config/motor_driver.yaml"))

    coupled_ranges: dict[str, tuple[float, float]] = {}
    for gname, gspec in coupled_doc["coupled_limits"].items():
        if gname not in tr_groups or len(tr_groups[gname].get("actuators", [])) != 2:
            continue
        j1, j2 = gspec["joints"]
        l1, l2 = gspec["lower"]
        step = float(gspec["step"])
        a1, a2 = tr_groups[gname]["actuators"]
        m1_lo, m1_hi = 1e9, -1e9
        m2_lo, m2_hi = 1e9, -1e9
        for r_i, row in enumerate(gspec["valid_rows"]):
            v1 = l1 + r_i * step
            for c_i, ch in enumerate(row):
                if ch != "1":
                    continue
                v2 = l2 + c_i * step
                qmap = {n: Axis(0.0) for n in tm.joint_names}
                qmap[j1] = Axis(v1)
                qmap[j2] = Axis(v2)
                amap = tm.joint_to_actuator(qmap)
                p1, p2 = float(amap[a1].position), float(amap[a2].position)
                m1_lo = min(m1_lo, p1)
                m1_hi = max(m1_hi, p1)
                m2_lo = min(m2_lo, p2)
                m2_hi = max(m2_hi, p2)
        coupled_ranges[a1] = (m1_lo, m1_hi)
        coupled_ranges[a2] = (m2_lo, m2_hi)

    pad = 0.05
    bounds_by_id: dict[int, tuple[float, float]] = {}
    for mid in range(1, 38):
        mname = f"motor_{mid:02d}"
        for gname, tg in tr_groups.items():
            if mname not in tg["actuators"]:
                continue
            idx = tg["actuators"].index(mname)
            red = float(tg["actuator_reduction"][idx])
            if tg["plugin"] == "transmission_interface/SimpleTransmission":
                jname = tg["joints"][0]
                jlo, jhi = [float(x) for x in coupled_doc["joint_limits"][jname]]
                mlo, mhi = (-jhi, -jlo) if red < 0 else (jlo, jhi)
                pmin = max(-3.14, round(mlo - pad, 4))
                pmax = min(3.14, round(mhi + pad, 4))
            else:
                mlo, mhi = coupled_ranges[mname]
                raw_b = [float(x) for x in tg["parameters"][f"motor{idx + 1}_bounds"].split()]
                blo, bhi = (-raw_b[1], -raw_b[0]) if red < 0 else (raw_b[0], raw_b[1])
                pmin = max(-3.14, round(max(blo, mlo - pad), 4))
                pmax = min(3.14, round(min(bhi, mhi + pad), 4))
            bounds_by_id[mid] = (pmin, pmax)
            break

    import re
    lines = mp_path.read_text(encoding="utf-8").splitlines(keepends=True)
    out = []
    for line in lines:
        m_id = re.search(r"\{\s*id:\s*(\d+)\b", line)
        if m_id:
            mid = int(m_id.group(1))
            if mid in bounds_by_id:
                pmin, pmax = bounds_by_id[mid]
                line = re.sub(r"pos_min:\s*[-+0-9.eE]+", f"pos_min: {pmin:g}", line)
                line = re.sub(r"pos_max:\s*[-+0-9.eE]+", f"pos_max: {pmax:g}", line)
        out.append(line)
    mp_path.write_text("".join(out), encoding="utf-8")
    print(f"Synced {mp_path.relative_to(PKG_ROOT)} (37 zero-based motor limits)")


def main() -> None:
    coupled_doc = sync_coupled_limits()
    sync_neck_yaml()
    joint_specs = _compute_joint_specs()
    payloads = _load_active_payloads()
    site_poses = sync_urdfs(joint_specs, payloads)
    sync_motor_params(coupled_doc)
    sync_mjcfs(coupled_doc, joint_specs, payloads, site_poses)
    base_world_pose = build_floating_mjcf(site_poses)
    build_rl_models(base_world_pose, joint_specs, site_poses)
    sync_srdf()
    sync_xacro_and_controllers()
    sync_sim_topology()
    sync_generic_profiles()


if __name__ == "__main__":
    main()

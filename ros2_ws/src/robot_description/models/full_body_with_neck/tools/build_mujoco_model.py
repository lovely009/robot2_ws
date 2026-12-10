#!/usr/bin/env python3
"""Generate MuJoCo MJCFs, URDF variants, and simulation configs for full_body_with_neck.

Derives directly from the validated 37-DOF full_body_robot assets without duplicating STL meshes,
attaching a physically compliant 3-segment ball-joint continuum neck (9 physical neck DoFs + 8
spatial elastic tendons + compliant curvature coupling to the 3 conceptual actuators neck_yaw,
neck_pitch, neck_roll) and the extracted head geometry from full_body_with_neck/meshes/.
"""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

PKG_ROOT = Path(__file__).resolve().parents[3]
BASE_DIR = PKG_ROOT / "models" / "full_body_robot"
MODEL_DIR = Path(__file__).resolve().parents[1]

# Exact neck joint specifications (aligned with full_body_with_neck.urdf & neck_assets.json)
NECK_BASE_POS = "0 0.320779 -0.0635"
# Inverse of waist_roll world quat (0.5, 0.5, 0.5, 0.5) -> (w, x, y, z) = (0.5, -0.5, -0.5, -0.5)
NECK_BASE_QUAT = "0.5 -0.5 -0.5 -0.5"
NECK_STEP_Z = "0 0 0.01575"

NECK_JOINTS = [
    ("neck_yaw", "0 0 1", -0.4329, 0.4303),
    ("neck_pitch", "0 1 0", -0.5176, 0.5215),
    ("neck_roll", "1 0 0", -0.5262, 0.5177),
]

# Compliant continuum neck parameters:
# - Each of the 3 ball-joint segments has full 3-DoF rotation (yaw, pitch, roll) with physical
#   joint stiffness/damping and per-segment mechanical stop limits.
# - 8 spatial tendons route through circumferential cable guides (R=13.5 mm) across all 3 segments,
#   mirroring the 8 HLS3640M tendon-driven cables.
# - Soft equality constraints distribute total (neck_yaw, neck_pitch, neck_roll) smoothly 1/3 per
#   segment with compliant spring-damper dynamics (solref/solimp), so external forces deflect the
#   whole neck smoothly and release causes natural elastic rebound.
SEG_ANGLE_LIMIT = 0.28  # rad per segment (~16 deg mechanical stop)
SEG_STIFFNESS = "0.4"
SEG_DAMPING = "0.08"
SEG_ARMATURE = "0.002"
COUPLE_SOLREF = "0.055 0.65"
COUPLE_SOLIMP = "0.85 0.96 0.006"
CABLE_RADIUS = 0.0135  # 13.5 mm guide circle on the Ø30 mm neck rings
CABLE_ANGLES_DEG = (0, 45, 90, 135, 180, 225, 270, 315)
CABLE_STIFFNESS = "35"
CABLE_DAMPING = "0.4"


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


def _rewrite_asset_paths(root: ET.Element) -> None:
    asset = root.find("asset")
    assert asset is not None
    for mesh in asset.findall("mesh"):
        file_attr = mesh.get("file", "")
        if file_attr and not file_attr.startswith("../"):
            mesh.set("file", f"../full_body_robot/{file_attr}")

    neck_meshes = [
        ("neck_base_vis", "meshes/neck_base.STL"),
        ("neck_yaw_vis", "meshes/neck_yaw_link.STL"),
        ("neck_pitch_vis", "meshes/neck_pitch_link.STL"),
        ("neck_upper_vis", "meshes/neck_upper.STL"),
        ("head_vis", "meshes/head.STL"),
        ("head_col", "meshes/head_collision.STL"),
    ]
    for name, rel_path in neck_meshes:
        ET.SubElement(asset, "mesh", {"name": name, "file": rel_path})


def _update_joint_position_custom(root: ET.Element) -> None:
    custom = root.find("custom")
    if custom is None:
        return
    for text_el in custom.findall("text"):
        if text_el.get("name") == "robot_sim_joint_position":
            cfg = json.loads(text_el.get("data", "{}"))
            cfg["model"] = "full_body_with_neck"
            joints = list(cfg.get("joints", []))
            for jname, _, lo, hi in NECK_JOINTS:
                if jname not in joints:
                    joints.append(jname)
                cfg.setdefault("joint_limits", {})[jname] = [lo, hi]
            cfg["joints"] = joints
            text_el.set("data", json.dumps(cfg, separators=(",", ":")))


def _add_cable_sites(body: ET.Element, prefix: str, z_m: float) -> None:
    for idx, deg in enumerate(CABLE_ANGLES_DEG, start=1):
        rad = math.radians(deg)
        x = CABLE_RADIUS * math.cos(rad)
        y = CABLE_RADIUS * math.sin(rad)
        ET.SubElement(
            body,
            "site",
            {
                "name": f"{prefix}_cable_{idx}",
                "pos": f"{x:.6f} {y:.6f} {z_m:.6f}",
                "size": "0.0012",
                "group": "2",
            },
        )


def _add_segment_ball_joints(body: ET.Element, seg_idx: int) -> None:
    for suffix, axis in (("yaw", "0 0 1"), ("pitch", "0 1 0"), ("roll", "1 0 0")):
        ET.SubElement(
            body,
            "joint",
            {
                "name": f"neck_seg{seg_idx}_{suffix}",
                "axis": axis,
                "limited": "true",
                "range": f"{-SEG_ANGLE_LIMIT} {SEG_ANGLE_LIMIT}",
                "stiffness": SEG_STIFFNESS,
                "damping": SEG_DAMPING,
                "armature": SEG_ARMATURE,
            },
        )


def _attach_neck_bodies(root: ET.Element, include_collision: bool) -> None:
    worldbody = root.find("worldbody")
    assert worldbody is not None
    waist_roll = worldbody.find(".//body[@name='waist_roll']")
    assert waist_roll is not None, "waist_roll body not found in base MJCF"

    neck_base = ET.SubElement(
        waist_roll,
        "body",
        {"name": "neck_base_link", "pos": NECK_BASE_POS, "quat": NECK_BASE_QUAT},
    )
    ET.SubElement(
        neck_base,
        "inertial",
        {
            "pos": "0.015 0 -0.095",
            "mass": "0.45",
            "fullinertia": "0.0012 0.0011 0.0005 0 0 0",
        },
    )
    ET.SubElement(
        neck_base,
        "geom",
        {
            "name": "neck_base_vis",
            "type": "mesh",
            "mesh": "neck_base_vis",
            "rgba": "0.42 0.46 0.52 1",
        },
    )
    _add_cable_sites(neck_base, "neck_base", -0.003)

    # 3 lightweight conceptual command-axis bodies hidden inside the neck servo bay.
    # They expose the 3 canonical joints (neck_yaw, neck_pitch, neck_roll) to MuJoCo actuators,
    # JointPositionTargets, and /joint_states, while compliant equality constraints couple them
    # bidirectionally to the 3 physical ball-joint continuum segments.
    for jname, axis, lo, hi in NECK_JOINTS:
        cmd_body = ET.SubElement(
            neck_base,
            "body",
            {"name": f"{jname}_command_frame", "pos": "0 0 -0.04"},
        )
        ET.SubElement(
            cmd_body,
            "joint",
            {
                "name": jname,
                "axis": axis,
                "limited": "true",
                "range": f"{lo} {hi}",
                "damping": "0.15",
                "armature": "0.005",
            },
        )
        ET.SubElement(
            cmd_body,
            "inertial",
            {"pos": "0 0 0", "mass": "0.005", "diaginertia": "1e-5 1e-5 1e-5"},
        )

    # Segment 1 (ball joint 1 + middle ring 1)
    neck_seg1 = ET.SubElement(neck_base, "body", {"name": "neck_yaw_link", "pos": "0 0 0"})
    _add_segment_ball_joints(neck_seg1, 1)
    ET.SubElement(
        neck_seg1,
        "inertial",
        {
            "pos": "0 0 0.008",
            "mass": "0.06",
            "fullinertia": "1.2e-5 1.2e-5 1.4e-5 0 0 0",
        },
    )
    ET.SubElement(
        neck_seg1,
        "geom",
        {
            "name": "neck_yaw_vis",
            "type": "mesh",
            "mesh": "neck_yaw_vis",
            "rgba": "0.42 0.46 0.52 1",
        },
    )
    _add_cable_sites(neck_seg1, "neck_seg1", 0.008)

    # Segment 2 (ball joint 2 + middle ring 2)
    neck_seg2 = ET.SubElement(neck_seg1, "body", {"name": "neck_pitch_link", "pos": NECK_STEP_Z})
    _add_segment_ball_joints(neck_seg2, 2)
    ET.SubElement(
        neck_seg2,
        "inertial",
        {
            "pos": "0 0 0.008",
            "mass": "0.06",
            "fullinertia": "1.2e-5 1.2e-5 1.4e-5 0 0 0",
        },
    )
    ET.SubElement(
        neck_seg2,
        "geom",
        {
            "name": "neck_pitch_vis",
            "type": "mesh",
            "mesh": "neck_pitch_vis",
            "rgba": "0.42 0.46 0.52 1",
        },
    )
    _add_cable_sites(neck_seg2, "neck_seg2", 0.008)

    # Segment 3 (ball joint 3 + upper mount plate + head)
    neck_head = ET.SubElement(neck_seg2, "body", {"name": "neck_head_link", "pos": NECK_STEP_Z})
    _add_segment_ball_joints(neck_head, 3)
    # Full inertia order in MuJoCo: ixx iyy izz ixy ixz iyz
    ET.SubElement(
        neck_head,
        "inertial",
        {
            "pos": "0.040949 -3.2e-05 0.113748",
            "mass": "0.903942",
            "fullinertia": (
                "0.000901571146 0.000624301323 0.000755605991 "
                "-3.4532446e-07 8.07240105e-05 1.49929657e-07"
            ),
        },
    )
    ET.SubElement(
        neck_head,
        "geom",
        {
            "name": "neck_upper_vis",
            "type": "mesh",
            "mesh": "neck_upper_vis",
            "rgba": "0.42 0.46 0.52 1",
        },
    )
    ET.SubElement(
        neck_head,
        "geom",
        {
            "name": "head_vis",
            "type": "mesh",
            "mesh": "head_vis",
            "rgba": "0.88 0.90 0.92 1",
        },
    )
    _add_cable_sites(neck_head, "neck_head", 0.010)

    # Add 8 elastic spatial routing cables (tendons) spanning base -> seg1 -> seg2 -> head
    tendon_el = root.find("tendon")
    if tendon_el is None:
        tendon_el = ET.SubElement(root, "tendon")
    for idx in range(1, len(CABLE_ANGLES_DEG) + 1):
        sp = ET.SubElement(
            tendon_el,
            "spatial",
            {
                "name": f"neck_cable_{idx}",
                "width": "0.0010",
                "rgba": "0.82 0.68 0.34 0.85",
                "stiffness": CABLE_STIFFNESS,
                "damping": CABLE_DAMPING,
            },
        )
        for prefix in ("neck_base", "neck_seg1", "neck_seg2", "neck_head"):
            ET.SubElement(sp, "site", {"site": f"{prefix}_cable_{idx}"})

    # Add compliant curvature-distribution constraints: each segment takes ~1/3 of total bend/twist,
    # with soft spring-damper solref/solimp so the neck flexes naturally under inertia & external loads.
    eq_el = root.find("equality")
    if eq_el is None:
        eq_el = ET.SubElement(root, "equality")
    for seg_idx in (1, 2, 3):
        for axis_name in ("yaw", "pitch", "roll"):
            ET.SubElement(
                eq_el,
                "joint",
                {
                    "name": f"neck_flex_seg{seg_idx}_{axis_name}",
                    "joint1": f"neck_seg{seg_idx}_{axis_name}",
                    "joint2": f"neck_{axis_name}",
                    "polycoef": "0 0.3333333333 0 0 0",
                    "solref": COUPLE_SOLREF,
                    "solimp": COUPLE_SOLIMP,
                },
            )

    if include_collision:
        ET.SubElement(
            neck_head,
            "geom",
            {
                "name": "head_self_col",
                "class": "self_collision",
                "mesh": "head_col",
            },
        )
        contact = root.find("contact")
        if contact is None:
            contact = ET.SubElement(root, "contact")
        for b1, b2 in [
            ("neck_head_link", "neck_pitch_link"),
            ("neck_head_link", "neck_yaw_link"),
            ("neck_head_link", "neck_base_link"),
            ("neck_head_link", "waist_roll"),
        ]:
            ET.SubElement(contact, "exclude", {"body1": b1, "body2": b2})


def _attach_neck_actuators(root: ET.Element, torque_mode: bool) -> None:
    actuator = root.find("actuator")
    assert actuator is not None
    # Compliant position servos on the 3 canonical neck axes (kp=22, kv=1.5):
    # strong enough to support the 0.90 kg head under gravity while allowing realistic
    # spring-damper deflection under inertia or external perturbation.
    for jname, _, lo, hi in NECK_JOINTS:
        attrs = {
            "name": jname,
            "joint": jname,
            "kp": "22",
            "kv": "1.5",
            "ctrlrange": f"{lo} {hi}",
            "forcelimited": "true",
            "forcerange": "-4 4",
        }
        ET.SubElement(actuator, "position", attrs)


def _update_statistic(root: ET.Element) -> None:
    stat = root.find("statistic")
    if stat is not None:
        stat.set("center", "0 0 0.90")
        stat.set("extent", "1.55")


def build_mjcf(src_xml: Path, dst_xml: Path, torque_mode: bool) -> None:
    tree = ET.parse(src_xml)
    root = tree.getroot()
    root.set("model", "Full body with neck 40-DOF robot")
    _rewrite_asset_paths(root)
    _update_joint_position_custom(root)
    _update_statistic(root)
    _attach_neck_bodies(root, include_collision=torque_mode)
    _attach_neck_actuators(root, torque_mode=torque_mode)
    _indent(root)
    dst_xml.parent.mkdir(parents=True, exist_ok=True)
    dst_xml.write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")
    print(f"Wrote {dst_xml.relative_to(PKG_ROOT)}")


def build_urdf_variants() -> None:
    main_urdf = MODEL_DIR / "urdf" / "full_body_with_neck.urdf"
    standing_urdf = MODEL_DIR / "urdf" / "full_body_with_neck.standing.urdf"
    standalone_urdf = MODEL_DIR / "urdf" / "full_body_with_neck.standalone.urdf"

    standing_urdf.write_text(main_urdf.read_text(encoding="utf-8"), encoding="utf-8")
    print(f"Wrote {standing_urdf.relative_to(PKG_ROOT)}")

    base_standalone = ET.parse(BASE_DIR / "urdf" / "full_body_robot.standalone.urdf").getroot()
    base_standalone.set("name", "full_body_with_neck")
    main_root = ET.parse(main_urdf).getroot()
    neck_link_names = {"neck_base_link", "neck_yaw_link", "neck_pitch_link", "neck_head_link"}
    neck_joint_names = {"waist_roll_to_neck_base", "neck_yaw", "neck_pitch", "neck_roll"}

    for elem in main_root:
        if (elem.tag == "link" and elem.get("name") in neck_link_names) or (
            elem.tag == "joint" and elem.get("name") in neck_joint_names
        ):
            base_standalone.append(copy.deepcopy(elem))

    _indent(base_standalone)
    standalone_urdf.write_text(ET.tostring(base_standalone, encoding="unicode") + "\n", encoding="utf-8")
    print(f"Wrote {standalone_urdf.relative_to(PKG_ROOT)}")


def build_sim_configs() -> None:
    cfg_dir = MODEL_DIR / "config"
    sim_topo = yaml.safe_load((BASE_DIR / "config" / "simulation_topology.yaml").read_text(encoding="utf-8"))
    sim_topo["simulation"]["model"] = "full_body_with_neck"
    sim_topo["simulation"]["mujoco_model"] = "full_body_with_neck.torque.xml"
    ev = sim_topo["simulation"].get("cad_motor_evidence")
    if isinstance(ev, dict) and isinstance(ev.get("file"), str) and not ev["file"].startswith("../"):
        ev["file"] = f"../full_body_robot/{ev['file']}"
    (cfg_dir / "simulation_topology.yaml").write_text(
        "# 40-DOF 模型（37 轴 CAN 力矩仿真 + 3 节柔性颈部位置保持）；派生自 full_body_robot。\n"
        + yaml.safe_dump(sim_topo, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )
    print(f"Wrote {(cfg_dir / 'simulation_topology.yaml').relative_to(PKG_ROOT)}")

    for fname in ("motor_driver.simulation.yaml", "transmissions.simulation.yaml"):
        src = BASE_DIR / "config" / fname
        dst = cfg_dir / fname
        text = src.read_text(encoding="utf-8").replace(
            "full_body_robot.torque.xml", "full_body_with_neck.torque.xml"
        )
        dst.write_text(text, encoding="utf-8")
        print(f"Wrote {dst.relative_to(PKG_ROOT)}")


def main() -> None:
    build_mjcf(
        BASE_DIR / "mujoco" / "full_body_robot.xml",
        MODEL_DIR / "mujoco" / "full_body_with_neck.xml",
        torque_mode=False,
    )
    build_mjcf(
        BASE_DIR / "mujoco" / "full_body_robot.torque.xml",
        MODEL_DIR / "mujoco" / "full_body_with_neck.torque.xml",
        torque_mode=True,
    )
    build_urdf_variants()
    build_sim_configs()


if __name__ == "__main__":
    main()

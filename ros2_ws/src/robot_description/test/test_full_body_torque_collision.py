"""Self-collision verification for full_body_robot.torque.xml (no floor interaction)."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest


MODEL = Path(__file__).resolve().parents[1] / "models/full_body_robot"
TORQUE_XML = MODEL / "mujoco/full_body_robot.torque.xml"


def _load_torque_model():
    mujoco = pytest.importorskip("mujoco")
    root = ET.parse(TORQUE_XML).getroot()
    root.find("compiler").set("meshdir", str(MODEL))
    return mujoco, mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def test_torque_mjcf_has_self_collision_without_floor():
    mujoco, model = _load_torque_model()
    for idx in range(model.ngeom):
        assert model.geom_type[idx] != mujoco.mjtGeom.mjGEOM_PLANE

    root = ET.parse(TORQUE_XML).getroot()
    coll_geoms = [g for g in root.iter("geom") if g.get("class") == "self_collision"]
    assert len(coll_geoms) == 38

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert data.ncon == 0


def test_torque_mjcf_self_collision_blocks_arm_torso_penetration():
    mujoco, model = _load_torque_model()
    data = mujoco.MjData(model)
    sh_roll_q = int(model.joint("left_shoulder_roll").qposadr[0])
    sh_roll_v = int(model.joint("left_shoulder_roll").dofadr[0])
    act_idx = int(
        next(
            i
            for i in range(model.nu)
            if model.actuator_trnid[i, 0] == model.joint("left_shoulder_roll").id
        )
    )

    contacts_seen = 0
    for _ in range(300):
        data.ctrl[:] = 0.0
        data.ctrl[act_idx] = -25.0
        mujoco.mj_step(model, data)
        contacts_seen = max(contacts_seen, int(data.ncon))

    assert contacts_seen > 0
    assert np.isfinite(data.qpos).all()
    assert abs(float(data.qpos[sh_roll_q])) < 2.0
    assert abs(float(data.qvel[sh_roll_v])) < 10.0

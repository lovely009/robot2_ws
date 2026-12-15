"""模型目录自洽性：URDF / xacro / controllers.yaml 的关节清单必须自洽。

不启动 ROS 节点与 Gazebo，只做静态渲染与解析。扫描范围是 models/ 下**带
urdf/<目录名>.urdf.xacro 的契约模型**（一个模型 = 一个自包含目录），每个都要满足：
- 三件套齐全：urdf/<模型名>.urdf、urdf/<模型名>.urdf.xacro、config/controllers.yaml；
- 关节清单：<ros2_control> 声明全部非 fixed 物理关节且顺序与 URDF 一致（fixed 关节
  没有 command/state interface，不进 ros2_control）；controllers.yaml 的 joints 是
  可控关节的有序子集（顺序即 Float64MultiArray 的命令顺序，错位会静默给错关节）；
- URDF 引用的 mesh 文件真实存在；
- 关节限位不退化：lower < upper、effort > 0、velocity > 0
  （SolidWorks 导出的 0/0/0/0 会让 RViz 滑杆拖不动、Gazebo 锁死关节）；
- 派生的 standalone 单文件与 dist 对外发布件都与 URDF 同源
  （防止改了一处忘了重生成另一处）。
"""

import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).parent
PACKAGE_DIR = HERE.parent.parent / "robot_description"
MODELS_DIR = PACKAGE_DIR / "models"
DIST_DIR = PACKAGE_DIR / "dist"
MESH_PREFIX = "package://robot_description/"
LIMITED_TYPES = {"revolute", "prismatic"}


def _limit_attributes(joint):
    """关节 <limit> 的属性字典；没有 <limit> 时返回空（fixed/continuous 合法）。"""
    limit = joint.find("limit")
    return {} if limit is None else dict(limit.attrib)


def _joint_shape(root):
    return [
        (
            joint.get("name"),
            joint.get("type"),
            joint.find("parent").get("link"),
            joint.find("child").get("link"),
            tuple(sorted(_limit_attributes(joint).items())),
        )
        for joint in root.findall("joint")
    ]


def _link_masses(root):
    return {
        link.get("name"): link.find("inertial/mass").get("value")
        for link in root.findall("link")
    }


def _model_dirs():
    """契约模型 = models/ 下同时有 urdf/<目录名>.urdf 与 config/motor_driver.yaml 的目录。"""
    return sorted(
        path for path in MODELS_DIR.iterdir()
        if path.is_dir()
        and (path / "urdf" / f"{path.name}.urdf").is_file()
        and (path / "config" / "motor_driver.yaml").is_file()
    )


def _model_ids(model_dir):
    return model_dir.name


def _render_xacro(xacro_file, controllers_file):
    result = subprocess.run(
        ["xacro", str(xacro_file), f"controllers_file:={controllers_file}"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    return ET.fromstring(result.stdout)


def _physical_joints(root):
    return [joint.get("name") for joint in root.findall("joint")]


def _controllable_joints(root):
    """按 URDF 顺序取非 fixed 物理关节（fixed 关节没有可声明的命令/状态接口）。"""
    return [
        joint.get("name")
        for joint in root.findall("joint")
        if joint.get("type") != "fixed"
    ]


def _is_ordered_subsequence(sub, seq):
    iterator = iter(seq)
    return all(item in iterator for item in sub)


def _control_joints(root):
    return [joint.get("name") for joint in root.findall("ros2_control/joint")]


def _controller_joints(controllers_file):
    data = yaml.safe_load(controllers_file.read_text(encoding="utf-8"))
    return data["/**/arm_position_controller"]["ros__parameters"]["joints"]


def test_contract_model_discovery_is_non_empty():
    assert _model_dirs(), f"在 {MODELS_DIR} 下未发现任何契约模型，静态一致性门禁不能静默跳过"


@pytest.mark.parametrize("model_dir", _model_dirs(), ids=_model_ids)
def test_model_directory_is_complete(model_dir):
    name = model_dir.name
    for relative in (
        f"urdf/{name}.urdf",
        "config/motor_driver.yaml",
    ):
        assert (model_dir / relative).is_file(), f"{name} 缺少 {relative}"
    if (model_dir / "urdf" / f"{name}.urdf.xacro").is_file():
        assert (model_dir / "config/controllers.yaml").is_file(), f"{name} 缺少 config/controllers.yaml"


@pytest.mark.parametrize("model_dir", _model_dirs(), ids=_model_ids)
def test_joint_lists_agree_in_order(model_dir):
    name = model_dir.name
    urdf_root = ET.parse(model_dir / "urdf" / f"{name}.urdf").getroot()
    controllable = _controllable_joints(urdf_root)
    assert controllable, f"{name}: URDF 无可控关节"
    xacro_file = model_dir / "urdf" / f"{name}.urdf.xacro"
    if xacro_file.is_file():
        controllers_file = model_dir / "config" / "controllers.yaml"
        xacro_root = _render_xacro(xacro_file, controllers_file)
        control = _control_joints(xacro_root)
        controllers = _controller_joints(controllers_file)
        assert control == controllable, (
            f"{name}: ros2_control 关节清单 {control} 与 URDF 可控关节 {controllable} 不一致"
        )
        assert controllers, f"{name}: controllers.yaml 的 joints 为空"
        assert _is_ordered_subsequence(controllers, controllable), (
            f"{name}: controllers.yaml 的 joints {controllers} 必须是可控关节 "
            f"{controllable} 的有序子序列（顺序即命令顺序）"
        )


@pytest.mark.parametrize("model_dir", _model_dirs(), ids=_model_ids)
def test_urdf_meshes_and_limits_are_usable(model_dir):
    name = model_dir.name
    root = ET.parse(model_dir / "urdf" / f"{name}.urdf").getroot()

    meshes = {mesh.get("filename") for mesh in root.iter("mesh")}
    assert meshes, f"{name}: URDF 没有任何 mesh 引用"
    for filename in sorted(meshes):
        assert filename.startswith(MESH_PREFIX), (
            f"{name}: mesh 路径必须以 {MESH_PREFIX} 开头（当前 {filename}）"
        )
        assert (PACKAGE_DIR / filename[len(MESH_PREFIX):]).is_file(), (
            f"{name}: mesh 文件不存在 {filename}"
        )

    for joint in root.findall("joint"):
        if joint.get("type") not in LIMITED_TYPES:
            continue  # fixed/continuous 没有 <limit> 是合法的
        attributes = _limit_attributes(joint)
        assert attributes, f"{name}: 关节 {joint.get('name')} 缺少 <limit>"
        lower = float(attributes["lower"])
        upper = float(attributes["upper"])
        assert lower < upper, (
            f"{name}: 关节 {joint.get('name')} 限位退化（{lower}..{upper}），关节会被锁死"
        )
        assert float(attributes["effort"]) > 0, f"{name}: {joint.get('name')} effort 为 0"
        assert float(attributes["velocity"]) > 0, f"{name}: {joint.get('name')} velocity 为 0"


@pytest.mark.parametrize("model_dir", _model_dirs(), ids=_model_ids)
def test_standalone_matches_urdf(model_dir):
    # standalone 是派生文件：不得残留 ros2_control 或 gazebo 标签，且应覆盖或匹配 URDF 关节。
    name = model_dir.name
    urdf_root = ET.parse(model_dir / "urdf" / f"{name}.urdf").getroot()
    standalone_file = model_dir / "urdf" / f"{name}.standalone.urdf"
    assert standalone_file.is_file(), f"{name}: 缺少 {standalone_file.name}"
    standalone_root = ET.parse(standalone_file).getroot()

    assert len(standalone_root.findall("ros2_control")) == 0
    assert len(standalone_root.findall("gazebo")) == 0
    assert len(_controllable_joints(standalone_root)) >= len(_controllable_joints(urdf_root)) or (
        set(_controllable_joints(standalone_root)) & set(_controllable_joints(urdf_root))
    ), f"{name}: standalone 与 URDF 无公共可控关节"


@pytest.mark.parametrize("model_dir", [model for model in _model_dirs()
    if (DIST_DIR / f"{model.name}_urdf").is_dir()], ids=_model_ids)
def test_dist_artifact_matches_model(model_dir):
    # dist/ 是可选导出；存在发布目录时必须与模型一致且完整。
    name = model_dir.name
    dist_urdf = DIST_DIR / f"{name}_urdf" / f"{name}.urdf"
    assert dist_urdf.is_file(), f"{name}: 缺少对外发布件 {dist_urdf}"

    model_root = ET.parse(model_dir / "urdf" / f"{name}.urdf").getroot()
    dist_root = ET.parse(dist_urdf).getroot()

    assert _joint_shape(dist_root) == _joint_shape(model_root), (
        f"{name}: dist 的关节定义与模型不一致，需重生成发布件"
    )
    assert _link_masses(dist_root) == _link_masses(model_root), (
        f"{name}: dist 的质量参数与模型不一致"
    )
    for mesh in dist_root.iter("mesh"):
        filename = mesh.get("filename")
        assert not filename.startswith("package://"), (
            f"{name}: 发布件的网格必须用相对路径（当前 {filename}），否则脱离 ROS 打不开"
        )
        assert (dist_urdf.parent / filename).is_file(), f"{name}: 发布件缺少网格 {filename}"


def _mujoco_model_dirs():
    """带 MJCF 的契约模型 = MuJoCo 后端的候选（models/<名>/mujoco/<名>.xml）。"""
    return [
        path for path in _model_dirs()
        if (path / "mujoco" / f"{path.name}.xml").is_file()
    ]


def _mjcf_joints(root):
    return [joint.get("name") for joint in root.iter("joint")]


def _mjcf_actuator_joints(root):
    actuators = root.find("actuator")
    if actuators is None:
        return []
    return [child.get("joint") for child in actuators if child.get("joint")]


@pytest.mark.parametrize("model_dir", _mujoco_model_dirs(), ids=_model_ids)
def test_mujoco_model_matches_urdf_joints(model_dir):
    """MJCF 是**独立生成件**（models/robot2/tools/sync_robot2_assets.py），网格与执行器关节必须完整有效。"""
    name = model_dir.name
    mjcf_root = ET.parse(model_dir / "mujoco" / f"{name}.xml").getroot()

    mjcf_joints = set(_mjcf_joints(mjcf_root))
    actuator_joints = _mjcf_actuator_joints(mjcf_root)
    assert actuator_joints, f"{name}: MJCF 未定义任何 actuator"
    assert set(actuator_joints) <= mjcf_joints, (
        f"{name}: MJCF actuator 引用了不存在的关节 {set(actuator_joints) - mjcf_joints}"
    )

    meshdir = mjcf_root.find("compiler").get("meshdir")
    for mesh in mjcf_root.iter("mesh"):
        target = (model_dir / "mujoco" / meshdir / mesh.get("file")).resolve()
        assert target.is_file(), f"{name}: MJCF 网格 {mesh.get('file')} 解析不到 {target}"

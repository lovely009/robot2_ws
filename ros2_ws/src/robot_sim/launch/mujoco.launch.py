"""启动 MuJoCo 仿真（自写力矩直通桥）+ 关节状态发布。

模型由 `model:=` 选择，需要 `models/<模型名>/mujoco/<模型名>.xml`
（由 `models/<模型名>/tools/sync_robot2_assets.py` 生成）。

使用 `scripts/mujoco_effort_bridge.py`，与 Gazebo 保持相同话题契约：

  订阅 /arm_effort_controller/commands（Float64MultiArray，命令个数 = 模型
  arm_effort_controller 的关节数；robot2 为 40）
  发布 /joint_states 与 /clock

MJCF 声明 robot_sim_control_mode=viewer_position 时，关节状态和 /clock 使用同一仿真时间。
带 robot_sim_joint_position 配置的模型同时接收工作台专用的位置目标。

`joint_names` 参数（逗号分隔的有序关节名，默认空）会交给桥做**按名字**的命令映射：
`simulation.launch.py` 的 `backend:=mujoco` 会传拓扑顺序的关节名，避免依赖
「MJCF 关节顺序恰好等于拓扑顺序」这个巧合。留空则按 MJCF 顺序（手工操作时用）。

控制方式（数组长度与顺序由 `joint_names` 决定；留空时按 MJCF 关节顺序）：

  ros2 topic pub -r 50 /arm_effort_controller/commands \\
    std_msgs/msg/Float64MultiArray "{data: [1.5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]}"

参数：model / mujoco_model / joint_names / headless / control_hz / sim_speed_factor /
command_timeout_s。

Wayland 下通过进程环境强制 pyGLFW 使用 X11，避免 viewer 自旋阻塞状态发布。
必须在导入 mujoco/glfw 前设置，并删除 WAYLAND_DISPLAY；因此传完整 env。
"""

import os
import shutil
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# mujoco_ros2_control 的 apt 包会建这个 venv（里面有 mujoco python 包）；
# 找不到就退回系统 python3，由桥脚本自己报告 import 失败。
VENV_PYTHON = Path.home() / ".ros/ros2_control/.venv/bin/python"
TRUTHY = {"1", "true", "yes", "on"}


def _bridge_environment() -> dict:
    """给桥进程一份清理过的环境（见模块 docstring 里 pyGLFW 那段）。

    必须删除 `WAYLAND_DISPLAY` 而不是置空：glfw 只看变量在不在。`additional_env` 只能
    增改不能删，所以这里传整份 `env`。
    """
    environment = dict(os.environ)
    if environment.get("XDG_SESSION_TYPE") == "wayland" and environment.get("DISPLAY"):
        environment["PYGLFW_LIBRARY_VARIANT"] = "x11"
        environment.pop("WAYLAND_DISPLAY", None)
    chinese_runtime = Path.home() / ".cache/robot2-mujoco-zh/runtime"
    chinese_font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if ((chinese_runtime / "build.json").is_file()
            and (chinese_runtime / "mujoco/libmujoco.so.3.6.0").is_file()
            and chinese_font.is_file()):
        environment["MUJOCO_LANGUAGE"] = "zh_CN"
        environment["MUJOCO_ZH_FONT"] = str(chinese_font)
        pythonpath = environment.get("PYTHONPATH", "")
        environment["PYTHONPATH"] = str(chinese_runtime) + (
            os.pathsep + pythonpath if pythonpath else "")
    return environment


def _resolve_mjcf_for_base(model_path: Path, fixed_base: bool) -> Path:
    """When fixed_base is False, switch <name>.xml to sibling <name>.floating.xml."""
    if fixed_base or model_path.name.endswith(".floating.xml"):
        return model_path
    floating_path = model_path.with_name(f"{model_path.stem}.floating.xml")
    if not floating_path.is_file():
        raise RuntimeError(
            f"浮动基座模式需要 {floating_path.name}，但未找到：{floating_path}"
        )
    return floating_path


def _launch_setup(context):
    """把启动参数写成临时 params 文件交给桥节点（避免在命令行里拼长参数串）。"""
    model = LaunchConfiguration("model").perform(context)
    fixed_base = LaunchConfiguration("fixed_base").perform(context).lower() in TRUTHY
    gravity = LaunchConfiguration("gravity").perform(context).lower() in TRUTHY
    spawn_z = float(LaunchConfiguration("spawn_z").perform(context))
    model_path = _resolve_mjcf_for_base(
        Path(LaunchConfiguration("mujoco_model").perform(context)), fixed_base
    )
    model_dir = Path(get_package_share_directory("robot_description")) / "models" / model
    variant = "standalone"
    if model == "robot2" and model_path.resolve() in {
        (model_dir / "mujoco" / filename).resolve()
        for filename in (
            f"{model}.xml",
            f"{model}.torque.xml",
            f"{model}.floating.xml",
            f"{model}.torque.floating.xml",
        )
    }:
        variant = "standing"
    urdf = (model_dir / "urdf" / f"{model}.{variant}.urdf").read_text()
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"robot_description": ParameterValue(urdf, value_type=str), "use_sim_time": True}],
    )
    parameters = {
        "mujoco_effort_bridge": {
            "ros__parameters": {
                "mujoco_model": str(model_path),
                "effort_topic": "/arm_effort_controller/commands",
                "joint_states_topic": "/joint_states",
                "joint_names": LaunchConfiguration("joint_names").perform(context),
                "control_hz": float(LaunchConfiguration("control_hz").perform(context)),
                "command_timeout_s": float(
                    LaunchConfiguration("command_timeout_s").perform(context)
                ),
                "sim_speed_factor": float(
                    LaunchConfiguration("sim_speed_factor").perform(context)
                ),
                "headless": LaunchConfiguration("headless").perform(context).lower() in TRUTHY,
                "gravity": gravity,
                "spawn_z": spawn_z,
                "position_input": LaunchConfiguration('position_input').perform(context).lower() in TRUTHY,
                "registered_input_topic": "/robot_sim/registered_input_joints",
                "registry_timeout_s": 0.5,
                "hold_groups": LaunchConfiguration("hold_groups").perform(context),
            }
        }
    }
    directory = Path(tempfile.mkdtemp(prefix="mujoco_bridge_"))
    params_file = directory / "bridge.yaml"
    params_file.write_text(yaml.safe_dump(parameters, sort_keys=False), encoding="utf-8")

    python = str(VENV_PYTHON) if VENV_PYTHON.is_file() else "python3"
    bridge_script = (
        Path(get_package_prefix("robot_sim"))
        / "lib"
        / "robot_sim"
        / "mujoco_effort_bridge.py"
    )
    bridge = ExecuteProcess(
        cmd=[python, "-u", str(bridge_script), "--ros-args", "--params-file", str(params_file)],
        output="both",
        emulate_tty=True,
        env=_bridge_environment(),
    )
    def cleanup(_context):
        shutil.rmtree(directory, ignore_errors=True)
        return []

    return [robot_state_publisher, bridge, RegisterEventHandler(OnShutdown(
        on_shutdown=[OpaqueFunction(function=cleanup)]))]


def generate_launch_description():
    pkg_share = FindPackageShare("robot_description")
    model = LaunchConfiguration("model")
    return LaunchDescription(
        [
            DeclareLaunchArgument("model", default_value="robot2",
                                  description="models/ 下的模型目录名"),
            DeclareLaunchArgument(
                "mujoco_model",
                default_value=PathJoinSubstitution(
                    [pkg_share, "models", model, "mujoco", [model, ".xml"]]
                ),
                description="MJCF 路径（默认取模型目录的 mujoco/<模型名>.xml）",
            ),
            DeclareLaunchArgument(
                "joint_names",
                default_value="",
                description="逗号分隔的有序关节名，交给桥按名字映射命令数组；"
                            "空 = 按 MJCF 关节顺序（手工 pub 时用）",
            ),
            DeclareLaunchArgument("headless", default_value="false",
                                  description="true = 不开 MuJoCo viewer 窗口"),
            DeclareLaunchArgument("gravity", default_value="true",
                                  description="false = 运行期将 MuJoCo 重力清零"),
            DeclareLaunchArgument("fixed_base", default_value="true",
                                  description="false = 加载浮动基座 MJCF（<模型>.floating.xml）"),
            DeclareLaunchArgument("spawn_z", default_value="0.0",
                                  description="模型根节点生成高度偏移（m）"),
            DeclareLaunchArgument('position_input', default_value='false',
                                  description='接收外部位置数组驱动现有位置执行器（HIL）'),
            DeclareLaunchArgument(
                'hold_groups',
                default_value='',
                description='JSON：耦合组 [{inputs:[...],outputs:[...]}]，由上层从'
                            'motor_topology.yaml + driver 构造；空=直连 fallback',
            ),
            DeclareLaunchArgument("control_hz", default_value="100.0",
                                  description="控制/发布频率。HIL 闭环里它决定"
                                              "被控对象状态帧的节拍，是 PD 回路的"
                                              "死区主项（100 Hz ⇒ 10ms 一拍）；"
                                              "kp=30/kd=1 在合成 ~20ms 死区下正好"
                                              "压线（2026-10-14 实测 ±1 rad 极限环）。"
                                              "物理步数同比减少，CPU 基本不变"),
            DeclareLaunchArgument("sim_speed_factor", default_value="1.0",
                                  description="仿真速度倍率（1.0 = 实时）"),
            DeclareLaunchArgument("command_timeout_s", default_value="0.5",
                                  description="命令超时（秒）后力矩清零"),
            OpaqueFunction(function=_launch_setup),
        ]
    )

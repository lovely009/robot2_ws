"""主机 JTC → MicroRosSystem；由 robot.launch.py 组合唯一的主机桥。"""
import math
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnShutdown, OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_transmission import Model
from motor_hardware_interface.control_subset import materialize_control_subset
from motor_hardware_interface.helpers import (
    default_follow_velocity_limits, default_gravity_joint_effort_gains,
    disabled_gravity_joints, gravity_excluded_joints,
    gravity_ignored_joints, resolve_gravity_urdf,
)
from motor_hardware_interface.self_collision_pusher import resolve_collision_assets
from motor_hardware_interface.topic_bridge import BridgeError
from motor_hardware_interface.transmission_bridge import (
    default_joint_limits_file, load_persisted_joint_limits,
)


def hardware_description(config_file, urdf_file, hardware_plugin='motor_hardware_interface/MicroRosSystem',
                         joint_limits_overrides=None):
    config_file = str(Path(config_file).resolve(strict=True))
    model = Model.load(config_file)
    ids = list(model.actuator_ids.values())
    if not 0 < len(ids) <= 37 or len(set(ids)) != len(ids) or any(not 1 <= i <= 64 for i in ids):
        raise ValueError('MCU motor_id 必须全局唯一、在 1..64 内，且总数不超过 37')
    root = ET.parse(Path(urdf_file).resolve(strict=True)).getroot()
    if root.tag != 'robot' or any('xacro' in element.tag for element in root.iter()):
        raise ValueError('urdf_file 必须是展开后的 robot URDF')
    joint_nodes = root.findall('joint')
    joints_by_name = {joint.get('name'): joint for joint in joint_nodes}
    if len(joints_by_name) != len(joint_nodes):
        raise ValueError('URDF 关节名重复')
    for existing in root.findall('ros2_control'):
        root.remove(existing)
    control = ET.SubElement(root, 'ros2_control', {'name': 'micro_ros_system', 'type': 'system'})
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = hardware_plugin
    ET.SubElement(hardware, 'param', {'name': 'config_file'}).text = config_file
    joints = list(model.joint_names)
    for name in joints:
        real_joint = joints_by_name.get(name)
        if (real_joint is None or real_joint.get('type') not in ('revolute', 'prismatic', 'continuous')
                or real_joint.find('mimic') is not None):
            raise ValueError(f'{name} 必须是 URDF 中独立的活动关节')
        limits = real_joint.find('limit')
        try:
            velocity = float(limits.get('velocity'))
            effort = float(limits.get('effort'))
            if not all(math.isfinite(v) and v > 0 for v in (velocity, effort)):
                raise ValueError()
            position = None
            if real_joint.get('type') != 'continuous':
                position = (float(limits.get('lower')), float(limits.get('upper')))
                if not all(math.isfinite(v) for v in position) or position[0] >= position[1]:
                    raise ValueError()
        except (AttributeError, TypeError, ValueError) as error:
            raise ValueError(f'{name} 缺少有效的位置/速度限位') from error
        if joint_limits_overrides and name in joint_limits_overrides:
            override = joint_limits_overrides[name]
            if (not isinstance(override, (tuple, list)) or len(override) != 2
                    or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                               for v in override)
                    or override[0] >= override[1]):
                raise ValueError(f'{name} 持久化限位无效')
            position = (float(override[0]), float(override[1]))
        joint = ET.SubElement(control, 'joint', {'name': name})
        for channel, bounds in (('position', position), ('velocity', (-velocity, velocity)),
                                ('effort', (-effort, effort))):
            interface = ET.SubElement(joint, 'command_interface', {'name': channel})
            if bounds:
                for key, value in zip(('min', 'max'), bounds):
                    ET.SubElement(interface, 'param', {'name': key}).text = str(value)
        for channel in ('position', 'velocity', 'effort'):
            ET.SubElement(joint, 'state_interface', {'name': channel})
    return ET.tostring(root, encoding='unicode'), joints


def _validate_joint_effort_gains(joint_effort_gains, joints):
    if joint_effort_gains is None:
        return {}
    if not isinstance(joint_effort_gains, dict):
        raise ValueError('joint_effort_gains 必须是关节名到 [0,2] 增益的映射')
    allowed = set(joints)
    validated = {}
    for name, value in joint_effort_gains.items():
        if not isinstance(name, str) or name not in allowed:
            raise ValueError(f'joint_effort_gains 包含未知关节: {name}')
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'joint_effort_gains.{name} 必须是 [0,2] 内的有限数值')
        gain = float(value)
        if not math.isfinite(gain) or not 0.0 <= gain <= 2.0:
            raise ValueError(f'joint_effort_gains.{name} 必须是 [0,2] 内的有限数值')
        validated[name] = gain
    return validated


def load_joint_effort_gains(config_file, joints):
    if not config_file:
        return {}
    path = Path(config_file).resolve(strict=True)
    document = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(document, dict) or set(document) != {'joint_effort_gains'}:
        raise ValueError('gravity_config_file 必须只包含 joint_effort_gains 映射')
    if not isinstance(document['joint_effort_gains'], dict):
        raise ValueError('joint_effort_gains 必须是关节名到 [0,1] 增益的映射')
    return _validate_joint_effort_gains(document['joint_effort_gains'], joints)


def gravity_urdf_file(urdf_file, joints):
    """Use the 37-DOF physical URDF for gravity compensation when HIL URDF adds auxiliary joints."""
    return resolve_gravity_urdf(urdf_file, joints)


def controller_parameters(joints, urdf_file, joint_effort_gains=None, gravity_urdf=None,
                          ignored_gravity_joints=None, assumed_zero_gravity_joints=None,
                          collision_urdf='', collision_srdf='', collision_enabled=False,
                          collision_margin_m=0.020, follow_velocity_limits=None):
    nodes = {joint.get('name'): joint for joint in ET.parse(urdf_file).getroot().findall('joint')}
    gravity_parameters = {
        'joints': list(joints), 'urdf_file': gravity_urdf or urdf_file,
        'enabled': False, 'effort_gain': 1.0,
        'collision_enabled': bool(collision_enabled and collision_urdf),
        'collision_margin_m': float(collision_margin_m),
    }
    if collision_urdf:
        gravity_parameters['collision_urdf_file'] = str(collision_urdf)
    if collision_srdf:
        gravity_parameters['collision_srdf_file'] = str(collision_srdf)
    if ignored_gravity_joints:
        gravity_parameters['ignored_joints'] = list(ignored_gravity_joints)
    if assumed_zero_gravity_joints:
        gravity_parameters['assumed_zero_joints'] = list(assumed_zero_gravity_joints)
    validated_gains = _validate_joint_effort_gains(joint_effort_gains, joints)
    if validated_gains:
        gravity_parameters['joint_effort_gains'] = validated_gains
    follow_max_vel = []
    allowed_follow = set(joints)
    if follow_velocity_limits is not None:
        if not isinstance(follow_velocity_limits, dict):
            raise ValueError('follow_velocity_limits 必须是关节名到正速度上限的映射')
        unknown_follow = set(follow_velocity_limits) - allowed_follow
        if unknown_follow:
            raise ValueError(f'follow_velocity_limits 包含未知关节: {sorted(unknown_follow)[0]}')
    for name in joints:
        urdf_vel = float(nodes[name].find('limit').get('velocity'))
        if follow_velocity_limits and name in follow_velocity_limits:
            raw_cap = follow_velocity_limits[name]
            if isinstance(raw_cap, bool) or not isinstance(raw_cap, (int, float)):
                raise ValueError(f'follow_velocity_limits.{name} 必须是 > 0 的有限数值')
            cap = float(raw_cap)
            if not math.isfinite(cap) or cap <= 0.0:
                raise ValueError(f'follow_velocity_limits.{name} 必须是 > 0 的有限数值')
            follow_max_vel.append(min(urdf_vel, cap))
        else:
            follow_max_vel.append(urdf_vel)
    parameters = {
        '/host_control/controller_manager': {'ros__parameters': {
            'update_rate': 200,
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
            'trajectory_controller': {'type': 'joint_trajectory_controller/JointTrajectoryController'},
            'gravity_controller': {'type': 'robot_dynamics/GravityCompensationController'},
            'follow_controller': {'type': 'motor_hardware_interface/JointFollowController'},
        }},
        '/host_control/trajectory_controller': {'ros__parameters': {
            'joints': list(joints),
            'command_interfaces': ['position', 'velocity'],
            'state_interfaces': ['position', 'velocity'],
            'open_loop_control': False,
            'allow_partial_joints_goal': False,
            'constraints': {
                'goal_time': 1.0, 'stopped_velocity_tolerance': 0.2,
                **{name: {'trajectory': 0.0, 'goal': 0.0} for name in joints},
            },
        }},
        '/host_control/follow_controller': {'ros__parameters': {
            'joints': list(joints),
            'max_velocity': follow_max_vel,
        }},
        '/host_control/gravity_controller': {'ros__parameters': gravity_parameters},
    }
    return parameters


def control_urdf_file(config_file, urdf_file):
    """兼容仍传入可视化 URDF 的 HIL 会话编排器。"""
    source = Path(urdf_file)
    if (Path(config_file).name in ('motor_driver.simulation.yaml', 'motor_driver.hil.yaml')
            and source.name.endswith('.standalone.urdf')):
        dedicated = source.with_name(source.name.replace('.standalone.urdf', '.hil.urdf'))
        if dedicated.is_file():
            return str(dedicated)
    return urdf_file


def _big_core_prefix():
    """Return a taskset prefix pinning ros2_control_node to big cores on big.LITTLE hosts."""
    if shutil.which('taskset') is None:
        return ''
    freqs = {}
    for freq_file in Path('/sys/devices/system/cpu').glob('cpu[0-9]*/cpufreq/cpuinfo_max_freq'):
        cpu_name = freq_file.parent.parent.name
        if not cpu_name.startswith('cpu') or not cpu_name[3:].isdigit():
            continue
        try:
            freqs[int(cpu_name[3:])] = int(freq_file.read_text(encoding='utf-8').strip())
        except (OSError, ValueError):
            continue
    if not freqs:
        return ''
    min_freq = min(freqs.values())
    max_freq = max(freqs.values())
    if max_freq <= min_freq:
        return ''
    big_cpus = sorted(cpu for cpu, freq in freqs.items() if freq > min_freq)
    return f"taskset -c {','.join(str(c) for c in big_cpus)}"


def launch_control_stack(context):
    original_config_file = LaunchConfiguration('motor_config_file').perform(context)
    config_file = original_config_file
    urdf_file = control_urdf_file(config_file, LaunchConfiguration('urdf_file').perform(context))
    temporary = tempfile.TemporaryDirectory(prefix='host-trajectory-')
    motor_ids = LaunchConfiguration('motor_ids').perform(context)
    if motor_ids:
        config_file = materialize_control_subset(config_file, motor_ids, temporary.name)
    hardware_plugin = LaunchConfiguration('hardware_plugin').perform(context)
    model_name = LaunchConfiguration('model').perform(context)
    limits_file = LaunchConfiguration('joint_limits_file').perform(context)
    if not limits_file and model_name:
        resolved_limits = default_joint_limits_file(model_name)
        limits_file = str(resolved_limits) if resolved_limits else ''
    joint_limits_overrides = {}
    if limits_file and model_name:
        try:
            joint_limits_overrides = load_persisted_joint_limits(
                limits_file, model_name, Model.load(config_file).joint_names)
        except (BridgeError, OSError) as error:
            print(f'[host_trajectory.launch] 忽略无效持久化关节限位 {limits_file}: {error}')
    description, joints = hardware_description(
        config_file, urdf_file, hardware_plugin=hardware_plugin,
        joint_limits_overrides=joint_limits_overrides)
    joint_effort_gains = default_gravity_joint_effort_gains(config_file, joints)
    joint_effort_gains.update(load_joint_effort_gains(
        LaunchConfiguration('gravity_config_file').perform(context), joints))
    follow_velocity_limits = default_follow_velocity_limits(config_file, joints)
    started = LaunchConfiguration('start_controllers').perform(context).lower() == 'true'
    parameters_file = str(Path(temporary.name) / 'controllers.yaml')
    resolved_urdf = str(Path(urdf_file).resolve())
    resolved_gravity_urdf = gravity_urdf_file(urdf_file, joints)
    ignored_gravity = list(dict.fromkeys(
        gravity_ignored_joints(resolved_urdf, resolved_gravity_urdf, joints)
        + gravity_excluded_joints(config_file)
    ))
    assumed_zero_gravity = disabled_gravity_joints(config_file)
    collision_urdf, collision_srdf = resolve_collision_assets(resolved_gravity_urdf)
    raw_col_enabled = LaunchConfiguration('collision_enabled').perform(context).lower()
    if raw_col_enabled == 'auto':
        # Fail-safe rollout: auto-enable L1 elastic collision in simulation, keep false on real hardware until HIL sign-off.
        collision_enabled = bool(collision_urdf) and (
            hardware_plugin != 'motor_hardware_interface/MicroRosSystem'
        )
    else:
        collision_enabled = raw_col_enabled == 'true'
        if collision_enabled and not collision_urdf:
            raise ValueError(
                f'已显式启用 collision_enabled=true，但未找到 {resolved_gravity_urdf} 对应的碰撞 URDF/SRDF 资产'
            )
    with open(parameters_file, 'w', encoding='utf-8') as handle:
        yaml.safe_dump(controller_parameters(joints, resolved_urdf,
                                             joint_effort_gains=joint_effort_gains,
                                             gravity_urdf=resolved_gravity_urdf,
                                             ignored_gravity_joints=ignored_gravity,
                                             assumed_zero_gravity_joints=assumed_zero_gravity,
                                             collision_urdf=collision_urdf,
                                             collision_srdf=collision_srdf,
                                             collision_enabled=collision_enabled,
                                             follow_velocity_limits=follow_velocity_limits),
                       handle, sort_keys=False)
    def cleanup(context):
        temporary.cleanup()
        return []
    manager = Node(package='controller_manager', executable='ros2_control_node',
                   namespace='host_control', output='screen',
                   prefix=_big_core_prefix(),
                   parameters=[{'robot_description': description}, parameters_file])
    broadcaster = Node(package='controller_manager', executable='spawner', output='screen',
                       arguments=['joint_state_broadcaster', '--controller-manager',
                                  '/host_control/controller_manager'])
    motion = Node(package='controller_manager', executable='spawner', output='screen',
                  arguments=['trajectory_controller', 'gravity_controller',
                             '--controller-manager', '/host_control/controller_manager',
                             *(['--activate-as-group'] if started else ['--inactive'])])
    manual = Node(package='controller_manager', executable='spawner', output='screen',
                  arguments=['follow_controller',
                             '--controller-manager', '/host_control/controller_manager', '--inactive'])
    client = Node(package='motor_hardware_interface', executable='workbench_control.py',
                  name='workbench_control', output='screen', parameters=[{
                      'config_file': config_file,
                      'full_config_file': original_config_file,
                      'urdf_file': urdf_file,
                      'model_name': model_name,
                      'joint_limits_file': limits_file,
                      'publish_joint_states': LaunchConfiguration(
                          'publish_joint_states').perform(context).lower() == 'true',
                  }])
    actions = [manager, client, broadcaster, motion, manual,
               RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
               RegisterEventHandler(OnProcessExit(target_action=manager, on_exit=[
                   EmitEvent(event=Shutdown(reason='host controller manager exited'))])),
               RegisterEventHandler(OnProcessExit(target_action=client, on_exit=[
                   EmitEvent(event=Shutdown(reason='workbench control client exited'))]))]
    if LaunchConfiguration('publish_robot_state').perform(context).lower() == 'true':
        actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                            name='host_robot_state_publisher', output='screen',
                            parameters=[{'robot_description': description}],
                            remappings=[('joint_states', '/joint_states')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('motor_config_file', description='MCU 电机与传动映射，裸 ID 全局唯一'),
        DeclareLaunchArgument('urdf_file', description='对应模型展开后的 URDF，保留真实关节与限位'),
        DeclareLaunchArgument('motor_ids', default_value='', description='仅控制列出的完整传动组；空值使用完整模型'),
        DeclareLaunchArgument('model', default_value='', description='工作台模型身份'),
        DeclareLaunchArgument('start_controllers', default_value='false', choices=['false', 'true'],
                              description='显式激活 JTC；默认等待新的工作台目标'),
        DeclareLaunchArgument('publish_joint_states', default_value='true'),
        DeclareLaunchArgument('publish_robot_state', default_value='true'),
        DeclareLaunchArgument('hardware_plugin', default_value='motor_hardware_interface/MicroRosSystem',
                              description='ros2_control 硬件插件（实机 MicroRosSystem / 仿真 MotorSimSystem）'),
        DeclareLaunchArgument('gravity_config_file', default_value='',
                              description='可选重力补偿分关节增益 YAML（joint_effort_gains: {joint: gain}）'),
        DeclareLaunchArgument('collision_enabled', default_value='auto', choices=['auto', 'true', 'false'],
                              description='是否启用 200Hz 自碰撞 20mm 弹性排斥力场（auto: 仿真默认开启、实机默认关闭）'),
        DeclareLaunchArgument('joint_limits_file', default_value='',
                              description='持久化关节软限位 JSON 路径；留空时按 model 自动使用 XDG 数据目录'),
        OpaqueFunction(function=launch_control_stack),
    ])

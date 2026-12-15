"""工作台会话由 bench_manager 按模型选择起停，启动时不使能电机。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessStart
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.events.matchers import matches_node_name
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    # 模型枚举根与臂视图几何都来自模型包；缺包时降级（模型列表为空、臂视图提示
    # 加载失败），静态页面照常——所以这里吞掉查找异常。
    try:
        model_dir = get_package_share_directory('robot_description')
    except Exception:
        model_dir = ''

    web_launch = os.path.join(
        get_package_share_directory('web_host'), 'launch', 'web_host.launch.py')
    firmware_tf_launch = os.path.join(
        get_package_share_directory('robot_bringup'), 'launch', 'firmware_tf.launch.py')

    bench_manager = LifecycleNode(
        package='robot_bringup',
        executable='bench_manager',
        name='bench_manager',
        namespace='',
        output='screen',
        parameters=[{
            'model_dir': LaunchConfiguration('model_dir'),
            'auto_start_agent': ParameterValue(
                LaunchConfiguration('auto_start_agent'), value_type=bool),
        }],
    )
    bench_matcher = matches_node_name('bench_manager')

    control_arbiter = Node(
        package='robot_bringup',
        executable='control_arbiter',
        name='control_arbiter',
        output='screen',
        parameters=[{
            'lease_ttl_s': ParameterValue(LaunchConfiguration('lease_ttl_s'), value_type=float),
            'pin': ParameterValue(LaunchConfiguration('pin'), value_type=str),
            'require_pin_for_ros': ParameterValue(
                LaunchConfiguration('require_pin_for_ros'), value_type=bool),
        }],
    )

    action_player = Node(
        package='robot_bringup',
        executable='action_player',
        name='action_player',
        output='screen',
        parameters=[{
            'model_dir': LaunchConfiguration('model_dir'),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }],
    )

    neck_controller = Node(
        package='robot_bringup',
        executable='neck_controller',
        name='neck_controller',
        output='screen',
        parameters=[{
            'model_dir': LaunchConfiguration('model_dir'),
            'model': 'robot2',
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('model_dir', default_value=model_dir,
                              description='模型包根目录（含 models/）：臂视图几何与'
                                          '模型枚举的共同来源；可指向源码目录。'),
        DeclareLaunchArgument('auto_start_agent', default_value='true',
                              description='检测到唯一 STM32/串口控制板时默认自动启动 micro-ROS Agent。'),
        DeclareLaunchArgument('start_web_host', default_value='true',
                              description='是否同时启动 Web 工作台 BFF（false 可无头独立运行 ROS 侧控制与播放）。'),
        DeclareLaunchArgument('web_port', default_value='8080',
                              description='工作台 HTTP/WS 端口。'),
        DeclareLaunchArgument('pin', default_value='',
                              description='工作台控制租约可选 PIN（局域网开放时用于保护控制权获取与抢占）。'),
        DeclareLaunchArgument('lease_ttl_s', default_value='10.0',
                              description='控制权租约超时时间（秒）。'),
        DeclareLaunchArgument('require_pin_for_ros', default_value='false',
                              description='ROS 直调是否也必须提供 PIN（本机 LOCALHOST 默认免 PIN）。'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='action_player 是否与仿真时钟同步。'),
        DeclareLaunchArgument('firmware_model', default_value='',
                              description='固件实测 TF 的模型；空值不启动，仿真时保持为空。'),

        control_arbiter,
        neck_controller,
        action_player,

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(web_launch),
            condition=IfCondition(LaunchConfiguration('start_web_host')),
            launch_arguments={
                'model_dir': LaunchConfiguration('model_dir'),
                'web_port': LaunchConfiguration('web_port'),
                'pin': LaunchConfiguration('pin'),
                'control_mode': 'bench',
            }.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(firmware_tf_launch),
            condition=LaunchConfigurationNotEquals('firmware_model', ''),
            launch_arguments={
                'model': LaunchConfiguration('firmware_model'),
                'model_dir': LaunchConfiguration('model_dir'),
                'enable_trajectory': 'false',
            }.items(),
        ),

        bench_manager,

        RegisterEventHandler(OnProcessStart(
            target_action=bench_manager,
            on_start=[
                LogInfo(msg='bench_manager 已启动，进入配置态'),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=bench_matcher,
                    transition_id=Transition.TRANSITION_CONFIGURE)),
            ],
        )),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=bench_manager,
            goal_state='inactive',
            entities=[
                LogInfo(msg='bench_manager 已配置，激活'),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=bench_matcher,
                    transition_id=Transition.TRANSITION_ACTIVATE)),
            ],
        )),
    ])

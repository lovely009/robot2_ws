import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def web_nodes(context):
    mode = LaunchConfiguration('control_mode').perform(context)
    if mode not in ('bench', 'readonly'):
        raise ValueError('control_mode must be bench or readonly')
    pkg_share = get_package_share_directory('web_host')
    args = [
        '--host', LaunchConfiguration('host'),
        '--port', LaunchConfiguration('web_port'),
        '--web-root', os.path.join(pkg_share, 'web'),
        '--model-dir', LaunchConfiguration('model_dir'),
        '--model-url-prefix', '/robot_sim',
        '--control-mode', mode,
        '--robot-model', LaunchConfiguration('robot_model'),
    ]
    pin = LaunchConfiguration('pin').perform(context)
    if pin:
        args.extend(['--pin', pin])
    return [
        Node(
            package='web_host', executable='bff_server',
            name='web_bff_server', output='screen',
            arguments=args,
        ),
    ]


def generate_launch_description():
    # 模型包几何由 bff_server 挂载到 /robot_sim；缺包时仅降级臂视图与模型列表。
    # 本 launch 提供 L1 页面服务；台架编排由 robot_bringup/robot.launch.py 负责，
    # 避免仅浏览页面时引入进程管理权限。
    try:
        model_dir = get_package_share_directory('robot_description')
    except Exception:
        model_dir = ''

    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='0.0.0.0',
                              description='HTTP/WS listen host for bff_server.'),
        DeclareLaunchArgument('pin', default_value='',
                              description='Optional control lease PIN for bff_server.'),
        DeclareLaunchArgument('control_mode', default_value='bench',
                              description='bench or readonly.'),
        DeclareLaunchArgument('robot_model', default_value='', description='Initial model selection.'),
        DeclareLaunchArgument('web_port', default_value='8080',
                              description='HTTP/WS port of the web UI.'),
        DeclareLaunchArgument('model_dir', default_value=model_dir,
                              description='模型包根目录（含 models/）：臂视图几何'
                                          '（URDF/STL）的挂载源与 /api/models 的枚举根；'
                                          '可指向源码目录，空 = 不挂载不枚举。'),

        OpaqueFunction(function=web_nodes),
    ])

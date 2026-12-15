# MCU 反馈适配与离线控制器测试

本包包含 `MicroRosSystem` 实机硬件接口、主机工作台控制桥、连续跟随控制器及自碰撞规划。实机由 `host_trajectory.launch.py` 组装；仿真复用相同控制入口和固件消息契约。

## 实机 JTC 与跟随约束

`launch/host_trajectory.launch.py` 将 `controller_manager` 的 `update_rate` 设置为 **200 Hz**，加载 `trajectory_controller`、`gravity_controller` 和 `follow_controller`。实机 JTC 参数直接来自该文件：

- `allow_partial_joints_goal: false`
- `goal_time: 1.0`
- `stopped_velocity_tolerance: 0.2`
- 每个关节 `trajectory: 0.0`、`goal: 0.0`

`JointFollowController` 使用 S-curve jerk-limited `PositionProfile` 平滑位置目标。参数包括 `jerk_smoothing_s` 和逐关节 `follow_velocity_limits`；实际最大速度取 URDF 速度限位与配置上限中的较小值。控制器发布 `~/command_state`，工作台订阅 `/host_control/follow_controller/command_state`，约 50 Hz 获得位置、速度和序列快照。

`FollowCollisionGuard` 实现 L2 跟随保护：候选目标使用 25 mm 入口余量并在动态窗口保持 20 mm 保护间距，同时锚定实时 `~/command_state` 对应的 `PositionProfile` 状态。L1 在运行侧由 `robot_dynamics/GravityCompensationController` 提供 200 Hz、20 mm 弹性排斥力场。轨迹支持线性、三次 Hermite（P/V）及 C2 五次（P/V/A）插值，五次曲线在分段边界保持位置、速度和加速度连续。

零重力、重力前馈、标准姿态返回和持续跟随共享同一主机控制状态机。Release Hold 使用 `RELEASE_HOLD_FRAME_ID = 'workbench-release-hold'`；工作台界面仅在重力补偿开启时展示「释放保持」按钮，点击后无缝切回零重力模式而不断开使能。

`MicroRosSystem` 通过 micro-ROS MCU 控制电机，由 `robot_bringup/robot.launch.py` 启动。`firmware_topic_bridge.py` 将电机反馈换算为关节反馈；动作播放由主机 JTC 插值，滑块由连续跟随控制器生成目标，MCU 执行周期目标。

位置限位以关节面板提交并经主机回读确认的范围为准，URDF 仅提供默认范围；速度和力矩仍按模型校验。取消回复为空时会等待旧目标终态，确认超时仍停止。

滑块通过 `/control/joint_target` (`sensor_msgs/JointState`) 提交关节名和位置，交由连续跟随控制器平滑追踪；停止或失能后须重新激活并提交新目标。

工作台整条轨迹最多 8192 个展开后的电机路点，每个传输分段最多 256 点；全部分段在 2 秒内收齐并通过时间戳、限位校验后才提交一个 JTC goal。缺段、总点数超限或停止会丢弃未提交轨迹，不执行部分内容。

动作库动作按位置与时间生成执行曲线，文件中的速度用于诊断，要求为有限值。主机完成传动映射后，在关节空间生成单调 Hermite 切矢（或五次平滑 P/V/A），首末速度为零，并校验整段位置和速度限位。原生 `JointTrajectory` 和手动 P/V/E 使用显式速度。主机轨迹入口拒绝非零 effort。

原始采样对比动作可显式设置 `interpolation: "linear"`，经 `/control/trajectory`（`header.frame_id` 前缀 `workbench-trajectory-linear/`）使用 JTC 原生位置线性插值，保留位置和时刻，不生成平滑切矢。该模式每条 JTC goal 单独使用 `0.2 rad` 路径位置误差，并仍校验每段两端位置和割线速度限值，保留共用的组包、取消、停止与 MCU 保护；未指定该字段的现有动作保持默认平滑插值与上文默认 JTC 容差配置。

修改上位机位置限位须先停止主机关节控制。新范围同时提交到规划与硬件接口，收到硬件确认后才更新状态；允许覆盖 URDF 默认位置范围，不改模型文件或固件限位。提交失败继续显示原生效范围，不自动恢复浏览器旧草稿；通信结果未确认时，须显式重新提交限位后才能控制。测量接口故障后输出无效值，页面不会把旧测量刷新成实时反馈。

## 官方模拟硬件与标准轨迹 Action

```bash
ros2 launch motor_hardware_interface mock_control.launch.py
```

默认加载官方 `mock_components/GenericSystem`、`joint_state_broadcaster` 和 `joint_trajectory_controller/JointTrajectoryController`，提供 `joint_trajectory_controller/follow_joint_trajectory`。默认模型是无物理动力学的合成关节树，只验证控制器接口，不能用于判断真实机械运动或碰撞。

`motor_config_file` 仅用于读取共享传动模型中的关节清单。该配置中的设备路径不会传给模拟插件；launch 不声明 CAN/串口覆盖参数。可以使用 `model_xacro` 指定更完整的模拟描述，但渲染完成后必须满足：仅一个 `GenericSystem`，控制关节与配置完全一致，且每个控制关节存在于 URDF。任何真实或未知硬件插件都会在创建进程前被拒绝，没有开启实机插件的开关。

可选 `control_mode:=position` 使用标准 `ForwardCommandController`。同一次启动只激活一个命令控制器。`controller_manager_name:=/my_robot/controller_manager` 同时作用于 manager、控制器、反馈和 Action 的命名空间。

```bash
ros2 control list_controllers --controller-manager /controller_manager
ros2 control list_hardware_components --controller-manager /controller_manager
ros2 action info /joint_trajectory_controller/follow_joint_trajectory
```

## 轨迹容差

模拟 JTC 的启动参数按实际关节清单注入：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `trajectory_path_tolerance` | `0.2` | 路径位置误差 rad，移动关节为 m |
| `trajectory_goal_tolerance` | `0.02` | 终点位置误差 |
| `trajectory_goal_time` | `1.0` | 终点额外等待时间 s |
| `trajectory_stopped_velocity_tolerance` | `0.01` | 终点静止速度容差 |

这些值必须有限且大于零；目标必须覆盖完整关节清单。实机使用上文的主机 JTC 容差，MCU 保留断流、反馈和本地保护。

型号库的唯一源文件位于 `robot_description/config/motor.yaml`。本包的旧路径仅是源码符号链接及由同一源安装的兼容文件。

测试以真实官方 JTC 和 GenericSystem 验证资源认领、目标反馈、成功、取消以及退出，同时验证真实插件和旧直连入口在启动前拒绝；不会打开 CAN、串口或 Agent。

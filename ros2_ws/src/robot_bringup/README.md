# 工作台启动

本包负责工作台会话、模型选择、控制租约、颈部控制、动作播放和 RK3588 服务管理。

## 节点与入口

- `bench.launch.py`：工作台组合入口，启动 `bench_manager`、`control_arbiter` 和 `neck_controller` 等节点。
- `robot.launch.py`：正式机器人/工作台入口；启动时不使能电机。
- `bench_manager`：按模型选择并管理主机控制、Agent、仿真或颈部资源。
- `control_arbiter`：唯一控制租约；默认 `lease_ttl_s: 10.0`，发布 `/control/lease/state`，超时、抢占、释放或切换时发布 `/control/stop`。
- `neck_controller`：独立 3-DOF / 8-舵机 UART9 状态机，订阅 `/neck/joint_target`、`/neck/trajectory`、`/neck/stop` 和 `/control/stop`。
- `action_player`：播放动作库 BVH；执行 C2 平滑、限速、限位和自碰撞检查，并通过现有控制租约提交轨迹。

启动或切换模型后，电机保持失能。使能策略在电机使能后默认开启重力补偿和碰撞检测；对应参数可在工作台或参数接口中关闭。

**Release Hold** 只在重力补偿开启时显示。它不是直接失能，而是先将机器人干净返回零重力可承托姿态再释放保持，避免粗暴切断支撑。

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch robot_bringup robot.launch.py
```

打开 http://localhost:8080 。由单端口 FastAPI BFF（默认端口 8080，可通过 `web_port` / `host` 配置）提供静态页面与 WebSocket 遥测/控制接口，写操作与 WebSocket 校验同源 Origin。ROS CLI 不受此浏览器门禁影响。在工作台选择模型，使用 Agent、仿真、使能和目标操作。
启动不会自动使能电机；Agent 串口遵循工作台原有选择逻辑。`bench_manager` 按模型选择管理主机控制会话。
`bench.launch.py` 单独启动工作台管理；`firmware_tf.launch.py` 发布实测关节与 TF。

执行路径为 `工作台 → workbench_control → ros2_control → MicroRosSystem → micro_ros_agent → MCU`。
手动、轨迹和重力补偿由主机控制器执行。MCU 保留限位、故障、命令过期、授权期限与停止保护。
桥只在显式使能请求后建立 MCU 传输授权，等待确认后转发原请求；停止或连接过期后不会自动恢复。
模型切换会停止原主机控制会话，新模型仍需重新使能。
会话按新鲜在线电机的完整传动组建立：直连单电机可独立控制，差动组必须全组接入。
电机集合或 MCU 会话变化会先停止旧控制，再重建未使能的新会话；未接入关节不生成反馈。
关节区统一提供目标、使能和限位编辑。使能按当前模型的在线电机逐台生成，允许只接入部分传动组，并使用同模型的新鲜运行配置或模型配置中的电机增益。勾选状态以 MCU 回执为准。失能会先停止主机控制器及待发目标，再覆盖已发现的模型电机；状态超时或离线导致使能不可用时，面板提供“失能电机”入口。限位修改需主机确认后生效。

仿真的结果不代表真实机构验收。构建不执行烧录或电机动作。

## RK3588 与板端更新

板端通过 `robot2-workbench.service` 运行工作台；更新时使用仓库根目录的 `scripts/update_board.sh`。脚本拉取 `main` 分支、重编变更 ROS 包并重启工作台服务。开发资料和仿真资产不由该脚本或 `main` 分支部署到板端，具体边界见仓库根目录 `AGENTS.md`。

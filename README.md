# Robot2（板端部署核心分支 `main`）

ROS 2 Humble 机器人板端（RK3588）运行与控制工程，**仅保留板端部署所需的核心源码、同步更新的说明文档与必要资料**。完整研发资料、STM32 固件（`micro_ros_firmware/`）、MuJoCo/Gazebo/HIL 仿真（`robot_sim/`）及厂商手册均归属 `dev` 分支（详见 [AGENTS.md](AGENTS.md)）。

整机为 40 自由度 `robot2` 模型：37 台全身 CAN 电机（CAN1～CAN4，MCU 命令 500 Hz、运动反馈 200 Hz）+ 3 自由度 / 8 舵机 UART9 颈部。主机、Agent 与配套 STM32 固件共用 `firmware_msgs` **Schema 8**。

主控链路：`JTC / JointFollowController → MicroRosSystem → micro_ros_agent → MCU → 电机`；颈部由独立 `neck_controller` 控制。

## 核心目录与 ROS 2 包

| 目录或包 | 用途 |
| --- | --- |
| `ros2_ws/src/firmware_msgs` / `micro_ros_msgs` / `micro_ros_agent` | 固件↔主机共享有界消息定义（Schema 8）、微控制器通信 Agent |
| `ros2_ws/src/bench_msgs` | 台架管理、控制租约（Lease）与动作播放服务/动作接口 |
| `ros2_ws/src/robot_description` | `robot2` 真机 URDF/SRDF、网格、传动与电机参数配置 |
| `ros2_ws/src/robot_transmission` | 关节与执行器位置、速度、力矩解析换算与耦合限位 |
| `ros2_ws/src/robot_dynamics` | 基于 Pinocchio 的重力补偿控制器与 200 Hz L1（20 mm）自碰撞排斥力场 |
| `ros2_ws/src/motor_hardware_interface` | `MicroRosSystem`、S-curve `JointFollowController`、`FollowCollisionGuard`（L2 25/20 mm）与 `workbench_control` |
| `ros2_ws/src/robot_bringup` | `bench.launch.py`、`robot.launch.py`、`bench_manager`、`control_arbiter`、`neck_controller`、`action_player` |
| `ros2_ws/src/web_host` | 单端口 FastAPI BFF + WebSocket `/ws` + Vue 3/Vite/Pinia 网页工作台与内置动作库 |
| `ros2_ws/src/bvh_broadcaster` | BVH 动作解析、离线映射与 TF 回放 |
| `scripts/update_board.sh` | 板端 RK3588 一键拉取 `main`、增量重编变更包并重启 `robot2-workbench.service` |
| `tools/motor_tui*` | 板端/现场交互式 CAN 电机扫描、状态与参数诊断工具 |

## 核心控制特性

- **单端口 BFF 与控制租约**：`web_host`（默认 `8080`）同时提供网页和 `/ws`；所有写操作与 WebSocket 校验 Origin，并由 `control_arbiter` 统一仲裁单控制者租约（默认 `10 s` TTL，超时/断连/抢占自动广播 `/control/stop`）。
- **S-curve 连续跟随与双层自碰撞**：`JointFollowController` 采用零分配 Jerk-limited S-curve `PositionProfile` 并以 50 Hz 发布 `~/command_state`；L1（200 Hz / 20 mm 弹性排斥）与 L2（25 mm 软推离 / 20 mm 硬边界，锚定实时 `command_state`）协同保护。
- **默认安全使能与释放保持**：开启「整机使能」后默认自动开启「碰撞检测」与「重力补偿」并进入零重力待命；「释放保持」仅在重力补偿开启且处于位置保持态时出现，点击后平滑切回零重力待命而不断开使能。
- **C2 平滑动作播放与独立颈部控制**：`action_player` 执行 C2 五次/三次平滑轨迹播放；`neck_controller` 独立管理 3 自由度 / 8 舵机 UART9 颈部。

## 板端部署与一键更新（RK3588）

板端常规更新直接在板端 `~/robot2-main` 执行：

```bash
bash ~/robot2-main/scripts/update_board.sh
```

脚本会执行 `git pull --ff-only`，仅重编变更的 ROS 2 包（`-j2` 限流防内存峰值），重启 `robot2-workbench.service` 并校验 `http://127.0.0.1:8080` 接口就绪。如需手工全量构建：

```bash
cd ros2_ws/src/web_host/frontend
npm ci
npm run build
cd ../../../..

source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-up-to robot_bringup --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash

ros2 launch robot_bringup robot.launch.py
```

打开 `http://<板端IP>:8080/workbench/` 即可操作；启动时电机保持失能。

## 测试与维护

在 `ros2_ws/` 目录内使用独立 ROS 域运行单元测试：

```bash
ROS_DOMAIN_ID=224 ROS_LOCALHOST_ONLY=1 colcon test --packages-select \
  robot_description robot_transmission robot_dynamics motor_hardware_interface \
  robot_bringup web_host
colcon test-result --verbose
```

## 文档与分支规范

- 完整模块说明与必要参考资料索引见 [文档索引](docs/README.md)。
- 构建目录规范、Web 技术栈约束及 `dev` → `main` 单向同步规则见 [AGENTS.md](AGENTS.md)。

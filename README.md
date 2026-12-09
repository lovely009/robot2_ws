# Robot2

ROS 2 Humble 机器人控制工程，包含 STM32/micro-ROS 固件、传动模型、MuJoCo 仿真和网页工作台。

电机控制链为 `JTC / follow_controller → MicroRosSystem → micro_ros_agent → MCU → 电机`。主机生成周期目标，MCU 执行目标并处理本地故障和超时。

## 目录

| 目录或包 | 用途 |
| --- | --- |
| `micro_ros_firmware` | STM32 固件、CAN 电机驱动、传感器和本地控制 |
| `firmware_msgs` / `micro_ros_agent` | 固件↔主机共享有界消息定义（Schema 8）、Agent 与协议级电机模拟器 |
| `bench_msgs` / `micro_ros_msgs` | 纯主机侧台架控制服务定义 / 上游 micro-ROS 图内省消息 |
| `robot_description` | URDF、MJCF、传动配置、型号库和 CAD 来源 |
| `robot_transmission` | 关节与执行器的位置、速度和力矩换算 |
| `robot_dynamics` | 基于 Pinocchio 的动力学与重力补偿控制器 |
| `motor_hardware_interface` | ros2_control 插件、控制入口和反馈桥 |
| `robot_sim` | MuJoCo、模拟电机和 HIL 启动 |
| `robot_bringup` / `web_host` | 进程管理和网页工作台 |
| `bvh_broadcaster` | BVH 回放与离线动作映射 |

模型位于 `ros2_ws/src/robot_description/models`。主机、Agent 与 STM32 固件共用 `firmware_msgs`（Schema 8，版本定义于 `MotorSystemState.msg` 与 `MotorDeviceInfo.msg`）；纯主机台架服务位于 `bench_msgs`，上游图内省消息位于 `micro_ros_msgs`。

## 构建与启动

网页构建需要 Node.js ^20.19.0 或 ≥22.12.0 和 npm。在仓库根目录执行以下命令。

```bash
cd ros2_ws/src/web_host/frontend
npm ci
npm run build
cd ../../../..

source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-up-to robot_bringup
source install/setup.bash

ros2 launch robot_bringup robot.launch.py
```

打开 `http://localhost:8080/workbench/`。默认模型为 `full_body_robot`，模型、Agent 和控制会话在页面中选择。启动时电机保持失能。单端口 FastAPI BFF 同时提供页面与 WebSocket 遥测/控制接口，并校验同源来源。启动参数见 [robot_bringup](ros2_ws/src/robot_bringup/README.md)。

## 控制与设备维护

- 滑块目标通过 `/control/joint_target` 交给连续跟随控制器，动作通过 `/control/trajectory` 交给 JTC。
- `/motor/submit_policy` 提交使能或失能策略，`/control/stop` 停止运动。状态通过关节反馈、TF、IMU 和 `/control/status` 回传。
- 模型切换、停止或断连后，重新操作需要显式使能并提交新目标。会话恢复流程见 [主机控制](docs/architecture/host-synchronized-control.md)。
- 设备页提供只读查询、清错、失能态设零，以及 CERB 方向设置和驱动板参数保存。写入条件和保存范围见 [设备参数](docs/architecture/motor-device-parameter-settings.md)。
- MCU 容量和频率在 `micro_ros_firmware/include/firmware_config.h` 配置。W25 电机记录在启动时读取。

控制器、轨迹插值和限位参数见 [motor_hardware_interface](ros2_ws/src/motor_hardware_interface/README.md)。模拟电机和 HIL 用法见 [robot_sim](ros2_ws/src/robot_sim/README.md)。

## 测试

在已加载环境的 `ros2_ws` 目录运行相关包的测试。ROS 集成测试使用独立域。

```bash
ROS_DOMAIN_ID=224 ROS_LOCALHOST_ONLY=1 colcon test --packages-select \
  robot_description robot_transmission robot_dynamics motor_hardware_interface \
  robot_bringup web_host
colcon test-result --verbose
```

固件宿主测试见 [micro_ros_firmware/test/README](micro_ros_firmware/test/README)。前端单元测试使用 `npm test`，浏览器测试使用 `npm run test:browser`。USB/CAN 延迟、停止距离、机构支撑和掉电保存需要台架测量。

## 资料

[文档索引](docs/README.md)汇总架构、测量报告与硬件资料。[模型说明](ros2_ws/src/robot_description/README.md)介绍模型目录和标定来源。

`build/`、`install/`、`log/`、`.pio/`、`node_modules/` 和网页构建输出均为本地产物。

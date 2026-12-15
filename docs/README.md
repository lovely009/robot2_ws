# 工程资料

构建与启动见[工程入口](../README.md)，服务和会话参数见[工作台启动](../ros2_ws/src/robot_bringup/README.md)。

## 模块说明

- [公共模型目录](../ros2_ws/src/robot_description/README.md)：工程使用的 `robot2` 模型、型号库和传动配置。
- [传动换算](../ros2_ws/src/robot_transmission/README.md)：关节/执行器位置、速度、力矩和颈部配置。
- [动力学与重力补偿](../ros2_ws/src/robot_dynamics/README.md)：Pinocchio 重力补偿控制器与关节动力学接口。
- [主机控制与硬件接口](../ros2_ws/src/motor_hardware_interface/README.md)：控制器、轨迹插值、跟随与限位参数。
- [机器人启动与工作台会话](../ros2_ws/src/robot_bringup/README.md)：`bench_manager`、`control_arbiter`、颈部和动作播放器。
- [网页工作台 BFF](../ros2_ws/src/web_host/README.md)：FastAPI 单端口、WebSocket、Vue/Vite 前端与动作库。
- [BVH 回放与动作映射](../ros2_ws/src/bvh_broadcaster/README.md)：TF 回放、人体骨架与离线机器人预览。
- [仿真与多路模拟电机后端](../ros2_ws/src/robot_sim/README.md)：MuJoCo、协议级模拟电机与 HIL 用法。
- [STM32 micro-ROS 固件](../micro_ros_firmware/README.md)：固件、CAN/颈部协议、Schema 8 和宿主测试。
- 板端电机维护工具：仓库 `tools/motor_tui*` 提供交互式电机状态、参数、使能与诊断维护。
- [MuJoCo 中文工具](../tools/mujoco_zh/README.md)：MuJoCo 中文查看器、构建和校验脚本。
- 同步与板端脚本：仓库 `scripts/sync_dev_to_main.sh` 与 `scripts/update_board.sh` 分别负责 `dev` 到 `main` 同步和 RK3588 更新。

## 分支资料边界

`dev` 保存全量研发资料和厂商手册；`main` 只保留板端核心源码、同步说明和必要资料。其中厂商压缩手册不属于板端部署核心；板端核心关节资料只保留 [机器人37自由度关节命名与正方向.xlsx](机器人37自由度_关节命名与正方向.xlsx)。分支规则详见 [AGENTS.md](../AGENTS.md)。

## 硬件资料

本目录保存巨蟹电机、指尖智擎、DM-MC02 和 CAN FD 适配器的手册、协议、图纸及机械模型。

厂商 SDK、例程、安装包和调试软件归档在仓库外的 `../robot2_ws-reference/vendor/`，按原 `docs/` 目录结构保存。

PlatformIO 调试默认停在 `main`。继续执行后 USB 和固件任务开始运行，停核引起 USB 枚举超时后需复位并继续。状态灯在首次等待 Agent 时为红色，连接后绿闪，断开后为蓝色。

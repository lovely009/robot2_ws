# 工程资料（板端部署分支 `main`）

构建、部署与板端更新见 [工程入口](../README.md)，分支边界与构建规范见 [AGENTS.md](../AGENTS.md)。

## 核心模块说明

- [公共模型目录](../ros2_ws/src/robot_description/README.md)：`robot2` 真机模型（40 自由度）、执行器型号库与传动配置；整机细则见 [robot2 README](../ros2_ws/src/robot_description/models/robot2/README.md)。
- [传动换算](../ros2_ws/src/robot_transmission/README.md)：关节与执行器位置、速度、力矩解析换算及并联机构约束。
- [动力学与重力补偿](../ros2_ws/src/robot_dynamics/README.md)：Pinocchio 重力补偿控制器与 200 Hz L1（20 mm）自碰撞排斥力场。
- [主机控制与硬件接口](../ros2_ws/src/motor_hardware_interface/README.md)：`MicroRosSystem`、S-curve `JointFollowController`、L2 `FollowCollisionGuard` 与轨迹规划容差。
- [工作台启动与会话管理](../ros2_ws/src/robot_bringup/README.md)：`bench_manager`、`control_arbiter`、`neck_controller`、`action_player` 与 RK3588 服务维护。
- [网页工作台 BFF](../ros2_ws/src/web_host/README.md)：FastAPI 单端口 BFF、WebSocket `/ws`、Vue 3/Vite/Pinia 前端与动作库。
- [BVH 回放与动作映射](../ros2_ws/src/bvh_broadcaster/README.md)：人体骨架 TF 回放与离线动作映射。

## 必要标定参考资料

- [机器人37自由度_关节命名与正方向.xlsx](机器人37自由度_关节命名与正方向.xlsx)：全机身 37 轴 CAN 电机关节命名与正方向权威对照表。

## 说明

本分支（`main`）仅保留板端部署所需的核心源码、同步说明文档与必要标定资料；STM32 固件源码（`micro_ros_firmware/`）、MuJoCo/Gazebo/HIL 仿真（`robot_sim/`、`tools/mujoco_zh/`）及完整厂商手册/协议/图纸资料统一存放在 `dev` 分支。

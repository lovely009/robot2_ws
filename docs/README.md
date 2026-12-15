# 工程资料

构建与启动见[工程入口](../README.md)，服务和会话参数见[工作台启动](../ros2_ws/src/robot_bringup/README.md)。

## 模块说明

- [公共模型目录](../ros2_ws/src/robot_description/README.md)：工程使用的 `robot2` 模型、型号库和传动配置。
- [主机控制与硬件接口](../ros2_ws/src/motor_hardware_interface/README.md)：控制器、轨迹插值、跟随与限位参数。
- [仿真与多路模拟电机后端](../ros2_ws/src/robot_sim/README.md)：MuJoCo、协议级模拟电机与 HIL 用法。
- [BVH 回放与离线动作映射](../ros2_ws/src/bvh_broadcaster/README.md)：人体骨架 TF 回放与通用动作映射。

## 硬件资料

本目录保存巨蟹电机、指尖智擎、DM-MC02 和 CAN FD 适配器的手册、协议、图纸及机械模型。

厂商 SDK、例程、安装包和调试软件归档在仓库外的 `../robot2_ws-reference/vendor/`，按原 `docs/` 目录结构保存。

PlatformIO 调试默认停在 `main`。继续执行后 USB 和固件任务开始运行，停核引起 USB 枚举超时后需复位并继续。状态灯在首次等待 Agent 时为红色，连接后绿闪，断开后为蓝色。

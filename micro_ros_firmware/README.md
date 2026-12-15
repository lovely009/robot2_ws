# Micro-ROS STM32 固件

`micro_ros_firmware/` 是 Robot2 的 STM32 固件工程，通过 micro-ROS 与主机 Agent 交换消息；固件、主机桥和模拟/仿真模块共用 firmware_msgs **Schema 8**。

固件默认容量与频率由 `include/firmware_config.h` 定义：最大电机数 `37`（编译期上限 `64`），支持 CAN1～CAN4 共 4 条 CAN（CAN1..3 为片内 FDCAN，CAN4 为 SPI3 外设 MCP2518FD）；默认频率为电机命令 `500 Hz`（可运行期调整 `50..1000 Hz`）、电机运动反馈 `200 Hz`（`10..200 Hz`）、SYNC 基准 `50 Hz` / 动态上限 `200 Hz`、系统状态诊断 `10 Hz`（`1..50 Hz`）、IMU `200 Hz`、颈部反馈 `50 Hz`，均可在运行期通过 `firmware_runtime_config` 动态调整（不持久化到 Flash）；网络或命令超时按固件本地安全策略执行。

固件负责命令快照、使能策略、本地限位/故障、反馈状态和颈部 UART9 子系统；37 个 CAN 电机与 8 个颈部舵机不共用电机 ID 传动表。具体引脚、外设、构建宏和协议常量以源码头文件及 PlatformIO 配置为准。

宿主测试位于 `test/`，构建产物须留在 `micro_ros_firmware/build-host-tests/` 或对应包内目录。PlatformIO 编译产物留在 `micro_ros_firmware/.pio/`。固件烧录和真实电机动作不属于文档构建检查。

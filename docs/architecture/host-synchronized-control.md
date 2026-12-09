# 主机控制与同步时间

主机控制器以 200 Hz 输出目标。MCU 运动反馈携带同步时间、会话标识和测量年龄，主机据此判断反馈是否可用。状态、运动反馈和 MCU 执行频率见[通信时序](microros-timing.md)。

## 策略提交

网页通过 `/api/motor/policy` 调用 `/motor/submit_policy` 提交电机策略与当前 MCU 会话。MCU 原生服务生成策略代数、请求标识与意图标识，浏览器据此关联服务响应、配置回执和 MCU 状态。

`MicroRosSystem` 与 MCU 共同校验会话、源时间、租约及停止屏障。使能成功需要 MCU 回执和相应代数的实际状态，随后才接受运动目标。失能和停止保留独立入口。

停止、断连、会话变化或请求过期会终止相应意图。重连和反馈恢复后，操作者需要重新使能并提交目标。

## 时间与授权

主机检测墙钟相对单调钟的跳变，MCU 检查校时健康。两端的跳变容差和消息未来偏差上限均为 20 ms。

运动命令与授权租约分别计时。有效运动命令快照可续租已有授权，空闲期由主机持续发送空快照保活。MCU 使用单调截止时间处理命令过期，后续校时或保活不会延长已接收目标的执行期限。

请求关联使用意图标识与策略代数。同步时间可能发生校正，不能独自充当唯一请求标识。历史测量数据见[同步测量报告](../outputs/2026-11-02-clock-sync/report.md)。

## 代码与测试

- `ros2_ws/src/motor_hardware_interface/src/micro_ros_system.cpp` 处理 `ros2_control` 控制周期与快照下发。
- `micro_ros_firmware/src/motor/param_bridge.cpp`、`motor_bridge.cpp` 与 `micro_ros_firmware/lib/control/src/agent_protocol.c` 处理策略服务、会话、序号、租约与截止时间。
- `ros2_ws/src/web_host/frontend/src/core/control_policy.ts` 关联网页意图与 MCU 回执。
- 相关测试覆盖并发请求、迟到回执、停止屏障、过期、重连和失能；前端测试覆盖回执绑定、连接变化和状态新鲜度。

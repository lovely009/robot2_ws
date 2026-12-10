#ifndef NECK_TASK_H
#define NECK_TASK_H

// 颈部 8 轴舵机唯一总线任务与跨任务邮箱边界。
// 优先级严格低于 motor_rt，运行态数据位于 DTCM，任务栈位于 RAM_D1，运行期静态零堆分配。

#include <stdbool.h>
#include <stdint.h>

#include "neck_servo_core.h"

#ifdef __cplusplus
extern "C" {
#endif

bool neck_task_start(void);

// 提交运动命令（latest-wins 邮箱，仅刷新位置目标，断流不触发卸力）。
bool neck_task_submit_command(const neck_servo_motion_cmd_t *cmd);

// 请求全轴急停卸力（仅显式失能、/control/stop 或 lifecycle 停用调用）。
void neck_task_request_stop_all(void);

// micro-ROS 新会话建立时清空遗留未发送命令，保持当前保持状态不变。
void neck_task_on_session_reset(void);

// 单槽异步服务邮箱：仅允许串行由 neck_servo 任务访问 UART7。
bool neck_task_submit_service(
    const neck_servo_service_req_t *req, uint32_t *out_req_id);
bool neck_task_poll_service_result(
    uint32_t req_id, neck_servo_service_res_t *out_res, bool *out_done);
bool neck_task_is_service_busy(void);

// 原子复制最近一次发布的 8 轴状态快照。
void neck_task_copy_state(neck_servo_state_snapshot_t *out);

// 查询是否存在任意已使能颈部舵机（停机确认使用）。
bool neck_task_any_servo_enabled(void);

// DFU 安全门禁：仅当无已使能舵机、无 torque_unknown、无在途服务或待发运动命令时返回 true。
bool neck_task_is_safe_for_dfu(void);

// 刷新主机侧颈部独立心跳（仅由真实主机入站包或 Agent ping ACK 调用）。
void neck_task_note_host_heartbeat(uint32_t now_ms);

// 读取颈部任务单调递增活性计数（供 motor_rt 任务看门狗监督）。
uint32_t neck_task_heartbeat(void);

#ifdef __cplusplus
}
#endif

#endif // NECK_TASK_H

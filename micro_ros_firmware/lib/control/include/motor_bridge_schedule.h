// 电机状态桥发布调度纯策略（无 rcl/FreeRTOS 依赖，host 可直测）。
#ifndef MOTOR_BRIDGE_SCHEDULE_H
#define MOTOR_BRIDGE_SCHEDULE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t last_status_tick_ms;
  uint32_t sent_fingerprint;
  bool have_sent_status;
  bool status_dirty;
} motor_bridge_status_sched_t;

void motor_bridge_status_sched_reset(motor_bridge_status_sched_t *sched,
    uint32_t now_ms, uint32_t status_period_ms);

void motor_bridge_status_sched_mark_dirty(motor_bridge_status_sched_t *sched);

// 第一阶段门控：是否值得进入 fill_state() + 计算指纹。
bool motor_bridge_status_sched_should_sample(
    const motor_bridge_status_sched_t *sched, uint32_t now_ms,
    uint32_t status_period_ms, uint32_t min_interval_ms);

// 第二阶段判定：给定当前指纹，判断是否应当立即发布（同步更新 dirty 标志）。
bool motor_bridge_status_sched_should_publish(
    motor_bridge_status_sched_t *sched, uint32_t now_ms,
    uint32_t status_period_ms, uint32_t fingerprint);

// 记录发布结果（仅当发布成功时刷新指纹与 sent 标记）。
void motor_bridge_status_sched_on_published(
    motor_bridge_status_sched_t *sched, uint32_t now_ms,
    uint32_t fingerprint, bool ok);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_BRIDGE_SCHEDULE_H

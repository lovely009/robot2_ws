#ifndef STORAGE_BOOT_H
#define STORAGE_BOOT_H
#include <stdbool.h>
#include <stddef.h>
#include "motor_control.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  STORAGE_SAVE_IDLE = 0,
  STORAGE_SAVE_BUSY,
  STORAGE_SAVE_DONE,
  STORAGE_SAVE_FAILED,
} storage_save_state_t;

void storage_boot_load(void);
const motor_control_stored_params_t *storage_boot_params(size_t *count);
// 启动加载或运行期保存校验提交后递增，供 motor_rt_task 按需同步热插拔参数。
uint32_t storage_boot_params_revision(void);

// 同步保存（用于离线/宿主测试及单步场景）。
bool storage_save_records(const motor_control_param_view_t *views, size_t count);

// 非阻塞分步异步保存状态机（由 micro_ros_task 每拍独立推进到终态，不随 ROS 断线孤立）。
bool storage_save_begin(const motor_control_param_view_t *views, size_t count);
bool storage_save_begin_token(const motor_control_param_view_t *views,
    size_t count, uint32_t *token_out);
storage_save_state_t storage_save_poll(void);
void storage_save_service(void);
storage_save_state_t storage_save_status(uint32_t token);
bool storage_save_is_busy(void);
#ifdef __cplusplus
}
#endif
#endif

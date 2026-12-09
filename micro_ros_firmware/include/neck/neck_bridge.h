#ifndef NECK_BRIDGE_H
#define NECK_BRIDGE_H

// 颈部 8 轴 HLS3640M 舵机原生 micro-ROS 桥接（/neck/command, /neck/state, /neck/service）。

#include <stdbool.h>
#include <stddef.h>

#include <rcl/rcl.h>
#include <rclc/executor.h>

#ifdef __cplusplus
extern "C" {
#endif

size_t neck_bridge_executor_handle_count(void);
bool neck_bridge_create(rcl_node_t *node, rclc_executor_t *executor);
void neck_bridge_destroy(rcl_node_t *node, rclc_executor_t *executor);
void neck_bridge_poll(void);
void neck_bridge_service_step(void);

#ifdef __cplusplus
}
#endif

#endif // NECK_BRIDGE_H

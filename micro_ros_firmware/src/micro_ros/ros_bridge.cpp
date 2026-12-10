// micro-ROS 桥接层（agent 通信生命周期 + rclc_lifecycle + 原生话题/服务分发）。
#include "ros_bridge.h"

#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rclc_lifecycle/rclc_lifecycle.h>
#include <lifecycle_msgs/msg/state.h>
#include <lifecycle_msgs/msg/transition.h>
#include <rmw_microros/time_sync.h>
#include <rmw_microros/timing.h>
#include <std_srvs/srv/trigger.h>

#include "dfu_boot.h"
#include "imu_bridge.h"
#include "motor_bridge.h"
#include "motor_rt_task.h"
#include "neck_bridge.h"
#include "neck_task.h"
#include "param_bridge.h"
#include "ros_qos.h"
#include "serial_transport.h"
#include "time_utils.h"

static const char *kNodeName = "micro_ros_node";

static rclc_support_t g_support;
static rcl_node_t g_node;
static rclc_executor_t g_executor;
static rcl_timer_t g_timer;
static rcl_allocator_t g_allocator;
static rcl_lifecycle_state_machine_t g_state_machine;
static rclc_lifecycle_node_t g_lifecycle_node;
static rclc_lifecycle_service_context_t g_lifecycle_ctx;

static bool g_support_up = false;
static bool g_node_up = false;
static bool g_lifecycle_up = false;
static bool g_executor_up = false;
static bool g_timer_up = false;
static bool g_timer_added = false;
static bool g_ever_activated = false;
static rcl_service_t g_dfu_srv;
static std_srvs__srv__Trigger_Request g_dfu_req;
static std_srvs__srv__Trigger_Response g_dfu_res;
static char g_dfu_res_msg[64];
static bool g_dfu_srv_up = false;
static bool g_dfu_srv_added = false;

static size_t executor_handle_count() {
  // 1 timer + motor_bridge subs + param_bridge services + neck_bridge (sub+srv) + 3 lifecycle services + 1 /system/enter_dfu
  return 1U + motor_bridge_executor_handle_count() +
         PARAM_BRIDGE_EXECUTOR_HANDLES +
         neck_bridge_executor_handle_count() + 3U + 1U;
}

static void enter_dfu_cb(const void *req_in, void *res_out) {
  (void)req_in;
  auto *res = static_cast<std_srvs__srv__Trigger_Response *>(res_out);
  const char *reason = nullptr;
  res->success = dfu_boot_request_from_ros(&reason);
  const char *msg = (reason != nullptr) ? reason : "";
  const size_t len = strlen(msg);
  const size_t n = (len < sizeof(g_dfu_res_msg) - 1U) ? len : (sizeof(g_dfu_res_msg) - 1U);
  memcpy(g_dfu_res_msg, msg, n);
  g_dfu_res_msg[n] = '\0';
  res->message.data = g_dfu_res_msg;
  res->message.size = n;
  res->message.capacity = sizeof(g_dfu_res_msg);
}

static int on_lifecycle_configure(void) {
  return RCL_RET_OK;
}

static int on_lifecycle_activate(void) {
  g_ever_activated = true;
  motor_rt_set_agent_connected(true);
  return RCL_RET_OK;
}

static int on_lifecycle_deactivate(void) {
  motor_rt_request_stop_all();
  neck_task_request_stop_all();
  return RCL_RET_OK;
}

static int on_lifecycle_cleanup(void) {
  motor_rt_request_stop_all();
  neck_task_request_stop_all();
  motor_rt_set_agent_connected(false);
  return RCL_RET_OK;
}

static int on_lifecycle_shutdown(void) {
  motor_rt_request_stop_all();
  neck_task_request_stop_all();
  motor_rt_set_agent_connected(false);
  return RCL_RET_OK;
}

bool ros_bridge_is_active(void) {
  if (!g_lifecycle_up || g_state_machine.current_state == nullptr) {
    return false;
  }
  return g_state_machine.current_state->id ==
         lifecycle_msgs__msg__State__PRIMARY_STATE_ACTIVE;
}

bool ros_bridge_is_finalized(void) {
  if (!g_lifecycle_up || g_state_machine.current_state == nullptr) {
    return false;
  }
  return g_state_machine.current_state->id ==
         lifecycle_msgs__msg__State__PRIMARY_STATE_FINALIZED;
}

static void bridge_timer_cb(rcl_timer_t *timer, int64_t last_call_time) {
  (void)timer;
  (void)last_call_time;
  imu_bridge_poll();
  motor_bridge_poll();
  neck_bridge_poll();
}

void ros_bridge_destroy() {
  if (g_ever_activated) {
    motor_rt_set_agent_connected(false);
    // 断链同步触发颈部 8 轴安全卸力，避免 USB 拔线或 Agent 崩溃后舵机永久带电。
    neck_task_request_stop_all();
    g_ever_activated = false;
  }
  motor_rt_set_clock_valid(false);
  time_sync_reset();
  if (g_support_up) {
    const rmw_ret_t rc = rmw_uros_set_context_entity_destroy_session_timeout(
        rcl_context_get_rmw_context(&g_support.context), 0);
    (void)rc;
  }
  imu_bridge_destroy(&g_node);
  neck_bridge_destroy(&g_node, &g_executor);
  motor_bridge_destroy(&g_node, &g_executor);
  param_bridge_destroy(&g_node, &g_executor);

  if (g_timer_added && g_executor_up) {
    (void)rclc_executor_remove_timer(&g_executor, &g_timer);
    g_timer_added = false;
  }
  if (g_timer_up) {
    (void)rcl_timer_fini(&g_timer);
    g_timer_up = false;
  }
  if (g_dfu_srv_added && g_executor_up) {
    (void)rclc_executor_remove_service(&g_executor, &g_dfu_srv);
    g_dfu_srv_added = false;
  }
  if (g_dfu_srv_up) {
    (void)rcl_service_fini(&g_dfu_srv, &g_node);
    g_dfu_srv_up = false;
  }
  if (g_executor_up) {
    (void)rclc_executor_fini(&g_executor);
    g_executor_up = false;
  }
  if (g_lifecycle_up) {
    if (rclc_lifecycle_node_fini(&g_lifecycle_node, &g_allocator) != RCL_RET_OK) {
      lifecycle_msgs__srv__GetState_Request__fini(&g_lifecycle_node.gs_req);
      lifecycle_msgs__srv__GetState_Response__fini(&g_lifecycle_node.gs_res);
      lifecycle_msgs__srv__ChangeState_Request__fini(&g_lifecycle_node.cs_req);
      lifecycle_msgs__srv__ChangeState_Response__fini(&g_lifecycle_node.cs_res);
      lifecycle_msgs__srv__GetAvailableStates_Request__fini(&g_lifecycle_node.gas_req);
      lifecycle_msgs__srv__GetAvailableStates_Response__fini(&g_lifecycle_node.gas_res);
      memset(&g_lifecycle_node, 0, sizeof(g_lifecycle_node));
    }
    g_lifecycle_up = false;
  }
  if (g_node_up) {
    (void)rcl_node_fini(&g_node);
    g_node_up = false;
  }
  if (g_support_up) {
    (void)rclc_support_fini(&g_support);
    g_support_up = false;
  }
  serial_transport_flush_rx();
}

bool ros_bridge_create() {
  ros_bridge_destroy();

  g_allocator = rcl_get_default_allocator();
  if (rclc_support_init(&g_support, 0, nullptr, &g_allocator) != RCL_RET_OK) {
    return false;
  }
  g_support_up = true;

  if (rclc_node_init_default(&g_node, kNodeName, "", &g_support) != RCL_RET_OK) {
    ros_bridge_destroy();
    return false;
  }
  g_node_up = true;

  g_state_machine = rcl_lifecycle_get_zero_initialized_state_machine();
  if (rclc_make_node_a_lifecycle_node(&g_lifecycle_node, &g_node,
      &g_state_machine, &g_allocator, true) != RCL_RET_OK) {
    ros_bridge_destroy();
    return false;
  }
  g_lifecycle_up = true;
  g_lifecycle_ctx.lifecycle_node = &g_lifecycle_node;
  (void)rclc_lifecycle_register_on_configure(&g_lifecycle_node, on_lifecycle_configure);
  (void)rclc_lifecycle_register_on_activate(&g_lifecycle_node, on_lifecycle_activate);
  (void)rclc_lifecycle_register_on_deactivate(&g_lifecycle_node, on_lifecycle_deactivate);
  (void)rclc_lifecycle_register_on_cleanup(&g_lifecycle_node, on_lifecycle_cleanup);
  (void)rclc_lifecycle_register_callback(&g_lifecycle_node,
      lifecycle_msgs__msg__Transition__TRANSITION_ACTIVE_SHUTDOWN,
      on_lifecycle_shutdown);
  (void)rclc_lifecycle_register_callback(&g_lifecycle_node,
      lifecycle_msgs__msg__Transition__TRANSITION_INACTIVE_SHUTDOWN,
      on_lifecycle_shutdown);
  (void)rclc_lifecycle_register_callback(&g_lifecycle_node,
      lifecycle_msgs__msg__Transition__TRANSITION_UNCONFIGURED_SHUTDOWN,
      on_lifecycle_shutdown);

  if (rclc_executor_init(&g_executor, &g_support.context, executor_handle_count(),
      &g_allocator) != RCL_RET_OK) {
    ros_bridge_destroy();
    return false;
  }
  g_executor_up = true;

  if (rclc_lifecycle_init_get_state_server(&g_lifecycle_ctx, &g_executor) != RCL_RET_OK ||
      rclc_lifecycle_init_get_available_states_server(&g_lifecycle_ctx, &g_executor) != RCL_RET_OK ||
      rclc_lifecycle_init_change_state_server(&g_lifecycle_ctx, &g_executor) != RCL_RET_OK) {
    ros_bridge_destroy();
    return false;
  }
  // 为 lifecycle 三个可靠服务显式设置有限 ACK 超时，防止丢 ACK 阻塞 /control/stop。
  (void)rmw_uros_set_service_session_timeout(
      rcl_service_get_rmw_handle(&g_state_machine.com_interface.srv_get_state), 15);
  (void)rmw_uros_set_service_session_timeout(
      rcl_service_get_rmw_handle(&g_state_machine.com_interface.srv_get_available_states), 15);
  (void)rmw_uros_set_service_session_timeout(
      rcl_service_get_rmw_handle(&g_state_machine.com_interface.srv_change_state), 15);

  if (!imu_bridge_create(&g_node) ||
      !motor_bridge_create(&g_node, &g_executor) ||
      !param_bridge_create(&g_node, &g_executor) ||
      !neck_bridge_create(&g_node, &g_executor)) {
    ros_bridge_destroy();
    return false;
  }

  g_dfu_res.message.data = g_dfu_res_msg;
  g_dfu_res.message.size = 0U;
  g_dfu_res.message.capacity = sizeof(g_dfu_res_msg);
  rcl_service_options_t dfu_srv_opts = rcl_service_get_default_options();
  dfu_srv_opts.qos = qos_reliable(4);
  if (rcl_service_init(&g_dfu_srv, &g_node,
      ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger),
      "/system/enter_dfu", &dfu_srv_opts) != RCL_RET_OK) {
    ros_bridge_destroy();
    return false;
  }
  g_dfu_srv_up = true;
  (void)rmw_uros_set_service_session_timeout(
      rcl_service_get_rmw_handle(&g_dfu_srv), 15);
  if (rclc_executor_add_service(&g_executor, &g_dfu_srv, &g_dfu_req,
      &g_dfu_res, enter_dfu_cb) != RCL_RET_OK) {
    ros_bridge_destroy();
    return false;
  }
  g_dfu_srv_added = true;

  // 2ms 节拍驱动 200Hz(5ms) 发布，避免 5ms 定时器与 5ms 周期门限产生混叠跳拍。
  if (rclc_timer_init_default(&g_timer, &g_support, RCL_MS_TO_NS(2),
      bridge_timer_cb) != RCL_RET_OK) {
    ros_bridge_destroy();
    return false;
  }
  g_timer_up = true;

  if (rclc_executor_add_timer(&g_executor, &g_timer) != RCL_RET_OK) {
    ros_bridge_destroy();
    return false;
  }
  g_timer_added = true;

  const bool sync_ok = rmw_uros_sync_session(1000) == RMW_RET_OK;
  const int64_t raw_ns = rmw_uros_epoch_nanos();
  const uint64_t epoch_ns = raw_ns > 0 ? static_cast<uint64_t>(raw_ns) : 0ULL;
  time_sync_record(sync_ok && raw_ns > 0, epoch_ns);
  if (!time_clock_valid() || !motor_bridge_begin_session(epoch_ns)) {
    ros_bridge_destroy();
    return false;
  }
  neck_task_on_session_reset();

  motor_rt_set_clock_valid(true);
  if (rclc_lifecycle_change_state(&g_lifecycle_node,
      lifecycle_msgs__msg__Transition__TRANSITION_CONFIGURE, true) != RCL_RET_OK ||
      rclc_lifecycle_change_state(&g_lifecycle_node,
      lifecycle_msgs__msg__Transition__TRANSITION_ACTIVATE, true) != RCL_RET_OK) {
    ros_bridge_destroy();
    return false;
  }
  return true;
}

void ros_bridge_spin() {
  if (!g_executor_up) {
    return;
  }
  rclc_executor_spin_some(&g_executor, 0U);
  param_bridge_service_step();
  neck_bridge_service_step();
}

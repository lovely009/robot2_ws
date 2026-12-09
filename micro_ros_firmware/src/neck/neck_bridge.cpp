#include "neck_bridge.h"

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <string.h>

#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>

#include <firmware_msgs/msg/neck_servo_command.h>
#include <firmware_msgs/msg/neck_servo_state.h>
#include <firmware_msgs/srv/neck_servo_control.h>

#include "firmware_config.h"
#include "imu_bridge.h"
#include "micro_ros_task.h"
#include "motor_bridge.h"
#include "neck_servo_core.h"
#include "neck_task.h"
#include "ros_bridge.h"
#include "ros_qos.h"
#include "serial_transport.h"
#include "time_utils.h"

static_assert(NECK_SERVO_AXES == 8U, "Neck axis count mismatch");
static_assert(NECK_SERVO_READ_DATA_MAX == 15U, "Neck reg buffer size mismatch");

static_assert(NECK_STARTUP_CHECKING ==
                  firmware_msgs__msg__NeckServoState__STARTUP_CHECKING,
              "STARTUP_CHECKING mismatch");
static_assert(NECK_STARTUP_READY ==
                  firmware_msgs__msg__NeckServoState__STARTUP_READY,
              "STARTUP_READY mismatch");
static_assert(NECK_STARTUP_FAULT ==
                  firmware_msgs__msg__NeckServoState__STARTUP_FAULT,
              "STARTUP_FAULT mismatch");

static_assert(NECK_FAULT_NONE ==
                  firmware_msgs__msg__NeckServoState__FAULT_NONE,
              "FAULT_NONE mismatch");
static_assert(NECK_FAULT_STARTUP_TIMEOUT ==
                  firmware_msgs__msg__NeckServoState__FAULT_STARTUP_TIMEOUT,
              "FAULT_STARTUP_TIMEOUT mismatch");
static_assert(NECK_FAULT_OFF_UNCONFIRMED ==
                  firmware_msgs__msg__NeckServoState__FAULT_OFF_UNCONFIRMED,
              "FAULT_OFF_UNCONFIRMED mismatch");
static_assert(NECK_FAULT_UNEXPECTED_TORQUE ==
                  firmware_msgs__msg__NeckServoState__FAULT_UNEXPECTED_TORQUE,
              "FAULT_UNEXPECTED_TORQUE mismatch");
static_assert(NECK_FAULT_TURN_CLEAR_CONFIG ==
                  firmware_msgs__msg__NeckServoState__FAULT_TURN_CLEAR_CONFIG,
              "FAULT_TURN_CLEAR_CONFIG mismatch");
static_assert(NECK_FAULT_TURN_CLEAR_DRIFT ==
                  firmware_msgs__msg__NeckServoState__FAULT_TURN_CLEAR_DRIFT,
              "FAULT_TURN_CLEAR_DRIFT mismatch");
static_assert(NECK_FAULT_TURN_CLEAR_POSITION ==
                  firmware_msgs__msg__NeckServoState__FAULT_TURN_CLEAR_POSITION,
              "FAULT_TURN_CLEAR_POSITION mismatch");
static_assert(NECK_FAULT_TURN_CLEAR_REJECTED ==
                  firmware_msgs__msg__NeckServoState__FAULT_TURN_CLEAR_REJECTED,
              "FAULT_TURN_CLEAR_REJECTED mismatch");
static_assert(NECK_FAULT_TURN_CLEAR_NO_ACK ==
                  firmware_msgs__msg__NeckServoState__FAULT_TURN_CLEAR_NO_ACK,
              "FAULT_TURN_CLEAR_NO_ACK mismatch");
static_assert(NECK_FAULT_OFFLINE ==
                  firmware_msgs__msg__NeckServoState__FAULT_OFFLINE,
              "FAULT_OFFLINE mismatch");
static_assert(NECK_FAULT_FEEDBACK_INVALID ==
                  firmware_msgs__msg__NeckServoState__FAULT_FEEDBACK_INVALID,
              "FAULT_FEEDBACK_INVALID mismatch");
static_assert(NECK_FAULT_MOTION_RANGE ==
                  firmware_msgs__msg__NeckServoState__FAULT_MOTION_RANGE,
              "FAULT_MOTION_RANGE mismatch");
static_assert(NECK_FAULT_BOOT_MOTION ==
                  firmware_msgs__msg__NeckServoState__FAULT_BOOT_MOTION,
              "FAULT_BOOT_MOTION mismatch");
static_assert(NECK_FAULT_JAM == firmware_msgs__msg__NeckServoState__FAULT_JAM,
              "FAULT_JAM mismatch");
static_assert(NECK_FAULT_COMMAND_TIMEOUT ==
                  firmware_msgs__msg__NeckServoState__FAULT_COMMAND_TIMEOUT,
              "FAULT_COMMAND_TIMEOUT mismatch");
static_assert(NECK_FAULT_ENABLE_FAIL ==
                  firmware_msgs__msg__NeckServoState__FAULT_ENABLE_FAIL,
              "FAULT_ENABLE_FAIL mismatch");
static_assert(NECK_FAULT_MOTION_TX ==
                  firmware_msgs__msg__NeckServoState__FAULT_MOTION_TX,
              "FAULT_MOTION_TX mismatch");
static_assert(NECK_FAULT_CALIBRATION_TORQUE ==
                  firmware_msgs__msg__NeckServoState__FAULT_CALIBRATION_TORQUE,
              "FAULT_CALIBRATION_TORQUE mismatch");

static_assert(NECK_OP_ENABLE ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_ENABLE,
              "OP_ENABLE mismatch");
static_assert(NECK_OP_DISABLE ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_DISABLE,
              "OP_DISABLE mismatch");
static_assert(NECK_OP_SCAN ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_SCAN,
              "OP_SCAN mismatch");
static_assert(NECK_OP_CLEAR_FAULT ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_CLEAR_FAULT,
              "OP_CLEAR_FAULT mismatch");
static_assert(NECK_OP_OFFSET_GET ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_OFFSET_GET,
              "OP_OFFSET_GET mismatch");
static_assert(NECK_OP_OFFSET_SET ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_OFFSET_SET,
              "OP_OFFSET_SET mismatch");
static_assert(NECK_OP_OFFSET_WRITE_RAW ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_OFFSET_WRITE_RAW,
              "OP_OFFSET_WRITE_RAW mismatch");
static_assert(NECK_OP_OFFSET_CALIBRATE ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_OFFSET_CALIBRATE,
              "OP_OFFSET_CALIBRATE mismatch");
static_assert(NECK_OP_STATUS_SINGLE ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_STATUS_SINGLE,
              "OP_STATUS_SINGLE mismatch");
static_assert(NECK_OP_PING ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_PING,
              "OP_PING mismatch");
static_assert(NECK_OP_READ_REG ==
                  firmware_msgs__srv__NeckServoControl_Request__OP_READ_REG,
              "OP_READ_REG mismatch");

static_assert(NECK_CAL_MODE_UNLOAD_0X0B ==
                  firmware_msgs__srv__NeckServoControl_Request__CAL_MODE_UNLOAD_0X0B,
              "CAL_MODE_UNLOAD_0X0B mismatch");
static_assert(NECK_CAL_MODE_HOLD_0X28_128 ==
                  firmware_msgs__srv__NeckServoControl_Request__CAL_MODE_HOLD_0X28_128,
              "CAL_MODE_HOLD_0X28_128 mismatch");

static_assert(NECK_SRV_FLAG_HAS_REFERENCE ==
                  firmware_msgs__srv__NeckServoControl_Request__FLAG_HAS_REFERENCE,
              "FLAG_HAS_REFERENCE mismatch");
static_assert(NECK_SRV_FLAG_CONFIRM_HOLD_CAL ==
                  firmware_msgs__srv__NeckServoControl_Request__FLAG_CONFIRM_HOLD_CAL,
              "FLAG_CONFIRM_HOLD_CAL mismatch");
static_assert(NECK_SRV_FLAG_ASYNC ==
                  firmware_msgs__srv__NeckServoControl_Request__FLAG_ASYNC,
              "FLAG_ASYNC mismatch");

static_assert(NECK_SRV_STATUS_OK ==
                  firmware_msgs__srv__NeckServoControl_Response__STATUS_OK,
              "STATUS_OK mismatch");
static_assert(NECK_SRV_STATUS_ACCEPTED ==
                  firmware_msgs__srv__NeckServoControl_Response__STATUS_ACCEPTED,
              "STATUS_ACCEPTED mismatch");
static_assert(NECK_SRV_STATUS_BAD_ARGUMENT ==
                  firmware_msgs__srv__NeckServoControl_Response__STATUS_BAD_ARGUMENT,
              "STATUS_BAD_ARGUMENT mismatch");
static_assert(NECK_SRV_STATUS_BUSY ==
                  firmware_msgs__srv__NeckServoControl_Response__STATUS_BUSY,
              "STATUS_BUSY mismatch");
static_assert(NECK_SRV_STATUS_FORBIDDEN ==
                  firmware_msgs__srv__NeckServoControl_Response__STATUS_FORBIDDEN,
              "STATUS_FORBIDDEN mismatch");
static_assert(NECK_SRV_STATUS_TIMEOUT ==
                  firmware_msgs__srv__NeckServoControl_Response__STATUS_TIMEOUT,
              "STATUS_TIMEOUT mismatch");
static_assert(NECK_SRV_STATUS_FAILED ==
                  firmware_msgs__srv__NeckServoControl_Response__STATUS_FAILED,
              "STATUS_FAILED mismatch");
static_assert(NECK_SRV_STATUS_NOT_SUPPORTED ==
                  firmware_msgs__srv__NeckServoControl_Response__STATUS_NOT_SUPPORTED,
              "STATUS_NOT_SUPPORTED mismatch");

static char kNodeFrame[] = "micro_ros_node";
static char g_cmd_frame[32];

static rcl_subscription_t g_cmd_sub;
static rcl_publisher_t g_state_pub;
static rcl_service_t g_srv;

static firmware_msgs__msg__NeckServoCommand g_cmd_msg;
static firmware_msgs__msg__NeckServoState g_state_msg;
static firmware_msgs__srv__NeckServoControl_Request g_srv_req;
static firmware_msgs__srv__NeckServoControl_Response g_srv_res;

static bool g_created = false;
static bool g_cmd_sub_up = false;
static bool g_cmd_sub_added = false;
static bool g_state_pub_up = false;
static bool g_srv_up = false;
static bool g_srv_added = false;

static bool g_state_init = false;
static uint32_t g_last_publish_ms = 0U;
static uint32_t g_state_seq = 0U;
static uint32_t g_publish_fail_count = 0U;
static bool g_cmd_seq_init = false;
static uint32_t g_last_cmd_seq = 0U;
static uint64_t g_cmd_seq_session = 0U;

static constexpr size_t kNeckResponseHeadroomBytes = 320U;
static constexpr uint32_t kNeckServiceStepBudgetMs = 6U;
static constexpr uint32_t kNeckReplyRetryTimeoutMs = 150U;

// /neck/service 非阻塞状态机：绝不在 rclc_executor 回调中阻塞等待 UART7，
// 防止 400–1200ms 舵机使能/标定冻结 /control/stop、躯干电机命令与 DFU 轮询。
struct NeckServiceFsm {
  bool active = false;
  rmw_request_id_t req_id{};
  uint64_t session = 0U;
  uint32_t task_req_id = 0U;
  uint32_t deadline_ms = 0U;
};
static NeckServiceFsm g_srv_fsm;
static bool g_pending_reply_valid = false;
static rmw_request_id_t g_pending_reply_id{};
static uint64_t g_pending_reply_session = 0U;
static uint32_t g_pending_reply_deadline_ms = 0U;

static void fill_status_snapshot(
    firmware_msgs__srv__NeckServoControl_Response *res) {
  neck_servo_state_snapshot_t snap{};
  neck_task_copy_state(&snap);
  res->startup_state = snap.startup_state;
  res->fault_axis = snap.fault_axis;
  res->fault_code = snap.fault_code;
  res->enabled_mask = snap.enabled_mask;
}

static bool service_op_is_read_only(uint8_t op) {
  return op == firmware_msgs__srv__NeckServoControl_Request__OP_OFFSET_GET ||
         op == firmware_msgs__srv__NeckServoControl_Request__OP_STATUS_SINGLE ||
         op == firmware_msgs__srv__NeckServoControl_Request__OP_PING ||
         op == firmware_msgs__srv__NeckServoControl_Request__OP_READ_REG;
}

// 写/运动/标定操作严格要求匹配当前有效 session_id，禁止 session==0 绕过；
// 仅 OP_DISABLE（安全卸力）和只读查询在必要时放行 session==0。
static bool service_session_allowed(uint8_t op, uint64_t req_session,
                                    uint64_t current_session) {
  if (op == firmware_msgs__srv__NeckServoControl_Request__OP_DISABLE) {
    return (req_session == 0U) ||
           (current_session != 0U && req_session == current_session);
  }
  if (!ros_bridge_is_active() || current_session == 0U) {
    return false;
  }
  if (service_op_is_read_only(op)) {
    return req_session == 0U || req_session == current_session;
  }
  return req_session == current_session;
}

static uint32_t service_wait_timeout_ms(
    const firmware_msgs__srv__NeckServoControl_Request *req) {
  if (req->op == firmware_msgs__srv__NeckServoControl_Request__OP_ENABLE) {
    const bool multi_axis =
        ((req->axis_mask & (req->axis_mask - 1U)) != 0U) ||
        (req->axis_mask == 0U && req->servo_id == 0U);
    return multi_axis ? 1200U : 400U;
  }
  return 400U;
}

static bool send_neck_response(
    rmw_request_id_t *req_id,
    firmware_msgs__srv__NeckServoControl_Response *res) {
  if (!g_srv_up || req_id == nullptr || res == nullptr) {
    return false;
  }
  serial_transport_send_begin_sized(kNeckResponseHeadroomBytes);
  const rcl_ret_t rc = rcl_send_response(&g_srv, req_id, res);
  serial_transport_send_end();
  return rc == RCL_RET_OK;
}

static void fill_service_response_from_core(
    const neck_servo_service_res_t &core_res,
    firmware_msgs__srv__NeckServoControl_Response *res) {
  *res = firmware_msgs__srv__NeckServoControl_Response{};
  res->status = core_res.status;
  res->startup_state = core_res.startup_state;
  res->fault_axis = core_res.fault_axis;
  res->fault_code = core_res.fault_code;
  res->enabled_mask = core_res.enabled_mask;
  res->unconfirmed_mask = core_res.unconfirmed_mask;
  res->value = core_res.value;
  res->raw_value = core_res.raw_value;
  res->position_raw = core_res.position_raw;
  res->speed_raw = core_res.speed_raw;
  res->load_raw = core_res.load_raw;
  res->voltage_0p1v = core_res.voltage_0p1v;
  res->temperature_c = core_res.temperature_c;
  res->servo_error = core_res.servo_error;
  res->reg_length = core_res.reg_length;
  const uint8_t copy_len =
      (core_res.reg_length <= NECK_SERVO_READ_DATA_MAX)
          ? core_res.reg_length
          : static_cast<uint8_t>(NECK_SERVO_READ_DATA_MAX);
  if (copy_len > 0U) {
    memcpy(res->reg_data, core_res.reg_data, copy_len);
  }
}

static void command_cb(const void *msgin) {
  if (msgin == nullptr || !ros_bridge_is_active()) {
    return;
  }
  const auto *msg =
      static_cast<const firmware_msgs__msg__NeckServoCommand *>(msgin);
  const uint64_t current_session = motor_bridge_session_id();
  if (current_session == 0U || msg->session_id != current_session) {
    return;
  }
  if (g_cmd_seq_session != current_session) {
    g_cmd_seq_session = current_session;
    g_cmd_seq_init = false;
    g_last_cmd_seq = 0U;
  }
  // wrap-safe 单调序号校验（sequence != 0 时拒绝重复/乱序旧包）。
  if (msg->sequence != 0U) {
    if (g_cmd_seq_init &&
        static_cast<int32_t>(msg->sequence - g_last_cmd_seq) <= 0) {
      return;
    }
    g_last_cmd_seq = msg->sequence;
    g_cmd_seq_init = true;
  }

  // 全部入口验签通过后再刷新链路活性与颈部独立心跳。
  micro_ros_note_agent_rx();
  neck_task_note_host_heartbeat(millis());

  if (msg->axis_mask == 0U) {
    return;
  }

  neck_servo_motion_cmd_t cmd{};
  cmd.axis_mask = msg->axis_mask;
  memcpy(cmd.position_raw, msg->position_raw, sizeof(cmd.position_raw));
  memcpy(cmd.speed, msg->speed, sizeof(cmd.speed));
  memcpy(cmd.acceleration, msg->acceleration, sizeof(cmd.acceleration));
  memcpy(cmd.torque_limit, msg->torque_limit, sizeof(cmd.torque_limit));
  (void)neck_task_submit_command(&cmd);
}

static void start_neck_service_request(
    const rmw_request_id_t &req_id,
    const firmware_msgs__srv__NeckServoControl_Request &req) {
  g_srv_res = firmware_msgs__srv__NeckServoControl_Response{};
  const uint64_t current_session = motor_bridge_session_id();
  if (!service_session_allowed(req.op, req.session_id, current_session)) {
    fill_status_snapshot(&g_srv_res);
    g_srv_res.status =
        firmware_msgs__srv__NeckServoControl_Response__STATUS_FORBIDDEN;
    rmw_request_id_t reply_id = req_id;
    (void)send_neck_response(&reply_id, &g_srv_res);
    return;
  }

  // 验签通过后再刷新链路与颈部心跳。
  micro_ros_note_agent_rx();
  neck_task_note_host_heartbeat(millis());

  neck_servo_service_req_t core_req{};
  core_req.op = req.op;
  core_req.servo_id = req.servo_id;
  core_req.axis_mask = req.axis_mask;
  core_req.mode = req.mode;
  core_req.flags = req.flags;
  core_req.value = req.value;
  core_req.raw_value = req.raw_value;
  core_req.reg_address = req.reg_address;
  core_req.reg_length = req.reg_length;

  uint32_t task_req_id = 0U;
  if (!neck_task_submit_service(&core_req, &task_req_id)) {
    fill_status_snapshot(&g_srv_res);
    g_srv_res.status = firmware_msgs__srv__NeckServoControl_Response__STATUS_BUSY;
    rmw_request_id_t reply_id = req_id;
    (void)send_neck_response(&reply_id, &g_srv_res);
    return;
  }

  const bool is_async =
      (req.op == firmware_msgs__srv__NeckServoControl_Request__OP_SCAN) ||
      (req.op ==
       firmware_msgs__srv__NeckServoControl_Request__OP_CLEAR_FAULT) ||
      ((req.flags &
        firmware_msgs__srv__NeckServoControl_Request__FLAG_ASYNC) != 0U);
  if (is_async) {
    fill_status_snapshot(&g_srv_res);
    g_srv_res.status =
        firmware_msgs__srv__NeckServoControl_Response__STATUS_ACCEPTED;
    rmw_request_id_t reply_id = req_id;
    (void)send_neck_response(&reply_id, &g_srv_res);
    return;
  }

  g_srv_fsm.active = true;
  g_srv_fsm.req_id = req_id;
  g_srv_fsm.session = current_session;
  g_srv_fsm.task_req_id = task_req_id;
  g_srv_fsm.deadline_ms = millis() + service_wait_timeout_ms(&req);
}

void neck_bridge_service_step(void) {
  if (!g_created || !g_srv_up) {
    return;
  }
  const uint32_t step_start_ms = millis();

  // 先重试上一拍因 USB 队列忙未能发出的终态回复。
  if (g_pending_reply_valid) {
    if (!ros_bridge_is_active() ||
        motor_bridge_session_id() != g_pending_reply_session ||
        static_cast<int32_t>(millis() - g_pending_reply_deadline_ms) >= 0) {
      g_pending_reply_valid = false;
    } else if (send_neck_response(&g_pending_reply_id, &g_srv_res)) {
      g_pending_reply_valid = false;
    }
  }

  // 每次 spin 取空 /neck/service 待处理请求，避免占满共享 RX 静态历史池；超预算先停止取新请求，避免取出后丢回复。
  for (uint8_t drain = 0U; drain < 4U; ++drain) {
    if (drain > 0U &&
        static_cast<uint32_t>(millis() - step_start_ms) >=
            kNeckServiceStepBudgetMs) {
      break;
    }
    rmw_request_id_t incoming_id{};
    if (rcl_take_request(&g_srv, &incoming_id, &g_srv_req) != RCL_RET_OK) {
      break;
    }
    // OP_DISABLE 具有最高安全抢占优先级：即使当前有在途服务或待发回复，也立即请求急停卸力。
    if (g_srv_req.op == firmware_msgs__srv__NeckServoControl_Request__OP_DISABLE &&
        service_session_allowed(g_srv_req.op, g_srv_req.session_id,
                                motor_bridge_session_id())) {
      micro_ros_note_agent_rx();
      neck_task_note_host_heartbeat(millis());
      neck_task_request_stop_all();
      if (!g_srv_fsm.active && !g_pending_reply_valid) {
        start_neck_service_request(incoming_id, g_srv_req);
      } else {
        firmware_msgs__srv__NeckServoControl_Response stop_res{};
        fill_status_snapshot(&stop_res);
        stop_res.status =
            firmware_msgs__srv__NeckServoControl_Response__STATUS_ACCEPTED;
        (void)send_neck_response(&incoming_id, &stop_res);
      }
      continue;
    }
    const bool busy = g_srv_fsm.active || g_pending_reply_valid;
    if (busy) {
      firmware_msgs__srv__NeckServoControl_Response busy_res{};
      fill_status_snapshot(&busy_res);
      busy_res.status =
          firmware_msgs__srv__NeckServoControl_Response__STATUS_BUSY;
      (void)send_neck_response(&incoming_id, &busy_res);
    } else {
      start_neck_service_request(incoming_id, g_srv_req);
    }
  }

  if (!g_srv_fsm.active) {
    return;
  }

  // 会话切换或停用时立即作废旧事务。
  if (!ros_bridge_is_active() ||
      (g_srv_fsm.session != 0U &&
       motor_bridge_session_id() != g_srv_fsm.session)) {
    g_srv_fsm = NeckServiceFsm{};
    return;
  }

  neck_servo_service_res_t core_res{};
  bool done = false;
  const bool polled =
      neck_task_poll_service_result(g_srv_fsm.task_req_id, &core_res, &done);
  const bool timed_out =
      !done &&
      static_cast<int32_t>(millis() - g_srv_fsm.deadline_ms) >= 0;
  if (!polled || (!done && !timed_out)) {
    return;
  }

  if (done) {
    fill_service_response_from_core(core_res, &g_srv_res);
  } else {
    g_srv_res = firmware_msgs__srv__NeckServoControl_Response{};
    fill_status_snapshot(&g_srv_res);
    g_srv_res.status =
        firmware_msgs__srv__NeckServoControl_Response__STATUS_TIMEOUT;
  }

  rmw_request_id_t reply_id = g_srv_fsm.req_id;
  const uint64_t reply_session = g_srv_fsm.session;
  g_srv_fsm = NeckServiceFsm{};
  if (!send_neck_response(&reply_id, &g_srv_res)) {
    g_pending_reply_valid = true;
    g_pending_reply_id = reply_id;
    g_pending_reply_session = reply_session;
    g_pending_reply_deadline_ms = millis() + kNeckReplyRetryTimeoutMs;
  }
}

size_t neck_bridge_executor_handle_count(void) { return 1U; }

bool neck_bridge_create(rcl_node_t *node, rclc_executor_t *executor) {
  if (node == nullptr || executor == nullptr) {
    return false;
  }
  if (g_created) {
    neck_bridge_destroy(node, executor);
  }

  g_cmd_sub = rcl_get_zero_initialized_subscription();
  g_state_pub = rcl_get_zero_initialized_publisher();
  g_srv = rcl_get_zero_initialized_service();

  g_cmd_msg = firmware_msgs__msg__NeckServoCommand{};
  g_cmd_msg.header.frame_id.data = g_cmd_frame;
  g_cmd_msg.header.frame_id.size = 0U;
  g_cmd_msg.header.frame_id.capacity = sizeof(g_cmd_frame);

  g_state_msg = firmware_msgs__msg__NeckServoState{};
  g_state_msg.header.frame_id.data = kNodeFrame;
  g_state_msg.header.frame_id.size = sizeof(kNodeFrame) - 1U;
  g_state_msg.header.frame_id.capacity = sizeof(kNodeFrame);

  g_srv_req = firmware_msgs__srv__NeckServoControl_Request{};
  g_srv_res = firmware_msgs__srv__NeckServoControl_Response{};

  g_state_init = false;
  g_last_publish_ms = 0U;
  g_state_seq = 0U;
  g_publish_fail_count = 0U;
  g_cmd_seq_init = false;
  g_last_cmd_seq = 0U;
  g_cmd_seq_session = 0U;
  g_srv_fsm = NeckServiceFsm{};
  g_pending_reply_valid = false;

  const rmw_qos_profile_t stream_qos = qos_stream();
  if (rclc_subscription_init(
          &g_cmd_sub, node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(firmware_msgs, msg, NeckServoCommand),
          "/neck/command", &stream_qos) != RCL_RET_OK) {
    neck_bridge_destroy(node, executor);
    return false;
  }
  g_cmd_sub_up = true;

  if (rclc_publisher_init(
          &g_state_pub, node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(firmware_msgs, msg, NeckServoState),
          "/neck/state", &stream_qos) != RCL_RET_OK) {
    neck_bridge_destroy(node, executor);
    return false;
  }
  g_state_pub_up = true;

  rcl_service_options_t srv_opts = rcl_service_get_default_options();
  srv_opts.qos = qos_reliable(4U);
  if (rcl_service_init(
          &g_srv, node,
          ROSIDL_GET_SRV_TYPE_SUPPORT(firmware_msgs, srv, NeckServoControl),
          "/neck/service", &srv_opts) != RCL_RET_OK) {
    neck_bridge_destroy(node, executor);
    return false;
  }
  g_srv_up = true;
  // 限制可靠服务响应等 ACK 最长 15ms，防止丢 ACK 阻塞 /control/stop。
  (void)rmw_uros_set_service_session_timeout(
      rcl_service_get_rmw_handle(&g_srv), 15);

  if (rclc_executor_add_subscription(executor, &g_cmd_sub, &g_cmd_msg,
                                     command_cb, ON_NEW_DATA) != RCL_RET_OK) {
    neck_bridge_destroy(node, executor);
    return false;
  }
  g_cmd_sub_added = true;

  // g_srv 不注册进 rclc_executor：由 neck_bridge_service_step() 以非阻塞
  // rcl_take_request/rcl_send_response 驱动，彻底消除 400–1200ms 阻塞。
  g_srv_added = false;

  g_created = true;
  return true;
}

void neck_bridge_destroy(rcl_node_t *node, rclc_executor_t *executor) {
  g_created = false;
  g_state_init = false;
  g_srv_fsm = NeckServiceFsm{};
  g_pending_reply_valid = false;
  g_cmd_seq_init = false;
  g_cmd_seq_session = 0U;
  if (executor != nullptr) {
    if (g_cmd_sub_added) {
      (void)rclc_executor_remove_subscription(executor, &g_cmd_sub);
    }
    if (g_srv_added) {
      (void)rclc_executor_remove_service(executor, &g_srv);
    }
  }
  g_cmd_sub_added = false;
  g_srv_added = false;

  if (node != nullptr) {
    if (g_cmd_sub_up) {
      (void)rcl_subscription_fini(&g_cmd_sub, node);
    }
    if (g_state_pub_up) {
      (void)rcl_publisher_fini(&g_state_pub, node);
    }
    if (g_srv_up) {
      (void)rcl_service_fini(&g_srv, node);
    }
  }
  g_cmd_sub_up = false;
  g_state_pub_up = false;
  g_srv_up = false;
}

void neck_bridge_poll(void) {
  if (!g_created || !g_state_pub_up || !ros_bridge_is_active()) {
    return;
  }

  const uint32_t now_ms = millis();
  // 注意：本机定时发布不续主机心跳；心跳仅由真实的入站包（micro_ros_note_agent_rx）
  // 或成功的 Agent ping ACK 续期，确保 USB 拔线/Agent 死亡时能按时触发独立急停。
  if (g_state_init &&
      static_cast<uint32_t>(now_ms - g_last_publish_ms) <
          FIRMWARE_NECK_REPORT_PERIOD_MS) {
    return;
  }
  g_last_publish_ms = now_ms;
  g_state_init = true;

  neck_servo_state_snapshot_t snap{};
  neck_task_copy_state(&snap);

  uint64_t epoch_ns = 0ULL;
  if (!time_sample_epoch(snap.tick_ms, &epoch_ns)) {
    epoch_ns = time_epoch_now();
  }
  fill_epoch_stamp(&g_state_msg.header.stamp, epoch_ns);

  g_state_msg.session_id = motor_bridge_session_id();
  g_state_msg.tick_ms = snap.tick_ms;
  g_state_msg.sequence = ++g_state_seq;
  g_state_msg.startup_state = snap.startup_state;
  g_state_msg.startup_epoch = snap.startup_epoch;
  g_state_msg.fault_axis = snap.fault_axis;
  g_state_msg.fault_code = snap.fault_code;
  g_state_msg.fault_latched = snap.fault_latched;
  g_state_msg.service_busy = neck_task_is_service_busy();

  g_state_msg.detected_mask = snap.detected_mask;
  g_state_msg.online_mask = snap.online_mask;
  g_state_msg.checked_mask = snap.checked_mask;
  g_state_msg.enabled_mask = snap.enabled_mask;
  g_state_msg.position_valid_mask = snap.position_valid_mask;
  g_state_msg.current_valid_mask = snap.current_valid_mask;
  g_state_msg.moving_mask = snap.moving_mask;
  g_state_msg.torque_unknown_mask = snap.torque_unknown_mask;
  g_state_msg.released_mask = snap.released_mask;
  g_state_msg.clear_no_ack_mask = snap.clear_no_ack_mask;

  memcpy(g_state_msg.position_raw, snap.position_raw,
         sizeof(g_state_msg.position_raw));
  memcpy(g_state_msg.target_raw, snap.target_raw,
         sizeof(g_state_msg.target_raw));
  memcpy(g_state_msg.current_raw, snap.current_raw,
         sizeof(g_state_msg.current_raw));
  memcpy(g_state_msg.position_age_ms, snap.position_age_ms,
         sizeof(g_state_msg.position_age_ms));
  memcpy(g_state_msg.servo_error, snap.servo_error,
         sizeof(g_state_msg.servo_error));

  g_state_msg.bus_tx_errors = snap.bus_tx_errors;
  g_state_msg.bus_timeouts = snap.bus_timeouts;
  g_state_msg.bus_bad_replies = snap.bus_bad_replies;
  g_state_msg.uart_rx_overflows = snap.uart_rx_overflows;
  g_state_msg.uart_errors = snap.uart_errors;

  serial_transport_send_begin_sized(320U);
  const rcl_ret_t rc = rcl_publish(&g_state_pub, &g_state_msg, nullptr);
  serial_transport_send_end();
  if (rc != RCL_RET_OK) {
    ++g_publish_fail_count;
  }
}

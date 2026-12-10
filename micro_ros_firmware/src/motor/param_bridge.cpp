// 原生 ROS 2 服务桥：/motor/submit_policy、/motor/execute_config、/motor/get_device_info。
// /motor/execute_config 采用非阻塞异步状态机（rcl_take_request + param_bridge_service_step +
// rcl_send_response），绝不在 rclc executor 回调中睡眠或阻塞 W25Q64，确保 /control/stop、
// 心跳、时钟同步与 DFU 永不被配置事务饿死。
#include "param_bridge.h"

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <firmware_msgs/msg/config_request.h>
#include <firmware_msgs/srv/execute_config.h>
#include <firmware_msgs/srv/get_device_info.h>
#include <firmware_msgs/srv/submit_policy.h>
#include <rcl/error_handling.h>
#include <rmw_microros/timing.h>

#include "firmware_config.h"
#include "firmware_runtime_config.h"
#include "motor_bridge.h"
#include "motor_protocol_adapter.h"
#include "motor_rt_task.h"
#include "ros_bridge.h"
#include "ros_qos.h"
#include "serial_transport.h"
#include "storage_boot.h"
#include "time_utils.h"

static constexpr size_t kMotorCapacity = FIRMWARE_MAX_MOTORS;
static constexpr uint16_t kMotorIdNone = UINT16_MAX;
static constexpr uint16_t kInvalid = 10U, kSubmitFailed = 11U, kUnknownMotor = 12U, kTimeout = 21U;
static constexpr uint16_t kDeviceSaveMask = MOTOR_PROTOCOL_PARAM_SAVE_SLOTS_MASK;
static constexpr size_t kConfigResponseHeadroomBytes = 512U;
static constexpr uint32_t kConfigDedupWindowMs = 2000U;
static constexpr uint32_t kW25AsyncSaveTimeoutMs = 4000U;

static rcl_service_t g_policy_srv, g_config_srv, g_info_srv;
static bool g_policy_up = false, g_config_up = false, g_info_up = false;
static bool g_policy_added = false, g_info_added = false;
static bool g_created = false;

static firmware_msgs__srv__SubmitPolicy_Request g_policy_req;
static firmware_msgs__srv__SubmitPolicy_Response g_policy_res;
static firmware_msgs__msg__MotorPolicyTarget g_policy_targets[kMotorCapacity];
static char g_policy_req_frame[32], g_policy_intent_id[32], g_policy_reason[64];

static firmware_msgs__srv__ExecuteConfig_Request g_config_req;
static firmware_msgs__srv__ExecuteConfig_Response g_config_res;
static firmware_msgs__msg__ParamSetTarget g_config_targets[16];
static char g_config_req_frame[32], g_config_res_intent[32];

static firmware_msgs__srv__GetDeviceInfo_Request g_info_req;
static firmware_msgs__srv__GetDeviceInfo_Response g_info_res;
static firmware_msgs__msg__MotorTopologyEntry g_info_topo[kMotorCapacity];
static firmware_msgs__msg__DeviceParamEntry g_info_params[kMotorCapacity];
static char g_info_models[kMotorCapacity][32];
static char kNodeFrame[] = "micro_ros_node";

// 参数视图与拓扑副本属于低频 ROS 配置路径，放回 RAM_D1 .bss，为 DTCM 腾出硬实时空间。
static motor_control_param_view_t g_views[kMotorCapacity];
static size_t g_view_count = 0U;
static motor_rt_topology_entry_t g_topology[kMotorCapacity];

static uint32_t g_info_revision = 1U;
static uint32_t g_last_kernel_param_rev = 0U;
static uint32_t g_next_policy_gen = 1U, g_next_req_id = 1U;
static uint16_t g_last_error = 0U, g_last_error_motor = kMotorIdNone;

static uint32_t g_pending_tx_id = 0U;
static bool g_pending_tx_done = false;
static uint16_t g_pending_tx_reason = 0U;

static uint64_t g_last_cfg_session = 0U;
static uint32_t g_last_cfg_req_id = 0U;
static uint32_t g_last_cfg_tick_ms = 0U;
static firmware_msgs__msg__ConfigResult g_last_cfg_res;

struct CoalescedItem {
  control_mailbox_config_request_t req;
  uint16_t target_count;
};

enum class AsyncConfigKind : uint8_t {
  kIdle = 0,
  kParamSetBatch,
  kSingleMotorCmd,
  kSyncW25,
};

struct AsyncConfigFsm {
  AsyncConfigKind kind = AsyncConfigKind::kIdle;
  rmw_request_id_t req_id{};
  uint64_t session = 0U;
  uint32_t client_request_id = 0U;
  uint8_t msg_kind = 0U;
  uint8_t msg_command = 0U;
  uint32_t batch_deadline_ms = 0U;
  uint32_t step_deadline_ms = 0U;
  uint32_t active_tx_id = 0U;
  CoalescedItem items[16]{};
  size_t item_count = 0U;
  size_t item_index = 0U;
  uint16_t completed = 0U;
  uint16_t failed = 0U;
  uint16_t last_err = 0U;
  uint32_t sync_save_token = 0U;
  size_t sync_view_count = 0U;
};
static AsyncConfigFsm g_cfg_fsm;

// 单槽待重试回复缓冲：当 USB TX 短暂繁忙时保留终态回复并在后续 spin 重试（不阻塞本拍）。
static bool g_pending_reply_valid = false;
static uint64_t g_pending_reply_session = 0U;
static uint32_t g_pending_reply_deadline_ms = 0U;
static rmw_request_id_t g_pending_reply_id{};
static constexpr uint32_t kPendingReplyRetryMs = 200U;
static constexpr uint32_t kServiceStepBudgetMs = 15U;

static bool any_motor_enabled(void) {
  for (size_t i = 0U; i < g_view_count; ++i) {
    if (g_views[i].enable) return true;
  }
  return false;
}

static const motor_control_param_view_t *find_view(uint16_t motor_id) {
  for (size_t i = 0U; i < g_view_count; ++i) {
    if (g_views[i].motor_id == motor_id) return &g_views[i];
  }
  return nullptr;
}

static void set_str(rosidl_runtime_c__String &dst, char *buf, size_t cap, const char *src) {
  const size_t len = strlen(src);
  const size_t n = len < (cap - 1U) ? len : (cap - 1U);
  memcpy(buf, src, n);
  buf[n] = '\0';
  dst.data = buf;
  dst.size = n;
  dst.capacity = cap;
}

static uint32_t next_internal_id(void) {
  g_next_req_id = (g_next_req_id + 1U) & 0x3FFFFFFFU;
  if (g_next_req_id == 0U) g_next_req_id = 1U;
  return 0x40000000U | g_next_req_id;
}

static void init_config_result(firmware_msgs__msg__ConfigResult &out,
    uint64_t session, uint32_t req_id, uint8_t kind, uint8_t cmd) {
  out.session_id = session;
  out.request_id = req_id;
  out.kind = kind;
  out.command = cmd;
  out.status = firmware_msgs__msg__ConfigResult__STATUS_FAILED;
  out.error_code = kInvalid;
  out.completed_targets = 0U;
  out.failed_targets = 0U;
  set_str(out.intent_id, g_config_res_intent, sizeof(g_config_res_intent), "");
}

static bool send_config_response(rmw_request_id_t *req_id,
    firmware_msgs__srv__ExecuteConfig_Response *res) {
  if (!g_config_up || req_id == nullptr || res == nullptr) return false;
  serial_transport_send_begin_sized(kConfigResponseHeadroomBytes);
  const rcl_ret_t rc = rcl_send_response(&g_config_srv, req_id, res);
  serial_transport_send_end();
  return rc == RCL_RET_OK;
}

static void record_cfg_dedup(uint64_t session, uint32_t client_req_id,
    const firmware_msgs__msg__ConfigResult &res) {
  if (client_req_id != 0U) {
    g_last_cfg_session = session;
    g_last_cfg_req_id = client_req_id;
    g_last_cfg_tick_ms = millis();
    g_last_cfg_res = res;
  }
}

void param_bridge_on_config_result(const motor_control_event_t *event) {
  if (!g_created || event == nullptr || event->type != MOTOR_CONTROL_EVENT_CONFIG_RESULT) return;
  if (g_pending_tx_id != 0U && event->request_id == g_pending_tx_id) {
    g_pending_tx_reason = event->reason;
    g_pending_tx_done = true;
  }
  if (event->reason != MOTOR_PROTOCOL_CONFIG_OK) {
    g_last_error = event->reason;
    g_last_error_motor = event->motor_id;
  }
}

static void submit_policy_cb(const void *req_in, void *res_out) {
  const auto &req = *static_cast<const firmware_msgs__srv__SubmitPolicy_Request *>(req_in);
  auto &res = *static_cast<firmware_msgs__srv__SubmitPolicy_Response *>(res_out);
  const uint64_t session = motor_bridge_session_id();
  res.accepted = false;
  res.session_id = session;
  res.policy_generation = 0U;
  res.request_id = 0U;
  set_str(res.intent_id, g_policy_intent_id, sizeof(g_policy_intent_id), "");
  set_str(res.reason, g_policy_reason, sizeof(g_policy_reason), "");

  if (!ros_bridge_is_active() || session == 0U || req.session_id != session) {
    set_str(res.reason, g_policy_reason, sizeof(g_policy_reason), "session mismatch or inactive");
    return;
  }
  if (req.targets.size == 0U || req.targets.size > kMotorCapacity) {
    set_str(res.reason, g_policy_reason, sizeof(g_policy_reason), "invalid target count");
    return;
  }

  uint64_t disable_mask = 0U;
  uint64_t seen_mask = 0U;
  bool any_enable = false;
  for (size_t i = 0U; i < req.targets.size; ++i) {
    const auto &p = req.targets.data[i];
    if (p.motor_id == 0U || p.motor_id > 64U ||
        !isfinite(p.kp) || !isfinite(p.kd) || p.kp < 0.0f || p.kd < 0.0f ||
        !isfinite(p.max_spring_torque_nm) ||
        (p.max_spring_torque_nm < 0.0f &&
         p.max_spring_torque_nm != CONTROL_POLICY_SPRING_TORQUE_KEEP)) {
      set_str(res.reason, g_policy_reason, sizeof(g_policy_reason), "invalid policy target");
      return;
    }
    const uint64_t bit = UINT64_C(1) << (p.motor_id - 1U);
    if (seen_mask & bit) {
      set_str(res.reason, g_policy_reason, sizeof(g_policy_reason), "duplicate motor_id");
      return;
    }
    seen_mask |= bit;
    if (p.enabled) any_enable = true;
    else disable_mask |= bit;
  }

  if (!any_enable) {
    motor_rt_request_disable(disable_mask);
    res.accepted = true;
    snprintf(g_policy_intent_id, sizeof(g_policy_intent_id), "fw:disable");
    res.intent_id.data = g_policy_intent_id;
    res.intent_id.size = strlen(g_policy_intent_id);
    res.intent_id.capacity = sizeof(g_policy_intent_id);
    return;
  }

  const uint32_t now = millis();
  if (++g_next_policy_gen == 0U) {
    ++g_next_policy_gen;
  }
  const uint32_t gen = g_next_policy_gen;
  const uint32_t req_id = next_internal_id();
  control_policy_snapshot_t policy{};
  policy.request_id = req_id;
  policy.received_tick_ms = now;
  policy.valid_until_tick_ms = now + 80U;
  policy.policy_generation = gen;
  policy.lease_id = 0U;
  policy.target_count = req.targets.size;
  for (size_t i = 0U; i < req.targets.size; ++i) {
    const auto &p = req.targets.data[i];
    policy.targets[i] = {
        p.motor_id, p.enabled, p.kp, p.kd, p.confirm_unprotected, p.max_spring_torque_nm};
  }
  if (!motor_bridge_submit_policy_with_lease(&policy)) {
    if (disable_mask != 0U) {
      motor_rt_request_disable(disable_mask);
    }
    set_str(res.reason, g_policy_reason, sizeof(g_policy_reason), "mailbox rejected policy");
    return;
  }
  res.accepted = true;
  res.policy_generation = gen;
  res.request_id = req_id;
  snprintf(g_policy_intent_id, sizeof(g_policy_intent_id), "fw:%lu", (unsigned long)gen);
  res.intent_id.data = g_policy_intent_id;
  res.intent_id.size = strlen(g_policy_intent_id);
  res.intent_id.capacity = sizeof(g_policy_intent_id);
}

static bool parse_slot_raw_value(uint8_t slot, float value, uint32_t *raw_out) {
  const motor_protocol_param_slot_spec_t *spec = motor_protocol_param_slot_spec(slot);
  if (spec == nullptr || raw_out == nullptr || !isfinite(value)) return false;
  if (spec->raw_to_si_scale == 1.0f) {
    if (floorf(value) != value || value < static_cast<float>(spec->raw_min) ||
        value > static_cast<float>(spec->raw_max)) {
      return false;
    }
    *raw_out = static_cast<uint32_t>(lroundf(value));
    return true;
  }
  const float inv_scale = 1.0f / spec->raw_to_si_scale;
  const float scaled = value * inv_scale;
  if (!isfinite(scaled) || fabsf(scaled - roundf(scaled)) > 1e-3f) return false;
  const long rounded = lroundf(scaled);
  if (rounded < static_cast<long>(spec->raw_min) ||
      rounded > static_cast<long>(spec->raw_max)) {
    return false;
  }
  *raw_out = static_cast<uint32_t>(rounded);
  return true;
}

static bool build_param_item(const firmware_msgs__msg__ParamSetTarget &t,
    control_mailbox_config_request_t &item) {
  memset(&item, 0, sizeof(item));
  item.motor_id = t.motor_id;
  if (!isfinite(t.value)) return false;
  uint32_t raw = 0U;
  switch (t.field) {
  case firmware_msgs__msg__ParamSetTarget__FIELD_VEL_LIMIT:
    if (t.value <= 0.0f) return false;
    item.kind = CONTROL_MAILBOX_CONFIG_SET_VELOCITY_LIMIT;
    item.value.max_velocity_rad_s = t.value;
    return true;
  case firmware_msgs__msg__ParamSetTarget__FIELD_TORQUE_LIMIT:
    if (t.value <= 0.0f) return false;
    item.kind = CONTROL_MAILBOX_CONFIG_SET_TORQUE_LIMIT;
    item.value.max_torque_nm = t.value;
    return true;
  case firmware_msgs__msg__ParamSetTarget__FIELD_LIMIT_PROTECT:
    if (!parse_slot_raw_value(MOTOR_PROTOCOL_PARAM_SLOT_SAFETY, t.value, &raw)) return false;
    item.kind = CONTROL_MAILBOX_CONFIG_SET_SAFETY_PROTECT;
    item.value.safety_protect_raw = (raw == 1U) ? 0U : 1U; // 0=保护开
    return true;
  case firmware_msgs__msg__ParamSetTarget__FIELD_DIRECTION:
    if (!parse_slot_raw_value(MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION, t.value, &raw)) return false;
    item.kind = CONTROL_MAILBOX_CONFIG_SET_DIRECTION;
    item.value.direction_raw = raw;
    return true;
  case firmware_msgs__msg__ParamSetTarget__FIELD_T_MAX:
    if (!parse_slot_raw_value(MOTOR_PROTOCOL_PARAM_SLOT_T_MAX, t.value, &raw)) return false;
    item.kind = CONTROL_MAILBOX_CONFIG_SET_T_MAX;
    item.value.t_max_raw = raw;
    return true;
  case firmware_msgs__msg__ParamSetTarget__FIELD_KP_MAX:
    if (!parse_slot_raw_value(MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX, t.value, &raw)) return false;
    item.kind = CONTROL_MAILBOX_CONFIG_SET_KP_MAX;
    item.value.kp_max_raw = raw;
    return true;
  case firmware_msgs__msg__ParamSetTarget__FIELD_KD_MAX:
    if (!parse_slot_raw_value(MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX, t.value, &raw)) return false;
    item.kind = CONTROL_MAILBOX_CONFIG_SET_KD_MAX;
    item.value.kd_max_raw = raw;
    return true;
  case firmware_msgs__msg__ParamSetTarget__FIELD_P_MAX:
    if (!parse_slot_raw_value(MOTOR_PROTOCOL_PARAM_SLOT_P_MAX, t.value, &raw)) return false;
    item.kind = CONTROL_MAILBOX_CONFIG_SET_P_MAX;
    item.value.p_max_raw = raw;
    return true;
  case firmware_msgs__msg__ParamSetTarget__FIELD_V_MAX:
    if (!parse_slot_raw_value(MOTOR_PROTOCOL_PARAM_SLOT_V_MAX, t.value, &raw)) return false;
    item.kind = CONTROL_MAILBOX_CONFIG_SET_V_MAX;
    item.value.v_max_raw = raw;
    return true;
  case firmware_msgs__msg__ParamSetTarget__FIELD_NODE_ID:
    if (!parse_slot_raw_value(MOTOR_PROTOCOL_PARAM_SLOT_NODE_ID, t.value, &raw)) return false;
    item.kind = CONTROL_MAILBOX_CONFIG_SET_NODE_ID;
    item.value.new_node_id = static_cast<uint16_t>(raw);
    return true;
  default:
    return false;
  }
}

static void finish_async_fsm(uint8_t status, uint16_t error_code,
    uint16_t completed, uint16_t failed) {
  auto &out = g_config_res.result;
  init_config_result(out, g_cfg_fsm.session, g_cfg_fsm.client_request_id,
      g_cfg_fsm.msg_kind, g_cfg_fsm.msg_command);
  out.status = status;
  out.error_code = error_code;
  out.completed_targets = completed;
  out.failed_targets = failed;
  record_cfg_dedup(g_cfg_fsm.session, g_cfg_fsm.client_request_id, out);
  rmw_request_id_t reply_id = g_cfg_fsm.req_id;
  g_pending_tx_id = 0U;
  g_pending_tx_done = false;
  g_cfg_fsm = AsyncConfigFsm{};
  if (ros_bridge_is_active() && motor_bridge_session_id() == out.session_id) {
    if (!send_config_response(&reply_id, &g_config_res)) {
      g_pending_reply_valid = true;
      g_pending_reply_session = out.session_id;
      g_pending_reply_id = reply_id;
      g_pending_reply_deadline_ms = millis() + kPendingReplyRetryMs;
    }
  }
}

static void submit_next_batch_item(void) {
  while (g_cfg_fsm.item_index < g_cfg_fsm.item_count) {
    const uint32_t now_ms = millis();
    const int32_t remaining_ms =
        static_cast<int32_t>(g_cfg_fsm.batch_deadline_ms - now_ms);
    if (remaining_ms <= 0) {
      for (size_t k = g_cfg_fsm.item_index; k < g_cfg_fsm.item_count; ++k) {
        g_cfg_fsm.failed += g_cfg_fsm.items[k].target_count;
      }
      g_cfg_fsm.last_err = kTimeout;
      g_cfg_fsm.item_index = g_cfg_fsm.item_count;
      break;
    }
    auto &item = g_cfg_fsm.items[g_cfg_fsm.item_index].req;
    const uint32_t tx_id = next_internal_id();
    item.request_id = tx_id;
    item.received_tick_ms = now_ms;
    item.valid_until_tick_ms = now_ms + 300U;
    g_pending_tx_done = false;
    g_pending_tx_id = tx_id;
    motor_rt_watch_config_result(tx_id);
    if (!motor_rt_submit_config(&item)) {
      g_pending_tx_id = 0U;
      motor_rt_watch_config_result(0U);
      g_cfg_fsm.failed += g_cfg_fsm.items[g_cfg_fsm.item_index].target_count;
      g_cfg_fsm.last_err = kSubmitFailed;
      ++g_cfg_fsm.item_index;
      continue;
    }
    const uint32_t step_timeout = static_cast<uint32_t>(remaining_ms) < 300U
        ? static_cast<uint32_t>(remaining_ms) : 300U;
    g_cfg_fsm.active_tx_id = tx_id;
    g_cfg_fsm.step_deadline_ms = now_ms + step_timeout;
    return;
  }
  finish_async_fsm(
      g_cfg_fsm.failed == 0U
          ? static_cast<uint8_t>(firmware_msgs__msg__ConfigResult__STATUS_SUCCEEDED)
          : static_cast<uint8_t>(firmware_msgs__msg__ConfigResult__STATUS_FAILED),
      g_cfg_fsm.last_err, g_cfg_fsm.completed, g_cfg_fsm.failed);
}

static void start_execute_config_request(const rmw_request_id_t &req_id,
    const firmware_msgs__srv__ExecuteConfig_Request &req) {
  const auto &r = req.request;
  const uint64_t session = motor_bridge_session_id();
  auto &out = g_config_res.result;
  init_config_result(out, session, r.request_id, r.kind, r.command);

  rmw_request_id_t reply_id = req_id;
  if (!ros_bridge_is_active() || session == 0U || r.session_id != session) {
    send_config_response(&reply_id, &g_config_res);
    return;
  }
  const uint32_t now_ms = millis();
  if (r.request_id != 0U && g_last_cfg_session == session &&
      g_last_cfg_req_id == r.request_id &&
      (uint32_t)(now_ms - g_last_cfg_tick_ms) < kConfigDedupWindowMs) {
    out = g_last_cfg_res;
    out.session_id = session;
    set_str(out.intent_id, g_config_res_intent, sizeof(g_config_res_intent), "");
    send_config_response(&reply_id, &g_config_res);
    return;
  }

  auto reply_now = [&]() {
    record_cfg_dedup(session, r.request_id, out);
    if (!send_config_response(&reply_id, &g_config_res)) {
      g_pending_reply_valid = true;
      g_pending_reply_session = session;
      g_pending_reply_id = reply_id;
      g_pending_reply_deadline_ms = millis() + kPendingReplyRetryMs;
    }
  };

  g_view_count = motor_rt_copy_param_views(g_views, kMotorCapacity);

  if (r.kind == firmware_msgs__msg__ConfigRequest__CONFIG_KIND_PARAM_SET) {
    if (r.command != firmware_msgs__msg__ConfigRequest__COMMAND_SAVE ||
        r.motor_id != kMotorIdNone ||
        r.targets.size == 0U || r.targets.size > 16U) {
      out.failed_targets = 1U;
      reply_now();
      return;
    }
    if (any_motor_enabled()) {
      out.status = firmware_msgs__msg__ConfigResult__STATUS_BUSY;
      out.error_code = kInvalid;
      out.failed_targets = 1U;
      reply_now();
      return;
    }

    CoalescedItem items[16]{};
    size_t item_count = 0U;
    for (size_t i = 0U; i < r.targets.size; ++i) {
      const auto &t = r.targets.data[i];
      const auto *v = find_view(t.motor_id);
      const bool soft_limit_field =
          t.field == firmware_msgs__msg__ParamSetTarget__FIELD_POS_MIN ||
          t.field == firmware_msgs__msg__ParamSetTarget__FIELD_POS_MAX ||
          t.field == firmware_msgs__msg__ParamSetTarget__FIELD_VEL_LIMIT ||
          t.field == firmware_msgs__msg__ParamSetTarget__FIELD_TORQUE_LIMIT;
      if (!v || !v->bound || (!v->device_side_limits && !soft_limit_field) || v->enable) {
        out.error_code = kInvalid;
        out.failed_targets = static_cast<uint16_t>(r.targets.size);
        reply_now();
        return;
      }
      if (t.field == firmware_msgs__msg__ParamSetTarget__FIELD_POS_MIN ||
          t.field == firmware_msgs__msg__ParamSetTarget__FIELD_POS_MAX) {
        if (!isfinite(t.value)) {
          out.error_code = kInvalid;
          out.failed_targets = static_cast<uint16_t>(r.targets.size);
          reply_now();
          return;
        }
        size_t pos_idx = item_count;
        for (size_t j = 0U; j < item_count; ++j) {
          if (items[j].req.motor_id == t.motor_id &&
              items[j].req.kind == CONTROL_MAILBOX_CONFIG_SET_POSITION_LIMITS) {
            pos_idx = j;
            break;
          }
        }
        if (pos_idx == item_count) {
          items[item_count].req.motor_id = t.motor_id;
          items[item_count].req.kind = CONTROL_MAILBOX_CONFIG_SET_POSITION_LIMITS;
          items[item_count].req.value.position_limits.min_position_rad = v->pos_min_rad;
          items[item_count].req.value.position_limits.max_position_rad = v->pos_max_rad;
          items[item_count].target_count = 0U;
          ++item_count;
        }
        if (t.field == firmware_msgs__msg__ParamSetTarget__FIELD_POS_MIN) {
          items[pos_idx].req.value.position_limits.min_position_rad = t.value;
        } else {
          items[pos_idx].req.value.position_limits.max_position_rad = t.value;
        }
        items[pos_idx].target_count++;
      } else {
        control_mailbox_config_request_t item{};
        if (!build_param_item(t, item)) {
          out.error_code = kInvalid;
          out.failed_targets = static_cast<uint16_t>(r.targets.size);
          reply_now();
          return;
        }
        items[item_count].req = item;
        items[item_count].target_count = 1U;
        ++item_count;
      }
    }
    for (size_t j = 0U; j < item_count; ++j) {
      if (items[j].req.kind == CONTROL_MAILBOX_CONFIG_SET_POSITION_LIMITS) {
        const float pmin = items[j].req.value.position_limits.min_position_rad;
        const float pmax = items[j].req.value.position_limits.max_position_rad;
        if (!isfinite(pmin) || !isfinite(pmax) || !(pmin < pmax)) {
          out.error_code = kInvalid;
          out.failed_targets = static_cast<uint16_t>(r.targets.size);
          reply_now();
          return;
        }
      }
    }

    const uint32_t batch_budget_ms = req.timeout_ms == 0U ? 1200U
        : (req.timeout_ms < 500U ? 500U : (req.timeout_ms > 1200U ? 1200U : req.timeout_ms));
    g_cfg_fsm = AsyncConfigFsm{};
    g_cfg_fsm.kind = AsyncConfigKind::kParamSetBatch;
    g_cfg_fsm.req_id = req_id;
    g_cfg_fsm.session = session;
    g_cfg_fsm.client_request_id = r.request_id;
    g_cfg_fsm.msg_kind = r.kind;
    g_cfg_fsm.msg_command = r.command;
    g_cfg_fsm.batch_deadline_ms = millis() + batch_budget_ms;
    g_cfg_fsm.item_count = item_count;
    memcpy(g_cfg_fsm.items, items, item_count * sizeof(items[0]));
    submit_next_batch_item();
    return;
  }

  if (r.kind == firmware_msgs__msg__ConfigRequest__CONFIG_KIND_FIRMWARE_PARAMETERS) {
    if (r.targets.size == 0U || r.targets.size > FIRMWARE_RT_FIELD_COUNT ||
        r.motor_id != firmware_msgs__msg__ConfigRequest__MOTOR_ID_NONE ||
        r.command != 0U) {
      out.failed_targets = 1U;
      reply_now();
      return;
    }
    bool changes_cmd_hz = false;
    uint32_t seen_fields_mask = 0U;
    for (size_t i = 0U; i < r.targets.size; ++i) {
      const auto &t = r.targets.data[i];
      if (t.motor_id != firmware_msgs__msg__ConfigRequest__MOTOR_ID_NONE ||
          t.field >= FIRMWARE_RT_FIELD_COUNT ||
          (seen_fields_mask & (1U << t.field)) != 0U ||
          !isfinite(t.value) || t.value < 1.0f || t.value > 1000.0f ||
          floorf(t.value) != t.value ||
          !firmware_runtime_config_valid(t.field, static_cast<uint16_t>(lroundf(t.value)))) {
        out.error_code = kInvalid;
        out.failed_targets = 1U;
        reply_now();
        return;
      }
      seen_fields_mask |= (1U << t.field);
      if (t.field == FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ) {
        changes_cmd_hz = true;
      }
    }
    if (changes_cmd_hz && any_motor_enabled()) {
      out.status = firmware_msgs__msg__ConfigResult__STATUS_BUSY;
      out.error_code = kInvalid;
      out.failed_targets = 1U;
      reply_now();
      return;
    }
    for (size_t i = 0U; i < r.targets.size; ++i) {
      const auto &t = r.targets.data[i];
      (void)firmware_runtime_config_set(t.field, static_cast<uint16_t>(lroundf(t.value)));
    }
    out.status = firmware_msgs__msg__ConfigResult__STATUS_SUCCEEDED;
    out.error_code = 0U;
    out.completed_targets = static_cast<uint16_t>(r.targets.size);
    out.failed_targets = 0U;
    reply_now();
    return;
  }

  if (r.kind != firmware_msgs__msg__ConfigRequest__CONFIG_KIND_SYSTEM_COMMAND ||
      r.targets.size != 0U) {
    out.failed_targets = 1U;
    reply_now();
    return;
  }

  if (r.command == firmware_msgs__msg__ConfigRequest__COMMAND_REPORT) {
    out.status = firmware_msgs__msg__ConfigResult__STATUS_SUCCEEDED;
    out.error_code = 0U;
    out.completed_targets = static_cast<uint16_t>(g_view_count);
    reply_now();
    return;
  }

  if (r.command == firmware_msgs__msg__ConfigRequest__COMMAND_SYNC_W25) {
    control_lease_state_t auth{};
    motor_rt_copy_control_lease(&auth);
    if (auth.active || any_motor_enabled()) {
      out.status = firmware_msgs__msg__ConfigResult__STATUS_BUSY;
      out.error_code = kInvalid;
      out.failed_targets = 1U;
      reply_now();
      return;
    }
    // 发起非阻塞分步 W25Q64 保存：Flash 写入由 micro_ros_task 主循环独立推进到终态，
    // 不受 ROS 断线或桥超时影响，期间照常响应 /control/stop 与心跳。
    uint32_t save_token = 0U;
    if (!storage_save_begin_token(g_views, g_view_count, &save_token)) {
      out.error_code = kSubmitFailed;
      out.failed_targets = 1U;
      reply_now();
      return;
    }
    g_cfg_fsm = AsyncConfigFsm{};
    g_cfg_fsm.kind = AsyncConfigKind::kSyncW25;
    g_cfg_fsm.req_id = req_id;
    g_cfg_fsm.session = session;
    g_cfg_fsm.client_request_id = r.request_id;
    g_cfg_fsm.msg_kind = r.kind;
    g_cfg_fsm.msg_command = r.command;
    g_cfg_fsm.sync_save_token = save_token;
    g_cfg_fsm.sync_view_count = g_view_count;
    g_cfg_fsm.batch_deadline_ms = millis() + kW25AsyncSaveTimeoutMs;
    return;
  }

  const auto *v = find_view(r.motor_id);
  if (!v || !v->bound) {
    out.error_code = kUnknownMotor;
    out.failed_targets = 1U;
    reply_now();
    return;
  }
  if (any_motor_enabled() &&
      (r.command == firmware_msgs__msg__ConfigRequest__COMMAND_REFRESH ||
       r.command == firmware_msgs__msg__ConfigRequest__COMMAND_SET_ZERO ||
       r.command == firmware_msgs__msg__ConfigRequest__COMMAND_CLEAR_FAULT ||
       r.command == firmware_msgs__msg__ConfigRequest__COMMAND_SAVE_DEVICE)) {
    out.status = firmware_msgs__msg__ConfigResult__STATUS_BUSY;
    out.error_code = kInvalid;
    out.failed_targets = 1U;
    reply_now();
    return;
  }

  control_mailbox_config_request_t item{};
  item.motor_id = r.motor_id;
  if (r.command == firmware_msgs__msg__ConfigRequest__COMMAND_REFRESH)
    item.kind = CONTROL_MAILBOX_CONFIG_REFRESH_PARAMS;
  else if (r.command == firmware_msgs__msg__ConfigRequest__COMMAND_SET_ZERO)
    item.kind = CONTROL_MAILBOX_CONFIG_SET_ZERO;
  else if (r.command == firmware_msgs__msg__ConfigRequest__COMMAND_CLEAR_FAULT)
    item.kind = CONTROL_MAILBOX_CONFIG_CLEAR_FAULT;
  else if (r.command == firmware_msgs__msg__ConfigRequest__COMMAND_SAVE_DEVICE) {
    if (!v->device_side_limits) { out.failed_targets = 1U; reply_now(); return; }
    item.kind = CONTROL_MAILBOX_CONFIG_SAVE_DEVICE_FLASH;
    item.value.save_slots = kDeviceSaveMask;
  } else {
    out.failed_targets = 1U;
    reply_now();
    return;
  }

  const bool is_save = item.kind == CONTROL_MAILBOX_CONFIG_SAVE_DEVICE_FLASH;
  const uint32_t max_wait_ms = is_save ? 2500U : 500U;
  const uint32_t wait_ms = req.timeout_ms == 0U ? max_wait_ms
      : (req.timeout_ms > max_wait_ms ? max_wait_ms : req.timeout_ms);
  const uint32_t tx_id = next_internal_id();
  item.request_id = tx_id;
  item.received_tick_ms = millis();
  item.valid_until_tick_ms = item.received_tick_ms + 500U;
  g_pending_tx_done = false;
  g_pending_tx_id = tx_id;
  motor_rt_watch_config_result(tx_id);
  if (!motor_rt_submit_config(&item)) {
    g_pending_tx_id = 0U;
    motor_rt_watch_config_result(0U);
    out.error_code = kSubmitFailed;
    out.failed_targets = 1U;
    reply_now();
    return;
  }

  g_cfg_fsm = AsyncConfigFsm{};
  g_cfg_fsm.kind = AsyncConfigKind::kSingleMotorCmd;
  g_cfg_fsm.req_id = req_id;
  g_cfg_fsm.session = session;
  g_cfg_fsm.client_request_id = r.request_id;
  g_cfg_fsm.msg_kind = r.kind;
  g_cfg_fsm.msg_command = r.command;
  g_cfg_fsm.active_tx_id = tx_id;
  g_cfg_fsm.step_deadline_ms = millis() + wait_ms;
}

void param_bridge_service_step(void) {
  if (!g_created || !g_config_up) return;
  const uint32_t step_start_ms = millis();

  // 先重试上一拍因 USB 队列忙未能发出的终态回复（超时或换会话即丢弃）。
  if (g_pending_reply_valid) {
    if (!ros_bridge_is_active() ||
        motor_bridge_session_id() != g_pending_reply_session ||
        (int32_t)(millis() - g_pending_reply_deadline_ms) >= 0) {
      g_pending_reply_valid = false;
    } else if (send_config_response(&g_pending_reply_id, &g_config_res)) {
      g_pending_reply_valid = false;
    }
  }

  // 每次 spin 取空 /motor/execute_config 的待处理请求，防止占满 rmw_microxrcedds
  // 共享的 4 槽静态 RX 缓冲池（RMW_UXRCE_MAX_HISTORY=4）进而挤丢 /control/stop。
  // rmw_microxrcedds 无请求时返回 RMW_RET_ERROR，非 RCL_RET_OK 一律视为无请求。
  for (uint8_t drain = 0U; drain < 4U; ++drain) {
    if (drain > 0U &&
        static_cast<uint32_t>(millis() - step_start_ms) >= kServiceStepBudgetMs) {
      break;
    }
    rmw_request_id_t incoming_id{};
    if (rcl_take_request(&g_config_srv, &incoming_id, &g_config_req) != RCL_RET_OK) {
      break;
    }
    const bool busy = g_cfg_fsm.kind != AsyncConfigKind::kIdle || g_pending_reply_valid;
    if (busy) {
      firmware_msgs__srv__ExecuteConfig_Response busy_res{};
      char busy_intent[4] = "";
      busy_res.result.session_id = motor_bridge_session_id();
      busy_res.result.request_id = g_config_req.request.request_id;
      busy_res.result.kind = g_config_req.request.kind;
      busy_res.result.command = g_config_req.request.command;
      busy_res.result.status = firmware_msgs__msg__ConfigResult__STATUS_BUSY;
      busy_res.result.error_code = kInvalid;
      busy_res.result.completed_targets = 0U;
      busy_res.result.failed_targets = 1U;
      busy_res.result.intent_id.data = busy_intent;
      busy_res.result.intent_id.size = 0U;
      busy_res.result.intent_id.capacity = sizeof(busy_intent);
      (void)send_config_response(&incoming_id, &busy_res);
    } else {
      start_execute_config_request(incoming_id, g_config_req);
    }
  }

  if (g_cfg_fsm.kind == AsyncConfigKind::kIdle) {
    return;
  }

  // 会话失效或切换时立即作废旧事务，绝不在新会话上回复旧事务的 response。
  if (!ros_bridge_is_active() || motor_bridge_session_id() != g_cfg_fsm.session) {
    g_pending_tx_id = 0U;
    g_pending_tx_done = false;
    g_cfg_fsm = AsyncConfigFsm{};
    return;
  }

  if (g_cfg_fsm.kind == AsyncConfigKind::kSyncW25) {
    // 硬件状态机由 micro_ros_task 每拍独立推进；此处只按 token 观察结果并回复 ROS。
    const storage_save_state_t st = storage_save_status(g_cfg_fsm.sync_save_token);
    if (st == STORAGE_SAVE_DONE) {
      size_t saved_count = 0U;
      const motor_control_stored_params_t *saved = storage_boot_params(&saved_count);
      motor_rt_clear_record_dirty_matching_stored(saved, saved_count);
      finish_async_fsm(firmware_msgs__msg__ConfigResult__STATUS_SUCCEEDED,
          0U, static_cast<uint16_t>(g_cfg_fsm.sync_view_count), 0U);
    } else if (st == STORAGE_SAVE_FAILED ||
               (int32_t)(millis() - g_cfg_fsm.batch_deadline_ms) >= 0) {
      finish_async_fsm(firmware_msgs__msg__ConfigResult__STATUS_FAILED,
          kSubmitFailed, 0U, 1U);
    }
    return;
  }

  // 推进等待中的电机配置事务：逐条抽取并在 6ms 预算内发布，超预算则把剩余事件留在内核环中，不丢事件。
  static constexpr uint32_t kParamEventsBudgetMs = 6U;
  const uint32_t events_start_ms = millis();
  for (uint8_t i = 0U; i < 8U; ++i) {
    if (i > 0U &&
        static_cast<uint32_t>(millis() - events_start_ms) >= kParamEventsBudgetMs) {
      break;
    }
    motor_control_event_t ev{};
    if (motor_rt_drain_events(&ev, 1U) == 0U) {
      break;
    }
    if (!motor_bridge_publish_event(&ev)) {
      break;
    }
  }

  // 独占监听结果槽兜底：不受其他 policy/归一事件覆写，也不受 128 项事件环丢旧影响。
  if (!g_pending_tx_done && g_cfg_fsm.active_tx_id != 0U) {
    uint16_t slot_reason = 0U;
    uint16_t slot_motor = kMotorIdNone;
    if (motor_rt_peek_config_result(g_cfg_fsm.active_tx_id, &slot_reason, &slot_motor)) {
      g_pending_tx_reason = slot_reason;
      g_pending_tx_done = true;
      if (slot_reason != MOTOR_PROTOCOL_CONFIG_OK) {
        g_last_error = slot_reason;
        g_last_error_motor = slot_motor;
      }
    }
  }

  const bool tx_done = g_pending_tx_done && g_pending_tx_id == g_cfg_fsm.active_tx_id;
  const bool step_timed_out =
      !tx_done && (int32_t)(millis() - g_cfg_fsm.step_deadline_ms) >= 0;
  if (!tx_done && !step_timed_out) {
    return;
  }

  const uint16_t reason = g_pending_tx_reason;
  g_pending_tx_id = 0U;
  g_pending_tx_done = false;

  if (g_cfg_fsm.kind == AsyncConfigKind::kSingleMotorCmd) {
    if (step_timed_out) {
      finish_async_fsm(firmware_msgs__msg__ConfigResult__STATUS_PENDING,
          kTimeout, 0U, 1U);
    } else if (reason == MOTOR_PROTOCOL_CONFIG_OK) {
      finish_async_fsm(firmware_msgs__msg__ConfigResult__STATUS_SUCCEEDED,
          reason, 1U, 0U);
    } else {
      finish_async_fsm(firmware_msgs__msg__ConfigResult__STATUS_FAILED,
          reason, 0U, 1U);
    }
    return;
  }

  // kParamSetBatch
  if (step_timed_out) {
    g_cfg_fsm.failed += g_cfg_fsm.items[g_cfg_fsm.item_index].target_count;
    g_cfg_fsm.last_err = kTimeout;
  } else if (reason == MOTOR_PROTOCOL_CONFIG_OK) {
    g_cfg_fsm.completed += g_cfg_fsm.items[g_cfg_fsm.item_index].target_count;
  } else {
    g_cfg_fsm.failed += g_cfg_fsm.items[g_cfg_fsm.item_index].target_count;
    g_cfg_fsm.last_err = reason;
  }
  ++g_cfg_fsm.item_index;
  submit_next_batch_item();
}

static void encode_parameters(firmware_msgs__msg__DeviceParamEntry &out,
    const motor_control_param_view_t &v) {
  out.motor_id = v.motor_id;
  out.dev_init_state = v.dev_init;
  out.record_dirty = v.record_dirty_slots != 0U;
  out.mismatch_mask = v.dev_mismatch_mask;
  float rec[MOTOR_PROTOCOL_PARAM_SLOT_COUNT], dev[MOTOR_PROTOCOL_PARAM_SLOT_COUNT];
  for (size_t i = 0U; i < MOTOR_PROTOCOL_PARAM_SLOT_COUNT; ++i) {
    rec[i] = (v.record_raw_present & (1U << i)) ? v.record_si[i] : NAN;
    dev[i] = (v.dev_raw_present & (1U << i)) ? v.dev_si[i] : NAN;
  }
  out.rec_pos_min = rec[MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN];
  out.dev_pos_min = dev[MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN];
  out.rec_pos_max = rec[MOTOR_PROTOCOL_PARAM_SLOT_POS_MAX];
  out.dev_pos_max = dev[MOTOR_PROTOCOL_PARAM_SLOT_POS_MAX];
  out.rec_vel_limit = rec[MOTOR_PROTOCOL_PARAM_SLOT_VEL_MAX];
  out.dev_vel_limit = dev[MOTOR_PROTOCOL_PARAM_SLOT_VEL_MAX];
  out.rec_torque_limit = rec[MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX];
  out.dev_torque_limit = dev[MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX];
  out.rec_safety = rec[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY];
  out.dev_safety = dev[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY];
  out.rec_direction = rec[MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION];
  out.dev_direction = dev[MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION];
  out.rec_t_max = rec[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX];
  out.dev_t_max = dev[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX];
  out.rec_node_id = rec[MOTOR_PROTOCOL_PARAM_SLOT_NODE_ID];
  out.dev_node_id = dev[MOTOR_PROTOCOL_PARAM_SLOT_NODE_ID];
  out.rec_kp_max = rec[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX];
  out.dev_kp_max = dev[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX];
  out.rec_kd_max = rec[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX];
  out.dev_kd_max = dev[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX];
  out.rec_p_max = rec[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX];
  out.dev_p_max = dev[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX];
  out.rec_v_max = rec[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX];
  out.dev_v_max = dev[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX];
}

static void get_device_info_cb(const void *req_in, void *res_out) {
  const auto &req = *static_cast<const firmware_msgs__srv__GetDeviceInfo_Request *>(req_in);
  auto &res = *static_cast<firmware_msgs__srv__GetDeviceInfo_Response *>(res_out);
  auto &info = res.info;
  uint64_t epoch_ns = 0U;
  (void)time_sample_epoch(millis(), &epoch_ns);
  fill_epoch_stamp(&info.header.stamp, epoch_ns);
  info.header.frame_id.data = kNodeFrame;
  info.header.frame_id.size = sizeof(kNodeFrame) - 1U;
  info.header.frame_id.capacity = sizeof(kNodeFrame);
  info.schema_version = firmware_msgs__msg__MotorDeviceInfo__SCHEMA_VERSION;
  info.session_id = motor_bridge_session_id();
  info.info_revision = g_info_revision;

  g_view_count = motor_rt_copy_param_views(g_views, kMotorCapacity);
  const size_t topo_count = motor_rt_copy_topology(g_topology, kMotorCapacity);

  size_t topo_out = 0U;
  for (size_t i = 0U; i < topo_count && topo_out < kMotorCapacity; ++i) {
    if (req.motor_id != 0U && g_topology[i].motor_id != req.motor_id) continue;
    const auto &in = g_topology[i];
    auto &out = g_info_topo[topo_out];
    out.motor_id = in.motor_id;
    out.bus_index = in.bus_index;
    out.protocol = in.protocol;
    set_str(out.model_name, g_info_models[topo_out], sizeof(g_info_models[topo_out]), in.model_name);
    out.capability_flags = in.capability_flags;
    out.online = in.online;
    out.conflict = in.conflict;
    ++topo_out;
  }
  info.topology.size = topo_out;

  size_t param_out = 0U;
  for (size_t i = 0U; i < g_view_count && param_out < kMotorCapacity; ++i) {
    if (req.motor_id != 0U && g_views[i].motor_id != req.motor_id) continue;
    encode_parameters(g_info_params[param_out++], g_views[i]);
  }
  info.params.size = param_out;
}

void param_bridge_poll(void) {
  if (!g_created) return;
  // O(1) 无锁修订号检查，替代 200Hz 10KB 参数视图拷贝与全量字节哈希。
  const uint32_t rev = motor_rt_param_revision();
  if (rev != g_last_kernel_param_rev) {
    g_last_kernel_param_rev = rev;
    if (++g_info_revision == 0U) ++g_info_revision;
  }
}

void param_bridge_fill_system_state(firmware_msgs__msg__MotorSystemState *out) {
  if (!out) return;
  out->info_revision = g_info_revision;
  out->last_error = g_last_error;
  out->last_error_motor = g_last_error_motor;
  uint16_t frequencies[FIRMWARE_RT_FIELD_COUNT] = {};
  firmware_runtime_config_copy(frequencies);
  out->firmware_values_valid = true;
  memcpy(out->firmware_values, frequencies, sizeof(frequencies));
  out->firmware_unsaved = firmware_runtime_config_unsaved();
}

bool param_bridge_create(rcl_node_t *node, rclc_executor_t *executor) {
  if (g_created) return true;
  if (!node || !executor) return false;
  memset(g_views, 0, sizeof(g_views));
  g_cfg_fsm = AsyncConfigFsm{};
  g_last_kernel_param_rev = motor_rt_param_revision();

  g_policy_req.header.frame_id.data = g_policy_req_frame;
  g_policy_req.header.frame_id.capacity = sizeof(g_policy_req_frame);
  g_policy_req.targets.data = g_policy_targets;
  g_policy_req.targets.capacity = kMotorCapacity;

  g_config_req.request.header.frame_id.data = g_config_req_frame;
  g_config_req.request.header.frame_id.capacity = sizeof(g_config_req_frame);
  g_config_req.request.targets.data = g_config_targets;
  g_config_req.request.targets.capacity = 16U;

  g_info_res.info.header.frame_id.data = kNodeFrame;
  g_info_res.info.header.frame_id.size = sizeof(kNodeFrame) - 1U;
  g_info_res.info.header.frame_id.capacity = sizeof(kNodeFrame);
  g_info_res.info.topology.data = g_info_topo;
  g_info_res.info.topology.capacity = kMotorCapacity;
  g_info_res.info.params.data = g_info_params;
  g_info_res.info.params.capacity = kMotorCapacity;
  for (size_t i = 0U; i < kMotorCapacity; ++i) {
    g_info_topo[i].model_name.data = g_info_models[i];
    g_info_topo[i].model_name.capacity = sizeof(g_info_models[i]);
  }

  rcl_service_options_t srv_opts = rcl_service_get_default_options();
  srv_opts.qos = qos_reliable(4);
  if (rcl_service_init(&g_policy_srv, node,
      ROSIDL_GET_SRV_TYPE_SUPPORT(firmware_msgs, srv, SubmitPolicy),
      "/motor/submit_policy", &srv_opts) != RCL_RET_OK) {
    param_bridge_destroy(node, executor); return false;
  }
  g_policy_up = true;
  (void)rmw_uros_set_service_session_timeout(
      rcl_service_get_rmw_handle(&g_policy_srv), 15);

  if (rcl_service_init(&g_config_srv, node,
      ROSIDL_GET_SRV_TYPE_SUPPORT(firmware_msgs, srv, ExecuteConfig),
      "/motor/execute_config", &srv_opts) != RCL_RET_OK) {
    param_bridge_destroy(node, executor); return false;
  }
  g_config_up = true;
  // 限制可靠服务响应等 ACK 最长 10ms（与 /motor/events 同口径），防止丢 ACK 时阻塞 /control/stop。
  (void)rmw_uros_set_service_session_timeout(
      rcl_service_get_rmw_handle(&g_config_srv), 10);

  if (rcl_service_init(&g_info_srv, node,
      ROSIDL_GET_SRV_TYPE_SUPPORT(firmware_msgs, srv, GetDeviceInfo),
      "/motor/get_device_info", &srv_opts) != RCL_RET_OK) {
    param_bridge_destroy(node, executor); return false;
  }
  g_info_up = true;
  // /motor/get_device_info 多分片载荷（~5.5 KB），限定 30ms 避免丢 ACK 时挂死 1s。
  (void)rmw_uros_set_service_session_timeout(
      rcl_service_get_rmw_handle(&g_info_srv), 30);

  if (rclc_executor_add_service(executor, &g_policy_srv, &g_policy_req,
      &g_policy_res, submit_policy_cb) != RCL_RET_OK) {
    param_bridge_destroy(node, executor); return false;
  }
  g_policy_added = true;

  // g_config_srv 不注册进 rclc_executor：由 param_bridge_service_step() 以非阻塞
  // rcl_take_request/rcl_send_response 驱动，防止阻塞急停与心跳。
  if (rclc_executor_add_service(executor, &g_info_srv, &g_info_req,
      &g_info_res, get_device_info_cb) != RCL_RET_OK) {
    param_bridge_destroy(node, executor); return false;
  }
  g_info_added = true;

  g_created = true;
  return true;
}

void param_bridge_destroy(rcl_node_t *node, rclc_executor_t *executor) {
  g_created = false;
  g_cfg_fsm = AsyncConfigFsm{};
  g_pending_reply_valid = false;
  g_view_count = 0U;
  g_pending_tx_id = 0U;
  g_pending_tx_done = false;
  g_last_error = 0U;
  g_last_error_motor = kMotorIdNone;
  if (executor != nullptr) {
    if (g_policy_added) (void)rclc_executor_remove_service(executor, &g_policy_srv);
    if (g_info_added) (void)rclc_executor_remove_service(executor, &g_info_srv);
  }
  g_policy_added = g_info_added = false;
  if (g_policy_up) (void)rcl_service_fini(&g_policy_srv, node);
  if (g_config_up) (void)rcl_service_fini(&g_config_srv, node);
  if (g_info_up) (void)rcl_service_fini(&g_info_srv, node);
  g_policy_up = g_config_up = g_info_up = false;
}

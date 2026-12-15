// 原生电机域 ROS 2 桥（Schema 8，37 电机单帧直发，标准 Header 时间戳）。
#include "motor_bridge.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rmw_microros/timing.h>
#include <std_msgs/msg/empty.h>
#include <firmware_msgs/msg/motor_command_array.h>
#include <firmware_msgs/msg/motor_motion_state_array.h>
#include <firmware_msgs/msg/motor_system_state.h>
#include <firmware_msgs/msg/motor_event.h>

#include "agent_protocol.h"
#include "motor_bridge_schedule.h"
#include "motor_rt_task.h"
#include "neck_task.h"
#include "imu_bridge.h"
#include "param_bridge.h"
#include "sensor_task.h"
#include "firmware_config.h"
#include "firmware_runtime_config.h"
#include "ros_bridge.h"
#include "ros_qos.h"
#include "micro_ros_task.h"
#include "serial_transport.h"
#include "time_utils.h"

static constexpr size_t kMotorCapacity = FIRMWARE_MAX_MOTORS;
static constexpr size_t kDiagnosticBusCount =
    firmware_msgs__msg__MotorDiagnostics__ring_drop__MAX_SIZE;
static_assert(kDiagnosticBusCount == MOTOR_CONTROL_MAX_BUSES,
    "MotorDiagnostics 总线数组必须覆盖 CAN1..4");
static constexpr uint32_t kLeaseTimeoutMs = 250U;   // <= CONTROL_LEASE_MAX_MS (300ms)
static constexpr uint32_t kCommandTimeoutMs = AGENT_COMMAND_SOFT_STOP_MS;
static constexpr uint32_t kStatusMinIntervalMs = 50U;
static constexpr size_t kEventsPerPoll = 2U;
static constexpr uint32_t kEventsTimeBudgetMs = 6U;

static uint64_t g_session_id = 0U, g_last_session_id = 0U;
static uint32_t g_publish_fail = 0U;
static uint32_t g_motion_sequence = 0U, g_status_sequence = 0U;
static uint32_t g_motion_tick = 0U;
static motor_bridge_status_sched_t g_status_sched;
static uint32_t g_lease_seq = 0U;
static uint64_t g_lease_id = 0U;
static uint32_t g_lease_epoch = 0U;

static rcl_subscription_t g_command_sub, g_stop_sub;
static rcl_publisher_t g_motion_pub, g_state_pub, g_event_pub;
static bool g_command_up = false, g_stop_up = false;
static bool g_command_added = false, g_stop_added = false;
static bool g_motion_up = false, g_state_up = false, g_event_up = false;

static char kFrameId[] = "micro_ros_node";
static char g_cmd_frame_id[32];

static firmware_msgs__msg__MotorCommandArray g_command_msg;
static firmware_msgs__msg__MotorCommandTarget g_command_targets[kMotorCapacity];
static control_command_snapshot_t g_command_snapshot;
static std_msgs__msg__Empty g_stop_msg;

static firmware_msgs__msg__MotorMotionStateArray g_motion_msg;
static firmware_msgs__msg__MotorMotionStateTarget g_motion_states[kMotorCapacity];
static motor_control_motion_state_t g_motion_snapshot[kMotorCapacity];

static firmware_msgs__msg__MotorSystemState g_state_msg;
static firmware_msgs__msg__MotorState g_motors[kMotorCapacity];
static uint32_t g_ring_drop[kDiagnosticBusCount], g_rx_lost[kDiagnosticBusCount],
    g_tx_count[kDiagnosticBusCount], g_bus_off[kDiagnosticBusCount];
static motor_control_status_t g_status_snapshot[kMotorCapacity];

static firmware_msgs__msg__MotorEvent g_event_msg;

template <typename Sequence, typename T, size_t N>
static void bind_sequence(Sequence &sequence, T (&buffer)[N]) {
  sequence.data = buffer;
  sequence.size = 0U;
  sequence.capacity = N;
}

static void bind_frame_id(std_msgs__msg__Header &header) {
  header.frame_id.data = kFrameId;
  header.frame_id.size = sizeof(kFrameId) - 1U;
  header.frame_id.capacity = sizeof(kFrameId);
}

static bool valid_motor_id(uint16_t id) {
  return id > 0U && id <= 64U;
}

static void note_publish(rcl_ret_t rc) {
  if (rc != RCL_RET_OK) ++g_publish_fail;
}

static uint64_t session_from_epoch_ns(uint64_t epoch_ns, uint64_t previous) {
  uint64_t session = epoch_ns / 1000000ULL;
  if (session == 0U) session = 1U;
  if (session <= previous) session = previous + 1U;
  return session;
}

uint64_t motor_bridge_session_id(void) { return g_session_id; }

bool motor_bridge_submit_policy_with_lease(control_policy_snapshot_t *policy) {
  return motor_rt_submit_policy_with_lease(policy, g_session_id,
      &g_lease_id, &g_lease_seq, &g_lease_epoch, kLeaseTimeoutMs);
}

size_t motor_bridge_executor_handle_count(void) { return 2U; }

bool motor_bridge_begin_session(uint64_t epoch_ns) {
  const uint64_t session = session_from_epoch_ns(epoch_ns, g_last_session_id);
  motor_control_event_t stale[16];
  for (size_t batch = 0U; batch < 8U; ++batch) {
    if (motor_rt_drain_events(stale, 16U) == 0U) break;
  }
  g_session_id = g_last_session_id = session;
  motor_rt_begin_agent_session(session);
  g_motion_sequence = g_status_sequence = g_lease_seq = 0U;
  g_lease_id = 0U;
  g_lease_epoch = 0U;
  const uint32_t now = millis();
  g_motion_tick = now - firmware_runtime_motion_report_period_ms();
  motor_bridge_status_sched_reset(
      &g_status_sched, now, firmware_runtime_status_report_period_ms());
  return true;
}

static void command_cb(const void *msgin) {
  if (msgin == nullptr || !ros_bridge_is_active()) return;
  const auto &m = *static_cast<const firmware_msgs__msg__MotorCommandArray *>(msgin);
  if (m.targets.data != g_command_targets || m.targets.capacity != kMotorCapacity ||
      m.targets.size > kMotorCapacity) return;
  const uint32_t now = millis();
  // 仅统计当前活跃会话内的拒绝帧；旧会话残留包直接丢弃。
  if (g_session_id == 0U || m.session_id != g_session_id) return;
  if (!time_clock_valid()) {
    motor_rt_note_command_rejected();
    return;
  }
  for (size_t i = 0U; i < m.targets.size; ++i) {
    const auto &t = m.targets.data[i];
    if (!valid_motor_id(t.motor_id) ||
        !isfinite(t.position) || !isfinite(t.velocity) || !isfinite(t.effort)) {
      motor_rt_note_command_rejected();
      return;
    }
    for (size_t j = 0U; j < i; ++j) {
      if (m.targets.data[j].motor_id == t.motor_id) {
        motor_rt_note_command_rejected();
        return;
      }
    }
  }
  uint32_t ttl_ms = kCommandTimeoutMs;
  if (m.targets.size > 0U) {
    static constexpr uint64_t kMaxFutureSkewNs = 50000000ULL;      // 50ms 异常超前硬拒绝
    // 提前在 10ms（远低于 CLOCK_HEALTH_MAX_JUMP_NS=20ms）触发限流重校时，避免慢漂跨过 20ms 误触发失稳撤权。
    static constexpr uint64_t kResyncSkewTriggerNs = 10000000ULL;
    if (m.lease_id == 0U || m.header.stamp.sec < 0 ||
        m.header.stamp.nanosec >= 1000000000U) {
      motor_rt_note_command_rejected();
      return;
    }
    const uint64_t cmd_epoch_ns =
        static_cast<uint64_t>(m.header.stamp.sec) * 1000000000ULL +
        static_cast<uint64_t>(m.header.stamp.nanosec);
    const uint64_t now_epoch_ns = time_epoch_now();
    // 严格拒绝零时间戳或未校时帧，防止 stamp=={0,0} 绕过时效校验并获得满额 TTL。
    if (cmd_epoch_ns == 0ULL || now_epoch_ns == 0ULL) {
      motor_rt_note_command_rejected();
      return;
    }
    uint32_t age_ms = 0U;
    if (now_epoch_ns >= cmd_epoch_ns) {
      const uint64_t diff_ns = now_epoch_ns - cmd_epoch_ns;
      if (diff_ns >= static_cast<uint64_t>(kCommandTimeoutMs) * 1000000ULL) {
        motor_rt_note_command_rejected();
        return;
      }
      age_ms = static_cast<uint32_t>(diff_ns / 1000000ULL);
    } else {
      const uint64_t ahead_ns = cmd_epoch_ns - now_epoch_ns;
      if (ahead_ns > kResyncSkewTriggerNs) {
        time_clock_request_resync();
      }
      if (ahead_ns > kMaxFutureSkewNs) {
        motor_rt_note_command_rejected();
        return;
      }
    }
    ttl_ms = kCommandTimeoutMs - age_ms;
  }
  auto &snapshot = g_command_snapshot;
  memset(&snapshot, 0, sizeof(snapshot));
  snapshot.session_id = m.session_id;
  snapshot.lease_id = m.lease_id;
  snapshot.lease_sequence = 0U;
  snapshot.lease_valid_until_tick_ms = 0U;
  snapshot.sequence = m.sequence;
  snapshot.received_tick_ms = now;
  snapshot.valid_until_tick_ms = now + ttl_ms;
  snapshot.target_count = m.targets.size;
  for (size_t i = 0U; i < m.targets.size; ++i) {
    snapshot.targets[i].motor_id = m.targets.data[i].motor_id;
    snapshot.targets[i].position = m.targets.data[i].position;
    snapshot.targets[i].velocity = m.targets.data[i].velocity;
    snapshot.targets[i].effort = m.targets.data[i].effort;
  }
  if (motor_rt_submit_command_with_lease(&snapshot, g_session_id,
      &g_lease_id, &g_lease_seq, &g_lease_epoch, kLeaseTimeoutMs,
      m.targets.size > 0U)) {
    micro_ros_note_agent_rx();
  }
}

static void stop_cb(const void *msgin) {
  (void)msgin;
  motor_rt_request_stop_all();
  neck_task_request_stop_all();
  motor_bridge_status_sched_mark_dirty(&g_status_sched);
}

static void publish_motion(uint32_t now) {
  if ((uint32_t)(now - g_motion_tick) < firmware_runtime_motion_report_period_ms()) return;
  g_motion_tick = now;
  const uint32_t capture_tick = millis();
  const size_t count = motor_rt_copy_motion_states(g_motion_snapshot, kMotorCapacity);
  auto &m = g_motion_msg;
  uint64_t epoch_ns = 0U;
  (void)time_sample_epoch(capture_tick, &epoch_ns);
  fill_epoch_stamp(&m.header.stamp, epoch_ns);
  bind_frame_id(m.header);
  m.session_id = g_session_id;
  m.tick_ms = capture_tick;
  m.seq = ++g_motion_sequence;
  m.states.size = count <= kMotorCapacity ? count : kMotorCapacity;
  for (size_t i = 0U; i < m.states.size; ++i) {
    const auto &in = g_motion_snapshot[i];
    auto &out = g_motion_states[i];
    out.motor_id = in.motor_id;
    out.position = in.position_rad;
    out.velocity = in.velocity_rad_s;
    out.effort = in.effort_nm;
    out.state_age_ms = in.state_age_ms;
    out.target_source = in.target_source;
  }
  serial_transport_send_begin_sized(1200U);
  note_publish(rcl_publish(&g_motion_pub, &m, nullptr));
  serial_transport_send_end();
}

bool motor_bridge_publish_event(const motor_control_event_t *event) {
  if (event == nullptr || g_session_id == 0U || !ros_bridge_is_active()) return false;
  if (event->type == MOTOR_CONTROL_EVENT_CONFIG_RESULT) {
    param_bridge_on_config_result(event);
  }
  uint64_t epoch_ns = 0U;
  (void)time_sample_epoch(event->tick_ms, &epoch_ns);
  fill_epoch_stamp(&g_event_msg.header.stamp, epoch_ns);
  bind_frame_id(g_event_msg.header);
  g_event_msg.tick_ms = event->tick_ms;
  g_event_msg.session_id = g_session_id;
  g_event_msg.event_type = event->type;
  g_event_msg.motor_id = event->motor_id;
  g_event_msg.bus_index = event->bus_index;
  g_event_msg.reason = event->reason;
  g_event_msg.request_id = event->request_id;
  g_event_msg.event_seq = event->seq;
  serial_transport_send_begin_sized(256U);
  const rcl_ret_t rc = rcl_publish(&g_event_pub, &g_event_msg, nullptr);
  note_publish(rc);
  serial_transport_send_end();
  return rc == RCL_RET_OK;
}

void motor_bridge_publish_motion_if_due(void) {
  if (g_session_id == 0U || !ros_bridge_is_active()) return;
  publish_motion(millis());
}

static void publish_events(void) {
  const uint32_t start_ms = millis();
  for (size_t i = 0U; i < kEventsPerPoll; ++i) {
    if (i > 0U && (uint32_t)(millis() - start_ms) >= kEventsTimeBudgetMs) {
      break;
    }
    motor_control_event_t event = {};
    if (motor_rt_drain_events(&event, 1U) == 0U) {
      break;
    }
    const uint32_t fail_before = g_publish_fail;
    motor_bridge_publish_event(&event);
    if (g_publish_fail != fail_before) {
      break;
    }
  }
}

static void fill_state(void) {
  auto &m = g_state_msg;
  const uint32_t capture_tick = millis();
  clock_health_t clock = {};
  time_clock_snapshot(&clock);
  uint64_t epoch_ns = 0U;
  m.clock_valid = clock_health_map_sample(&clock, capture_tick, capture_tick, &epoch_ns);
  fill_epoch_stamp(&m.header.stamp, epoch_ns);
  bind_frame_id(m.header);
  m.schema_version = firmware_msgs__msg__MotorSystemState__SCHEMA_VERSION;
  m.session_id = g_session_id;
  m.snapshot_tick_ms = capture_tick;
  m.clock_sync_age_ms = clock.have_sync ? capture_tick - clock.sync_tick_ms : UINT32_MAX;
  m.clock_sync_failures = clock.failures;
  m.clock_offset_ns = clock.offset_ns;

  motor_rt_link_status_t link = {};
  motor_rt_copy_link_status(&link);
  control_lease_state_t authority{};
  motor_rt_copy_control_lease(&authority);
  m.lease_id = authority.lease_id;
  m.lease_sequence = authority.sequence;
  m.lease_valid_until_tick_ms = authority.valid_until_tick_ms;
  m.lease_active = authority.active;
  m.command_sequence = link.command_sequence;
  m.stop_generation = link.stop_generation;
  m.required_policy_generation = link.required_policy_generation;
  m.lease_valid = link.lease_valid;

  const size_t count = motor_rt_copy_statuses(g_status_snapshot, kMotorCapacity);
  m.motors.size = count <= kMotorCapacity ? count : kMotorCapacity;
  for (size_t i = 0U; i < m.motors.size; ++i) {
    const auto &in = g_status_snapshot[i];
    auto &ms = g_motors[i];
    ms.motor_id = in.motor_id;
    ms.bus_index = in.bus_index;
    ms.online = in.online;
    ms.control_lifecycle = in.control_lifecycle;
    ms.lifecycle = in.lifecycle;
    ms.execution_state = in.execution_state;
    ms.policy_enabled = in.policy_enabled;
    ms.motion_enabled = in.motion_enabled;
    ms.state_age_ms = in.state_age_ms;
    ms.unified_fault_code = in.unified_fault_code;
    ms.vendor_fault_code = in.vendor_fault_code;
    ms.last_failure_reason = in.last_failure_reason;
    ms.policy_generation = in.policy_generation;
    ms.temperature = in.temperature_c;
    ms.current = in.current_a;
    ms.voltage = in.voltage_v;
    ms.drive_mode = in.drive_mode;
    ms.protection_flags = in.protection_flags;
    ms.limit_flags = in.limit_flags;
    ms.device_protect_known = in.device_protect_known;
    ms.device_protect_enabled = in.device_protect_enabled;
    ms.device_direction_known = in.device_direction_known;
    ms.device_direction = in.device_direction;
  }

  param_bridge_fill_system_state(&m);
  sensor_task_get_imu_status(&m.imu_ready, &m.imu_gyro_calibrated, m.imu_gyro_bias);

  motor_rt_diagnostics_t diagnostics = {};
  motor_rt_copy_diagnostics(&diagnostics);
  auto &d = m.diagnostics;
  d.rx_frame_count = diagnostics.kernel.rx_frame_count;
  d.unknown_frame_count = diagnostics.kernel.unknown_frame_count;
  d.decode_error_count = diagnostics.kernel.decode_error_count;
  d.snapshot_accepted = diagnostics.kernel.snapshot_accepted;
  d.snapshot_rejected = diagnostics.kernel.snapshot_rejected;
  d.config_rejected = diagnostics.kernel.config_rejected;
  d.event_dropped = diagnostics.kernel.event_dropped;
  d.tx_dropped = diagnostics.kernel.tx_dropped;
  d.p0_retry = diagnostics.kernel.p0_retry;
  d.p0_rearm = diagnostics.kernel.p0_rearm;
  d.policy_accepted = diagnostics.kernel.policy_accepted;
  d.policy_rejected = diagnostics.kernel.policy_rejected;
  d.mailbox_rejected_command = diagnostics.mailbox_rejected_command;
  d.mailbox_rejected_policy = diagnostics.mailbox_rejected_policy;
  d.heap_free = diagnostics.heap_free;
  d.publish_fail = g_publish_fail + imu_bridge_publish_fail_count();
  d.imu_publish_fail = imu_bridge_publish_fail_count();
  d.motor_rt_overrun_count = diagnostics.rt_overrun_count;
  d.ring_drop.size = d.rx_hw_lost.size = d.tx_frame_count.size =
      d.bus_off_count.size = kDiagnosticBusCount;
  for (size_t i = 0U; i < kDiagnosticBusCount; ++i) {
    g_ring_drop[i] = diagnostics.ring_drop[i];
    g_rx_lost[i] = diagnostics.rx_hw_lost[i];
    g_tx_count[i] = diagnostics.tx_frame_count[i];
    g_bus_off[i] = diagnostics.bus_off_count[i];
  }
  d.can4_stage = static_cast<uint8_t>(diagnostics.can4.stage);
  d.can4_trec = diagnostics.can4.trec;
  d.can4_spi_errors = diagnostics.can4.spi_errors;
  d.can4_crc_errors = diagnostics.can4.crc_errors;
  d.can4_reinit_attempts = diagnostics.can4.reinit_attempts;
  d.can4_power_cycles = diagnostics.can4.power_cycles;
  d.can4_tx_stalls = diagnostics.can4.tx_stalls;
  d.can4_tx_flushes = diagnostics.can4.tx_flushes;
}

static void fingerprint_add(uint32_t &hash, uint64_t value) {
  for (size_t byte = 0U; byte < sizeof(value); ++byte) {
    hash = (hash ^ (uint8_t)value) * 16777619U;
    value >>= 8U;
  }
}

static uint32_t status_fingerprint(void) {
  const auto &m = g_state_msg;
  uint32_t hash = 2166136261U;
  fingerprint_add(hash, m.info_revision);
  fingerprint_add(hash, m.stop_generation);
  fingerprint_add(hash, m.required_policy_generation);
  fingerprint_add(hash, m.lease_valid);
  fingerprint_add(hash, m.lease_active);
  fingerprint_add(hash, m.clock_valid);
  fingerprint_add(hash, m.last_error);
  fingerprint_add(hash, m.last_error_motor);
  fingerprint_add(hash, m.imu_ready);
  fingerprint_add(hash, m.imu_gyro_calibrated);
  fingerprint_add(hash, m.motors.size);
  for (size_t i = 0U; i < m.motors.size; ++i) {
    const auto &cs = m.motors.data[i];
    fingerprint_add(hash, cs.motor_id);
    fingerprint_add(hash, cs.control_lifecycle);
    fingerprint_add(hash, cs.execution_state);
    fingerprint_add(hash, cs.online);
    fingerprint_add(hash, cs.policy_enabled);
    fingerprint_add(hash, cs.motion_enabled);
    fingerprint_add(hash, cs.policy_generation);
    fingerprint_add(hash, cs.unified_fault_code);
    fingerprint_add(hash, cs.vendor_fault_code);
  }
  return hash;
}

bool motor_bridge_create(rcl_node_t *node, rclc_executor_t *executor) {
  if (node == nullptr || executor == nullptr) return false;
  g_command_msg.header.frame_id.data = g_cmd_frame_id;
  g_command_msg.header.frame_id.size = 0U;
  g_command_msg.header.frame_id.capacity = sizeof(g_cmd_frame_id);
  bind_sequence(g_command_msg.targets, g_command_targets);
  bind_sequence(g_motion_msg.states, g_motion_states);
  bind_sequence(g_state_msg.motors, g_motors);
  bind_sequence(g_state_msg.diagnostics.ring_drop, g_ring_drop);
  bind_sequence(g_state_msg.diagnostics.rx_hw_lost, g_rx_lost);
  bind_sequence(g_state_msg.diagnostics.tx_frame_count, g_tx_count);
  bind_sequence(g_state_msg.diagnostics.bus_off_count, g_bus_off);

  rcl_subscription_options_t sub_opts = rcl_subscription_get_default_options();
  sub_opts.qos = qos_stream();
  if (rcl_subscription_init(&g_command_sub, node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(firmware_msgs, msg, MotorCommandArray),
      "/motor/command", &sub_opts) != RCL_RET_OK) {
    motor_bridge_destroy(node, executor); return false;
  }
  g_command_up = true;

  sub_opts.qos = qos_reliable(4);
  if (rcl_subscription_init(&g_stop_sub, node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Empty),
      "/control/stop", &sub_opts) != RCL_RET_OK) {
    motor_bridge_destroy(node, executor); return false;
  }
  g_stop_up = true;

  rcl_publisher_options_t pub_opts = rcl_publisher_get_default_options();
  pub_opts.qos = qos_stream();
  if (rcl_publisher_init(&g_motion_pub, node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(firmware_msgs, msg, MotorMotionStateArray),
      "/motor/motion", &pub_opts) != RCL_RET_OK) {
    motor_bridge_destroy(node, executor); return false;
  }
  g_motion_up = true;

  pub_opts.qos = qos_stream();
  if (rcl_publisher_init(&g_state_pub, node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(firmware_msgs, msg, MotorSystemState),
      "/motor/state", &pub_opts) != RCL_RET_OK) {
    motor_bridge_destroy(node, executor); return false;
  }
  g_state_up = true;

  pub_opts.qos = qos_reliable(8);
  if (rcl_publisher_init(&g_event_pub, node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(firmware_msgs, msg, MotorEvent),
      "/motor/events", &pub_opts) != RCL_RET_OK) {
    motor_bridge_destroy(node, executor); return false;
  }
  g_event_up = true;
  (void)rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&g_event_pub), 10);

  if (rclc_executor_add_subscription(executor, &g_command_sub, &g_command_msg,
      command_cb, ON_NEW_DATA) != RCL_RET_OK) {
    motor_bridge_destroy(node, executor); return false;
  }
  g_command_added = true;
  if (rclc_executor_add_subscription(executor, &g_stop_sub, &g_stop_msg,
      stop_cb, ON_NEW_DATA) != RCL_RET_OK) {
    motor_bridge_destroy(node, executor); return false;
  }
  g_stop_added = true;
  return true;
}

void motor_bridge_destroy(rcl_node_t *node, rclc_executor_t *executor) {
  g_session_id = 0U;
  g_lease_id = 0U;
  g_lease_epoch = 0U;
  g_lease_seq = 0U;
  if (executor != nullptr) {
    if (g_command_added) (void)rclc_executor_remove_subscription(executor, &g_command_sub);
    if (g_stop_added) (void)rclc_executor_remove_subscription(executor, &g_stop_sub);
  }
  g_command_added = g_stop_added = false;
  if (g_command_up) (void)rcl_subscription_fini(&g_command_sub, node);
  if (g_stop_up) (void)rcl_subscription_fini(&g_stop_sub, node);
  g_command_up = g_stop_up = false;
  if (g_motion_up) (void)rcl_publisher_fini(&g_motion_pub, node);
  if (g_state_up) (void)rcl_publisher_fini(&g_state_pub, node);
  if (g_event_up) (void)rcl_publisher_fini(&g_event_pub, node);
  g_motion_up = g_state_up = g_event_up = false;
}

void motor_bridge_poll(void) {
  if (g_session_id == 0U || !ros_bridge_is_active()) return;
  const uint32_t now = millis();
  publish_motion(now);
  publish_events();
  param_bridge_poll();
  publish_motion(millis());
  const uint32_t status_period_ms = firmware_runtime_status_report_period_ms();
  if (!motor_bridge_status_sched_should_sample(
          &g_status_sched, now, status_period_ms, kStatusMinIntervalMs)) {
    return;
  }
  fill_state();
  const uint32_t fingerprint = status_fingerprint();
  if (!motor_bridge_status_sched_should_publish(
          &g_status_sched, now, status_period_ms, fingerprint)) {
    return;
  }
  g_state_msg.sequence = ++g_status_sequence;
  serial_transport_send_begin_sized(3200U);
  const rcl_ret_t rc = rcl_publish(&g_state_pub, &g_state_msg, nullptr);
  serial_transport_send_end();
  note_publish(rc);
  motor_bridge_status_sched_on_published(
      &g_status_sched, now, fingerprint, rc == RCL_RET_OK);
}

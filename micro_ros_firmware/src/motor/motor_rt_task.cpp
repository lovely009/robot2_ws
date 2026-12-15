// 电机实时任务：1ms 服务、配置周期的控制边界。运行期不动态分配，
// 不等待 ROS/Agent/设备响应/W25Q64；RX/TX/配置均有每周期配额。

#include "fatal_error.h"
#include "fault_record.h"
#include "motor_rt_task.h"

#include <Arduino.h>
#include <STM32FreeRTOS.h>

#include <atomic>
#include <cstring>

#include "agent_control_gate.h"
#include "dfu_boot.h"
#include "time_utils.h"
#include "can4_spi.h"
#include "can_bsp.h"
#include "mcp2518fd.h"
#include "fdcan.h"
#include "micro_ros_task.h"
#include "motor_config_contract.hpp"
#include "motor_control_profile.h"
#include "motor_protocol_adapter.h"
#include "motor_tx_router.h"
#include "neck_task.h"
#include "firmware_config.h"
#include "firmware_runtime_config.h"
#include "storage_boot.h"

// 各库电机容量须一致；RX ring 深度不是电机容量，不纳入此约束。
static_assert(MOTOR_CONTROL_MAX_MOTORS == CONTROL_COMMAND_MAILBOX_MAX_TARGETS,
    "命令快照容量必须与注册表容量一致");
static_assert(MOTOR_CONTROL_MAX_MOTORS == CAN_TX_P1_SLOTS,
    "P1 调度槽数必须与注册表容量一致");
static_assert(MOTOR_CONTROL_MAX_MOTORS == MOTOR_CONTROL_MAX_SNAPSHOT_TARGETS,
    "内核快照目标容量必须与注册表容量一致");
static_assert(MOTOR_CONTROL_MAX_MOTORS == CONTROL_POLICY_MAILBOX_MAX_TARGETS,
    "策略容量必须与注册表容量一致");

// 栈 1024 字（4KB）；1ms 节拍的栈用量与 WCET 需台架验证。
static const uint32_t kMotorRtTaskStack = 1024U;
static const UBaseType_t kMotorRtTaskPrio = 3U;
static const TickType_t kServicePeriodTicks = pdMS_TO_TICKS(1U);
static_assert(pdMS_TO_TICKS(1U) > 0U, "1kHz 控制需要至少 1kHz 的 RTOS tick");
// 默认 2ms/500Hz、可配至 1ms/1kHz：快照插值与保持每台每边界一条命令。
// P1 槽 latest-wins；CERB 出队后聚合为每帧最多 6 轴的 0x210。
// 按总线动态 0x080 SYNC（全控且新鲜 0Hz / 部分或超龄兜底 50Hz / 空闲按 max(50Hz, 上行)）与默认 200Hz ROS 运动反馈 / 10Hz 状态上报独立；总线负载和 WCET/jitter 需无负载台架验证。

// 每周期配额，需按台架数据验证。
static const uint32_t kRxDrainBudgetPerBus = 16U;   // 每 1ms 每总线最多解码帧数
static const uint32_t kRxPopBatch = 8U;             // 单次批量弹出（栈上界）
// 两次服务拍至少搬完注册容量内的控制帧，并给 P0/P2/SYNC 留余量。
static const uint32_t kTxCollectBudget =
    MOTOR_TX_ROUTER_LOGICAL_CAPACITY; // 每 1ms 最多取走内核待发帧数
static const uint32_t kConfigDrainPerBoundary = 4U; // 每个控制边界最多转发配置数
static const motor_control_stored_params_t *g_stored_params;
static size_t g_stored_count;
static uint32_t g_stored_revision = 0U;

// SYNC 心跳维持 CERB 状态上报；VAXOR 自推周期由设备配置决定。

// 不透明内核单例（布局在 motor_control 库内私有；本任务只持指针）。
static motor_control_context_t *const g_motor_control =
    motor_control_instance();
static control_mailbox_t g_control_mailbox;
static agent_control_gate_t g_agent_gate;
static agent_gate_actions_t g_gate_actions;
static bool g_clock_requested = false;

// boot 存储参数（start 时从 storage 任务快照；控制边界套用到内核）。
static StackType_t g_motor_rt_task_stack[kMotorRtTaskStack]
    __attribute__((section(".dtcm_noinit"), aligned(8)));
static StaticTask_t g_motor_rt_task_tcb;
static TaskHandle_t g_task_handle = nullptr;
static bool g_task_started = false;
static std::atomic<uint32_t> g_rt_overrun_count{0U};
static std::atomic<uint32_t> g_bridge_rejected_command{0U};
static std::atomic<bool> g_supervisor_stop_latched{false};

// 轻量 DWT 1kHz 实时环诊断（32B，位于 .dtcm_noinit，供 SWD/GDB 在运行期直读；不改 ROS 消息）。
struct motor_rt_dwt_diag_t {
  uint32_t magic;
  uint32_t samples;
  uint32_t last_exec_cycles;
  uint32_t max_exec_cycles;
  uint32_t last_exec_us;
  uint32_t max_exec_us;
  uint32_t last_period_us;
  uint32_t max_jitter_us;
};
static_assert(sizeof(motor_rt_dwt_diag_t) == 32U,
    "motor_rt_dwt_diag_t must remain 32 bytes");
static volatile motor_rt_dwt_diag_t g_motor_rt_dwt_diag
    __attribute__((section(".dtcm_noinit"), aligned(8)));
static constexpr uint32_t kMotorRtDwtDiagMagic = 0x4D525431U; // "MRT1"
static constexpr uint32_t kDwtCyclesPerUs = DM_MC_EXPECTED_SYSCLK_HZ / 1000000U;

// motor_rt 的任务通知槽由 CAN4 RX 独占。EOT 或硬件超时在 IRQ 中给一次通知。
bool can4_spi_wait_dma(uint32_t timeout_ms) {
  return ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms)) > 0U;
}

void can4_spi_wake_from_isr(void) {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(g_task_handle, &woken);
  portYIELD_FROM_ISR(woken);
}

void can4_init_delay_ms(uint32_t ms) {
  if (ms == 0U) return;
  const TickType_t ticks = pdMS_TO_TICKS(ms);
  vTaskDelay(ticks > 0U ? ticks : 1U);
}

static motor_tx_router_t g_tx_router;

// ---------------------------------------------------------------------------
// mailbox 写入口（外部任务上下文；短临界区保护 mailbox）
// ---------------------------------------------------------------------------

bool motor_rt_submit_control_lease(uint64_t session_id, uint64_t lease_id,
    uint32_t sequence, uint32_t deadline, bool active) {
  taskENTER_CRITICAL();
  const bool ok = agent_gate_submit_lease(&g_agent_gate, session_id,
      lease_id, sequence, deadline, active, millis());
  taskEXIT_CRITICAL();
  return ok;
}
void motor_rt_copy_control_lease(control_lease_state_t *out) {
  if (!out) return;
  agent_gate_status_t st = {};
  taskENTER_CRITICAL();
  agent_gate_copy_status(&g_agent_gate, millis(), &st);
  taskEXIT_CRITICAL();
  *out = st.authority;
}

bool motor_rt_submit_command_with_lease(control_command_snapshot_t *snapshot,
    uint64_t session_id, uint64_t *lease_id_io, uint32_t *lease_seq_io,
    uint32_t *lease_epoch_io, uint32_t lease_timeout_ms,
    bool require_matching_lease) {
  if (g_supervisor_stop_latched.load(std::memory_order_acquire) ||
      dfu_boot_is_reboot_pending()) {
    return false;
  }
  taskENTER_CRITICAL();
  const bool ok = agent_gate_submit_command_with_lease(&g_agent_gate,
      &g_control_mailbox, snapshot, session_id, lease_id_io, lease_seq_io,
      lease_epoch_io, lease_timeout_ms, require_matching_lease, millis());
  taskEXIT_CRITICAL();
  return ok;
}

bool motor_rt_submit_policy_with_lease(control_policy_snapshot_t *snapshot,
    uint64_t session_id, uint64_t *lease_id_io, uint32_t *lease_seq_io,
    uint32_t *lease_epoch_io, uint32_t lease_timeout_ms) {
  if (g_supervisor_stop_latched.load(std::memory_order_acquire) ||
      dfu_boot_is_reboot_pending()) {
    return false;
  }
  taskENTER_CRITICAL();
  const bool ok = agent_gate_submit_policy_with_lease(&g_agent_gate,
      &g_control_mailbox, snapshot, session_id, lease_id_io, lease_seq_io,
      lease_epoch_io, lease_timeout_ms, millis());
  taskEXIT_CRITICAL();
  return ok;
}

// mailbox 无内部锁，配置读写须共用临界区；校验与门禁由 mailbox/内核负责。
bool motor_rt_submit_config(
    const control_mailbox_config_request_t *request) {
  if (!request || (request->kind != CONTROL_MAILBOX_CONFIG_REFRESH_PARAMS &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_POSITION_LIMITS &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_VELOCITY_LIMIT &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_TORQUE_LIMIT &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_SAFETY_PROTECT &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_ZERO &&
      request->kind != CONTROL_MAILBOX_CONFIG_CLEAR_FAULT &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_DIRECTION &&
      request->kind != CONTROL_MAILBOX_CONFIG_SAVE_DEVICE_FLASH &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_T_MAX &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_NODE_ID &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_KP_MAX &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_KD_MAX &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_P_MAX &&
      request->kind != CONTROL_MAILBOX_CONFIG_SET_V_MAX)) return false;
  taskENTER_CRITICAL();
  const bool ok = control_mailbox_submit_config(&g_control_mailbox, request);
  taskEXIT_CRITICAL();
  return ok;
}

void motor_rt_set_agent_connected(bool connected) {
  taskENTER_CRITICAL();
  agent_gate_set_connected(&g_agent_gate, &g_control_mailbox, connected);
  taskEXIT_CRITICAL();
}

void motor_rt_begin_agent_session(uint64_t session_id) {
  taskENTER_CRITICAL();
  agent_gate_begin_session(&g_agent_gate, &g_control_mailbox, session_id);
  taskEXIT_CRITICAL();
}

void motor_rt_request_disable(uint64_t motor_mask) {
  taskENTER_CRITICAL();
  agent_gate_request_disable(&g_agent_gate, motor_mask);
  taskEXIT_CRITICAL();
}

void motor_rt_request_stop_all(void) {
  taskENTER_CRITICAL();
  agent_gate_request_stop(&g_agent_gate);
  taskEXIT_CRITICAL();
}

void motor_rt_set_clock_valid(bool valid) {
  taskENTER_CRITICAL();
  g_clock_requested = valid;
  agent_gate_set_clock_valid(&g_agent_gate, valid);
  taskEXIT_CRITICAL();
}

void motor_rt_note_command_rejected(void) {
  g_bridge_rejected_command.fetch_add(1U, std::memory_order_relaxed);
}

void motor_rt_copy_link_status(motor_rt_link_status_t *out) {
  if (out == nullptr) return;
  agent_gate_status_t st = {};
  taskENTER_CRITICAL();
  agent_gate_copy_status(&g_agent_gate, millis(), &st);
  taskEXIT_CRITICAL();
  out->command_sequence = st.command_sequence;
  out->stop_generation = st.stop_generation;
  out->required_policy_generation = st.required_policy_generation;
  out->lease_valid = st.lease_valid;
  out->authorized = st.authorized;
}

// ---------------------------------------------------------------------------
// 只读状态副本（内核唯一写者是本任务；读侧临界区在单核上即可保证一致）
// ---------------------------------------------------------------------------

size_t motor_rt_copy_motion_states(motor_control_motion_state_t *out,
    size_t capacity) {
  if (out == nullptr || capacity == 0U) {
    return 0U;
  }
  taskENTER_CRITICAL();
  const uint32_t now_ms = millis();
  const size_t count =
      motor_control_copy_motion_states(g_motor_control, out, capacity, now_ms);
  taskEXIT_CRITICAL();
  return count;
}

size_t motor_rt_copy_statuses(motor_control_status_t *out, size_t capacity) {
  if (out == nullptr || capacity == 0U) {
    return 0U;
  }
  taskENTER_CRITICAL();
  const uint32_t now_ms = millis();
  const size_t count =
      motor_control_copy_statuses(g_motor_control, out, capacity, now_ms);
  taskEXIT_CRITICAL();
  return count;
}

size_t motor_rt_copy_param_views(motor_control_param_view_t *out,
    size_t capacity) {
  if (out == nullptr || capacity == 0U) {
    return 0U;
  }
  taskENTER_CRITICAL();
  const size_t count =
      motor_control_copy_param_views(g_motor_control, out, capacity);
  taskEXIT_CRITICAL();
  return count;
}

uint32_t motor_rt_param_revision(void) {
  return motor_control_param_revision(g_motor_control);
}

bool motor_rt_any_motor_enabled(void) {
  if (g_motor_control == nullptr) {
    return false;
  }
  taskENTER_CRITICAL();
  const bool enabled = motor_control_any_policy_enabled(g_motor_control);
  taskEXIT_CRITICAL();
  return enabled;
}

void motor_rt_clear_record_dirty(void) {
  taskENTER_CRITICAL();
  motor_control_clear_record_dirty(g_motor_control);
  taskEXIT_CRITICAL();
}

void motor_rt_clear_record_dirty_matching(
    const motor_control_param_view_t *views, size_t count) {
  taskENTER_CRITICAL();
  motor_control_clear_record_dirty_matching(g_motor_control, views, count);
  taskEXIT_CRITICAL();
}

void motor_rt_clear_record_dirty_matching_stored(
    const motor_control_stored_params_t *records, size_t count) {
  taskENTER_CRITICAL();
  motor_control_clear_record_dirty_matching_stored(g_motor_control, records, count);
  taskEXIT_CRITICAL();
}

// ---------------------------------------------------------------------------
// 内核事件环与拓扑副本
// ---------------------------------------------------------------------------
//
// 内核事件环由本任务生产、ROS 桥消费，两侧共用临界区；
// 满时丢弃最旧事件，计入 ctx.event_dropped_count。

size_t motor_rt_drain_events(motor_control_event_t *out, size_t capacity) {
  if (out == nullptr || capacity == 0U) {
    return 0U;
  }
  taskENTER_CRITICAL();
  const size_t count =
      motor_control_drain_events(g_motor_control, out, capacity);
  taskEXIT_CRITICAL();
  return count;
}

void motor_rt_watch_config_result(uint32_t request_id) {
  taskENTER_CRITICAL();
  motor_control_watch_config_result(g_motor_control, request_id);
  taskEXIT_CRITICAL();
}

bool motor_rt_peek_config_result(uint32_t request_id,
    uint16_t *reason_out, uint16_t *motor_id_out) {
  taskENTER_CRITICAL();
  const bool hit = motor_control_peek_config_result(
      g_motor_control, request_id, reason_out, motor_id_out);
  taskEXIT_CRITICAL();
  return hit;
}

void motor_rt_copy_diagnostics(motor_rt_diagnostics_t *out) {
  if (out == nullptr) {
    return;
  }
  taskENTER_CRITICAL();
  motor_control_copy_diagnostics(g_motor_control, &out->kernel);
  // 拒绝计数包含外层授权/会话/桥接时效拒绝与内层非法载荷，均未进入内核。
  out->mailbox_rejected_command = g_control_mailbox.command_rejected_count +
      g_control_mailbox.command.invalid_snapshot_count +
      g_bridge_rejected_command.load(std::memory_order_relaxed);
  out->mailbox_rejected_policy = g_control_mailbox.policy_rejected_count +
      g_control_mailbox.policy.invalid_policy_count;
  // CAN4 多字段诊断快照与每总线计数纳入同一临界区，防止高优先级 motor_rt 抢占撕裂。
  static_assert(MOTOR_CONTROL_MAX_BUSES == CAN_RX_BUS_COUNT,
      "总线数契约：内核与 fdcan 必须一致");
  for (uint8_t bus = 0U; bus < MOTOR_CONTROL_MAX_BUSES; ++bus) {
    can_rx_ring_t *ring = can_bsp_rx_ring(bus);
    out->ring_drop[bus] = ring != nullptr ? can_rx_ring_overflow_count(ring) : 0U;
    out->rx_hw_lost[bus] = can_bsp_rx_hw_lost(bus);
    out->tx_frame_count[bus] = can_bsp_tx_frame_count(bus);
    out->bus_off_count[bus] = can_bsp_bus_off_count(bus);
  }
  mcp2518fd_copy_diag(&out->can4);
  taskEXIT_CRITICAL();
  out->heap_free = (uint32_t)xPortGetFreeHeapSize();
  out->rt_overrun_count = g_rt_overrun_count.load(std::memory_order_relaxed);
}

size_t motor_rt_copy_topology(motor_rt_topology_entry_t *out, size_t capacity) {
  if (out == nullptr || capacity == 0U) {
    return 0U;
  }
  const size_t clamped_capacity = capacity < MOTOR_CONTROL_MAX_MOTORS
      ? capacity : MOTOR_CONTROL_MAX_MOTORS;
  // 临界区内仅拷贝 POD 拓扑与原始身份字节，协议映射与字符串格式化全部在临界区外完成。
  motor_control_topology_entry_t topo_in[MOTOR_CONTROL_MAX_MOTORS];
  motor_control_identity_diag_snapshot_t diag_in[MOTOR_CONTROL_MAX_MOTORS];
  taskENTER_CRITICAL();
  const size_t kernel_count = motor_control_copy_topology_with_diag(
      g_motor_control, topo_in, diag_in, clamped_capacity);
  taskEXIT_CRITICAL();
  for (size_t i = 0; i < kernel_count; ++i) {
    const motor_control_topology_entry_t *in = &topo_in[i];
    motor_rt_topology_entry_t *topo = &out[i];
    topo->motor_id = in->motor_id;
    topo->bus_index = in->bus_index;
    topo->protocol = in->protocol != nullptr ? in->protocol->protocol_id : 0xFFU;
    topo->model_name[0] = '\0';
    if (in->model_name != nullptr) {
      strncpy(topo->model_name, in->model_name,
          sizeof(topo->model_name) - 1U);
      topo->model_name[sizeof(topo->model_name) - 1U] = '\0';
    } else {
      (void)motor_control_format_identity_diag_snapshot(
          &diag_in[i], topo->model_name, sizeof(topo->model_name));
    }
    topo->capability_flags = in->capability_flags;
    topo->online = in->online;
    topo->conflict = in->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT;
    topo->lifecycle = (uint8_t)in->lifecycle;
  }
  return kernel_count;
}

// ---------------------------------------------------------------------------
// 任务主体
// ---------------------------------------------------------------------------

// 1ms 服务之一：每路 RX ring 有界弹出 → 内核原始帧输入。
// can_rx_frame_t 与 motor_protocol_raw_frame_t 字段一一对应（fdcan 层与
// 协议层各自独立定义，任务层显式拷贝，不假设布局一致）。
static void drain_rx_rings(void) {
  static can_rx_frame_t batch[kRxPopBatch]; // 静态而非栈上：固定容量、可审计
  for (uint8_t bus = 0U; bus < CAN_RX_BUS_COUNT; ++bus) {
    can_rx_ring_t *ring = can_bsp_rx_ring(bus);
    if (ring == nullptr) {
      continue;
    }
    uint32_t drained = 0U;
    while (drained < kRxDrainBudgetPerBus) {
      const uint32_t popped =
          can_rx_ring_pop(ring, batch, kRxPopBatch);
      if (popped == 0U) {
        break;
      }
      for (uint32_t i = 0; i < popped; ++i) {
        motor_protocol_raw_frame_t frame = {0};
        frame.bus_index = batch[i].bus_index;
        frame.can_id = batch[i].can_id;
        frame.is_extended = batch[i].is_extended;
        frame.is_fd = batch[i].is_fd;
        frame.is_brs = batch[i].is_brs;
        frame.dlc = batch[i].dlc;
        frame.rx_tick_ms = batch[i].rx_tick_ms;
        memcpy(frame.data, batch[i].data, MOTOR_PROTOCOL_MAX_FRAME_BYTES);
        motor_control_on_raw_frame(g_motor_control, &frame);
      }
      drained += popped;
    }
  }
}

// CERB 总线按状态动态发 0x080 SYNC：全控且反馈新鲜（≤20ms）停发，部分使能/超龄兜底 50Hz，
// 空闲总线按 max(50Hz, motion_report_hz)；与 ROS 上行遥测解耦；VAXOR 无 SYNC。此心跳不得用于触发控制。
static void sustain_discovery_sync(uint32_t now_ms) {
  static uint32_t last_sync_ms[CAN_TX_BUS_COUNT] = {0U};
  static bool sync_active[CAN_TX_BUS_COUNT] = {false};
  for (uint8_t bus = 0U; bus < CAN_TX_BUS_COUNT; ++bus) {
    if (!can_bsp_bus_ready(bus)) {
      sync_active[bus] = false;
      continue;
    }
    const motor_control_bus_sync_mode_t mode =
        motor_control_bus_sync_mode(g_motor_control, bus, now_ms);
    if (mode == MOTOR_CONTROL_BUS_SYNC_NONE) {
      sync_active[bus] = false;
      continue;
    }
    const uint32_t period_ms = mode == MOTOR_CONTROL_BUS_SYNC_PARTIAL
        ? FIRMWARE_MOTOR_SYNC_PERIOD_MS
        : firmware_runtime_motor_sync_period_ms();
    if (!sync_active[bus] ||
        (uint32_t)(now_ms - last_sync_ms[bus]) >= period_ms) {
      last_sync_ms[bus] = now_ms;
      sync_active[bus] = true;
      (void)motor_control_probe_discovery(g_motor_control, bus);
    }
  }
}

// 1ms 服务之二：内核待发队列 → 每总线调度器（P0 FIFO / P1 latest-wins 槽 /
// P2 FIFO）。tx_slot = 内核表项索引（表项只增不减故稳定，同总线电机槽互异）；
// motor_protocol_tx_frame_t 与 can_tx_frame_t 显式逐字段拷贝（不假设布局一致）。
static void route_kernel_tx(void) {
  // Apply the kernel's stop barrier before moving fresh frames. This removes
  // unsent enables and motion at both queue stages, including P0 enables.
  const uint64_t cancelled = motor_control_take_tx_cancellations(g_motor_control);
  const uint64_t zero_cancelled = motor_control_take_zero_tx_cancellations(g_motor_control);
  for (uint8_t bus = 0U; bus < CAN_TX_BUS_COUNT; ++bus) {
    can_tx_scheduler_cancel_slots(can_bsp_tx_scheduler(bus), cancelled);
    can_tx_scheduler_cancel_timed_p2(can_bsp_tx_scheduler(bus), zero_cancelled);
  }
  static motor_protocol_tx_frame_t batch[kTxCollectBudget]; // 静态：固定容量
  const size_t count =
      motor_control_collect_tx(g_motor_control, batch, kTxCollectBudget);
  for (size_t i = 0; i < count; ++i) {
    can_tx_scheduler_t *sched = can_bsp_tx_scheduler(batch[i].bus_index);
    if (sched == nullptr) {
      continue;
    }
    const size_t bytes = batch[i].size <= CAN_TX_FRAME_BYTES
                             ? batch[i].size
                             : CAN_TX_FRAME_BYTES; // 拷贝上界防御
    can_tx_frame_t frame;
    frame.can_id = batch[i].can_id;
    frame.tx_slot = batch[i].tx_slot;
    frame.is_extended = batch[i].is_extended;
    frame.is_fd = batch[i].is_fd;
    frame.is_brs = batch[i].is_brs;
    frame.size = (uint8_t)bytes;
    frame.node = batch[i].node;
    frame.aggregate_only = batch[i].aggregate_only;
    frame.valid_until_tick_ms = batch[i].valid_until_tick_ms;
    memcpy(frame.data, batch[i].data, bytes);
    switch (batch[i].tx_class) {
    case MOTOR_PROTOCOL_TX_CLASS_P0:
      // 调度器 FIFO 满时回告内核重入队，由 p0_pending 逐拍补发；
      // 安全帧不允许在搬运链路中静默丢弃。
      if (!can_tx_scheduler_submit_p0(sched, &frame)) {
        (void)motor_control_requeue_p0(g_motor_control, &batch[i]);
      }
      break;
    case MOTOR_PROTOCOL_TX_CLASS_P1:
      (void)can_tx_scheduler_submit_p1(sched, batch[i].tx_slot, &frame);
      break;
    case MOTOR_PROTOCOL_TX_CLASS_P2:
    default:
      (void)can_tx_scheduler_submit_p2(sched, &frame);
      break;
    }
  }
}

static bool submit_routed_tx(void *context, uint8_t bus_index,
    const can_tx_frame_t *frame) {
  (void)context;
  return can_bsp_submit_tx(bus_index, frame);
}

// 1ms 服务之三：每总线只调用一次路由器；HAL 提交仍由本任务独占。
static void pump_tx_schedulers(void) {
  for (uint8_t bus = 0U; bus < CAN_TX_BUS_COUNT; ++bus) {
    can_tx_scheduler_t *scheduler = can_bsp_tx_scheduler(bus);
    if (scheduler == nullptr) {
      continue;
    }
    // P0 积压可能令 P1 跨过原始截止；物理出队前取消失效槽，不能停机后补发旧目标。
    const uint32_t now_ms = millis();
    can_tx_scheduler_expire_p2(scheduler, now_ms);
    for (uint16_t slot = 0; slot < CAN_TX_P1_SLOTS; ++slot) {
      if (scheduler->p1.dirty[slot] &&
          !motor_control_target_valid(g_motor_control, slot, now_ms)) {
        scheduler->p1.dirty[slot] = false;
      }
    }
    const uint32_t physical_budget =
        bus == FIRMWARE_CAN4_INDEX ? MCP2518FD_TX_SLOTS : MOTOR_TX_ROUTER_PHYSICAL_BUDGET;
    (void)motor_tx_router_pump_budget(&g_tx_router, scheduler, bus,
        physical_budget, submit_routed_tx, nullptr);
  }
}

// 控制边界：会话/授权边沿 → 内核；完整快照 → apply；配置 FIFO 有界转发。
//
// mailbox 类型与内核类型刻意互不依赖（同形镜像）；以下转换是任务层的
// 缝合职责，逐字段拷贝，不假设两侧布局一致。

// 两侧枚举类型独立；motor_config_contract.hpp 锁住完整数值映射。
static void convert_config(const control_mailbox_config_request_t *in,
    motor_protocol_config_request_t *out) {
  out->request_id = in->request_id;
  out->motor_id = in->motor_id;
  // kind 数值契约一致（1..6、8..14；7 是内核专用 READ_IDENTITY 不经
  // mailbox，上方 static_assert 编译期锁），两侧枚举类型独立故显式转换。
  out->kind = (motor_protocol_config_kind_t)in->kind;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_POSITION_LIMITS) {
    out->position_limits.min_position_rad = in->value.position_limits.min_position_rad;
    out->position_limits.max_position_rad = in->value.position_limits.max_position_rad;
  }
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_VELOCITY_LIMIT) out->max_velocity_rad_s = in->value.max_velocity_rad_s;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_TORQUE_LIMIT) out->max_torque_nm = in->value.max_torque_nm;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_SAFETY_PROTECT) out->safety_protect_raw = in->value.safety_protect_raw;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_DIRECTION) out->direction_raw = in->value.direction_raw;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SAVE_DEVICE_FLASH) out->save_slots = in->value.save_slots;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_T_MAX) out->t_max_raw = in->value.t_max_raw;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_NODE_ID) out->new_node_id = in->value.new_node_id;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_KP_MAX) out->kp_max_raw = in->value.kp_max_raw;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_KD_MAX) out->kd_max_raw = in->value.kd_max_raw;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_P_MAX) out->p_max_raw = in->value.p_max_raw;
  if (in->kind == CONTROL_MAILBOX_CONFIG_SET_V_MAX) out->v_max_raw = in->value.v_max_raw;
}

static const motor_protocol_model_profile_t *find_profile_by_name(
    const char *name) {
  const size_t count = motor_control_profile_count();
  for (size_t i = 0U; i < count; ++i) {
    const motor_protocol_model_profile_t *profile = motor_control_profile_at(i);
    if (profile != nullptr && profile->model_name != nullptr &&
        strcmp(profile->model_name, name) == 0) {
      return profile;
    }
  }
  return nullptr;
}

static void bind_fallback_stored_models(uint32_t now_ms) {
  if (g_stored_params == nullptr || g_stored_count == 0U ||
      !motor_control_has_unresolved_identity(g_motor_control)) {
    return;
  }
  for (size_t i = 0U; i < g_stored_count; ++i) {
    const auto &rec = g_stored_params[i];
    if (rec.model_name[0] == '\0' ||
        !motor_control_is_identity_unresolved(g_motor_control, rec.motor_id)) {
      continue;
    }
    const motor_protocol_model_profile_t *profile =
        find_profile_by_name(rec.model_name);
    if (profile == nullptr) {
      continue;
    }
    (void)motor_control_bind_profile_ptr(
        g_motor_control, rec.motor_id, profile, now_ms);
  }
}

static void control_boundary(uint32_t now_ms) {
  const bool clock_valid = time_clock_valid();
  taskENTER_CRITICAL();
  agent_gate_pop_step_actions(&g_agent_gate, &g_control_mailbox, now_ms,
      clock_valid && g_clock_requested, &g_gate_actions);
  taskEXIT_CRITICAL();
  agent_gate_feedback_t fb = {0};
  (void)agent_gate_execute_actions(&g_gate_actions, g_motor_control, now_ms, &fb);
  if (fb.update_kernel_auth || fb.update_applied_gen || fb.clear_auth_on_fail) {
    taskENTER_CRITICAL();
    agent_gate_commit_feedback(&g_agent_gate, &fb);
    taskEXIT_CRITICAL();
  }
  // 快照通道的边界保持重发与线性插帧，每边界每台恰好产生一帧 P1。
  motor_control_hold_step(g_motor_control, now_ms);

  // 配置 FIFO 有界转发（每边界至多 kConfigDrainPerBoundary 条，不阻塞节拍）。
  for (uint32_t i = 0; i < kConfigDrainPerBoundary; ++i) {
    control_mailbox_config_request_t request_in = {0};
    bool got_config = false;
    taskENTER_CRITICAL();
    got_config = control_mailbox_take_config(&g_control_mailbox, &request_in);
    taskEXIT_CRITICAL();
    if (!got_config) {
      break;
    }
    const uint32_t remaining = request_in.valid_until_tick_ms - now_ms;
    if (remaining == 0U || remaining > 1000U) {
      motor_control_report_config_result(g_motor_control, request_in.request_id,
          request_in.motor_id, MOTOR_PROTOCOL_CONFIG_INVALID, now_ms);
      continue;
    }
    motor_protocol_config_request_t request = {0};
    convert_config(&request_in, &request);
    (void)motor_control_submit_config(g_motor_control, &request, now_ms);
  }

  // 运行期 W25 保存校验通过后，经双缓冲修订号安全刷新内存存储视图，
  // 并门控 500Hz 空扫（全部表项套尽且修订号未变时 O(1) 返回）。
  const uint32_t cur_stored_rev = storage_boot_params_revision();
  const bool stored_rev_changed = cur_stored_rev != g_stored_revision;
  if (stored_rev_changed) {
    g_stored_params = storage_boot_params(&g_stored_count);
    g_stored_revision = cur_stored_rev;
  }

  bind_fallback_stored_models(now_ms);

  if (stored_rev_changed ||
      motor_control_has_pending_stored_params(g_motor_control, g_stored_count)) {
    motor_control_apply_stored_params(
        g_motor_control, g_stored_params, g_stored_count, now_ms);
  }

  // 写事务只更新内存记录与脏位；COMMAND_SAVE 显式触发设备 Flash 和 W25 保存。
}

// IWDG 仅由 motor_rt 任务喂：安全任务停摆会超时复位至 WAIT_AGENT 和授权
// 清零的初始态；micro_ros 任务停摆时，motor_rt 仍能执行快照超时失能。
// 调试器断点期间冻结计数，避免误复位。
#ifdef HAL_IWDG_MODULE_ENABLED
#include "stm32h7xx_hal.h"

static IWDG_HandleTypeDef g_iwdg;

static void watchdog_start(void) {
  __HAL_RCC_LSI_ENABLE();
  const uint32_t lsi_start = HAL_GetTick();
  while (!__HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY)) {
    if ((uint32_t)(HAL_GetTick() - lsi_start) >= 100U) {
      Error_Handler();
    }
  }
  g_iwdg.Instance = IWDG1; // H7 实例名为 IWDG1
  g_iwdg.Init.Prescaler = IWDG_PRESCALER_32; // LSI 32kHz / 32 = 1kHz
  g_iwdg.Init.Reload = 500U;                 // ~500ms 超时
  g_iwdg.Init.Window = IWDG_WINDOW_DISABLE;
  if (HAL_IWDG_Init(&g_iwdg) != HAL_OK) {
    Error_Handler();
  }
#if defined(DEBUG) && defined(__HAL_DBGMCU_FREEZE_IWDG1)
  __HAL_DBGMCU_FREEZE_IWDG1();
#endif
}

static void watchdog_feed(void) {
  (void)HAL_IWDG_Refresh(&g_iwdg);
}
#else
static void watchdog_start(void) {
}
static void watchdog_feed(void) {
}
#endif

static void motor_rt_task_fn(void *pv_parameters) {
  (void)pv_parameters;
  // 任务首句自注册禁堆保护，消除高优先级任务先于 *_task_start 返回执行时的时间窗。
  ram_d1_heap_forbid_task(xTaskGetCurrentTaskHandle());

  // FDCAN 三路硬件初始化归 lib/board 门卫（bsp_can_init 建 ring/调度器/
  // 过滤器并启动硬件）；任务层不直接触碰 HAL 句柄。
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_FDCAN3_Init();
  bsp_can_init();

  // 在 CAN 硬件（含外部 SPI CAN4）初始化完成后再启动 500ms IWDG，
  // 避免启动期慢速探测触发看门狗复位死循环；主循环首拍即喂狗。
  watchdog_start();

  TickType_t last_wake = xTaskGetTickCount();
  uint32_t last_control_ms = millis();
  bool first_cycle = true;
  uint32_t prev_wake_cyccnt = 0U;

  // 跨任务心跳监督状态：motor_rt 独占 IWDG1，同时监督 micro_ros 与 neck_servo 活性。
  // 任一任务失活 >3s 时：锁存停机封禁新授权 → 先软停（120ms 阻尼）→ 发 P0 失能并持续泵送至
  // CAN 调度器与内核完全静默（+20ms 线缆排空，或 500ms 硬上限）→ 写故障快照并复位自愈。
  static constexpr uint32_t kSupervisorBootGraceMs = 5000U;
  static constexpr uint32_t kSupervisorTimeoutMs = 3000U;
  static constexpr uint32_t kSupervisorSoftStopDwellMs = 120U;
  static constexpr uint32_t kSupervisorDisableFlushMs = 20U;
  static constexpr uint32_t kSupervisorSafeStopCapMs = 500U;
  static constexpr uint32_t kSupervisorDfuSuppressMaxMs = 2000U;
  const uint32_t supervisor_boot_ms = last_control_ms;
  uint32_t last_uros_hb = micro_ros_task_heartbeat();
  uint32_t last_uros_hb_ms = last_control_ms;
  uint32_t last_neck_hb = neck_task_heartbeat();
  uint32_t last_neck_hb_ms = last_control_ms;
  bool supervisor_stopping = false;
  bool supervisor_disable_sent = false;
  uint32_t supervisor_stop_start_ms = 0U;
  uint32_t supervisor_disable_sent_ms = 0U;
  const char *supervisor_stalled_task = nullptr;
  bool dfu_pending_seen = false;
  uint32_t dfu_pending_since_ms = 0U;

  g_motor_rt_dwt_diag.magic = kMotorRtDwtDiagMagic;
  g_motor_rt_dwt_diag.samples = 0U;
  g_motor_rt_dwt_diag.last_exec_cycles = 0U;
  g_motor_rt_dwt_diag.max_exec_cycles = 0U;
  g_motor_rt_dwt_diag.last_exec_us = 0U;
  g_motor_rt_dwt_diag.max_exec_us = 0U;
  g_motor_rt_dwt_diag.last_period_us = 0U;
  g_motor_rt_dwt_diag.max_jitter_us = 0U;

  for (;;) {
    watchdog_feed(); // 活性监督：本循环停摆 ≥ 超时即复位
    // 防止 CAN4 SPI 重试/ADC 超拍后无延时追帧饿死低优先级任务。
    if ((TickType_t)(xTaskGetTickCount() - last_wake) < kServicePeriodTicks) {
      vTaskDelayUntil(&last_wake, kServicePeriodTicks);
    } else {
      if (!first_cycle) {
        g_rt_overrun_count.fetch_add(1U, std::memory_order_relaxed);
      }
      vTaskDelay(kServicePeriodTicks);
      last_wake = xTaskGetTickCount();
    }
    const uint32_t cycle_start_cyccnt = DWT->CYCCNT;
    if (!first_cycle) {
      const uint32_t period_us =
          (uint32_t)(cycle_start_cyccnt - prev_wake_cyccnt) / kDwtCyclesPerUs;
      const uint32_t jitter_us =
          (period_us >= 1000U) ? (period_us - 1000U) : (1000U - period_us);
      g_motor_rt_dwt_diag.last_period_us = period_us;
      if (jitter_us > g_motor_rt_dwt_diag.max_jitter_us) {
        g_motor_rt_dwt_diag.max_jitter_us = jitter_us;
      }
    }
    prev_wake_cyccnt = cycle_start_cyccnt;
    first_cycle = false;
    const uint32_t wake_ms = millis();
    heater_watchdog_check(wake_ms); // 跨任务监督加热器心跳（>250ms 硬锁死 TIM3 CCR4=0）
    can_bsp_service_bus_off(wake_ms); // 1ms 限流恢复片内 FDCAN Bus-Off，防止总线永久停机

    // 跨任务心跳监督：更新 micro_ros / neck 活性戳；失活超限时先软停→失能→排空 CAN 再自愈复位。
    const uint32_t cur_uros_hb = micro_ros_task_heartbeat();
    if (cur_uros_hb != last_uros_hb) {
      last_uros_hb = cur_uros_hb;
      last_uros_hb_ms = wake_ms;
    }
    const uint32_t cur_neck_hb = neck_task_heartbeat();
    if (cur_neck_hb != last_neck_hb) {
      last_neck_hb = cur_neck_hb;
      last_neck_hb_ms = wake_ms;
    }
    const bool dfu_now = dfu_boot_is_reboot_pending();
    if (dfu_now && !dfu_pending_seen) {
      dfu_pending_seen = true;
      dfu_pending_since_ms = wake_ms;
    } else if (!dfu_now) {
      dfu_pending_seen = false;
    }
    const bool dfu_suppress = dfu_now &&
        static_cast<uint32_t>(wake_ms - dfu_pending_since_ms) < kSupervisorDfuSuppressMaxMs;

    if (!supervisor_stopping &&
        !dfu_suppress &&
        static_cast<uint32_t>(wake_ms - supervisor_boot_ms) >= kSupervisorBootGraceMs) {
      if (static_cast<uint32_t>(wake_ms - last_uros_hb_ms) >= kSupervisorTimeoutMs) {
        supervisor_stalled_task = "micro_ros";
      } else if (static_cast<uint32_t>(wake_ms - last_neck_hb_ms) >= kSupervisorTimeoutMs) {
        supervisor_stalled_task = "neck_servo";
      }
      if (supervisor_stalled_task != nullptr) {
        g_supervisor_stop_latched.store(true, std::memory_order_release);
        supervisor_stopping = true;
        supervisor_stop_start_ms = wake_ms;
        // 阶段 1：先对在线带载电机下发阻尼软停并向颈部请求急停（不立即硬切）。
        motor_control_soft_stop_all(g_motor_control, wake_ms);
        neck_task_request_stop_all();
        if (!motor_control_any_policy_enabled(g_motor_control)) {
          motor_control_stop_all(g_motor_control, wake_ms);
          supervisor_disable_sent = true;
          supervisor_disable_sent_ms = wake_ms;
        }
      }
    }
    if (supervisor_stopping) {
      // 阶段 2：软停阻尼满 120ms 后强制下发 P0 失能帧并撤销全部授权。
      if (!supervisor_disable_sent &&
          static_cast<uint32_t>(wake_ms - supervisor_stop_start_ms) >=
              kSupervisorSoftStopDwellMs) {
        motor_control_stop_all(g_motor_control, wake_ms);
        supervisor_disable_sent = true;
        supervisor_disable_sent_ms = wake_ms;
      }
    }
    // 1ms 服务：按是否控制边界分配 CAN4 SPI 预算 → 有界 RX → 内核运行时服务 → SYNC → 待发帧路由。
    const uint32_t ctrl_period = firmware_runtime_motor_command_period_ms();
    const bool is_control_boundary =
        (uint32_t)(wake_ms - last_control_ms) >= ctrl_period;
    can_bsp_poll_can4_budget(wake_ms, is_control_boundary, ctrl_period);
    drain_rx_rings();
    const uint32_t now_ms = millis(); // 以完成 RX 后的实际时间判断授权到期
    if (is_control_boundary) {
      last_control_ms += ctrl_period;
      if ((uint32_t)(wake_ms - last_control_ms) >= ctrl_period) {
        last_control_ms = wake_ms;
      }
      control_boundary(now_ms);
    } else {
      const bool clock_valid = time_clock_valid();
      taskENTER_CRITICAL();
      agent_gate_pop_service_actions(&g_agent_gate, &g_control_mailbox,
          now_ms, clock_valid && g_clock_requested, true, &g_gate_actions);
      taskEXIT_CRITICAL();
      (void)agent_gate_execute_actions(&g_gate_actions, g_motor_control, now_ms, nullptr);
    }

    // Consume an already queued, fresh replacement at this same boundary
    // before judging the previous snapshot's absolute deadline. Ownership
    // revocation above still wins. No cached target or deadline is extended.
    for (uint8_t bus = 0U; bus < CAN_TX_BUS_COUNT; ++bus) {
      motor_control_note_tx_loss(g_motor_control, bus,
          can_bsp_tx_loss_count(bus), now_ms);
    }
    motor_control_service(g_motor_control, now_ms);
    sustain_discovery_sync(now_ms);

    // Collect once after the boundary: a newly applied snapshot and its hold
    // output share the kernel's latest-wins slot before the bounded TX drain.
    route_kernel_tx();
    // 1ms 服务：每总线 P0/P1/P2 出队并提交硬件。
    pump_tx_schedulers();

    // 阶段 3：在完成本拍 CAN TX 泵送后再判定是否已彻底静默，防止失能帧滞留队列即复位。
    if (supervisor_stopping && supervisor_disable_sent) {
      bool p0_sched_empty = true;
      for (uint8_t bus = 0U; bus < CAN_TX_BUS_COUNT; ++bus) {
        const can_tx_scheduler_t *sched = can_bsp_tx_scheduler(bus);
        if (sched != nullptr && sched->p0.count > 0U) {
          p0_sched_empty = false;
          break;
        }
      }
      const uint32_t post_now = millis();
      const bool can_quiescent = motor_control_is_safely_quiescent(g_motor_control) &&
          p0_sched_empty &&
          static_cast<uint32_t>(post_now - supervisor_disable_sent_ms) >=
              kSupervisorDisableFlushMs;
      const bool all_quiescent = can_quiescent && neck_task_is_safe_for_dfu();
      if (all_quiescent ||
          static_cast<uint32_t>(post_now - supervisor_stop_start_ms) >=
              kSupervisorSafeStopCapMs) {
        firmware_fault_record_and_reset(
            BOOT_FAULT_HEARTBEAT_TIMEOUT, 0U, supervisor_stalled_task);
      }
    }

    const uint32_t exec_cycles = (uint32_t)(DWT->CYCCNT - cycle_start_cyccnt);
    const uint32_t exec_us = exec_cycles / kDwtCyclesPerUs;
    g_motor_rt_dwt_diag.last_exec_cycles = exec_cycles;
    g_motor_rt_dwt_diag.last_exec_us = exec_us;
    if (exec_cycles > g_motor_rt_dwt_diag.max_exec_cycles) {
      g_motor_rt_dwt_diag.max_exec_cycles = exec_cycles;
      g_motor_rt_dwt_diag.max_exec_us = exec_us;
    }
    g_motor_rt_dwt_diag.samples = g_motor_rt_dwt_diag.samples + 1U;
  }
}

bool motor_rt_task_start(void) {
  if (g_task_started) {
    return true;
  }
  // mailbox 与内核先于任务初始化；内核 adapter 列表构造注入。
  motor_tx_router_init(&g_tx_router);
  control_mailbox_init(&g_control_mailbox);
  size_t adapter_count = 0U;
  const motor_protocol_adapter_t *const *adapters =
      motor_protocol_adapter_registry(&adapter_count);
  motor_control_init(g_motor_control, adapters, adapter_count);
  g_stored_params = storage_boot_params(&g_stored_count);
  g_stored_revision = storage_boot_params_revision();

  vTaskSuspendAll();
  g_task_handle = xTaskCreateStatic(motor_rt_task_fn, "motor_rt",
      kMotorRtTaskStack, nullptr, kMotorRtTaskPrio,
      g_motor_rt_task_stack, &g_motor_rt_task_tcb);
  if (g_task_handle != nullptr) {
    ram_d1_heap_forbid_task(g_task_handle);
  }
  (void)xTaskResumeAll();
  if (g_task_handle == nullptr) {
    // 任务创建失败是致命配置错误：停在这里，禁止系统带残缺实时层运行。
    Error_Handler();
    return false;
  }
  g_task_started = true;
  return true;
}

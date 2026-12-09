#include "neck_task.h"

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <atomic>
#include <string.h>

#include "dfu_boot.h"
#include "firmware_runtime_config.h"
#include "neck_servo_bus.h"

// 优先级 1（低于 motor_rt=3、sensor=2、micro_ros=2），杜绝抢占 CAN 实时环。
static const uint32_t kNeckTaskStackWords = 1024U;
static const UBaseType_t kNeckTaskPriority = 1U;
static const TickType_t kNeckTaskPeriodTicks = pdMS_TO_TICKS(5U);
static const uint32_t kNeckHostHeartbeatMinTimeoutMs = 500U;
static_assert(pdMS_TO_TICKS(5U) > 0U, "200Hz 舵机监控节拍需要 >=200Hz tick");

// 4 KiB 任务栈放在 RAM_D1（.ram_d1_noinit），把 DTCM 留给 1kHz 硬实时内核与中断栈；
// neck_task 自身运行态（g_neck_core/g_rx_ring/g_huart7）仍位于 .dtcm_bss。
static StackType_t g_neck_task_stack[kNeckTaskStackWords]
    __attribute__((section(".ram_d1_noinit"), aligned(8)));
static StaticTask_t g_neck_task_tcb;
static TaskHandle_t g_neck_task_handle = nullptr;

static neck_servo_core_t g_neck_core;
static neck_servo_state_snapshot_t g_state_snapshot;

static neck_servo_motion_cmd_t g_cmd_mailbox;
static bool g_cmd_pending = false;
static std::atomic<bool> g_estop_pending{false};

static bool neck_estop_pending_cb(void *ctx) {
  (void)ctx;
  return g_estop_pending.load(std::memory_order_acquire);
}

static neck_servo_service_req_t g_srv_req;
static neck_servo_service_res_t g_srv_res;
static uint32_t g_srv_req_id = 0U;
static uint32_t g_srv_next_id = 0U;
static bool g_srv_busy = false;
static bool g_srv_done = false;
static bool g_host_hb_seen = false;
static uint32_t g_last_host_hb_ms = 0U;
static std::atomic<uint32_t> g_neck_task_hb{0U};

static void neck_sleep_1ms(void) {
  vTaskDelay(pdMS_TO_TICKS(1U));
}

// neck_task 的任务通知槽由 UART7 DMA TX 完成与 RXFT/IDLE 中断独占。
extern "C" bool neck_servo_bus_wait_event(uint32_t timeout_ms) {
  return ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms)) > 0U;
}

extern "C" void neck_servo_bus_wake_from_isr(void) {
  if (g_neck_task_handle == nullptr) {
    return;
  }
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(g_neck_task_handle, &woken);
  portYIELD_FROM_ISR(woken);
}

static void publish_snapshot(void) {
  neck_servo_state_snapshot_t snap;
  neck_servo_core_copy_state(&g_neck_core, &snap);
  taskENTER_CRITICAL();
  g_state_snapshot = snap;
  taskEXIT_CRITICAL();
}

static void neck_task_fn(void *parameters) {
  (void)parameters;
  (void)neck_servo_bus_init(neck_sleep_1ms);
  neck_servo_bus_ops_t ops = *neck_servo_bus_ops();
  ops.estop_pending = neck_estop_pending_cb;
  neck_servo_core_init(&g_neck_core, &ops);
  publish_snapshot();

  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    g_neck_task_hb.fetch_add(1U, std::memory_order_relaxed);
    // 过拍放弃追帧，防止阻塞恢复后连跑压垮低优先级任务。
    if ((TickType_t)(xTaskGetTickCount() - last_wake) < kNeckTaskPeriodTicks) {
      vTaskDelayUntil(&last_wake, kNeckTaskPeriodTicks);
    } else {
      vTaskDelay(kNeckTaskPeriodTicks);
      last_wake = xTaskGetTickCount();
    }

    bool do_estop = false;
    bool has_srv = false;
    neck_servo_service_req_t srv_req_local{};
    uint32_t srv_id_local = 0U;
    bool has_cmd = false;
    neck_servo_motion_cmd_t cmd_local{};

    // 独立心跳超时：有真实主机 RX/ping ACK 续期；默认 1Hz ping 下取 max(500ms, ping周期+500ms)。
    const uint32_t ping_period_ms = firmware_runtime_agent_ping_period_ms();
    const uint32_t hb_timeout_ms =
        (ping_period_ms + 500U > kNeckHostHeartbeatMinTimeoutMs)
            ? (ping_period_ms + 500U)
            : kNeckHostHeartbeatMinTimeoutMs;

    taskENTER_CRITICAL();
    // 在临界区内读完 g_last_host_hb_ms 后再取 millis()，并用有符号差值防高优先级抢占导致下溢误触发。
    const uint32_t last_hb_ms = g_last_host_hb_ms;
    const bool hb_seen = g_host_hb_seen;
    const uint32_t now_ms = millis();
    if (g_estop_pending.exchange(false, std::memory_order_acq_rel)) {
      g_cmd_pending = false;
      do_estop = true;
    }
    if (!do_estop &&
        (g_state_snapshot.enabled_mask != 0U || g_state_snapshot.torque_unknown_mask != 0U) &&
        hb_seen &&
        static_cast<int32_t>(now_ms - last_hb_ms) >= static_cast<int32_t>(hb_timeout_ms)) {
      g_cmd_pending = false;
      do_estop = true;
    }
    if (g_srv_busy && !g_srv_done) {
      has_srv = true;
      srv_req_local = g_srv_req;
      srv_id_local = g_srv_req_id;
    }
    if (!do_estop && g_cmd_pending) {
      has_cmd = true;
      cmd_local = g_cmd_mailbox;
      g_cmd_pending = false;
    }
    taskEXIT_CRITICAL();

    if (do_estop) {
      neck_servo_core_request_estop(&g_neck_core);
      neck_servo_core_tick(&g_neck_core);
    }
    if (has_srv) {
      neck_servo_service_res_t srv_res_local{};
      if (do_estop && srv_req_local.op != NECK_OP_DISABLE) {
        neck_servo_state_snapshot_t snap{};
        neck_servo_core_copy_state(&g_neck_core, &snap);
        srv_res_local.status = NECK_SRV_STATUS_FORBIDDEN;
        srv_res_local.startup_state = snap.startup_state;
        srv_res_local.fault_axis = snap.fault_axis;
        srv_res_local.fault_code = snap.fault_code;
        srv_res_local.enabled_mask = snap.enabled_mask;
      } else {
        neck_servo_core_execute_service(
            &g_neck_core, &srv_req_local, &srv_res_local);
        // 若服务执行期间收到急停/断链请求（如 OP_ENABLE 刚上扭矩时触发急停），立即补做卸力再发布结果。
        bool estop_arrived = false;
        taskENTER_CRITICAL();
        if (g_estop_pending.exchange(false, std::memory_order_acq_rel)) {
          g_cmd_pending = false;
          estop_arrived = true;
        }
        taskEXIT_CRITICAL();
        if (estop_arrived) {
          neck_servo_core_request_estop(&g_neck_core);
          neck_servo_core_tick(&g_neck_core);
          neck_servo_state_snapshot_t snap{};
          neck_servo_core_copy_state(&g_neck_core, &snap);
          srv_res_local.enabled_mask = snap.enabled_mask;
          srv_res_local.fault_axis = snap.fault_axis;
          srv_res_local.fault_code = snap.fault_code;
          if (srv_req_local.op != NECK_OP_DISABLE) {
            srv_res_local.status = NECK_SRV_STATUS_FORBIDDEN;
          }
        }
      }
      taskENTER_CRITICAL();
      if (g_srv_req_id == srv_id_local) {
        g_srv_res = srv_res_local;
        g_srv_done = true;
      }
      g_srv_busy = false;
      taskEXIT_CRITICAL();
    }
    if (has_cmd && !do_estop) {
      (void)neck_servo_core_apply_motion(&g_neck_core, &cmd_local);
    }
    if (!do_estop) {
      neck_servo_core_tick(&g_neck_core);
    }
    publish_snapshot();
  }
}

bool neck_task_start(void) {
  if (g_neck_task_handle != nullptr) {
    return true;
  }
  memset(&g_state_snapshot, 0, sizeof(g_state_snapshot));
  g_cmd_pending = false;
  g_estop_pending.store(false, std::memory_order_release);
  g_srv_busy = false;
  g_srv_done = false;
  g_host_hb_seen = false;
  g_last_host_hb_ms = 0U;
  g_neck_task_hb.store(0U, std::memory_order_relaxed);
  g_neck_task_handle = xTaskCreateStatic(
      neck_task_fn, "neck_servo", kNeckTaskStackWords, nullptr,
      kNeckTaskPriority, g_neck_task_stack, &g_neck_task_tcb);
  return g_neck_task_handle != nullptr;
}

bool neck_task_submit_command(const neck_servo_motion_cmd_t *cmd) {
  if (cmd == nullptr || g_neck_task_handle == nullptr ||
      dfu_boot_is_reboot_pending()) {
    return false;
  }
  taskENTER_CRITICAL();
  g_cmd_mailbox = *cmd;
  g_cmd_pending = true;
  taskEXIT_CRITICAL();
  return true;
}

void neck_task_request_stop_all(void) {
  g_estop_pending.store(true, std::memory_order_release);
  taskENTER_CRITICAL();
  g_cmd_pending = false;
  taskEXIT_CRITICAL();
}

void neck_task_on_session_reset(void) {
  taskENTER_CRITICAL();
  g_cmd_pending = false;
  taskEXIT_CRITICAL();
}

bool neck_task_submit_service(
    const neck_servo_service_req_t *req, uint32_t *out_req_id) {
  if (req == nullptr || out_req_id == nullptr || g_neck_task_handle == nullptr) {
    return false;
  }
  // DFU 挂起期间封禁除 OP_DISABLE 外的新服务，防重启前重新上扭矩。
  if (dfu_boot_is_reboot_pending() && req->op != NECK_OP_DISABLE) {
    return false;
  }
  taskENTER_CRITICAL();
  if (g_srv_busy) {
    taskEXIT_CRITICAL();
    return false;
  }
  if (++g_srv_next_id == 0U) {
    ++g_srv_next_id;
  }
  const uint32_t id = g_srv_next_id;
  g_srv_req_id = id;
  g_srv_req = *req;
  g_srv_busy = true;
  g_srv_done = false;
  taskEXIT_CRITICAL();
  *out_req_id = id;
  return true;
}

bool neck_task_poll_service_result(
    uint32_t req_id, neck_servo_service_res_t *out_res, bool *out_done) {
  if (out_done == nullptr) {
    return false;
  }
  taskENTER_CRITICAL();
  if (g_srv_req_id != req_id) {
    taskEXIT_CRITICAL();
    *out_done = false;
    return false;
  }
  *out_done = g_srv_done;
  if (g_srv_done && out_res != nullptr) {
    *out_res = g_srv_res;
  }
  taskEXIT_CRITICAL();
  return true;
}

bool neck_task_is_service_busy(void) {
  taskENTER_CRITICAL();
  const bool busy = g_srv_busy;
  taskEXIT_CRITICAL();
  return busy;
}

void neck_task_copy_state(neck_servo_state_snapshot_t *out) {
  if (out == nullptr) {
    return;
  }
  taskENTER_CRITICAL();
  *out = g_state_snapshot;
  taskEXIT_CRITICAL();
}

bool neck_task_any_servo_enabled(void) {
  taskENTER_CRITICAL();
  const bool enabled = (g_state_snapshot.enabled_mask != 0U ||
                        g_state_snapshot.torque_unknown_mask != 0U);
  taskEXIT_CRITICAL();
  return enabled;
}

bool neck_task_is_safe_for_dfu(void) {
  taskENTER_CRITICAL();
  const bool safe = (g_state_snapshot.enabled_mask == 0U) &&
                    (g_state_snapshot.torque_unknown_mask == 0U) &&
                    !g_srv_busy && !g_cmd_pending;
  taskEXIT_CRITICAL();
  return safe;
}

void neck_task_note_host_heartbeat(uint32_t now_ms) {
  taskENTER_CRITICAL();
  g_last_host_hb_ms = now_ms;
  g_host_hb_seen = true;
  taskEXIT_CRITICAL();
}

uint32_t neck_task_heartbeat(void) {
  return g_neck_task_hb.load(std::memory_order_relaxed);
}

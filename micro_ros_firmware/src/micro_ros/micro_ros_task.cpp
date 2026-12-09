// micro-ROS 连接管理任务实现：四态机见 micro_ros_task.h。
#include "micro_ros_task.h"

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <atomic>
#include <micro_ros_platformio.h>

#include "ros_bridge.h"
#include "dfu_boot.h"
#include "neck_task.h"
#include "serial_transport.h"
#include "storage_boot.h"
#include "motor_rt_task.h"
#include "time_utils.h"
#include "firmware_config.h"
#include "firmware_runtime_config.h"
#include "agent_liveness.h"
#include <rmw_microros/time_sync.h>

#if !defined(MICRO_ROS_TRANSPORT_ARDUINO_SERIAL)
#error "本固件仅支持 serial 传输，请在 platformio.ini 设置 board_microros_transport = serial"
#endif

static const uint32_t kMicroRosTaskStack = 8192U;
static const UBaseType_t kMicroRosTaskPriority = 2U;

// 32 KiB 任务栈静态放入 RAM_D1 的 .bss，避免占用 pvPortMalloc/malloc
// 共用的 120 KiB DTCM 堆；motor_rt 动态栈仍位于 DTCM。
static StackType_t g_micro_ros_task_stack[kMicroRosTaskStack];
static StaticTask_t g_micro_ros_task_tcb;

static TaskHandle_t g_micro_ros_task_handle = nullptr;
static micro_ros_link_state_t g_link_state = MICRO_ROS_LINK_WAIT_AGENT;
static bool g_ever_connected = false;
static agent_liveness_t g_liveness;
static std::atomic<uint32_t> g_micro_ros_hb{0U};
static constexpr size_t kAgentProbeHeadroomBytes = 512U;

void micro_ros_note_agent_rx(void) {
  const uint32_t now_ms = millis();
  agent_liveness_received(&g_liveness, now_ms);
  // 颈部独立主机心跳仅由验签通过的真实主机入站包或 Agent ping ACK 续期。
  neck_task_note_host_heartbeat(now_ms);
}

// 链路状态由本任务写、led 任务与 ROS 桥读：进出都走短临界区。
static micro_ros_link_state_t link_state_get(void) {
  taskENTER_CRITICAL();
  const micro_ros_link_state_t state = g_link_state;
  taskEXIT_CRITICAL();
  return state;
}

static void link_state_set(micro_ros_link_state_t state) {
  taskENTER_CRITICAL();
  g_link_state = state;
  taskEXIT_CRITICAL();
}

static void micro_ros_task_fn(void *parameters) {
  (void)parameters;
  // 以上次唤醒时刻为基准维持 1ms 非阻塞接收节拍，避免工作耗时累加到周期。
  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1);
  TickType_t last_sync = xTaskGetTickCount();
  uint32_t recheck_backoff_ms = 20U;
  static const uint32_t kRecheckMinMs = 20U;
  static const uint32_t kRecheckMaxMs = 1000U;
  agent_liveness_init(&g_liveness, millis());
  for (;;) {
    g_micro_ros_hb.fetch_add(1U, std::memory_order_relaxed);
    // 独立于 ROS 链路状态每拍推进在途 W25Q64 异步保存，确保断线/超时不会永久锁死 Flash 或 DFU。
    storage_save_service();
    dfu_boot_poll_runtime();
    const bool dfu_pending = dfu_boot_is_reboot_pending();
    switch (link_state_get()) {
    case MICRO_ROS_LINK_WAIT_AGENT:
      if (!dfu_pending && agent_liveness_probe_due_period(
          &g_liveness, millis(), firmware_runtime_agent_ping_period_ms())) {
        const bool found = RMW_RET_OK == rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, 1);
        agent_liveness_probe_result(&g_liveness, millis(), found);
        if (found) link_state_set(MICRO_ROS_LINK_CONNECT);
      }
      break;

    case MICRO_ROS_LINK_CONNECT:
      if (ros_bridge_create()) {
        // ever_connected 与状态在同一临界区发布：led_task 同时读这两个值。
        taskENTER_CRITICAL();
        g_ever_connected = true;
        g_link_state = MICRO_ROS_LINK_RUN;
        taskEXIT_CRITICAL();
        last_sync = xTaskGetTickCount();
        recheck_backoff_ms = kRecheckMinMs;
        micro_ros_note_agent_rx();
      } else {
        ros_bridge_destroy();
        link_state_set(MICRO_ROS_LINK_WAIT_AGENT);
      }
      break;

    case MICRO_ROS_LINK_RUN: {
      ros_bridge_spin();
      if (ros_bridge_is_finalized()) {
        ros_bridge_destroy();
        link_state_set(MICRO_ROS_LINK_WAIT_AGENT);
        break;
      }
      const bool dfu_pending_run = dfu_boot_is_reboot_pending();
      bool connected = true;
      if (!dfu_pending_run && agent_liveness_probe_due_period(
          &g_liveness, millis(), firmware_runtime_agent_ping_period_ms())) {
        serial_transport_send_begin_sized(kAgentProbeHeadroomBytes);
        const bool found = RMW_RET_OK == rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, 1);
        serial_transport_send_end();
        const uint32_t probe_now_ms = millis();
        if (found) {
          neck_task_note_host_heartbeat(probe_now_ms);
        }
        connected = agent_liveness_probe_result(&g_liveness, probe_now_ms, found);
      }
      if (!connected) {
        link_state_set(MICRO_ROS_LINK_LOST);
        ros_bridge_destroy();
        link_state_set(MICRO_ROS_LINK_WAIT_AGENT);
      } else if (!dfu_pending_run) {
        const bool need_recheck = time_clock_needs_recheck();
        const uint32_t sync_period = need_recheck ? recheck_backoff_ms : AGENT_SYNC_PERIOD_MS;
        if ((TickType_t)(xTaskGetTickCount() - last_sync) >= pdMS_TO_TICKS(sync_period)) {
          // 校时结果显式进入健康门禁；持续失败时指数退避（20..1000ms），避免 20ms 阻塞风暴。
          serial_transport_send_begin_sized(kAgentProbeHeadroomBytes);
          const rmw_ret_t rc = rmw_uros_sync_session(AGENT_SYNC_TIMEOUT_MS);
          serial_transport_send_end();
          const bool sync_ok = rc == RMW_RET_OK;
          const int64_t raw_ns = rmw_uros_epoch_nanos();
          const bool valid_sample = sync_ok && raw_ns > 0;
          time_sync_record(valid_sample,
              raw_ns > 0 ? static_cast<uint64_t>(raw_ns) : 0ULL);
          motor_rt_set_clock_valid(time_clock_valid());
          if (valid_sample && !time_clock_needs_recheck()) {
            recheck_backoff_ms = kRecheckMinMs;
          } else if (recheck_backoff_ms < kRecheckMaxMs) {
            recheck_backoff_ms = (recheck_backoff_ms * 2U < kRecheckMaxMs)
                ? (recheck_backoff_ms * 2U) : kRecheckMaxMs;
          }
          last_sync = xTaskGetTickCount();
        }
      }
      break;
    }

    case MICRO_ROS_LINK_LOST:
    default:
      ros_bridge_destroy();
      link_state_set(MICRO_ROS_LINK_WAIT_AGENT);
      break;
    }
    // 探测/校时可能跨过 1ms 节拍；放弃追帧，避免饿死低优先级任务。
    if ((xTaskGetTickCount() - last_wake) < period) {
      vTaskDelayUntil(&last_wake, period);
    } else {
      // 必须在延时后重新取时刻，避免持续进入超时分支。
      vTaskDelay(period);
      last_wake = xTaskGetTickCount();
    }
  }
}

bool micro_ros_task_start(void) {
  if (g_micro_ros_task_handle != nullptr) {
    return true;
  }
  g_micro_ros_task_handle =
      xTaskCreateStatic(micro_ros_task_fn, "micro_ros", kMicroRosTaskStack,
      nullptr, kMicroRosTaskPriority, g_micro_ros_task_stack,
      &g_micro_ros_task_tcb);
  return g_micro_ros_task_handle != nullptr;
}

micro_ros_link_state_t micro_ros_task_get_link_state(void) {
  return link_state_get();
}

bool micro_ros_task_ever_connected(void) {
  bool ever_connected;
  taskENTER_CRITICAL();
  ever_connected = g_ever_connected;
  taskEXIT_CRITICAL();
  return ever_connected;
}

void micro_ros_task_get_link_snapshot(micro_ros_link_state_t *state,
    bool *ever_connected) {
  taskENTER_CRITICAL();
  if (state != nullptr) *state = g_link_state;
  if (ever_connected != nullptr) *ever_connected = g_ever_connected;
  taskEXIT_CRITICAL();
}

uint32_t micro_ros_task_heartbeat(void) {
  return g_micro_ros_hb.load(std::memory_order_relaxed);
}

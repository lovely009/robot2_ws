#include "time_utils.h"
#include <Arduino.h>
#include <STM32FreeRTOS.h>

static clock_health_t g_clock;
static bool g_resync_requested = false;
static bool g_has_resync_request = false;
static uint32_t g_last_resync_req_ms = 0U;
static constexpr uint32_t kMinResyncRequestIntervalMs = 500U;

void time_sync_reset(void) {
  taskENTER_CRITICAL();
  clock_health_init(&g_clock);
  g_resync_requested = false;
  g_has_resync_request = false;
  g_last_resync_req_ms = 0U;
  taskEXIT_CRITICAL();
}
void time_sync_record(bool success, uint64_t epoch_ns) {
  taskENTER_CRITICAL();
  const uint32_t now = millis();
  const bool valid_sample = success && epoch_ns > 0ULL;
  clock_health_update(&g_clock, now, valid_sample, epoch_ns);
  // 仅在收到有效校时样本时清除重校时请求；失败时保留标志让 micro_ros_task 沿退避重试而非回落 10s。
  if (valid_sample) {
    g_resync_requested = false;
  }
  taskEXIT_CRITICAL();
}
void time_clock_request_resync(void) {
  taskENTER_CRITICAL();
  const uint32_t now = millis();
  if (!g_has_resync_request ||
      (uint32_t)(now - g_last_resync_req_ms) >= kMinResyncRequestIntervalMs) {
    g_resync_requested = true;
    g_has_resync_request = true;
    g_last_resync_req_ms = now;
  }
  taskEXIT_CRITICAL();
}
void time_clock_snapshot(clock_health_t *out) {
  if (out == nullptr) return;
  taskENTER_CRITICAL();
  *out = g_clock;
  taskEXIT_CRITICAL();
}
bool time_clock_valid(void) {
  clock_health_t clock;
  time_clock_snapshot(&clock);
  return clock_health_valid(&clock, millis());
}
bool time_clock_needs_recheck(void) {
  clock_health_t clock;
  bool resync = false;
  taskENTER_CRITICAL();
  clock = g_clock;
  resync = g_resync_requested;
  taskEXIT_CRITICAL();
  return !clock_health_valid(&clock, millis()) || clock.jump_suspects != 0U || resync;
}
bool time_sample_epoch(uint32_t sample_tick_ms, uint64_t *epoch_ns) {
  clock_health_t clock;
  time_clock_snapshot(&clock);
  return clock_health_map_sample(&clock, sample_tick_ms, millis(), epoch_ns);
}
uint64_t time_epoch_now(void) {
  uint64_t epoch = 0;
  time_sample_epoch(millis(), &epoch);
  return epoch;
}
void fill_epoch_stamp(builtin_interfaces__msg__Time *stamp, uint64_t epoch_ns) {
  stamp->sec = (int32_t)(epoch_ns / 1000000000ULL);
  stamp->nanosec = (uint32_t)(epoch_ns % 1000000000ULL);
}

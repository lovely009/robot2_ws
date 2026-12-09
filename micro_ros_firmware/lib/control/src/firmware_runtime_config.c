#include "firmware_runtime_config.h"

#include <stdatomic.h>
#include "firmware_config.h"

static const uint16_t kDefaultHz[FIRMWARE_RT_FIELD_COUNT] = {
    FIRMWARE_AGENT_PING_HZ,
    FIRMWARE_MOTOR_REPORT_HZ,
    FIRMWARE_STATUS_REPORT_HZ,
    FIRMWARE_IMU_REPORT_HZ,
    FIRMWARE_TEMPERATURE_REPORT_HZ,
    FIRMWARE_MOTOR_COMMAND_HZ,
};

static const uint16_t kMinHz[FIRMWARE_RT_FIELD_COUNT] = {
    1U, 10U, 1U, 1U, 1U, 50U,
};

static const uint16_t kMaxHz[FIRMWARE_RT_FIELD_COUNT] = {
    10U, 200U, 50U, 200U, 20U, 1000U,
};

static _Atomic uint16_t g_hz[FIRMWARE_RT_FIELD_COUNT] = {
    FIRMWARE_AGENT_PING_HZ,
    FIRMWARE_MOTOR_REPORT_HZ,
    FIRMWARE_STATUS_REPORT_HZ,
    FIRMWARE_IMU_REPORT_HZ,
    FIRMWARE_TEMPERATURE_REPORT_HZ,
    FIRMWARE_MOTOR_COMMAND_HZ,
};

bool firmware_runtime_config_valid(uint8_t field, uint16_t hz) {
  if (field >= FIRMWARE_RT_FIELD_COUNT) return false;
  if (hz < kMinHz[field] || hz > kMaxHz[field]) return false;
  return (1000U % hz) == 0U;
}

bool firmware_runtime_config_set(uint8_t field, uint16_t hz) {
  if (!firmware_runtime_config_valid(field, hz)) return false;
  atomic_store_explicit(&g_hz[field], hz, memory_order_relaxed);
  return true;
}

uint16_t firmware_runtime_config_get(uint8_t field) {
  if (field >= FIRMWARE_RT_FIELD_COUNT) return 0U;
  return atomic_load_explicit(&g_hz[field], memory_order_relaxed);
}

void firmware_runtime_config_copy(uint16_t out[FIRMWARE_RT_FIELD_COUNT]) {
  if (!out) return;
  for (uint8_t i = 0U; i < FIRMWARE_RT_FIELD_COUNT; ++i) {
    out[i] = atomic_load_explicit(&g_hz[i], memory_order_relaxed);
  }
}

bool firmware_runtime_config_unsaved(void) {
  for (uint8_t i = 0U; i < FIRMWARE_RT_FIELD_COUNT; ++i) {
    if (atomic_load_explicit(&g_hz[i], memory_order_relaxed) != kDefaultHz[i]) {
      return true;
    }
  }
  return false;
}

void firmware_runtime_config_reset_defaults(void) {
  for (uint8_t i = 0U; i < FIRMWARE_RT_FIELD_COUNT; ++i) {
    atomic_store_explicit(&g_hz[i], kDefaultHz[i], memory_order_relaxed);
  }
}

static uint32_t period_ms_for(uint8_t field) {
  const uint16_t hz = atomic_load_explicit(&g_hz[field], memory_order_relaxed);
  return hz > 0U ? (1000U / (uint32_t)hz) : (1000U / (uint32_t)kDefaultHz[field]);
}

uint32_t firmware_runtime_agent_ping_period_ms(void) {
  return period_ms_for(FIRMWARE_RT_FIELD_AGENT_PING_HZ);
}

uint32_t firmware_runtime_motion_report_period_ms(void) {
  return period_ms_for(FIRMWARE_RT_FIELD_MOTION_REPORT_HZ);
}

uint32_t firmware_runtime_status_report_period_ms(void) {
  return period_ms_for(FIRMWARE_RT_FIELD_STATUS_REPORT_HZ);
}

uint32_t firmware_runtime_imu_report_period_ms(void) {
  return period_ms_for(FIRMWARE_RT_FIELD_IMU_REPORT_HZ);
}

uint32_t firmware_runtime_temperature_report_period_ms(void) {
  return period_ms_for(FIRMWARE_RT_FIELD_TEMP_REPORT_HZ);
}

uint32_t firmware_runtime_motor_command_period_ms(void) {
  return period_ms_for(FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ);
}

uint32_t firmware_runtime_motor_sync_period_ms(void) {
  const uint16_t report_hz = atomic_load_explicit(
      &g_hz[FIRMWARE_RT_FIELD_MOTION_REPORT_HZ], memory_order_relaxed);
  uint16_t sync_hz =
      report_hz > FIRMWARE_MOTOR_SYNC_HZ ? report_hz : FIRMWARE_MOTOR_SYNC_HZ;
  if (sync_hz > FIRMWARE_MOTOR_SYNC_MAX_HZ) {
    sync_hz = FIRMWARE_MOTOR_SYNC_MAX_HZ;
  }
  return 1000U / (uint32_t)sync_hz;
}

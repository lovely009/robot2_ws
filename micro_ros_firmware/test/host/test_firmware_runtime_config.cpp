#include <cassert>
#include <cstdio>

#include "firmware_config.h"
#include "firmware_runtime_config.h"

int main() {
  uint16_t vals[FIRMWARE_RT_FIELD_COUNT] = {};
  firmware_runtime_config_copy(vals);
  assert(vals[FIRMWARE_RT_FIELD_AGENT_PING_HZ] == FIRMWARE_AGENT_PING_HZ);
  assert(vals[FIRMWARE_RT_FIELD_MOTION_REPORT_HZ] == FIRMWARE_MOTOR_REPORT_HZ);
  assert(vals[FIRMWARE_RT_FIELD_STATUS_REPORT_HZ] == FIRMWARE_STATUS_REPORT_HZ);
  assert(vals[FIRMWARE_RT_FIELD_IMU_REPORT_HZ] == FIRMWARE_IMU_REPORT_HZ);
  assert(vals[FIRMWARE_RT_FIELD_TEMP_REPORT_HZ] == FIRMWARE_TEMPERATURE_REPORT_HZ);
  assert(vals[FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ] == FIRMWARE_MOTOR_COMMAND_HZ);
  assert(!firmware_runtime_config_unsaved());
  assert(firmware_runtime_motor_command_period_ms() == 1000U / FIRMWARE_MOTOR_COMMAND_HZ);
  assert(firmware_runtime_motor_sync_period_ms() == 1000U / FIRMWARE_MOTOR_SYNC_MAX_HZ);

  // Valid divisors update periods and mark unsaved
  assert(firmware_runtime_config_set(FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ, 100U));
  assert(firmware_runtime_motor_command_period_ms() == 10U);
  assert(firmware_runtime_motor_sync_period_ms() == 1000U / FIRMWARE_MOTOR_SYNC_MAX_HZ);
  assert(firmware_runtime_config_unsaved());

  assert(firmware_runtime_config_set(FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ, 1000U));
  assert(firmware_runtime_motor_command_period_ms() == 1U);
  assert(firmware_runtime_motor_sync_period_ms() == 1000U / FIRMWARE_MOTOR_SYNC_MAX_HZ);

  assert(firmware_runtime_config_set(FIRMWARE_RT_FIELD_MOTION_REPORT_HZ, 25U));
  assert(firmware_runtime_motion_report_period_ms() == 40U);
  assert(firmware_runtime_motor_sync_period_ms() == 1000U / FIRMWARE_MOTOR_SYNC_HZ); // floor at 50Hz

  assert(firmware_runtime_config_set(FIRMWARE_RT_FIELD_MOTION_REPORT_HZ, 100U));
  assert(firmware_runtime_motion_report_period_ms() == 10U);
  assert(firmware_runtime_motor_sync_period_ms() == 10U);

  assert(firmware_runtime_config_set(FIRMWARE_RT_FIELD_MOTION_REPORT_HZ, 200U));
  assert(firmware_runtime_motion_report_period_ms() == 5U);
  assert(firmware_runtime_motor_sync_period_ms() == 1000U / FIRMWARE_MOTOR_SYNC_MAX_HZ); // capped at 200Hz

  // Reject non-divisors and out-of-range
  assert(!firmware_runtime_config_valid(FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ, 300U));
  assert(!firmware_runtime_config_set(FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ, 300U));
  assert(!firmware_runtime_config_set(FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ, 0U));
  assert(!firmware_runtime_config_set(FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ, 2000U));
  assert(!firmware_runtime_config_set(FIRMWARE_RT_FIELD_AGENT_PING_HZ, 75U));
  assert(!firmware_runtime_config_set(FIRMWARE_RT_FIELD_COUNT, 10U));

  // Reset restores defaults and clears unsaved
  firmware_runtime_config_reset_defaults();
  assert(!firmware_runtime_config_unsaved());
  assert(firmware_runtime_config_get(FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ) == FIRMWARE_MOTOR_COMMAND_HZ);
  assert(firmware_runtime_config_get(FIRMWARE_RT_FIELD_MOTION_REPORT_HZ) == FIRMWARE_MOTOR_REPORT_HZ);

  printf("test_firmware_runtime_config: all passed\n");
  return 0;
}

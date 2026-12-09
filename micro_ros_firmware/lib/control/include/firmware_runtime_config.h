#ifndef FIRMWARE_RUNTIME_CONFIG_H
#define FIRMWARE_RUNTIME_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  FIRMWARE_RT_FIELD_AGENT_PING_HZ = 0U,
  FIRMWARE_RT_FIELD_MOTION_REPORT_HZ = 1U,
  FIRMWARE_RT_FIELD_STATUS_REPORT_HZ = 2U,
  FIRMWARE_RT_FIELD_IMU_REPORT_HZ = 3U,
  FIRMWARE_RT_FIELD_TEMP_REPORT_HZ = 4U,
  FIRMWARE_RT_FIELD_MOTOR_COMMAND_HZ = 5U,
  FIRMWARE_RT_FIELD_COUNT = 6U,
} firmware_rt_field_t;

bool firmware_runtime_config_valid(uint8_t field, uint16_t hz);
bool firmware_runtime_config_set(uint8_t field, uint16_t hz);
uint16_t firmware_runtime_config_get(uint8_t field);
void firmware_runtime_config_copy(uint16_t out[FIRMWARE_RT_FIELD_COUNT]);
bool firmware_runtime_config_unsaved(void);
void firmware_runtime_config_reset_defaults(void);

uint32_t firmware_runtime_agent_ping_period_ms(void);
uint32_t firmware_runtime_motion_report_period_ms(void);
uint32_t firmware_runtime_status_report_period_ms(void);
uint32_t firmware_runtime_imu_report_period_ms(void);
uint32_t firmware_runtime_temperature_report_period_ms(void);
uint32_t firmware_runtime_motor_command_period_ms(void);
uint32_t firmware_runtime_motor_sync_period_ms(void);

#ifdef __cplusplus
}
#endif

#endif

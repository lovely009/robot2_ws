#ifndef NECK_SERVO_CORE_H
#define NECK_SERVO_CORE_H

// 颈部 8 轴 HLS3640M 舵机安全状态机与调度核心（纯 C，零 HAL/FreeRTOS 依赖）。
// 通过注入 neck_servo_bus_ops_t 支持主机全链路单测与 STM32 板级 UART9 运行。

#include <stdbool.h>
#include <stdint.h>

#include "neck_servo_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NECK_SERVO_AXES 8U

#define NECK_SERVO_POWER_SETTLE_MS 500U
#define NECK_SERVO_STARTUP_DEADLINE_MS 4500U
#define NECK_SERVO_SCAN_RATE_HZ 80U
#define NECK_SERVO_SCAN_PASSES 3U
#define NECK_SERVO_MONITOR_RATE_HZ 200U
#define NECK_SERVO_MONITOR_MISS_LIMIT 3U
#define NECK_SERVO_OFFLINE_RETRY_MS 500U
#define NECK_SERVO_TURN_CLEAR_ATTEMPTS 2U
#define NECK_SERVO_DISCOVERY_INTERVAL_MS 40U
#define NECK_SERVO_ENABLE_SAMPLE_MS 5U
#define NECK_SERVO_ENABLE_SAMPLES 10U
#define NECK_SERVO_ENABLE_DRIFT_LIMIT 64U
#define NECK_SERVO_POSITION_MAX_AGE_MS 250U
#define NECK_SERVO_MAX_TARGET_DELTA 1536U
#define NECK_SERVO_BOOT_GUARD_MS 3000U
#define NECK_SERVO_BOOT_MOTION_LIMIT 256U
#define NECK_SERVO_TARGET_TOLERANCE 32U
#define NECK_SERVO_JAM_GRACE_MS 500U
#define NECK_SERVO_JAM_ERROR_LIMIT 96U
#define NECK_SERVO_MIN_PROGRESS 2U
#define NECK_SERVO_JAM_SAMPLE_LIMIT 5U
#define NECK_SERVO_COMMAND_TIMEOUT_MS 8000U
#define NECK_SERVO_EPROM_SETTLE_MS 10U
#define NECK_SERVO_CAL_SETTLE_MS 50U
#define NECK_SERVO_CAL_VERIFY_TOL 8U

#define NECK_SERVO_DEFAULT_SPEED 400U
#define NECK_SERVO_DEFAULT_ACCEL 120U
#define NECK_SERVO_DEFAULT_TORQUE 980U

typedef enum {
  NECK_BUS_OK = 0,
  NECK_BUS_TX_ERROR,
  NECK_BUS_TIMEOUT,
  NECK_BUS_BAD_REPLY
} neck_bus_result_t;

typedef struct {
  uint32_t rx_irq_count;
  uint32_t rx_byte_count;
  uint32_t rx_overflow_count;
  uint32_t uart_error_count;
  uint32_t last_uart_error;
} neck_bus_stats_t;

typedef struct {
  void *ctx;
  neck_bus_result_t (*transfer)(
      void *ctx, const neck_servo_frame_t *frame, bool require_reply,
      neck_servo_status_packet_t *status,
      neck_servo_protocol_result_t *proto_result);
  uint32_t (*now_ms)(void *ctx);
  void (*delay_ms)(void *ctx, uint32_t ms);
  void (*get_stats)(void *ctx, neck_bus_stats_t *stats);
  bool (*estop_pending)(void *ctx);
} neck_servo_bus_ops_t;

typedef enum {
  NECK_STARTUP_CHECKING = 0,
  NECK_STARTUP_READY = 1,
  NECK_STARTUP_FAULT = 2
} neck_startup_state_t;

typedef enum {
  NECK_FAULT_NONE = 0,
  NECK_FAULT_STARTUP_TIMEOUT = 1,
  NECK_FAULT_OFF_UNCONFIRMED = 2,
  NECK_FAULT_UNEXPECTED_TORQUE = 3,
  NECK_FAULT_TURN_CLEAR_CONFIG = 4,
  NECK_FAULT_TURN_CLEAR_DRIFT = 5,
  NECK_FAULT_TURN_CLEAR_POSITION = 6,
  NECK_FAULT_TURN_CLEAR_REJECTED = 7,
  NECK_FAULT_TURN_CLEAR_NO_ACK = 8,
  NECK_FAULT_OFFLINE = 9,
  NECK_FAULT_FEEDBACK_INVALID = 10,
  NECK_FAULT_MOTION_RANGE = 11,
  NECK_FAULT_BOOT_MOTION = 12,
  NECK_FAULT_JAM = 13,
  NECK_FAULT_COMMAND_TIMEOUT = 14,
  NECK_FAULT_ENABLE_FAIL = 15,
  NECK_FAULT_MOTION_TX = 16,
  NECK_FAULT_CALIBRATION_TORQUE = 17
} neck_fault_code_t;

typedef enum {
  NECK_OP_ENABLE = 1,
  NECK_OP_DISABLE = 2,
  NECK_OP_SCAN = 3,
  NECK_OP_CLEAR_FAULT = 4,
  NECK_OP_OFFSET_GET = 5,
  NECK_OP_OFFSET_SET = 6,
  NECK_OP_OFFSET_WRITE_RAW = 7,
  NECK_OP_OFFSET_CALIBRATE = 8,
  NECK_OP_STATUS_SINGLE = 9,
  NECK_OP_PING = 10,
  NECK_OP_READ_REG = 11
} neck_service_op_t;

typedef enum {
  NECK_CAL_MODE_UNLOAD_0X0B = 0,
  NECK_CAL_MODE_HOLD_0X28_128 = 1
} neck_cal_mode_t;

#define NECK_SRV_FLAG_HAS_REFERENCE 1U
#define NECK_SRV_FLAG_CONFIRM_HOLD_CAL 2U
#define NECK_SRV_FLAG_ASYNC 4U

typedef enum {
  NECK_SRV_STATUS_OK = 0,
  NECK_SRV_STATUS_ACCEPTED = 1,
  NECK_SRV_STATUS_BAD_ARGUMENT = 2,
  NECK_SRV_STATUS_BUSY = 3,
  NECK_SRV_STATUS_FORBIDDEN = 4,
  NECK_SRV_STATUS_TIMEOUT = 5,
  NECK_SRV_STATUS_FAILED = 6,
  NECK_SRV_STATUS_NOT_SUPPORTED = 7
} neck_service_status_t;

typedef struct {
  uint8_t detected;
  uint8_t online;
  uint8_t safe_enabled;
  uint8_t position_valid;
  uint8_t moving;
  uint8_t miss_count;
  uint8_t boot_reported;
  uint8_t jam_reported;
  uint8_t command_active;
  uint8_t stall_samples;
  uint8_t torque_unknown;
  uint8_t current_valid;
  uint8_t checked;
  uint8_t hold_pending;
  uint8_t released;
  uint8_t servo_error;
  uint16_t position;
  uint16_t min_position;
  uint16_t max_position;
  uint16_t target_position;
  int16_t current;
  uint16_t previous_error;
  uint16_t min_error;
  uint32_t boot_motion_sum;
  uint32_t command_time_ms;
  uint32_t last_progress_ms;
  uint32_t last_probe_ms;
  uint32_t position_time_ms;
} neck_servo_axis_t;

typedef struct {
  uint16_t minimum;
  uint16_t maximum;
  uint16_t offset_raw;
  uint8_t secondary;
  uint8_t phase;
} neck_position_config_t;

typedef struct {
  neck_position_config_t config;
  uint16_t reference_angle;
  uint8_t attempts;
  bool verify_pending;
  bool fallback_eligible;
  neck_bus_result_t result;
} neck_boot_turn_clear_t;

typedef struct {
  neck_servo_bus_ops_t bus;
  neck_servo_axis_t axes[NECK_SERVO_AXES];
  neck_boot_turn_clear_t boot_turn_clear[NECK_SERVO_AXES];
  uint8_t boot_turn_clear_verified;
  uint8_t boot_turn_clear_no_ack;
  bool boot_turn_clear_closed;
  uint8_t detected_count;
  uint8_t online_count;
  uint8_t scan_id;
  uint8_t scan_pass;
  uint8_t monitor_cursor;
  uint8_t discovery_cursor;
  bool scan_active;
  uint32_t startup_deadline_ms;
  uint32_t boot_guard_deadline_ms;
  bool boot_guard_armed;
  uint8_t unconfirmed_mask;
  uint8_t fault_axis;
  neck_fault_code_t fault_code;
  bool fault_latched;
  neck_startup_state_t startup_state;
  uint32_t startup_epoch;
  uint32_t next_scan_ms;
  uint32_t next_monitor_ms;
  uint32_t next_discovery_ms;
  uint32_t bus_tx_errors;
  uint32_t bus_timeouts;
  uint32_t bus_bad_replies;
  bool estop_requested;
  bool initialized;
} neck_servo_core_t;

typedef struct {
  uint8_t axis_mask;
  int16_t position_raw[NECK_SERVO_AXES];
  uint16_t speed[NECK_SERVO_AXES];
  uint8_t acceleration[NECK_SERVO_AXES];
  uint16_t torque_limit[NECK_SERVO_AXES];
} neck_servo_motion_cmd_t;

typedef struct {
  uint8_t op;
  uint8_t servo_id;
  uint8_t axis_mask;
  uint8_t mode;
  uint8_t flags;
  int16_t value;
  uint16_t raw_value;
  uint8_t reg_address;
  uint8_t reg_length;
} neck_servo_service_req_t;

typedef struct {
  uint8_t status;
  uint8_t startup_state;
  uint8_t fault_axis;
  uint8_t fault_code;
  uint8_t enabled_mask;
  uint8_t unconfirmed_mask;
  int16_t value;
  uint16_t raw_value;
  int16_t position_raw;
  int16_t speed_raw;
  int16_t load_raw;
  uint8_t voltage_0p1v;
  uint8_t temperature_c;
  uint8_t servo_error;
  uint8_t reg_length;
  uint8_t reg_data[NECK_SERVO_READ_DATA_MAX];
} neck_servo_service_res_t;

typedef struct {
  uint32_t tick_ms;
  uint8_t startup_state;
  uint32_t startup_epoch;
  uint8_t fault_axis;
  uint8_t fault_code;
  bool fault_latched;
  uint8_t detected_mask;
  uint8_t online_mask;
  uint8_t checked_mask;
  uint8_t enabled_mask;
  uint8_t position_valid_mask;
  uint8_t current_valid_mask;
  uint8_t moving_mask;
  uint8_t torque_unknown_mask;
  uint8_t released_mask;
  uint8_t clear_no_ack_mask;
  int16_t position_raw[NECK_SERVO_AXES];
  int16_t target_raw[NECK_SERVO_AXES];
  int16_t current_raw[NECK_SERVO_AXES];
  uint16_t position_age_ms[NECK_SERVO_AXES];
  uint8_t servo_error[NECK_SERVO_AXES];
  uint32_t bus_tx_errors;
  uint32_t bus_timeouts;
  uint32_t bus_bad_replies;
  uint32_t uart_rx_overflows;
  uint32_t uart_errors;
} neck_servo_state_snapshot_t;

void neck_servo_core_init(
    neck_servo_core_t *core, const neck_servo_bus_ops_t *bus);
void neck_servo_core_request_estop(neck_servo_core_t *core);
void neck_servo_core_tick(neck_servo_core_t *core);
bool neck_servo_core_apply_motion(
    neck_servo_core_t *core, const neck_servo_motion_cmd_t *cmd);
void neck_servo_core_execute_service(
    neck_servo_core_t *core, const neck_servo_service_req_t *req,
    neck_servo_service_res_t *res);
void neck_servo_core_copy_state(
    const neck_servo_core_t *core, neck_servo_state_snapshot_t *out);
// 判定颈部快照是否存在已使能或已发现轴的未知力矩（用于断链急停与使能状态汇报）。
bool neck_servo_snapshot_has_active_torque(
    const neck_servo_state_snapshot_t *snap);
// 判定颈部快照是否允许进入 DFU：须已完成开机自检且无激活/已发现轴的未知力矩；
// 未接颈部舵机（detected_mask == 0）自检结束后放行，避免永久锁死 USB 软跳 DFU。
bool neck_servo_snapshot_is_safe_for_dfu(
    const neck_servo_state_snapshot_t *snap);

#ifdef __cplusplus
}
#endif

#endif // NECK_SERVO_CORE_H

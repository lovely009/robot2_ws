#ifndef NECK_SERVO_PROTOCOL_H
#define NECK_SERVO_PROTOCOL_H

// HLS3640M / 飞特串行总线舵机纯 C 协议编解码与流式状态包重同步解析器。
// 零 HAL / FreeRTOS 依赖，供固件与宿主单元测试共用。

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NECK_SERVO_ID_MAX 253U
#define NECK_SERVO_BROADCAST_ID 254U
#define NECK_SERVO_POSITION_MIN (-32767)
#define NECK_SERVO_POSITION_MAX 32767
#define NECK_SERVO_SPEED_MAX 1000U
#define NECK_SERVO_TORQUE_MAX 1000U
#define NECK_SERVO_GROUP_MAX 28U
#define NECK_SERVO_WRITE_DATA_MAX 15U
#define NECK_SERVO_READ_DATA_MAX 15U
#define NECK_SERVO_FRAME_MAX_BYTES 232U
#define NECK_SERVO_STATUS_MAX_BYTES (NECK_SERVO_READ_DATA_MAX + 6U)

#define NECK_SERVO_REG_SECONDARY_ID 7U
#define NECK_SERVO_REG_MIN_ANGLE 9U
#define NECK_SERVO_REG_PHASE 18U
#define NECK_SERVO_REG_RESOLUTION 30U
/* HLS 内存表 0x1F/0x20：位置偏移，2 字节，bit15 为方向，量程 -4095..4095（0.087°/LSB）。 */
#define NECK_SERVO_REG_OFFSET_L 31U
#define NECK_SERVO_REG_OFFSET_H 32U
#define NECK_SERVO_OFFSET_MIN (-4095)
#define NECK_SERVO_OFFSET_MAX 4095
#define NECK_SERVO_REG_TORQUE_ENABLE 40U
#define NECK_SERVO_REG_ACCELERATION 41U
#define NECK_SERVO_REG_GOAL_POSITION_L 42U
#define NECK_SERVO_REG_GOAL_TORQUE_L 44U
#define NECK_SERVO_REG_GOAL_SPEED_L 46U
#define NECK_SERVO_REG_TORQUE_LIMIT_L 48U
#define NECK_SERVO_REG_LOCK 55U
#define NECK_SERVO_REG_PRESENT_POSITION_L 56U
#define NECK_SERVO_REG_PRESENT_SPEED_L 58U
#define NECK_SERVO_REG_PRESENT_LOAD_L 60U
#define NECK_SERVO_REG_PRESENT_VOLTAGE 62U
#define NECK_SERVO_REG_PRESENT_TEMPERATURE 63U
#define NECK_SERVO_REG_STATUS 65U
#define NECK_SERVO_REG_MOVING 66U
#define NECK_SERVO_REG_PRESENT_CURRENT_L 69U

#define NECK_SERVO_ENCODER_ERROR_BIT (1U << 1)
#define NECK_SERVO_TORQUE_HOLD_CAL_VALUE 128U

typedef enum {
  NECK_SERVO_PROTO_OK = 0,
  NECK_SERVO_PROTO_ERROR_NULL,
  NECK_SERVO_PROTO_ERROR_ID,
  NECK_SERVO_PROTO_ERROR_RANGE,
  NECK_SERVO_PROTO_ERROR_COUNT,
  NECK_SERVO_PROTO_ERROR_FRAME_TOO_LONG,
  NECK_SERVO_PROTO_ERROR_HEADER,
  NECK_SERVO_PROTO_ERROR_LENGTH,
  NECK_SERVO_PROTO_ERROR_CHECKSUM,
  NECK_SERVO_PROTO_ERROR_REPLY_ID,
  NECK_SERVO_PROTO_ERROR_DEVICE
} neck_servo_protocol_result_t;

typedef struct {
  uint16_t length;
  uint8_t expects_reply;
  uint8_t reply_data_length;
  uint8_t target_id;
  uint8_t data[NECK_SERVO_FRAME_MAX_BYTES];
} neck_servo_frame_t;

typedef struct {
  uint8_t id;
  uint8_t acceleration;
  int16_t position;
  uint16_t speed;
  uint16_t torque;
} neck_servo_motion_t;

typedef struct {
  uint8_t id;
  uint8_t servo_error;
  uint8_t data_length;
  uint8_t data[NECK_SERVO_READ_DATA_MAX];
} neck_servo_status_packet_t;

typedef struct {
  uint8_t buffer[NECK_SERVO_STATUS_MAX_BYTES * 2U];
  uint16_t used;
  uint8_t expected_id;
  uint8_t expected_data_length;
  uint32_t resync_bytes;
  uint32_t checksum_errors;
  uint32_t length_errors;
  uint32_t id_errors;
} neck_servo_rx_parser_t;

neck_servo_protocol_result_t neck_servo_build_ping(
    uint8_t id, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_read(
    uint8_t id, uint8_t address, uint8_t length, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_write(
    uint8_t id, uint8_t address, const uint8_t *data, uint8_t length,
    neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_torque(
    uint8_t id, bool enable, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_torque_hold_calibrate(
    uint8_t id, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_move(
    const neck_servo_motion_t *motion, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_move_fast(
    const neck_servo_motion_t *motion, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_move_list(
    const neck_servo_motion_t *motions, uint8_t count, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_position_list(
    const uint8_t *ids, const int16_t *positions, uint8_t count,
    neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_torque_limit(
    uint8_t id, uint16_t limit, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_offset_read(
    uint8_t id, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_offset_write(
    uint8_t id, int16_t offset, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_lock(
    uint8_t id, bool lock, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_clear_turns(
    uint8_t id, neck_servo_frame_t *frame);
neck_servo_protocol_result_t neck_servo_build_calibrate(
    uint8_t id, neck_servo_frame_t *frame);

uint16_t neck_servo_encode_offset(int16_t offset);
int16_t neck_servo_decode_offset(uint16_t encoded);
uint16_t neck_servo_encode_position(int16_t position);
int16_t neck_servo_decode_signed(uint16_t encoded);
int16_t neck_servo_decode_load(uint16_t encoded);

neck_servo_protocol_result_t neck_servo_parse_status(
    const uint8_t *data, uint16_t length, uint8_t expected_id,
    uint8_t expected_data_length, neck_servo_status_packet_t *status);

void neck_servo_rx_parser_init(
    neck_servo_rx_parser_t *parser, uint8_t expected_id,
    uint8_t expected_data_length);
bool neck_servo_rx_parser_feed(
    neck_servo_rx_parser_t *parser, uint8_t byte,
    neck_servo_status_packet_t *out_status,
    neck_servo_protocol_result_t *out_result);

#ifdef __cplusplus
}
#endif

#endif // NECK_SERVO_PROTOCOL_H

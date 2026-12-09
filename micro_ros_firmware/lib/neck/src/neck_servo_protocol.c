#include "neck_servo_protocol.h"

#include <string.h>

#define NECK_PROTO_HEADER 0xFFU
#define NECK_PROTO_INST_PING 0x01U
#define NECK_PROTO_INST_READ 0x02U
#define NECK_PROTO_INST_WRITE 0x03U
#define NECK_PROTO_INST_CLEAR_TURNS 0x0AU
#define NECK_PROTO_INST_CAL 0x0BU
#define NECK_PROTO_INST_SYNC_WRITE 0x83U
#define NECK_PROTO_MOTION_BYTES 7U

static bool valid_id(uint8_t id) {
  return id <= NECK_SERVO_ID_MAX;
}

static uint8_t proto_checksum(const uint8_t *data, uint16_t length) {
  uint8_t sum = 0U;
  for (uint16_t i = 0U; i < length; ++i) {
    sum = (uint8_t)(sum + data[i]);
  }
  return (uint8_t)(~sum);
}

static void clear_frame(neck_servo_frame_t *frame) {
  if (frame != NULL) {
    memset(frame, 0, sizeof(*frame));
    frame->target_id = NECK_SERVO_BROADCAST_ID;
  }
}

static neck_servo_protocol_result_t build_instruction(
    uint8_t id, uint8_t instruction, const uint8_t *parameters,
    uint8_t parameter_length, uint8_t reply_data_length,
    neck_servo_frame_t *frame) {
  if (frame == NULL) {
    return NECK_SERVO_PROTO_ERROR_NULL;
  }
  clear_frame(frame);
  if (id > NECK_SERVO_BROADCAST_ID) {
    return NECK_SERVO_PROTO_ERROR_ID;
  }
  if (parameter_length != 0U && parameters == NULL) {
    return NECK_SERVO_PROTO_ERROR_NULL;
  }
  const uint16_t total = (uint16_t)parameter_length + 6U;
  if (total > NECK_SERVO_FRAME_MAX_BYTES) {
    return NECK_SERVO_PROTO_ERROR_FRAME_TOO_LONG;
  }
  frame->data[0] = NECK_PROTO_HEADER;
  frame->data[1] = NECK_PROTO_HEADER;
  frame->data[2] = id;
  frame->data[3] = (uint8_t)(parameter_length + 2U);
  frame->data[4] = instruction;
  if (parameter_length != 0U) {
    memcpy(&frame->data[5], parameters, parameter_length);
  }
  frame->data[total - 1U] = proto_checksum(&frame->data[2], (uint16_t)(total - 3U));
  frame->length = total;
  frame->expects_reply = (id == NECK_SERVO_BROADCAST_ID) ? 0U : 1U;
  frame->reply_data_length = reply_data_length;
  frame->target_id = id;
  return NECK_SERVO_PROTO_OK;
}

static neck_servo_protocol_result_t begin_sync(
    uint8_t address, uint8_t item_length, uint8_t count,
    neck_servo_frame_t *frame, uint16_t *offset) {
  if (frame == NULL || offset == NULL) {
    return NECK_SERVO_PROTO_ERROR_NULL;
  }
  clear_frame(frame);
  if (count == 0U || count > NECK_SERVO_GROUP_MAX) {
    return NECK_SERVO_PROTO_ERROR_COUNT;
  }
  const uint16_t parameter_length = (uint16_t)(2U + (uint16_t)count * ((uint16_t)item_length + 1U));
  const uint16_t total = parameter_length + 6U;
  if (parameter_length > 253U || total > NECK_SERVO_FRAME_MAX_BYTES) {
    return NECK_SERVO_PROTO_ERROR_FRAME_TOO_LONG;
  }
  frame->data[0] = NECK_PROTO_HEADER;
  frame->data[1] = NECK_PROTO_HEADER;
  frame->data[2] = NECK_SERVO_BROADCAST_ID;
  frame->data[3] = (uint8_t)(parameter_length + 2U);
  frame->data[4] = NECK_PROTO_INST_SYNC_WRITE;
  frame->data[5] = address;
  frame->data[6] = item_length;
  frame->length = total;
  frame->target_id = NECK_SERVO_BROADCAST_ID;
  *offset = 7U;
  return NECK_SERVO_PROTO_OK;
}

static void finish_sync(neck_servo_frame_t *frame) {
  frame->data[frame->length - 1U] = proto_checksum(
      &frame->data[2], (uint16_t)(frame->length - 3U));
}

uint16_t neck_servo_encode_position(int16_t position) {
  const int32_t value = position;
  return value < 0 ? (uint16_t)((uint16_t)(-value) | 0x8000U) : (uint16_t)value;
}

int16_t neck_servo_decode_signed(uint16_t encoded) {
  const int16_t value = (int16_t)(encoded & 0x7FFFU);
  return (encoded & 0x8000U) != 0U ? (int16_t)(-value) : value;
}

int16_t neck_servo_decode_load(uint16_t encoded) {
  const int16_t value = (int16_t)(encoded & 0x03FFU);
  return (encoded & 0x0400U) != 0U ? (int16_t)(-value) : value;
}

uint16_t neck_servo_encode_offset(int16_t offset) {
  /* HLS 内存表 0x1F：2 字节，bit15 = 方向，低 15 位 = 幅值（0..4095）。 */
  int32_t value = offset;
  if (value < 0) {
    value = -value;
  }
  if (value > 0x7FFF) {
    value = 0x7FFF;
  }
  return (uint16_t)((uint16_t)value | (offset < 0 ? 0x8000U : 0U));
}

int16_t neck_servo_decode_offset(uint16_t encoded) {
  const int16_t value = (int16_t)(encoded & 0x7FFFU);
  return (encoded & 0x8000U) != 0U ? (int16_t)(-value) : value;
}

static neck_servo_protocol_result_t validate_motion(
    int16_t position, uint16_t speed, uint16_t torque) {
  if (position < NECK_SERVO_POSITION_MIN ||
      speed > NECK_SERVO_SPEED_MAX ||
      torque > NECK_SERVO_TORQUE_MAX) {
    return NECK_SERVO_PROTO_ERROR_RANGE;
  }
  return NECK_SERVO_PROTO_OK;
}

static void pack_motion(uint8_t *data, const neck_servo_motion_t *motion) {
  const uint16_t position = neck_servo_encode_position(motion->position);
  data[0] = motion->acceleration;
  data[1] = (uint8_t)position;
  data[2] = (uint8_t)(position >> 8U);
  data[3] = (uint8_t)motion->torque;
  data[4] = (uint8_t)(motion->torque >> 8U);
  data[5] = (uint8_t)motion->speed;
  data[6] = (uint8_t)(motion->speed >> 8U);
}

neck_servo_protocol_result_t neck_servo_build_ping(
    uint8_t id, neck_servo_frame_t *frame) {
  if (!valid_id(id)) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_ID;
  }
  return build_instruction(id, NECK_PROTO_INST_PING, NULL, 0U, 0U, frame);
}

neck_servo_protocol_result_t neck_servo_build_read(
    uint8_t id, uint8_t address, uint8_t length, neck_servo_frame_t *frame) {
  if (!valid_id(id)) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_ID;
  }
  if (length == 0U || length > NECK_SERVO_READ_DATA_MAX) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_RANGE;
  }
  const uint8_t parameters[2] = {address, length};
  return build_instruction(id, NECK_PROTO_INST_READ, parameters, 2U, length, frame);
}

neck_servo_protocol_result_t neck_servo_build_write(
    uint8_t id, uint8_t address, const uint8_t *data, uint8_t length,
    neck_servo_frame_t *frame) {
  if (data == NULL || length == 0U || length > NECK_SERVO_WRITE_DATA_MAX) {
    clear_frame(frame);
    return (data == NULL) ? NECK_SERVO_PROTO_ERROR_NULL : NECK_SERVO_PROTO_ERROR_RANGE;
  }
  uint8_t parameters[NECK_SERVO_WRITE_DATA_MAX + 1U];
  parameters[0] = address;
  memcpy(&parameters[1], data, length);
  return build_instruction(
      id, NECK_PROTO_INST_WRITE, parameters, (uint8_t)(length + 1U), 0U, frame);
}

neck_servo_protocol_result_t neck_servo_build_torque(
    uint8_t id, bool enable, neck_servo_frame_t *frame) {
  const uint8_t value = enable ? 1U : 0U;
  return neck_servo_build_write(
      id, NECK_SERVO_REG_TORQUE_ENABLE, &value, 1U, frame);
}

neck_servo_protocol_result_t neck_servo_build_torque_hold_calibrate(
    uint8_t id, neck_servo_frame_t *frame) {
  if (!valid_id(id)) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_ID;
  }
  const uint8_t value = NECK_SERVO_TORQUE_HOLD_CAL_VALUE;
  return neck_servo_build_write(
      id, NECK_SERVO_REG_TORQUE_ENABLE, &value, 1U, frame);
}

neck_servo_protocol_result_t neck_servo_build_offset_read(
    uint8_t id, neck_servo_frame_t *frame) {
  return neck_servo_build_read(id, NECK_SERVO_REG_OFFSET_L, 2U, frame);
}

neck_servo_protocol_result_t neck_servo_build_offset_write(
    uint8_t id, int16_t offset, neck_servo_frame_t *frame) {
  if (offset < NECK_SERVO_OFFSET_MIN || offset > NECK_SERVO_OFFSET_MAX) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_RANGE;
  }
  const uint16_t encoded = neck_servo_encode_offset(offset);
  const uint8_t data[2] = {(uint8_t)encoded, (uint8_t)(encoded >> 8U)};
  return neck_servo_build_write(
      id, NECK_SERVO_REG_OFFSET_L, data, sizeof(data), frame);
}

neck_servo_protocol_result_t neck_servo_build_lock(
    uint8_t id, bool lock, neck_servo_frame_t *frame) {
  const uint8_t value = lock ? 1U : 0U;
  return neck_servo_build_write(id, NECK_SERVO_REG_LOCK, &value, 1U, frame);
}

neck_servo_protocol_result_t neck_servo_build_clear_turns(
    uint8_t id, neck_servo_frame_t *frame) {
  if (!valid_id(id)) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_ID;
  }
  return build_instruction(id, NECK_PROTO_INST_CLEAR_TURNS, NULL, 0U, 0U, frame);
}

neck_servo_protocol_result_t neck_servo_build_calibrate(
    uint8_t id, neck_servo_frame_t *frame) {
  if (!valid_id(id)) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_ID;
  }
  return build_instruction(id, NECK_PROTO_INST_CAL, NULL, 0U, 0U, frame);
}

neck_servo_protocol_result_t neck_servo_build_move(
    const neck_servo_motion_t *motion, neck_servo_frame_t *frame) {
  if (motion == NULL || !valid_id(motion->id)) {
    clear_frame(frame);
    return motion == NULL ? NECK_SERVO_PROTO_ERROR_NULL : NECK_SERVO_PROTO_ERROR_ID;
  }
  const neck_servo_protocol_result_t result = validate_motion(
      motion->position, motion->speed, motion->torque);
  if (result != NECK_SERVO_PROTO_OK) {
    clear_frame(frame);
    return result;
  }
  uint8_t data[NECK_PROTO_MOTION_BYTES];
  pack_motion(data, motion);
  return neck_servo_build_write(
      motion->id, NECK_SERVO_REG_ACCELERATION, data, sizeof(data), frame);
}

neck_servo_protocol_result_t neck_servo_build_move_list(
    const neck_servo_motion_t *motions, uint8_t count,
    neck_servo_frame_t *frame) {
  if (motions == NULL || frame == NULL) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_NULL;
  }
  if (count == 0U || count > NECK_SERVO_GROUP_MAX) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_COUNT;
  }
  for (uint8_t i = 0U; i < count; ++i) {
    if (!valid_id(motions[i].id)) {
      clear_frame(frame);
      return NECK_SERVO_PROTO_ERROR_ID;
    }
    const neck_servo_protocol_result_t result = validate_motion(
        motions[i].position, motions[i].speed, motions[i].torque);
    if (result != NECK_SERVO_PROTO_OK) {
      clear_frame(frame);
      return result;
    }
  }
  uint16_t offset = 0U;
  const neck_servo_protocol_result_t result = begin_sync(
      NECK_SERVO_REG_ACCELERATION, NECK_PROTO_MOTION_BYTES, count, frame, &offset);
  if (result != NECK_SERVO_PROTO_OK) {
    return result;
  }
  for (uint8_t i = 0U; i < count; ++i) {
    frame->data[offset] = motions[i].id;
    pack_motion(&frame->data[offset + 1U], &motions[i]);
    offset = (uint16_t)(offset + 8U);
  }
  finish_sync(frame);
  return NECK_SERVO_PROTO_OK;
}

neck_servo_protocol_result_t neck_servo_build_move_fast(
    const neck_servo_motion_t *motion, neck_servo_frame_t *frame) {
  return neck_servo_build_move_list(motion, 1U, frame);
}

neck_servo_protocol_result_t neck_servo_build_position_list(
    const uint8_t *ids, const int16_t *positions, uint8_t count,
    neck_servo_frame_t *frame) {
  if (ids == NULL || positions == NULL || frame == NULL) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_NULL;
  }
  if (count == 0U || count > NECK_SERVO_GROUP_MAX) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_COUNT;
  }
  for (uint8_t i = 0U; i < count; ++i) {
    if (!valid_id(ids[i]) || positions[i] < NECK_SERVO_POSITION_MIN) {
      clear_frame(frame);
      return !valid_id(ids[i]) ? NECK_SERVO_PROTO_ERROR_ID : NECK_SERVO_PROTO_ERROR_RANGE;
    }
  }
  uint16_t offset = 0U;
  const neck_servo_protocol_result_t result = begin_sync(
      NECK_SERVO_REG_GOAL_POSITION_L, 2U, count, frame, &offset);
  if (result != NECK_SERVO_PROTO_OK) {
    return result;
  }
  for (uint8_t i = 0U; i < count; ++i) {
    const uint16_t position = neck_servo_encode_position(positions[i]);
    frame->data[offset++] = ids[i];
    frame->data[offset++] = (uint8_t)position;
    frame->data[offset++] = (uint8_t)(position >> 8U);
  }
  finish_sync(frame);
  return NECK_SERVO_PROTO_OK;
}

neck_servo_protocol_result_t neck_servo_build_torque_limit(
    uint8_t id, uint16_t limit, neck_servo_frame_t *frame) {
  if (limit > NECK_SERVO_TORQUE_MAX) {
    clear_frame(frame);
    return NECK_SERVO_PROTO_ERROR_RANGE;
  }
  const uint8_t data[2] = {(uint8_t)limit, (uint8_t)(limit >> 8U)};
  return neck_servo_build_write(
      id, NECK_SERVO_REG_TORQUE_LIMIT_L, data, 2U, frame);
}

neck_servo_protocol_result_t neck_servo_parse_status(
    const uint8_t *data, uint16_t length, uint8_t expected_id,
    uint8_t expected_data_length, neck_servo_status_packet_t *status) {
  if (data == NULL || status == NULL) {
    return NECK_SERVO_PROTO_ERROR_NULL;
  }
  if (!valid_id(expected_id) || expected_data_length > NECK_SERVO_READ_DATA_MAX) {
    return NECK_SERVO_PROTO_ERROR_RANGE;
  }
  const uint16_t expected = (uint16_t)expected_data_length + 6U;
  if (length < 6U || length != expected ||
      data[3] != (uint8_t)(expected_data_length + 2U)) {
    return NECK_SERVO_PROTO_ERROR_LENGTH;
  }
  if (data[0] != NECK_PROTO_HEADER || data[1] != NECK_PROTO_HEADER) {
    return NECK_SERVO_PROTO_ERROR_HEADER;
  }
  if (data[2] != expected_id) {
    return NECK_SERVO_PROTO_ERROR_REPLY_ID;
  }
  if (proto_checksum(&data[2], (uint16_t)(length - 3U)) != data[length - 1U]) {
    return NECK_SERVO_PROTO_ERROR_CHECKSUM;
  }
  status->id = data[2];
  status->servo_error = data[4];
  status->data_length = expected_data_length;
  if (expected_data_length != 0U) {
    memcpy(status->data, &data[5], expected_data_length);
  }
  return status->servo_error == 0U ? NECK_SERVO_PROTO_OK : NECK_SERVO_PROTO_ERROR_DEVICE;
}

void neck_servo_rx_parser_init(
    neck_servo_rx_parser_t *parser, uint8_t expected_id,
    uint8_t expected_data_length) {
  if (parser == NULL) {
    return;
  }
  memset(parser, 0, sizeof(*parser));
  parser->expected_id = expected_id;
  parser->expected_data_length = expected_data_length;
}

static void parser_discard(neck_servo_rx_parser_t *parser, uint16_t count) {
  if (count >= parser->used) {
    parser->resync_bytes += parser->used;
    parser->used = 0U;
    return;
  }
  memmove(parser->buffer, &parser->buffer[count], (size_t)(parser->used - count));
  parser->used = (uint16_t)(parser->used - count);
  parser->resync_bytes += count;
}

bool neck_servo_rx_parser_feed(
    neck_servo_rx_parser_t *parser, uint8_t byte,
    neck_servo_status_packet_t *out_status,
    neck_servo_protocol_result_t *out_result) {
  if (parser == NULL || out_status == NULL) {
    return false;
  }
  if (parser->used >= sizeof(parser->buffer)) {
    parser_discard(parser, 1U);
  }
  parser->buffer[parser->used++] = byte;

  while (parser->used > 0U) {
    if (parser->buffer[0] != NECK_PROTO_HEADER) {
      uint16_t pos = 1U;
      while (pos < parser->used && parser->buffer[pos] != NECK_PROTO_HEADER) {
        ++pos;
      }
      parser_discard(parser, pos);
      continue;
    }
    if (parser->used < 2U) {
      return false;
    }
    if (parser->buffer[1] != NECK_PROTO_HEADER) {
      parser_discard(parser, 2U);
      continue;
    }
    if (parser->used < 4U) {
      return false;
    }

    const uint8_t id = parser->buffer[2];
    const uint8_t len_field = parser->buffer[3];
    if (id > NECK_SERVO_ID_MAX) {
      ++parser->id_errors;
      parser_discard(parser, 1U);
      continue;
    }
    if (valid_id(parser->expected_id) && id != parser->expected_id) {
      ++parser->id_errors;
      parser_discard(parser, 1U);
      continue;
    }
    if (len_field < 2U || len_field > (uint8_t)(NECK_SERVO_READ_DATA_MAX + 2U) ||
        (parser->expected_data_length <= NECK_SERVO_READ_DATA_MAX &&
         len_field != (uint8_t)(parser->expected_data_length + 2U))) {
      ++parser->length_errors;
      parser_discard(parser, 1U);
      continue;
    }

    const uint16_t total_len = (uint16_t)len_field + 4U;
    if (parser->used < total_len) {
      return false;
    }

    const uint8_t parse_id = valid_id(parser->expected_id) ? parser->expected_id : id;
    const neck_servo_protocol_result_t parsed = neck_servo_parse_status(
        parser->buffer, total_len, parse_id, (uint8_t)(len_field - 2U), out_status);
    if (parsed == NECK_SERVO_PROTO_OK || parsed == NECK_SERVO_PROTO_ERROR_DEVICE) {
      if (out_result != NULL) {
        *out_result = parsed;
      }
      memmove(parser->buffer, &parser->buffer[total_len],
              (size_t)(parser->used - total_len));
      parser->used = (uint16_t)(parser->used - total_len);
      return true;
    }

    if (parsed == NECK_SERVO_PROTO_ERROR_CHECKSUM) {
      ++parser->checksum_errors;
    } else if (parsed == NECK_SERVO_PROTO_ERROR_LENGTH) {
      ++parser->length_errors;
    } else if (parsed == NECK_SERVO_PROTO_ERROR_REPLY_ID) {
      ++parser->id_errors;
    }
    parser_discard(parser, 1U);
  }
  return false;
}

#include "neck_servo_protocol.h"

#include <cassert>
#include <cstdint>
#include <vector>

static uint8_t compute_checksum(const uint8_t *data, size_t total_len) {
  uint8_t sum = 0U;
  for (size_t i = 2U; i + 1U < total_len; ++i) {
    sum = static_cast<uint8_t>(sum + data[i]);
  }
  return static_cast<uint8_t>(~sum);
}

static std::vector<uint8_t> make_status_packet(
    uint8_t id, uint8_t err, const std::vector<uint8_t> &params) {
  std::vector<uint8_t> pkt;
  pkt.push_back(0xFFU);
  pkt.push_back(0xFFU);
  pkt.push_back(id);
  pkt.push_back(static_cast<uint8_t>(params.size() + 2U));
  pkt.push_back(err);
  pkt.insert(pkt.end(), params.begin(), params.end());
  uint8_t sum = 0U;
  for (size_t i = 2U; i < pkt.size(); ++i) {
    sum = static_cast<uint8_t>(sum + pkt[i]);
  }
  pkt.push_back(static_cast<uint8_t>(~sum));
  return pkt;
}

static void test_offset_and_signed_codecs() {
  const int16_t samples[] = {0, 1, -1, 123, -123, 2047, -2047, 4095, -4095};
  for (int16_t value : samples) {
    const uint16_t encoded = neck_servo_encode_offset(value);
    if (value < 0) {
      assert((encoded & 0x8000U) != 0U);
      assert((encoded & 0x0FFFU) == static_cast<uint16_t>(-value));
    } else {
      assert((encoded & 0x8000U) == 0U);
      assert(encoded == static_cast<uint16_t>(value));
    }
    assert(neck_servo_decode_offset(encoded) == value);
  }

  assert(neck_servo_decode_signed(neck_servo_encode_position(0)) == 0);
  assert(neck_servo_decode_signed(neck_servo_encode_position(2048)) == 2048);
  assert(neck_servo_decode_signed(neck_servo_encode_position(-1024)) == -1024);

  assert(neck_servo_decode_load(0x0064U) == 100);
  assert(neck_servo_decode_load(0x0464U) == -100);
}

static void test_frame_builders_and_validation() {
  neck_servo_frame_t frame{};

  assert(neck_servo_build_ping(1U, &frame) == NECK_SERVO_PROTO_OK);
  assert(frame.length == 6U);
  assert(frame.expects_reply == 1U);
  assert(frame.reply_data_length == 0U);
  assert(frame.data[2] == 1U);
  assert(frame.data[4] == 0x01U);
  assert(frame.data[5] == compute_checksum(frame.data, frame.length));

  assert(neck_servo_build_ping(NECK_SERVO_BROADCAST_ID, &frame) ==
         NECK_SERVO_PROTO_ERROR_ID);
  assert(neck_servo_build_torque(NECK_SERVO_BROADCAST_ID, false, &frame) ==
         NECK_SERVO_PROTO_OK);
  assert(frame.expects_reply == 0U);

  assert(neck_servo_build_read(2U, NECK_SERVO_REG_OFFSET_L, 2U, &frame) ==
         NECK_SERVO_PROTO_OK);
  assert(frame.length == 8U);
  assert(frame.reply_data_length == 2U);
  assert(frame.data[5] == NECK_SERVO_REG_OFFSET_L);
  assert(frame.data[6] == 2U);
  assert(frame.data[7] == compute_checksum(frame.data, frame.length));
  assert(neck_servo_build_read(NECK_SERVO_BROADCAST_ID, 0U, 2U, &frame) ==
         NECK_SERVO_PROTO_ERROR_ID);

  assert(neck_servo_build_torque_hold_calibrate(3U, &frame) ==
         NECK_SERVO_PROTO_OK);
  assert(frame.data[4] == 0x03U);
  assert(frame.data[5] == NECK_SERVO_REG_TORQUE_ENABLE);
  assert(frame.data[6] == NECK_SERVO_TORQUE_HOLD_CAL_VALUE);
  assert(frame.data[7] == compute_checksum(frame.data, frame.length));

  assert(neck_servo_build_clear_turns(4U, &frame) == NECK_SERVO_PROTO_OK);
  assert(frame.data[4] == 0x0AU);
  assert(neck_servo_build_calibrate(4U, &frame) == NECK_SERVO_PROTO_OK);
  assert(frame.data[4] == 0x0BU);

  neck_servo_motion_t motions[2]{};
  motions[0] = {1U, 100U, 2048, 400U, 800U};
  motions[1] = {2U, 120U, 2560, 500U, 980U};
  assert(neck_servo_build_move_list(motions, 2U, &frame) == NECK_SERVO_PROTO_OK);
  assert(frame.expects_reply == 0U);
  assert(frame.data[2] == NECK_SERVO_BROADCAST_ID);
  assert(frame.data[4] == 0x83U);
  assert(frame.data[5] == NECK_SERVO_REG_ACCELERATION);
  assert(frame.data[6] == 7U);
  assert(frame.data[frame.length - 1U] ==
         compute_checksum(frame.data, frame.length));

  motions[0].speed = NECK_SERVO_SPEED_MAX + 1U;
  assert(neck_servo_build_move(&motions[0], &frame) ==
         NECK_SERVO_PROTO_ERROR_RANGE);
  assert(neck_servo_build_move_list(motions, 0U, &frame) ==
         NECK_SERVO_PROTO_ERROR_COUNT);
}

static void test_streaming_parser_resync() {
  neck_servo_rx_parser_t parser{};
  neck_servo_status_packet_t status{};
  neck_servo_protocol_result_t result = NECK_SERVO_PROTO_OK;

  neck_servo_rx_parser_init(&parser, 1U, 2U);

  // Prefix noise containing false headers, wrong ID, wrong length, and bad CRC
  std::vector<uint8_t> stream = {
      0x12U, 0xFFU, 0x05U,              // single byte + broken header
      0xFFU, 0xFFU, 0x02U, 0x04U,       // wrong servo ID (2 instead of 1)
      0xFFU, 0xFFU, 0x01U, 0x09U,       // unexpected payload length (7 != 2)
      0xFFU, 0xFFU, 0x01U, 0x04U, 0x00U, 0x00U, 0x08U, 0x00U  // wrong checksum
  };
  const auto valid_pkt = make_status_packet(1U, 0x00U, {0x34U, 0x12U});
  stream.insert(stream.end(), valid_pkt.begin(), valid_pkt.end());

  bool got = false;
  for (uint8_t byte : stream) {
    if (neck_servo_rx_parser_feed(&parser, byte, &status, &result)) {
      got = true;
      break;
    }
  }
  assert(got);
  assert(result == NECK_SERVO_PROTO_OK);
  assert(status.id == 1U);
  assert(status.data_length == 2U);
  assert(status.data[0] == 0x34U && status.data[1] == 0x12U);
  assert(parser.resync_bytes > 0U);
  assert(parser.id_errors >= 1U);
  assert(parser.length_errors >= 1U);
  assert(parser.checksum_errors >= 1U);
  assert(parser.used == 0U);

  // Device status error flag propagates NECK_SERVO_PROTO_ERROR_DEVICE
  neck_servo_rx_parser_init(&parser, 3U, 0U);
  const auto err_pkt = make_status_packet(3U, NECK_SERVO_ENCODER_ERROR_BIT, {});
  got = false;
  for (uint8_t byte : err_pkt) {
    if (neck_servo_rx_parser_feed(&parser, byte, &status, &result)) {
      got = true;
    }
  }
  assert(got);
  assert(result == NECK_SERVO_PROTO_ERROR_DEVICE);
  assert(status.id == 3U);
  assert((status.servo_error & NECK_SERVO_ENCODER_ERROR_BIT) != 0U);
}

int main() {
  test_offset_and_signed_codecs();
  test_frame_builders_and_validation();
  test_streaming_parser_resync();
  return 0;
}

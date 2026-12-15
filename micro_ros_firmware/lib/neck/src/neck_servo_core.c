#include "neck_servo_core.h"

#include <string.h>

#define HLS_REG_SECONDARY_ID NECK_SERVO_REG_SECONDARY_ID
#define HLS_REG_MIN_ANGLE NECK_SERVO_REG_MIN_ANGLE
#define HLS_REG_PHASE NECK_SERVO_REG_PHASE
#define HLS_REG_RESOLUTION NECK_SERVO_REG_RESOLUTION
#define HLS_STATUS_REGISTER NECK_SERVO_REG_STATUS
#define HLS_ENCODER_ERROR NECK_SERVO_ENCODER_ERROR_BIT
#define ALL_AXES_MASK ((uint8_t)((1U << NECK_SERVO_AXES) - 1U))

static bool expected_id(uint8_t id) {
  return id >= 1U && id <= NECK_SERVO_AXES;
}

static uint8_t axis_bit(uint8_t id) {
  return expected_id(id) ? (uint8_t)(1U << (id - 1U)) : 0U;
}

static uint32_t bus_now_ms(const neck_servo_core_t *core) {
  return core->bus.now_ms != NULL ? core->bus.now_ms(core->bus.ctx) : 0U;
}

static bool bus_estop_pending(const neck_servo_core_t *core) {
  return core->bus.estop_pending != NULL &&
         core->bus.estop_pending(core->bus.ctx);
}

static void bus_delay_ms(const neck_servo_core_t *core, uint32_t ms) {
  if (core->bus.delay_ms == NULL || ms == 0U) {
    return;
  }
  if (core->bus.estop_pending != NULL) {
    for (uint32_t i = 0U; i < ms; ++i) {
      if (bus_estop_pending(core)) {
        return;
      }
      core->bus.delay_ms(core->bus.ctx, 1U);
    }
    return;
  }
  core->bus.delay_ms(core->bus.ctx, ms);
}

static uint16_t get16(const uint8_t *data) {
  return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static int32_t abs32(int32_t value) {
  return value < 0 ? -value : value;
}

static uint16_t position_modulo(int16_t position) {
  int32_t value = position % 4096;
  if (value < 0) {
    value += 4096;
  }
  return (uint16_t)value;
}

static uint16_t position_distance(int16_t a, int16_t b) {
  return (uint16_t)abs32((int32_t)a - (int32_t)b);
}

static bool single_turn(int16_t position) {
  return position >= 0 && position <= 4095;
}

static bool position_in_limits(const neck_servo_axis_t *axis, int16_t position) {
  return single_turn(position) &&
         (uint16_t)position >= axis->min_position &&
         (uint16_t)position <= axis->max_position;
}

static bool position_fresh(const neck_servo_axis_t *axis, uint32_t now) {
  return axis->online != 0U && axis->position_valid != 0U &&
         (uint32_t)(now - axis->position_time_ms) <= NECK_SERVO_POSITION_MAX_AGE_MS;
}

static void remember_position(neck_servo_core_t *core, uint8_t id, int16_t position) {
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  axis->position = (uint16_t)position;
  axis->position_time_ms = bus_now_ms(core);
  axis->position_valid = 1U;
}

static void set_startup_state(
    neck_servo_core_t *core, neck_startup_state_t state,
    uint8_t axis_id, neck_fault_code_t code) {
  core->fault_axis = axis_id;
  core->fault_code = code;
  if (core->startup_state != state) {
    core->startup_state = state;
    ++core->startup_epoch;
  }
}

static neck_bus_result_t bus_transfer_ex(
    neck_servo_core_t *core, const neck_servo_frame_t *frame,
    bool require_reply, neck_servo_status_packet_t *status,
    bool record_timeout) {
  if (core->bus.transfer == NULL) {
    return NECK_BUS_TX_ERROR;
  }
  neck_servo_protocol_result_t parsed = NECK_SERVO_PROTO_OK;
  const neck_bus_result_t result = core->bus.transfer(
      core->bus.ctx, frame, require_reply, status, &parsed);
  if (result == NECK_BUS_TX_ERROR) {
    ++core->bus_tx_errors;
  } else if (result == NECK_BUS_TIMEOUT) {
    if (record_timeout) {
      ++core->bus_timeouts;
    }
  } else if (result == NECK_BUS_BAD_REPLY || parsed != NECK_SERVO_PROTO_OK) {
    ++core->bus_bad_replies;
  }
  return result;
}

static neck_bus_result_t bus_transfer(
    neck_servo_core_t *core, const neck_servo_frame_t *frame,
    bool require_reply, neck_servo_status_packet_t *status) {
  return bus_transfer_ex(core, frame, require_reply, status, true);
}

static neck_bus_result_t read_data(
    neck_servo_core_t *core, uint8_t id, uint8_t address, uint8_t length,
    neck_servo_status_packet_t *status) {
  neck_servo_frame_t frame;
  if (neck_servo_build_read(id, address, length, &frame) != NECK_SERVO_PROTO_OK) {
    return NECK_BUS_BAD_REPLY;
  }
  return bus_transfer(core, &frame, true, status);
}

static neck_bus_result_t read_u8(
    neck_servo_core_t *core, uint8_t id, uint8_t address, uint8_t *value) {
  neck_servo_status_packet_t status;
  const neck_bus_result_t result = read_data(core, id, address, 1U, &status);
  if (result == NECK_BUS_OK) {
    *value = status.data[0];
  }
  return result;
}

static neck_bus_result_t read_u16(
    neck_servo_core_t *core, uint8_t id, uint8_t address, uint16_t *value) {
  neck_servo_status_packet_t status;
  const neck_bus_result_t result = read_data(core, id, address, 2U, &status);
  if (result == NECK_BUS_OK) {
    *value = get16(status.data);
  }
  return result;
}

static neck_bus_result_t write_data(
    neck_servo_core_t *core, uint8_t id, uint8_t address,
    const uint8_t *data, uint8_t length) {
  neck_servo_frame_t frame;
  if (neck_servo_build_write(id, address, data, length, &frame) != NECK_SERVO_PROTO_OK) {
    return NECK_BUS_BAD_REPLY;
  }
  return bus_transfer(core, &frame, false, NULL);
}

static void broadcast_disable(neck_servo_core_t *core) {
  neck_servo_frame_t frame;
  if (neck_servo_build_torque(NECK_SERVO_BROADCAST_ID, false, &frame) ==
      NECK_SERVO_PROTO_OK) {
    (void)bus_transfer(core, &frame, false, NULL);
  }
}

static neck_bus_result_t set_torque(
    neck_servo_core_t *core, uint8_t id, bool enabled) {
  neck_servo_frame_t frame;
  if (neck_servo_build_torque(id, enabled, &frame) != NECK_SERVO_PROTO_OK) {
    return NECK_BUS_BAD_REPLY;
  }
  const neck_bus_result_t result = bus_transfer(core, &frame, false, NULL);
  if (expected_id(id) && result == NECK_BUS_OK && !enabled) {
    neck_servo_axis_t *axis = &core->axes[id - 1U];
    axis->safe_enabled = 0U;
    axis->command_active = 0U;
  }
  return result;
}

static neck_bus_result_t read_u8_retry(
    neck_servo_core_t *core, uint8_t id, uint8_t address, uint8_t *value,
    uint8_t attempts) {
  neck_bus_result_t result = NECK_BUS_TIMEOUT;
  for (uint8_t i = 0U; i < attempts; ++i) {
    result = read_u8(core, id, address, value);
    if (result != NECK_BUS_TIMEOUT || core->estop_requested ||
        bus_estop_pending(core)) {
      break;
    }
  }
  return result;
}

static neck_bus_result_t read_u16_retry(
    neck_servo_core_t *core, uint8_t id, uint8_t address, uint16_t *value,
    uint8_t attempts) {
  neck_bus_result_t result = NECK_BUS_TIMEOUT;
  for (uint8_t i = 0U; i < attempts; ++i) {
    result = read_u16(core, id, address, value);
    if (result != NECK_BUS_TIMEOUT || core->estop_requested ||
        bus_estop_pending(core)) {
      break;
    }
  }
  return result;
}

static bool safe_disable(neck_servo_core_t *core, uint8_t id) {
  if (!expected_id(id)) {
    return false;
  }
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  uint8_t state = 1U;
  const bool sent = set_torque(core, id, false) == NECK_BUS_OK;
  const bool confirmed =
      read_u8_retry(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &state, 2U) ==
          NECK_BUS_OK &&
      state == 0U;
  axis->safe_enabled = 0U;
  axis->command_active = 0U;
  axis->hold_pending = 0U;
  axis->released = 0U;
  axis->torque_unknown = confirmed ? 0U : 1U;
  if (confirmed) {
    core->unconfirmed_mask &= (uint8_t)(~axis_bit(id));
  } else {
    core->unconfirmed_mask |= axis_bit(id);
  }
  return sent && confirmed;
}

static uint8_t disable_group(neck_servo_core_t *core, uint8_t mask) {
  uint8_t unconfirmed = 0U;
  if (mask == ALL_AXES_MASK) {
    broadcast_disable(core);
  }
  for (uint8_t id = 1U; id <= NECK_SERVO_AXES; ++id) {
    const uint8_t bit = axis_bit(id);
    if ((mask & bit) == 0U) {
      continue;
    }
    (void)safe_disable(core, id);
    unconfirmed |= (uint8_t)(core->unconfirmed_mask & bit);
  }
  return unconfirmed;
}

static void group_fault(
    neck_servo_core_t *core, uint8_t id, neck_fault_code_t code) {
  const bool recheck = core->boot_turn_clear_closed && !core->fault_latched;
  core->fault_latched = true;
  set_startup_state(core, NECK_STARTUP_FAULT, id, code);
  (void)disable_group(core, ALL_AXES_MASK);
  if (recheck) {
    for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
      core->axes[idx].checked = 0U;
      core->axes[idx].position_valid = 0U;
      core->axes[idx].current_valid = 0U;
    }
  }
}

static neck_fault_code_t read_position_config(
    neck_servo_core_t *core, uint8_t id, neck_position_config_t *snapshot,
    bool *bus_io_err) {
  if (bus_io_err != NULL) {
    *bus_io_err = false;
  }
  neck_servo_status_packet_t status;
  uint8_t secondary = 0U;
  if (read_data(core, id, HLS_REG_MIN_ANGLE, 4U, &status) != NECK_BUS_OK) {
    if (bus_io_err != NULL) *bus_io_err = true;
    return NECK_FAULT_TURN_CLEAR_CONFIG;
  }
  const uint16_t minimum = get16(&status.data[0]);
  const uint16_t maximum = get16(&status.data[2]);
  if (minimum >= maximum || maximum > 4095U) {
    return NECK_FAULT_TURN_CLEAR_CONFIG;
  }
  if (read_data(core, id, HLS_REG_RESOLUTION, 4U, &status) != NECK_BUS_OK ||
      read_u8(core, id, HLS_REG_SECONDARY_ID, &secondary) != NECK_BUS_OK) {
    if (bus_io_err != NULL) *bus_io_err = true;
    return NECK_FAULT_TURN_CLEAR_CONFIG;
  }
  if (status.data[0] != 1U || status.data[3] != 0U) {
    return NECK_FAULT_TURN_CLEAR_CONFIG;
  }
  if (expected_id(secondary) && secondary != id) {
    return NECK_FAULT_TURN_CLEAR_CONFIG;
  }
  if (snapshot != NULL) {
    uint8_t phase = 0U;
    if (read_u8(core, id, HLS_REG_PHASE, &phase) != NECK_BUS_OK) {
      if (bus_io_err != NULL) *bus_io_err = true;
      return NECK_FAULT_TURN_CLEAR_CONFIG;
    }
    *snapshot = (neck_position_config_t){
        minimum, maximum, get16(&status.data[1]), secondary, phase};
  }
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  axis->min_position = minimum;
  axis->max_position = maximum;
  return NECK_FAULT_NONE;
}

static neck_fault_code_t read_encoder_position(
    neck_servo_core_t *core, uint8_t id, int16_t *position, bool *bus_io_err) {
  if (bus_io_err != NULL) {
    *bus_io_err = false;
  }
  neck_servo_status_packet_t status;
  const uint8_t len =
      (uint8_t)(HLS_STATUS_REGISTER - NECK_SERVO_REG_PRESENT_POSITION_L + 1U);
  if (read_data(core, id, NECK_SERVO_REG_PRESENT_POSITION_L, len, &status) !=
      NECK_BUS_OK) {
    if (bus_io_err != NULL) *bus_io_err = true;
    return NECK_FAULT_FEEDBACK_INVALID;
  }
  *position = neck_servo_decode_signed(get16(status.data));
  const uint8_t err_byte =
      (uint8_t)(status.servo_error |
                status.data[HLS_STATUS_REGISTER - NECK_SERVO_REG_PRESENT_POSITION_L]);
  core->axes[id - 1U].servo_error = err_byte;
  if ((err_byte & HLS_ENCODER_ERROR) != 0U) {
    return NECK_FAULT_FEEDBACK_INVALID;
  }
  return NECK_FAULT_NONE;
}

static neck_fault_code_t read_safe_position_retry(
    neck_servo_core_t *core, uint8_t id, int16_t *position, uint8_t attempts) {
  neck_fault_code_t code = NECK_FAULT_FEEDBACK_INVALID;
  for (uint8_t i = 0U; i < attempts; ++i) {
    code = read_encoder_position(core, id, position, NULL);
    if (code == NECK_FAULT_NONE &&
        position_in_limits(&core->axes[id - 1U], *position)) {
      return NECK_FAULT_NONE;
    }
    code = NECK_FAULT_FEEDBACK_INVALID;
    if (core->estop_requested || bus_estop_pending(core)) {
      return code;
    }
  }
  return code;
}

static neck_fault_code_t read_safe_position(
    neck_servo_core_t *core, uint8_t id, int16_t *position) {
  return read_safe_position_retry(core, id, position, 1U);
}

static neck_fault_code_t read_stable_position(
    neck_servo_core_t *core, uint8_t id, bool allow_turn_count,
    int16_t *position, int16_t *first_out, bool *io_err_out,
    bool *unstable_out) {
  if (io_err_out != NULL) *io_err_out = false;
  if (unstable_out != NULL) *unstable_out = false;

  int16_t first = 0;
  bool io_err = false;
  neck_fault_code_t code = read_encoder_position(core, id, &first, &io_err);
  if (code != NECK_FAULT_NONE) {
    if (io_err_out != NULL) *io_err_out = io_err;
    return code;
  }
  const int16_t first_angle =
      allow_turn_count ? (int16_t)position_modulo(first) : first;
  if (!position_in_limits(&core->axes[id - 1U], first_angle)) {
    return NECK_FAULT_TURN_CLEAR_POSITION;
  }
  bus_delay_ms(core, NECK_SERVO_ENABLE_SAMPLE_MS);
  code = read_encoder_position(core, id, position, &io_err);
  if (code != NECK_FAULT_NONE) {
    if (io_err_out != NULL) *io_err_out = io_err;
    return code;
  }
  const int16_t angle =
      allow_turn_count ? (int16_t)position_modulo(*position) : *position;
  if (!position_in_limits(&core->axes[id - 1U], angle)) {
    return NECK_FAULT_TURN_CLEAR_POSITION;
  }
  if (first_out != NULL) {
    *first_out = first;
  }
  if (position_distance(first, *position) > NECK_SERVO_CAL_VERIFY_TOL) {
    if (unstable_out != NULL) *unstable_out = true;
    return NECK_FAULT_TURN_CLEAR_DRIFT;
  }
  return NECK_FAULT_NONE;
}

static bool same_position_config(
    const neck_position_config_t *a, const neck_position_config_t *b) {
  return a->minimum == b->minimum && a->maximum == b->maximum &&
         a->offset_raw == b->offset_raw && a->secondary == b->secondary &&
         a->phase == b->phase;
}

static neck_fault_code_t check_clear_torque_off(
    neck_servo_core_t *core, uint8_t id) {
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  uint8_t torque = 1U;
  if (read_u8(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &torque) != NECK_BUS_OK) {
    axis->torque_unknown = 1U;
    core->unconfirmed_mask |= axis_bit(id);
    return NECK_FAULT_OFF_UNCONFIRMED;
  }
  if (torque != 0U) {
    group_fault(core, id, NECK_FAULT_UNEXPECTED_TORQUE);
    return NECK_FAULT_UNEXPECTED_TORQUE;
  }
  axis->torque_unknown = 0U;
  core->unconfirmed_mask &= (uint8_t)(~axis_bit(id));
  return NECK_FAULT_NONE;
}

static bool clear_reference_matches(
    const neck_boot_turn_clear_t *clear, int16_t first, int16_t second) {
  return position_distance(
             (int16_t)clear->reference_angle, (int16_t)position_modulo(first)) <=
             NECK_SERVO_CAL_VERIFY_TOL &&
         position_distance(
             (int16_t)clear->reference_angle, (int16_t)position_modulo(second)) <=
             NECK_SERVO_CAL_VERIFY_TOL;
}

static neck_fault_code_t verify_startup_turn_clear(
    neck_servo_core_t *core, uint8_t id, neck_boot_turn_clear_t *clear,
    int16_t *after) {
  neck_fault_code_t code = check_clear_torque_off(core, id);
  if (code != NECK_FAULT_NONE) {
    return code;
  }
  neck_position_config_t config;
  bool io_err = false;
  code = read_position_config(core, id, &config, &io_err);
  if (code != NECK_FAULT_NONE && io_err) {
    return NECK_FAULT_TURN_CLEAR_CONFIG;
  }
  if (code != NECK_FAULT_NONE || !same_position_config(&clear->config, &config)) {
    group_fault(core, id, NECK_FAULT_TURN_CLEAR_CONFIG);
    return NECK_FAULT_TURN_CLEAR_CONFIG;
  }

  int16_t first = 0;
  bool accepted = (clear->result == NECK_BUS_OK);
  bool unstable = false;
  code = read_stable_position(
      core, id, !accepted && !clear->fallback_eligible, after, &first, &io_err,
      &unstable);
  if (code != NECK_FAULT_NONE) {
    if (!io_err) {
      const neck_fault_code_t fault =
          unstable ? NECK_FAULT_TURN_CLEAR_DRIFT : NECK_FAULT_TURN_CLEAR_POSITION;
      group_fault(core, id, fault);
      return fault;
    }
    return NECK_FAULT_TURN_CLEAR_POSITION;
  }
  if (!clear_reference_matches(clear, first, *after)) {
    group_fault(core, id, NECK_FAULT_TURN_CLEAR_DRIFT);
    return NECK_FAULT_TURN_CLEAR_DRIFT;
  }
  code = check_clear_torque_off(core, id);
  if (code != NECK_FAULT_NONE) {
    return code;
  }

  clear->verify_pending = false;
  if (!accepted) {
    clear->fallback_eligible =
        clear->fallback_eligible && single_turn(first) && single_turn(*after);
    if (clear->attempts < NECK_SERVO_TURN_CLEAR_ATTEMPTS) {
      return NECK_FAULT_TURN_CLEAR_NO_ACK;
    }
    if (!clear->fallback_eligible) {
      const neck_fault_code_t fault =
          (clear->result == NECK_BUS_TX_ERROR) ? NECK_FAULT_MOTION_TX
                                               : NECK_FAULT_TURN_CLEAR_NO_ACK;
      group_fault(core, id, fault);
      return fault;
    }
    core->boot_turn_clear_no_ack |= axis_bit(id);
  }
  core->boot_turn_clear_verified |= axis_bit(id);
  return NECK_FAULT_NONE;
}

static neck_fault_code_t clear_startup_turns(
    neck_servo_core_t *core, uint8_t id, int16_t *after) {
  neck_boot_turn_clear_t *clear = &core->boot_turn_clear[id - 1U];
  if (clear->verify_pending) {
    return verify_startup_turn_clear(core, id, clear, after);
  }
  if (clear->attempts >= NECK_SERVO_TURN_CLEAR_ATTEMPTS) {
    return NECK_FAULT_TURN_CLEAR_NO_ACK;
  }
  neck_position_config_t before;
  bool io_err = false;
  neck_fault_code_t code = read_position_config(core, id, &before, &io_err);
  if (code != NECK_FAULT_NONE) {
    if (clear->attempts != 0U && !io_err) {
      group_fault(core, id, NECK_FAULT_TURN_CLEAR_CONFIG);
    }
    return NECK_FAULT_TURN_CLEAR_CONFIG;
  }
  int16_t first = 0;
  int16_t baseline = 0;
  bool unstable = false;
  code = read_stable_position(
      core, id, true, &baseline, &first, &io_err, &unstable);
  if (code != NECK_FAULT_NONE) {
    return code;
  }
  if (core->estop_requested) {
    return NECK_FAULT_OFF_UNCONFIRMED;
  }
  code = check_clear_torque_off(core, id);
  if (code != NECK_FAULT_NONE) {
    return code;
  }
  if (clear->attempts == 0U) {
    clear->config = before;
    clear->reference_angle = position_modulo(baseline);
    clear->fallback_eligible = true;
  } else {
    const bool same_cfg = same_position_config(&before, &clear->config);
    if (!same_cfg || !clear_reference_matches(clear, first, baseline)) {
      const neck_fault_code_t fault =
          same_cfg ? NECK_FAULT_TURN_CLEAR_DRIFT : NECK_FAULT_TURN_CLEAR_CONFIG;
      group_fault(core, id, fault);
      return fault;
    }
  }
  clear->fallback_eligible =
      clear->fallback_eligible && single_turn(first) && single_turn(baseline);
  neck_servo_frame_t frame;
  if (neck_servo_build_clear_turns(id, &frame) != NECK_SERVO_PROTO_OK) {
    return NECK_FAULT_TURN_CLEAR_CONFIG;
  }
  ++clear->attempts;
  neck_servo_status_packet_t ack = {0};
  clear->result = bus_transfer(core, &frame, true, &ack);
  if (clear->result == NECK_BUS_OK && ack.servo_error != 0U) {
    group_fault(core, id, NECK_FAULT_TURN_CLEAR_REJECTED);
    return NECK_FAULT_TURN_CLEAR_REJECTED;
  }
  clear->fallback_eligible =
      clear->fallback_eligible && (clear->result == NECK_BUS_TIMEOUT);
  clear->verify_pending = true;
  bus_delay_ms(core, NECK_SERVO_ENABLE_SAMPLE_MS);
  return verify_startup_turn_clear(core, id, clear, after);
}

static bool ping(neck_servo_core_t *core, uint8_t id, bool quiet_timeout) {
  neck_servo_frame_t frame;
  neck_servo_status_packet_t status;
  if (neck_servo_build_ping(id, &frame) != NECK_SERVO_PROTO_OK) {
    return false;
  }
  return bus_transfer_ex(core, &frame, true, &status, !quiet_timeout) ==
         NECK_BUS_OK;
}

static void mark_online(neck_servo_core_t *core, uint8_t id) {
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  if (axis->detected == 0U) {
    axis->detected = 1U;
    if (core->detected_count < NECK_SERVO_AXES) {
      ++core->detected_count;
    }
  }
  if (axis->online == 0U) {
    axis->online = 1U;
    if (core->online_count < NECK_SERVO_AXES) {
      ++core->online_count;
    }
  }
  axis->miss_count = 0U;
}

static void start_scan(neck_servo_core_t *core) {
  memset(core->axes, 0, sizeof(core->axes));
  core->detected_count = 0U;
  core->online_count = 0U;
  core->scan_id = 1U;
  core->scan_pass = 0U;
  core->monitor_cursor = 1U;
  core->discovery_cursor = 1U;
  core->scan_active = true;
  core->unconfirmed_mask = ALL_AXES_MASK;
  core->startup_deadline_ms = bus_now_ms(core) + NECK_SERVO_STARTUP_DEADLINE_MS;
  set_startup_state(core, NECK_STARTUP_CHECKING, 0U, NECK_FAULT_NONE);
}

static bool probe_axis(neck_servo_core_t *core, uint8_t id) {
  if (!expected_id(id)) {
    return false;
  }
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  if (!ping(core, id, true)) {
    if (!core->fault_latched && core->fault_axis == 0U) {
      set_startup_state(core, core->startup_state, id, NECK_FAULT_OFFLINE);
    }
    return false;
  }
  mark_online(core, id);
  neck_fault_code_t code = NECK_FAULT_NONE;
  int16_t after = 0;
  uint8_t torque = 1U;
  if (read_u8(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &torque) != NECK_BUS_OK ||
      (torque != 0U && !safe_disable(core, id))) {
    code = NECK_FAULT_OFF_UNCONFIRMED;
    core->unconfirmed_mask |= axis_bit(id);
  } else {
    core->unconfirmed_mask &= (uint8_t)(~axis_bit(id));
    axis->torque_unknown = 0U;
    if (torque != 0U) {
      if (!core->fault_latched) {
        group_fault(core, id, NECK_FAULT_UNEXPECTED_TORQUE);
        return false;
      }
    }
    const bool needs_clear =
        !core->boot_turn_clear_closed &&
        (core->boot_turn_clear_verified & axis_bit(id)) == 0U;
    if (needs_clear) {
      code = core->fault_latched ? core->fault_code
                                 : clear_startup_turns(core, id, &after);
    } else {
      bool io_err = false;
      code = read_position_config(core, id, NULL, &io_err);
      if (code == NECK_FAULT_NONE) {
        code = read_stable_position(core, id, false, &after, NULL, NULL, NULL);
      }
    }
  }
  axis->checked = (code == NECK_FAULT_NONE) ? 1U : 0U;
  if (code != NECK_FAULT_NONE) {
    axis->position_valid = 0U;
    if (!core->fault_latched) {
      set_startup_state(core, core->startup_state, id, code);
    }
    return false;
  }
  remember_position(core, id, after);
  axis->target_position = (uint16_t)after;
  return true;
}

static void scan_one(neck_servo_core_t *core) {
  const uint8_t id = core->scan_id;
  if (core->axes[id - 1U].checked == 0U) {
    (void)probe_axis(core, id);
  }
  if (core->scan_id < NECK_SERVO_AXES) {
    ++core->scan_id;
    return;
  }
  if (++core->scan_pass < NECK_SERVO_SCAN_PASSES) {
    core->scan_id = 1U;
    return;
  }
  core->scan_active = false;
  core->monitor_cursor = 1U;
  if (!core->boot_guard_armed) {
    core->boot_guard_armed = true;
    core->boot_guard_deadline_ms = bus_now_ms(core) + NECK_SERVO_BOOT_GUARD_MS;
  }
}

static bool probe_unchecked_axis(neck_servo_core_t *core) {
  for (uint8_t index = 0U; index < NECK_SERVO_AXES; ++index) {
    const uint8_t id = core->discovery_cursor;
    core->discovery_cursor = (id == NECK_SERVO_AXES) ? 1U : (uint8_t)(id + 1U);
    if (core->axes[id - 1U].checked == 0U ||
        (core->unconfirmed_mask & axis_bit(id)) != 0U) {
      (void)probe_axis(core, id);
      return true;
    }
  }
  return false;
}

static void update_startup_state(neck_servo_core_t *core) {
  const bool recovering = core->fault_latched;
  if (core->scan_active || core->startup_state == NECK_STARTUP_READY ||
      (recovering && (!core->boot_turn_clear_closed ||
                      core->unconfirmed_mask != 0U || core->estop_requested))) {
    return;
  }
  const uint32_t now = bus_now_ms(core);
  for (uint8_t id = 1U; id <= NECK_SERVO_AXES; ++id) {
    const neck_servo_axis_t *axis = &core->axes[id - 1U];
    if (axis->checked == 0U || !position_fresh(axis, now) ||
        (recovering && (axis->safe_enabled != 0U || axis->torque_unknown != 0U))) {
      if (!recovering && (int32_t)(now - core->startup_deadline_ms) >= 0) {
        set_startup_state(
            core, NECK_STARTUP_FAULT,
            core->fault_axis != 0U ? core->fault_axis : id,
            core->fault_axis != 0U ? core->fault_code : NECK_FAULT_STARTUP_TIMEOUT);
      }
      return;
    }
  }
  if (recovering) {
    for (uint8_t id = 1U; id <= NECK_SERVO_AXES; ++id) {
      uint8_t torque = 1U;
      if (read_u8(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &torque) != NECK_BUS_OK ||
          torque != 0U) {
        core->axes[id - 1U].checked = 0U;
        core->axes[id - 1U].torque_unknown = 1U;
        core->unconfirmed_mask |= axis_bit(id);
        return;
      }
    }
    if (core->estop_requested) {
      return;
    }
    core->fault_latched = false;
  }
  core->boot_turn_clear_closed = true;
  set_startup_state(core, NECK_STARTUP_READY, 0U, NECK_FAULT_NONE);
}

static bool next_detected(neck_servo_core_t *core, uint8_t *id_out) {
  uint8_t id = core->monitor_cursor;
  const uint32_t now = bus_now_ms(core);
  for (uint8_t i = 0U; i < NECK_SERVO_AXES; ++i) {
    neck_servo_axis_t *axis = &core->axes[id - 1U];
    if (axis->detected != 0U && axis->checked != 0U &&
        (axis->online != 0U ||
         (uint32_t)(now - axis->last_probe_ms) >= NECK_SERVO_OFFLINE_RETRY_MS)) {
      *id_out = id;
      axis->last_probe_ms = now;
      core->monitor_cursor = (id >= NECK_SERVO_AXES) ? 1U : (uint8_t)(id + 1U);
      return true;
    }
    id = (id >= NECK_SERVO_AXES) ? 1U : (uint8_t)(id + 1U);
  }
  return false;
}

static bool release_verified_axis(neck_servo_core_t *core, uint8_t id) {
  if (core->fault_latched || core->startup_state != NECK_STARTUP_READY ||
      core->estop_requested || !expected_id(id)) {
    return false;
  }
  int16_t position = 0;
  uint8_t torque = 1U;
  if (!safe_disable(core, id) ||
      read_position_config(core, id, NULL, NULL) != NECK_FAULT_NONE ||
      read_stable_position(core, id, false, &position, NULL, NULL, NULL) !=
          NECK_FAULT_NONE ||
      read_u8(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &torque) != NECK_BUS_OK ||
      torque != 0U) {
    return false;
  }
  mark_online(core, id);
  remember_position(core, id, position);
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  axis->checked = 1U;
  axis->current_valid = 0U;
  axis->target_position = (uint16_t)position;
  axis->stall_samples = 0U;
  axis->jam_reported = 0U;
  axis->released = 1U;
  return true;
}

static void mark_miss(neck_servo_core_t *core, uint8_t id) {
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  if (axis->miss_count != UINT8_MAX) {
    ++axis->miss_count;
  }
  if (axis->online != 0U && axis->miss_count >= NECK_SERVO_MONITOR_MISS_LIMIT) {
    bool was_enabled = (axis->safe_enabled != 0U);
    for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
      was_enabled = was_enabled || (core->axes[idx].safe_enabled != 0U);
    }
    if (was_enabled && release_verified_axis(core, id)) {
      return;
    }
    axis->online = 0U;
    axis->position_valid = 0U;
    axis->current_valid = 0U;
    axis->checked = 0U;
    axis->safe_enabled = 0U;
    axis->command_active = 0U;
    axis->released = 0U;
    axis->torque_unknown = 1U;
    if (core->online_count != 0U) {
      --core->online_count;
    }
    core->unconfirmed_mask |= axis_bit(id);
    if (!core->fault_latched) {
      if (was_enabled) {
        group_fault(core, id, NECK_FAULT_OFFLINE);
      } else if (core->startup_state == NECK_STARTUP_READY) {
        core->startup_deadline_ms = bus_now_ms(core) + NECK_SERVO_STARTUP_DEADLINE_MS;
        set_startup_state(core, NECK_STARTUP_CHECKING, id, NECK_FAULT_OFFLINE);
      }
    }
  }
}

static void update_protection(
    neck_servo_core_t *core, uint8_t id,
    const neck_servo_status_packet_t *status) {
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  neck_servo_status_packet_t confirmed;
  int16_t current_position = neck_servo_decode_signed(get16(status->data));
  uint8_t err_byte =
      (uint8_t)(status->servo_error |
                status->data[HLS_STATUS_REGISTER - NECK_SERVO_REG_PRESENT_POSITION_L]);
  // 单帧越限或磁编码器报错时立即二次回读确认，过滤 8 位校验和偶发误判或总线毛刺；
  // 若回读超时、再次报错或存在待处理急停，则保持保守判故障。
  if ((!position_in_limits(axis, current_position) ||
       (err_byte & HLS_ENCODER_ERROR) != 0U) &&
      !core->estop_requested && !bus_estop_pending(core)) {
    if (read_data(core, id, NECK_SERVO_REG_PRESENT_POSITION_L,
                  NECK_SERVO_READ_DATA_MAX, &confirmed) == NECK_BUS_OK) {
      status = &confirmed;
      current_position = neck_servo_decode_signed(get16(status->data));
      err_byte =
          (uint8_t)(status->servo_error |
                    status->data[HLS_STATUS_REGISTER - NECK_SERVO_REG_PRESENT_POSITION_L]);
    }
  }
  const uint8_t moving =
      status->data[NECK_SERVO_REG_MOVING - NECK_SERVO_REG_PRESENT_POSITION_L];
  const int32_t delta =
      axis->position_valid ? (int32_t)current_position - (int32_t)axis->position
                           : 0;
  axis->servo_error = err_byte;
  if (!position_in_limits(axis, current_position) ||
      (err_byte & HLS_ENCODER_ERROR) != 0U) {
    axis->position_valid = 0U;
    axis->checked = 0U;
    if (axis->safe_enabled != 0U) {
      group_fault(core, id, NECK_FAULT_FEEDBACK_INVALID);
    } else if (!core->fault_latched &&
               core->startup_state == NECK_STARTUP_READY) {
      core->startup_deadline_ms = bus_now_ms(core) + NECK_SERVO_STARTUP_DEADLINE_MS;
      set_startup_state(core, NECK_STARTUP_CHECKING, id, NECK_FAULT_FEEDBACK_INVALID);
    }
    return;
  }

  if (axis->safe_enabled != 0U &&
      (abs32(delta) >= 2048 ||
       position_distance(current_position, (int16_t)axis->target_position) >
           (axis->command_active != 0U ? NECK_SERVO_MAX_TARGET_DELTA
                                         : NECK_SERVO_ENABLE_DRIFT_LIMIT))) {
    group_fault(core, id, NECK_FAULT_MOTION_RANGE);
    return;
  }

  remember_position(core, id, current_position);
  axis->current = neck_servo_decode_signed(get16(&status->data[13]));
  axis->current_valid = 1U;
  axis->moving = moving;
  axis->miss_count = 0U;
  const uint32_t now = bus_now_ms(core);

  if (axis->safe_enabled == 0U && !core->fault_latched &&
      core->boot_guard_armed &&
      (int32_t)(now - core->boot_guard_deadline_ms) < 0) {
    axis->boot_motion_sum += (uint32_t)abs32(delta);
    if (axis->boot_reported == 0U && moving != 0U &&
        axis->boot_motion_sum >= NECK_SERVO_BOOT_MOTION_LIMIT) {
      axis->boot_reported = 1U;
      group_fault(core, id, NECK_FAULT_BOOT_MOTION);
      return;
    }
  }

  if (axis->command_active == 0U ||
      (uint32_t)(now - axis->command_time_ms) < NECK_SERVO_JAM_GRACE_MS) {
    return;
  }

  const uint16_t error =
      position_distance(current_position, (int16_t)axis->target_position);
  if (error <= NECK_SERVO_TARGET_TOLERANCE && moving == 0U) {
    axis->command_active = 0U;
    axis->stall_samples = 0U;
    return;
  }

  const bool progressed =
      (uint32_t)error + NECK_SERVO_MIN_PROGRESS <= (uint32_t)axis->min_error;
  if (error < axis->min_error) {
    axis->min_error = error;
    axis->last_progress_ms = now;
  }
  axis->previous_error = error;

  if (error > NECK_SERVO_JAM_ERROR_LIMIT && !progressed) {
    if (axis->stall_samples != UINT8_MAX) {
      ++axis->stall_samples;
    }
  } else {
    axis->stall_samples = 0U;
  }

  if (axis->jam_reported == 0U &&
      axis->stall_samples >= NECK_SERVO_JAM_SAMPLE_LIMIT) {
    axis->jam_reported = 1U;
    group_fault(core, id, NECK_FAULT_JAM);
    return;
  }

  if ((uint32_t)(now - axis->last_progress_ms) >= NECK_SERVO_COMMAND_TIMEOUT_MS) {
    axis->command_active = 0U;
    axis->stall_samples = 0U;
    if (!release_verified_axis(core, id)) {
      group_fault(core, id, NECK_FAULT_COMMAND_TIMEOUT);
    }
  }
}

static void monitor_one(neck_servo_core_t *core) {
  uint8_t id = 0U;
  if (!next_detected(core, &id)) {
    return;
  }
  neck_servo_status_packet_t status;
  const neck_bus_result_t result = read_data(
      core, id, NECK_SERVO_REG_PRESENT_POSITION_L, NECK_SERVO_READ_DATA_MAX,
      &status);
  if (result != NECK_BUS_OK) {
    mark_miss(core, id);
    return;
  }
  mark_online(core, id);
  update_protection(core, id, &status);
}

static neck_fault_code_t read_held_axis(
    neck_servo_core_t *core, uint8_t id, bool verify_torque) {
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  int16_t position = 0;
  const neck_fault_code_t code =
      read_safe_position_retry(core, id, &position, 2U);
  if (code != NECK_FAULT_NONE) {
    return code;
  }
  if (axis->command_active == 0U &&
      position_distance(position, (int16_t)axis->target_position) >
          NECK_SERVO_ENABLE_DRIFT_LIMIT) {
    return NECK_FAULT_ENABLE_FAIL;
  }
  uint8_t torque = 0U;
  if (verify_torque &&
      (read_u8_retry(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &torque, 2U) !=
           NECK_BUS_OK ||
       torque != 1U)) {
    return NECK_FAULT_ENABLE_FAIL;
  }
  remember_position(core, id, position);
  return NECK_FAULT_NONE;
}

static bool enable_authorized(const neck_servo_core_t *core) {
  return core->startup_state == NECK_STARTUP_READY && !core->fault_latched &&
         !core->estop_requested && !bus_estop_pending(core);
}

static bool safe_enable(
    neck_servo_core_t *core, uint8_t id, int16_t *position_out) {
  if (!expected_id(id) || core->axes[id - 1U].checked == 0U ||
      !enable_authorized(core)) {
    return false;
  }
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  int16_t position = 0;
  int16_t after = 0;
  uint16_t goal_encoded = 0U;
  uint8_t torque = 1U;

  if (axis->safe_enabled != 0U) {
    if (read_safe_position_retry(core, id, &after, 2U) == NECK_FAULT_NONE &&
        read_u8_retry(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &torque, 2U) ==
            NECK_BUS_OK &&
        torque == 1U) {
      remember_position(core, id, after);
      if (position_out != NULL) {
        *position_out = after;
      }
      return true;
    }
    group_fault(core, id, NECK_FAULT_ENABLE_FAIL);
    return false;
  }

  if (!safe_disable(core, id)) {
    group_fault(core, id, NECK_FAULT_OFF_UNCONFIRMED);
    return false;
  }

  bool io_err = false;
  neck_fault_code_t cfg_err = NECK_FAULT_NONE;
  for (uint8_t attempt = 0U; attempt < 2U; ++attempt) {
    cfg_err = read_position_config(core, id, NULL, &io_err);
    if (cfg_err == NECK_FAULT_NONE) {
      cfg_err = read_safe_position(core, id, &position);
    }
    if (cfg_err == NECK_FAULT_NONE) {
      break;
    }
    if (!io_err && cfg_err != NECK_FAULT_FEEDBACK_INVALID) {
      group_fault(core, id, NECK_FAULT_ENABLE_FAIL);
      return false;
    }
  }
  if (cfg_err != NECK_FAULT_NONE) {
    axis->checked = 0U;
    core->startup_deadline_ms = bus_now_ms(core) + NECK_SERVO_STARTUP_DEADLINE_MS;
    set_startup_state(core, NECK_STARTUP_CHECKING, id, cfg_err);
    if (disable_group(core, ALL_AXES_MASK) != 0U) {
      group_fault(core, id, NECK_FAULT_OFF_UNCONFIRMED);
    }
    return false;
  }

  if (!enable_authorized(core)) {
    (void)disable_group(core, ALL_AXES_MASK);
    return false;
  }

  const uint8_t goal[2] = {
      (uint8_t)position, (uint8_t)((uint16_t)position >> 8U)};
  if (write_data(core, id, NECK_SERVO_REG_GOAL_POSITION_L, goal, 2U) !=
      NECK_BUS_OK) {
    group_fault(core, id, NECK_FAULT_ENABLE_FAIL);
    return false;
  }
  if (read_safe_position_retry(core, id, &after, 2U) != NECK_FAULT_NONE ||
      position_distance(position, after) > NECK_SERVO_ENABLE_DRIFT_LIMIT) {
    group_fault(core, id, NECK_FAULT_ENABLE_FAIL);
    return false;
  }
  if (read_u16_retry(core, id, NECK_SERVO_REG_GOAL_POSITION_L, &goal_encoded, 2U) !=
          NECK_BUS_OK ||
      goal_encoded != (uint16_t)position ||
      read_u8_retry(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &torque, 2U) !=
          NECK_BUS_OK ||
      torque > 1U) {
    group_fault(core, id, NECK_FAULT_ENABLE_FAIL);
    return false;
  }
  if (!enable_authorized(core)) {
    (void)disable_group(core, ALL_AXES_MASK);
    return false;
  }
  if (torque == 0U && set_torque(core, id, true) != NECK_BUS_OK) {
    group_fault(core, id, NECK_FAULT_ENABLE_FAIL);
    return false;
  }

  uint8_t prior = 1U;
  for (uint8_t sample = 0U; sample < NECK_SERVO_ENABLE_SAMPLES; ++sample) {
    if (!enable_authorized(core)) {
      (void)disable_group(core, ALL_AXES_MASK);
      return false;
    }
    if (read_safe_position_retry(core, id, &after, 2U) != NECK_FAULT_NONE ||
        position_distance(position, after) > NECK_SERVO_ENABLE_DRIFT_LIMIT) {
      group_fault(core, id, NECK_FAULT_ENABLE_FAIL);
      return false;
    }
    for (uint8_t n = 0U; n < NECK_SERVO_AXES; ++n) {
      const uint8_t other = prior;
      prior = (other == NECK_SERVO_AXES) ? 1U : (uint8_t)(other + 1U);
      if (other != id && core->axes[other - 1U].safe_enabled != 0U) {
        const neck_fault_code_t other_err = read_held_axis(core, other, false);
        if (other_err != NECK_FAULT_NONE) {
          group_fault(core, other, other_err);
          return false;
        }
        break;
      }
    }
    bus_delay_ms(core, NECK_SERVO_ENABLE_SAMPLE_MS);
  }

  if (read_u8_retry(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &torque, 2U) !=
          NECK_BUS_OK ||
      torque != 1U) {
    group_fault(core, id, NECK_FAULT_ENABLE_FAIL);
    return false;
  }
  if (!enable_authorized(core)) {
    (void)disable_group(core, ALL_AXES_MASK);
    return false;
  }

  axis->safe_enabled = 1U;
  axis->released = 0U;
  remember_position(core, id, after);
  axis->target_position = (uint16_t)position;
  axis->command_active = 0U;
  axis->hold_pending = 1U;
  axis->stall_samples = 0U;
  if (position_out != NULL) {
    *position_out = after;
  }
  return true;
}

static bool maintenance_allowed(const neck_servo_core_t *core, uint8_t id) {
  if (!expected_id(id)) {
    return false;
  }
  for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
    if (core->axes[idx].safe_enabled != 0U) {
      return false;
    }
  }
  return true;
}

static void request_axis_recheck(neck_servo_core_t *core, uint8_t id) {
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  axis->checked = 0U;
  axis->position_valid = 0U;
  axis->current_valid = 0U;
  if (!core->fault_latched) {
    core->startup_deadline_ms = bus_now_ms(core) + NECK_SERVO_STARTUP_DEADLINE_MS;
    set_startup_state(core, NECK_STARTUP_CHECKING, id, NECK_FAULT_NONE);
  }
}

static bool eprom_lock(neck_servo_core_t *core, uint8_t id, bool lock) {
  neck_servo_frame_t frame;
  if (neck_servo_build_lock(id, lock, &frame) != NECK_SERVO_PROTO_OK) {
    return false;
  }
  return bus_transfer(core, &frame, false, NULL) == NECK_BUS_OK;
}

static neck_bus_result_t offset_read(
    neck_servo_core_t *core, uint8_t id, int16_t *offset, uint16_t *raw) {
  neck_servo_frame_t frame;
  neck_servo_status_packet_t status;
  if (neck_servo_build_offset_read(id, &frame) != NECK_SERVO_PROTO_OK) {
    return NECK_BUS_BAD_REPLY;
  }
  const neck_bus_result_t result = bus_transfer(core, &frame, true, &status);
  if (result == NECK_BUS_OK) {
    const uint16_t encoded = get16(status.data);
    if (raw != NULL) {
      *raw = encoded;
    }
    if (offset != NULL) {
      *offset = neck_servo_decode_offset(encoded);
    }
  }
  return result;
}

static bool offset_write(
    neck_servo_core_t *core, uint8_t id, int16_t offset, int16_t *applied,
    uint16_t *applied_raw) {
  neck_servo_frame_t frame;
  uint8_t lock_state = 1U;
  int16_t readback = 0;
  uint16_t raw = 0U;

  if (offset < NECK_SERVO_OFFSET_MIN || offset > NECK_SERVO_OFFSET_MAX) {
    return false;
  }
  if (!safe_disable(core, id) || !eprom_lock(core, id, false)) {
    return false;
  }
  if (read_u8(core, id, NECK_SERVO_REG_LOCK, &lock_state) != NECK_BUS_OK ||
      lock_state != 0U ||
      neck_servo_build_offset_write(id, offset, &frame) != NECK_SERVO_PROTO_OK ||
      bus_transfer(core, &frame, false, NULL) != NECK_BUS_OK) {
    (void)eprom_lock(core, id, true);
    return false;
  }
  bus_delay_ms(core, NECK_SERVO_EPROM_SETTLE_MS);
  const bool locked = eprom_lock(core, id, true);
  if (offset_read(core, id, &readback, &raw) != NECK_BUS_OK || !locked ||
      readback != offset) {
    return false;
  }
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  axis->position_valid = 0U;
  axis->command_active = 0U;
  axis->target_position = 0U;
  if (applied != NULL) *applied = readback;
  if (applied_raw != NULL) *applied_raw = raw;
  return true;
}

static bool offset_write_raw(
    neck_servo_core_t *core, uint8_t id, uint16_t raw, uint16_t *applied_raw) {
  neck_servo_frame_t frame;
  const uint8_t data[2] = {(uint8_t)(raw & 0xFFU), (uint8_t)(raw >> 8U)};
  uint8_t lock_state = 1U;
  uint16_t readback = 0U;

  if (!safe_disable(core, id) || !eprom_lock(core, id, false)) {
    return false;
  }
  if (read_u8(core, id, NECK_SERVO_REG_LOCK, &lock_state) != NECK_BUS_OK ||
      lock_state != 0U ||
      neck_servo_build_write(id, NECK_SERVO_REG_OFFSET_L, data, 2U, &frame) !=
          NECK_SERVO_PROTO_OK ||
      bus_transfer(core, &frame, false, NULL) != NECK_BUS_OK) {
    (void)eprom_lock(core, id, true);
    return false;
  }
  bus_delay_ms(core, NECK_SERVO_EPROM_SETTLE_MS);
  const bool locked = eprom_lock(core, id, true);
  if (offset_read(core, id, NULL, &readback) != NECK_BUS_OK || !locked ||
      readback != raw) {
    return false;
  }
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  axis->position_valid = 0U;
  axis->command_active = 0U;
  axis->target_position = 0U;
  if (applied_raw != NULL) *applied_raw = readback;
  return true;
}

static bool offset_calibrate_unload(
    neck_servo_core_t *core, uint8_t id, bool has_reference, uint16_t reference,
    int16_t *applied, uint16_t *applied_raw, int16_t *position_out) {
  neck_servo_frame_t frame;
  uint16_t encoded = 0U;
  uint8_t torque = 1U;
  if (!safe_disable(core, id) ||
      read_u16(core, id, NECK_SERVO_REG_PRESENT_POSITION_L, &encoded) !=
          NECK_BUS_OK) {
    return false;
  }
  const int16_t baseline = neck_servo_decode_signed(encoded);
  if (!single_turn(baseline) ||
      (has_reference &&
       position_distance(baseline, (int16_t)reference) > NECK_SERVO_CAL_VERIFY_TOL) ||
      neck_servo_build_calibrate(id, &frame) != NECK_SERVO_PROTO_OK ||
      bus_transfer(core, &frame, false, NULL) != NECK_BUS_OK) {
    return false;
  }
  bus_delay_ms(core, NECK_SERVO_CAL_SETTLE_MS);
  if (read_u8(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &torque) != NECK_BUS_OK ||
      torque != 0U) {
    group_fault(core, id, NECK_FAULT_CALIBRATION_TORQUE);
    return false;
  }
  if (read_u16(core, id, NECK_SERVO_REG_PRESENT_POSITION_L, &encoded) !=
          NECK_BUS_OK ||
      offset_read(core, id, applied, applied_raw) != NECK_BUS_OK) {
    return false;
  }
  const int16_t current = neck_servo_decode_signed(encoded);
  if (!single_turn(current) ||
      position_distance(current, 2048) > NECK_SERVO_CAL_VERIFY_TOL) {
    return false;
  }
  *position_out = current;
  return true;
}

static bool offset_calibrate_hold(
    neck_servo_core_t *core, uint8_t id, bool has_reference, uint16_t reference,
    int16_t *applied, uint16_t *applied_raw, int16_t *position_out) {
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  uint8_t torque_before = 0U;
  uint16_t encoded = 0U;
  if (read_u8(core, id, NECK_SERVO_REG_TORQUE_ENABLE, &torque_before) !=
          NECK_BUS_OK ||
      read_u16(core, id, NECK_SERVO_REG_PRESENT_POSITION_L, &encoded) !=
          NECK_BUS_OK) {
    return false;
  }
  const int16_t baseline = neck_servo_decode_signed(encoded);
  neck_servo_frame_t cal_frame;
  if (!single_turn(baseline) ||
      (has_reference &&
       position_distance(baseline, (int16_t)reference) > NECK_SERVO_CAL_VERIFY_TOL) ||
      neck_servo_build_torque_hold_calibrate(id, &cal_frame) !=
          NECK_SERVO_PROTO_OK ||
      bus_transfer(core, &cal_frame, false, NULL) != NECK_BUS_OK) {
    return false;
  }
  bus_delay_ms(core, NECK_SERVO_CAL_SETTLE_MS);

  const uint8_t goal[2] = {(uint8_t)(2048U & 0xFFU), (uint8_t)(2048U >> 8U)};
  if (write_data(core, id, NECK_SERVO_REG_GOAL_POSITION_L, goal, 2U) !=
      NECK_BUS_OK) {
    return false;
  }
  const bool was_enabled = (torque_before == 1U) || (axis->safe_enabled != 0U);
  if (was_enabled) {
    if (set_torque(core, id, true) != NECK_BUS_OK) {
      return false;
    }
    bus_delay_ms(core, NECK_SERVO_ENABLE_SAMPLE_MS);
  }
  if (read_u16(core, id, NECK_SERVO_REG_PRESENT_POSITION_L, &encoded) !=
          NECK_BUS_OK ||
      offset_read(core, id, applied, applied_raw) != NECK_BUS_OK) {
    return false;
  }
  const int16_t current = neck_servo_decode_signed(encoded);
  if (!single_turn(current) ||
      position_distance(current, 2048) > NECK_SERVO_CAL_VERIFY_TOL) {
    return false;
  }
  if (was_enabled) {
    remember_position(core, id, current);
    axis->target_position = 2048U;
    axis->command_active = 0U;
    axis->hold_pending = 1U;
    axis->safe_enabled = 1U;
  }
  *position_out = current;
  return true;
}

static void mark_target(neck_servo_core_t *core, uint8_t id, int16_t position) {
  neck_servo_axis_t *axis = &core->axes[id - 1U];
  const uint32_t now = bus_now_ms(core);
  axis->target_position = (uint16_t)position;
  axis->hold_pending = 0U;
  axis->command_time_ms = now;
  axis->command_active = 1U;
  axis->jam_reported = 0U;
  axis->stall_samples = 0U;
  axis->min_error =
      axis->position_valid
          ? position_distance((int16_t)axis->position, position)
          : UINT16_MAX;
  axis->previous_error = axis->min_error;
  axis->last_progress_ms = now;
}

void neck_servo_core_init(
    neck_servo_core_t *core, const neck_servo_bus_ops_t *bus) {
  if (core == NULL) {
    return;
  }
  memset(core, 0, sizeof(*core));
  if (bus != NULL) {
    core->bus = *bus;
  }
  core->startup_epoch = 1U;
  broadcast_disable(core);
  start_scan(core);
  const uint32_t settle_until = bus_now_ms(core) + NECK_SERVO_POWER_SETTLE_MS;
  core->next_scan_ms = settle_until;
  core->next_monitor_ms = settle_until;
  core->next_discovery_ms = settle_until;
  core->initialized = true;
}

void neck_servo_core_request_estop(neck_servo_core_t *core) {
  if (core == NULL) {
    return;
  }
  core->estop_requested = true;
}

void neck_servo_core_tick(neck_servo_core_t *core) {
  if (core == NULL || !core->initialized) {
    return;
  }
  if (core->estop_requested) {
    core->estop_requested = false;
    if (disable_group(core, ALL_AXES_MASK) != 0U &&
        core->startup_state == NECK_STARTUP_READY) {
      group_fault(core, 0U, NECK_FAULT_OFF_UNCONFIRMED);
    }
  }
  const uint32_t now = bus_now_ms(core);
  if (core->scan_active) {
    if ((int32_t)(now - core->next_scan_ms) >= 0) {
      scan_one(core);
      core->next_scan_ms = now + (1000U / NECK_SERVO_SCAN_RATE_HZ);
    }
    return;
  }

  bool probed = false;
  if ((int32_t)(now - core->next_discovery_ms) >= 0) {
    probed = probe_unchecked_axis(core);
    core->next_discovery_ms = bus_now_ms(core) + NECK_SERVO_DISCOVERY_INTERVAL_MS;
  }
  if (!probed && (int32_t)(now - core->next_monitor_ms) >= 0) {
    monitor_one(core);
    const uint32_t period_ms = 1000U / NECK_SERVO_MONITOR_RATE_HZ;
    uint32_t next_ms = core->next_monitor_ms + period_ms;
    if ((int32_t)(now - next_ms) >= 0) {
      next_ms = now + period_ms;
    }
    core->next_monitor_ms = next_ms;
  }
  update_startup_state(core);
}

bool neck_servo_core_apply_motion(
    neck_servo_core_t *core, const neck_servo_motion_cmd_t *cmd) {
  if (core == NULL || !core->initialized || cmd == NULL) {
    return false;
  }
  if (cmd->axis_mask == 0U) {
    return true;
  }
  if (!enable_authorized(core)) {
    return false;
  }

  neck_servo_motion_t motions[NECK_SERVO_AXES];
  uint8_t count = 0U;
  const uint32_t now = bus_now_ms(core);

  for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
    if ((cmd->axis_mask & (uint8_t)(1U << idx)) == 0U) {
      continue;
    }
    const uint8_t id = (uint8_t)(idx + 1U);
    neck_servo_axis_t *axis = &core->axes[idx];
    const int16_t target = cmd->position_raw[idx];
    if (axis->checked == 0U || axis->safe_enabled == 0U ||
        axis->released != 0U || !position_in_limits(axis, target)) {
      return false;
    }
    if (axis->hold_pending != 0U) {
      const neck_fault_code_t held_err = read_held_axis(core, id, false);
      if (held_err != NECK_FAULT_NONE) {
        group_fault(core, id, held_err);
        return false;
      }
    }
    if (!position_fresh(axis, now)) {
      int16_t current = 0;
      if (read_safe_position_retry(core, id, &current, 2U) != NECK_FAULT_NONE) {
        group_fault(core, id, NECK_FAULT_FEEDBACK_INVALID);
        return false;
      }
      remember_position(core, id, current);
    }
    if (position_distance((int16_t)axis->position, target) >
        NECK_SERVO_MAX_TARGET_DELTA) {
      return false;
    }
    const uint16_t speed =
        (cmd->speed[idx] == 0U) ? NECK_SERVO_DEFAULT_SPEED : cmd->speed[idx];
    const uint8_t accel = (cmd->acceleration[idx] == 0U)
                              ? NECK_SERVO_DEFAULT_ACCEL
                              : cmd->acceleration[idx];
    const uint16_t torque = (cmd->torque_limit[idx] == 0U)
                                ? NECK_SERVO_DEFAULT_TORQUE
                                : cmd->torque_limit[idx];
    if (speed > NECK_SERVO_SPEED_MAX || torque > NECK_SERVO_TORQUE_MAX) {
      return false;
    }
    motions[count].id = id;
    motions[count].acceleration = accel;
    motions[count].position = target;
    motions[count].speed = speed;
    motions[count].torque = torque;
    ++count;
  }

  neck_servo_frame_t frame;
  if (neck_servo_build_move_list(motions, count, &frame) != NECK_SERVO_PROTO_OK) {
    return false;
  }
  if (bus_transfer(core, &frame, false, NULL) != NECK_BUS_OK) {
    group_fault(core, 0U, NECK_FAULT_MOTION_TX);
    return false;
  }
  for (uint8_t i = 0U; i < count; ++i) {
    mark_target(core, motions[i].id, motions[i].position);
  }
  return true;
}

static uint8_t current_enabled_mask(const neck_servo_core_t *core) {
  uint8_t mask = 0U;
  for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
    if (core->axes[idx].safe_enabled != 0U) {
      mask |= (uint8_t)(1U << idx);
    }
  }
  return mask;
}

static uint8_t resolve_mask(
    const neck_servo_service_req_t *req, bool allow_zero_as_all) {
  if (req->axis_mask != 0U) {
    return req->axis_mask;
  }
  if (expected_id(req->servo_id)) {
    return axis_bit(req->servo_id);
  }
  if (allow_zero_as_all && req->servo_id == 0U) {
    return ALL_AXES_MASK;
  }
  return 0U;
}

void neck_servo_core_execute_service(
    neck_servo_core_t *core, const neck_servo_service_req_t *req,
    neck_servo_service_res_t *res) {
  if (res == NULL) {
    return;
  }
  memset(res, 0, sizeof(*res));
  if (core == NULL || !core->initialized || req == NULL) {
    res->status = NECK_SRV_STATUS_FAILED;
    return;
  }
  res->status = NECK_SRV_STATUS_OK;

  switch (req->op) {
  case NECK_OP_ENABLE: {
    const uint8_t mask = resolve_mask(req, false);
    if (mask == 0U || (req->axis_mask != 0U && req->servo_id != 0U)) {
      res->status = NECK_SRV_STATUS_BAD_ARGUMENT;
      break;
    }
    if (!enable_authorized(core)) {
      res->status = (core->startup_state == NECK_STARTUP_FAULT)
                        ? NECK_SRV_STATUS_FORBIDDEN
                        : NECK_SRV_STATUS_BUSY;
      break;
    }
    bool ok = true;
    int16_t single_pos = 0;
    for (uint8_t id = 1U; id <= NECK_SERVO_AXES; ++id) {
      if ((mask & axis_bit(id)) == 0U) {
        continue;
      }
      if (!safe_enable(core, id, &single_pos)) {
        if (core->startup_state == NECK_STARTUP_READY) {
          (void)disable_group(core, ALL_AXES_MASK);
        }
        res->status = NECK_SRV_STATUS_FAILED;
        ok = false;
        break;
      }
    }
    if (ok) {
      for (uint8_t id = 1U; id <= NECK_SERVO_AXES; ++id) {
        if ((mask & axis_bit(id)) == 0U) {
          continue;
        }
        const neck_fault_code_t held_err = read_held_axis(core, id, true);
        if (!enable_authorized(core)) {
          (void)disable_group(core, ALL_AXES_MASK);
          res->status = NECK_SRV_STATUS_FAILED;
          ok = false;
          break;
        }
        if (held_err != NECK_FAULT_NONE) {
          group_fault(core, id, held_err);
          res->status = NECK_SRV_STATUS_FAILED;
          ok = false;
          break;
        }
      }
    }
    if (ok && expected_id(req->servo_id) && req->axis_mask == 0U) {
      res->position_raw = single_pos;
    }
    break;
  }

  case NECK_OP_DISABLE: {
    const uint8_t mask = resolve_mask(req, true);
    if (mask == 0U || (req->axis_mask != 0U && req->servo_id != 0U)) {
      res->status = NECK_SRV_STATUS_BAD_ARGUMENT;
      break;
    }
    const uint8_t unconfirmed = disable_group(core, mask);
    if (unconfirmed != 0U) {
      group_fault(core, 0U, NECK_FAULT_OFF_UNCONFIRMED);
      res->status = NECK_SRV_STATUS_FAILED;
    }
    break;
  }

  case NECK_OP_SCAN: {
    const uint8_t off = disable_group(core, ALL_AXES_MASK);
    if (core->fault_latched || off != 0U) {
      res->status = NECK_SRV_STATUS_FORBIDDEN;
      break;
    }
    start_scan(core);
    break;
  }

  case NECK_OP_CLEAR_FAULT: {
    const uint8_t off = disable_group(core, ALL_AXES_MASK);
    if (off != 0U) {
      res->status = NECK_SRV_STATUS_FAILED;
      break;
    }
    core->fault_latched = false;
    core->estop_requested = false;
    if (!core->boot_turn_clear_closed) {
      for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
        if ((core->boot_turn_clear_verified & (uint8_t)(1U << idx)) == 0U) {
          memset(&core->boot_turn_clear[idx], 0,
                 sizeof(core->boot_turn_clear[idx]));
        }
      }
    }
    start_scan(core);
    break;
  }

  case NECK_OP_OFFSET_GET: {
    if (!expected_id(req->servo_id)) {
      res->status = NECK_SRV_STATUS_BAD_ARGUMENT;
      break;
    }
    int16_t offset = 0;
    uint16_t raw = 0U;
    const neck_bus_result_t r = offset_read(core, req->servo_id, &offset, &raw);
    if (r != NECK_BUS_OK) {
      res->status =
          (r == NECK_BUS_TIMEOUT) ? NECK_SRV_STATUS_TIMEOUT : NECK_SRV_STATUS_FAILED;
    } else {
      res->value = offset;
      res->raw_value = raw;
    }
    break;
  }

  case NECK_OP_OFFSET_SET: {
    if (!expected_id(req->servo_id) || req->value < NECK_SERVO_OFFSET_MIN ||
        req->value > NECK_SERVO_OFFSET_MAX) {
      res->status = NECK_SRV_STATUS_BAD_ARGUMENT;
      break;
    }
    if (!maintenance_allowed(core, req->servo_id)) {
      res->status = NECK_SRV_STATUS_FORBIDDEN;
      break;
    }
    int16_t applied = 0;
    uint16_t applied_raw = 0U;
    const bool ok = offset_write(
        core, req->servo_id, req->value, &applied, &applied_raw);
    request_axis_recheck(core, req->servo_id);
    if (!ok) {
      res->status = NECK_SRV_STATUS_FAILED;
    } else {
      res->value = applied;
      res->raw_value = applied_raw;
    }
    break;
  }

  case NECK_OP_OFFSET_WRITE_RAW: {
    if (!expected_id(req->servo_id)) {
      res->status = NECK_SRV_STATUS_BAD_ARGUMENT;
      break;
    }
    if (!maintenance_allowed(core, req->servo_id)) {
      res->status = NECK_SRV_STATUS_FORBIDDEN;
      break;
    }
    uint16_t applied_raw = 0U;
    const bool ok = offset_write_raw(
        core, req->servo_id, req->raw_value, &applied_raw);
    request_axis_recheck(core, req->servo_id);
    if (!ok) {
      res->status = NECK_SRV_STATUS_FAILED;
    } else {
      res->raw_value = applied_raw;
      res->value = neck_servo_decode_offset(applied_raw);
    }
    break;
  }

  case NECK_OP_OFFSET_CALIBRATE: {
    if (!expected_id(req->servo_id) ||
        (req->mode != NECK_CAL_MODE_UNLOAD_0X0B &&
         req->mode != NECK_CAL_MODE_HOLD_0X28_128)) {
      res->status = NECK_SRV_STATUS_BAD_ARGUMENT;
      break;
    }
    const bool has_ref = (req->flags & NECK_SRV_FLAG_HAS_REFERENCE) != 0U;
    if (has_ref && req->raw_value > 4095U) {
      res->status = NECK_SRV_STATUS_BAD_ARGUMENT;
      break;
    }
    int16_t applied = 0;
    uint16_t applied_raw = 0U;
    int16_t pos = 0;
    if (req->mode == NECK_CAL_MODE_UNLOAD_0X0B) {
      if (!maintenance_allowed(core, req->servo_id)) {
        res->status = NECK_SRV_STATUS_FORBIDDEN;
        break;
      }
      const bool ok = offset_calibrate_unload(
          core, req->servo_id, has_ref, req->raw_value,
          &applied, &applied_raw, &pos);
      request_axis_recheck(core, req->servo_id);
      if (!ok) {
        res->status = NECK_SRV_STATUS_FAILED;
      } else {
        res->value = applied;
        res->raw_value = applied_raw;
        res->position_raw = pos;
      }
    } else {
      if ((req->flags & NECK_SRV_FLAG_CONFIRM_HOLD_CAL) == 0U ||
          core->fault_latched || core->axes[req->servo_id - 1U].checked == 0U) {
        res->status = NECK_SRV_STATUS_FORBIDDEN;
        break;
      }
      const bool was_enabled = core->axes[req->servo_id - 1U].safe_enabled != 0U;
      const bool ok = offset_calibrate_hold(
          core, req->servo_id, has_ref, req->raw_value,
          &applied, &applied_raw, &pos);
      if (!was_enabled || !ok) {
        request_axis_recheck(core, req->servo_id);
      }
      if (!ok) {
        res->status = NECK_SRV_STATUS_FAILED;
      } else {
        res->value = applied;
        res->raw_value = applied_raw;
        res->position_raw = pos;
      }
    }
    break;
  }

  case NECK_OP_STATUS_SINGLE: {
    if (!expected_id(req->servo_id)) {
      res->status = NECK_SRV_STATUS_BAD_ARGUMENT;
      break;
    }
    neck_servo_status_packet_t status;
    const neck_bus_result_t r = read_data(
        core, req->servo_id, NECK_SERVO_REG_PRESENT_POSITION_L,
        NECK_SERVO_READ_DATA_MAX, &status);
    if (r != NECK_BUS_OK) {
      res->status =
          (r == NECK_BUS_TIMEOUT) ? NECK_SRV_STATUS_TIMEOUT : NECK_SRV_STATUS_FAILED;
      break;
    }
    const int16_t cur = neck_servo_decode_signed(get16(&status.data[13]));
    core->axes[req->servo_id - 1U].current = cur;
    core->axes[req->servo_id - 1U].current_valid = 1U;
    core->axes[req->servo_id - 1U].servo_error = status.servo_error;
    res->raw_value = get16(&status.data[0]);
    res->position_raw = neck_servo_decode_signed(res->raw_value);
    res->speed_raw = neck_servo_decode_signed(get16(&status.data[2]));
    res->load_raw = neck_servo_decode_load(get16(&status.data[4]));
    res->voltage_0p1v = status.data[6];
    res->temperature_c = status.data[7];
    res->servo_error = status.servo_error;
    res->value = cur;
    break;
  }

  case NECK_OP_PING: {
    if (!expected_id(req->servo_id)) {
      res->status = NECK_SRV_STATUS_BAD_ARGUMENT;
      break;
    }
    if (!ping(core, req->servo_id, false)) {
      res->status = NECK_SRV_STATUS_TIMEOUT;
    }
    break;
  }

  case NECK_OP_READ_REG: {
    if (!expected_id(req->servo_id) || req->reg_length == 0U ||
        req->reg_length > NECK_SERVO_READ_DATA_MAX) {
      res->status = NECK_SRV_STATUS_BAD_ARGUMENT;
      break;
    }
    neck_servo_status_packet_t status;
    const neck_bus_result_t r = read_data(
        core, req->servo_id, req->reg_address, req->reg_length, &status);
    if (r != NECK_BUS_OK) {
      res->status =
          (r == NECK_BUS_TIMEOUT) ? NECK_SRV_STATUS_TIMEOUT : NECK_SRV_STATUS_FAILED;
      break;
    }
    res->reg_length = status.data_length;
    res->servo_error = status.servo_error;
    memcpy(res->reg_data, status.data, status.data_length);
    break;
  }

  default:
    res->status = NECK_SRV_STATUS_NOT_SUPPORTED;
    break;
  }

  res->startup_state = (uint8_t)core->startup_state;
  res->fault_axis = core->fault_axis;
  res->fault_code = (uint8_t)core->fault_code;
  res->enabled_mask = current_enabled_mask(core);
  res->unconfirmed_mask = core->unconfirmed_mask;
}

void neck_servo_core_copy_state(
    const neck_servo_core_t *core, neck_servo_state_snapshot_t *out) {
  if (core == NULL || out == NULL) {
    return;
  }
  memset(out, 0, sizeof(*out));
  const uint32_t now = bus_now_ms(core);
  out->tick_ms = now;
  out->startup_state = (uint8_t)core->startup_state;
  out->startup_epoch = core->startup_epoch;
  out->fault_axis = core->fault_axis;
  out->fault_code = (uint8_t)core->fault_code;
  out->fault_latched = core->fault_latched;
  out->clear_no_ack_mask = core->boot_turn_clear_no_ack;

  for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
    const neck_servo_axis_t *axis = &core->axes[idx];
    const uint8_t bit = (uint8_t)(1U << idx);
    if (axis->detected != 0U) out->detected_mask |= bit;
    if (axis->online != 0U) out->online_mask |= bit;
    if (axis->checked != 0U) out->checked_mask |= bit;
    if (axis->safe_enabled != 0U) out->enabled_mask |= bit;
    if (axis->position_valid != 0U) {
      out->position_valid_mask |= bit;
      const uint32_t age = (uint32_t)(now - axis->position_time_ms);
      out->position_age_ms[idx] =
          (age > UINT16_MAX) ? UINT16_MAX : (uint16_t)age;
    } else {
      out->position_age_ms[idx] = UINT16_MAX;
    }
    if (axis->current_valid != 0U) out->current_valid_mask |= bit;
    if (axis->moving != 0U) out->moving_mask |= bit;
    if (axis->torque_unknown != 0U) out->torque_unknown_mask |= bit;
    if (axis->released != 0U) out->released_mask |= bit;

    out->position_raw[idx] = (int16_t)axis->position;
    out->target_raw[idx] = (int16_t)axis->target_position;
    out->current_raw[idx] = axis->current;
    out->servo_error[idx] = axis->servo_error;
  }

  out->bus_tx_errors = core->bus_tx_errors;
  out->bus_timeouts = core->bus_timeouts;
  out->bus_bad_replies = core->bus_bad_replies;
  if (core->bus.get_stats != NULL) {
    neck_bus_stats_t stats = {0};
    core->bus.get_stats(core->bus.ctx, &stats);
    out->uart_rx_overflows = stats.rx_overflow_count;
    out->uart_errors = stats.uart_error_count;
  }
}

bool neck_servo_snapshot_has_active_torque(
    const neck_servo_state_snapshot_t *snap) {
  if (snap == NULL) {
    return true;
  }
  return snap->enabled_mask != 0U ||
      ((snap->torque_unknown_mask & snap->detected_mask) != 0U);
}

bool neck_servo_snapshot_is_safe_for_dfu(
    const neck_servo_state_snapshot_t *snap) {
  if (snap == NULL ||
      snap->startup_state == (uint8_t)NECK_STARTUP_CHECKING) {
    return false;
  }
  return !neck_servo_snapshot_has_active_torque(snap);
}

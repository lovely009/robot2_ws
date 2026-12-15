#include "neck_servo_core.h"

#include <cassert>
#include <cstdint>
#include <cstring>

struct FakeServo {
  uint8_t regs[256]{};
  bool online = true;
  bool jammed = false;
  uint32_t clear_turns_count = 0U;
  uint32_t cal_0x0b_count = 0U;
  uint32_t cal_0x28_128_count = 0U;
};

struct FakeBus {
  uint32_t now = 0U;
  uint32_t transfer_cost_ms = 0U;
  FakeServo servos[NECK_SERVO_AXES]{};
  bool drop_next_tx = false;
  uint8_t timeout_id = 0U;
  uint32_t timeout_skip = 0U;
  uint32_t timeout_count = 0U;
  uint8_t transient_err_id = 0U;
  uint8_t transient_err_bits = 0U;
  uint32_t transient_err_count = 0U;

  void reset_defaults() {
    now = 0U;
    transfer_cost_ms = 0U;
    drop_next_tx = false;
    timeout_id = 0U;
    timeout_skip = 0U;
    timeout_count = 0U;
    transient_err_id = 0U;
    transient_err_bits = 0U;
    transient_err_count = 0U;
    for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
      FakeServo &s = servos[idx];
      std::memset(s.regs, 0, sizeof(s.regs));
      s.online = true;
      s.jammed = false;
      s.clear_turns_count = 0U;
      s.cal_0x0b_count = 0U;
      s.cal_0x28_128_count = 0U;

      // Single-turn limits [0, 4095], resolution=1, lock=1, present=2048
      s.regs[NECK_SERVO_REG_SECONDARY_ID] = 0U;
      s.regs[NECK_SERVO_REG_MIN_ANGLE] = 0x00U;
      s.regs[NECK_SERVO_REG_MIN_ANGLE + 1U] = 0x00U;
      s.regs[NECK_SERVO_REG_MIN_ANGLE + 2U] = 0xFFU;
      s.regs[NECK_SERVO_REG_MIN_ANGLE + 3U] = 0x0FU;
      s.regs[NECK_SERVO_REG_PHASE] = 0U;
      s.regs[NECK_SERVO_REG_RESOLUTION] = 1U;
      s.regs[NECK_SERVO_REG_RESOLUTION + 3U] = 0U;
      s.regs[NECK_SERVO_REG_TORQUE_ENABLE] = 0U;
      s.regs[NECK_SERVO_REG_LOCK] = 1U;
      set_pos(idx, 2048);
    }
  }

  void set_pos(uint8_t idx, int16_t pos) {
    const uint16_t enc = neck_servo_encode_position(pos);
    servos[idx].regs[NECK_SERVO_REG_PRESENT_POSITION_L] =
        static_cast<uint8_t>(enc & 0xFFU);
    servos[idx].regs[NECK_SERVO_REG_PRESENT_POSITION_L + 1U] =
        static_cast<uint8_t>((enc >> 8U) & 0xFFU);
  }
};

static uint32_t fake_now_ms(void *ctx) {
  return static_cast<FakeBus *>(ctx)->now;
}

static void fake_delay_ms(void *ctx, uint32_t ms) {
  static_cast<FakeBus *>(ctx)->now += ms;
}

static void apply_write_range(FakeBus *bus, uint8_t idx, uint8_t addr,
                              const uint8_t *data, uint8_t len) {
  FakeServo &s = bus->servos[idx];
  for (uint8_t i = 0U; i < len; ++i) {
    const uint8_t reg = static_cast<uint8_t>(addr + i);
    s.regs[reg] = data[i];
  }
  if (addr == NECK_SERVO_REG_TORQUE_ENABLE && len >= 1U &&
      data[0] == NECK_SERVO_TORQUE_HOLD_CAL_VALUE) {
    ++s.cal_0x28_128_count;
    s.regs[NECK_SERVO_REG_TORQUE_ENABLE] = 1U;
    bus->set_pos(idx, 2048);
  }
  if (addr <= NECK_SERVO_REG_GOAL_POSITION_L &&
      static_cast<uint16_t>(addr) + len >= NECK_SERVO_REG_GOAL_POSITION_L + 2U) {
    if (!s.jammed && s.regs[NECK_SERVO_REG_TORQUE_ENABLE] != 0U) {
      const uint16_t goal = static_cast<uint16_t>(
          s.regs[NECK_SERVO_REG_GOAL_POSITION_L] |
          (static_cast<uint16_t>(s.regs[NECK_SERVO_REG_GOAL_POSITION_L + 1U])
           << 8U));
      s.regs[NECK_SERVO_REG_PRESENT_POSITION_L] =
          static_cast<uint8_t>(goal & 0xFFU);
      s.regs[NECK_SERVO_REG_PRESENT_POSITION_L + 1U] =
          static_cast<uint8_t>((goal >> 8U) & 0xFFU);
    }
  }
}

static neck_bus_result_t fake_transfer(
    void *ctx, const neck_servo_frame_t *frame, bool require_reply,
    neck_servo_status_packet_t *status,
    neck_servo_protocol_result_t *proto_result) {
  FakeBus *bus = static_cast<FakeBus *>(ctx);
  bus->now += bus->transfer_cost_ms;
  if (proto_result != nullptr) {
    *proto_result = NECK_SERVO_PROTO_OK;
  }
  if (bus->drop_next_tx) {
    bus->drop_next_tx = false;
    return NECK_BUS_TX_ERROR;
  }

  const uint8_t id = frame->data[2];
  const uint8_t inst = frame->data[4];
  if (require_reply && bus->timeout_count > 0U &&
      (bus->timeout_id == 0U || bus->timeout_id == id)) {
    if (bus->timeout_skip > 0U) {
      --bus->timeout_skip;
    } else {
      --bus->timeout_count;
      return NECK_BUS_TIMEOUT;
    }
  }
  const uint8_t param_len = static_cast<uint8_t>(frame->data[3] - 2U);
  const uint8_t *params = &frame->data[5];

  auto run_single = [&](uint8_t idx) {
    FakeServo &s = bus->servos[idx];
    if (inst == 0x03U && param_len >= 2U) {
      apply_write_range(bus, idx, params[0], &params[1],
                        static_cast<uint8_t>(param_len - 1U));
    } else if (inst == 0x0AU) {
      ++s.clear_turns_count;
      int32_t pos = static_cast<int32_t>(neck_servo_decode_signed(
          static_cast<uint16_t>(s.regs[NECK_SERVO_REG_PRESENT_POSITION_L] |
                                (s.regs[NECK_SERVO_REG_PRESENT_POSITION_L + 1U]
                                 << 8U))));
      pos %= 4096;
      if (pos < 0) {
        pos += 4096;
      }
      bus->set_pos(idx, static_cast<int16_t>(pos));
    } else if (inst == 0x0BU) {
      ++s.cal_0x0b_count;
      bus->set_pos(idx, 2048);
    }
  };

  if (id == NECK_SERVO_BROADCAST_ID) {
    if (inst == 0x83U && param_len >= 2U) {
      const uint8_t addr = params[0];
      const uint8_t item_len = params[1];
      const uint8_t stride = static_cast<uint8_t>(item_len + 1U);
      for (uint8_t pos = 2U; pos + stride <= param_len; pos = static_cast<uint8_t>(pos + stride)) {
        const uint8_t sid = params[pos];
        if (sid >= 1U && sid <= NECK_SERVO_AXES && bus->servos[sid - 1U].online) {
          apply_write_range(bus, static_cast<uint8_t>(sid - 1U), addr,
                            &params[pos + 1U], item_len);
        }
      }
    } else {
      for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
        if (bus->servos[idx].online) {
          run_single(idx);
        }
      }
    }
    return NECK_BUS_OK;
  }

  if (id < 1U || id > NECK_SERVO_AXES || !bus->servos[id - 1U].online) {
    return require_reply ? NECK_BUS_TIMEOUT : NECK_BUS_OK;
  }

  FakeServo &s = bus->servos[id - 1U];
  if (inst == 0x02U && param_len >= 2U) {
    const uint8_t addr = params[0];
    const uint8_t rlen = params[1];
    uint8_t injected_err = 0U;
    if (bus->transient_err_count > 0U &&
        (bus->transient_err_id == 0U || bus->transient_err_id == id)) {
      --bus->transient_err_count;
      injected_err = bus->transient_err_bits;
    }
    if (status != nullptr) {
      status->id = id;
      status->servo_error =
          static_cast<uint8_t>(s.regs[NECK_SERVO_REG_STATUS] | injected_err);
      status->data_length = rlen;
      if (rlen > 0U) {
        std::memcpy(status->data, &s.regs[addr], rlen);
      }
      if (proto_result != nullptr && status->servo_error != 0U) {
        *proto_result = NECK_SERVO_PROTO_ERROR_DEVICE;
      }
    }
    return NECK_BUS_OK;
  }

  run_single(static_cast<uint8_t>(id - 1U));
  if (require_reply && status != nullptr) {
    status->id = id;
    status->servo_error = s.regs[NECK_SERVO_REG_STATUS];
    status->data_length = 0U;
  }
  return NECK_BUS_OK;
}

static neck_servo_bus_ops_t make_bus_ops(FakeBus &bus) {
  neck_servo_bus_ops_t ops{};
  ops.ctx = &bus;
  ops.transfer = fake_transfer;
  ops.now_ms = fake_now_ms;
  ops.delay_ms = fake_delay_ms;
  ops.get_stats = nullptr;
  return ops;
}

static void advance_ticks(neck_servo_core_t &core, FakeBus &bus, uint32_t ms,
                          uint32_t step_ms = 5U) {
  const uint32_t end = bus.now + ms;
  while (bus.now <= end) {
    neck_servo_core_tick(&core);
    bus.now += step_ms;
  }
}

static void boot_until_ready(neck_servo_core_t &core, FakeBus &bus) {
  for (uint32_t i = 0U; i < 300U; ++i) {
    neck_servo_core_tick(&core);
    if (core.startup_state == NECK_STARTUP_READY) {
      break;
    }
    bus.now += 5U;
  }
  assert(core.startup_state == NECK_STARTUP_READY);
}

static void test_startup_enable_hold_motion_and_estop() {
  FakeBus bus;
  bus.reset_defaults();
  const neck_servo_bus_ops_t ops = make_bus_ops(bus);

  neck_servo_core_t core{};
  neck_servo_core_init(&core, &ops);
  boot_until_ready(core, bus);

  neck_servo_state_snapshot_t snap{};
  neck_servo_core_copy_state(&core, &snap);
  assert(snap.startup_state == NECK_STARTUP_READY);
  assert(snap.detected_mask == 0xFFU);
  assert(snap.online_mask == 0xFFU);
  assert(snap.checked_mask == 0xFFU);
  assert(snap.enabled_mask == 0x00U);
  for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
    assert(bus.servos[idx].clear_turns_count >= 1U);
  }

  // Enable all 8 axes
  neck_servo_service_req_t req{};
  neck_servo_service_res_t res{};
  req.op = NECK_OP_ENABLE;
  req.axis_mask = 0xFFU;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);
  assert(res.enabled_mask == 0xFFU);

  // Valid motion within delta limit updates target & servo position
  neck_servo_motion_cmd_t cmd{};
  cmd.axis_mask = 0xFFU;
  for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
    cmd.position_raw[idx] = static_cast<int16_t>(2048 + 120);
  }
  assert(neck_servo_core_apply_motion(&core, &cmd));

  // Out-of-range delta (> NECK_SERVO_MAX_TARGET_DELTA) must be rejected cleanly
  cmd.position_raw[0] = static_cast<int16_t>(2168 + NECK_SERVO_MAX_TARGET_DELTA + 50);
  assert(!neck_servo_core_apply_motion(&core, &cmd));

  // Long silence without new motion commands must HOLD position & keep enabled
  advance_ticks(core, bus, 3500U, 5U);
  neck_servo_core_copy_state(&core, &snap);
  assert(snap.startup_state == NECK_STARTUP_READY);
  assert(!snap.fault_latched);
  assert(snap.enabled_mask == 0xFFU);

  // Explicit estop request unloads all 8 servos on next tick
  neck_servo_core_request_estop(&core);
  neck_servo_core_tick(&core);
  neck_servo_core_copy_state(&core, &snap);
  assert(snap.enabled_mask == 0x00U);
}

static void test_jam_protection_and_clear_fault() {
  FakeBus bus;
  bus.reset_defaults();
  const neck_servo_bus_ops_t ops = make_bus_ops(bus);

  neck_servo_core_t core{};
  neck_servo_core_init(&core, &ops);
  boot_until_ready(core, bus);
  // Advance beyond boot guard window so jam detection is active rather than boot motion guard
  advance_ticks(core, bus, NECK_SERVO_BOOT_GUARD_MS + 50U, 5U);

  neck_servo_service_req_t req{};
  neck_servo_service_res_t res{};
  req.op = NECK_OP_ENABLE;
  req.axis_mask = 0xFFU;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);

  // Freeze axis 3 while commanding a large move (> NECK_SERVO_JAM_ERROR_LIMIT)
  bus.servos[2].jammed = true;
  neck_servo_motion_cmd_t cmd{};
  cmd.axis_mask = (1U << 2U);
  cmd.position_raw[2] = static_cast<int16_t>(2048 + 300);
  assert(neck_servo_core_apply_motion(&core, &cmd));

  advance_ticks(core, bus, NECK_SERVO_JAM_GRACE_MS + 500U, 5U);

  neck_servo_state_snapshot_t snap{};
  neck_servo_core_copy_state(&core, &snap);
  assert(snap.fault_latched);
  assert(snap.startup_state == NECK_STARTUP_FAULT);
  assert(snap.fault_axis == 3U);
  assert(snap.fault_code == NECK_FAULT_JAM);
  assert(snap.enabled_mask == 0x00U);

  // Unjam and clear fault -> re-scans and recovers READY
  bus.servos[2].jammed = false;
  req = neck_servo_service_req_t{};
  req.op = NECK_OP_CLEAR_FAULT;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);
  boot_until_ready(core, bus);
  neck_servo_core_copy_state(&core, &snap);
  assert(!snap.fault_latched);
  assert(snap.startup_state == NECK_STARTUP_READY);
}

static void test_offsets_and_calibration_modes() {
  FakeBus bus;
  bus.reset_defaults();
  const neck_servo_bus_ops_t ops = make_bus_ops(bus);

  neck_servo_core_t core{};
  neck_servo_core_init(&core, &ops);
  boot_until_ready(core, bus);

  // Offset set + get roundtrip
  neck_servo_service_req_t req{};
  neck_servo_service_res_t res{};
  req.op = NECK_OP_OFFSET_SET;
  req.servo_id = 2U;
  req.value = -120;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);
  assert(res.value == -120);
  assert(res.raw_value == neck_servo_encode_offset(-120));

  req = neck_servo_service_req_t{};
  req.op = NECK_OP_OFFSET_GET;
  req.servo_id = 2U;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);
  assert(res.value == -120);

  // Tick re-checks axis 2 after maintenance
  boot_until_ready(core, bus);

  // Unload 0x0B calibration succeeds when disabled
  req = neck_servo_service_req_t{};
  req.op = NECK_OP_OFFSET_CALIBRATE;
  req.servo_id = 2U;
  req.mode = NECK_CAL_MODE_UNLOAD_0X0B;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);
  assert(bus.servos[1].cal_0x0b_count == 1U);
  boot_until_ready(core, bus);

  // Hold 0x28=128 calibration must require explicit confirmation flag
  req = neck_servo_service_req_t{};
  req.op = NECK_OP_OFFSET_CALIBRATE;
  req.servo_id = 2U;
  req.mode = NECK_CAL_MODE_HOLD_0X28_128;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_FORBIDDEN);

  // With confirmation flag set -> writes 0x28 = 128
  req.flags = NECK_SRV_FLAG_CONFIRM_HOLD_CAL;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);
  assert(bus.servos[1].cal_0x28_128_count == 1U);
}

static void test_mid_enable_estop_callback_preempts() {
  FakeBus bus;
  bus.reset_defaults();
  static bool estop_flag = false;
  static uint32_t delay_calls = 0U;
  estop_flag = false;
  delay_calls = 0U;
  neck_servo_bus_ops_t ops = make_bus_ops(bus);
  ops.delay_ms = [](void *ctx, uint32_t ms) {
    auto *b = static_cast<FakeBus *>(ctx);
    b->now += ms;
    if (++delay_calls >= 2U) {
      estop_flag = true;
    }
  };
  ops.estop_pending = [](void *) -> bool { return estop_flag; };

  neck_servo_core_t core{};
  neck_servo_core_init(&core, &ops);
  boot_until_ready(core, bus);
  estop_flag = false;
  delay_calls = 0U;

  neck_servo_service_req_t req{};
  neck_servo_service_res_t res{};
  req.op = NECK_OP_ENABLE;
  req.axis_mask = 0xFFU;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_FAILED);
  assert(res.enabled_mask == 0U);
  for (uint8_t i = 0U; i < NECK_SERVO_AXES; ++i) {
    assert(bus.servos[i].regs[NECK_SERVO_REG_TORQUE_ENABLE] == 0U);
  }
}

static void test_dfu_torque_gate_unconnected_vs_detected() {
  // 1) 未接颈部舵机：开机自检中保守拦截；自检结束（detected_mask == 0）后放行 DFU。
  FakeBus empty_bus;
  empty_bus.reset_defaults();
  for (uint8_t i = 0U; i < NECK_SERVO_AXES; ++i) {
    empty_bus.servos[i].online = false;
  }
  neck_servo_bus_ops_t empty_ops = make_bus_ops(empty_bus);
  neck_servo_core_t empty_core{};
  neck_servo_core_init(&empty_core, &empty_ops);
  neck_servo_state_snapshot_t snap{};
  neck_servo_core_copy_state(&empty_core, &snap);
  assert(snap.startup_state == NECK_STARTUP_CHECKING);
  assert(!neck_servo_snapshot_is_safe_for_dfu(&snap));

  for (int i = 0; i < 400; ++i) {
    empty_bus.now += 20U;
    neck_servo_core_tick(&empty_core);
    neck_servo_core_copy_state(&empty_core, &snap);
    if (snap.startup_state != NECK_STARTUP_CHECKING) break;
  }
  assert(snap.startup_state == NECK_STARTUP_FAULT);
  assert(snap.detected_mask == 0U && snap.enabled_mask == 0U);
  assert(!neck_servo_snapshot_has_active_torque(&snap));
  assert(neck_servo_snapshot_is_safe_for_dfu(&snap));
  // 模拟断链急停在无舵机总线上全轴广播卸力无 ACK，使 torque_unknown_mask 置为 0xFF 后仍须放行 DFU。
  neck_servo_core_request_estop(&empty_core);
  empty_bus.now += 20U;
  neck_servo_core_tick(&empty_core);
  neck_servo_core_copy_state(&empty_core, &snap);
  assert(snap.detected_mask == 0U && snap.torque_unknown_mask == 0xFFU);
  assert(!neck_servo_snapshot_has_active_torque(&snap));
  assert(neck_servo_snapshot_is_safe_for_dfu(&snap));

  // 2) 已检测到舵机在线：已确认卸力时放行；使能或已检测轴丢失卸力确认时严格拦截。
  neck_servo_state_snapshot_t detected_snap{};
  detected_snap.startup_state = NECK_STARTUP_READY;
  detected_snap.detected_mask = 0x03U;
  detected_snap.enabled_mask = 0U;
  detected_snap.torque_unknown_mask = 0xFCU; // 仅未接入的高位轴未知，已接入轴均已确认卸力
  assert(!neck_servo_snapshot_has_active_torque(&detected_snap));
  assert(neck_servo_snapshot_is_safe_for_dfu(&detected_snap));

  detected_snap.torque_unknown_mask = 0x02U; // 已接入的轴 2 卸力未确认 -> 必须拦截
  assert(neck_servo_snapshot_has_active_torque(&detected_snap));
  assert(!neck_servo_snapshot_is_safe_for_dfu(&detected_snap));

  detected_snap.torque_unknown_mask = 0U;
  detected_snap.enabled_mask = 0x01U; // 轴 1 仍使能 -> 必须拦截
  assert(neck_servo_snapshot_has_active_torque(&detected_snap));
  assert(!neck_servo_snapshot_is_safe_for_dfu(&detected_snap));
}

static void test_enable_transient_timeout_retry_and_persistent_fault() {
  FakeBus bus;
  bus.reset_defaults();
  const neck_servo_bus_ops_t ops = make_bus_ops(bus);

  neck_servo_core_t core{};
  neck_servo_core_init(&core, &ops);
  boot_until_ready(core, bus);

  // 1) 使能阶段 7 号舵机发生 1 次瞬态读超时：有限重试后须平稳完成 8 轴使能。
  bus.timeout_id = 7U;
  bus.timeout_skip = 6U; // 跳过前段 config 检查，落在写目标位后的校验/稳态采样阶段
  bus.timeout_count = 1U;
  neck_servo_service_req_t req{};
  neck_servo_service_res_t res{};
  req.op = NECK_OP_ENABLE;
  req.axis_mask = 0xFFU;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);
  assert(res.enabled_mask == 0xFFU);
  assert(bus.timeout_count == 0U);

  // 卸载后测试 2 次连续超时：仍须保守报错并全部卸力。
  req = neck_servo_service_req_t{};
  req.op = NECK_OP_DISABLE;
  req.axis_mask = 0xFFU;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);
  assert(res.enabled_mask == 0x00U);

  bus.timeout_id = 7U;
  bus.timeout_skip = 6U;
  bus.timeout_count = 2U;
  req = neck_servo_service_req_t{};
  req.op = NECK_OP_ENABLE;
  req.axis_mask = 0xFFU;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_FAILED);
  assert(res.enabled_mask == 0x00U);
  assert(res.fault_axis == 7U);
  assert(res.fault_code == NECK_FAULT_ENABLE_FAIL);
}

static void test_monitor_cadence_resists_1ms_transfer_jitter() {
  FakeBus bus;
  bus.reset_defaults();
  const neck_servo_bus_ops_t ops = make_bus_ops(bus);

  neck_servo_core_t core{};
  neck_servo_core_init(&core, &ops);
  boot_until_ready(core, bus);

  // 模拟 STM32 5ms 固定节拍下，每次 UART9 读跨越 1ms 滴答边界：
  // 监控周期仍须保持 200Hz（40ms 满 8 轴一轮），而非隔拍掉到 100Hz（80ms/轮）。
  bus.transfer_cost_ms = 1U;
  uint32_t tick_ms = bus.now + 5U;
  for (uint32_t i = 0U; i < 16U; ++i) {
    bus.now = tick_ms;
    neck_servo_core_tick(&core);
    tick_ms += 5U;
  }
  bus.now = tick_ms;
  neck_servo_state_snapshot_t snap{};
  neck_servo_core_copy_state(&core, &snap);
  for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
    assert(snap.position_age_ms[idx] <= 45U);
  }
}

static void test_apply_motion_stale_position_transient_timeout_retry() {
  FakeBus bus;
  bus.reset_defaults();
  const neck_servo_bus_ops_t ops = make_bus_ops(bus);

  neck_servo_core_t core{};
  neck_servo_core_init(&core, &ops);
  boot_until_ready(core, bus);

  neck_servo_service_req_t req{};
  neck_servo_service_res_t res{};
  req.op = NECK_OP_ENABLE;
  req.axis_mask = 0xFFU;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);

  // 先执行一次正常运动清除 hold_pending，再让位置反馈过期进入 apply_motion 回读分支。
  neck_servo_motion_cmd_t cmd{};
  cmd.axis_mask = 0xFFU;
  for (uint8_t idx = 0U; idx < NECK_SERVO_AXES; ++idx) {
    cmd.position_raw[idx] = 2050;
  }
  assert(neck_servo_core_apply_motion(&core, &cmd));

  // 1) 位置过期 + 3 号轴 1 次瞬态读超时：重试成功，不误卸力。
  bus.now += NECK_SERVO_POSITION_MAX_AGE_MS + 10U;
  bus.timeout_id = 3U;
  bus.timeout_skip = 0U;
  bus.timeout_count = 1U;
  cmd.position_raw[2] = 2060;
  assert(neck_servo_core_apply_motion(&core, &cmd));
  assert(bus.timeout_count == 0U);
  neck_servo_state_snapshot_t snap{};
  neck_servo_core_copy_state(&core, &snap);
  assert(!snap.fault_latched);
  assert(snap.enabled_mask == 0xFFU);

  // 2) 位置过期 + 3 号轴连续 2 次读超时：保守触发 FEEDBACK_INVALID 并全组卸力。
  bus.now += NECK_SERVO_POSITION_MAX_AGE_MS + 10U;
  bus.timeout_id = 3U;
  bus.timeout_skip = 0U;
  bus.timeout_count = 2U;
  cmd.position_raw[2] = 2070;
  assert(!neck_servo_core_apply_motion(&core, &cmd));
  neck_servo_core_copy_state(&core, &snap);
  assert(snap.fault_latched);
  assert(snap.fault_axis == 3U);
  assert(snap.fault_code == NECK_FAULT_FEEDBACK_INVALID);
  assert(snap.enabled_mask == 0x00U);
}

static void test_monitor_transient_encoder_error_confirm_and_persistent_fault() {
  FakeBus bus;
  bus.reset_defaults();
  const neck_servo_bus_ops_t ops = make_bus_ops(bus);

  neck_servo_core_t core{};
  neck_servo_core_init(&core, &ops);
  boot_until_ready(core, bus);
  advance_ticks(core, bus, NECK_SERVO_BOOT_GUARD_MS + 50U, 5U);

  neck_servo_service_req_t req{};
  neck_servo_service_res_t res{};
  req.op = NECK_OP_ENABLE;
  req.axis_mask = 0xFFU;
  neck_servo_core_execute_service(&core, &req, &res);
  assert(res.status == NECK_SRV_STATUS_OK);

  // 1) 3 号轴单帧偶发磁编码器报错：立即二次回读确认正常，不误卸力，保留 bad_replies 计数。
  bus.transient_err_id = 3U;
  bus.transient_err_bits = NECK_SERVO_ENCODER_ERROR_BIT;
  bus.transient_err_count = 1U;
  advance_ticks(core, bus, 60U, 5U);
  assert(bus.transient_err_count == 0U);
  neck_servo_state_snapshot_t snap{};
  neck_servo_core_copy_state(&core, &snap);
  assert(!snap.fault_latched);
  assert(snap.enabled_mask == 0xFFU);
  assert(snap.bus_bad_replies == 1U);

  // 2) 3 号轴持续磁编码器报错：二次回读仍异常，立即锁存 FEEDBACK_INVALID 并全组卸力。
  bus.servos[2].regs[NECK_SERVO_REG_STATUS] = NECK_SERVO_ENCODER_ERROR_BIT;
  for (uint32_t i = 0U; i < 16U; ++i) {
    bus.now += 5U;
    neck_servo_core_tick(&core);
    neck_servo_core_copy_state(&core, &snap);
    if (snap.fault_latched) {
      break;
    }
  }
  assert(snap.fault_latched);
  assert(snap.startup_state == NECK_STARTUP_FAULT);
  assert(snap.fault_axis == 3U);
  assert(snap.fault_code == NECK_FAULT_FEEDBACK_INVALID);
  assert(snap.enabled_mask == 0x00U);
}

int main() {
  test_startup_enable_hold_motion_and_estop();
  test_jam_protection_and_clear_fault();
  test_offsets_and_calibration_modes();
  test_mid_enable_estop_callback_preempts();
  test_dfu_torque_gate_unconnected_vs_detected();
  test_enable_transient_timeout_retry_and_persistent_fault();
  test_monitor_cadence_resists_1ms_transfer_jitter();
  test_apply_motion_stale_position_transient_timeout_retry();
  test_monitor_transient_encoder_error_confirm_and_persistent_fault();
  return 0;
}

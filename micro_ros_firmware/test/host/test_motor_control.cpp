// motor_control 宿主测试：发现与生命周期、命令/轨迹仲裁、配置事务、
// 参数比对、限值钳制与安全帧重试。含内部状态白盒断言。
// tick 为 MCU 单调毫秒，支持 uint32 回绕。

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "motor_control_internal.h"
#include "motor_control_profile.h"

// ---------------------------------------------------------------------------
// 助手
// ---------------------------------------------------------------------------

static const motor_protocol_adapter_t *g_adapters[2];

static void bind_real_adapters() {
  g_adapters[0] = &motor_protocol_vaxor_adapter;
  g_adapters[1] = &motor_protocol_cerb_adapter;
}

static bool find_profile(const char *name, size_t *out_index) {
  for (size_t i = 0; i < motor_control_profile_count(); ++i) {
    if (strcmp(motor_control_profile_at(i)->model_name, name) == 0) {
      *out_index = i;
      return true;
    }
  }
  return false;
}

static motor_protocol_raw_frame_t raw_frame(uint8_t bus, uint32_t id, size_t len,
    const uint8_t *data, uint32_t tick) {
  motor_protocol_raw_frame_t f = {};
  f.bus_index = bus;
  f.can_id = id;
  f.is_fd = true;
  f.dlc = (uint8_t)len;
  f.rx_tick_ms = tick;
  if (data != nullptr) {
    memcpy(f.data, data, len > MOTOR_PROTOCOL_MAX_FRAME_BYTES
                             ? MOTOR_PROTOCOL_MAX_FRAME_BYTES
                             : len);
  }
  return f;
}

// vaxor 12B 反馈帧（电机侧 SI，经 codec 打包成线协议）。
static motor_protocol_raw_frame_t vaxor_reply(uint16_t node, double motor_pos,
    double motor_vel, double current_a,
    uint32_t tick) {
  motor_protocol_joint_state_t wire = {motor_pos, motor_vel, current_a};
  uint8_t data[12];
  motor_protocol_pack_vaxor_reply(node, &wire, data);
  return raw_frame(0, motor_protocol_vaxor_reply_id(node), 12, data, tick);
}

// vaxor 20B 状态帧（fault 非零触发 fault_active）。
static motor_protocol_raw_frame_t vaxor_status(uint16_t node, uint32_t fault,
    uint32_t tick) {
  motor_protocol_joint_state_t wire = {0.0, 0.0, 0.0};
  uint8_t data[20];
  motor_protocol_pack_vaxor_status(node, &wire, 48.0, fault, 1, 0, 0, 1, data);
  return raw_frame(0, motor_protocol_vaxor_status_id(node), 20, data, tick);
}

// CERB 反馈：位置码 1820 = 10°，电机侧速度 120 rpm，Iq 码 2000 × 20mA = 40A。
static motor_protocol_raw_frame_t cerb_feedback(uint16_t node, uint32_t tick) {
  uint8_t data[12] = {};
  data[0] = 0x07; data[1] = 0x1c;
  data[2] = 0x00; data[3] = 0x78;
  data[4] = 0x07; data[5] = 0xd0;
  return raw_frame(0, 0x300U + node, 12, data, tick);
}

// CERB 故障帧：data[11] bit5 置位（厂家故障位，decode 判 fault_active）。
static motor_protocol_raw_frame_t cerb_fault(uint16_t node, uint32_t tick) {
  motor_protocol_raw_frame_t f = cerb_feedback(node, tick);
  f.data[11] |= 0x20U;
  return f;
}

static motor_control_command_snapshot_t make_snapshot(uint32_t seq, uint32_t tick) {
  motor_control_command_snapshot_t s = {};
  s.sequence = seq;
  s.received_tick_ms = tick;
  s.valid_until_tick_ms = tick + 30U;
  return s;
}

static void snapshot_add(motor_control_command_snapshot_t *s, uint16_t motor_id,
    float pos, float vel, float effort) {
  s->targets[s->target_count].motor_id = motor_id;
  s->targets[s->target_count].position_rad = pos;
  s->targets[s->target_count].velocity_rad_s = vel;
  s->targets[s->target_count].effort_nm = effort;
  s->target_count++;
}

// 取走全部待发送帧（冲缓冲用）。
static size_t flush_tx(motor_control_context_t *ctx,
    motor_protocol_tx_frame_t *out, size_t capacity) {
  return motor_control_collect_tx(ctx, out, capacity);
}

static size_t count_tx_class(motor_control_context_t *ctx,
    motor_protocol_tx_class_t cls) {
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  size_t total = 0;
  for (;;) {
    size_t n = motor_control_collect_tx(ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
    if (n == 0) {
      break;
    }
    for (size_t i = 0; i < n; ++i) {
      if (frames[i].tx_class == cls) {
        total++;
      }
    }
  }
  return total;
}

// 取指定电机的 DEV_INIT 事件（state + 不一致槽位位图）。drain 是消费性的，
// 同一条用例里要在别的 events_contain 之前调用。
static bool take_dev_init_event(motor_control_context_t *ctx, uint16_t motor_id,
    uint16_t *out_state, uint32_t *out_detail) {
  motor_control_event_t events[64];
  bool found = false;
  size_t n;
  while ((n = motor_control_drain_events(ctx, events, 64)) > 0) {
    for (size_t i = 0; i < n; ++i) {
      if (events[i].type == MOTOR_CONTROL_EVENT_DEV_INIT &&
          events[i].motor_id == motor_id) {
        if (out_state != nullptr) *out_state = events[i].reason;
        if (out_detail != nullptr) *out_detail = events[i].request_id;
        found = true;
      }
    }
  }
  return found;
}

// 事件断言：循环 drain 至空，扫描全部事件（drain 是消费性的，不能只取一次）。
static bool events_contain(motor_control_context_t *ctx,
    motor_control_event_type_t type, uint16_t motor_id) {
  motor_control_event_t events[64];
  bool found = false;
  size_t n;
  while ((n = motor_control_drain_events(ctx, events, 64)) > 0) {
    for (size_t i = 0; i < n; ++i) {
      if (events[i].type == type &&
          (motor_id == 0 || events[i].motor_id == motor_id)) {
        found = true;
      }
    }
  }
  return found;
}

static bool has_result_event(motor_control_context_t *ctx, uint32_t request_id,
    uint16_t reason) {
  motor_control_event_t events[64];
  bool found = false;
  size_t n;
  while ((n = motor_control_drain_events(ctx, events, 64)) > 0) {
    for (size_t i = 0; i < n; ++i) {
      if (events[i].type == MOTOR_CONTROL_EVENT_CONFIG_RESULT &&
          events[i].request_id == request_id && events[i].reason == reason) {
        found = true;
      }
    }
  }
  return found;
}


static const motor_control_param_view_t *view_of(motor_control_context_t *ctx,
    uint16_t motor_id) {
  static motor_control_param_view_t cache[MOTOR_CONTROL_MAX_MOTORS];
  const size_t n = motor_control_copy_param_views(ctx, cache, MOTOR_CONTROL_MAX_MOTORS);
  for (size_t i = 0; i < n; ++i) {
    if (cache[i].motor_id == motor_id) {
      return &cache[i];
    }
  }
  return nullptr;
}

// 黑盒原则下仅存的只读窥视：生命周期断言经公共头 entries 数组完成。
static const motor_control_entry_t *entry_of(motor_control_context_t *ctx,
    uint16_t motor_id) {
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    if (ctx->entries[i].used && ctx->entries[i].motor_id == motor_id) {
      return &ctx->entries[i];
    }
  }
  assert(false && "entry not found");
  return nullptr;
}

// 有没有"已写未保存"的台。新模型逐台记脏位（entry->record_dirty_slots），
// 没有全局标志了——旧 API motor_control_take_record_dirty 已被删除，因为它会
// 成为"需要保存"的第二个真相源，与逐台脏位漂移。
static bool any_record_dirty(const motor_control_context_t *ctx) {
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    if (ctx->entries[i].used && ctx->entries[i].record_dirty_slots != 0U) {
      return true;
    }
  }
  return false;
}

// ---- 设备身份读取（CERB SDO 0x1008）测试侧驱动器 --------------------------
//
// 与固件 adapter 对向实现同一线协议：上传发起应答（0x41 + 索引/子索引 +
// 总字节数）与分段应答（byte0 = 000 t nnn c，数据在 byte1..7）。

static motor_protocol_raw_frame_t sdo_initiate_response(uint16_t node,
    size_t total,
    uint32_t tick) {
  uint8_t data[8] = {0x41, 0x08, 0x10, 0x00, 0, 0, 0, 0};
  data[4] = (uint8_t)(total & 0xFFU);
  data[5] = (uint8_t)((total >> 8) & 0xFFU);
  return raw_frame(0, 0x580U + node, 8, data, tick);
}

static motor_protocol_raw_frame_t sdo_segment_response(
    uint16_t node, uint8_t toggle, const uint8_t *payload, size_t payload_len,
    bool last, uint32_t tick) {
  uint8_t data[8] = {0};
  const size_t unused = last ? 7U - payload_len : 0U;
  data[0] = (uint8_t)(((toggle & 1U) << 4) | ((unused & 0x07U) << 1) |
      (last ? 1U : 0U));
  memcpy(&data[1], payload, payload_len);
  return raw_frame(0, 0x580U + node, 8, data, tick);
}

// 加速传输应答（单帧回全量，n = 未用字节数）。CANopen 加速传输上限 4 字节，
// 故只用于短串用例。
static motor_protocol_raw_frame_t sdo_expedited_response(uint16_t node,
    const char *text,
    uint32_t tick) {
  const size_t len = strlen(text);
  assert(len <= 4U);
  uint8_t data[8] = {0};
  data[0] = (uint8_t)(0x43U | ((uint8_t)(4U - len) << 2));
  data[1] = 0x08;
  data[2] = 0x10;
  data[3] = 0x00;
  memcpy(&data[4], text, len);
  return raw_frame(0, 0x580U + node, 8, data, tick);
}

// 走完一次完整身份读取事务（事务每节拍至多推进一步，故逐段喂 service）。
static void feed_identity(motor_control_context_t *ctx, uint16_t node,
    const char *identity, uint32_t tick) {
  const size_t len = strlen(identity);
  motor_control_service(ctx, tick); // 阶段 0：上传发起
  motor_protocol_raw_frame_t ack = sdo_initiate_response(node, len, tick + 1U);
  motor_control_on_raw_frame(ctx, &ack);
  size_t offset = 0U;
  uint8_t toggle = 0U;
  while (offset < len) {
    motor_control_service(ctx, tick + 2U + 2U * (uint32_t)toggle);
    const size_t chunk = (len - offset) > 7U ? 7U : (len - offset);
    const bool last = (offset + chunk) >= len;
    motor_protocol_raw_frame_t seg =
        sdo_segment_response(node, toggle, (const uint8_t *)identity + offset,
        chunk, last, tick + 3U + 2U * (uint32_t)toggle);
    motor_control_on_raw_frame(ctx, &seg);
    offset += chunk;
    toggle = (uint8_t)((toggle + 1U) & 1U);
  }
}

static void enable_test_motor(motor_control_context_t *ctx, uint16_t motor_id,
    uint32_t tick) {
  motor_protocol_config_request_t enable{};
  enable.request_id = 1U;
  enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  enable.motor_id = motor_id;
  enable.enable = true;
  assert(motor_control_submit_config(ctx, &enable, tick));
}

// 完整使能链路（vaxor 路径）：反馈 → 自动绑定（协议内唯一型号）→ 连接 → 授权。
static void bring_vaxor_to_ready(motor_control_context_t *ctx, uint16_t motor_id,
    const char *profile_name, uint32_t tick) {
  motor_protocol_raw_frame_t f = vaxor_reply(motor_id, 0.0, 0.0, 0.0, tick);
  motor_control_on_raw_frame(ctx, &f);
  motor_control_service(ctx, tick + 1U); // 识别在服务节拍上发起
  size_t idx;
  assert(find_profile(profile_name, &idx));
  // vaxor 无身份读对象：内核按"协议内唯一型号"兜底绑定，无需上层干预。
  assert(entry_of(ctx, motor_id)->profile == motor_control_profile_at(idx));
  // 首帧发生于型号未绑定、运动量为 NaN；绑定后补一帧真实反馈建立运动龄。
  motor_protocol_raw_frame_t ready_feedback =
      vaxor_reply(motor_id, 0.0, 0.0, 0.0, tick + 1U);
  motor_control_on_raw_frame(ctx, &ready_feedback);
  motor_control_set_agent_connected(ctx, true, tick);
  assert(motor_control_set_authorization(ctx, true, tick));
  assert(entry_of(ctx, motor_id)->dev_init == MOTOR_CONTROL_DEV_INIT_NA);
  // 运动用例显式武装；发现设备本身不再隐式使能。
  enable_test_motor(ctx, motor_id, tick + 2U);
}

// 完整使能链路（CERB 路径）：反馈 → 读设备自报身份 → 命中目录即绑定 →
// 连接 → 授权。
// ---------------------------------------------------------------------------
// 设备参数（CERB 0x607D:01/:02、0x6080、0x2538、0x2650:00、0x2541）：上电回读 → 与固件记录比对。
// ---------------------------------------------------------------------------

// 设备六个管理对象的顺序（与 adapter 的 REFRESH 阶段同序）。
static const uint16_t kDevIndex[MOTOR_PROTOCOL_PARAM_SLOT_COUNT] = {
  0x607DU, 0x607DU, 0x6080U, 0x2538U, 0x2650U, 0x2541U, 0x2546U, 0x2530U, 0x2544U, 0x2545U, 0x2542U, 0x2543U};
// 子索引与 adapter 的 REFRESH 阶段表一致；安全槽为 0x2650:00，
// :01/:02 返回 ABORT 0x06090011。
static const uint8_t kDevSub[MOTOR_PROTOCOL_PARAM_SLOT_COUNT] = {1U, 2U, 0U,
                                                                 0U, 0U, 0U};

static motor_protocol_raw_frame_t sdo_read_ack(uint16_t node, uint8_t stage,
    uint32_t value, uint32_t tick) {
  uint8_t payload[8] = {0x43U,
                        (uint8_t)(kDevIndex[stage] & 0xFFU),
                        (uint8_t)(kDevIndex[stage] >> 8U),
                        kDevSub[stage],
                        (uint8_t)(value & 0xFFU),
                        (uint8_t)((value >> 8U) & 0xFFU),
                        (uint8_t)((value >> 16U) & 0xFFU),
                        (uint8_t)((value >> 24U) & 0xFFU)};
  motor_protocol_raw_frame_t f = raw_frame(0, 0x580U + node, 8, payload, tick);
  f.is_fd = false;
  return f;
}

static motor_protocol_raw_frame_t sdo_write_ack(uint16_t node, uint16_t index,
    uint8_t sub, uint32_t tick) {
  uint8_t payload[8] = {0x60U, (uint8_t)(index & 0xFFU),
                        (uint8_t)(index >> 8U), sub, 0U, 0U, 0U, 0U};
  motor_protocol_raw_frame_t f = raw_frame(0, 0x580U + node, 8, payload, tick);
  f.is_fd = false;
  return f;
}

// 上电归一的一次驱动（0a）：定义在 feed_safety_write/feed_direction_write 之后
// （本函数由它们实现），这里先声明——feed_device_params 要用。
static uint32_t feed_boot_normalize(motor_control_context_t *ctx, uint16_t node,
    uint32_t tick);

// 走完一次 REFRESH_PARAMS：逐阶段 service 出请求 → 喂对应应答。
// 返回结束时的时间戳。keepalive 为真时每阶段夹带周期心跳 + 新命令快照，
// 让"运行中回读"的用例在该事务期间保持 ACTIVE（否则 30ms 快照缺席级联会
// 先把电机软停，掩盖被测路径）。
// out_saw_p0：本事务期间是否观测到该节点的 P0 帧（软停等安全帧）。喂帧过程
// 会清空待发队列，事后 flush 看不到已被取走的帧，故在 drain 时顺手记录。
static uint32_t feed_device_params(motor_control_context_t *ctx, uint16_t node,
    const uint32_t raw[MOTOR_PROTOCOL_PARAM_SLOT_COUNT],
    uint32_t tick, bool keepalive,
    bool *out_saw_p0 = nullptr) {
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  // 上电归一（0a）必须先走完，0b 的回读才有发起时机。测试侧统一在这里前置，
  // 于是绝大多数既有用例无需改动——只有"故意不回读"的失败注入用例要显式处理。
  uint32_t t = feed_boot_normalize(ctx, node, tick);
  for (uint8_t stage = 0U; stage < MOTOR_PROTOCOL_PARAM_SLOT_COUNT; ++stage) {
    if (keepalive) {
      motor_control_command_snapshot_t snap = make_snapshot(1000U + stage, t);
      snapshot_add(&snap, node, 0.1f, 0.0f, 0.0f);
      (void)motor_control_apply_command_snapshot(ctx, &snap, t);
    }
    motor_control_service(ctx, t);
    const size_t drained =
        motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
    for (size_t k = 0U; out_saw_p0 != nullptr && k < drained; ++k) {
      if (drain[k].tx_class == MOTOR_PROTOCOL_TX_CLASS_P0 &&
          drain[k].can_id == 0x110U + node) {
        *out_saw_p0 = true;
      }
    }
    if (keepalive) {
      motor_protocol_raw_frame_t hb = cerb_feedback(node, t);
      motor_control_on_raw_frame(ctx, &hb);
    }
    motor_protocol_raw_frame_t ack =
        sdo_read_ack(node, stage,
            stage == MOTOR_PROTOCOL_PARAM_SLOT_T_MAX && raw[stage] == 0 ? 300U :
            stage == MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX && raw[stage] == 0 ? 2500U :
            stage == MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX && raw[stage] == 0 ? 500U :
            stage == MOTOR_PROTOCOL_PARAM_SLOT_NODE_ID ? node : raw[stage], t + 1U);
    motor_control_on_raw_frame(ctx, &ack);
    t += 4U;
  }
  // 收尾那一拍也要看：末阶段应答在 on_raw_frame 里收尾，软停帧正是在此后的
  // 服务拍被取走——只看循环内的 drain 会漏掉它。
  motor_control_service(ctx, t);
  const size_t tail =
      motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  for (size_t k = 0U; out_saw_p0 != nullptr && k < tail; ++k) {
    if (drain[k].tx_class == MOTOR_PROTOCOL_TX_CLASS_P0 &&
        drain[k].can_id == 0x110U + node) {
      *out_saw_p0 = true;
    }
  }
  return t;
}

// 只喂周期心跳、不回应答：让在飞的设备参数回读按阶段超时失败。
// 心跳是必须的——静默 100ms 会先把该台判离线，测的就不是超时路径了。
static uint32_t run_heartbeat_only(motor_control_context_t *ctx, uint16_t node,
    uint32_t t, uint32_t until_ms) {
  while ((int32_t)(until_ms - t) > 0) {
    motor_control_service(ctx, t);
    motor_protocol_raw_frame_t hb = cerb_feedback(node, t);
    motor_control_on_raw_frame(ctx, &hb);
    t += 20U;
  }
  return t;
}

// 走完一次 SET_TORQUE_LIMIT（写 + 读回核验）。
static uint32_t feed_torque_write(motor_control_context_t *ctx, uint16_t node,
    uint32_t ma, uint32_t tick) {
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  motor_control_service(ctx, tick);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  motor_protocol_raw_frame_t ack =
      sdo_write_ack(node, 0x2538U, 0U, tick + 1U);
  motor_control_on_raw_frame(ctx, &ack);
  motor_control_service(ctx, tick + 2U);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  motor_protocol_raw_frame_t rd = sdo_read_ack(node, 3U, ma, tick + 3U);
  motor_control_on_raw_frame(ctx, &rd);
  motor_control_service(ctx, tick + 4U);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  return tick + 4U;
}

// 走完一次 SET_VELOCITY_LIMIT（写 0x6080 + 读回核验），与 feed_torque_write 同形。
// 读回的原值取**写阶段编码器实际产出的那一个**（tx_write_raw，写应答落地时登记），
// 不由调用方猜 rpm：读回核验比的就是这个值，猜错的话事务会在 RETRY×3 后收敛成
// UNCONFIRMED——真发生时是响的，不是静默通过。
static uint32_t feed_velocity_write(motor_control_context_t *ctx, uint16_t node,
    uint32_t tick) {
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  motor_control_service(ctx, tick);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  motor_protocol_raw_frame_t ack =
      sdo_write_ack(node, 0x6080U, 0U, tick + 1U);
  motor_control_on_raw_frame(ctx, &ack);
  motor_control_service(ctx, tick + 2U);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  const uint32_t rpm =
      entry_of(ctx, node)->tx_write_raw[MOTOR_PROTOCOL_PARAM_SLOT_VEL_MAX];
  motor_protocol_raw_frame_t rd = sdo_read_ack(node, 2U, rpm, tick + 3U);
  motor_control_on_raw_frame(ctx, &rd);
  motor_control_service(ctx, tick + 4U);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  return tick + 4U;
}

// 走完一次 SET_POSITION_LIMITS（写/读回 ×2：下限 0x607D:01 → 上限 0x607D:02），
// 与 feed_torque_write 同形。子索引 1/2 对应槽位 0/1；±1.0 rad 按 65536 cnt/360°
// 折算 = ∓10430 cnt（写下去 = 读回来，核验同值）。
static uint32_t feed_position_limits_write(motor_control_context_t *ctx,
    uint16_t node, uint32_t tick) {
  const uint32_t kCnt[2] = {0xFFFFD742U, 0x000028BEU}; // -10430 / +10430 cnt
  const uint8_t kSub[2] = {1U, 2U};
  const uint8_t kSlot[2] = {(uint8_t)MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN,
                            (uint8_t)MOTOR_PROTOCOL_PARAM_SLOT_POS_MAX};
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  for (size_t phase = 0U; phase < 2U; ++phase) {
    motor_control_service(ctx, tick);
    (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
    motor_protocol_raw_frame_t ack =
        sdo_write_ack(node, 0x607DU, kSub[phase], tick + 1U);
    motor_control_on_raw_frame(ctx, &ack);
    motor_control_service(ctx, tick + 2U);
    (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
    motor_protocol_raw_frame_t rd =
        sdo_read_ack(node, kSlot[phase], kCnt[phase], tick + 3U);
    motor_control_on_raw_frame(ctx, &rd);
    motor_control_service(ctx, tick + 4U);
    (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
    tick += 4U;
  }
  return tick;
}

// 保护开关写事务（写 0x2650:00 + 读回核验），无保存阶段。
static uint32_t feed_safety_write(motor_control_context_t *ctx, uint16_t node,
    uint32_t raw, uint32_t tick) {
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  motor_control_service(ctx, tick);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  motor_protocol_raw_frame_t ack = sdo_write_ack(node, 0x2650U, 0U, tick + 1U);
  motor_control_on_raw_frame(ctx, &ack);
  motor_control_service(ctx, tick + 2U);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  motor_protocol_raw_frame_t rd = sdo_read_ack(node, 4U, raw, tick + 3U);
  motor_control_on_raw_frame(ctx, &rd);
  motor_control_service(ctx, tick + 4U);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  return tick + 4U;
}

// 方向写事务（写 0x2541:00 + 读回核验），与 feed_safety_write 同形。
static uint32_t feed_direction_write(motor_control_context_t *ctx, uint16_t node,
    uint32_t raw, uint32_t tick) {
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  motor_control_service(ctx, tick);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  motor_protocol_raw_frame_t ack = sdo_write_ack(node, 0x2541U, 0U, tick + 1U);
  motor_control_on_raw_frame(ctx, &ack);
  motor_control_service(ctx, tick + 2U);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  motor_protocol_raw_frame_t rd = sdo_read_ack(node, 5U, raw, tick + 3U);
  motor_control_on_raw_frame(ctx, &rd);
  motor_control_service(ctx, tick + 4U);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  return tick + 4U;
}
// 走完一次上电归一（0a）：保护恒写 0；方向**仅在记录有槽 5 且值合法时**写，
// 否则整个方向步跳过（不猜方向，交给比对判基线缺失）。
// 必须在 feed_device_params 之前调用——0b 回读被 0a 阻塞。
// 读表项的 record_* 是白盒（本文件本就 -I 内核 src）。
static uint32_t feed_boot_normalize(motor_control_context_t *ctx, uint16_t node,
    uint32_t tick) {
  const motor_control_entry_t *e = entry_of(ctx, node);
  if (e->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DONE) {
    // 本会话早先已经归一过（重入 feed_device_params 的常见情形）：**不喂任何
    // 应答**。此刻多半有回读事务在飞，设备根本不会答这两个对象，硬喂只会被
    // 判成"非本阶段应答"（RETRY）而白白吃掉回读的重试次数。
    return tick;
  }
  if (e->tx_active && e->tx_request_id != e->boot_norm_request_id) {
    // 在飞的是**别的**事务（人工写 / 归一失败后的手动回读）：同理，设备没被
    // 问过保护/方向，不能喂那两条应答。
    return tick;
  }
  const uint8_t dir_bit = (uint8_t)(1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION);
  const bool has_dir = (e->record_raw_present & dir_bit) != 0U &&
      e->record_raw[MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION] <= 1U;
  const uint32_t dir_raw = e->record_raw[MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION];

  uint32_t t = feed_safety_write(ctx, node, 0U, tick); // 保护：恒写"生效"
  if (!has_dir) {
    motor_control_service(ctx, t);
    return t;
  }
  return feed_direction_write(ctx, node, dir_raw, t + 1U);
}

// 走归一的**一步**（写 + 读回核验），并断言这一拍发出去的正是该 index 的写请求
// （含写下去的原值）。与 feed_safety_write/feed_direction_write 的差别：收尾
// **不补最后一拍 service**，于是返回时归一事务已收尾、内核还没机会发起 0b 回读
// ——要看"写事务之后紧接着是不是回读"就必须用这个（那两个助手的收尾 service +
// drain 会把紧接着生成的回读首帧一并取走，断言会退化成空断言）。
static uint32_t step_boot_norm_write(motor_control_context_t *ctx, uint16_t node,
    uint16_t index, uint32_t raw, uint32_t tick) {
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  const uint8_t slot = (index == 0x2650U)
                           ? (uint8_t)MOTOR_PROTOCOL_PARAM_SLOT_SAFETY
                           : (uint8_t)MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION;
  motor_control_service(ctx, tick);
  const size_t n = motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  bool seen = false;
  bool saw_refresh_read = false;
  for (size_t i = 0U; i < n; ++i) {
    if (drain[i].size == 8U && drain[i].data[0] == 0x23U &&
        drain[i].data[1] == (uint8_t)(index & 0xFFU) &&
        drain[i].data[2] == (uint8_t)(index >> 8U) && drain[i].data[4] == raw) {
      seen = true;
    }
    if (drain[i].data[0] == 0x40U && drain[i].data[1] == 0x7DU) {
      saw_refresh_read = true; // 0x607D 的上传＝回读，归一这一步时还不许有
    }
  }
  assert(seen);            // 本步的写请求必须发出来
  assert(!saw_refresh_read);
  motor_protocol_raw_frame_t wack = sdo_write_ack(node, index, 0U, tick + 1U);
  motor_control_on_raw_frame(ctx, &wack);
  motor_control_service(ctx, tick + 2U);
  (void)motor_control_collect_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  motor_protocol_raw_frame_t rack = sdo_read_ack(node, slot, raw, tick + 3U);
  motor_control_on_raw_frame(ctx, &rack);
  return tick + 3U;
}

// 造一条 Flash 记录（只含设备端原值 + 对应 SI 值由内核按 profile 比对）。
// include_safety_slots：true（默认）= 把 v3 的只读安全槽（4=保护开关 / 5=方向）
// 一并置位——"设备端回读过后落盘"的记录形状。false = 按 raw_present 原样，模拟
// **v2 迁移上来的记录**（`param_store_blob_migrate_v2` 只搬低 4 位，槽 4/5 为
// "未核验"），用来验证"记录没写过的槽位不参与比对"这条安全规则。
static motor_control_stored_params_t make_device_record(
    uint16_t motor_id, const uint32_t raw[MOTOR_PROTOCOL_PARAM_SLOT_COUNT],
    uint8_t raw_present, bool include_safety_slots = true) {
  motor_control_stored_params_t rec = {};
  rec.motor_id = motor_id;
  rec.has_position_limits = (raw_present & 0x03U) == 0x03U;
  rec.has_velocity_limit = (raw_present & 0x04U) != 0U;
  rec.has_torque_limit = (raw_present & 0x08U) != 0U;
  // v3：安全开关(0x2650:00)/方向(0x2541)两槽随记录落袋（出厂默认 0=保护开 /
  // 0=CW），上电比对据此也能发现设备侧保护被外部工具关掉。
  rec.device_raw_present =
      include_safety_slots
          ? (uint8_t)(raw_present | (1U << MOTOR_PROTOCOL_PARAM_SLOT_SAFETY) |
      (1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION))
          : raw_present;
  for (size_t i = 0; i < MOTOR_PROTOCOL_PARAM_SLOT_COUNT; ++i) {
    rec.device_raw[i] = raw[i];
  }
  return rec;
}

// 限值对象的换算系数 = 规格书峰值对：45 N·m ÷ 10.8 A（R58）、11 ÷ 3.2（R48）。
// 故"峰值扭矩 ⇔ 峰值电流"精确成立：写峰值扭矩 45 N·m 落在 10800 mA。
#define kR58PeakMa 10800U
// 下限 -32768 cnt（int32 补码）＝ -180°，上限 +32768 cnt ＝ +180°；
// 3030 RPM 电机端 ＝ π rad/s 关节侧；10800 mA ＝ 45 N·m（规格书峰值）。
// v3 末两槽：保护开关 0（保护开）、方向 0（CW）——出厂默认。非 const：
// 安全槽用例需要临时改一台的期望值再还原。
static uint32_t kR58Raw[MOTOR_PROTOCOL_PARAM_SLOT_COUNT] = {
  0xFFFF8000U, 32768U, 3030U, kR58PeakMa, 0U, 0U, 300U, 0U, 2500U, 500U, 314U, 314U};
// 关节侧 N·m/A（限值口径）。
#define kR58LimitNmPerAmp (45.0f / 10.8f)

// 设备参数初始化收尾：先声明一份含方向基线的记录（真实板子第一次写过方向后
// 就是这个形状），再驱动自动回读与六槽比对。
// 不能再用"无记录"：方向基线缺失会判未初始化（见 motor_control_dev_mismatch_mask），
// 那是产品行为，不是测试可以绕过的。
static void complete_device_param_init(motor_control_context_t *ctx, uint16_t node,
    uint32_t tick) {
  motor_control_stored_params_t rec = make_device_record(node, kR58Raw, 0x00U);
  motor_control_apply_stored_params(ctx, &rec, 1U, tick);
  (void)feed_device_params(ctx, node, kR58Raw, tick + 1U, false);
}

// 绑定完成 + 会话就绪，但**不做**设备参数回读：需要观察 PENDING /
// MISMATCH / UNVERIFIED 或自己驱动回读的用例用这个。
static void bring_cerb_to_bound(motor_control_context_t *ctx, uint16_t motor_id,
    const char *profile_name, uint32_t tick) {
  motor_protocol_raw_frame_t f = cerb_feedback(motor_id, tick);
  motor_control_on_raw_frame(ctx, &f); // 建档即发起身份读取
  size_t idx;
  assert(find_profile(profile_name, &idx));
  const motor_protocol_model_profile_t *profile = motor_control_profile_at(idx);
  assert(profile->identity_string != NULL);
  feed_identity(ctx, motor_id, profile->identity_string, tick + 1U);
  assert(entry_of(ctx, motor_id)->profile == profile);
  // 首帧在型号未绑定时不产生有限运动量；绑定后补一帧真实反馈建立运动龄。
  motor_protocol_raw_frame_t ready_feedback = cerb_feedback(motor_id, tick + 2U);
  motor_control_on_raw_frame(ctx, &ready_feedback);
  // 事务期的 P2 请求帧清掉，避免污染后续 TX 断言。
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  (void)flush_tx(ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  motor_control_set_agent_connected(ctx, true, tick);
  assert(motor_control_set_authorization(ctx, true, tick));
  auto *ent = motor_control_find_entry(ctx, motor_id);
  ent->dev_raw_present |= (uint16_t)((1U << MOTOR_PROTOCOL_PARAM_SLOT_T_MAX) |
                                     (1U << MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX) |
                                     (1U << MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX) |
                                     (1U << MOTOR_PROTOCOL_PARAM_SLOT_P_MAX) |
                                     (1U << MOTOR_PROTOCOL_PARAM_SLOT_V_MAX));
  ent->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] = 300;
  ent->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] = 50000;
  ent->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX] = 500;
  ent->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX] = 1250;
  ent->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX] = 3000;
  enable_test_motor(ctx, motor_id, tick + 2U);
}

// 上电收敛完整态：绑定 + 设备参数回读比对走完（本机无记录 → OK）。
// 上电流程要求"初始化完成才可运动"，常规用例（关心使能/运动）用这个。
static void bring_cerb_to_ready(motor_control_context_t *ctx, uint16_t motor_id,
    const char *profile_name, uint32_t tick) {
  bring_cerb_to_bound(ctx, motor_id, profile_name, tick);
  complete_device_param_init(ctx, motor_id, tick + 1U);
  assert(entry_of(ctx, motor_id)->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
}

// ---------------------------------------------------------------------------
// mock adapter：事务超时/重试/BUSY 测试用（无真实厂家语义）。
// match: 0x600+node（node 1..8）；SET_MODE 事务 = 1 阶段等待响应 50ms，
// request_id 偶数 → 响应 ADVANCE，奇数 → RETRY（超过 2 次内核判失败）。
// ---------------------------------------------------------------------------

static bool mock_match(const motor_protocol_raw_frame_t *frame, uint16_t *out_node) {
  if (frame->can_id >= 0x600U && frame->can_id <= 0x607U && frame->dlc == 4U) {
    *out_node = (uint16_t)(frame->can_id - 0x600U);
    return true;
  }
  return false;
}

static bool mock_decode(const motor_protocol_model_profile_t *profile, uint16_t node,
    const motor_protocol_raw_frame_t *frame,
    motor_protocol_measured_state_t *out) {
  (void)profile;
  (void)frame;
  out->position_rad = (float)node;
  out->velocity_rad_s = 0.0f;
  out->effort_nm = 0.0f;
  out->current_a = 0.0f;
  out->has_motion_state = true;
  return true;
}

static bool mock_encode_mit(const motor_protocol_model_profile_t *profile,
    uint16_t node, uint8_t bus_index,
    const motor_protocol_control_intent_t *intent,
    motor_protocol_tx_frame_t *out) {
  (void)profile;
  (void)intent;
  memset(out, 0, sizeof(*out));
  out->bus_index = bus_index;
  out->tx_class = MOTOR_PROTOCOL_TX_CLASS_P1;
  out->can_id = 0x610U + node;
  out->size = 4;
  out->data[0] = (uint8_t)node;
  return true;
}

static bool mock_encode_simple(uint16_t node, uint8_t bus_index, uint32_t id_base,
    motor_protocol_tx_class_t cls,
    motor_protocol_tx_frame_t *out) {
  memset(out, 0, sizeof(*out));
  out->bus_index = bus_index;
  out->tx_class = cls;
  out->can_id = id_base + node;
  out->size = 1;
  return true;
}

static bool mock_encode_enable(const motor_protocol_model_profile_t *p, uint16_t node,
    uint8_t bus, motor_protocol_tx_frame_t *out) {
  (void)p;
  return mock_encode_simple(node, bus, 0x640U, MOTOR_PROTOCOL_TX_CLASS_P1, out);
}

static bool mock_encode_soft_stop(const motor_protocol_model_profile_t *p,
    uint16_t node, uint8_t bus,
    motor_protocol_tx_frame_t *out) {
  (void)p;
  return mock_encode_simple(node, bus, 0x630U, MOTOR_PROTOCOL_TX_CLASS_P0, out);
}

static bool mock_encode_disable(const motor_protocol_model_profile_t *p, uint16_t node,
    uint8_t bus, motor_protocol_tx_frame_t *out) {
  (void)p;
  return mock_encode_simple(node, bus, 0x620U, MOTOR_PROTOCOL_TX_CLASS_P0, out);
}

static uint8_t mock_stage_count(const motor_protocol_model_profile_t *profile,
    const motor_protocol_config_request_t *request) {
  (void)profile;
  return request->kind == MOTOR_PROTOCOL_CONFIG_SET_MODE ? 1U : 0U;
}

static bool mock_stage_info(uint8_t stage,
    const motor_protocol_model_profile_t *profile,
    const motor_protocol_config_request_t *request,
    motor_protocol_config_stage_info_t *out) {
  (void)stage;
  (void)profile;
  (void)request;
  out->waits_response = true;
  out->timeout_ms = 50U;
  return true;
}

static bool mock_stage_encode(uint8_t stage, const motor_protocol_model_profile_t *profile,
    uint16_t node, uint8_t bus,
    const motor_protocol_config_request_t *request,
    motor_protocol_tx_frame_t *out) {
  (void)stage;
  (void)profile;
  (void)request;
  return mock_encode_simple(node, bus, 0x650U, MOTOR_PROTOCOL_TX_CLASS_P2, out);
}

static motor_protocol_stage_outcome_t mock_on_response(
    uint8_t stage, const motor_protocol_model_profile_t *profile,
    const motor_protocol_config_request_t *request,
    const motor_protocol_raw_frame_t *response,
    motor_protocol_read_buffer_t *read_out) {
  (void)stage;
  (void)profile;
  (void)request;
  (void)read_out;
  // 依响应内容裁决（非盲目）：data[0]==1 → ADVANCE，否则 RETRY。
  return response != nullptr && response->data[0] == 1U
             ? MOTOR_PROTOCOL_STAGE_ADVANCE
             : MOTOR_PROTOCOL_STAGE_RETRY;
}

static const motor_protocol_adapter_t g_mock_adapter = {
  "mock",
  1,
  8,
  1000U,   // offline_timeout_ms
  0U,      // enable_settle_ms
  true,    // autonomous_feedback
  false,   // config_verify_required
  1U,      // p1_batch_max
  mock_match,
  nullptr,   // is_discovery_frame（mock 无事务应答帧，match 到的都是存在证据）
  mock_decode,
  mock_encode_mit,
  nullptr, // aggregate_p1_frames
  mock_encode_enable,
  mock_encode_soft_stop,
  mock_encode_disable,
  nullptr,   // encode_discovery_sync
  mock_stage_count,
  mock_stage_info,
  mock_stage_encode,
  mock_on_response};

// mock 协议的测试 Profile（经指针版绑定 API 注入，不进生产型号目录）。
// 全字段显式初始化：新增字段若靠聚合零填充，旧测试会在不自知的情况下
// 改用 0 上限（曾把 kp_max/kd_max 挤错位）。
static const motor_protocol_model_profile_t g_mock_profile = {
  .model_name = "mock_model",
  .identity_string = nullptr, // mock 型号不在目录内，靠显式绑定注入
  .protocol = &g_mock_adapter,
  .gear_ratio = 1.0f,
  .gear_efficiency = 1.0f,
  .torque_constant_nm_per_amp = 0.0f,
  .rated_torque_nm = 0.0f,
  .peak_torque_nm = 0.0f,
  .rated_current_amp = 0.0f,
  .peak_current_amp = 0.0f,
  .rated_speed_rad_s = 0.0f,
  .supply_voltage_v = 1.0f,
  .default_kp = 0.0f,
  .default_kd = 0.0f,
  .mit_position_limit_rad = 0.0f,
  .mit_velocity_limit_rad_s = 0.0f,
  .mit_torque_limit_nm = 0.0f,
  .mit_kp_limit = 0.0f,
  .mit_kd_limit = 0.0f,
  .kp_max = 100.0f,
  .kd_max = 10.0f,
  .capability_flags = MOTOR_PROTOCOL_CAP_MODE_MIT};

// ---------------------------------------------------------------------------
// 用例
// ---------------------------------------------------------------------------

// 初始化：空注册表、未授权（安全默认——引导期授权电平由任务层转发）。
static void test_init_starts_unauthorized_and_empty() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  assert(ctx.entry_count == 0);
  assert(!ctx.authorized);
  assert(!ctx.have_snapshot);
  motor_protocol_tx_frame_t frames[4];
  assert(motor_control_collect_tx(&ctx, frames, 4) == 0);
}

// 生命周期：帧 → DISCOVERED → 识别 → READY_DISABLED（ARD §43.1 第 1 条）。
// vaxor 无身份读对象，识别即"协议内唯一型号"兜底，首帧一步到位；
// 需要等设备回串的协议（CERB）中间停在 DISCOVERED/IDENTIFYING，见
// test_identity_read_binds_and_unknown_stays_unbound 与
// test_identifying_state_observed。
static void test_frame_creates_discovered_then_bind_readies() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = vaxor_reply(5, 0.0, 0.0, 0.0, 100);
  motor_control_on_raw_frame(&ctx, &f);
  assert(ctx.entry_count == 1);
  // 帧到达只建档：识别是服务节拍上的动作（不占 RX 路径）。
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_DISCOVERED);
  assert(entry_of(&ctx, 5)->profile == NULL);

  motor_control_service(&ctx, 101);
  size_t vaxor_2550;
  assert(find_profile("vaxor_2550", &vaxor_2550));
  assert(entry_of(&ctx, 5)->profile == motor_control_profile_at(vaxor_2550));
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  // drain 是消费性的：一次取出全部事件再断言多个类型。
  motor_control_event_t seen[64];
  size_t seen_n = 0;
  size_t got;
  while ((got = motor_control_drain_events(&ctx, seen + seen_n, 64 - seen_n)) > 0) {
    seen_n += got;
  }
  bool have_discovered = false;
  bool have_bound = false;
  for (size_t i = 0; i < seen_n; ++i) {
    if (seen[i].type == MOTOR_CONTROL_EVENT_DISCOVERED && seen[i].motor_id == 5) {
      have_discovered = true;
    }
    if (seen[i].type == MOTOR_CONTROL_EVENT_PROFILE_BOUND && seen[i].motor_id == 5) {
      have_bound = true;
    }
  }
  assert(have_discovered);
  assert(have_bound);
}

// 容量 MOTOR_CONTROL_MAX_MOTORS (37)：第 38 台拒绝并出 REGISTRY_FULL 事件（禁止静默截断）。
static void test_registry_capacity_48_rejects_overflow() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  // vaxor 节点 1..20 + CERB 节点 21..37，恰好注册 MOTOR_CONTROL_MAX_MOTORS 台。
  for (uint16_t node = 1; node <= 20; ++node) {
    motor_protocol_raw_frame_t f = vaxor_reply(node, 0.0, 0.0, 0.0, node * 10);
    motor_control_on_raw_frame(&ctx, &f);
  }
  for (uint16_t node = 21; node <= MOTOR_CONTROL_MAX_MOTORS; ++node) {
    motor_protocol_raw_frame_t f = cerb_feedback(node, node * 10);
    motor_control_on_raw_frame(&ctx, &f);
  }
  assert(ctx.entry_count == MOTOR_CONTROL_MAX_MOTORS);

  // 第 38 台：合法且未占用的 CERB 节点 → 满表拒绝。
  motor_protocol_raw_frame_t extra = cerb_feedback(MOTOR_CONTROL_MAX_MOTORS + 1U, 1000);
  motor_control_on_raw_frame(&ctx, &extra);
  assert(ctx.entry_count == MOTOR_CONTROL_MAX_MOTORS);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_REGISTRY_FULL, 0));
}

// 同一 motor_id 出现在不同总线 → CONFIG_CONFLICT、禁运动、不后到覆盖
// （ARD §9.3 / REV-08 / 禁止项 16）。
static void test_duplicate_motor_id_across_buses_conflicts() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f1 = cerb_feedback(7, 100); // bus 0
  motor_control_on_raw_frame(&ctx, &f1);
  motor_protocol_raw_frame_t f2 = cerb_feedback(7, 110);
  f2.bus_index = 1; // 同节点不同总线
  motor_control_on_raw_frame(&ctx, &f2);

  assert(ctx.entry_count == 1); // 后到帧不得另立新表项
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_CONFIG_CONFLICT, 7));
}

// 旧总线已离线时，同协议同 motor_id 可无缝迁移到新总线并重新识别；双线同时在线仍冲突锁存。
static void test_offline_motor_migrates_to_new_bus_and_reidentifies() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);

  // 1) 在 bus 0 发现并绑定 Profile，授权并进入 ACTIVE。
  motor_protocol_raw_frame_t f0 = vaxor_reply(7, 0.0, 0.0, 0.0, 100);
  f0.bus_index = 0;
  motor_control_on_raw_frame(&ctx, &f0);
  size_t idx = 0;
  assert(find_profile("vaxor_2550", &idx));
  assert(motor_control_bind_profile(&ctx, 7, idx, 105));
  f0 = vaxor_reply(7, 0.0, 0.0, 0.0, 110);
  f0.bus_index = 0;
  motor_control_on_raw_frame(&ctx, &f0);
  motor_control_set_agent_connected(&ctx, true, 115);
  assert(motor_control_set_authorization(&ctx, true, 116));
  enable_test_motor(&ctx, 7, 117);
  motor_control_command_snapshot_t s = make_snapshot(1, 118);
  snapshot_add(&s, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 118));
  motor_control_service(&ctx, 119);
  assert(entry_of(&ctx, 7)->bus_index == 0);
  assert(entry_of(&ctx, 7)->motion_authorized);
  assert(entry_of(&ctx, 7)->policy_enable);

  // 2) 超时判定 OFFLINE。
  motor_control_service(&ctx, 300);
  assert(!entry_of(&ctx, 7)->online);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_OFFLINE);
  motor_control_event_t evs[32];
  while (motor_control_drain_events(&ctx, evs, 32) > 0) {}

  // 3) 从 bus 1 收到同 ID 的 VAXOR 反馈：应迁移到 bus 1 并走重连识别流，不触发冲突。
  motor_protocol_raw_frame_t f1 = vaxor_reply(7, 0.0, 0.0, 0.0, 320);
  f1.bus_index = 1;
  motor_control_on_raw_frame(&ctx, &f1);
  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e != NULL);
  assert(e->bus_index == 1);
  assert(e->online);
  assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_IDENTIFYING);
  assert(!e->motion_authorized);
  assert(!e->policy_enable);
  assert(!e->identity_read_done);
  bool saw_reconnected = false;
  bool saw_conflict = false;
  size_t n = motor_control_drain_events(&ctx, evs, 32);
  for (size_t i = 0; i < n; ++i) {
    if (evs[i].type == MOTOR_CONTROL_EVENT_RECONNECTED && evs[i].motor_id == 7 && evs[i].bus_index == 1) {
      saw_reconnected = true;
    }
    if (evs[i].type == MOTOR_CONTROL_EVENT_CONFIG_CONFLICT && evs[i].motor_id == 7) {
      saw_conflict = true;
    }
  }
  assert(saw_reconnected && !saw_conflict);

  // 4) bus 1 在线期间从 bus 2 收到同 ID 帧 → 触发 CONFIG_CONFLICT。
  motor_protocol_raw_frame_t f2 = vaxor_reply(7, 0.0, 0.0, 0.0, 330);
  f2.bus_index = 2;
  motor_control_on_raw_frame(&ctx, &f2);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_CONFIG_CONFLICT, 7));

  // 5) 静默超时后再从 bus 1 收帧 → 冲突锁存不自动解除。
  motor_control_service(&ctx, 600);
  motor_protocol_raw_frame_t f1_later = vaxor_reply(7, 0.0, 0.0, 0.0, 610);
  f1_later.bus_index = 1;
  motor_control_on_raw_frame(&ctx, &f1_later);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);
}

// 同总线同 motor_id 但协议身份不符 → CONFIG_CONFLICT（REV-08）。
static void test_identity_conflict_same_bus_different_protocol() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t cerb = cerb_feedback(7, 100); // motor_id 7（CERB）
  motor_control_on_raw_frame(&ctx, &cerb);
  // vaxor reply id 0x701+4*7 也解析出 node 7 —— 身份冲突。
  motor_protocol_raw_frame_t vaxor = vaxor_reply(7, 0.0, 0.0, 0.0, 110);
  motor_control_on_raw_frame(&ctx, &vaxor);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_CONFIG_CONFLICT, 7));
}

// 进入 ACTIVE 的完整前置链（ARD §9.2 / §43.1 第 2 条）：授权+Profile+新快照。
static void test_enter_active_requires_auth_profile_snapshot() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = vaxor_reply(5, 0.0, 0.0, 0.0, 100);
  motor_control_on_raw_frame(&ctx, &f);
  size_t idx;
  assert(find_profile("vaxor_2550", &idx));
  assert(motor_control_bind_profile(&ctx, 5, idx, 110));
  f = vaxor_reply(5, 0.0, 0.0, 0.0, 111);
  motor_control_on_raw_frame(&ctx, &f); // Profile 绑定后建立真实运动龄

  // 未授权：快照不带来 ACTIVE，也不发运动帧。
  motor_control_set_agent_connected(&ctx, true, 120);
  motor_control_command_snapshot_t s = make_snapshot(1, 130);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 140));
  motor_control_service(&ctx, 150);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0);

  // 授权 + 新快照 → ACTIVE：使能帧走 P0，先于 MIT 帧上总线，
  // MIT 帧走 P1；vaxor 无整定门，两帧同拍生成。一次排空统计两类计数。
  assert(motor_control_set_authorization(&ctx, true, 160));
  enable_test_motor(&ctx, 5, 160);
  motor_control_command_snapshot_t s2 = make_snapshot(2, 165);
  snapshot_add(&s2, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 170));
  motor_control_service(&ctx, 180);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  {
    motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
    size_t p0_count = 0, p1_count = 0, n;
    while ((n = motor_control_collect_tx(&ctx, frames,
        MOTOR_CONTROL_MAX_TX_PENDING)) > 0) {
      for (size_t i = 0; i < n; ++i) {
        if (frames[i].tx_class == MOTOR_PROTOCOL_TX_CLASS_P0) {
          p0_count++;
        } else if (frames[i].tx_class == MOTOR_PROTOCOL_TX_CLASS_P1) {
          p1_count++;
        }
      }
    }
    assert(p0_count == 1); // 使能帧（P0）
    assert(p1_count == 1); // MIT 帧（P1）
  }
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_ACTIVE, 5));
}

// 下游因调度器 FIFO 满或硬件拒收而回告的 P0 帧必须重入队。
static void test_p0_requeue_after_downstream_failure() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);

  // 正常路径：内核生成的 P0 帧（tx_slot = 表项索引）原样回传 → 重入队。
  motor_protocol_tx_frame_t frame = {0};
  frame.tx_class = MOTOR_PROTOCOL_TX_CLASS_P0;
  frame.tx_slot = (uint16_t)(entry_of(&ctx, 5) - &ctx.entries[0]);
  frame.can_id = 0x123U;
  frame.size = 2U;
  assert(motor_control_requeue_p0(&ctx, &frame));
  motor_protocol_tx_frame_t out[MOTOR_CONTROL_MAX_TX_PENDING];
  size_t n = motor_control_collect_tx(&ctx, out, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1);
  assert(out[0].tx_class == MOTOR_PROTOCOL_TX_CLASS_P0);
  assert(out[0].tx_slot == frame.tx_slot);

  // 队列满：填满非 P0 后回告 → 驱逐最旧非 P0 腾位（P0 抢占语义）。
  size_t profile_index;
  assert(find_profile("vaxor_2550", &profile_index));
  assert(motor_control_bind_profile(&ctx, 5, profile_index, 110));
  motor_control_set_agent_connected(&ctx, true, 120);
  motor_control_set_authorization(&ctx, true, 130);
  // Fill with distinct P2 work. Repeated P1 snapshots intentionally coalesce
  // into one slot and can no longer be used to saturate this queue.
  ctx.tx_count = 0U;
  motor_protocol_tx_frame_t work{};
  work.tx_class = MOTOR_PROTOCOL_TX_CLASS_P2;
  for (size_t i = 0; i < MOTOR_CONTROL_MAX_TX_PENDING; ++i) {
    work.can_id = 0x600U + i;
    assert(motor_control_push_tx(&ctx, &work));
  }
  const uint32_t dropped_before = ctx.tx_dropped_count;
  assert(motor_control_requeue_p0(&ctx, &frame));
  assert(ctx.tx_dropped_count == dropped_before + 1U); // 驱逐一个非 P0
  n = motor_control_collect_tx(&ctx, out, MOTOR_CONTROL_MAX_TX_PENDING);
  bool found_p0 = false;
  for (size_t i = 0; i < n; ++i) {
    if (out[i].tx_class == MOTOR_PROTOCOL_TX_CLASS_P0) {
      found_p0 = true;
    }
  }
  assert(found_p0);
}

// 身份读取 → 自动绑定全链路：建档即读设备自报型号，命中目录绑定并收敛
// READY_DISABLED，事件可见；未命中目录（认不出的设备）保持不可控。
static void test_identity_read_binds_and_unknown_stays_unbound() {
  // (a) 命中：R48 自报串 → cerb_r48_101。
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = cerb_feedback(7, 100);
  motor_control_on_raw_frame(&ctx, &f);
  assert(entry_of(&ctx, 7)->profile == NULL); // 首帧只建档，身份未回
  feed_identity(&ctx, 7, "R48LITE_V2", 101);
  size_t idx;
  assert(find_profile("cerb_r48_101", &idx));
  assert(entry_of(&ctx, 7)->profile == motor_control_profile_at(idx));
  assert(entry_of(&ctx, 7)->lifecycle ==
      MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  {
    bool bound = false, ready = false;
    motor_control_event_t drained[64];
    size_t n;
    while ((n = motor_control_drain_events(&ctx, drained, 64)) > 0) {
      for (size_t i = 0; i < n; ++i) {
        if (drained[i].motor_id != 7) {
          continue;
        }
        bound = bound || drained[i].type == MOTOR_CONTROL_EVENT_PROFILE_BOUND;
        ready = ready || drained[i].type == MOTOR_CONTROL_EVENT_READY;
      }
    }
    assert(bound);
    assert(ready);
  }

  // (b) 未命中：目录外自报串 → PROFILE_REJECTED + 保持不可控（不猜型号）。
  motor_control_context_t ctx2;
  motor_control_init(&ctx2, g_adapters, 2);
  motor_protocol_raw_frame_t f2 = cerb_feedback(8, 100);
  motor_control_on_raw_frame(&ctx2, &f2);
  motor_control_event_t clear_buf[64];
  (void)motor_control_drain_events(&ctx2, clear_buf, 64);
  feed_identity(&ctx2, 8, "R99LITE_V9", 101);
  assert(entry_of(&ctx2, 8)->profile == NULL);
  motor_control_event_t ev = {};
  assert(motor_control_drain_events(&ctx2, &ev, 1) == 1);
  assert(ev.type == MOTOR_CONTROL_EVENT_PROFILE_REJECTED);
  assert(ev.motor_id == 8);
  assert(ev.bus_index == 0);
  assert(ev.reason == MOTOR_CONTROL_FAULT_PROFILE_UNAVAILABLE);
}

// 身份串比较规则：尾随 NUL/空白剪掉后按前缀匹配（兼容同型号后缀变体如 R48LITE_V2_AS），
// 截断串、大小写不符、跨版本与跨协议均不命中。
static void test_identity_string_match_is_exact() {
  const motor_protocol_adapter_t *cerb = &motor_protocol_cerb_adapter;
  const uint8_t exact[] = {'R', '4', '8', 'L', 'I', 'T', 'E', '_', 'V', '2'};
  const motor_protocol_model_profile_t *r48 =
      motor_control_profile_by_identity(cerb, exact, sizeof(exact));
  assert(r48 != NULL && strcmp(r48->model_name, "cerb_r48_101") == 0);
  // 尾随填充（SDO 按对象声明长度回传常见形态）不影响判定。
  const uint8_t padded[] = {'R', '4', '8', 'L', 'I', 'T', 'E', '_',
                            'V', '2', 0, 0, 32};
  assert(motor_control_profile_by_identity(cerb, padded, sizeof(padded)) == r48);
  // 同型号前缀带后缀变体（如实机 R48LITE_V2_AS / R58LITE_V2_AS）自动命中对应型号。
  const uint8_t r48_as[] = {'R', '4', '8', 'L', 'I', 'T', 'E', '_',
                            'V', '2', '_', 'A', 'S'};
  assert(motor_control_profile_by_identity(cerb, r48_as, sizeof(r48_as)) == r48);
  const uint8_t r58_as[] = {'R', '5', '8', 'L', 'I', 'T', 'E', '_',
                            'V', '2', '_', 'A', 'S'};
  const motor_protocol_model_profile_t *r58 =
      motor_control_profile_by_identity(cerb, r58_as, sizeof(r58_as));
  assert(r58 != NULL && strcmp(r58->model_name, "cerb_r58_101") == 0);
  // 截断前缀、大小写不符与不同主版本仍不许命中。
  const uint8_t prefix[] = {'R', '4', '8'};
  assert(motor_control_profile_by_identity(cerb, prefix, sizeof(prefix)) == NULL);
  const uint8_t lower[] = {'r', '4', '8', 'l', 'i', 't', 'e', '_',
                           'v', '2'};
  assert(motor_control_profile_by_identity(cerb, lower, sizeof(lower)) == NULL);
  const uint8_t v1[] = {'R', '4', '8', 'L', 'I', 'T', 'E', '_', 'V', '1'};
  assert(motor_control_profile_by_identity(cerb, v1, sizeof(v1)) == NULL);
  // 协议不符不得命中（同一身份串拿去 vaxor 上查）。
  assert(motor_control_profile_by_identity(&motor_protocol_vaxor_adapter, exact,
      sizeof(exact)) == NULL);
  assert(motor_control_profile_by_identity(cerb, NULL, 0U) == NULL);
  // 协议内唯一型号兜底：vaxor 只有一型 → 命中；cerb 有两型 → NULL（不猜）。
  assert(motor_control_profile_sole(&motor_protocol_vaxor_adapter) != NULL);
  assert(motor_control_profile_sole(&motor_protocol_cerb_adapter) == NULL);
}
// 身份读取失败后有界退避重试，用尽才判不可识别。
static void test_identity_read_failure_retries_then_unbinds() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = cerb_feedback(9, 100);
  motor_control_on_raw_frame(&ctx, &f);

  // 设备从容不应答；喂心跳隔离"事务超时"与"心跳丢失判离线"两条路径。
  uint32_t t = 110U;
  for (; t <= 500U; t += 10U) {
    if (t % 20U == 0U) {
      motor_protocol_raw_frame_t hb = cerb_feedback(9, t);
      motor_control_on_raw_frame(&ctx, &hb);
    }
    motor_control_service(&ctx, t);
  }
  const motor_control_entry_t *e = entry_of(&ctx, 9);
  assert(e->online && e->profile == NULL);
  assert(!e->identity_read_done);          // 还没定论——正是旧版缺的那一步
  assert(e->identity_read_attempts >= 1U); // 失败已计入
  assert(!events_contain(&ctx, MOTOR_CONTROL_EVENT_PROFILE_REJECTED, 9));

  // 跑过全部重试窗口（每次事务 ~300ms + 500ms 退避）→ 用尽后才定论。
  for (; t <= 3000U; t += 10U) {
    if (t % 20U == 0U) {
      motor_protocol_raw_frame_t hb = cerb_feedback(9, t);
      motor_control_on_raw_frame(&ctx, &hb);
    }
    motor_control_service(&ctx, t);
  }
  assert(entry_of(&ctx, 9)->identity_read_done);
  assert(entry_of(&ctx, 9)->profile == NULL); // 认不出 → 未绑定不可控
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_PROFILE_REJECTED, 9));

  // 定论之后不再发 SDO 请求（不刷屏事件环、不占总线）。
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  (void)flush_tx(&ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  for (; t <= 3600U; t += 10U) {
    if (t % 20U == 0U) {
      motor_protocol_raw_frame_t hb = cerb_feedback(9, t);
      motor_control_on_raw_frame(&ctx, &hb);
    }
    motor_control_service(&ctx, t);
  }
  const size_t n = flush_tx(&ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  for (size_t i = 0; i < n; ++i) {
    assert(drain[i].can_id < 0x600U || drain[i].can_id > 0x67FU);
  }
}

static void test_identity_diag_formats_bound_unknown_and_timeout() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);

  // 1) 已绑定电机返回 0 且空串
  motor_protocol_raw_frame_t bound = cerb_feedback(3, 100);
  motor_control_on_raw_frame(&ctx, &bound);
  feed_identity(&ctx, 3, "R48LITE_V2", 101);
  char buf[32] = "dirty";
  assert(motor_control_format_identity_diag(&ctx, 3, buf, sizeof(buf)) == 0U);
  assert(buf[0] == '\0');

  // 2) 读回未知字符串 -> ?id:<raw>，且在离线前处于未识别待绑定态
  motor_protocol_raw_frame_t unknown = cerb_feedback(4, 200);
  motor_control_on_raw_frame(&ctx, &unknown);
  feed_identity(&ctx, 4, "R48LITE_V1", 201);
  assert(entry_of(&ctx, 4)->profile == NULL);
  const size_t len_id =
      motor_control_format_identity_diag(&ctx, 4, buf, sizeof(buf));
  assert(strcmp(buf, "?id:R48LITE_V1") == 0);
  assert(len_id == strlen("?id:R48LITE_V1"));
  assert(!motor_control_is_identity_unresolved(&ctx, 3));
  assert(motor_control_is_identity_unresolved(&ctx, 4));
  const motor_protocol_model_profile_t *r48 = motor_control_profile_by_identity(
      &motor_protocol_cerb_adapter, (const uint8_t *)"R48LITE_V2", 10U);
  assert(r48 != NULL);
  assert(motor_control_bind_profile_ptr(&ctx, 4, r48, 202));
  assert(!motor_control_is_identity_unresolved(&ctx, 4));
  assert(entry_of(&ctx, 4)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);

  // 3) SDO 超时耗尽 -> ?sdo:timeout
  motor_protocol_raw_frame_t timeout_f = cerb_feedback(9, 300);
  motor_control_on_raw_frame(&ctx, &timeout_f);
  for (uint32_t t = 310U; t <= 3200U; t += 10U) {
    if (t % 20U == 0U) {
      motor_protocol_raw_frame_t hb = cerb_feedback(9, t);
      motor_control_on_raw_frame(&ctx, &hb);
    }
    motor_control_service(&ctx, t);
  }
  assert(entry_of(&ctx, 9)->identity_read_done);
  assert(entry_of(&ctx, 9)->profile == NULL);
  const size_t len_to =
      motor_control_format_identity_diag(&ctx, 9, buf, sizeof(buf));
  assert(strcmp(buf, "?sdo:timeout") == 0);
  assert(len_to == strlen("?sdo:timeout"));
  assert(motor_control_is_identity_unresolved(&ctx, 9));
}


// 重连重新识别：profile 不沿用旧读数，重新读身份后才回到可绑定态。
static void test_reconnect_reidentifies_device() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 4, "cerb_r58_101", 100);
  assert(entry_of(&ctx, 4)->profile != NULL);

  motor_control_service(&ctx, 400); // 心跳龄超 100ms → OFFLINE
  assert(entry_of(&ctx, 4)->lifecycle == MOTOR_CONTROL_LIFECYCLE_OFFLINE);

  motor_protocol_raw_frame_t back = cerb_feedback(4, 500);
  motor_control_on_raw_frame(&ctx, &back);
  // 重连即作废旧身份：未读回前不可控（换成别的型号的话不得沿用旧换算比）。
  assert(entry_of(&ctx, 4)->profile == NULL);
  feed_identity(&ctx, 4, "R48LITE_V2", 501);
  size_t idx;
  assert(find_profile("cerb_r48_101", &idx));
  assert(entry_of(&ctx, 4)->profile == motor_control_profile_at(idx));
  assert(entry_of(&ctx, 4)->lifecycle ==
      MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
}

// 事务中止（撤权路径）不算"识别失败"：身份读取重连后仍会重新发起。
static void test_identity_read_abort_is_not_a_verdict() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_control_set_agent_connected(&ctx, true, 50);
  assert(motor_control_set_authorization(&ctx, true, 60));

  motor_protocol_raw_frame_t f = cerb_feedback(6, 100);
  motor_control_on_raw_frame(&ctx, &f); // 身份事务已发起，未应答
  // 断链撤权 → 中止事务（不判成败、不回 PROFILE_REJECTED）。
  motor_control_set_agent_connected(&ctx, false, 110);
  motor_control_event_t ev = {};
  size_t n = 0;
  bool rejected = false;
  while (motor_control_drain_events(&ctx, &ev, 1) == 1) {
    rejected = rejected || ev.type == MOTOR_CONTROL_EVENT_PROFILE_REJECTED;
    if (++n > 64U) {
      break;
    }
  }
  assert(!rejected);

  // 重连后重新识别仍然成功（若中止被误判为"识别失败"，这里就永远绑不上）。
  motor_protocol_raw_frame_t back = cerb_feedback(6, 200);
  motor_control_on_raw_frame(&ctx, &back);
  feed_identity(&ctx, 6, "R58LITE_V2", 201);
  size_t idx;
  assert(find_profile("cerb_r58_101", &idx));
  assert(entry_of(&ctx, 6)->profile == motor_control_profile_at(idx));
}

// SDO 应答可归属但不得凭空建档（只有 12B 状态上报是"设备存在"证据）；
// 已知设备的迟到/杂散应答只服务裁决，不得计入解码错误。
static void test_sdo_response_alone_creates_no_entry() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t ack = sdo_initiate_response(3, 10, 100);
  motor_control_on_raw_frame(&ctx, &ack);
  assert(ctx.entry_count == 0U);
  assert(ctx.unknown_frame_count == 1U);

  // 已知设备（已绑定、无未决事务）收到杂散 SDO 应答：静默丢弃。
  motor_protocol_raw_frame_t f = cerb_feedback(3, 200);
  motor_control_on_raw_frame(&ctx, &f);
  motor_control_service(&ctx, 201);
  feed_identity(&ctx, 3, "R48LITE_V2", 202);
  assert(entry_of(&ctx, 3)->profile != NULL);
  const uint32_t errors_before = ctx.decode_error_count;
  motor_protocol_raw_frame_t stray = sdo_initiate_response(3, 10, 400);
  motor_control_on_raw_frame(&ctx, &stray);
  assert(ctx.decode_error_count == errors_before);
  assert(entry_of(&ctx, 3)->profile != NULL);
}

// 事务等待期内到达的同节点周期上报必须被忽略（不是应答）：不推进阶段、
// 不计重试，且照常走解码供运动状态使用。
static void test_identity_read_ignores_heartbeat_frames() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = cerb_feedback(5, 100);
  motor_control_on_raw_frame(&ctx, &f);
  motor_control_service(&ctx, 101); // 阶段 0：上传发起，进入等待

  motor_protocol_raw_frame_t hb = cerb_feedback(5, 102);
  motor_control_on_raw_frame(&ctx, &hb); // 同节点周期上报
  assert(ctx.decode_error_count == 0U);  // 仍是正常反馈帧，不是协议错误
  assert(entry_of(&ctx, 5)->has_measured);
  // 心跳不得把事务推走：真实应答到达后仍从阶段 0 继续。
  motor_protocol_raw_frame_t ack = sdo_initiate_response(5, 10, 103);
  motor_control_on_raw_frame(&ctx, &ack);
  motor_control_service(&ctx, 104);
  motor_protocol_raw_frame_t seg =
      sdo_segment_response(5, 0, (const uint8_t *)"R58LITE_V2", 7, false, 105);
  motor_control_on_raw_frame(&ctx, &seg);
  motor_control_service(&ctx, 106);
  // 续段 = 身份串第 7..9 字节（"R58LITE" + "_V2"）。
  motor_protocol_raw_frame_t last =
      sdo_segment_response(5, 1, (const uint8_t *)"_V2", 3, true, 107);
  motor_control_on_raw_frame(&ctx, &last);
  size_t idx;
  assert(find_profile("cerb_r58_101", &idx));
  assert(entry_of(&ctx, 5)->profile == motor_control_profile_at(idx));
}

// 加速传输（≤4B 单帧回全量）走通且目录无此串 → 不绑定；
// 应答回带的索引不符 → 读到的内容不可信，直接判读失败。
static void test_identity_read_expedited_and_wrong_index() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = cerb_feedback(2, 100);
  motor_control_on_raw_frame(&ctx, &f);
  motor_control_service(&ctx, 101);
  motor_protocol_raw_frame_t ack = sdo_expedited_response(2, "R48V", 102);
  motor_control_on_raw_frame(&ctx, &ack);
  assert(entry_of(&ctx, 2)->profile == NULL);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_PROFILE_REJECTED, 2));

  // 索引不符（设备回了别的对象 0x1000，与它 0x1008 的诉求无关）：不猜。
  motor_control_context_t ctx2;
  motor_control_init(&ctx2, g_adapters, 2);
  motor_protocol_raw_frame_t f2 = cerb_feedback(3, 100);
  motor_control_on_raw_frame(&ctx2, &f2);
  motor_control_service(&ctx2, 101);
  uint8_t wrong[8] = {0x41, 0x00, 0x10, 0x00, 10, 0, 0, 0}; // 索引 0x1000
  motor_protocol_raw_frame_t wf = raw_frame(0, 0x580U + 3, 8, wrong, 102);
  motor_control_on_raw_frame(&ctx2, &wf);
  // 索引不符属于读取失败，退避重试用尽才报告 PROFILE_REJECTED。
  for (uint32_t t = 110U; t <= 3000U; t += 10U) {
    if (t % 20U == 0U) {
      motor_protocol_raw_frame_t hb = cerb_feedback(3, t);
      motor_control_on_raw_frame(&ctx2, &hb);
    }
    motor_control_service(&ctx2, t);
  }
  assert(entry_of(&ctx2, 3)->identity_read_done);
  assert(entry_of(&ctx2, 3)->profile == NULL);
  assert(events_contain(&ctx2, MOTOR_CONTROL_EVENT_PROFILE_REJECTED, 3));
}

// 快照含未注册 motor_id → 整体拒绝（ARD §15.5：不存在/冲突设备必须拒绝）。
static void test_snapshot_with_unknown_motor_rejected() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);

  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 99, 0.1f, 0.0f, 0.0f); // 未注册
  assert(!motor_control_apply_command_snapshot(&ctx, &s, 130));
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_SNAPSHOT_REJECTED, 0));
}

// 受控集合缺席软停（ARD §13.1 / §43.1 第 7 条）。
static void test_snapshot_absence_soft_stops_motor() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  bring_vaxor_to_ready(&ctx, 9, "vaxor_2550", 110);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  snapshot_add(&s, 9, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));
  motor_control_service(&ctx, 140);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {
  }

  // 下一快照缺席电机 5 → 软停（P0 阻尼帧 + SAFE_STOP）；电机 9 仍在控。
  motor_control_command_snapshot_t s2 = make_snapshot(2, 150);
  snapshot_add(&s2, 9, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 160));
  motor_control_service(&ctx, 170);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  assert(entry_of(&ctx, 9)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) == 1);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_SOFT_STOP, 5));

  // 重新出现 → 回 ACTIVE（授权未撤销，快照新鲜）。
  // 持续自主上报（20ms 周期），避免 100ms 无反馈被误判 OFFLINE。
  motor_protocol_raw_frame_t keepalive = vaxor_reply(5, 0.0, 0.0, 0.0, 175);
  motor_control_on_raw_frame(&ctx, &keepalive);
  motor_control_command_snapshot_t s3 = make_snapshot(3, 180);
  snapshot_add(&s3, 5, 0.1f, 0.0f, 0.0f);
  snapshot_add(&s3, 9, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s3, 190));
  motor_control_service(&ctx, 200);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
}

// 30ms 无新快照 → 全体受控软停；恢复快照后可回 ACTIVE（ARD §13.2）。
static void test_30ms_stale_snapshot_soft_stops() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 125));
  motor_control_service(&ctx, 130);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);

  // 通信租约在 age=30 仍有效，但目标执行截止已经到达，先停止快照来源。
  motor_control_service(&ctx, 149);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  motor_control_service(&ctx, 150);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  motor_control_service(&ctx, 151);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  // Stop barrier removes the unsent enable; only the current soft stop survives.
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) == 1);

  // 新鲜快照回来 → 恢复（级联去重标志复位）。
  motor_control_command_snapshot_t s2 = make_snapshot(2, 160);
  snapshot_add(&s2, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 165));
  motor_control_service(&ctx, 170);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
}

// 100ms 无新快照 → 协议级停机/失能 + 清授权；恢复需新授权 + 新快照
// （ARD §13.2/§13.3 / §43.1 第 4 条）。
static void test_100ms_stale_disables_and_clears_authorization() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 125));
  motor_control_service(&ctx, 130);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);

  // 持续自主上报（设备仍在发反馈），仅快照停更：age=200 仍只是软停态，
  // age=201（>200）协议级停机/失能 + 清授权——精确踩规范边沿。
  motor_protocol_raw_frame_t keepalive = vaxor_reply(5, 0.0, 0.0, 0.0, 319);
  motor_control_on_raw_frame(&ctx, &keepalive);
  motor_control_service(&ctx, 320); // age=200：100ms 级联已发软停，尚未升级
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  assert(ctx.authorized);
  motor_control_service(&ctx, 321); // age=201：升级为协议级停机/失能
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(!ctx.authorized);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) >= 1); // 失能帧
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_DISABLE, 5));

  // 恢复：重新授权，但旧快照不作数 —— 必须等新快照。
  assert(motor_control_set_authorization(&ctx, true, 340));
  motor_control_service(&ctx, 350);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  motor_control_command_snapshot_t s2 = make_snapshot(2, 360);
  snapshot_add(&s2, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 365));
  motor_control_service(&ctx, 370);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(!entry_of(&ctx, 5)->policy_enable);
  enable_test_motor(&ctx, 5, 371U);
  s2.sequence = 3U;
  s2.received_tick_ms = 372U;
  s2.valid_until_tick_ms = 402U;
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 372U));
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
}

// 断链立即停机（不等待 100ms，ARD §13.2/§33/§43.1 第 3 条）。
static void test_agent_disconnect_immediate_disable() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 125));
  motor_control_service(&ctx, 130);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);

  motor_control_set_agent_connected(&ctx, false, 135);
  assert(!ctx.authorized);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) >= 1);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_AUTHORIZATION_LOST, 0)); // 全局事件
}

// 恢复不复用旧目标/旧授权：断链后即使重连+授权，没有新快照就不得出运动帧。
static void test_recovery_requires_fresh_snapshot_not_old_targets() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 125));
  motor_control_service(&ctx, 130);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {
  }

  motor_control_set_agent_connected(&ctx, false, 135);
  motor_control_set_agent_connected(&ctx, true, 200);
  assert(motor_control_set_authorization(&ctx, true, 205));
  // 500ms 内无任何新快照：不出运动帧，不回 ACTIVE。
  for (uint32_t t = 210; t <= 700; t += 10) {
    motor_control_service(&ctx, t);
    assert(entry_of(&ctx, 5)->lifecycle != MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  }
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0);

  // 设备重新上线（自主上报恢复）→ 重新发现流 → 等新快照。
  motor_protocol_raw_frame_t f2 = vaxor_reply(5, 0.0, 0.0, 0.0, 705);
  motor_control_on_raw_frame(&ctx, &f2);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_IDENTIFYING); // 重连帧非首帧：发现→识别即时推进
  motor_control_service(&ctx, 706); // 重新识别 → 绑定 → READY_DISABLED
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  // 705ms 重连帧发生在型号重新绑定前，只完成发现/识别；绑定后补一帧真实测量，
  // 否则已失效的旧运动时间戳不能作为恢复凭据。
  motor_protocol_raw_frame_t reconnected_feedback =
      vaxor_reply(5, 0.0, 0.0, 0.0, 707);
  motor_control_on_raw_frame(&ctx, &reconnected_feedback);
  motor_control_service(&ctx, 707);
  assert(entry_of(&ctx, 5)->last_motion_rx_tick_ms == 707U);
  // 循环期 100ms 级联已再次清权：按恢复语义重新授权（ARD §13.3）。
  assert(motor_control_set_authorization(&ctx, true, 708));
  // 循环期离线已冻结 policy_enable（ARD §36）：显式重发 Enable。
  motor_protocol_config_request_t enable = {};
  enable.request_id = 9U;
  enable.motor_id = 5;
  enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  enable.enable = true;
  assert(motor_control_submit_config(&ctx, &enable, 709));
  motor_control_service(&ctx, 709);

  // 新快照到达后恢复。
  motor_control_command_snapshot_t s2 = make_snapshot(2, 710);
  snapshot_add(&s2, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 715));
  motor_control_service(&ctx, 720);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
}

// 非法快照（NaN/重复 ID）整体拒绝；序号仅诊断，回退/重复/回绕均不限制受理。
static void test_snapshot_validation() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);

  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));

  // 回退/重复序号：序号门已移除，一律接受（仍受新鲜度门约束）。
  motor_control_command_snapshot_t replay = make_snapshot(1, 140);
  snapshot_add(&replay, 5, 0.2f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &replay, 150));

  motor_control_command_snapshot_t backward = make_snapshot(0, 150);
  snapshot_add(&backward, 5, 0.2f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &backward, 155));

  // NaN 拒绝。
  motor_control_command_snapshot_t nan_s = make_snapshot(2, 160);
  snapshot_add(&nan_s, 5, NAN, 0.0f, 0.0f);
  assert(!motor_control_apply_command_snapshot(&ctx, &nan_s, 170));

  // 重复 motor_id 拒绝。
  motor_control_command_snapshot_t dup = make_snapshot(3, 180);
  snapshot_add(&dup, 5, 0.1f, 0.0f, 0.0f);
  snapshot_add(&dup, 5, 0.1f, 0.0f, 0.0f);
  assert(!motor_control_apply_command_snapshot(&ctx, &dup, 190));

  // uint32 回绕与跳变：任意序号接受（独立上下文）。
  motor_control_context_t ctx2;
  motor_control_init(&ctx2, g_adapters, 2);
  bring_vaxor_to_ready(&ctx2, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t high = make_snapshot(0xFFFFFFFFU, 200);
  snapshot_add(&high, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx2, &high, 210));
  motor_control_command_snapshot_t wrapped = make_snapshot(0, 220);
  snapshot_add(&wrapped, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx2, &wrapped, 230));
  motor_control_command_snapshot_t after_wrap = make_snapshot(1, 240);
  snapshot_add(&after_wrap, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx2, &after_wrap, 250));
  motor_control_command_snapshot_t back_low = make_snapshot(0, 260);
  snapshot_add(&back_low, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx2, &back_low, 270));
}

// OFFLINE（Vaxor：自主上报缺失即判龄）与重连（ARD §36/§43.1 第 12 条）。
static void test_vaxor_offline_and_reconnect() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 125));
  motor_control_service(&ctx, 130);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);

  // 100ms（vaxor 阈值占位，TBD-SAFETY-03）无任何帧 → OFFLINE。
  motor_control_service(&ctx, 235);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_OFFLINE);
  assert(!entry_of(&ctx, 5)->online);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_OFFLINE, 5));

  // 重新上线 → 重新走发现/识别流（ARD §36），不直达 READY；
  // 旧授权/目标不得复用（§10.4）→ 需重新授权+新快照。
  motor_protocol_raw_frame_t f2 = vaxor_reply(5, 0.0, 0.0, 0.0, 300);
  motor_control_on_raw_frame(&ctx, &f2);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_IDENTIFYING); // 重连帧非首帧：发现→识别即时推进
  // 旧 profile 已在重连时作废（身份是设备事实，可能换机）；本拍重新识别
  // （vaxor 走"协议内唯一型号"兜底）→ 绑定 → READY_DISABLED。
  assert(entry_of(&ctx, 5)->profile == NULL);
  motor_control_service(&ctx, 302);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_RECONNECTED, 5));
  // 300ms 重连帧早于型号重新绑定，绑定后补一帧真实测量才能满足运动门禁。
  motor_protocol_raw_frame_t reconnected_feedback =
      vaxor_reply(5, 0.0, 0.0, 0.0, 303);
  motor_control_on_raw_frame(&ctx, &reconnected_feedback);
  motor_control_service(&ctx, 303);
  assert(entry_of(&ctx, 5)->last_motion_rx_tick_ms == 303U);
  assert(motor_control_set_authorization(&ctx, true, 305)); // 重新授权
  // OFFLINE 冻结 policy_enable（ARD §36）：必须显式重发 Enable。
  motor_protocol_config_request_t enable = {};
  enable.request_id = 6U;
  enable.motor_id = 5;
  enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  enable.enable = true;
  assert(motor_control_submit_config(&ctx, &enable, 307));
  motor_control_service(&ctx, 308);

  motor_control_command_snapshot_t s2 = make_snapshot(2, 310);
  snapshot_add(&s2, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 315));
  motor_control_service(&ctx, 320);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
}

// CERB 的 0x080 SYNC 维持 20ms 状态上报，上报帧即心跳。
// 心跳丢失 ≥100ms（5×20ms，adapter 阈值）即 OFFLINE，与是否发命令无关。
static void test_cerb_offline_by_heartbeat_loss() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);

  // 心跳在线（20ms 间隔的上报帧）→ 无命令也保持 READY，不误判离线。
  for (uint32_t t = 140; t <= 220; t += 20) {
    motor_protocol_raw_frame_t fb = cerb_feedback(7, t);
    motor_control_on_raw_frame(&ctx, &fb);
    motor_control_service(&ctx, t);
  }
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);

  // 心跳丢失 ≥100ms → OFFLINE（总线检测生效）。
  motor_control_service(&ctx, 340); // 末帧 220 → 120ms
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_OFFLINE);
  assert(!entry_of(&ctx, 7)->online);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_OFFLINE, 7));
}

// CERB 使能整定门：使能帧后 100ms 内不发运动目标（厂商指引，adapter 常量）。
// 整定期间持续喂新快照，避免 30ms 级联抢先触发。
static void test_cerb_enable_settle_gate() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));
  motor_control_service(&ctx, 140);
  // 整定期：只有使能帧（中性目标），状态仍 READY_DISABLED。
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1);
  assert(frames[0].can_id == 0x110U + 7U); // CERB 使能帧
  assert(frames[0].data[0] == 0xccU);      // 使能位

  // 整定期内的后续快照继续发对齐当前实测角的零增益 0xCC（kp=kd=tau_ff=0），
  // 状态仍保持 READY_DISABLED，不得提前进入 ACTIVE。
  // （各步喂 20ms 间隔心跳帧：CERB SYNC 上报帧承担总线检测，静默 100ms 即离线。）
  motor_control_command_snapshot_t s2 = make_snapshot(2, 150);
  snapshot_add(&s2, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 160));
  motor_protocol_raw_frame_t hb1 = cerb_feedback(7, 158);
  motor_control_on_raw_frame(&ctx, &hb1);
  motor_control_service(&ctx, 170);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U && frames[0].can_id == 0x110U + 7U && frames[0].data[0] == 0xccU);
  const uint32_t kp_raw = ((uint32_t)(frames[0].data[4] & 0x0FU) << 8U) | frames[0].data[5];
  const uint32_t kd_raw = ((uint32_t)frames[0].data[6] << 4U) | (frames[0].data[7] >> 4U);
  assert(kp_raw == 0U && kd_raw == 0U);

  motor_control_command_snapshot_t s3 = make_snapshot(3, 180);
  snapshot_add(&s3, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s3, 185));
  motor_protocol_raw_frame_t hb2 = cerb_feedback(7, 188);
  motor_control_on_raw_frame(&ctx, &hb2);
  motor_control_service(&ctx, 190); // 整定 60ms，仍在窗内
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  motor_control_command_snapshot_t s4 = make_snapshot(4, 220);
  snapshot_add(&s4, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s4, 225));
  motor_protocol_raw_frame_t hb3 = cerb_feedback(7, 228);
  motor_control_on_raw_frame(&ctx, &hb3);
  motor_control_service(&ctx, 235); // 整定 105ms ≥ 100ms → 到期
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // 整定到期后的下一个边界 → MIT + ACTIVE。
  motor_control_command_snapshot_t s5 = make_snapshot(5, 245);
  snapshot_add(&s5, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s5, 250));
  motor_protocol_raw_frame_t hb4 = cerb_feedback(7, 252);
  motor_control_on_raw_frame(&ctx, &hb4);
  motor_control_service(&ctx, 260);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) >= 1);
}

// vaxor 无整定门：使能帧与 MIT 帧同一边界发出。
static void test_vaxor_no_settle() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));
  motor_control_service(&ctx, 140);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n >= 2); // control(run=1) + MIT command
}

// 增益钳制：Policy 增益按 Profile 线协议上限钳制（上限来自 Profile，非核心常量）。
static void test_gains_clamped_to_profile() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));
  motor_control_service(&ctx, 140);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {
  }

  motor_protocol_config_request_t gains = {};
  gains.request_id = 1U;
  gains.motor_id = 5;
  gains.kind = MOTOR_PROTOCOL_CONFIG_SET_GAINS;
  gains.kp = 999.0f; // >> kp_max 0.65535
  gains.kd = 999.0f; // >> kd_max 655.35
  assert(motor_control_submit_config(&ctx, &gains, 150));
  motor_control_service(&ctx, 160);
  assert(has_result_event(&ctx, 1U, MOTOR_PROTOCOL_CONFIG_OK));
  // 冲掉 service 期间可能的软停帧（同为 12B 命令帧，避免混入下方断言）。
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {
  }

  motor_control_command_snapshot_t s2 = make_snapshot(2, 170);
  snapshot_add(&s2, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 180));
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  bool found_mit = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].size == 12U &&
        frames[i].can_id == motor_protocol_vaxor_command_id(5)) {
      motor_protocol_joint_command_t wire = {};
      assert(motor_protocol_unpack_vaxor_command(frames[i].data, 12, &wire));
      assert(fabs(wire.kp - 0.65535) < 1e-6); // 必须钳到上限（非静默丢增益）
      assert(wire.kd <= 655.35 + 0.02);
      found_mit = true;
    }
  }
  assert(found_mit);
}

// Vaxor 软件限位：打包前钳制 + limit_flags（ARD §26.1）。
static void test_vaxor_software_limits_clamp_before_pack() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));
  motor_control_service(&ctx, 140);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {
  }

  auto *limited = motor_control_find_entry(&ctx, 5);
  limited->soft_min_rad = -0.5f;
  limited->soft_max_rad = 0.5f;
  limited->has_soft_limits = true;
  motor_control_service(&ctx, 160);
  // 冲掉 service 期间的软停帧（同为 12B 命令帧，避免混入下方断言）。
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {
  }

  // 目标 1.0 rad 超上限 → 钳到 0.5（关节侧）→ 线协议位置 = 0.5×50 = 25 rad。
  motor_control_command_snapshot_t s2 = make_snapshot(2, 170);
  snapshot_add(&s2, 5, 1.0f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 180));
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  bool found = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].size == 12U &&
        frames[i].can_id == motor_protocol_vaxor_command_id(5)) {
      motor_protocol_joint_command_t wire = {};
      assert(motor_protocol_unpack_vaxor_command(frames[i].data, 12, &wire));
      assert(fabs(wire.position - 25.0) < 0.01);
      found = true;
    }
  }
  assert(found);

  motor_control_status_t statuses[8];
  size_t m = motor_control_copy_statuses(&ctx, statuses, 8, 190);
  bool flagged = false;
  for (size_t i = 0; i < m; ++i) {
    if (statuses[i].motor_id == 5 &&
        (statuses[i].limit_flags & MOTOR_PROTOCOL_LIMIT_POS_MAX) != 0U) {
      flagged = true;
    }
  }
  assert(flagged);
}

// 配置事务（vaxor SET_MODE）：事务跨服务节拍逐阶段推进，期间该电机不出
// 运动帧；完成后出结果事件、运动恢复（ARD §20.4/§20.6）。
static void test_vaxor_mode_transaction_gates_motion() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));
  motor_control_service(&ctx, 140);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {
  }

  motor_protocol_config_request_t mode = {};
  mode.request_id = 7U;
  mode.motor_id = 5;
  mode.kind = MOTOR_PROTOCOL_CONFIG_SET_MODE;
  mode.mode = MOTOR_PROTOCOL_MODE_MIT;
  assert(motor_control_submit_config(&ctx, &mode, 150));

  // 边界 1：单阶段 SET_MODE 仅发 P2 control(run=0) 并立刻收敛 UNCONFIRMED（禁止通过 P2 发 run=1）。
  motor_control_command_snapshot_t s2 = make_snapshot(2, 152);
  snapshot_add(&s2, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 155));
  motor_control_service(&ctx, 160); // 阶段 0 发出并收尾
  size_t n1 = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n1 == 1);
  assert(frames[0].can_id == motor_protocol_vaxor_control_id(5));
  assert(frames[0].size == 8U);
  assert(frames[0].tx_class == MOTOR_PROTOCOL_TX_CLASS_P2);
  assert(frames[0].data[0] == 0U); // run=false
  // vaxor 模式切换无厂家确认对象（config_verify_required）→ 收敛 UNCONFIRMED
  // 而非 OK（ARD §20.5 / 禁止项 9：不谎报"已确认"）。
  assert(has_result_event(&ctx, 7U, MOTOR_PROTOCOL_CONFIG_UNCONFIRMED));

  // 边界 2：事务完成 → 先发使能帧重走使能序列，再发 MIT。
  motor_control_command_snapshot_t s4 = make_snapshot(4, 172);
  snapshot_add(&s4, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s4, 175));
  motor_control_service(&ctx, 180);
  size_t n3 = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n3 >= 2);
  assert(frames[0].can_id == motor_protocol_vaxor_control_id(5));
  assert(frames[0].data[0] == 1U); // 重使能：run=true
  assert(frames[1].can_id == motor_protocol_vaxor_command_id(5));
  assert(frames[1].size == 12U); // MIT 恢复
}

// CERB 限位写：CANopen 快速 SDO 四阶段（写下限/读下限/写上限/读上限）→ OK。
static void test_cerb_set_mode_mit_immediate_ok() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  motor_protocol_config_request_t mode = {};
  mode.request_id = 3U;
  mode.motor_id = 7;
  mode.kind = MOTOR_PROTOCOL_CONFIG_SET_MODE;
  mode.mode = MOTOR_PROTOCOL_MODE_MIT;
  assert(motor_control_submit_config(&ctx, &mode, 110));
  motor_control_service(&ctx, 120);
  motor_control_service(&ctx, 130);
  assert(has_result_event(&ctx, 3U, MOTOR_PROTOCOL_CONFIG_OK));
}

// 故障路径：vaxor 状态帧故障字非零 → FAULT 禁运动；故障消失 → READY_DISABLED。
static void test_vendor_fault_latches_and_recovers() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));
  motor_control_service(&ctx, 140);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);

  motor_protocol_raw_frame_t faulted = vaxor_status(5, 0x12345678, 150);
  motor_control_on_raw_frame(&ctx, &faulted);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_FAULT);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_FAULT, 5));

  // 故障恢复（厂商故障位清零）→ READY_DISABLED，需走正常使能链路。
  motor_protocol_raw_frame_t cleared = vaxor_status(5, 0, 160);
  motor_control_on_raw_frame(&ctx, &cleared);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
}

// mock adapter：事务响应 ADVANCE → OK；重试超限 → 失败；
// 未决期间新请求 BUSY；结果事件携带 request_id（ARD §20.3/§20.4）。
static void test_mock_transaction_advance_retry_busy_timeout() {
  motor_control_context_t ctx;
  const motor_protocol_adapter_t *adapters[1] = {&g_mock_adapter};
  motor_control_init(&ctx, adapters, 1);
  uint8_t payload[4] = {};
  motor_protocol_raw_frame_t f = raw_frame(0, 0x603, 4, payload, 100);
  motor_control_on_raw_frame(&ctx, &f);
  assert(ctx.entry_count == 1);
  motor_control_set_agent_connected(&ctx, true, 110);
  assert(motor_control_set_authorization(&ctx, true, 115));
  // 绑定 mock Profile（SET_MODE 门禁要求身份已确认）。
  assert(motor_control_bind_profile_ptr(&ctx, 3, &g_mock_profile, 118));
  enable_test_motor(&ctx, 3, 119);

  // 偶数 request_id → 响应 ADVANCE → OK。
  motor_protocol_config_request_t ok_req = {};
  ok_req.request_id = 2U;
  ok_req.motor_id = 3;
  ok_req.kind = MOTOR_PROTOCOL_CONFIG_SET_MODE;
  assert(motor_control_submit_config(&ctx, &ok_req, 120));
  motor_control_service(&ctx, 130); // 发出阶段帧，进入等待
  // 未决期间重复请求 → BUSY（ARD §20.3：不排队、不覆盖）。
  motor_protocol_config_request_t busy_req = ok_req;
  busy_req.request_id = 4U;
  assert(!motor_control_submit_config(&ctx, &busy_req, 135));
  assert(has_result_event(&ctx, 4U, MOTOR_PROTOCOL_CONFIG_BUSY));
  // 响应到达 → ADVANCE → OK。
  uint8_t response_payload[4] = {1, 0, 0, 0};
  motor_protocol_raw_frame_t response =
      raw_frame(0, 0x603, 4, response_payload, 140);
  motor_control_on_raw_frame(&ctx, &response);
  assert(has_result_event(&ctx, 2U, MOTOR_PROTOCOL_CONFIG_OK));

  // 响应内容不匹配（data[0]≠1）→ 每次裁决 RETRY，超过 2 次自动重试
  // → 读回不一致失败（UNCONFIRMED，禁止项 9）。
  motor_protocol_config_request_t retry_req = {};
  retry_req.request_id = 5U;
  retry_req.motor_id = 3;
  retry_req.kind = MOTOR_PROTOCOL_CONFIG_SET_MODE;
  assert(motor_control_submit_config(&ctx, &retry_req, 150));
  uint8_t mismatch_payload[4] = {0, 0, 0, 0};
  motor_protocol_raw_frame_t mismatch =
      raw_frame(0, 0x603, 4, mismatch_payload, 160);
  motor_control_service(&ctx, 160);            // 发出 #1
  motor_control_on_raw_frame(&ctx, &mismatch); // RETRY #1
  motor_control_service(&ctx, 170);            // 重发 #2
  motor_control_on_raw_frame(&ctx, &mismatch); // RETRY #2
  motor_control_service(&ctx, 180);            // 重发 #3
  motor_control_on_raw_frame(&ctx, &mismatch); // 第 3 次 RETRY → 超限
  assert(has_result_event(&ctx, 5U, MOTOR_PROTOCOL_CONFIG_UNCONFIRMED));

  // 无响应超时路径：每阶段 50ms 超时，≤2 次重试后 TIMEOUT。
  motor_protocol_config_request_t silent = {};
  silent.request_id = 8U;
  silent.motor_id = 3;
  silent.kind = MOTOR_PROTOCOL_CONFIG_SET_MODE;
  assert(motor_control_submit_config(&ctx, &silent, 200));
  motor_control_service(&ctx, 210); // 发出，deadline 260
  motor_control_service(&ctx, 255); // 未到期
  motor_control_service(&ctx, 261); // 超时重试 #1
  motor_control_service(&ctx, 311); // 超时重试 #2
  motor_control_service(&ctx, 361); // 重试耗尽 → TIMEOUT
  assert(has_result_event(&ctx, 8U, MOTOR_PROTOCOL_CONFIG_TIMEOUT));
}

// 发现探测：CERB 发 0x080 SYNC（P2）；仅 vaxor 注册表 → 拒绝。
static void test_probe_discovery_cerb_only() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  assert(motor_control_probe_discovery(&ctx, 1));
  motor_protocol_tx_frame_t frames[4];
  size_t n = flush_tx(&ctx, frames, 4);
  assert(n == 1);
  assert(frames[0].can_id == 0x080U);
  assert(frames[0].tx_class == MOTOR_PROTOCOL_TX_CLASS_P2);

  motor_control_context_t ctx2;
  const motor_protocol_adapter_t *vaxor_only[1] = {&motor_protocol_vaxor_adapter};
  motor_control_init(&ctx2, vaxor_only, 1);
  assert(!motor_control_probe_discovery(&ctx2, 0));
}

// 事件环：环满挤掉并计数（不静默），drain 消费。
static void test_event_ring_drains_and_counts_drops() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  // 环满丢最旧、保最新并计数。非法快照每次产生一条 SNAPSHOT_REJECTED，
  // 可填满事件环，不受设备节点数限制。
  const uint32_t overflow = 8U;
  const uint32_t pushed = MOTOR_CONTROL_MAX_EVENTS + overflow;
  motor_control_command_snapshot_t bad = make_snapshot(1U, 100U);
  bad.target_count = (uint8_t)(MOTOR_CONTROL_MAX_SNAPSHOT_TARGETS + 1U);
  for (uint32_t i = 0; i < pushed; ++i) {
    assert(!motor_control_apply_command_snapshot(&ctx, &bad, 100U + i));
  }
  assert(ctx.snapshot_rejected_count == pushed); // 每次拒绝都出事件，不静默
  motor_control_event_t events[MOTOR_CONTROL_MAX_EVENTS];
  size_t total = 0;
  size_t n;
  while ((n = motor_control_drain_events(&ctx, events,
      MOTOR_CONTROL_MAX_EVENTS)) > 0) {
    total += n;
  }
  assert(total == MOTOR_CONTROL_MAX_EVENTS);
  assert(ctx.event_dropped_count == overflow);
}

// TX 收集：容量不足时余量保留（不丢），续取可得；P0 优先出队。
static void test_collect_tx_capacity_and_remainder() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  bring_vaxor_to_ready(&ctx, 6, "vaxor_2550", 110);
  motor_control_command_snapshot_t s = make_snapshot(1, 130);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  snapshot_add(&s, 6, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 140));
  motor_control_service(&ctx, 150);

  motor_protocol_tx_frame_t frames[2];
  size_t n1 = flush_tx(&ctx, frames, 2);
  assert(n1 == 2);
  size_t n2 = flush_tx(&ctx, frames, 2);
  assert(n2 == 2);
  assert(ctx.tx_dropped_count == 0);
}

// 状态副本：state_age_ms 用单调时基；无反馈 = NaN。
static void test_motion_state_age_and_nan() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);

  motor_protocol_raw_frame_t f = vaxor_reply(5, 1.0, 0.0, 0.0, 400);
  motor_control_on_raw_frame(&ctx, &f);
  motor_control_service(&ctx, 450);

  motor_control_motion_state_t states[4];
  size_t n = motor_control_copy_motion_states(&ctx, states, 4, 450);
  assert(n == 1);
  assert(states[0].motor_id == 5);
  assert(states[0].state_age_ms == 50);
  assert(fabs(states[0].position_rad - 1.0 / 50.0) < 1e-4);

  // 无反馈电机 → 位置可解（CERB 关节侧直通，无需 Profile），速度/扭矩
  // 依赖 Profile（未绑定 → NaN），仍在发现态。
  motor_protocol_raw_frame_t cf = cerb_feedback(9, 410);
  motor_control_on_raw_frame(&ctx, &cf);
  motor_control_service(&ctx, 460);
  motor_control_motion_state_t states2[8];
  size_t m = motor_control_copy_motion_states(&ctx, states2, 8, 460);
  assert(m == 2);
  for (size_t i = 0; i < m; ++i) {
    if (states2[i].motor_id == 9) {
      assert(fabs(states2[i].position_rad - 10.0 * M_PI / 180.0) < 1e-4);
      assert(std::isnan(states2[i].velocity_rad_s));
      assert(std::isnan(states2[i].effort_nm));
      assert(states2[i].lifecycle == MOTOR_CONTROL_LIFECYCLE_DISCOVERED);
    }
  }
}

// 未知帧计数（不归属任何协议的 CAN ID、非法节点号）。
static void test_unknown_frame_counted() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = raw_frame(0, 0x123, 8, nullptr, 100);
  motor_control_on_raw_frame(&ctx, &f);
  assert(ctx.unknown_frame_count == 1);
  assert(ctx.entry_count == 0);
}

// 诊断输出：统一故障码 + 厂家故障字透传 + 公共保护位。
static void test_status_copy_fields() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_protocol_raw_frame_t faulted = vaxor_status(5, 0xdeadbeef, 120);
  motor_control_on_raw_frame(&ctx, &faulted);
  motor_control_status_t statuses[4];
  size_t n = motor_control_copy_statuses(&ctx, statuses, 4, 130);
  assert(n == 1);
  assert(statuses[0].motor_id == 5);
  assert(statuses[0].unified_fault_code == MOTOR_CONTROL_FAULT_VENDOR);
  assert(statuses[0].vendor_fault_code == 0xdeadbeefU);
  assert((statuses[0].protection_flags & MOTOR_PROTOCOL_PROT_VENDOR_FAULT) != 0U);
  assert(statuses[0].lifecycle == MOTOR_CONTROL_LIFECYCLE_FAULT);
}

// Profile 绑定拒绝：越界索引 / 协议不符 → 拒绝 + 事件 + 保持不可控；
// 正确绑定后收敛 READY_DISABLED。
static void test_bind_profile_rejection() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = vaxor_reply(5, 0.0, 0.0, 0.0, 100);
  motor_control_on_raw_frame(&ctx, &f);

  // 越界索引与协议不匹配都要拒绝。
  assert(!motor_control_bind_profile(&ctx, 5, motor_control_profile_count(), 110));
  size_t cerb_idx;
  assert(find_profile("cerb_r58_101", &cerb_idx));
  assert(!motor_control_bind_profile(&ctx, 5, cerb_idx, 115));
  assert(entry_of(&ctx, 5)->profile == nullptr);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_PROFILE_REJECTED, 5));
  // 正确绑定仍可继续。
  size_t vaxor_idx;
  assert(find_profile("vaxor_2550", &vaxor_idx));
  assert(motor_control_bind_profile(&ctx, 5, vaxor_idx, 120));
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
}

// ---------------------------------------------------------------------------
// 安全边界回归覆盖
// ---------------------------------------------------------------------------

// 使能整定窗内的电机属于受控集合：快照缺席即软停。
static void test_settle_window_absence_soft_stops() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130)); // 使能帧，整定中
  motor_control_service(&ctx, 140);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(entry_of(&ctx, 7)->motion_enabled);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {
  }

  // 空快照（合法）＝该电机缺席 → 整定窗内也必须软停（P0 阻尼帧 + SAFE_STOP）。
  motor_control_command_snapshot_t absent = make_snapshot(2, 150); // 0 目标
  assert(motor_control_apply_command_snapshot(&ctx, &absent, 160));
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  bool found_damping = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].tx_class == MOTOR_PROTOCOL_TX_CLASS_P0 &&
        frames[i].can_id == 0x110U + 7U && frames[i].size == 12U) {
      found_damping = true; // 软停阻尼帧（使能位保持、kd=默认阻尼）
    }
  }
  assert(found_damping);

  // 心跳保活（SYNC 上报帧承担总线检测，静默 100ms 即离线）。
  motor_protocol_raw_frame_t hb1 = cerb_feedback(7, 200);
  motor_control_on_raw_frame(&ctx, &hb1);
  motor_protocol_raw_frame_t hb2 = cerb_feedback(7, 290);
  motor_control_on_raw_frame(&ctx, &hb2);

  // 电机重新出现在新鲜快照 → 恢复 ACTIVE（整定到期由 service 清除后下发）。
  motor_control_command_snapshot_t s2 = make_snapshot(3, 305);
  snapshot_add(&s2, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 310)); // 整定未清，仅记录
  motor_control_service(&ctx, 315); // 整定到期（enable_pending 清除）
  motor_control_command_snapshot_t s3 = make_snapshot(4, 320);
  snapshot_add(&s3, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s3, 325));
  motor_control_service(&ctx, 330);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
}

// 缓冲满时 P0 失能帧驱逐非 P0 帧入队（ARD §22.1），不得静默丢失。
static void test_p0_preempts_full_buffer() {
  motor_control_context_t ctx;
  const motor_protocol_adapter_t *adapters[1] = {&g_mock_adapter};
  motor_control_init(&ctx, adapters, 1);
  uint8_t payload[4] = {};
  motor_protocol_raw_frame_t f = raw_frame(0, 0x603, 4, payload, 100);
  motor_control_on_raw_frame(&ctx, &f);
  motor_control_set_agent_connected(&ctx, true, 110);
  assert(motor_control_set_authorization(&ctx, true, 115));
  assert(motor_control_bind_profile_ptr(&ctx, 3, &g_mock_profile, 118));
  enable_test_motor(&ctx, 3, 119);

  // Saturate with unrelated P2 work: repeated same-axis P1 is latest-wins.
  motor_control_command_snapshot_t snapshot = make_snapshot(1U, 130U);
  snapshot_add(&snapshot, 3, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &snapshot, 130U));
  motor_protocol_tx_frame_t work{};
  work.tx_class = MOTOR_PROTOCOL_TX_CLASS_P2;
  while (ctx.tx_count < MOTOR_CONTROL_MAX_TX_PENDING)
    assert(motor_control_push_tx(&ctx, &work));
  const uint32_t dropped_before = ctx.tx_dropped_count;
  motor_control_set_agent_connected(&ctx, false, 131U);
  // The barrier frees this axis's old enable/target and preserves unrelated P2.
  assert(ctx.tx_dropped_count == dropped_before);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  bool found_disable = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].tx_class == MOTOR_PROTOCOL_TX_CLASS_P0 &&
        frames[i].can_id == 0x620U + 3U) {
      found_disable = true;
    }
  }
  assert(found_disable);
  assert(!entry_of(&ctx, 3)->p0_pending); // 未挂起重试（已成功入队）
}

// 过期快照门（ARD §51.3）：>30ms 软停、>100ms 撤权，且不记录、
// 不复位级联标志。
static void test_stale_snapshot_gates() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));
  motor_control_service(&ctx, 140);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);

  // 100<age≤200：软停级联，快照不被记录（序号 2 尚未被消费）。
  // 本用例只验证命令时效；局部刷新真实测量，避免新的运动反馈门成为
  // 提前触发条件。
  motor_protocol_raw_frame_t feedback = vaxor_reply(5, 0.0, 0.0, 0.0, 305);
  motor_control_on_raw_frame(&ctx, &feedback);
  motor_control_command_snapshot_t stale30 = make_snapshot(2, 205);
  snapshot_add(&stale30, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &stale30, 315)); // age=110
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  assert(ctx.last_snapshot_sequence == 1U); // 未记录

  // age>200：撤权 + 协议级失能。
  feedback = vaxor_reply(5, 0.0, 0.0, 0.0, 325);
  motor_control_on_raw_frame(&ctx, &feedback);
  motor_control_command_snapshot_t stale100 = make_snapshot(3, 105);
  snapshot_add(&stale100, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &stale100, 330)); // age=225
  assert(!ctx.authorized);
  assert(ctx.require_new_snapshot);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);

  // 恢复链：新授权 + 序号 2 的新鲜快照（过期快照未消费序号）→ ACTIVE。
  assert(motor_control_set_authorization(&ctx, true, 340));
  enable_test_motor(&ctx, 5, 341U);
  motor_control_command_snapshot_t fresh = make_snapshot(2, 345);
  snapshot_add(&fresh, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &fresh, 350));
  motor_protocol_raw_frame_t keepalive = vaxor_reply(5, 0.0, 0.0, 0.0, 355);
  motor_control_on_raw_frame(&ctx, &keepalive); // 自主上报保活，防误判离线
  motor_control_service(&ctx, 360);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
}

// CONFIG_CONFLICT 锁存穿越 OFFLINE/重连，不自动解除（§9.3）。
static void test_conflict_survives_offline_reconnect() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t vaxor_first = vaxor_reply(7, 0.0, 0.0, 0.0, 100);
  motor_control_on_raw_frame(&ctx, &vaxor_first);
  motor_protocol_raw_frame_t cerb_conflict = cerb_feedback(7, 110);
  motor_control_on_raw_frame(&ctx, &cerb_conflict); // 同 node 不同协议 → 冲突
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);

  // 长静默：冲突态不降级 OFFLINE（§9.3 —— 离线不得成为解除冲突的通道）。
  motor_control_service(&ctx, 300);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);

  // 设备回来 → 冲突保持锁存（不得自动解除）。
  motor_protocol_raw_frame_t vaxor_back = vaxor_reply(7, 0.0, 0.0, 0.0, 400);
  motor_control_on_raw_frame(&ctx, &vaxor_back);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);
  motor_control_service(&ctx, 410);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);
}

// 重号检测边界与冲突冻结。

// 事件计数（drain 是消费性的，一次扫完；与 events_contain 同源）。
static size_t count_events(motor_control_context_t *ctx,
    motor_control_event_type_t type, uint16_t motor_id) {
  motor_control_event_t events[64];
  size_t total = 0;
  size_t n;
  while ((n = motor_control_drain_events(ctx, events, 64)) > 0) {
    for (size_t i = 0; i < n; ++i) {
      if (events[i].type == type && events[i].motor_id == motor_id) {
        total++;
      }
    }
  }
  return total;
}

// 同总线、同协议、同节点的两台设备无法区分，固件视为同一表项。
// 重号可能引起 CAN 错误或反馈超时，配置层须保证节点号唯一。
static void test_same_bus_same_protocol_duplicate_is_undetectable() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t first = cerb_feedback(7, 100);
  motor_control_on_raw_frame(&ctx, &first);
  motor_protocol_raw_frame_t second = cerb_feedback(7, 110);
  motor_control_on_raw_frame(&ctx, &second); // 同节点、同总线、同协议

  assert(ctx.entry_count == 1); // 仍只建一台，不报冲突
  // 后续帧照常推进到 IDENTIFYING，不产生重号冲突。
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_IDENTIFYING);
  assert(count_events(&ctx, MOTOR_CONTROL_EVENT_CONFIG_CONFLICT, 7) == 0);
}

// ACTIVE 时注入冲突，须冻结运动并推送 P0 失能帧。
static void test_conflict_latch_freezes_motion_and_disables() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = vaxor_reply(5, 0.0, 0.0, 0.0, 100);
  motor_control_on_raw_frame(&ctx, &f);
  size_t idx;
  assert(find_profile("vaxor_2550", &idx));
  assert(motor_control_bind_profile(&ctx, 5, idx, 110));
  // 首帧早于型号绑定，绑定后补一帧真实测量，供后续运动门禁使用。
  motor_protocol_raw_frame_t measured = vaxor_reply(5, 0.0, 0.0, 0.0, 110);
  motor_control_on_raw_frame(&ctx, &measured);
  motor_control_set_agent_connected(&ctx, true, 120);
  motor_control_set_authorization(&ctx, true, 130);
  enable_test_motor(&ctx, 5, 130);
  motor_control_command_snapshot_t s = make_snapshot(1, 140);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 150));
  motor_control_service(&ctx, 160);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  assert(entry_of(&ctx, 5)->motion_enabled);
  {
    // 排空使能帧(P0)与 MIT 帧(P1)，让下面的 P0 计数干净。
    motor_protocol_tx_frame_t junk[MOTOR_CONTROL_MAX_TX_PENDING];
    while (motor_control_collect_tx(&ctx, junk, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {
    }
  }

  // 同 node 走 CERB → 跨协议冲突。
  motor_protocol_raw_frame_t conflict = cerb_feedback(5, 170);
  motor_control_on_raw_frame(&ctx, &conflict);

  const motor_control_entry_t *e = entry_of(&ctx, 5);
  assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);
  assert(!e->motion_enabled);
  assert(!e->has_target);
  assert(!e->motion_authorized);
  // policy_enable 一并冻结：否则锁存清除后会仅凭全局授权 + 新快照自动复运动，
  // 违反 ARD §36「失败不自动恢复运动授权」。
  assert(!e->policy_enable);
  assert(!e->enable_pending);
  assert(e->unified_fault_code == MOTOR_CONTROL_FAULT_CONFIG_CONFLICT);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) == 1); // 失能帧
}

// 冲突事件只推一次：重复的冲突帧不得刷屏事件环。
static void test_conflict_event_pushed_once() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t seed = cerb_feedback(7, 100);
  motor_control_on_raw_frame(&ctx, &seed);
  for (uint32_t t = 110; t <= 300; t += 10) {
    motor_protocol_raw_frame_t conflict = vaxor_reply(7, 0.0, 0.0, 0.0, t);
    motor_control_on_raw_frame(&ctx, &conflict);
  }
  assert(count_events(&ctx, MOTOR_CONTROL_EVENT_CONFIG_CONFLICT, 7) == 1);
}

// 识别只在服务节拍上发生：帧路径只推进 DISCOVERED → IDENTIFYING，不绑定
// （识别要发事务帧，属于服务路径的职责，RX 路径不做总线输出）。
// DISCOVERED→IDENTIFYING 中间态可观测（ARD §43.1 第 1 条）。
static void test_identifying_state_observed() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f1 = vaxor_reply(5, 0.0, 0.0, 0.0, 100);
  motor_control_on_raw_frame(&ctx, &f1);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_DISCOVERED);
  motor_protocol_raw_frame_t f2 = vaxor_reply(5, 0.0, 0.0, 0.0, 120);
  motor_control_on_raw_frame(&ctx, &f2);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_IDENTIFYING);
}

// 事件携带 MCU 单调时戳（ARD §18.2）。
static void test_event_carries_tick() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = vaxor_reply(5, 0.0, 0.0, 0.0, 777);
  motor_control_on_raw_frame(&ctx, &f);
  motor_control_event_t events[64];
  size_t n;
  bool tick_ok = false;
  while ((n = motor_control_drain_events(&ctx, events, 64)) > 0) {
    for (size_t i = 0; i < n; ++i) {
      if (events[i].type == MOTOR_CONTROL_EVENT_DISCOVERED &&
          events[i].tick_ms == 777U) {
        tick_ok = true;
      }
    }
  }
  assert(tick_ok);
}

// P1 溢出丢弃计数可见（P0 路径由 test_p0_preempts_full_buffer 覆盖）。
static void test_tx_drop_counted() {
  motor_control_context_t ctx;
  const motor_protocol_adapter_t *adapters[1] = {&g_mock_adapter};
  motor_control_init(&ctx, adapters, 1);
  uint8_t payload[4] = {};
  motor_protocol_raw_frame_t f = raw_frame(0, 0x603, 4, payload, 100);
  motor_control_on_raw_frame(&ctx, &f);
  motor_control_set_agent_connected(&ctx, true, 110);
  assert(motor_control_set_authorization(&ctx, true, 115));
  assert(motor_control_bind_profile_ptr(&ctx, 3, &g_mock_profile, 118));
  enable_test_motor(&ctx, 3, 119);
  uint32_t seq = 1;
  ctx.tx_count = 0U;
  motor_protocol_tx_frame_t work{};
  work.tx_class = MOTOR_PROTOCOL_TX_CLASS_P2;
  for (size_t i = 0; i < MOTOR_CONTROL_MAX_TX_PENDING; ++i)
    assert(motor_control_push_tx(&ctx, &work));
  work.tx_class = MOTOR_PROTOCOL_TX_CLASS_P1;
  const auto dropped_before = ctx.tx_dropped_count;
  assert(!motor_control_push_tx(&ctx, &work));
  assert(ctx.tx_dropped_count == dropped_before + 1U);

}

// SET_MODE 门禁：未识别（无 Profile）电机不得受理（INVALID）。
static void test_set_mode_gating_on_unidentified() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = vaxor_reply(5, 0.0, 0.0, 0.0, 100);
  motor_control_on_raw_frame(&ctx, &f); // DISCOVERED，未绑定 Profile
  motor_protocol_config_request_t mode = {};
  mode.request_id = 11U;
  mode.motor_id = 5;
  mode.kind = MOTOR_PROTOCOL_CONFIG_SET_MODE;
  mode.mode = 0U;
  assert(!motor_control_submit_config(&ctx, &mode, 120));
  assert(has_result_event(&ctx, 11U, MOTOR_PROTOCOL_CONFIG_INVALID));
}

// 逐电机 Enable（MotorPolicy）：false 立即失能并冻结，
// true 重立授权（仍需新快照）；OFFLINE 冻结后必须显式重发 Enable。
static void test_policy_enable_disables_and_arms() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));
  motor_control_service(&ctx, 140);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {
  }

  // enable=false：立即软停+失能，清逐电机授权，出 DISABLE 事件。
  motor_protocol_config_request_t disable = {};
  disable.request_id = 1U;
  disable.motor_id = 5;
  disable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  disable.enable = false;
  assert(motor_control_submit_config(&ctx, &disable, 150));
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(!entry_of(&ctx, 5)->policy_enable);
  assert(!entry_of(&ctx, 5)->motion_authorized);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) >= 1); // 失能帧

  // 冻结中：新快照也不会恢复运动。
  motor_control_command_snapshot_t s2 = make_snapshot(2, 170);
  snapshot_add(&s2, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 180));
  motor_control_service(&ctx, 190);
  assert(entry_of(&ctx, 5)->lifecycle != MOTOR_CONTROL_LIFECYCLE_ACTIVE);

  // enable=true：重立授权；下一个新鲜快照恢复 ACTIVE。
  motor_protocol_config_request_t enable = {};
  enable.request_id = 2U;
  enable.motor_id = 5;
  enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  enable.enable = true;
  assert(motor_control_submit_config(&ctx, &enable, 200));
  assert(entry_of(&ctx, 5)->policy_enable);
  assert(entry_of(&ctx, 5)->motion_authorized);
  // Enable 决议本身不替代真实测量；恢复前补一帧新鲜反馈。
  motor_protocol_raw_frame_t recovered_feedback =
      vaxor_reply(5, 0.0, 0.0, 0.0, 215);
  motor_control_on_raw_frame(&ctx, &recovered_feedback);
  motor_control_command_snapshot_t s3 = make_snapshot(3, 210);
  snapshot_add(&s3, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s3, 220));
  motor_protocol_raw_frame_t keepalive = vaxor_reply(5, 0.0, 0.0, 0.0, 225);
  motor_control_on_raw_frame(&ctx, &keepalive); // 自主上报保活，防误判离线
  motor_control_service(&ctx, 230);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
}

// 厂家故障恢复语义：FAULT 清除回 READY_DISABLED 后，逐电机
// motion_authorized 已在故障锁存时清除——快照重现**不得**自动恢复运动；
// 必须显式 SET_ENABLE(true) 复立授权位（"失败不自动恢复运动授权"）。
// 全局重授权只重立非冻结态（会话派生授权的安全边界）：FAULT/OFFLINE/
// CONFIG_CONFLICT 表项的逐电机授权位不被复活，恢复只能复位控制板。
static void test_global_reauth_skips_frozen_lifecycles() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_protocol_raw_frame_t faulted = vaxor_status(5, 0x12345678, 125);
  motor_control_on_raw_frame(&ctx, &faulted);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_FAULT);
  (void)motor_control_set_authorization(&ctx, true, 130);
  assert(!entry_of(&ctx, 5)->motion_authorized); // FAULT 不复活
  assert(ctx.authorized);

  // 故障清除 → READY_DISABLED：全局位可重立，但 policy_enable 冻结仍挡命令。
  motor_protocol_raw_frame_t cleared = vaxor_status(5, 0, 135);
  motor_control_on_raw_frame(&ctx, &cleared);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  (void)motor_control_set_authorization(&ctx, true, 140);
  assert(entry_of(&ctx, 5)->motion_authorized);
  assert(!entry_of(&ctx, 5)->policy_enable); // 仍须复位才能运动
}

static void test_fault_recovery_requires_reauth() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 110);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 115));
  motor_control_service(&ctx, 120);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // 故障锁存：20B 状态帧故障字非零 → FAULT + P0 失能帧。
  motor_protocol_raw_frame_t faulted = vaxor_status(5, 0x12345678, 125);
  motor_control_on_raw_frame(&ctx, &faulted);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_FAULT);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_FAULT, 5));
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING); // 冲走 P0 失能帧

  // 故障清除 → READY_DISABLED；逐电机授权位保持清除。
  motor_protocol_raw_frame_t cleared = vaxor_status(5, 0, 130);
  motor_control_on_raw_frame(&ctx, &cleared);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);

  // 新完整快照重现 → 不得自动恢复运动（授权位已清）。
  motor_control_command_snapshot_t s2 = make_snapshot(2, 135);
  snapshot_add(&s2, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 140));
  motor_control_service(&ctx, 145);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 0); // 无使能帧、无 MIT 帧

  // 显式 SET_ENABLE(true) 复立授权位 → 快照恢复正常运动。
  motor_protocol_config_request_t enable = {};
  enable.request_id = 9U;
  enable.motor_id = 5;
  enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  enable.enable = true;
  assert(motor_control_submit_config(&ctx, &enable, 150));
  motor_control_command_snapshot_t s3 = make_snapshot(3, 155);
  snapshot_add(&s3, 5, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s3, 160));
  motor_control_service(&ctx, 165);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
}

// 故障/冲突锁存必须冻结 policy_enable。全局 set_authorization(true) 会
// 重立全部表项 motion_authorized，若 policy_enable 残留 true，故障清除后仅
// 重发全局授权 + 新快照即自动复运动——违反 ARD §36「失败不自动恢复」。
// 修复后：撤权→再授权 + 新快照 ⇒ 0 运动帧；显式 SET_ENABLE(true) 才恢复。
static void test_fault_recovery_no_motion_without_explicit_enable() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 7, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 110);
  snapshot_add(&s, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 115));
  motor_control_service(&ctx, 120);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // 故障锁存 → 厂商故障位清零 → READY_DISABLED。
  motor_protocol_raw_frame_t faulted = vaxor_status(7, 0x12345678, 150);
  motor_control_on_raw_frame(&ctx, &faulted);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_FAULT);
  motor_protocol_raw_frame_t cleared = vaxor_status(7, 0, 160);
  motor_control_on_raw_frame(&ctx, &cleared);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // 撤权 → 再授权（全局重立 motion_authorized）+ 新快照：修复前 policy_enable
  // 残留 true → 运动自动恢复（缺陷路径）；修复后必须 0 帧。
  assert(motor_control_set_authorization(&ctx, false, 170));
  assert(motor_control_set_authorization(&ctx, true, 175));
  motor_control_command_snapshot_t s2 = make_snapshot(2, 180);
  snapshot_add(&s2, 7, 0.2f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 185));
  motor_control_service(&ctx, 190);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 0); // 无使能帧、无 MIT 帧：policy_enable 冻结生效

  // 显式 SET_ENABLE(true) → 快照恢复运动。
  motor_protocol_config_request_t enable = {};
  enable.request_id = 21U;
  enable.motor_id = 7;
  enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  enable.enable = true;
  assert(motor_control_submit_config(&ctx, &enable, 200));
  motor_control_command_snapshot_t s3 = make_snapshot(3, 210);
  snapshot_add(&s3, 7, 0.3f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s3, 215));
  motor_control_service(&ctx, 220);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // 冲突锁存同样冻结 policy_enable：同 node 换协议（vaxor→cerb）即冲突。
  motor_protocol_raw_frame_t cross = cerb_feedback(7, 230);
  motor_control_on_raw_frame(&ctx, &cross);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);
  assert(!entry_of(&ctx, 7)->policy_enable);
}

// 撤权/离线中止进行中配置事务时必须回 CONFIG_UNCONFIRMED 终态：
// 七码无「中止」码（msgs 冻结），UNCONFIRMED（写入效果无法确认）语义最诚实；
// 否则上层请求会悬挂到自身超时。
static void test_revoke_aborts_tx_with_unconfirmed() {
  motor_control_context_t ctx;
  const motor_protocol_adapter_t *adapters[1] = {&g_mock_adapter};
  motor_control_init(&ctx, adapters, 1);
  uint8_t payload[4] = {};
  motor_protocol_raw_frame_t f = raw_frame(0, 0x602, 4, payload, 100); // node 2
  motor_control_on_raw_frame(&ctx, &f);
  assert(ctx.entry_count == 1);
  assert(motor_control_bind_profile_ptr(&ctx, 2, &g_mock_profile, 110));
  motor_control_set_agent_connected(&ctx, true, 112);
  assert(motor_control_set_authorization(&ctx, true, 114));
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  motor_protocol_config_request_t mode_req = {};
  mode_req.request_id = 7U;
  mode_req.motor_id = 2;
  mode_req.kind = MOTOR_PROTOCOL_CONFIG_SET_MODE;
  mode_req.mode = 1U;
  assert(motor_control_submit_config(&ctx, &mode_req, 116));
  assert(entry_of(&ctx, 2)->tx_active);
  motor_control_service(&ctx, 118); // 发出阶段帧，进入等待
  assert(entry_of(&ctx, 2)->tx_awaiting);
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // 撤权 → 事务中止 → UNCONFIRMED 终态回告（带原 request_id）。
  assert(motor_control_set_authorization(&ctx, false, 150));
  assert(!entry_of(&ctx, 2)->tx_active);
  assert(has_result_event(&ctx, 7U, MOTOR_PROTOCOL_CONFIG_UNCONFIRMED));
}

static void test_offline_aborts_tx_with_unconfirmed() {
  motor_control_context_t ctx;
  const motor_protocol_adapter_t *adapters[1] = {&g_mock_adapter};
  motor_control_init(&ctx, adapters, 1);
  uint8_t payload[4] = {};
  motor_protocol_raw_frame_t f = raw_frame(0, 0x602, 4, payload, 100); // node 2
  motor_control_on_raw_frame(&ctx, &f);
  assert(ctx.entry_count == 1);
  assert(motor_control_bind_profile_ptr(&ctx, 2, &g_mock_profile, 110));
  motor_control_set_agent_connected(&ctx, true, 112);
  assert(motor_control_set_authorization(&ctx, true, 114));
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  motor_protocol_config_request_t mode_req = {};
  mode_req.request_id = 7U;
  mode_req.motor_id = 2;
  mode_req.kind = MOTOR_PROTOCOL_CONFIG_SET_MODE;
  mode_req.mode = 1U;
  assert(motor_control_submit_config(&ctx, &mode_req, 116));
  assert(entry_of(&ctx, 2)->tx_active);
  motor_control_service(&ctx, 118); // 发出阶段帧，进入等待
  assert(entry_of(&ctx, 2)->tx_awaiting);
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // 停心跳：服务节拍直接跳过事务 50ms 超时（否则 TIMEOUT 先收敛），离线检查
  // 先于 config_step 执行 → 事务被离线中止（而非 TIMEOUT）。
  motor_control_service(&ctx, 1200);
  assert(entry_of(&ctx, 2)->lifecycle == MOTOR_CONTROL_LIFECYCLE_OFFLINE);
  assert(!entry_of(&ctx, 2)->tx_active);
  assert(has_result_event(&ctx, 7U, MOTOR_PROTOCOL_CONFIG_UNCONFIRMED));
}

// 软停帧编码失败与失能路径同语义：挂起 p0_pending 由 service
// 重试；重试仍失败则计数并放弃（不静默丢安全帧）。
static bool mock_encode_soft_stop_fail(const motor_protocol_model_profile_t *p,
    uint16_t node, uint8_t bus,
    motor_protocol_tx_frame_t *out) {
  (void)p; (void)node; (void)bus; (void)out;
  return false;
}

static void test_soft_stop_encode_failure_pends_retry() {
  motor_control_context_t ctx;
  motor_protocol_adapter_t fail_adapter = g_mock_adapter;
  fail_adapter.encode_soft_stop = mock_encode_soft_stop_fail;
  motor_protocol_model_profile_t fail_profile = g_mock_profile;
  fail_profile.protocol = &fail_adapter;
  const motor_protocol_adapter_t *adapters[1] = {&fail_adapter};
  motor_control_init(&ctx, adapters, 1);
  motor_protocol_raw_frame_t f = {};
  f.bus_index = 0;
  f.can_id = 0x600U + 3U;
  f.dlc = 4U;
  f.rx_tick_ms = 100;
  f.data[0] = 1U;
  motor_control_on_raw_frame(&ctx, &f);
  assert(motor_control_bind_profile_ptr(&ctx, 3, &fail_profile, 100));
  enable_test_motor(&ctx, 3, 100);
  motor_control_set_agent_connected(&ctx, true, 100);
  assert(motor_control_set_authorization(&ctx, true, 100));
  motor_control_command_snapshot_t s = make_snapshot(1, 110);
  snapshot_add(&s, 3, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 115));
  motor_control_service(&ctx, 120);
  assert(entry_of(&ctx, 3)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  // 编码失败 → 挂起 + SAFE_STOP（不静默丢帧）。
  motor_control_command_snapshot_t empty = make_snapshot(2, 130);
  assert(motor_control_apply_command_snapshot(&ctx, &empty, 135));
  const motor_control_entry_t *entry = entry_of(&ctx, 3);
  assert(entry->p0_pending);
  assert(entry->p0_kind == 1U); // 公共头注释：0=无，1=软停，2=失能，3=使能
  assert(entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  // service 重试：编码仍失败 → 放弃并计数（可见，不静默）。
  motor_control_service(&ctx, 140);
  assert(!entry_of(&ctx, 3)->p0_pending);
  assert(entry_of(&ctx, 3)->protocol_error_count >= 1);
}

// P1 槽位：MIT/使能帧携带表项索引槽（tx_slot），供任务层把帧路由到
// per-bus 调度器的 latest-wins 槽。两台电机（先 5 后 6）→ 槽 0/1。
static void test_tx_slot_maps_entry_index() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  bring_vaxor_to_ready(&ctx, 6, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 110);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  snapshot_add(&s, 6, 0.2f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 115));
  motor_control_service(&ctx, 120);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  bool saw_mit_5 = false;
  bool saw_mit_6 = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].can_id == motor_protocol_vaxor_command_id(6)) {
      assert(frames[i].tx_slot == 1);
      saw_mit_6 = true;
    }
    if (frames[i].can_id == motor_protocol_vaxor_command_id(5)) {
      assert(frames[i].tx_slot == 0);
      saw_mit_5 = true;
    }
  }
  assert(saw_mit_5 && saw_mit_6);
}

// 内核生成的软停/失能 P0 帧必须携带表项索引（tx_slot），供下游调度器
// FIFO 满回告 motor_control_requeue_p0 按 tx_slot 定位表项，tx_slot 恒 0 会
// 把 p0_pending 错挂表项 0。断言主体用表项索引 ≥1 的电机（motor 6 = entry 1）。
static void test_p0_tx_slot_on_soft_stop_and_disable() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  bring_vaxor_to_ready(&ctx, 6, "vaxor_2550", 100);
  motor_control_command_snapshot_t s = make_snapshot(1, 110);
  snapshot_add(&s, 5, 0.1f, 0.0f, 0.0f);
  snapshot_add(&s, 6, 0.2f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 115));
  motor_control_service(&ctx, 120);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // 空快照 → 双双软停：P0 软停帧 tx_slot 各归其位（vaxor 软停复用命令 CAN-ID）。
  motor_control_command_snapshot_t empty = make_snapshot(2, 130);
  assert(motor_control_apply_command_snapshot(&ctx, &empty, 135));
  motor_control_service(&ctx, 140);
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  bool saw_soft_5 = false;
  bool saw_soft_6 = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].tx_class != MOTOR_PROTOCOL_TX_CLASS_P0) {
      continue;
    }
    if (frames[i].can_id == motor_protocol_vaxor_command_id(6)) {
      assert(frames[i].tx_slot == 1);
      saw_soft_6 = true;
    }
    if (frames[i].can_id == motor_protocol_vaxor_command_id(5)) {
      assert(frames[i].tx_slot == 0);
      saw_soft_5 = true;
    }
  }
  assert(saw_soft_5 && saw_soft_6);

  // 撤权 → 双双失能：P0 失能帧 tx_slot 各归其位（回告重入队按此定位表项）。
  // vaxor 失能帧走 encode_control → control CAN-ID（0x502+4n），与软停的
  // 命令 CAN-ID（0x501+4n）不同——两侧都要按各自 ID 断言 tx_slot。
  assert(motor_control_set_authorization(&ctx, false, 150));
  n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  bool saw_dis_5 = false;
  bool saw_dis_6 = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].tx_class != MOTOR_PROTOCOL_TX_CLASS_P0) {
      continue;
    }
    if (frames[i].can_id == motor_protocol_vaxor_control_id(6)) {
      assert(frames[i].tx_slot == 1);
      saw_dis_6 = true;
    }
    if (frames[i].can_id == motor_protocol_vaxor_control_id(5)) {
      assert(frames[i].tx_slot == 0);
      saw_dis_5 = true;
    }
  }
  assert(saw_dis_5 && saw_dis_6);
}

// 重编码路径：软停编码首拍失败挂起 → service 重编码补发，重编码帧同样
// 必须携带正确 tx_slot（service_p0_retries 曾恒 0）。两台 mock 电机（node 2/3
// = 表项 0/1），断言主体是表项 1。
static bool g_soft_stop_fail_countdown = false;

static bool mock_encode_soft_stop_fail_once(const motor_protocol_model_profile_t *p,
    uint16_t node, uint8_t bus,
    motor_protocol_tx_frame_t *out) {
  if (g_soft_stop_fail_countdown) {
    g_soft_stop_fail_countdown = false;
    (void)p; (void)node; (void)bus; (void)out;
    return false;
  }
  memset(out, 0, sizeof(*out));
  out->bus_index = bus;
  out->tx_class = MOTOR_PROTOCOL_TX_CLASS_P1; // 内核会覆写为 P0
  out->can_id = 0x620U + node;
  out->size = 1U;
  return true;
}

static void test_p0_tx_slot_on_retry_reencode() {
  motor_control_context_t ctx;
  motor_protocol_adapter_t adapter = g_mock_adapter;
  adapter.encode_soft_stop = mock_encode_soft_stop_fail_once;
  motor_protocol_model_profile_t profile = g_mock_profile;
  profile.protocol = &adapter;
  const motor_protocol_adapter_t *adapters[1] = {&adapter};
  motor_control_init(&ctx, adapters, 1);

  // 两台 mock 电机：node 2 → 表项 0，node 3 → 表项 1（断言主体）。
  for (uint16_t node = 2; node <= 3; ++node) {
    motor_protocol_raw_frame_t f = {};
    f.bus_index = 0;
    f.can_id = 0x600U + node;
    f.dlc = 4U;
    f.rx_tick_ms = 100;
    f.data[0] = 1U;
    motor_control_on_raw_frame(&ctx, &f);
    assert(motor_control_bind_profile_ptr(&ctx, node, &profile, 100));
    enable_test_motor(&ctx, node, 100);
  }
  motor_control_set_agent_connected(&ctx, true, 100);
  assert(motor_control_set_authorization(&ctx, true, 100));
  motor_control_command_snapshot_t s = make_snapshot(1, 110);
  snapshot_add(&s, 2, 0.1f, 0.0f, 0.0f);
  snapshot_add(&s, 3, 0.2f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 115));
  motor_control_service(&ctx, 120);
  assert(entry_of(&ctx, 2)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  assert(entry_of(&ctx, 3)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // 首拍失败：空快照软停，node 2 编码失败挂起，node 3 编码成功出帧。
  g_soft_stop_fail_countdown = true;
  motor_control_command_snapshot_t empty = make_snapshot(2, 130);
  assert(motor_control_apply_command_snapshot(&ctx, &empty, 135));
  assert(entry_of(&ctx, 2)->p0_pending);
  motor_control_service(&ctx, 140); // 重编码 node 2 的挂起软停帧
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  bool saw_reencode_2 = false;
  bool saw_first_3 = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].tx_class != MOTOR_PROTOCOL_TX_CLASS_P0) {
      continue;
    }
    if (frames[i].can_id == 0x620U + 3U) {
      assert(frames[i].tx_slot == 1); // 首拍成功帧：表项 1（pre-fix 恒 0）
      saw_first_3 = true;
    }
    if (frames[i].can_id == 0x620U + 2U) {
      assert(frames[i].tx_slot == 0); // 重编码补发帧：表项 0
      saw_reencode_2 = true;
    }
  }
  assert(saw_first_3 && saw_reencode_2);
  assert(!entry_of(&ctx, 2)->p0_pending);
}

// 过期 P0 挂起帧必须在使能帧成功出队时作废：撤权期间队列满留下的挂起
// 失能重试帧，不得在重新使能后被 service 补发（否则刚使能的电机被旧
// 失能帧再次打回）。CERB 有 100ms 使能整定窗——使能与首帧 MIT 之间隔
// 多个 service 节拍，正是旧失能帧复发的窗口；无整定门协议使能与 MIT 同
// 边界出队，由 MIT 成功路径作废，不经过本窗口。填队列用回告重入队假帧；
// 溢出那次转挂起的类别随后会被撤权路径以 DISABLE 覆盖，不影响断言。
static void test_stale_pending_disable_cleared_by_enable() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];

  // 使能 → 整定窗 → ACTIVE（与 test_cerb_enable_settle_gate 同节奏）。
  motor_control_command_snapshot_t s = make_snapshot(1, 120);
  snapshot_add(&s, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130));
  motor_control_service(&ctx, 140);
  motor_control_command_snapshot_t s2 = make_snapshot(2, 150);
  snapshot_add(&s2, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 160));
  motor_protocol_raw_frame_t hb1 = cerb_feedback(7, 158);
  motor_control_on_raw_frame(&ctx, &hb1);
  motor_control_service(&ctx, 170);
  motor_control_command_snapshot_t s3 = make_snapshot(3, 180);
  snapshot_add(&s3, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s3, 185));
  motor_protocol_raw_frame_t hb2 = cerb_feedback(7, 188);
  motor_control_on_raw_frame(&ctx, &hb2);
  motor_control_service(&ctx, 190);
  motor_control_command_snapshot_t s4 = make_snapshot(4, 220);
  snapshot_add(&s4, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s4, 225));
  motor_protocol_raw_frame_t hb3 = cerb_feedback(7, 228);
  motor_control_on_raw_frame(&ctx, &hb3);
  motor_control_service(&ctx, 235); // 整定 105ms ≥ 100ms → 到期
  motor_control_command_snapshot_t s5 = make_snapshot(5, 245);
  snapshot_add(&s5, 7, 0.1f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s5, 250));
  motor_protocol_raw_frame_t hb4 = cerb_feedback(7, 252);
  motor_control_on_raw_frame(&ctx, &hb4);
  motor_control_service(&ctx, 260);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // P0 待发队列填满（回告重入队假帧；容量 MAX_TX_PENDING → MAX+1 次
  // 调用才溢出，最后一次失败返回 false）。
  bool last_requeue = true;
  for (uint32_t k = 0; k <= MOTOR_CONTROL_MAX_TX_PENDING; ++k) {
    motor_protocol_tx_frame_t fill = {};
    fill.tx_class = MOTOR_PROTOCOL_TX_CLASS_P0;
    fill.tx_slot = 1; // unrelated axis; this motor's barrier must not clear it
    fill.can_id = 0x700U;
    fill.size = 1U;
    last_requeue = motor_control_push_tx(&ctx, &fill);
  }
  assert(!last_requeue);

  // 撤权：失能帧推送失败（队列全 P0 无可驱逐）→ 转挂起重试。
  assert(motor_control_set_authorization(&ctx, false, 270));
  assert(entry_of(&ctx, 7)->p0_pending);
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);

  // 重新授权 + 新完整快照 → 使能帧出队（整定窗开启）→ 过期挂起必须
  // 同时作废；否则 service 在整定窗内把旧失能帧补发出门。
  motor_protocol_raw_frame_t hb5 = cerb_feedback(7, 278);
  motor_control_on_raw_frame(&ctx, &hb5);
  assert(motor_control_set_authorization(&ctx, true, 280));
  enable_test_motor(&ctx, 7, 281U);
  motor_control_command_snapshot_t s6 = make_snapshot(6, 285);
  snapshot_add(&s6, 7, 0.15f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s6, 290));
  assert(!entry_of(&ctx, 7)->p0_pending); // 修复点：使能成功即作废
  (void)flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING); // 取走使能帧
  motor_control_service(&ctx, 300);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) == 0);
  assert(!entry_of(&ctx, 7)->p0_pending);
}

// 状态副本按 motor_id 升序输出（注册表顺序 = 发现序，会随上线顺序漂移）。
// 注册顺序故意乱序（5、3、7），断言 motion/status 副本均升序；capacity
// 截断保留最小 id 前缀；缺席电机（未发现）不产生条目。
static void test_state_copies_sorted_by_motor_id() {
  motor_control_context_t ctx;
  const motor_protocol_adapter_t *adapters[1] = {&g_mock_adapter};
  motor_control_init(&ctx, adapters, 1);
  motor_protocol_model_profile_t profile = g_mock_profile;
  const uint16_t nodes[3] = {5U, 3U, 7U};
  for (size_t k = 0; k < 3; ++k) {
    motor_protocol_raw_frame_t f = {};
    f.bus_index = 0;
    f.can_id = 0x600U + nodes[k];
    f.dlc = 4U;
    f.rx_tick_ms = 100;
    f.data[0] = 1U;
    motor_control_on_raw_frame(&ctx, &f);
    assert(motor_control_bind_profile_ptr(&ctx, nodes[k], &profile, 100));
    enable_test_motor(&ctx, nodes[k], 100);
  }
  motor_control_motion_state_t states[8];
  size_t n = motor_control_copy_motion_states(&ctx, states, 8, 120);
  assert(n == 3);
  assert(states[0].motor_id == 3U && states[1].motor_id == 5U &&
      states[2].motor_id == 7U);
  motor_control_status_t statuses[8];
  size_t m = motor_control_copy_statuses(&ctx, statuses, 8, 120);
  assert(m == 3);
  assert(statuses[0].motor_id == 3U && statuses[1].motor_id == 5U &&
      statuses[2].motor_id == 7U);
  n = motor_control_copy_motion_states(&ctx, states, 2, 120);
  assert(n == 2 && states[0].motor_id == 3U && states[1].motor_id == 5U);
}


static void run_all_tests() {
  test_init_starts_unauthorized_and_empty();
  test_frame_creates_discovered_then_bind_readies();
  test_registry_capacity_48_rejects_overflow();
  test_duplicate_motor_id_across_buses_conflicts();
  test_offline_motor_migrates_to_new_bus_and_reidentifies();
  test_identity_conflict_same_bus_different_protocol();
  test_enter_active_requires_auth_profile_snapshot();
  test_p0_requeue_after_downstream_failure();
  test_identity_read_binds_and_unknown_stays_unbound();
  test_identity_string_match_is_exact();
  test_identity_read_failure_retries_then_unbinds();
  test_reconnect_reidentifies_device();
  test_identity_read_abort_is_not_a_verdict();
  test_sdo_response_alone_creates_no_entry();
  test_identity_read_ignores_heartbeat_frames();
  test_identity_read_expedited_and_wrong_index();
  test_snapshot_with_unknown_motor_rejected();
  test_snapshot_absence_soft_stops_motor();
  test_30ms_stale_snapshot_soft_stops();
  test_100ms_stale_disables_and_clears_authorization();
  test_agent_disconnect_immediate_disable();
  test_recovery_requires_fresh_snapshot_not_old_targets();
  test_snapshot_validation();
  test_vaxor_offline_and_reconnect();
  test_cerb_offline_by_heartbeat_loss();
  test_cerb_enable_settle_gate();
  test_vaxor_no_settle();
  test_gains_clamped_to_profile();
  test_vaxor_software_limits_clamp_before_pack();
  test_vaxor_mode_transaction_gates_motion();
  test_cerb_set_mode_mit_immediate_ok();
  test_vendor_fault_latches_and_recovers();
  test_mock_transaction_advance_retry_busy_timeout();
  test_probe_discovery_cerb_only();
  test_event_ring_drains_and_counts_drops();
  test_collect_tx_capacity_and_remainder();
  test_motion_state_age_and_nan();
  test_unknown_frame_counted();
  test_status_copy_fields();
  test_bind_profile_rejection();
  test_settle_window_absence_soft_stops();
  test_p0_preempts_full_buffer();
  test_stale_snapshot_gates();
  test_conflict_survives_offline_reconnect();
  test_same_bus_same_protocol_duplicate_is_undetectable();
  test_conflict_latch_freezes_motion_and_disables();
  test_conflict_event_pushed_once();
  test_identifying_state_observed();
  test_event_carries_tick();
  test_tx_drop_counted();
  test_set_mode_gating_on_unidentified();
  test_policy_enable_disables_and_arms();
  test_fault_recovery_requires_reauth();
  test_global_reauth_skips_frozen_lifecycles();
  test_fault_recovery_no_motion_without_explicit_enable();
  test_revoke_aborts_tx_with_unconfirmed();
  test_offline_aborts_tx_with_unconfirmed();
  test_soft_stop_encode_failure_pends_retry();
  test_tx_slot_maps_entry_index();
  test_p0_tx_slot_on_soft_stop_and_disable();
  test_p0_tx_slot_on_retry_reencode();
  test_stale_pending_disable_cleared_by_enable();
  test_state_copies_sorted_by_motor_id();
  test_identity_diag_formats_bound_unknown_and_timeout();
}


// CERB 设备参数回读（REFRESH_PARAMS）：6 个加速 upload（:01/:02/0x6080/
// 0x2538/0x2650:00/0x2541）全通后设备影子更新，param 视图反映换算后的关节侧值。
static void test_cerb_refresh_params_transaction() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  while (motor_control_collect_tx(&ctx, nullptr, 0) > 0) {}

  // 绑定后默认影子：±3.14（0x2542 线协议满量程）、额定 π rad/s、峰值 45 N·m。
  const motor_control_param_view_t *d0 = view_of(&ctx, 7);
  assert(d0 != nullptr && d0->device_side_limits);
  assert(d0->limits_valid);
  assert(fabs(d0->pos_min_rad + 3.14f) < 1e-4);
  assert(fabs(d0->pos_max_rad - 3.14f) < 1e-4);
  assert(fabs(d0->velocity_limit_rad_s - MOTOR_PROTOCOL_PI) < 1e-4);
  assert(fabs(d0->torque_limit_nm - 45.0) < 1e-4);
  assert(d0->bound);
  // 未显式设置增益：视图回退 Profile 默认（cerb_r58_101：30/1）。
  assert(fabs(d0->kp - 30.0) < 1e-4 && fabs(d0->kd - 1.0) < 1e-4);

  // 读契约：设备侧型号必须先走完该台自己的归一（0a）才允许回读（内核
  // device_refresh_allowed）。用一份带方向基线的记录把归一走完；刻意用
  // step_boot_norm_write（不补收尾那一拍）好让下面的**手动**回读抢在自动回读
  // 之前发起——本用例测的正是手动回读这条路径。
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 104);
  const uint32_t norm_end = step_boot_norm_write(&ctx, 7, 0x2650U, 0U, 105U);
  (void)step_boot_norm_write(&ctx, 7, 0x2541U, 0U, norm_end + 1U);
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DONE);

  motor_protocol_config_request_t req = {};
  req.request_id = 41U;
  req.motor_id = 7;
  req.kind = MOTOR_PROTOCOL_CONFIG_REFRESH_PARAMS;
  assert(motor_control_submit_config(&ctx, &req, 115));

  auto sdo_read = [](uint8_t sub, uint16_t index, uint32_t value, uint32_t tick) {
        uint8_t payload[8] = {0x43U, (uint8_t)(index & 0xFFU),
                              (uint8_t)(index >> 8), sub,
                              (uint8_t)(value & 0xFFU),
                              (uint8_t)((value >> 8U) & 0xFFU),
                              (uint8_t)((value >> 16U) & 0xFFU),
                              (uint8_t)((value >> 24U) & 0xFFU)};
        motor_protocol_raw_frame_t f = raw_frame(0, 0x587U, 8, payload, tick);
        f.is_fd = false;
        return f;
      };
  uint32_t t = 120;
  // 阶段 0：读 :01 = 16384 cnt(+90°) → π/2
  motor_control_service(&ctx, t);
  motor_protocol_raw_frame_t r = sdo_read(1U, 0x607DU, 16384U, t + 1);
  motor_control_on_raw_frame(&ctx, &r);
  t += 10;
  // 阶段 1：读 :02 = 32768 cnt(+180°) → π
  motor_control_service(&ctx, t);
  r = sdo_read(2U, 0x607DU, 32768U, t + 1);
  motor_control_on_raw_frame(&ctx, &r);
  t += 10;
  // 阶段 2：读 0x6080 = 600 RPM → 20π/101 rad/s
  motor_control_service(&ctx, t);
  r = sdo_read(0U, 0x6080U, 600U, t + 1);
  motor_control_on_raw_frame(&ctx, &r);
  t += 10;
  // 阶段 3：读 0x2538 = 1000 mA → 1 A × (45/10.8) = 4.1667 N·m（限值系数）
  motor_control_service(&ctx, t);
  r = sdo_read(0U, 0x2538U, 1000U, t + 1);
  motor_control_on_raw_frame(&ctx, &r);
  t += 10;
  // 阶段 4/5：v3 只读安全槽（0x2650:00 保护开关、0x2541 方向），原值透传。
  motor_control_service(&ctx, t);
  r = sdo_read(0U, 0x2650U, 0U, t + 1); // 子索引 0x00（真机实测）
  motor_control_on_raw_frame(&ctx, &r);
  t += 10;
  motor_control_service(&ctx, t);
  r = sdo_read(0U, 0x2541U, 0U, t + 1);
  motor_control_on_raw_frame(&ctx, &r);
  t += 10; motor_control_service(&ctx, t);
  r = sdo_read(0, 0x2546, 300, t + 1); motor_control_on_raw_frame(&ctx, &r);
  t += 10; motor_control_service(&ctx, t);
  r = sdo_read(0, 0x2530, 7, t + 1); motor_control_on_raw_frame(&ctx, &r);
  t += 10; motor_control_service(&ctx, t);
  r = sdo_read(0, 0x2544, 2500, t + 1); motor_control_on_raw_frame(&ctx, &r);
  t += 10; motor_control_service(&ctx, t);
  r = sdo_read(0, 0x2545, 500, t + 1); motor_control_on_raw_frame(&ctx, &r);
  t += 10; motor_control_service(&ctx, t);
  r = sdo_read(0, 0x2542, 314, t + 1); motor_control_on_raw_frame(&ctx, &r);
  t += 10; motor_control_service(&ctx, t);
  r = sdo_read(0, 0x2543, 314, t + 1); motor_control_on_raw_frame(&ctx, &r);
  assert(has_result_event(&ctx, 41U, MOTOR_PROTOCOL_CONFIG_OK));
  const motor_control_param_view_t *v = view_of(&ctx, 7);
  assert(v->limits_valid);
  assert(fabs(v->pos_min_rad - MOTOR_PROTOCOL_PI / 2.0) < 1e-4);
  assert(fabs(v->pos_max_rad - MOTOR_PROTOCOL_PI) < 1e-4);
  assert(fabs(v->velocity_limit_rad_s - 2.0 * MOTOR_PROTOCOL_PI * 10.0 / 101.0) < 1e-4);
  assert(fabs(v->torque_limit_nm - 45.0 / 10.8) < 1e-4);
}

// Vaxor 无设备参数可读：REFRESH 立即回 UNSUPPORTED，不发任何帧。
static void test_vaxor_refresh_params_unsupported() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  while (motor_control_collect_tx(&ctx, nullptr, 0) > 0) {}

  motor_protocol_config_request_t req = {};
  req.request_id = 42U;
  req.motor_id = 5;
  req.kind = MOTOR_PROTOCOL_CONFIG_REFRESH_PARAMS;
  assert(motor_control_submit_config(&ctx, &req, 105));
  assert(has_result_event(&ctx, 42U, MOTOR_PROTOCOL_CONFIG_UNSUPPORTED));
  motor_protocol_tx_frame_t frames[8];
  assert(motor_control_collect_tx(&ctx, frames, 8) == 0U);
}

// CERB 限值写事务成功后，设备影子同步为内核钳制后的实际值。
static void test_refresh_rejected_before_bind() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_protocol_raw_frame_t f = cerb_feedback(7, 100);
  motor_control_on_raw_frame(&ctx, &f); // 建档，未喂身份 → 未绑定
  motor_control_service(&ctx, 110);
  motor_protocol_config_request_t req = {};
  req.request_id = 44U;
  req.motor_id = 7;
  req.kind = MOTOR_PROTOCOL_CONFIG_REFRESH_PARAMS;
  assert(!motor_control_submit_config(&ctx, &req, 120));
  assert(has_result_event(&ctx, 44U, MOTOR_PROTOCOL_CONFIG_INVALID));
}


// boot 存储参数套用：CERB 只填设备影子不发 SDO；Vaxor 落本地软限位；
// 未绑定电机保留待套用位，绑定后的下一次 apply 生效。
static void test_stored_params_apply_after_bind() {
  // CERB：记录填影子（尚未回读设备 → 来源 RECORD），不发 SDO 帧；
  // 增益钳到 Profile 上限。
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
    while (motor_control_collect_tx(&ctx, nullptr, 0) > 0) {}

    motor_control_stored_params_t rec = {};
    rec.motor_id = 7;
    rec.has_kp_kd = true;
    rec.kp = 9999.0f;   // 超 kp_max=500
    rec.kd = 1.5f;
    rec.has_position_limits = true;
    rec.pos_min_rad = -0.7f;
    rec.pos_max_rad = 0.7f;
    rec.has_velocity_limit = true;
    rec.velocity_limit_rad_s = 2.0f;
    rec.has_torque_limit = true;
    rec.torque_limit_nm = 30.0f;
    motor_control_apply_stored_params(&ctx, &rec, 1, 120);

    const motor_control_param_view_t *v = view_of(&ctx, 7);
    assert(fabs(v->kp - 500.0) < 1e-4);
    assert(fabs(v->kd - 1.5) < 1e-4);
    assert(fabs(v->pos_min_rad + 0.7) < 1e-5);
    assert(fabs(v->pos_max_rad - 0.7) < 1e-5);
    assert(fabs(v->velocity_limit_rad_s - 2.0) < 1e-5);
    assert(fabs(v->torque_limit_nm - 30.0) < 1e-5);
    // 重复套用幂等（mask 已清零），且无 SDO 帧。
    motor_control_apply_stored_params(&ctx, &rec, 1, 130);
    motor_protocol_tx_frame_t frames[8];
    assert(motor_control_collect_tx(&ctx, frames, 8) == 0U);
  }
  // Vaxor：落本地软件限位，打包前钳制。
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
    while (motor_control_collect_tx(&ctx, nullptr, 0) > 0) {}

    motor_control_stored_params_t rec = {};
    rec.motor_id = 5;
    rec.has_position_limits = true;
    rec.pos_min_rad = -0.3f;
    rec.pos_max_rad = 0.3f;
    motor_control_apply_stored_params(&ctx, &rec, 1, 120);
    const motor_control_param_view_t *v = view_of(&ctx, 5);
    assert(!v->device_side_limits && v->limits_valid == false);
    assert(fabs(v->pos_min_rad + 0.3) < 1e-5);
    assert(fabs(v->pos_max_rad - 0.3) < 1e-5);
  }
  // 先 apply（未发现/未绑定）→ 发现绑定后再次 apply 才生效。
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    motor_control_stored_params_t rec = {};
    rec.motor_id = 7;
    rec.has_kp_kd = true;
    rec.kp = 12.0f;
    rec.kd = 0.5f;
    motor_control_apply_stored_params(&ctx, &rec, 1, 50); // 无表项：空转
    motor_protocol_raw_frame_t f = cerb_feedback(7, 100);
    motor_control_on_raw_frame(&ctx, &f);
    motor_control_apply_stored_params(&ctx, &rec, 1, 105); // 已发现未绑定：保留
    assert(std::isnan(view_of(&ctx, 7)->kp));
    feed_identity(&ctx, 7, "R58LITE_V2", 106);
    while (motor_control_collect_tx(&ctx, nullptr, 0) > 0) {}
    motor_control_apply_stored_params(&ctx, &rec, 1, 140); // 绑定后生效
    assert(fabs(view_of(&ctx, 7)->kp - 12.0) < 1e-4);
    assert(fabs(view_of(&ctx, 7)->kd - 0.5) < 1e-4);
  }
}


// 回归：boot 存储参数只在绑定后套用一次；之后的设备回读/写核验影子
// （REFRESH/SDO 写）不得被 20ms 边界的重复 apply 覆盖。
static void test_stored_apply_does_not_override_refreshed_shadow() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  // 用 bound 版（不做设备参数回读）：本用例先验证"记录是未回读时的回落值"，
  // 再验证"回读之后记录不得覆盖设备影子"。
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  while (motor_control_collect_tx(&ctx, nullptr, 0) > 0) {}

  motor_control_stored_params_t rec = {};
  rec.motor_id = 7;
  rec.has_velocity_limit = true;
  rec.velocity_limit_rad_s = 1.5f;
  rec.has_torque_limit = true;
  rec.torque_limit_nm = 20.0f;
  // 安全槽（保护 0 / 方向 0）也给全：归一（0a）要按记录写方向，缺槽就跳过方向
  // 步、归一收不了尾；本用例要的是"归一走完之后手动回读照旧受理"。
  rec.device_raw_present =
      (uint8_t)((1U << MOTOR_PROTOCOL_PARAM_SLOT_SAFETY) |
      (1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION));
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  // 尚未回读设备：影子取记录（来源 = RECORD），页面显示的就是记录值。
  assert(fabs(view_of(&ctx, 7)->velocity_limit_rad_s - 1.5) < 1e-4);
  assert(fabs(view_of(&ctx, 7)->torque_limit_nm - 20.0) < 1e-4);
  assert(view_of(&ctx, 7)->limits_source == MOTOR_CONTROL_LIMITS_SOURCE_RECORD);

  // 读契约：设备侧型号必须先把该台归一（0a）走完才允许回读（内核
  // device_refresh_allowed）。两步刻意不补收尾那一拍，好让下面的**手动**回读
  // 抢在自动回读之前发起（本用例测的就是手动回读这条路径）。
  const uint32_t norm_end = step_boot_norm_write(&ctx, 7, 0x2650U, 0U, 115U);
  (void)step_boot_norm_write(&ctx, 7, 0x2541U, 0U, norm_end + 1U);
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DONE);

  // 设备回读事务更新影子（模拟内核 refresh 成功路径：直接走一遍完整事务）。
  motor_protocol_config_request_t req = {};
  req.request_id = 51U;
  req.motor_id = 7;
  req.kind = MOTOR_PROTOCOL_CONFIG_REFRESH_PARAMS;
  assert(motor_control_submit_config(&ctx, &req, 140));
  auto sdo = [](uint8_t sub, uint16_t index, uint32_t value, uint32_t tick) {
        uint8_t p[8] = {0x43, (uint8_t)(index & 0xFFU), (uint8_t)(index >> 8), sub,
                        (uint8_t)(value & 0xFFU), (uint8_t)((value >> 8) & 0xFFU),
                        (uint8_t)((value >> 16) & 0xFFU), (uint8_t)((value >> 24) & 0xFFU)};
        motor_protocol_raw_frame_t f = raw_frame(0, 0x587U, 8, p, tick);
        f.is_fd = false;
        return f;
      };
  uint32_t t = 145;
  motor_control_service(&ctx, t);
  motor_protocol_raw_frame_t f1 = sdo(1, 0x607D, 32768, t + 1);
  motor_control_on_raw_frame(&ctx, &f1);
  t += 10; motor_control_service(&ctx, t);
  motor_protocol_raw_frame_t f2 = sdo(2, 0x607D, 32768, t + 1);
  motor_control_on_raw_frame(&ctx, &f2);
  t += 10; motor_control_service(&ctx, t);
  motor_protocol_raw_frame_t f3 = sdo(0, 0x6080, 600, t + 1);
  motor_control_on_raw_frame(&ctx, &f3);
  t += 10; motor_control_service(&ctx, t);
  motor_protocol_raw_frame_t f4 = sdo(0, 0x2538, 1000, t + 1);
  motor_control_on_raw_frame(&ctx, &f4);
  // v3：REFRESH 还有两个只读安全槽位（保护开关/方向），位图到齐才收尾。
  t += 10; motor_control_service(&ctx, t);
  motor_protocol_raw_frame_t f5 = sdo(0, 0x2650, 0, t + 1); // 子索引 0x00（真机实测）
  motor_control_on_raw_frame(&ctx, &f5);
  t += 10; motor_control_service(&ctx, t);
  motor_protocol_raw_frame_t f6 = sdo(0, 0x2541, 0, t + 1);
  motor_control_on_raw_frame(&ctx, &f6);
  t += 10; motor_control_service(&ctx, t);
  auto f7 = sdo(0, 0x2546, 300, t + 1); motor_control_on_raw_frame(&ctx, &f7);
  t += 10; motor_control_service(&ctx, t);
  auto f8 = sdo(0, 0x2530, 7, t + 1); motor_control_on_raw_frame(&ctx, &f8);
  t += 10; motor_control_service(&ctx, t);
  auto f9 = sdo(0, 0x2544, 2500, t + 1); motor_control_on_raw_frame(&ctx, &f9);
  t += 10; motor_control_service(&ctx, t);
  auto f10 = sdo(0, 0x2545, 500, t + 1); motor_control_on_raw_frame(&ctx, &f10);
  t += 10; motor_control_service(&ctx, t);
  auto f11 = sdo(0, 0x2542, 314, t + 1); motor_control_on_raw_frame(&ctx, &f11);
  t += 10; motor_control_service(&ctx, t);
  auto f12 = sdo(0, 0x2543, 314, t + 1); motor_control_on_raw_frame(&ctx, &f12);
  assert(has_result_event(&ctx, 51U, MOTOR_PROTOCOL_CONFIG_OK));

  // 回读之后：来源转为设备，记录不得再覆盖影子（设备为准）。
  assert(view_of(&ctx, 7)->limits_source == MOTOR_CONTROL_LIMITS_SOURCE_DEVICE);
  motor_control_apply_stored_params(&ctx, &rec, 1, t + 20);
  motor_control_apply_stored_params(&ctx, &rec, 1, t + 40);
  const motor_control_param_view_t *v = view_of(&ctx, 7);
  assert(fabs(v->velocity_limit_rad_s - 2.0 * MOTOR_PROTOCOL_PI * 10.0 / 101.0) < 1e-4);
  assert(fabs(v->torque_limit_nm - 45.0 / 10.8) < 1e-3);
}


// 上电先归一、再自动回读，一致时报告 OK。
static void test_device_param_boot_verify_ok() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_PENDING);
  assert(entry_of(&ctx, 7)->boot_record_offered);

  // 上电归一（0a）：保护恒写"生效"(0) → 方向写记录值(0)。零增益回读之前必须
  // 先把设备里易失的两个安全对象写回定态，否则比对读的是上电初值。
  uint32_t t = step_boot_norm_write(&ctx, 7, 0x2650U, 0U, 120U);
  t = step_boot_norm_write(&ctx, 7, 0x2541U, 0U, t + 1U);

  // 归一收尾后的下一拍即发起自动回读：第一个 SDO 请求是 0x607D:01 的上传
  // （0x600+node，P2）。
  motor_control_service(&ctx, t + 1U);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U);
  assert(frames[0].can_id == 0x600U + 7U);
  assert(frames[0].tx_class == MOTOR_PROTOCOL_TX_CLASS_P2);
  assert(frames[0].data[0] == 0x40U && frames[0].data[1] == 0x7DU); // 读 0x607D

  t = feed_device_params(&ctx, 7, kR58Raw, t + 2U, false);
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
  assert(entry_of(&ctx, 7)->dev_raw_present == MOTOR_CONTROL_DEV_RAW_ALL);
  assert(entry_of(&ctx, 7)->dev_raw[3] == kR58PeakMa);
  assert(entry_of(&ctx, 7)->limits_source == MOTOR_CONTROL_LIMITS_SOURCE_DEVICE);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_DEV_INIT, 7));

  const motor_control_param_view_t *v = view_of(&ctx, 7);
  assert(v->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
  assert(v->limits_source == MOTOR_CONTROL_LIMITS_SOURCE_DEVICE);
  assert(v->dev_raw_present == MOTOR_CONTROL_DEV_RAW_ALL);
  assert(v->dev_raw[3] == kR58PeakMa);
  assert(fabs(v->torque_limit_nm - 45.0) < 0.1);

  // 自动回读每会话只发一次：再 service 不再产生 SDO 请求。
  motor_control_service(&ctx, t + 10U);
  assert(flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) == 0U);
}

// 归一的顺序是契约：保护/方向写事务必须先于六槽回读发生。
static void test_boot_normalize_runs_before_refresh() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);

  // 逐拍看请求帧：前两条 SDO 写必须是 0x2650:00（保护）与 0x2541:00（方向），
  // 之后才允许出现 0x607D 的读。每步都要喂应答才推进得下去——总线一问一答，
  // 上一条写在飞时内核不会发起下一条。
  const uint32_t t0 = step_boot_norm_write(&ctx, 7, 0x2650U, 0U, 120U);
  // 归一未完成期间，回读不得发起：此时表项仍停在 0a。
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_PENDING);
  assert(!entry_of(&ctx, 7)->dev_read_done);
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DIRECTION);
  const uint32_t t1 = step_boot_norm_write(&ctx, 7, 0x2541U, 0U, t0 + 1U);
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DONE);

  // 两步都核验成功 → 归一收尾；下一拍才轮到回读，第一个请求是 0x607D:01。
  motor_control_service(&ctx, t1 + 1U);
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  const size_t n = motor_control_collect_tx(&ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U);
  assert(drain[0].data[0] == 0x40U && drain[0].data[1] == 0x7DU);
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_PENDING);
  assert(!entry_of(&ctx, 7)->dev_read_done);
}

// 归一失败用尽重试后报告 UNVERIFIED，不自动回读；结论不限制使能或运动。
static void test_boot_normalize_failure_state_before_refresh() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);

  // 只喂心跳、一个 SDO 应答都不给：归一写超时重试用尽（3 次尝试，每次
  // 3×30ms 超时 + 500ms 退避）。
  uint32_t t = run_heartbeat_only(&ctx, 7, 120U, 3000U);
  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_UNVERIFIED);
  assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  // UNVERIFIED 仅报告，不限制运动。
  assert(motor_control_dev_params_allow_motion(e));
  // 未发起回读，六槽均未核对。
  assert(e->dev_read_attempts == 0U);
  uint16_t state = 0U;
  uint32_t mask = 0U;
  assert(take_dev_init_event(&ctx, 7, &state, &mask));
  assert(state == MOTOR_CONTROL_DEV_INIT_UNVERIFIED);
  assert(mask == (uint32_t)MOTOR_CONTROL_DEV_RAW_ALL); // 六槽全未核对

  // 归一失败已定论后允许手动回读；clear_fault(DEV_PARAM) 共用此路径。
  assert(entry_of(&ctx, 7)->boot_norm_stage != MOTOR_CONTROL_BOOT_NORM_DONE);
  motor_protocol_config_request_t refresh = {};
  refresh.request_id = 60U;
  refresh.motor_id = 7;
  refresh.kind = MOTOR_PROTOCOL_CONFIG_REFRESH_PARAMS;
  assert(motor_control_submit_config(&ctx, &refresh, t + 10U));
  (void)feed_device_params(&ctx, 7, kR58Raw, t + 11U, false);
  assert(has_result_event(&ctx, 60U, MOTOR_PROTOCOL_CONFIG_OK));
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);

  // 结论转好后 0a 的不变量复检自动补做归一（stage 一直停在 PROTECT）。
  (void)feed_boot_normalize(&ctx, 7, t + 60U);
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DONE);
}

// 人工写与归一共用 kind，以 boot_norm_request_id 区分；人工写不得推进归一步。
static void test_boot_normalize_not_advanced_by_manual_write() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_PROTECT);

  motor_protocol_config_request_t off = {};
  off.request_id = 40U; off.motor_id = 7;
  off.kind = MOTOR_PROTOCOL_CONFIG_SET_SAFETY_PROTECT;
  off.safety_protect_raw = 1U;
  assert(!motor_control_submit_config(&ctx, &off, 120));
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_PROTECT);
  (void)feed_device_params(&ctx, 7, kR58Raw, 125U, false);
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DONE);
  assert(entry_of(&ctx, 7)->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY] == 0U);

}

// 归一完成前拒绝人工回读，避免比较上电初值；已有定论后仍允许重读。
// system.refresh 与 clear_fault 共用提交入口。
static void test_manual_refresh_rejected_during_normalize_window() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  // 窗口形状：记录已落袋、归一还没发起（没有事务在飞、也没有失败退避）。
  assert(entry_of(&ctx, 7)->boot_record_offered);
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_PROTECT);
  assert(!entry_of(&ctx, 7)->dev_read_done);
  assert(!entry_of(&ctx, 7)->tx_active);

  motor_protocol_config_request_t refresh = {};
  refresh.request_id = 50U;
  refresh.motor_id = 7;
  refresh.kind = MOTOR_PROTOCOL_CONFIG_REFRESH_PARAMS;
  assert(!motor_control_submit_config(&ctx, &refresh, 111));
  assert(has_result_event(&ctx, 50U, MOTOR_PROTOCOL_CONFIG_BUSY));
  assert(!entry_of(&ctx, 7)->tx_active); // 被拒即不起事务

  // 归一照常完成，随后回读报告 OK。
  (void)feed_boot_normalize(&ctx, 7, 120U);
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DONE);
  (void)feed_device_params(&ctx, 7, kR58Raw, 130U, false);
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);

  // 定论之后的人工回读照旧受理——拒绝不是靠"永远不许读"换来的。
  motor_protocol_config_request_t again = refresh;
  again.request_id = 51U;
  assert(motor_control_submit_config(&ctx, &again, 200));
  (void)feed_device_params(&ctx, 7, kR58Raw, 201U, false);
  assert(has_result_event(&ctx, 51U, MOTOR_PROTOCOL_CONFIG_OK));
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
}

// 记录无方向槽（v2 迁移上来的旧 blob / 新烧板）：归一**跳过**方向步、不写
// 0x2541，回读照跑，比对判基线缺失。
static void test_boot_normalize_skips_direction_without_record() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU, false);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);

  // 保护写 + 读回核验；随后**直接**是六槽回读，中间不许出现 0x2541 写。
  const uint32_t t = step_boot_norm_write(&ctx, 7, 0x2650U, 0U, 120U);
  motor_control_service(&ctx, t + 1U);
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  const size_t n = motor_control_collect_tx(&ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U); // 只有回读首帧，没有方向写
  for (size_t i = 0U; i < n; ++i) {
    assert(!(drain[i].size == 8U && drain[i].data[0] == 0x23U &&
        drain[i].data[1] == 0x41U && drain[i].data[2] == 0x25U));
  }
  assert(drain[0].data[0] == 0x40U && drain[0].data[1] == 0x7DU);
  // 跳过后归一即完成，回读照跑。
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DONE);
  (void)feed_device_params(&ctx, 7, kR58Raw, t + 2U, false);
  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  uint16_t state = 0U;
  uint32_t mask = 0U;
  assert(take_dev_init_event(&ctx, 7, &state, &mask));
  assert(state == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  assert(mask == (1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION)); // 只有方向
}

// 无 W25 记录时报告 NO_RECORD，不限制运动。
static void test_dev_init_no_record_reports_without_gate() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);

  // 无记录也须以非 NULL 指针、count=0 告知；NULL 不会置 boot_record_offered。
  motor_control_stored_params_t empty = {};
  motor_control_apply_stored_params(&ctx, &empty, 0U, 110);
  assert(entry_of(&ctx, 7)->boot_record_offered);
  assert(!entry_of(&ctx, 7)->record_established);
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_PENDING);

  (void)feed_device_params(&ctx, 7, kR58Raw, 120U, false);

  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_NO_RECORD);
  assert(motor_control_dev_params_allow_motion(e));
  assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(e->unified_fault_code == MOTOR_CONTROL_FAULT_NONE);

  // 事件带的是本态本身（detail=0：没有"哪一项对不上"可报，整台没基线）。
  uint16_t state = 0U;
  uint32_t mask = 0xFFFFFFFFU;
  assert(take_dev_init_event(&ctx, 7, &state, &mask));
  assert(state == MOTOR_CONTROL_DEV_INIT_NO_RECORD);
  assert(mask == 0U);

  // 参数视图也带本态（页面据此把固件列整行显示「无记录」）。
  assert(view_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_NO_RECORD);

  // NO_RECORD 不拒绝使能，也不置 DEV_PARAM 故障。
  motor_protocol_config_request_t en = {};
  en.request_id = 90U;
  en.motor_id = 7;
  en.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  en.enable = true;
  assert(motor_control_submit_config(&ctx, &en, 200));
  assert(has_result_event(&ctx, 90U, MOTOR_PROTOCOL_CONFIG_OK));
  assert(e->policy_enable && e->motion_authorized);
  assert(e->last_failure_reason != MOTOR_CONTROL_FAULT_DEV_PARAM);
}

// 人工写建立记录后重新比对，补齐方向基线后报告 OK。
static void test_dev_init_flags_safety_mismatch_at_runtime() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_OK);

  // 运行中复查要走**手动回读**：自动回读每会话只发一次（dev_read_done），
  // 上电那一次已经用掉了。
  motor_protocol_config_request_t refresh = {};
  refresh.request_id = 96U;
  refresh.motor_id = 7;
  refresh.kind = MOTOR_PROTOCOL_CONFIG_REFRESH_PARAMS;
  assert(motor_control_submit_config(&ctx, &refresh, 140));

  uint32_t bad[MOTOR_PROTOCOL_PARAM_SLOT_COUNT];
  memcpy(bad, kR58Raw, sizeof(bad));
  bad[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY] = 1U; // 外部工具把保护关了
  (void)feed_device_params(&ctx, 7, bad, 141U, false);

  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  // 不一致只报告，不修改 policy_enable 或生命周期。
  assert(e->policy_enable);
  assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  uint16_t state = 0U;
  uint32_t mask = 0U;
  assert(take_dev_init_event(&ctx, 7, &state, &mask));
  assert(state == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  assert(mask == (1U << MOTOR_PROTOCOL_PARAM_SLOT_SAFETY));
}

// 峰值电流 13300mA 与记录 10800mA 不符：报告 MISMATCH，影子取设备值；不限制使能。
static void test_device_param_mismatch_reports_without_gate() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  const uint32_t device_raw[MOTOR_PROTOCOL_PARAM_SLOT_COUNT] = {
    0xFFFF8000U, 32768U, 3030U, 13300U, 0U, 0U, 300U, 7U, 2500U, 500U, 314U, 314U};
  (void)feed_device_params(&ctx, 7, device_raw, 120, false);

  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  assert(e->dev_raw[3] == 13300U);
  assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(e->unified_fault_code == MOTOR_CONTROL_FAULT_NONE);
  assert(e->policy_enable); // 测试已显式使能，未被 MISMATCH 冻结
  // 峰值电流槽不一致，事件位图应为 1<<3。
  uint16_t state = 0U;
  uint32_t detail = 0U;
  assert(take_dev_init_event(&ctx, 7, &state, &detail));
  assert(state == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  assert(detail == (1U << MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX));
  // 影子 = 设备真值（设备为准），不是记录值。
  assert(fabs(e->dev_max_torque_nm - 13.3 * kR58LimitNmPerAmp) < 0.1);

  // MISMATCH 不拒绝使能。
  motor_protocol_config_request_t enable = {};
  enable.request_id = 71U;
  enable.motor_id = 7;
  enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  enable.enable = true;
  motor_control_service(&ctx, 140);
  assert(motor_control_submit_config(&ctx, &enable, 141));
  assert(has_result_event(&ctx, 71U, MOTOR_PROTOCOL_CONFIG_OK));
  assert(entry_of(&ctx, 7)->policy_enable && entry_of(&ctx, 7)->motion_authorized);

  // 生命周期不得因 MISMATCH 落锁（使能整定窗内仍停在 READY_DISABLED）。
  assert(entry_of(&ctx, 7)->lifecycle != MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);
}

// 写事务 = 设备 + 固件记录一起写：写核验通过后记录同步、比对重判。
// （记录**内容**变了才排落盘——本用例写回的是记录里已有的值，故不排。）
static void test_device_param_missing_direction_baseline_reports() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU, false);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  (void)feed_device_params(&ctx, 7, kR58Raw, 120, false);

  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  uint16_t state = 0U;
  uint32_t mask = 0U;
  assert(take_dev_init_event(&ctx, 7, &state, &mask));
  assert(state == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  assert(mask == (1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION)); // 只有方向
  // 门禁已取消：结论只报，不改生命周期。
  assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
}

// 整台无记录时报告 NO_RECORD、detail=0。须显式传空记录，
// 不用会注入方向基线的 complete_device_param_init 助手。
static void test_device_param_no_record_reports_on_direction() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t none = {};
  motor_control_apply_stored_params(&ctx, &none, 0U, 110);
  assert(!any_record_dirty(&ctx)); // 还没写过设备：无脏位
  (void)feed_device_params(&ctx, 7, kR58Raw, 120, false);
  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_NO_RECORD);
  assert(motor_control_dev_params_allow_motion(e)); // 门禁已取消：未初始化也不再拦
  // 首次写入保护槽会改变原值记录并置脏位，待 SAVE 落 W25。
  // 必须先比较原值与存在位，再更新 record_raw_present。
  assert(any_record_dirty(&ctx));
  // 内部归一 request_id bit31=1，不建立 record_established 基线。
  assert(!e->record_established);
  uint16_t state = 0U;
  uint32_t mask = 0xFFFFFFFFU;
  assert(take_dev_init_event(&ctx, 7, &state, &mask));
  assert(state == MOTOR_CONTROL_DEV_INIT_NO_RECORD);
  assert(mask == 0U); // 整台没基线：没有"哪一项对不上"可报
}

// v2 记录缺安全/方向槽：归一补保护原值 0 后，回读 1 应点名 bit4；
// 方向仍缺基线，同时点名 bit5。
static void test_device_param_migrated_record_flags_protect_off() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU, false);
  assert(rec.device_raw_present == 0x0FU); // 槽 4/5 未核验
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);

  const uint32_t saved = kR58Raw[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY];
  kR58Raw[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY] = 1U; // 外部工具把保护关了
  (void)feed_device_params(&ctx, 7, kR58Raw, 120, false);
  kR58Raw[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY] = saved;

  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  // 归一那一拍已经把保护写进记录（这一位是"归一成功"的证据）。
  assert((e->record_raw_present & (1U << MOTOR_PROTOCOL_PARAM_SLOT_SAFETY)) != 0U);
  assert(e->record_raw[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY] == 0U);
  uint16_t state = 0U;
  uint32_t mask = 0U;
  assert(take_dev_init_event(&ctx, 7, &state, &mask));
  assert(state == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  assert(mask == ((1U << MOTOR_PROTOCOL_PARAM_SLOT_SAFETY) |
      (1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION)));
  assert(saved == 0U);
}

// 非法方向值（槽 5 > 1）：与"缺槽"同待遇——0a 跳过方向步（不拿非法值去写
// 设备），比对层判基线缺失（设计 §3.5 的"槽值 > 1"）。
static void test_boot_normalize_skips_illegal_direction_value() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  const uint32_t saved = kR58Raw[MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION];
  kR58Raw[MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION] = 2U; // 非法值
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  kR58Raw[MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION] = saved;

  // 保护写照做；随后**不许**出现 0x2541 的写请求。
  const uint32_t t = step_boot_norm_write(&ctx, 7, 0x2650U, 0U, 120U);
  motor_control_service(&ctx, t + 1U);
  motor_protocol_tx_frame_t drain[MOTOR_CONTROL_MAX_TX_PENDING];
  const size_t n = motor_control_collect_tx(&ctx, drain, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U); // 只有回读首帧，没有方向写
  for (size_t i = 0U; i < n; ++i) {
    assert(!(drain[i].size == 8U && drain[i].data[0] == 0x23U &&
        drain[i].data[1] == 0x41U && drain[i].data[2] == 0x25U));
  }
  assert(entry_of(&ctx, 7)->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DONE);
  (void)feed_device_params(&ctx, 7, kR58Raw, t + 2U, false);
  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  uint16_t state = 0U;
  uint32_t mask = 0U;
  assert(take_dev_init_event(&ctx, 7, &state, &mask));
  assert(mask == (1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION)); // 只有方向
  assert(saved == 0U);
}
// 在页面上点一次方向（写事务建立基线）→ 重判转好。
static void test_device_param_unverified_reports_without_gate() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);

  // 先完成归一，隔离回读失败路径。
  uint32_t t = feed_boot_normalize(&ctx, 7, 120U);

  // 只喂心跳、不回应答：单次尝试 = 阶段 0 连续 3 次超时即定论，尝试之间退避
  // 500ms；用尽 MOTOR_CONTROL_DEV_READ_MAX_ATTEMPTS 次才定论。
  t = run_heartbeat_only(&ctx, 7, t + 1U, 3000U);
  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_read_attempts >= MOTOR_CONTROL_DEV_READ_MAX_ATTEMPTS);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_UNVERIFIED);
  assert(e->dev_read_done);
  assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(e->policy_enable); // 发现时默认使能，未被 UNVERIFIED 冻结
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_DEV_INIT, 7));

  // UNVERIFIED 不拒绝使能。
  motor_protocol_config_request_t enable = {};
  enable.request_id = 91U;
  enable.motor_id = 7;
  enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  enable.enable = true;
  assert(motor_control_submit_config(&ctx, &enable, t));
  assert(has_result_event(&ctx, 91U, MOTOR_PROTOCOL_CONFIG_OK));
  assert(entry_of(&ctx, 7)->policy_enable && entry_of(&ctx, 7)->motion_authorized);
  // 生命周期不得因 UNVERIFIED 落锁。
  assert(entry_of(&ctx, 7)->lifecycle != MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT);
}

// 首次回读失败 → 退避重试、期间仍 PENDING；重试成功即 OK，不退化 UNVERIFIED。
static void test_device_param_read_retry_recovers() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);

  // 上电归一（0a）先走完：本用例要测的是**回读**的退避重试。
  uint32_t t = feed_boot_normalize(&ctx, 7, 120U);

  // 第一次尝试：设备不应答（只喂心跳）→ 未定论，排下次重试。
  t = run_heartbeat_only(&ctx, 7, t + 1U, t + 400U);
  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_read_attempts == 1U);
  assert(!e->dev_read_done);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_PENDING);
  assert(motor_control_dev_params_allow_motion(e)); // 门禁已取消：PENDING 也不再拦

  // 退避窗内继续喂心跳保持在线（静默 100ms 会被判离线，测的就不是重试路径），
  // 到点后设备正常应答 → 第二次尝试成功。
  const uint32_t retry_at = e->dev_read_retry_tick_ms;
  t = run_heartbeat_only(&ctx, 7, t, retry_at - 5U);
  (void)feed_device_params(&ctx, 7, kR58Raw, retry_at, false);
  assert(e->dev_read_attempts == 2U);
  assert(e->dev_read_done);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
  assert(motor_control_dev_params_allow_motion(e));
}

// PENDING 不限制使能，回读完成后报告 OK。
static void test_device_param_pending_does_not_block_enable() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_PENDING);

  motor_protocol_config_request_t enable = {};
  enable.request_id = 95U;
  enable.motor_id = 7;
  enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  enable.enable = true;
  motor_control_service(&ctx, 112);
  assert(motor_control_submit_config(&ctx, &enable, 113));
  assert(has_result_event(&ctx, 95U, MOTOR_PROTOCOL_CONFIG_OK));

  // 设备参数回读收尾 → 结论转 OK（本条只验遥测收敛，使能早已受理）。
  (void)feed_device_params(&ctx, 7, kR58Raw, 120, false);
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
}

// ACTIVE 时手动回读发现 MISMATCH 仅报告，不软停、不失能、不撤权。
static void test_device_param_runtime_mismatch_reports_only() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  // 用 bound 版而不是 ready 版：ready 注入的基线只含方向/保护两槽（0x30），而
  // 记录**首次捕获即胜出**（record_valid 后不再被覆盖）——本用例要的"峰值电流
  // 与记录不符"必须在第一次就落袋，否则限值槽不在基点里、比对恒通过。
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  (void)feed_device_params(&ctx, 7, kR58Raw, 120, false);
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_OK);

  // 跑到 ACTIVE：使能 + 整定窗 100ms 内持续喂快照与心跳。
  motor_protocol_config_request_t enable = {};
  enable.request_id = 96U;
  enable.motor_id = 7;
  enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  enable.enable = true;
  assert(motor_control_submit_config(&ctx, &enable, 150));
  for (uint32_t i = 0U; i < 8U; ++i) {
    const uint32_t base = 152U + i * 20U;
    motor_control_command_snapshot_t snap = make_snapshot(1U + i, base);
    snapshot_add(&snap, 7, 0.1f, 0.0f, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &snap, base + 2U));
    motor_protocol_raw_frame_t hb = cerb_feedback(7, base + 3U);
    motor_control_on_raw_frame(&ctx, &hb);
    motor_control_service(&ctx, base + 4U);
  }
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  (void)count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1); // 清空 P1 待发

  // 手动回读，设备里的峰值电流与记录不符 → 结论转 MISMATCH，但运行态不动。
  motor_protocol_config_request_t refresh = {};
  refresh.request_id = 97U;
  refresh.motor_id = 7;
  refresh.kind = MOTOR_PROTOCOL_CONFIG_REFRESH_PARAMS;
  assert(motor_control_submit_config(&ctx, &refresh, 320));
  const uint32_t bad_raw[MOTOR_PROTOCOL_PARAM_SLOT_COUNT] = {
    0xFFFF8000U, 32768U, 3030U, 13300U, 0U, 0U, 300U, 7U, 2500U, 500U, 314U, 314U};
  bool saw_p0 = false;
  (void)feed_device_params(&ctx, 7, bad_raw, 321, true, &saw_p0);

  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  // 运行态原样：仍在 ACTIVE，授权/使能/运动位都没被动过。
  assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  assert(e->policy_enable && e->motion_authorized && e->motion_enabled);
  // 不得因为一次比对结论就软停/失能。
  assert(!events_contain(&ctx, MOTOR_CONTROL_EVENT_SOFT_STOP, 7));
  assert(!saw_p0);
}

// 记录里没写过的槽位不参与比对：只比记录声明过的字段。
static void test_device_param_partial_record_compare() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  // 记录只含峰值电流一项；设备的位置/转速与记录里的值无关。
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x08U);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  const uint32_t device_raw[MOTOR_PROTOCOL_PARAM_SLOT_COUNT] = {1024U, 2048U,
                                                                100U,
                                                                kR58PeakMa,
                                                                0U, 0U, 300U, 7U,
                                                                2500U, 500U, 314U, 314U};
  (void)feed_device_params(&ctx, 7, device_raw, 120, false);
  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
  assert(e->dev_raw_present == MOTOR_CONTROL_DEV_RAW_ALL);
  assert(e->record_raw_present ==
      (uint8_t)(0x08U | (1U << MOTOR_PROTOCOL_PARAM_SLOT_SAFETY) |
      (1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION)));

  // 记录里声明的峰值电流对不上 → 未初始化（其余槽位不参与）。
  motor_control_context_t ctx2;
  motor_control_init(&ctx2, g_adapters, 2);
  bring_cerb_to_bound(&ctx2, 9, "cerb_r58_101", 100);
  motor_control_stored_params_t rec2 = make_device_record(9, kR58Raw, 0x08U);
  motor_control_apply_stored_params(&ctx2, &rec2, 1, 110);
  const uint32_t bad_raw[MOTOR_PROTOCOL_PARAM_SLOT_COUNT] = {1024U, 2048U,
                                                             100U, 13300U, 0U,
                                                             0U, 300U, 9U, 2500U,
                                                             500U, 314U, 314U};
  (void)feed_device_params(&ctx2, 9, bad_raw, 120, false);
  assert(entry_of(&ctx2, 9)->dev_init == MOTOR_CONTROL_DEV_INIT_MISMATCH);
}

// 视图同时暴露固件记录（比对基准）：本次上电未成功回读设备时，存储投影靠它
// 保住基准，不能因为"读不到设备"就把记录抹掉。
static void test_device_param_view_exposes_record() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);

  const motor_control_param_view_t *v = view_of(&ctx, 7);
  assert((v->dev_raw_present & 0x3FU) == 0U);        // 还没回读设备
  assert(v->record_raw_present == 0x3FU);  // 记录基准在视图里可见
  assert(v->record_raw[3] == kR58PeakMa);
  assert(v->limits_source == MOTOR_CONTROL_LIMITS_SOURCE_RECORD);
  assert(v->dev_init == MOTOR_CONTROL_DEV_INIT_PENDING);

  // 回读成功后：设备端原值就位，记录仍保留（比对依据）。
  const uint32_t device_raw[MOTOR_PROTOCOL_PARAM_SLOT_COUNT] = {
    0xFFFF8000U, 32768U, 3030U, 13300U, 0U, 0U, 300U, 7U, 2500U, 500U, 314U, 314U};
  (void)feed_device_params(&ctx, 7, device_raw, 120, false);
  v = view_of(&ctx, 7);
  assert(v->dev_raw_present == MOTOR_CONTROL_DEV_RAW_ALL);
  assert(v->dev_raw[3] == 13300U);
  assert(v->record_raw_present == 0x3FU);
  assert(v->record_raw[3] == kR58PeakMa);
  assert(v->limits_source == MOTOR_CONTROL_LIMITS_SOURCE_DEVICE);
  assert(v->dev_init == MOTOR_CONTROL_DEV_INIT_MISMATCH);
}

// 参数视图要把"两行"（固件记录 / 驱动板回读）和两张位图都端出来：
// DeviceParamReport 靠它填。两行必须同一把尺子（关节侧 SI：rad / rad/s / N·m），
// 否则人没法逐格对，两行就成了两串不可比的数字。
static void test_param_view_carries_report_fields() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  // make_device_record 只填 raw；blob 里 SI 与 raw 是同一笔事务产生的两个投影，
  // 这里照同一套换算补上（否则 record_si 全是 0，两行对不上的断言就变假断言）。
  rec.pos_min_rad = (float)motor_protocol_cerb_limit_cnt_to_rad(-32768);
  rec.pos_max_rad = (float)motor_protocol_cerb_limit_cnt_to_rad(32768);
  rec.velocity_limit_rad_s =
      (float)motor_protocol_cerb_motor_rpm_to_joint_rad_s(101.0, kR58Raw[2]);
  rec.torque_limit_nm =
      (float)motor_protocol_limit_ma_to_joint_nm(kR58LimitNmPerAmp, kR58Raw[3]);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);

  // 还没回读设备：设备那一行**整行 NaN**。缺失量绝不能是 0——0 会在页面上冒充
  // "限位设成了 0"，那是个能让人按下去的值。
  assert(std::isnan(view_of(&ctx, 7)->dev_si[MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN]));

  const uint32_t t = feed_device_params(&ctx, 7, kR58Raw, 120U, false);
  const motor_control_param_view_t *v = view_of(&ctx, 7);
  assert(v->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
  assert(v->dev_mismatch_mask == 0U);
  assert(v->record_dirty_slots == 0U);

  // 设备侧 SI：回读值换算（−32768 cnt = −180° = −π rad；10800 mA = 45 N·m）。
  assert(fabs(v->dev_si[MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN] +
      (float)MOTOR_PROTOCOL_PI) < 1e-4);
  assert(fabs(v->dev_si[MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX] - 45.0f) < 0.1f);
  // 记录侧 SI：与设备一致（同一组值的镜像），两行能逐格对上。
  assert(fabs(v->record_si[MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN] -
      v->dev_si[MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN]) < 1e-4);
  assert(fabs(v->record_si[MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX] -
      v->dev_si[MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX]) < 0.1f);

  const uint32_t tw = t + 10U;
  const uint32_t written_rpm = kR58Raw[MOTOR_PROTOCOL_PARAM_SLOT_VEL_MAX];
  // 不一致时位图点名是哪一项（运行中外部改动设备的形状）。
  uint32_t bad[MOTOR_PROTOCOL_PARAM_SLOT_COUNT];
  memcpy(bad, kR58Raw, sizeof(bad));
  bad[MOTOR_PROTOCOL_PARAM_SLOT_VEL_MAX] = written_rpm; // 速度这项设备与记录仍一致
  bad[MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX] = 2000U;
  motor_protocol_config_request_t rf = {};
  rf.request_id = 61U;
  rf.motor_id = 7;
  rf.kind = MOTOR_PROTOCOL_CONFIG_REFRESH_PARAMS;
  assert(motor_control_submit_config(&ctx, &rf, tw + 1U));
  (void)feed_device_params(&ctx, 7, bad, tw + 2U, false);
  v = view_of(&ctx, 7);
  assert(v->dev_init == MOTOR_CONTROL_DEV_INIT_MISMATCH);
  assert(v->dev_mismatch_mask ==
      (uint8_t)(1U << MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX));
}

// 多台 CERB 并行上电：每台先走完归一（保护写 0 + 方向写记录值，各带读回核验），
// 再各发 6 个 SDO 读请求，对象顺序固定为 0x607D:01（位置下限）→ 0x607D:02
// （位置上限）→ 0x6080（最大转速）→ 0x2538（峰值电流）→ 0x2650:00（保护开关）
// → 0x2541（方向）。多台并行时同一拍各台各推进一个阶段，总线上是"逐台交错"
// 而非"逐台跑完再下一台"——按台过滤日志时每台恰好 2 条写 + 2 条写后读回 +
// 6 条回读，且**每台的写事务都排在它自己的回读之前**（顺序是契约）。
static void test_device_param_four_reads_per_motor() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  const uint16_t ids[4] = {1U, 2U, 3U, 4U};
  for (size_t i = 0; i < 4U; ++i) {
    bring_cerb_to_bound(&ctx, ids[i], "cerb_r58_101", 100U);
  }
  motor_control_stored_params_t rec[4];
  for (size_t i = 0; i < 4U; ++i) {
    rec[i] = make_device_record(ids[i], kR58Raw, 0x0FU);
  }
  motor_control_apply_stored_params(&ctx, rec, 4U, 110U);

  // 逐拍推进：每拍喂心跳保活 → service → 取帧（**同总线每拍至多一条 SDO
  // 请求**，一问一答）→ 立刻喂该请求的应答。写请求（0x23）与读请求（0x40）
  // 都要应答，否则归一那两步会超时重试、回读根本轮不上。
  uint8_t got_count[4] = {0};     // 该台已收到的**回读**条数（归一读回不计）
  uint8_t read_seen[4] = {0};     // 该台已收到的读请求条数（归一读回 + 回读）
  uint8_t got_index[4][MOTOR_PROTOCOL_PARAM_SLOT_COUNT] = {{0}};
  uint32_t t = 120U;
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  // 每台 10 条请求（2 写 + 2 写后读回 + 6 回读），同总线一问一答 ⇒ ≥40 拍。
  for (uint8_t round = 0U; round < 96U; ++round) {
    for (size_t i = 0; i < 4U; ++i) {
      motor_protocol_raw_frame_t hb = cerb_feedback(ids[i], t);
      motor_control_on_raw_frame(&ctx, &hb);
    }
    motor_control_service(&ctx, t);
    const size_t n = motor_control_collect_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
    size_t requests = 0U;
    for (size_t k = 0; k < n; ++k) {
      const uint16_t node = (uint16_t)(frames[k].can_id - 0x600U);
      assert(node >= 1U && node <= 4U);
      const uint16_t index =
          (uint16_t)(frames[k].data[1] | ((uint16_t)frames[k].data[2] << 8U));
      const uint8_t sub = frames[k].data[3];
      if (frames[k].data[0] == 0x23U) {
        // 写请求（归一的 0x2650 / 0x2541）：回写应答，不占读位。
        requests++;
        assert(index == 0x2650U || index == 0x2541U);
        motor_protocol_raw_frame_t wack = sdo_write_ack(node, index, sub, t + 1U);
        motor_control_on_raw_frame(&ctx, &wack);
        continue;
      }
      if (frames[k].data[0] != 0x40U) {
        continue; // 只看上传（读）请求
      }
      requests++;
      size_t slot = 5U; // 0x2541 方向
      if (index == 0x607DU) {
        slot = (sub == 1U) ? 0U : 1U;
      } else if (index == 0x6080U) {
        slot = 2U;
      } else if (index == 0x2538U) {
        slot = 3U;
      } else if (index == 0x2650U) {
        slot = 4U;
      } else if (index == 0x2546U) {
        slot = 6U;
      } else if (index == 0x2530U) {
        slot = 7U;
      } else if (index == 0x2544U) {
        slot = 8U;
      } else if (index == 0x2545U) {
        slot = 9U;
      } else if (index == 0x2542U) {
        slot = 10U;
      } else if (index == 0x2543U) {
        slot = 11U;
      }
      if (read_seen[node - 1U] == 0U) {
        // 该台的第一条读请求必须是归一保护写的读回核验（0x2650:00）。
        assert(slot == MOTOR_PROTOCOL_PARAM_SLOT_SAFETY);
      } else if (read_seen[node - 1U] == 1U) {
        // 第二条是归一方向写的读回核验——两次归一步都排在回读之前。
        assert(slot == MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION);
      } else {
        assert(slot == got_count[node - 1U]); // 回读阶段顺序固定
        got_index[node - 1U][got_count[node - 1U]] = (uint8_t)index;
        got_count[node - 1U]++;
      }
      read_seen[node - 1U]++;
      motor_protocol_raw_frame_t ack =
          sdo_read_ack(node, (uint8_t)slot,
              slot == 6U ? 300U : slot == 7U ? node :
              slot == 8U ? 2500U : slot == 9U ? 500U :
              (slot == 10U || slot == 11U) ? 314U : kR58Raw[slot], t + 1U);
      motor_control_on_raw_frame(&ctx, &ack);
    }
    // 一问一答：同一总线上不允许出现两条同时在飞的 SDO 请求。
    assert(requests <= 1U);
    t += 2U;
  }
  for (size_t i = 0; i < 4U; ++i) {
    assert(got_count[i] == MOTOR_PROTOCOL_PARAM_SLOT_COUNT); // 每台恰好 6 条回读
    assert(read_seen[i] == (uint8_t)(2U + MOTOR_PROTOCOL_PARAM_SLOT_COUNT));
    assert(entry_of(&ctx, ids[i])->boot_norm_stage == MOTOR_CONTROL_BOOT_NORM_DONE);
    assert(entry_of(&ctx, ids[i])->dev_init == MOTOR_CONTROL_DEV_INIT_OK);
    assert(entry_of(&ctx, ids[i])->dev_raw_present == MOTOR_CONTROL_DEV_RAW_ALL);
  }
}

// 重连：本轮设备参数结论作废重读，但 Flash 记录（比对基准）必须保留——
// 记录只在 boot 首次落袋时捕获，重连时清掉就再也补不回来，之后的不一致
// 会被当成"本机无记录"静默放过。
static void test_device_param_reconnect_keeps_record() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
  motor_control_stored_params_t rec = make_device_record(7, kR58Raw, 0x0FU);
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  (void)feed_device_params(&ctx, 7, kR58Raw, 120, false);
  assert(entry_of(&ctx, 7)->dev_init == MOTOR_CONTROL_DEV_INIT_OK);

  // 心跳丢失 ≥100ms → OFFLINE；再收到反馈 → 重连（走重识别）。
  uint32_t t = 400U; // 末帧约在 136ms，留足 100ms 心跳龄
  motor_control_service(&ctx, t);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_OFFLINE);
  motor_protocol_raw_frame_t hb = cerb_feedback(7, t + 1U);
  motor_control_on_raw_frame(&ctx, &hb);
  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->dev_init == MOTOR_CONTROL_DEV_INIT_PENDING); // 结论作废，待重读
  assert(!e->dev_read_done);
  assert(e->record_valid);                    // 记录保留
  assert(e->record_raw_present == 0x3FU);
  assert(e->record_raw[3] == kR58PeakMa);
  assert(e->dev_raw_present == 0U);           // 旧影子作废
}

// 外部写入不得超过**固定硬件参数表**（规格书）：请求超限时钳到型号表峰值，
// 且落到设备上的原值正好等于规格书的峰值电流 / 额定转速 / 位置量化范围。
// 覆盖三列：扭矩(=电流)、速度、位置。
static void test_device_param_na_for_software_limit_models() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_stored_params_t rec = {};
  rec.motor_id = 5;
  rec.has_kp_kd = true;
  rec.kp = 1.0f;
  rec.kd = 0.5f;
  motor_control_apply_stored_params(&ctx, &rec, 1, 110);
  motor_control_service(&ctx, 120);
  assert(entry_of(&ctx, 5)->dev_init == MOTOR_CONTROL_DEV_INIT_NA);
  assert(entry_of(&ctx, 5)->dev_read_done == false); // 从不发起设备回读
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  assert(flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) == 0U);
}


// copy_topology：按 motor_id 升序、含型号名/能力位/在线/生命周期；容量上界生效。
static void test_copy_topology() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 9, "vaxor_2550", 300);
  bring_cerb_to_bound(&ctx, 2, "cerb_r48_101", 100);
  bring_vaxor_to_ready(&ctx, 7, "vaxor_2550", 300);

  motor_control_topology_entry_t out[4] = {};
  assert(motor_control_copy_topology(&ctx, out, 4) == 3U);
  assert(out[0].motor_id == 2U && out[1].motor_id == 7U && out[2].motor_id == 9U);
  // 字段
  assert(out[0].protocol == &motor_protocol_cerb_adapter);
  assert(strcmp(out[0].model_name, "cerb_r48_101") == 0);
  assert((out[0].capability_flags & MOTOR_PROTOCOL_CAP_LIMIT_DEVICE_SIDE) != 0U);
  assert(out[1].protocol == &motor_protocol_vaxor_adapter);
  assert(out[1].model_name != nullptr);
  // 容量上界
  assert(motor_control_copy_topology(&ctx, out, 2) == 2U);
  // NULL 防护
  assert(motor_control_copy_topology(&ctx, nullptr, 4) == 0U);
}

// ---------------------------------------------------------------------------
// 多点轨迹（MotorTrajectory）：归属仲裁、段内插值、通道级 freshness
// ---------------------------------------------------------------------------

static void bring_two_active(motor_control_context_t *ctx, uint16_t first,
    uint16_t second, uint32_t tick) {
  bring_vaxor_to_ready(ctx, first, "vaxor_2550", tick);
  bring_vaxor_to_ready(ctx, second, "vaxor_2550", tick + 10U);
  motor_control_command_snapshot_t s = make_snapshot(1U, tick + 20U);
  snapshot_add(&s, first, 0.0f, 0.0f, 0.0f);
  snapshot_add(&s, second, 0.0f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(ctx, &s, tick + 21U));
  assert(entry_of(ctx, first)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  assert(entry_of(ctx, second)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
}

// vaxor 自主心跳（离线阈值 100ms，跳时间时必须续上，否则测的是离线而不是
// 快照级联）。
static void feed_vaxor_heartbeat(motor_control_context_t *ctx, uint16_t first,
    uint16_t second, uint32_t tick) {
  motor_protocol_raw_frame_t f = vaxor_reply(first, 0.0, 0.0, 0.0, tick);
  motor_control_on_raw_frame(ctx, &f);
  f = vaxor_reply(second, 0.0, 0.0, 0.0, tick);
  motor_control_on_raw_frame(ctx, &f);
}

// 轨迹在播期间是所属电机的唯一命令权威：快照对它既不下发也不软停。
static void test_clear_fault_protocol_capability() {
  size_t idx = 0;
  assert(find_profile("cerb_r58_101", &idx));
  const motor_protocol_model_profile_t *cerb = motor_control_profile_at(idx);
  const motor_protocol_adapter_t *adapter = cerb->protocol;

  motor_protocol_config_request_t request = {};
  request.motor_id = 1U;
  request.kind = MOTOR_PROTOCOL_CONFIG_CLEAR_FAULT;
  assert(adapter->config_stage_count(cerb, &request) == 2U);

  motor_protocol_config_stage_info_t info = {};
  assert(adapter->config_stage_info(0U, cerb, &request, &info));
  assert(!info.waits_response); // 设备不对清错帧应答：发完即推进
  assert(!info.param_raw_valid);
  assert(adapter->config_stage_info(1U, cerb, &request, &info));
  assert(!info.waits_response);
  assert(!info.param_raw_valid);

  motor_protocol_tx_frame_t frame = {};
  assert(adapter->config_encode_stage(0U, cerb, 3U, 0U, &request, &frame));
  assert(frame.size == 12U); // CAN FD 控制帧，非 SDO 管理帧
  // bit5 = 清错；bit7 = 0（不请求使能——故障态设备的使能意图无意义，
  // 而且会把「清错」变成隐式重新使能）；bit4:1 = 0x6（MIT）。
  assert((frame.data[0] & 0x20U) != 0U);
  assert((frame.data[0] & 0x80U) == 0U);
  assert((frame.data[0] & 0x1EU) == 0x0CU);
  motor_protocol_tx_frame_t reset_frame = {};
  assert(adapter->config_encode_stage(1U, cerb, 3U, 0U, &request, &reset_frame));
  assert(reset_frame.size == 12U);
  assert(reset_frame.data[0] == 0x0CU);

  // Vaxor 的控制帧没有清错位（Data0=运行/停止、Data1=设零点、Data2=模式），
  // 故 0 阶段——内核统一回 UNSUPPORTED，不猜厂家字节。
  assert(find_profile("vaxor_2550", &idx));
  assert(motor_control_profile_at(idx)->protocol->config_stage_count(
      motor_control_profile_at(idx), &request) == 0U);
}

// 内核故障清除入口：无清错手段的协议回 UNSUPPORTED（不静默吞掉）。
static void test_clear_fault_kernel_unsupported_without_protocol_support() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);

  motor_protocol_config_request_t request = {};
  request.request_id = 0x1001U;
  request.motor_id = 5U;
  request.kind = MOTOR_PROTOCOL_CONFIG_CLEAR_FAULT;
  assert(motor_control_submit_config(&ctx, &request, 110U));
  assert(has_result_event(&ctx, 0x1001U, MOTOR_PROTOCOL_CONFIG_UNSUPPORTED));
}

// ---------------------------------------------------------------------------
// 逐电机策略（SET_POLICY）：原子落地与代数门
// ---------------------------------------------------------------------------

static motor_protocol_config_request_t make_policy(uint32_t request_id,
    uint16_t motor_id,
    uint32_t generation,
    bool enable, float kp,
    float kd) {
  motor_protocol_config_request_t r = {};
  r.request_id = request_id;
  r.motor_id = motor_id;
  r.kind = MOTOR_PROTOCOL_CONFIG_SET_POLICY;
  r.policy_generation = generation;
  r.enable = enable;
  r.kp = kp;
  r.kd = kd;
  return r;
}

// 增益与使能一次落地；越限增益被钳到型号上限而不是拒绝。
static void test_policy_arms_atomically_with_clamped_gains() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  const motor_protocol_model_profile_t *profile = entry_of(&ctx, 5)->profile;
  assert(profile != nullptr && profile->kp_max > 0.0f);
  const float kd_sent = profile->kd_max * 0.5f;

  // 先显式撤销：建档默认 policy_enable=true，不先置 false 的话"武装"断言
  // 恒真，测不到任何东西。
  motor_protocol_config_request_t pre =
      make_policy(0x2000U, 5U, 1U, false, 0.0f, 0.0f);
  assert(motor_control_submit_config(&ctx, &pre, 105U));
  assert(!entry_of(&ctx, 5)->policy_enable);

  motor_protocol_config_request_t req =
      make_policy(0x2001U, 5U, 2U, true, profile->kp_max * 2.0f, kd_sent);
  assert(motor_control_submit_config(&ctx, &req, 110U));
  assert(has_result_event(&ctx, 0x2001U, MOTOR_PROTOCOL_CONFIG_OK));
  // 三项在同一笔里落地：不存在「已使能但 Kd 还是旧的」中间态。
  assert(entry_of(&ctx, 5)->policy_enable);
  assert(entry_of(&ctx, 5)->motion_authorized);
  assert(entry_of(&ctx, 5)->has_kp_kd);
  assert(entry_of(&ctx, 5)->kp == profile->kp_max); // 钳到上限
  assert(entry_of(&ctx, 5)->kd == kd_sent);         // 未超限则原值
}

// 「未武装 → 武装」需要代数前进：重复同一条策略不得把电机自动复权。
static void test_policy_generation_blocks_replay_rearm() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);

  motor_protocol_config_request_t arm =
      make_policy(0x3001U, 5U, 1U, true, 10.0f, 1.0f);
  assert(motor_control_submit_config(&ctx, &arm, 110U));
  assert(entry_of(&ctx, 5)->policy_enable);

  motor_protocol_config_request_t disarm =
      make_policy(0x3002U, 5U, 1U, false, 10.0f, 1.0f);
  assert(motor_control_submit_config(&ctx, &disarm, 120U));
  assert(!entry_of(&ctx, 5)->policy_enable);

  // 同代数重新武装 = 「周期重发」的特征 → 拒绝，且不动武装状态。
  motor_protocol_config_request_t replay =
      make_policy(0x3003U, 5U, 1U, true, 10.0f, 1.0f);
  assert(!motor_control_submit_config(&ctx, &replay, 130U));
  assert(has_result_event(&ctx, 0x3003U, MOTOR_PROTOCOL_CONFIG_INVALID));
  assert(!entry_of(&ctx, 5)->policy_enable);
  assert(entry_of(&ctx, 5)->last_failure_reason ==
      MOTOR_CONTROL_FAULT_STALE_GENERATION);

  // 新意图（代数前进）→ 受理。
  motor_protocol_config_request_t fresh =
      make_policy(0x3004U, 5U, 2U, true, 10.0f, 1.0f);
  assert(motor_control_submit_config(&ctx, &fresh, 140U));
  assert(entry_of(&ctx, 5)->policy_enable);

  // 已武装时重复同代数是幂等的（不是「未武装 → 武装」的迁移），增益照常更新。
  // 取值从 profile 推：写死字面量会被钳到型号上限，断言就测不到「更新生效」。
  const float kp_new = entry_of(&ctx, 5)->profile->kp_max * 0.5f;
  motor_protocol_config_request_t again =
      make_policy(0x3005U, 5U, 2U, true, kp_new, 1.0f);
  assert(motor_control_submit_config(&ctx, &again, 150U));
  assert(entry_of(&ctx, 5)->kp == kp_new);
}

// 非法载荷与未绑定设备整笔拒绝，且不改变武装状态。
static void test_policy_rejects_invalid_and_unbound() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);

  // 先落一个已知增益，这样"拒绝有没有改状态"才可观测（policy_enable 默认
  // 就是 true，拿它当断言是恒真的）。
  const float kp_known = entry_of(&ctx, 5)->profile->kp_max * 0.5f;
  motor_protocol_config_request_t ok =
      make_policy(0x4000U, 5U, 1U, true, kp_known, 1.0f);
  assert(motor_control_submit_config(&ctx, &ok, 105U));
  assert(entry_of(&ctx, 5)->kp == kp_known);

  // 负增益：整笔拒绝、增益保持原值（不是"钳到 0"），代数也不前进。
  motor_protocol_config_request_t neg =
      make_policy(0x4001U, 5U, 2U, true, -1.0f, 1.0f);
  assert(!motor_control_submit_config(&ctx, &neg, 110U));
  assert(entry_of(&ctx, 5)->kp == kp_known);
  assert(entry_of(&ctx, 5)->policy_generation == 1U);

  // 未发现/未绑定的 motor_id：内核直接计数拒绝，不建表项。
  motor_protocol_config_request_t unbound =
      make_policy(0x4002U, 77U, 1U, true, 10.0f, 1.0f);
  assert(!motor_control_submit_config(&ctx, &unbound, 120U));
  assert(!has_result_event(&ctx, 0x4002U, MOTOR_PROTOCOL_CONFIG_OK));
}

// target_source：按归属派生（与仲裁同一判据，不发散出第二份状态）。
static void test_motion_state_reports_target_source() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_two_active(&ctx, 5, 7, 100);

  motor_control_motion_state_t states[MOTOR_CONTROL_MAX_MOTORS];
  const auto source_of = [&](uint16_t id) {
        const size_t n = motor_control_copy_motion_states(
            &ctx, states, MOTOR_CONTROL_MAX_MOTORS, 200U);
        for (size_t i = 0; i < n; ++i) {
          if (states[i].motor_id == id) {
            return states[i].target_source;
          }
        }
        return (uint8_t)0xFFU;
      };

  // 两台都在快照通道上。
  assert(source_of(5U) == MOTOR_CONTROL_TARGET_SOURCE_SNAPSHOT);
  assert(source_of(7U) == MOTOR_CONTROL_TARGET_SOURCE_SNAPSHOT);
}

// 事件序号单调递增：消费者据此判丢帧（累计丢弃数另见诊断话题）。
static void test_event_seq_is_monotonic() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_control_command_snapshot_t bad = make_snapshot(1U, 100U);
  bad.target_count = (uint8_t)(MOTOR_CONTROL_MAX_SNAPSHOT_TARGETS + 1U);
  for (uint32_t i = 0; i < 5U; ++i) {
    assert(!motor_control_apply_command_snapshot(&ctx, &bad, 100U + i));
  }

  motor_control_event_t events[MOTOR_CONTROL_MAX_EVENTS];
  size_t total = 0;
  uint32_t previous = 0;
  bool first = true;
  size_t n;
  while ((n = motor_control_drain_events(&ctx, events,
      MOTOR_CONTROL_MAX_EVENTS)) > 0) {
    for (size_t i = 0; i < n; ++i) {
      if (!first) {
        assert(events[i].seq == previous + 1U); // 无跳号 = 无丢弃
      }
      previous = events[i].seq;
      first = false;
      total++;
    }
  }
  assert(total == 5U);
}

// 诊断快照一次读取内核计数器。
static void test_diagnostics_counters_are_exposed() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  motor_control_diagnostics_t d = {};
  motor_control_copy_diagnostics(&ctx, &d);
  assert(d.rx_frame_count == 0U && d.snapshot_rejected == 0U);

  motor_control_command_snapshot_t bad = make_snapshot(1U, 100U);
  bad.target_count = (uint8_t)(MOTOR_CONTROL_MAX_SNAPSHOT_TARGETS + 1U);
  assert(!motor_control_apply_command_snapshot(&ctx, &bad, 100U));

  motor_control_copy_diagnostics(&ctx, &d);
  assert(d.snapshot_rejected == 1U);  // 拒绝可见
  assert(d.event_dropped == 0U);      // 环未满
  assert(d.policy_accepted == 0U);

  // NULL 防护：不得解引用空指针。
  motor_control_copy_diagnostics(&ctx, nullptr);
  motor_control_copy_diagnostics(nullptr, &d);
}

// enabled=true；未回读时两个 known 都是 false，值不得被当成真值。
static void test_status_exposes_device_safety_facts() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);

  motor_control_status_t st[MOTOR_CONTROL_MAX_MOTORS];
  assert(motor_control_copy_statuses(&ctx, st, MOTOR_CONTROL_MAX_MOTORS, 200U) == 1U);
  assert(st[0].device_protect_known);
  assert(st[0].device_protect_enabled); // 设备 raw 0 = 保护生效
  assert(st[0].device_direction_known);
  assert(st[0].device_direction == 0U); // CW

  // Fixture models a device observed with protection disabled, without a runtime write API.
  motor_control_find_entry(&ctx, 7)->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY] = 1U;
  assert(motor_control_copy_statuses(&ctx, st, MOTOR_CONTROL_MAX_MOTORS, 210U) == 1U);
  assert(st[0].device_protect_known);  // 写后核验落位 → 仍然"已知"
  assert(!st[0].device_protect_enabled);
}

// 保护被手动关掉的台仍允许武装，但**每次**都要显式确认位：关保护 = 该关节没有
// 任何限位在跑（CERB 是设备侧限位，固件没有软限位兜底）。
static void test_enable_without_protection_needs_confirm() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  // 心跳必须持续喂：静默 100ms 会先被新鲜度级联判离线，测的就不是使能门禁了。
  uint32_t t = run_heartbeat_only(&ctx, 7, 160U, 320U);

  // Device truth can still report disabled protection; explicit confirmation remains mandatory.
  motor_control_find_entry(&ctx, 7)->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY] = 1U;
  t += 2U;

  motor_protocol_raw_frame_t hb = cerb_feedback(7, t);
  motor_control_on_raw_frame(&ctx, &hb);
  t += 2U;

  motor_control_policy_snapshot_t snap = {};
  snap.received_tick_ms = t;
  snap.request_id = 500U;
  snap.policy_generation = 1U;
  snap.target_count = 1U;
  snap.targets[0].motor_id = 7U;
  snap.targets[0].enabled = true;
  snap.targets[0].kp = 1.0f;
  snap.targets[0].kd = 0.1f;
  snap.targets[0].confirm_unprotected = false;
  (void)motor_control_apply_policy(&ctx, &snap, t);

  // policy_enable 发现时默认为真，须以拒绝回告和代数未推进判断武装被拒。
  const motor_control_entry_t *e = entry_of(&ctx, 7);
  assert(e->last_failure_reason == MOTOR_CONTROL_FAULT_UNPROTECTED_UNCONFIRMED);
  assert(e->unified_fault_code == MOTOR_CONTROL_FAULT_NONE); // 不是设备故障
  assert(has_result_event(&ctx, 500U, MOTOR_PROTOCOL_CONFIG_INVALID));
  assert(e->policy_generation == 0U); // 代数未被推进 = 没有落地

  // 带确认位（代数继续前进）→ 受理。
  snap.request_id = 501U;
  snap.policy_generation = 2U;
  snap.received_tick_ms = t + 2U;
  snap.targets[0].confirm_unprotected = true;
  (void)motor_control_apply_policy(&ctx, &snap, t + 2U);
  assert(has_result_event(&ctx, 501U, MOTOR_PROTOCOL_CONFIG_OK));
  assert(entry_of(&ctx, 7)->policy_generation == 2U); // 落地了

  // 保护仍是"开"的台不受本门禁约束：确认位可有可无。
  motor_control_context_t ctx2;
  motor_control_init(&ctx2, g_adapters, 2);
  bring_cerb_to_ready(&ctx2, 7, "cerb_r58_101", 100);
  motor_control_policy_snapshot_t snap2 = {};
  snap2.received_tick_ms = 400U;
  snap2.request_id = 600U;
  snap2.policy_generation = 1U;
  snap2.target_count = 1U;
  snap2.targets[0].motor_id = 7U;
  snap2.targets[0].enabled = true;
  snap2.targets[0].kp = 1.0f;
  snap2.targets[0].kd = 0.1f;
  snap2.targets[0].confirm_unprotected = false;
  (void)motor_control_apply_policy(&ctx2, &snap2, 401U);
  assert(has_result_event(&ctx2, 600U, MOTOR_PROTOCOL_CONFIG_OK)); // 保护在开 → 放行
}

// hold_step 每控制边界重发已受理目标，命令率不依赖上行快照到达率。
static void test_hold_step_emits_held_target_every_boundary() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);

  motor_control_command_snapshot_t s = make_snapshot(1U, 120U);
  snapshot_add(&s, 5, 0.4f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 125U));
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 1); // 受理那一拍

  // 此后没有新快照：1ms service 本身不发运动帧，hold_step 每个边界恰好一帧，
  // 且目标零阶保持、逐位不变（不重算、不漂移）。
  for (uint32_t t = 130U; t < 150U; t += 5U) { // 原始截止 150ms，不含截止本身
    motor_protocol_raw_frame_t keepalive = vaxor_reply(5, 0.0, 0.0, 0.0, t);
    motor_control_on_raw_frame(&ctx, &keepalive); // 防 100ms 离线误判
    motor_control_service(&ctx, t);
    assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0); // service 不发
    motor_control_hold_step(&ctx, t);
    assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 1);
    assert(entry_of(&ctx, 5)->target_position_rad == 0.4f);
    assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  }
  // 重发不带新证据：不得产生软停/ACTIVE 之类的迁移事件。
  assert(!events_contain(&ctx, MOTOR_CONTROL_EVENT_SOFT_STOP, 5));

  // 快照过期（龄 > 30ms）：hold_step 立即停发，由 freshness 服务走软停，
  // 保持重发绝不能把这条级联盖过去。
  const uint32_t stale_t = 120U + MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS + 5U;
  motor_control_hold_step(&ctx, stale_t);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0);
  motor_control_service(&ctx, stale_t);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  motor_control_hold_step(&ctx, stale_t + 5U);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0); // 已无目标
}

// 有挂起的 P0 时安全帧必须赢，重发不得把它取消掉。
static void test_hold_step_yields_to_pending_p0() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_two_active(&ctx, 5, 7, 100); // 最后一份快照 received_tick = 120

  motor_control_command_snapshot_t s = make_snapshot(2U, 296U);
  snapshot_add(&s, 5, 0.0f, 0.0f, 0.0f);
  snapshot_add(&s, 7, 0.3f, 0.0f, 0.0f);
  feed_vaxor_heartbeat(&ctx, 5, 7, 298U);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 298U));
  (void)count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1); // 排空

  // 挂起的 P0：队列塞满 P0 → 新的安全帧推不进去 → p0_pending。排空队列后
  // （等于下游把 P0 发了出去）重试意图仍在，hold_step 必须照样让路——否则它
  // 会把这条安全帧的补发取消掉。
  motor_control_entry_t *seven = nullptr;
  for (size_t i = 0U; i < ctx.entry_count; ++i) {
    if (ctx.entries[i].used && ctx.entries[i].motor_id == 7U) {
      seven = &ctx.entries[i];
    }
  }
  assert(seven != nullptr);
  motor_protocol_tx_frame_t p0 = {0};
  p0.tx_class = MOTOR_PROTOCOL_TX_CLASS_P0;
  for (size_t i = 0U; i < MOTOR_CONTROL_MAX_TX_PENDING; ++i) {
    assert(motor_control_push_tx_p0(&ctx, seven, &p0));
  }
  assert(!motor_control_push_tx_p0(&ctx, seven, &p0)); // 全是 P0 → 挂起重试
  assert(seven->p0_pending);
  (void)count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0); // 下游已发出去
  assert(seven->p0_pending);
  motor_control_hold_step(&ctx, 305U);
  assert(seven->p0_pending); // 重发没有取消这条安全帧的重试
  {
    motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
    const size_t n = motor_control_collect_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
    const uint16_t slot7 = (uint16_t)(seven - &ctx.entries[0]);
    for (size_t i = 0U; i < n; ++i) {
      assert(frames[i].tx_slot != slot7);
    }
  }
}

// 50Hz → 200Hz 线性插帧：4 拍 5ms 步进平滑过渡，超时保持不外推。
static void test_hold_step_linear_interpolation() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);

  // 第 1 帧直接到位（无历史起点，避免启动滞后）
  motor_control_command_snapshot_t s1 = make_snapshot(1U, 100U);
  snapshot_add(&s1, 5, 0.0f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s1, 100U));
  (void)count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1);

  // 20ms 后收到第 2 帧目标 0.4 rad, 0.8 rad/s
  feed_vaxor_heartbeat(&ctx, 5, 5, 120U);
  motor_control_command_snapshot_t s2 = make_snapshot(2U, 120U);
  snapshot_add(&s2, 5, 0.4f, 0.8f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 120U));
  assert(fabsf(entry_of(&ctx, 5)->interp_position_rad - 0.0f) < 1e-5f);
  (void)count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1);

  // 5ms / 10ms / 15ms / 20ms 处分别插值到 0.1 / 0.2 / 0.3 / 0.4
  const float expected_pos[4] = {0.1f, 0.2f, 0.3f, 0.4f};
  const float expected_vel[4] = {0.2f, 0.4f, 0.6f, 0.8f};
  for (int step = 0; step < 4; ++step) {
    const uint32_t t = 125U + (uint32_t)(step * 5);
    feed_vaxor_heartbeat(&ctx, 5, 5, t);
    motor_control_hold_step(&ctx, t);
    assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 1U);
    assert(fabsf(entry_of(&ctx, 5)->interp_position_rad - expected_pos[step]) < 1e-5f);
    assert(fabsf(entry_of(&ctx, 5)->interp_velocity_rad_s - expected_vel[step]) < 1e-5f);
  }

  // 超过 span (25ms) 钳位在终点，绝不外推
  motor_control_hold_step(&ctx, 145U);
  assert(fabsf(entry_of(&ctx, 5)->interp_position_rad - 0.4f) < 1e-5f);
  assert(fabsf(entry_of(&ctx, 5)->interp_velocity_rad_s - 0.8f) < 1e-5f);
}

// 200Hz → 500Hz 线性插帧：5ms 快照在 2ms 边界下平滑过渡，2~25ms 抖动自适应，>25ms 回落 20ms。
static void test_hold_step_200hz_to_500hz_interpolation() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);

  // 第 1 帧直接到位
  motor_control_command_snapshot_t s1 = make_snapshot(1U, 100U);
  snapshot_add(&s1, 5, 0.0f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s1, 100U));
  (void)count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1);

  // 第 2 帧 5ms 后到达，span 应直接采纳 5ms，起点为 0.0
  feed_vaxor_heartbeat(&ctx, 5, 5, 105U);
  motor_control_command_snapshot_t s2 = make_snapshot(2U, 105U);
  snapshot_add(&s2, 5, 0.5f, 1.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 105U));
  assert(entry_of(&ctx, 5)->target_span_ms == 5U);
  assert(fabsf(entry_of(&ctx, 5)->interp_position_rad - 0.0f) < 1e-5f);
  (void)count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1);

  // +2ms (alpha=0.4), +4ms (alpha=0.8), +6ms (钳位到终点)
  feed_vaxor_heartbeat(&ctx, 5, 5, 107U);
  motor_control_hold_step(&ctx, 107U);
  assert(fabsf(entry_of(&ctx, 5)->interp_position_rad - 0.2f) < 1e-5f);
  assert(fabsf(entry_of(&ctx, 5)->interp_velocity_rad_s - 0.4f) < 1e-5f);

  feed_vaxor_heartbeat(&ctx, 5, 5, 109U);
  motor_control_hold_step(&ctx, 109U);
  assert(fabsf(entry_of(&ctx, 5)->interp_position_rad - 0.4f) < 1e-5f);
  assert(fabsf(entry_of(&ctx, 5)->interp_velocity_rad_s - 0.8f) < 1e-5f);

  feed_vaxor_heartbeat(&ctx, 5, 5, 111U);
  motor_control_hold_step(&ctx, 111U);
  assert(fabsf(entry_of(&ctx, 5)->interp_position_rad - 0.5f) < 1e-5f);
  assert(fabsf(entry_of(&ctx, 5)->interp_velocity_rad_s - 1.0f) < 1e-5f);
  (void)count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1);

  // 抖动 3ms 间隔 (112U -> 115U) 应被采纳为 3ms，不回退 20ms
  feed_vaxor_heartbeat(&ctx, 5, 5, 112U);
  motor_control_command_snapshot_t s3 = make_snapshot(3U, 112U);
  snapshot_add(&s3, 5, 0.5f, 1.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s3, 112U));
  feed_vaxor_heartbeat(&ctx, 5, 5, 115U);
  motor_control_command_snapshot_t s4 = make_snapshot(4U, 115U);
  snapshot_add(&s4, 5, 0.8f, 0.4f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s4, 115U));
  assert(entry_of(&ctx, 5)->target_span_ms == 3U);
  (void)count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1);

  // 长间隔 40ms (>25ms) 安全回落至 20ms
  feed_vaxor_heartbeat(&ctx, 5, 5, 155U);
  motor_control_command_snapshot_t s5 = make_snapshot(5U, 155U);
  snapshot_add(&s5, 5, 0.9f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s5, 155U));
  assert(entry_of(&ctx, 5)->target_span_ms == 20U);
}

static void test_control_state_projection_is_authoritative_without_motion() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_control_status_t status[1];
  auto *entry = motor_control_find_entry(&ctx, 5);
  entry->policy_enable = false;
  entry->motion_authorized = false;
  assert(motor_control_copy_statuses(&ctx, status, 1, 120) == 1);
  assert(status[0].control_lifecycle == MOTOR_CONTROL_CONTROL_LIFECYCLE_INACTIVE);
  const size_t before = ctx.tx_count;
  auto enable = make_policy(700, 5, 1, true, 10.f, 1.f);
  assert(motor_control_submit_config(&ctx, &enable, 121));
  assert(motor_control_copy_statuses(&ctx, status, 1, 122) == 1);
  assert(status[0].control_lifecycle == MOTOR_CONTROL_CONTROL_LIFECYCLE_ACTIVE);
  assert(status[0].execution_state == MOTOR_CONTROL_EXECUTION_IDLE);
  assert(status[0].policy_enabled && !status[0].motion_enabled);
  assert(status[0].policy_generation == 1);
  assert(entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert(ctx.tx_count == before);
  entry->has_target = true;
  entry->motion_enabled = true;
  entry->lifecycle = MOTOR_CONTROL_LIFECYCLE_ACTIVE;
  entry->target_velocity_rad_s = 0.f;
  entry->target_position_rad = entry->measured.position_rad;
  assert(motor_control_copy_statuses(&ctx, status, 1, 123) == 1);
  assert(status[0].execution_state == MOTOR_CONTROL_EXECUTION_HOLDING);
  entry->enable_pending = true;
  assert(motor_control_copy_statuses(&ctx, status, 1, 124) == 1);
  assert(status[0].execution_state == MOTOR_CONTROL_EXECUTION_ENABLING);
  entry->enable_pending = false;
  entry->online = false;
  entry->lifecycle = MOTOR_CONTROL_LIFECYCLE_OFFLINE;
  assert(motor_control_copy_statuses(&ctx, status, 1, 125) == 1);
  assert(status[0].control_lifecycle != MOTOR_CONTROL_CONTROL_LIFECYCLE_ACTIVE);
  assert(status[0].control_lifecycle != MOTOR_CONTROL_CONTROL_LIFECYCLE_FINALIZED);
  entry->online = true;
  entry->unified_fault_code = MOTOR_CONTROL_FAULT_VENDOR;
  assert(motor_control_copy_statuses(&ctx, status, 1, 126) == 1);
  assert(status[0].control_lifecycle != MOTOR_CONTROL_CONTROL_LIFECYCLE_ACTIVE);
}

static void test_command_execution_deadline_is_not_renewed() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  auto s = make_snapshot(1U, 120U);
  s.valid_until_tick_ms = 126U;
  snapshot_add(&s, 5, 0.4f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 125U));
  assert(motor_control_target_valid(&ctx, 0U, 125U));
  assert(!motor_control_target_valid(&ctx, 0U, 126U));
  (void)count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1);
  motor_control_hold_step(&ctx, 126U);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0);
  motor_control_service(&ctx, 126U);
  assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  s.sequence = 2U;
  assert(!motor_control_apply_command_snapshot(&ctx, &s, 127U));
  assert(ctx.last_snapshot_sequence == 1U);
}

static void test_missing_motion_feedback_blocks_snapshot_hold_and_target_valid() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  // 设备可建档，但尚未获得任何真实运动量：其它帧不能替代运动反馈。
  motor_control_entry_t *entry = motor_control_find_entry(&ctx, 5);
  assert(entry != NULL);
  entry->has_measured = false;

  auto s = make_snapshot(1U, 101U);
  snapshot_add(&s, 5, 0.4f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 101U));
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0);
  assert(!motor_control_target_valid(&ctx, 0U, 101U));
  motor_control_hold_step(&ctx, 101U);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0);
}

static void test_aged_motion_feedback_soft_stops_and_requires_explicit_enable() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);

  // 首次目标进入厂商 100ms 使能整定窗；按 CERB 20ms 状态周期持续给反馈，
  // 既维持链路在线，也让真实运动反馈始终新鲜。
  auto s = make_snapshot(1U, 130U);
  snapshot_add(&s, 7, 0.4f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 130U));
  motor_control_service(&ctx, 140U);

  auto fresh = cerb_feedback(7, 158U);
  motor_control_on_raw_frame(&ctx, &fresh);
  s = make_snapshot(2U, 150U);
  snapshot_add(&s, 7, 0.4f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 160U));
  motor_control_service(&ctx, 170U);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);

  fresh = cerb_feedback(7, 188U);
  motor_control_on_raw_frame(&ctx, &fresh);
  s = make_snapshot(3U, 180U);
  snapshot_add(&s, 7, 0.4f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 185U));
  motor_control_service(&ctx, 190U);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);

  fresh = cerb_feedback(7, 228U);
  motor_control_on_raw_frame(&ctx, &fresh);
  s = make_snapshot(4U, 220U);
  snapshot_add(&s, 7, 0.4f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 225U));
  motor_control_service(&ctx, 235U); // 整定 105ms → 到期

  fresh = cerb_feedback(7, 252U);
  motor_control_on_raw_frame(&ctx, &fresh);
  s = make_snapshot(5U, 245U);
  snapshot_add(&s, 7, 0.4f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 250U));
  motor_control_service(&ctx, 260U);
  assert(motor_control_target_valid(&ctx, 0U, 260U));
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 1);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);

  // SDO 只刷新链路 last_rx；真实运动反馈仍停在 252ms，361ms 已过期。
  auto sdo = sdo_read_ack(7, MOTOR_PROTOCOL_PARAM_SLOT_NODE_ID, 7, 361U);
  motor_control_on_raw_frame(&ctx, &sdo);
  assert(entry_of(&ctx, 7)->online);
  assert(entry_of(&ctx, 7)->last_rx_tick_ms == 361U);
  assert(entry_of(&ctx, 7)->last_motion_rx_tick_ms == 252U);

  s = make_snapshot(6U, 361U);
  snapshot_add(&s, 7, 0.5f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 361U));
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0);
  assert(!motor_control_target_valid(&ctx, 0U, 361U));
  motor_control_hold_step(&ctx, 361U);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0);

  motor_control_service(&ctx, 361U);
  assert(entry_of(&ctx, 7)->online);
  assert(entry_of(&ctx, 7)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  assert(!entry_of(&ctx, 7)->has_target);
  assert(!entry_of(&ctx, 7)->motion_authorized);
  assert(!entry_of(&ctx, 7)->policy_enable);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) >= 1);

  // 新反馈+新快照仍不得自动复动。
  fresh = cerb_feedback(7, 370U);
  motor_control_on_raw_frame(&ctx, &fresh);
  s = make_snapshot(7U, 370U);
  snapshot_add(&s, 7, 0.4f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 370U));
  assert(!motor_control_target_valid(&ctx, 0U, 370U));
  motor_control_hold_step(&ctx, 370U);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0);

  // 显式逐电机策略授权后，下一新鲜快照才恢复。
  enable_test_motor(&ctx, 7, 371U);
  fresh = cerb_feedback(7, 380U);
  motor_control_on_raw_frame(&ctx, &fresh);
  s = make_snapshot(8U, 380U);
  snapshot_add(&s, 7, 0.4f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 380U));
  assert(motor_control_target_valid(&ctx, 0U, 380U));
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 1);
}

static void test_runtime_device_parameter_writes_are_retired() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  const motor_protocol_config_kind_t retired[] = {
    MOTOR_PROTOCOL_CONFIG_SET_POSITION_LIMITS, MOTOR_PROTOCOL_CONFIG_SET_VELOCITY_LIMIT,
    MOTOR_PROTOCOL_CONFIG_SET_TORQUE_LIMIT,
    MOTOR_PROTOCOL_CONFIG_SET_SAFETY_PROTECT,
    MOTOR_PROTOCOL_CONFIG_SET_NODE_ID};
  for (const auto kind : retired) {
    motor_protocol_config_request_t request{};
    request.request_id = 100 + kind; request.motor_id = 7; request.kind = kind;
    request.position_limits.min_position_rad = -1; request.position_limits.max_position_rad = 1;
    request.max_velocity_rad_s = 1; request.max_torque_nm = 1;
    request.t_max_raw = 300; request.new_node_id = 8; request.save_slots = 1;
    assert(!motor_control_submit_config(&ctx, &request, 200));
    assert(!entry_of(&ctx, 7)->tx_active);
  }
}

static void disable_for_zero(motor_control_context_t *ctx, uint16_t motor_id) {
  motor_protocol_config_request_t off{};
  off.request_id = 300; off.motor_id = motor_id;
  off.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  assert(motor_control_submit_config(ctx, &off, 109));
}

static void test_set_zero_waits_for_device_ack_and_invalidates_old_feedback() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  disable_for_zero(&ctx, 7);
  const auto before = ctx.entries[0];
  assert(before.has_measured);
  (void)motor_control_take_tx_cancellations(&ctx);
  motor_protocol_config_request_t zero{};
  zero.request_id = 301; zero.motor_id = 7; zero.kind = MOTOR_PROTOCOL_CONFIG_SET_ZERO;
  assert(motor_control_submit_config(&ctx, &zero, 110));
  assert(motor_control_take_tx_cancellations(&ctx) == 0); // 不得取消已排队的安全 P0。
  assert(motor_control_take_zero_tx_cancellations(&ctx) == 1);
  assert(!has_result_event(&ctx, 301, MOTOR_PROTOCOL_CONFIG_OK));
  motor_control_service(&ctx, 111);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  const size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1 && frames[0].can_id == 0x607 && frames[0].data[0] == 0x23);
  assert(frames[0].data[1] == 0x31 && frames[0].data[2] == 0x25 && frames[0].data[4] == 1);
  assert(!ctx.entries[0].has_measured);
  auto enable = zero;
  enable.request_id = 302; enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE; enable.enable = true;
  assert(!motor_control_submit_config(&ctx, &enable, 111));
  assert(has_result_event(&ctx, 302, MOTOR_PROTOCOL_CONFIG_BUSY));
  enable.request_id = 303; enable.kind = MOTOR_PROTOCOL_CONFIG_SET_POLICY;
  enable.policy_generation = 1; enable.kp = 30; enable.kd = 1;
  assert(!motor_control_submit_config(&ctx, &enable, 111));
  assert(has_result_event(&ctx, 303, MOTOR_PROTOCOL_CONFIG_BUSY));
  assert(!ctx.entries[0].policy_enable && !ctx.entries[0].motion_enabled);
  auto old_feedback = cerb_feedback(7, 112);
  motor_control_on_raw_frame(&ctx, &old_feedback);
  auto ack = sdo_write_ack(7, 0x2531, 0, 113);
  motor_control_on_raw_frame(&ctx, &ack);
  assert(has_result_event(&ctx, 301, MOTOR_PROTOCOL_CONFIG_OK));
  const auto &entry = ctx.entries[0];
  assert(!entry.tx_active && !entry.has_measured && !entry.has_target && !entry.fresh_target_pending);
  assert(!entry.policy_enable && !entry.motion_enabled && !entry.motion_authorized);
  assert(entry.record_valid == before.record_valid && entry.record_dirty_slots == before.record_dirty_slots);
  assert(memcmp(entry.record_raw, before.record_raw, sizeof(entry.record_raw)) == 0);
  motor_control_motion_state_t state{};
  assert(motor_control_copy_motion_states(&ctx, &state, 1, 114) == 1);
  assert(!std::isfinite(state.position_rad));
  auto fresh = cerb_feedback(7, 115);
  motor_control_on_raw_frame(&ctx, &fresh);
  assert(motor_control_copy_motion_states(&ctx, &state, 1, 115) == 1);
  assert(std::isfinite(state.position_rad));
  motor_control_hold_step(&ctx, 115);
  assert(flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) == 0);
}

static void test_set_zero_rejects_active_pending_unbound_offline_and_busy() {
  for (unsigned mode = 0; mode < 11; ++mode) {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
    disable_for_zero(&ctx, 7);
    auto &entry = ctx.entries[0];
    switch (mode) {
      case 0: entry.online = false; break;
      case 1: entry.profile = nullptr; break;
      case 2: entry.lifecycle = MOTOR_CONTROL_LIFECYCLE_ACTIVE; break;
      case 3: entry.lifecycle = MOTOR_CONTROL_LIFECYCLE_SAFE_STOP; break;
      case 4: entry.policy_enable = true; break;
      case 5: entry.motion_enabled = true; break;
      case 6: entry.enable_pending = true; break;
      case 7: entry.motion_authorized = true; break;
      case 8: entry.has_target = true; break;
      case 9: entry.p0_pending = true; break;
      case 10: entry.tx_active = true; break;
    }
    motor_protocol_config_request_t zero{};
    zero.request_id = 301; zero.motor_id = 7; zero.kind = MOTOR_PROTOCOL_CONFIG_SET_ZERO;
    assert(!motor_control_submit_config(&ctx, &zero, 110));
    assert(!has_result_event(&ctx, 301, MOTOR_PROTOCOL_CONFIG_OK));
    motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
    assert(flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) == 0);
  }
}

static void test_set_zero_timeout_and_unsupported_never_enable_or_save() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  disable_for_zero(&ctx, 7);
  motor_protocol_config_request_t zero{};
  zero.request_id = 301; zero.motor_id = 7; zero.kind = MOTOR_PROTOCOL_CONFIG_SET_ZERO;
  assert(motor_control_submit_config(&ctx, &zero, 110));
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  size_t zero_frames = 0;
  for (uint32_t tick = 111; tick < 500; ++tick) {
    auto feedback = cerb_feedback(7, tick);
    motor_control_on_raw_frame(&ctx, &feedback);
    motor_control_service(&ctx, tick);
    assert(ctx.tx_count <= 1); // 模拟下游阻塞：命令一直不出队，不能再追加副本。
    if (tick == 111) {
      zero_frames = ctx.tx_count;
      assert(ctx.tx_pending[0].can_id == 0x607 && ctx.tx_pending[0].data[1] == 0x31);
    }
  }
  assert(has_result_event(&ctx, 301, MOTOR_PROTOCOL_CONFIG_TIMEOUT));
  assert(zero_frames == 1);
  assert(flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) == 0); // 终结后不能晚发。
  assert(!ctx.entries[0].policy_enable && !ctx.entries[0].motion_enabled);
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 7, "vaxor_2550", 100);
  disable_for_zero(&ctx, 7);
  // Vaxor 支持 SET_ZERO：发 0x502+4n {0, 1, 0, ...} 并等待 0x702+4n 位置归零确认。
  assert(motor_control_submit_config(&ctx, &zero, 110));
  motor_control_service(&ctx, 111);
  assert(flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) == 1);
  assert(frames[0].can_id == 0x502U + 4U * 7U && frames[0].size == 8U && !frames[0].is_fd);
  assert(frames[0].data[0] == 0U && frames[0].data[1] == 1U && frames[0].data[2] == 0U);
  // 未归零的状态帧不触发完成。
  const motor_protocol_model_profile_t *vp = ctx.entries[0].profile;
  motor_protocol_joint_state_t nonzero_wire = {1.0 * vp->gear_ratio, 0.0, 0.0};
  uint8_t nonzero_data[20];
  motor_protocol_pack_vaxor_status(7, &nonzero_wire, 48.0, 0U, 1U, 0U, 0U, 1U, nonzero_data);
  auto nonzero_st = raw_frame(0, motor_protocol_vaxor_status_id(7), 20, nonzero_data, 115);
  motor_control_on_raw_frame(&ctx, &nonzero_st);
  assert(!has_result_event(&ctx, 301, MOTOR_PROTOCOL_CONFIG_OK));
  // 归零后的 20B 状态帧确认完成，保持失能。
  auto zeroed_st = vaxor_status(7, 0, 120);
  motor_control_on_raw_frame(&ctx, &zeroed_st);
  assert(has_result_event(&ctx, 301, MOTOR_PROTOCOL_CONFIG_OK));
  assert(!ctx.entries[0].tx_active && !ctx.entries[0].policy_enable && !ctx.entries[0].motion_enabled);

  // Vaxor 设零超时：一直未归零则在 500ms 后超时，绝不使能。
  zero.request_id = 302;
  assert(motor_control_submit_config(&ctx, &zero, 200));
  motor_control_service(&ctx, 201);
  assert(flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) == 1);
  for (uint32_t tick = 220; tick <= 720; tick += 20) {
    auto st = raw_frame(0, motor_protocol_vaxor_status_id(7), 20, nonzero_data, tick);
    motor_control_on_raw_frame(&ctx, &st);
    motor_control_service(&ctx, tick);
  }
  assert(has_result_event(&ctx, 302, MOTOR_PROTOCOL_CONFIG_TIMEOUT));
  assert(!ctx.entries[0].tx_active && !ctx.entries[0].policy_enable && !ctx.entries[0].motion_enabled);

  // Vaxor 不支持的配置命令（如 CLEAR_FAULT）仍应返回 UNSUPPORTED。
  motor_protocol_config_request_t clear{};
  clear.request_id = 303; clear.motor_id = 7;
  clear.kind = MOTOR_PROTOCOL_CONFIG_CLEAR_FAULT;
  assert(motor_control_submit_config(&ctx, &clear, 740));
  assert(has_result_event(&ctx, 303, MOTOR_PROTOCOL_CONFIG_UNSUPPORTED));
  assert(!ctx.entries[0].tx_active && !ctx.entries[0].policy_enable);
}

static void test_driver_direction_and_save_require_idle_and_block_enable() {
  for (auto kind : {MOTOR_PROTOCOL_CONFIG_SET_DIRECTION, MOTOR_PROTOCOL_CONFIG_SAVE_DEVICE_FLASH}) {
    for (unsigned mode = 0; mode < 13; ++mode) {
      motor_control_context_t ctx;
      motor_control_init(&ctx, g_adapters, 2);
      bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
      disable_for_zero(&ctx, 7);
      auto &e = ctx.entries[0];
      switch (mode) {
        case 1: e.online = false; break;
        case 2: e.policy_enable = true; break;
        case 3: e.motion_enabled = true; break;
        case 4: e.enable_pending = true; break;
        case 5: e.motion_authorized = true; break;
        case 6: e.has_target = true; break;
        case 7: e.tx_active = true; break;
        case 8: e.p0_pending = true; break;
        case 9: e.profile = nullptr; break;
        case 10: e.lifecycle = MOTOR_CONTROL_LIFECYCLE_ACTIVE; break;
        case 11: e.lifecycle = MOTOR_CONTROL_LIFECYCLE_ACTIVE; break;
        case 12: e.fresh_target_pending = true; break;
      }
      motor_protocol_config_request_t r{};
      r.request_id = 901; r.motor_id = 7; r.kind = kind;
      r.direction_raw = 1; r.save_slots = MOTOR_PROTOCOL_PARAM_SAVE_SLOTS_MASK;
      assert(motor_control_submit_config(&ctx, &r, 110) == (mode == 0));
      if (mode) continue;
      assert(e.tx_active);
      motor_protocol_config_request_t enable{};
      enable.request_id = 902; enable.motor_id = 7;
      enable.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE; enable.enable = true;
      assert(!motor_control_submit_config(&ctx, &enable, 111));
      enable.kind = MOTOR_PROTOCOL_CONFIG_SET_POLICY;
      enable.policy_generation = e.policy_generation + 1;
      assert(!motor_control_submit_config(&ctx, &enable, 111));
      // Coordinator 可先超时；只要 RT 设备事务仍在，使能仍须被拒。
      assert(e.tx_active && !e.policy_enable);
      if (kind == MOTOR_PROTOCOL_CONFIG_SAVE_DEVICE_FLASH) {
        e.record_dirty_slots = 0x3f;
        motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
        unsigned saves = 0U;
        uint8_t save_codes = 0U;
        const unsigned ticks[] = {112U, 612U, 1112U, 1612U};
        for (unsigned tick : ticks) {
          motor_protocol_raw_frame_t fb = cerb_feedback(7, tick);
          motor_control_on_raw_frame(&ctx, &fb);
          motor_control_config_step(&ctx, tick);
          const size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
          for (size_t i = 0; i < n; ++i) {
            assert(frames[i].can_id == 0x607U && frames[i].data[0] == 0x23U &&
                frames[i].data[1] == 0x39U && frames[i].data[2] == 0x25U);
            save_codes |= (uint8_t)(1U << frames[i].data[4]);
            ++saves;
          }
        }
        assert(!e.tx_active && e.record_dirty_slots == 0x3f);
        assert(saves == 3U && save_codes == (uint8_t)0x16U);
        assert(has_result_event(&ctx, 901, MOTOR_PROTOCOL_CONFIG_OK));
      }
    }
  }
}

// 厂家准入按适配器能力标志（MOTOR_PROTOCOL_ADAPTER_CAP_SCALE_GATED_MOTION）判断，
// 不依赖指针身份；移除该能力位的副本不再继承 CERB 标度门禁。
static void test_vendor_admission_preserves_pointer_identity() {
  motor_protocol_adapter_t cerb_uncapped = motor_protocol_cerb_adapter;
  cerb_uncapped.adapter_caps &= ~(MOTOR_PROTOCOL_ADAPTER_CAP_SCALE_GATED_MOTION |
                                  MOTOR_PROTOCOL_ADAPTER_CAP_DRIVER_CONFIG);
  const motor_protocol_adapter_t *adapters[] = {
      &motor_protocol_cerb_adapter, &motor_protocol_vaxor_adapter,
      &g_mock_adapter, &cerb_uncapped, nullptr};
  assert(!motor_control_dev_params_allow_motion(nullptr));
  for (const auto *adapter : adapters) {
    for (unsigned state = 0; state < 3; ++state) {
      motor_control_entry_t entry{};
      entry.adapter = adapter;
      entry.dev_raw_present = state == 0 ? 0U :
          (uint16_t)((1U << MOTOR_PROTOCOL_PARAM_SLOT_T_MAX) |
                     (1U << MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX) |
                     (1U << MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX) |
                     (1U << MOTOR_PROTOCOL_PARAM_SLOT_P_MAX) |
                     (1U << MOTOR_PROTOCOL_PARAM_SLOT_V_MAX));
      entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] = state == 1 ? 0U : 300U;
      entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] = 50000U;
      entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX] = 500U;
      entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX] = 1250U;
      entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX] = 3000U;
      const bool requires_scales = adapter != nullptr &&
          (adapter->adapter_caps & MOTOR_PROTOCOL_ADAPTER_CAP_SCALE_GATED_MOTION) != 0U;
      const bool allowed = !requires_scales || state == 2;
      assert(motor_control_dev_params_allow_motion(&entry) == allowed);
      motor_control_context_t ctx;
      motor_control_init(&ctx, g_adapters, 2);
      bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
      disable_for_zero(&ctx, 7);
      auto &bound = ctx.entries[0];
      bound.adapter = adapter;
      // 夹具会补 5 标度，必须在夹具之后覆盖，才真正验证缺位和零值。
      bound.dev_raw_present = entry.dev_raw_present;
      bound.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] =
          entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX];
      bound.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] =
          entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX];
      bound.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX] =
          entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX];
      bound.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX] =
          entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX];
      bound.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX] =
          entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX];
      motor_protocol_config_request_t policy{};
      policy.request_id = 919; policy.motor_id = 7;
      policy.kind = MOTOR_PROTOCOL_CONFIG_SET_POLICY; policy.enable = true;
      policy.policy_generation = bound.policy_generation + 1;
      const auto rejected = ctx.config_rejected_count;
      assert(motor_control_submit_config(&ctx, &policy, 110) == allowed);
      assert(ctx.config_rejected_count == rejected + (allowed ? 0U : 1U));
      assert(has_result_event(&ctx, 919, allowed ? MOTOR_PROTOCOL_CONFIG_OK :
          MOTOR_PROTOCOL_CONFIG_INVALID));
      if (!allowed) assert(bound.last_failure_reason == MOTOR_CONTROL_FAULT_DEV_PARAM);
    }
    for (auto kind : {MOTOR_PROTOCOL_CONFIG_SET_DIRECTION,
        MOTOR_PROTOCOL_CONFIG_SAVE_DEVICE_FLASH}) {
      // 非法值优先于忙，忙优先于厂家门禁。
      for (unsigned mode = 0; mode < 3; ++mode) {
        motor_control_context_t ctx;
        motor_control_init(&ctx, g_adapters, 2);
        bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
        disable_for_zero(&ctx, 7);
        ctx.entries[0].adapter = adapter;
        ctx.entries[0].tx_active = mode != 0;
        motor_protocol_config_request_t request{};
        request.request_id = 920; request.motor_id = 7; request.kind = kind;
        request.direction_raw = mode == 2 ? 2U : 1U;
        request.save_slots = mode == 2 ? 0U : MOTOR_PROTOCOL_PARAM_SAVE_SLOTS_MASK;
        const auto rejected = ctx.config_rejected_count;
        const bool accepted = mode == 0 && adapter == &motor_protocol_cerb_adapter;
        assert(motor_control_submit_config(&ctx, &request, 110) == accepted);
        assert(ctx.config_rejected_count == rejected + (accepted ? 0U : 1U));
        if (!accepted) {
          assert(has_result_event(&ctx, 920, mode == 1 ?
              MOTOR_PROTOCOL_CONFIG_BUSY : MOTOR_PROTOCOL_CONFIG_INVALID));
        }
      }
    }
  }
}

static void test_driver_direction_value_whitelist_and_cerb_only() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  disable_for_zero(&ctx, 7);
  motor_protocol_config_request_t r{};
  r.request_id = 910; r.motor_id = 7;
  r.kind = MOTOR_PROTOCOL_CONFIG_SET_DIRECTION;
  for (uint32_t raw : {2U, 0xFFFFFFFFU}) {
    r.direction_raw = raw;
    assert(!motor_control_submit_config(&ctx, &r, 110));
    assert(!ctx.entries[0].tx_active);
  }
  r.kind = MOTOR_PROTOCOL_CONFIG_SAVE_DEVICE_FLASH;
  for (uint16_t mask : {(uint16_t)0U, (uint16_t)1U,
      (uint16_t)(MOTOR_PROTOCOL_PARAM_SAVE_SLOTS_MASK |
      (1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION))}) {
    r.save_slots = mask;
    assert(!motor_control_submit_config(&ctx, &r, 110));
    assert(!ctx.entries[0].tx_active);
  }

  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 7, "vaxor_2550", 100);
  disable_for_zero(&ctx, 7);
  r.kind = MOTOR_PROTOCOL_CONFIG_SET_DIRECTION; r.direction_raw = 1;
  assert(!motor_control_submit_config(&ctx, &r, 110));
  r.kind = MOTOR_PROTOCOL_CONFIG_SAVE_DEVICE_FLASH;
  r.save_slots = MOTOR_PROTOCOL_PARAM_SAVE_SLOTS_MASK;
  assert(!motor_control_submit_config(&ctx, &r, 111));
  assert(!ctx.entries[0].tx_active);
}

static void test_driver_direction_write_verifies_and_marks_record_dirty() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  disable_for_zero(&ctx, 7);
  auto &entry = ctx.entries[0];
  const uint8_t direction_bit =
      (uint8_t)(1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION);
  entry.record_dirty_slots = 0U;

  motor_protocol_config_request_t r{};
  r.request_id = 920; r.motor_id = 7;
  r.kind = MOTOR_PROTOCOL_CONFIG_SET_DIRECTION; r.direction_raw = 1;
  assert(motor_control_submit_config(&ctx, &r, 110));
  assert(entry.tx_active && entry.tx_kind == MOTOR_PROTOCOL_CONFIG_SET_DIRECTION);

  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  motor_control_service(&ctx, 111);
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U && frames[0].can_id == 0x607U &&
      frames[0].data[0] == 0x23U && frames[0].data[1] == 0x41U &&
      frames[0].data[2] == 0x25U && frames[0].data[4] == 1U);
  auto write_ack = sdo_write_ack(7, 0x2541U, 0U, 112);
  motor_control_on_raw_frame(&ctx, &write_ack);
  motor_control_service(&ctx, 113);
  n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U && frames[0].can_id == 0x607U &&
      frames[0].data[0] == 0x40U && frames[0].data[1] == 0x41U &&
      frames[0].data[2] == 0x25U);
  auto read_ack = sdo_read_ack(7, MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION, 1U, 114);
  motor_control_on_raw_frame(&ctx, &read_ack);
  motor_control_service(&ctx, 115);
  assert(!entry.tx_active);
  assert(entry.dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION] == 1U);
  assert(entry.record_raw[MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION] == 1U);
  assert((entry.record_dirty_slots & direction_bit) != 0U);
  assert(has_result_event(&ctx, 920, MOTOR_PROTOCOL_CONFIG_OK));
}

static double unpack_cerb_mit_pos(const uint8_t *data) {
  const uint16_t raw = (uint16_t)(((uint16_t)data[1] << 8U) | data[2]);
  return ((double)raw / 65535.0 * 2.0 - 1.0) * 3.14;
}

static double unpack_cerb_mit_vel(const uint8_t *data) {
  const uint16_t raw = (uint16_t)(((uint16_t)data[3] << 4U) | ((uint16_t)data[4] >> 4U));
  return ((double)raw / 4095.0 * 2.0 - 1.0) * 3.14;
}

static double unpack_cerb_mit_kd(const uint8_t *data) {
  const uint16_t raw = (uint16_t)(((uint16_t)data[6] << 4U) | ((uint16_t)data[7] >> 4U));
  return (double)raw / 4095.0 * 500.0;
}

static motor_protocol_raw_frame_t cerb_feedback_vel(uint16_t node, uint32_t tick,
    int16_t motor_rpm) {
  motor_protocol_raw_frame_t f = cerb_feedback(node, tick);
  f.data[2] = (uint8_t)(((uint16_t)motor_rpm >> 8U) & 0xFFU);
  f.data[3] = (uint8_t)((uint16_t)motor_rpm & 0xFFU);
  return f;
}

static void test_impedance_limit_deducts_damping_and_caps_kd() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r48_101", 100);
  uint32_t t = 150U;
  motor_protocol_raw_frame_t fb0 = cerb_feedback_vel(7, t, 0);
  motor_control_on_raw_frame(&ctx, &fb0);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}

  motor_control_policy_snapshot_t pol = {};
  pol.received_tick_ms = t;
  pol.request_id = 712U;
  pol.policy_generation = 2U;
  pol.target_count = 1U;
  pol.targets[0] = {7U, true, 30.0f, 1.0f, true, 2.0f};
  assert(motor_control_apply_policy(&ctx, &pol, t));

  motor_control_command_snapshot_t s0 = make_snapshot(1U, t + 1U);
  snapshot_add(&s0, 7U, 0.2f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s0, t + 2U));
  for (uint32_t dt = 20U; dt <= 120U; dt += 20U) {
    motor_protocol_raw_frame_t fb_settle = cerb_feedback_vel(7, t + dt, 0);
    motor_control_on_raw_frame(&ctx, &fb_settle);
    motor_control_service(&ctx, t + dt);
  }
  t += 120U;
  assert(!entry_of(&ctx, 7)->enable_pending);
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}

  auto run_vel = [&](uint32_t seq, int16_t rpm, double expected_dq, double expected_kd) {
    t += 20U;
    motor_protocol_raw_frame_t fb = cerb_feedback_vel(7, t, rpm);
    motor_control_on_raw_frame(&ctx, &fb);
    motor_control_command_snapshot_t snap = make_snapshot(seq, t + 2U);
    snapshot_add(&snap, 7U, 1.5f, 0.0f, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &snap, t + 5U));
    while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}
    t += 25U;
    fb = cerb_feedback_vel(7, t, rpm);
    motor_control_on_raw_frame(&ctx, &fb);
    motor_control_hold_step(&ctx, t);
    const size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
    bool found = false;
    const double q_meas = (double)entry_of(&ctx, 7)->measured.position_rad;
    for (size_t i = 0; i < n; ++i) {
      if (frames[i].can_id == (0x110U | 7U) && frames[i].size == 12U) {
        assert(fabs(unpack_cerb_mit_pos(frames[i].data) - (q_meas + expected_dq)) < 0.003);
        assert(fabs(unpack_cerb_mit_kd(frames[i].data) - expected_kd) < 0.15);
        found = true;
      }
    }
    assert(found);
    assert((entry_of(&ctx, 7)->limit_flags & MOTOR_PROTOCOL_LIMIT_SPRING) != 0U);
  };

  // -964 rpm ~= -1.0 rad/s (pushing away from target) -> tau_damp=+1.0 -> spring budget=1.0 Nm
  run_vel(2U, -964, 1.0 / 30.0, 1.0);
  // -3858 rpm ~= -4.0 rad/s (tau_damp=+4.0 > 2.0) -> 0 spring, kd capped to 2.0/4.0 = 0.5
  run_vel(3U, -3858, 0.0, 0.5);
  // +964 rpm ~= +1.0 rad/s (retreating towards target) -> spring budget stays 2.0 Nm, kd=1.0
  run_vel(4U, 964, 2.0 / 30.0, 1.0);
}

static void test_spring_torque_limit_suppresses_pushing_velocity() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r48_101", 100);
  uint32_t t = 150U;
  motor_protocol_raw_frame_t fb0 = cerb_feedback(7, t);
  motor_control_on_raw_frame(&ctx, &fb0);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}

  motor_control_policy_snapshot_t pol = {};
  pol.received_tick_ms = t;
  pol.request_id = 711U;
  pol.policy_generation = 2U;
  pol.target_count = 1U;
  pol.targets[0] = {7U, true, 30.0f, 1.0f, true, 4.0f};
  assert(motor_control_apply_policy(&ctx, &pol, t));

  motor_control_command_snapshot_t s0 = make_snapshot(1U, t + 1U);
  snapshot_add(&s0, 7U, 0.2f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s0, t + 2U));
  for (uint32_t dt = 20U; dt <= 120U; dt += 20U) {
    motor_protocol_raw_frame_t fb_settle = cerb_feedback(7, t + dt);
    motor_control_on_raw_frame(&ctx, &fb_settle);
    motor_control_service(&ctx, t + dt);
  }
  t += 120U;
  assert(!entry_of(&ctx, 7)->enable_pending);
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}

  const float q_meas = (float)entry_of(&ctx, 7)->measured.position_rad;
  const double expected_hi = (double)q_meas + 4.0 / 30.0;
  const double expected_lo = (double)q_meas - 4.0 / 30.0;

  auto run_case = [&](uint32_t seq, float pos, float vel, double expected_pos,
                      double expected_vel, bool expect_clamp) {
    t += 20U;
    motor_protocol_raw_frame_t fb = cerb_feedback_vel(7, t, 0);
    motor_control_on_raw_frame(&ctx, &fb);
    motor_control_command_snapshot_t snap = make_snapshot(seq, t + 2U);
    snapshot_add(&snap, 7U, pos, vel, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &snap, t + 5U));
    while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}
    t += 25U;
    fb = cerb_feedback_vel(7, t, 0);
    motor_control_on_raw_frame(&ctx, &fb);
    motor_control_hold_step(&ctx, t);
    const size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
    bool found = false;
    for (size_t i = 0; i < n; ++i) {
      if (frames[i].can_id == (0x110U | 7U) && frames[i].size == 12U) {
        assert(fabs(unpack_cerb_mit_pos(frames[i].data) - expected_pos) < 0.002);
        assert(fabs(unpack_cerb_mit_vel(frames[i].data) - expected_vel) < 0.01);
        found = true;
      }
    }
    assert(found);
    if (expect_clamp) {
      assert((entry_of(&ctx, 7)->limit_flags & MOTOR_PROTOCOL_LIMIT_SPRING) != 0U);
    } else {
      assert((entry_of(&ctx, 7)->limit_flags & MOTOR_PROTOCOL_LIMIT_SPRING) == 0U);
    }
  };

  // Case 1: positive clamp + pushing velocity (+2.0) -> velocity zeroed, internal target kept
  run_case(2U, 1.5f, 2.0f, expected_hi, 0.0, true);
  assert(fabsf(entry_of(&ctx, 7)->target_velocity_rad_s - 2.0f) < 1e-5f);
  // Case 2: positive clamp + retreating velocity (-1.0) -> preserved
  run_case(3U, 1.5f, -1.0f, expected_hi, -1.0, true);
  // Case 3: negative clamp + pushing velocity (-2.0) -> velocity zeroed
  run_case(4U, -1.5f, -2.0f, expected_lo, 0.0, true);
  // Case 4: negative clamp + retreating velocity (+1.0) -> preserved
  run_case(5U, -1.5f, 1.0f, expected_lo, 1.0, true);
  // Case 5: inside linear window -> velocity preserved, flag cleared
  run_case(6U, q_meas + 0.05f, 1.5f, (double)q_meas + 0.05, 1.5, false);
}

static void test_spring_torque_limit_directional_rebound_and_keep() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  // CERB R48-101（peak=11 Nm, default_kp=30）
  bring_cerb_to_ready(&ctx, 7, "cerb_r48_101", 100);
  uint32_t t = 150U;
  motor_protocol_raw_frame_t fb0 = cerb_feedback(7, t);
  motor_control_on_raw_frame(&ctx, &fb0);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}

  // 1) 下发独立弹簧上限 8.0 Nm（kp=30, kd=1），并等待 CERB 100ms 使能整定窗结束
  motor_control_policy_snapshot_t p1 = {};
  p1.received_tick_ms = t;
  p1.request_id = 701U;
  p1.policy_generation = 2U;
  p1.target_count = 1U;
  p1.targets[0] = {7U, true, 30.0f, 1.0f, true, 8.0f};
  assert(motor_control_apply_policy(&ctx, &p1, t));
  assert(fabsf(entry_of(&ctx, 7)->max_spring_torque_nm - 8.0f) < 1e-5f);
  motor_control_command_snapshot_t s0 = make_snapshot(1U, t + 1U);
  snapshot_add(&s0, 7U, 0.25f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s0, t + 2U));
  for (uint32_t dt = 20U; dt <= 120U; dt += 20U) {
    motor_protocol_raw_frame_t fb_settle = cerb_feedback(7, t + dt);
    motor_control_on_raw_frame(&ctx, &fb_settle);
    motor_control_service(&ctx, t + dt);
  }
  t += 120U;
  assert(!entry_of(&ctx, 7)->enable_pending);
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}

  // 非法负值 (-2.0) 被拒
  motor_control_policy_snapshot_t p_bad = p1;
  p_bad.request_id = 702U;
  p_bad.policy_generation = 3U;
  p_bad.targets[0].max_spring_torque_nm = -2.0f;
  assert(!motor_control_apply_policy(&ctx, &p_bad, t));

  // 线性区：q_meas = 10° (~0.17453 rad), 目标 0.25 rad (偏差 ~0.075 rad -> 2.26 Nm < 8 Nm)
  t += 10U;
  fb0 = cerb_feedback(7, t);
  motor_control_on_raw_frame(&ctx, &fb0);
  const float q_meas = (float)entry_of(&ctx, 7)->measured.position_rad;
  motor_control_command_snapshot_t s1 = make_snapshot(2U, t + 2U);
  snapshot_add(&s1, 7U, 0.25f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s1, t + 5U));
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  bool found = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].can_id == (0x110U | 7U) && frames[i].size == 12U) {
      assert(fabs(unpack_cerb_mit_pos(frames[i].data) - 0.25) < 0.002);
      found = true;
    }
  }
  assert(found);
  assert((entry_of(&ctx, 7)->limit_flags & MOTOR_PROTOCOL_LIMIT_SPRING) == 0U);

  // 2) 非对称预算验证：tau_ff = +6.0 Nm（R48 peak = 11 Nm, cap = 8 Nm）
  //    正向预算 = min(8, 11 - 6) = 5 Nm -> dq_pos = 5/30 = 0.16667 rad
  //    负向预算 = min(8, 11 + 6) = 8 Nm -> dq_neg = 8/30 = 0.26667 rad
  t += 25U;
  motor_protocol_raw_frame_t fb = cerb_feedback(7, t);
  motor_control_on_raw_frame(&ctx, &fb);
  motor_control_command_snapshot_t s2 = make_snapshot(3U, t + 2U);
  snapshot_add(&s2, 7U, 1.5f, 0.0f, 6.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, t + 5U));
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}
  // 推进 20ms 让线性插值到达 target=1.5f，再由 hold_step 发帧
  t += 25U;
  fb = cerb_feedback(7, t);
  motor_control_on_raw_frame(&ctx, &fb);
  motor_control_hold_step(&ctx, t);
  n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  found = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].can_id == (0x110U | 7U) && frames[i].size == 12U) {
      const double expected_hi = (double)q_meas + 5.0 / 30.0;
      assert(fabs(unpack_cerb_mit_pos(frames[i].data) - expected_hi) < 0.002);
      found = true;
    }
  }
  assert(found);
  assert((entry_of(&ctx, 7)->limit_flags & MOTOR_PROTOCOL_LIMIT_SPRING) != 0U);
  // 回弹不变性：内部 target_position_rad 保持 1.5f 不被改写
  assert(fabsf(entry_of(&ctx, 7)->target_position_rad - 1.5f) < 1e-5f);

  // 负向超限验证：目标 -1.5 rad，同一 tau_ff=+6.0 Nm，负向预算 8 Nm（静态零速）
  t += 20U;
  fb = cerb_feedback_vel(7, t, 0);
  motor_control_on_raw_frame(&ctx, &fb);
  motor_control_command_snapshot_t s3 = make_snapshot(4U, t + 2U);
  snapshot_add(&s3, 7U, -1.5f, 0.0f, 6.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s3, t + 5U));
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}
  t += 25U;
  fb = cerb_feedback_vel(7, t, 0);
  motor_control_on_raw_frame(&ctx, &fb);
  motor_control_hold_step(&ctx, t);
  n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  found = false;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].can_id == (0x110U | 7U) && frames[i].size == 12U) {
      const double expected_lo = (double)q_meas - 8.0 / 30.0;
      assert(fabs(unpack_cerb_mit_pos(frames[i].data) - expected_lo) < 0.002);
      found = true;
    }
  }
  assert(found);

  // 3) KEEP (-1.0f) 保留已有上限：切零重力 kp=0 再切回 kp=30 时不丢失 8.0 Nm
  t += 20U;
  motor_control_policy_snapshot_t p_grav = {};
  p_grav.received_tick_ms = t;
  p_grav.request_id = 703U;
  p_grav.policy_generation = 3U;
  p_grav.target_count = 1U;
  p_grav.targets[0] = {7U, true, 0.0f, 0.3f, true, MOTOR_CONTROL_SPRING_TORQUE_KEEP};
  assert(motor_control_apply_policy(&ctx, &p_grav, t));
  assert(fabsf(entry_of(&ctx, 7)->max_spring_torque_nm - 8.0f) < 1e-5f);

  // 零重力 (kp=0) 下不钳制位置也不置位 LIMIT_SPRING
  fb = cerb_feedback(7, t);
  motor_control_on_raw_frame(&ctx, &fb);
  motor_control_command_snapshot_t s4 = make_snapshot(5U, t + 2U);
  snapshot_add(&s4, 7U, -1.5f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s4, t + 5U));
  assert((entry_of(&ctx, 7)->limit_flags & MOTOR_PROTOCOL_LIMIT_SPRING) == 0U);
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}

  // 切回默认刚度并传入 KEEP，上限仍在，且传 0 可清除上限
  motor_control_policy_snapshot_t p_rest = p_grav;
  p_rest.request_id = 704U;
  p_rest.policy_generation = 4U;
  p_rest.targets[0].kp = 30.0f;
  assert(motor_control_apply_policy(&ctx, &p_rest, t + 6U));
  assert(fabsf(entry_of(&ctx, 7)->max_spring_torque_nm - 8.0f) < 1e-5f);
  p_rest.request_id = 705U;
  p_rest.policy_generation = 5U;
  p_rest.targets[0].max_spring_torque_nm = 0.0f;
  assert(motor_control_apply_policy(&ctx, &p_rest, t + 7U));
  assert(entry_of(&ctx, 7)->max_spring_torque_nm == 0.0f);
}

static void test_vaxor_spring_torque_limit_converts_protocol_kp() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}

  motor_control_policy_snapshot_t p = {};
  p.received_tick_ms = 200U;
  p.request_id = 801U;
  p.policy_generation = 2U;
  p.target_count = 1U;
  // vaxor_2550 default kp=0.008 -> kp_joint = (0.008/0.001115)*50*(0.042*50*0.65) ≈ 489.686 Nm/rad
  p.targets[0] = {5U, true, 0.008f, 1.0f, true, 1.0f};
  assert(motor_control_apply_policy(&ctx, &p, 200U));

  motor_protocol_raw_frame_t fb = vaxor_reply(5, 0.0, 0.0, 0.0, 202U);
  motor_control_on_raw_frame(&ctx, &fb);
  motor_control_command_snapshot_t s = make_snapshot(1U, 203U);
  snapshot_add(&s, 5U, 1.0f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 205U));

  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  bool found = false;
  const double kp_joint = (0.008 / 0.001115) * 50.0 * (0.042 * 50.0 * 0.65);
  const double expected_motor_rad = (1.0 / kp_joint) * 50.0;
  for (size_t i = 0; i < n; ++i) {
    if (frames[i].size == 12U &&
        frames[i].can_id == motor_protocol_vaxor_command_id(5)) {
      motor_protocol_joint_command_t wire = {};
      assert(motor_protocol_unpack_vaxor_command(frames[i].data, 12, &wire));
      assert(fabs(wire.position - expected_motor_rad) < 0.002);
      found = true;
    }
  }
  assert(found);
  assert((entry_of(&ctx, 5)->limit_flags & MOTOR_PROTOCOL_LIMIT_SPRING) != 0U);
}

static void test_driver_kp_kd_max_write_verifies_updates_mit_and_rejects_invalid() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  motor_protocol_config_request_t off{};
  off.request_id = 600U; off.motor_id = 7U; off.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  assert(motor_control_submit_config(&ctx, &off, 140U));

  // Reject out-of-range values
  motor_protocol_config_request_t bad{};
  bad.request_id = 601U; bad.motor_id = 7U; bad.kind = MOTOR_PROTOCOL_CONFIG_SET_KP_MAX;
  bad.kp_max_raw = 0U;
  assert(!motor_control_submit_config(&ctx, &bad, 141U));
  bad.request_id = 602U; bad.kp_max_raw = 16777216U;
  assert(!motor_control_submit_config(&ctx, &bad, 142U));
  bad.request_id = 603U; bad.kind = MOTOR_PROTOCOL_CONFIG_SET_KD_MAX; bad.kd_max_raw = 0U;
  assert(!motor_control_submit_config(&ctx, &bad, 143U));

  // Write Kp_max = 1000
  motor_protocol_config_request_t set_kp{};
  set_kp.request_id = 604U; set_kp.motor_id = 7U;
  set_kp.kind = MOTOR_PROTOCOL_CONFIG_SET_KP_MAX; set_kp.kp_max_raw = 1000U;
  assert(motor_control_submit_config(&ctx, &set_kp, 150U));
  // Busy / config tx blocks enable
  motor_protocol_config_request_t en{};
  en.request_id = 605U; en.motor_id = 7U; en.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE; en.enable = true;
  assert(!motor_control_submit_config(&ctx, &en, 151U));
  motor_control_service(&ctx, 152U);
  motor_protocol_tx_frame_t tx[8];
  (void)flush_tx(&ctx, tx, 8U);
  auto wack = sdo_write_ack(7U, 0x2544U, 0U, 153U);
  motor_control_on_raw_frame(&ctx, &wack);
  motor_control_service(&ctx, 154U);
  (void)flush_tx(&ctx, tx, 8U);
  uint8_t rp[8] = {0x43U, 0x44U, 0x25U, 0U, 0xE8U, 0x03U, 0U, 0U};
  auto rack = raw_frame(0, 0x587U, 8, rp, 155U); rack.is_fd = false;
  motor_control_on_raw_frame(&ctx, &rack);
  assert(has_result_event(&ctx, 604U, MOTOR_PROTOCOL_CONFIG_OK));
  const motor_control_param_view_t *v = view_of(&ctx, 7U);
  assert(v->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] == 1000U);
  assert(v->record_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] == 1000U);
  assert(v->dev_si[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] == 1000.0f);

  // Write Kd_max = 200
  motor_protocol_config_request_t set_kd{};
  set_kd.request_id = 606U; set_kd.motor_id = 7U;
  set_kd.kind = MOTOR_PROTOCOL_CONFIG_SET_KD_MAX; set_kd.kd_max_raw = 200U;
  assert(motor_control_submit_config(&ctx, &set_kd, 160U));
  motor_control_service(&ctx, 161U);
  (void)flush_tx(&ctx, tx, 8U);
  wack = sdo_write_ack(7U, 0x2545U, 0U, 162U);
  motor_control_on_raw_frame(&ctx, &wack);
  motor_control_service(&ctx, 163U);
  (void)flush_tx(&ctx, tx, 8U);
  uint8_t rpd[8] = {0x43U, 0x45U, 0x25U, 0U, 0xC8U, 0x00U, 0U, 0U};
  rack = raw_frame(0, 0x587U, 8, rpd, 164U); rack.is_fd = false;
  motor_control_on_raw_frame(&ctx, &rack);
  assert(has_result_event(&ctx, 606U, MOTOR_PROTOCOL_CONFIG_OK));
  v = view_of(&ctx, 7U);
  assert(v->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX] == 200U);
  assert(v->record_raw[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX] == 200U);

  // Verify MIT frame encoding uses updated kp_max=1000 and kd_max=200
  motor_protocol_config_request_t pol{};
  pol.request_id = 607U; pol.motor_id = 7U; pol.kind = MOTOR_PROTOCOL_CONFIG_SET_POLICY;
  pol.enable = true; pol.kp = 500.0f; pol.kd = 5.0f;
  pol.policy_generation = 10U; pol.max_spring_torque_nm = 0.0f;
  assert(motor_control_submit_config(&ctx, &pol, 170U));
  auto hb = cerb_feedback(7U, 171U);
  motor_control_on_raw_frame(&ctx, &hb);
  auto snap = make_snapshot(50U, 172U);
  snapshot_add(&snap, 7U, 0.0f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &snap, 172U));
  for (uint32_t dt = 20U; dt <= 120U; dt += 20U) {
    hb = cerb_feedback(7U, 172U + dt);
    motor_control_on_raw_frame(&ctx, &hb);
    motor_control_service(&ctx, 172U + dt);
  }
  while (flush_tx(&ctx, tx, 8U) > 0U) {}
  snap = make_snapshot(51U, 295U);
  snapshot_add(&snap, 7U, 0.0f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &snap, 295U));
  const size_t n = flush_tx(&ctx, tx, 8U);
  bool found_mit = false;
  for (size_t i = 0; i < n; ++i) {
    if (tx[i].tx_class == MOTOR_PROTOCOL_TX_CLASS_P1) {
      // kp_raw = round(500/1000 * 4095) = 2048; kd_raw = round(5/200 * 4095) = 102
      const uint16_t kp_raw = (((uint16_t)(tx[i].data[4] & 0x0FU)) << 8U) | tx[i].data[5];
      const uint16_t kd_raw = ((uint16_t)tx[i].data[6] << 4U) | (tx[i].data[7] >> 4U);
      assert(kp_raw == 2048U && kd_raw == 102U);
      found_mit = true;
    }
  }
  assert(found_mit);

  // Write T_max = 45 (and reject invalid 0 / >16777215)
  motor_protocol_config_request_t bad_t{};
  bad_t.request_id = 608U; bad_t.motor_id = 7U; bad_t.kind = MOTOR_PROTOCOL_CONFIG_SET_T_MAX;
  bad_t.t_max_raw = 0U;
  assert(!motor_control_submit_config(&ctx, &bad_t, 296U));
  bad_t.request_id = 609U; bad_t.t_max_raw = 16777216U;
  assert(!motor_control_submit_config(&ctx, &bad_t, 297U));

  assert(motor_control_submit_config(&ctx, &off, 298U));
  motor_protocol_config_request_t set_t{};
  set_t.request_id = 610U; set_t.motor_id = 7U;
  set_t.kind = MOTOR_PROTOCOL_CONFIG_SET_T_MAX; set_t.t_max_raw = 45U;
  assert(motor_control_submit_config(&ctx, &set_t, 300U));
  en.request_id = 611U;
  assert(!motor_control_submit_config(&ctx, &en, 301U));
  motor_control_service(&ctx, 302U);
  (void)flush_tx(&ctx, tx, 8U);
  wack = sdo_write_ack(7U, 0x2546U, 0U, 303U);
  motor_control_on_raw_frame(&ctx, &wack);
  motor_control_service(&ctx, 304U);
  (void)flush_tx(&ctx, tx, 8U);
  uint8_t rpt[8] = {0x43U, 0x46U, 0x25U, 0U, 45U, 0U, 0U, 0U};
  rack = raw_frame(0, 0x587U, 8, rpt, 305U); rack.is_fd = false;
  motor_control_on_raw_frame(&ctx, &rack);
  assert(has_result_event(&ctx, 610U, MOTOR_PROTOCOL_CONFIG_OK));
  v = view_of(&ctx, 7U);
  assert(v->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] == 45U);
  assert(v->record_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] == 45U);
  assert(v->dev_si[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] == 45.0f);

  // Vaxor rejects SET_T_MAX
  motor_control_context_t vctx;
  motor_control_init(&vctx, g_adapters, 2);
  bring_vaxor_to_ready(&vctx, 7U, "vaxor_2550", 100U);
  motor_protocol_config_request_t voff{};
  voff.request_id = 612U; voff.motor_id = 7U; voff.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  assert(motor_control_submit_config(&vctx, &voff, 110U));
  motor_protocol_config_request_t vt{};
  vt.request_id = 613U; vt.motor_id = 7U;
  vt.kind = MOTOR_PROTOCOL_CONFIG_SET_T_MAX; vt.t_max_raw = 45U;
  assert(!motor_control_submit_config(&vctx, &vt, 111U));
}

static void test_cerb_spring_torque_uses_wire_clamped_kp_and_torque_limit() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  motor_protocol_config_request_t off{};
  off.request_id = 620U; off.motor_id = 7U; off.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE;
  assert(motor_control_submit_config(&ctx, &off, 140U));

  auto *entry = motor_control_find_entry(&ctx, 7U);
  // 模拟设备将 kp_max 设为 100、t_max 设为 20 N·m
  entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] = 100U;
  entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] = 20U;
  entry->dev_raw_present |= (1U << MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX) |
                            (1U << MOTOR_PROTOCOL_PARAM_SLOT_T_MAX);

  // 请求 kp=500（将被线量程钳到 100），max_spring_torque_nm=10 N·m，tau_ff=30（将被线量程钳到 20 N·m）。
  // dev_max_torque_nm 未有效时 tau_total_max = peak_torque_nm = 45 N·m；
  // 弹簧位置预算应使用线钳后 tau_ff=20（tau_pos=min(10, 45-20)=10）与线钳后 kp=100（q_hi=0+10/100=0.1 rad），
  // 而不是未钳的 tau_ff=30 与 kp=500（q_hi=0+10/500=0.02 rad）。
  motor_protocol_config_request_t pol{};
  pol.request_id = 621U; pol.motor_id = 7U; pol.kind = MOTOR_PROTOCOL_CONFIG_SET_POLICY;
  pol.enable = true; pol.kp = 500.0f; pol.kd = 1.0f;
  pol.policy_generation = 20U; pol.max_spring_torque_nm = 10.0f;
  assert(motor_control_submit_config(&ctx, &pol, 150U));

  motor_protocol_tx_frame_t tx[8];
  auto hb = cerb_feedback(7U, 151U);
  motor_control_on_raw_frame(&ctx, &hb);
  auto snap = make_snapshot(60U, 152U);
  snapshot_add(&snap, 7U, 0.0f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &snap, 152U));
  for (uint32_t dt = 20U; dt <= 120U; dt += 20U) {
    hb = cerb_feedback(7U, 152U + dt);
    motor_control_on_raw_frame(&ctx, &hb);
    motor_control_service(&ctx, 152U + dt);
  }
  while (flush_tx(&ctx, tx, 8U) > 0U) {}

  const double q_meas = entry->measured.position_rad;
  snap = make_snapshot(61U, 275U);
  snapshot_add(&snap, 7U, 1.0f, 0.0f, 30.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &snap, 275U));
  while (flush_tx(&ctx, tx, 8U) > 0U) {}
  hb = cerb_feedback(7U, 295U);
  motor_control_on_raw_frame(&ctx, &hb);
  motor_control_hold_step(&ctx, 295U);
  const size_t n = flush_tx(&ctx, tx, 8U);
  bool found_mit = false;
  for (size_t i = 0; i < n; ++i) {
    if (tx[i].tx_class == MOTOR_PROTOCOL_TX_CLASS_P1) {
      const uint16_t pos_raw = ((uint16_t)tx[i].data[1] << 8U) | tx[i].data[2];
      const uint16_t kp_raw = (((uint16_t)(tx[i].data[4] & 0x0FU)) << 8U) | tx[i].data[5];
      const uint16_t tq_raw = (((uint16_t)(tx[i].data[7] & 0x0FU)) << 8U) | tx[i].data[8];
      const double pos = -3.14 + (double)pos_raw / 65535.0 * 6.28;
      assert(fabs(pos - (q_meas + 0.1)) < 0.002);
      assert(kp_raw == 4095U);
      assert(tq_raw == 4095U);
      found_mit = true;
    }
  }
  assert(found_mit);
  assert((entry_of(&ctx, 7U)->limit_flags & MOTOR_PROTOCOL_LIMIT_SPRING) != 0U);
}

static void test_execute_config_five_kinds_and_node_id_routing() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 5, "cerb_r58_101", 100);
  bring_cerb_to_ready(&ctx, 6, "cerb_r58_101", 101);
  // 设备写配置要求电机处于失能态（!policy_enable）。
  motor_protocol_config_request_t dis = {};
  dis.request_id = 500U; dis.motor_id = 5U;
  dis.kind = MOTOR_PROTOCOL_CONFIG_SET_ENABLE; dis.enable = false;
  assert(motor_control_submit_config(&ctx, &dis, 130));
  dis.request_id = 5001U; dis.motor_id = 6U;
  assert(motor_control_submit_config(&ctx, &dis, 131));
  motor_control_service(&ctx, 132);
  motor_protocol_tx_frame_t tx[8];
  (void)flush_tx(&ctx, tx, 8);
  const motor_control_entry_t *e5 = entry_of(&ctx, 5);

  // 1) SET_POSITION_LIMITS 放行，且期间 12B 反馈不消耗重试次数
  motor_protocol_config_request_t pos_req = {};
  pos_req.request_id = 501U;
  pos_req.motor_id = 5U;
  pos_req.kind = MOTOR_PROTOCOL_CONFIG_SET_POSITION_LIMITS;
  pos_req.position_limits.min_position_rad = -1.0f;
  pos_req.position_limits.max_position_rad = 1.0f;
  assert(motor_control_submit_config(&ctx, &pos_req, 200));
  motor_control_service(&ctx, 201);
  assert(flush_tx(&ctx, tx, 8) >= 1);
  motor_protocol_raw_frame_t fb = cerb_feedback(5, 200);
  fb.rx_tick_ms = 202;
  motor_control_on_raw_frame(&ctx, &fb);
  assert(e5->tx_active && e5->tx_retries == 0U);
  // 完成阶段 0 和 1 的 SDO 应答
  uint8_t ack0[8] = {0x60, 0x7D, 0x60, 0x01, 0, 0, 0, 0};
  motor_protocol_raw_frame_t sdo = raw_frame(0, 0x585, 8, ack0, 203);
  motor_control_on_raw_frame(&ctx, &sdo);
  motor_control_service(&ctx, 203);
  assert(flush_tx(&ctx, tx, 8) >= 1);
  uint8_t ack1[8] = {0x60, 0x7D, 0x60, 0x02, 0, 0, 0, 0};
  sdo = raw_frame(0, 0x585, 8, ack1, 204);
  motor_control_on_raw_frame(&ctx, &sdo);
  motor_control_service(&ctx, 204);
  assert(flush_tx(&ctx, tx, 8) >= 1);
  // 阶段 2/3 readback: 0x607D:01 & :02 (min=-1 rad -> -57296 mdeg? let's just abort or finish)
  // 用 SDO abort 干净结束其余读回阶段即可验证提交流程；下面直接测撞号与新节点号路由。
  uint8_t abort_sdo[8] = {0x80, 0x7D, 0x60, 0x01, 0, 0, 0, 0};
  sdo = raw_frame(0, 0x585, 8, abort_sdo, 205);
  motor_control_on_raw_frame(&ctx, &sdo);
  assert(!e5->tx_active);

  // 2) SET_VELOCITY_LIMIT, SET_TORQUE_LIMIT, SET_SAFETY_PROTECT 均放行
  motor_protocol_config_request_t vel_req = {};
  vel_req.request_id = 502U; vel_req.motor_id = 5U;
  vel_req.kind = MOTOR_PROTOCOL_CONFIG_SET_VELOCITY_LIMIT;
  vel_req.max_velocity_rad_s = 2.0f;
  assert(motor_control_submit_config(&ctx, &vel_req, 210));
  motor_control_service(&ctx, 210);
  assert(flush_tx(&ctx, tx, 8) >= 1);
  sdo = raw_frame(0, 0x585, 8, abort_sdo, 211);
  motor_control_on_raw_frame(&ctx, &sdo);
  assert(!e5->tx_active);

  motor_protocol_config_request_t tq_req = {};
  tq_req.request_id = 503U; tq_req.motor_id = 5U;
  tq_req.kind = MOTOR_PROTOCOL_CONFIG_SET_TORQUE_LIMIT;
  tq_req.max_torque_nm = 5.0f;
  assert(motor_control_submit_config(&ctx, &tq_req, 220));
  motor_control_service(&ctx, 220);
  assert(flush_tx(&ctx, tx, 8) >= 1);
  sdo = raw_frame(0, 0x585, 8, abort_sdo, 221);
  motor_control_on_raw_frame(&ctx, &sdo);
  assert(!e5->tx_active);

  motor_protocol_config_request_t sp_req = {};
  sp_req.request_id = 504U; sp_req.motor_id = 5U;
  sp_req.kind = MOTOR_PROTOCOL_CONFIG_SET_SAFETY_PROTECT;
  sp_req.safety_protect_raw = 0U;
  assert(motor_control_submit_config(&ctx, &sp_req, 230));
  motor_control_service(&ctx, 230);
  assert(flush_tx(&ctx, tx, 8) >= 1);
  sdo = raw_frame(0, 0x585, 8, abort_sdo, 231);
  motor_control_on_raw_frame(&ctx, &sdo);
  assert(!e5->tx_active);

  // 3) SET_NODE_ID 撞号拒绝（目标 6 已存在），不撞号（7）放行且 0x587 应答可路由到 5 号表项
  motor_protocol_config_request_t nid_dup = {};
  nid_dup.request_id = 505U; nid_dup.motor_id = 5U;
  nid_dup.kind = MOTOR_PROTOCOL_CONFIG_SET_NODE_ID;
  nid_dup.new_node_id = 6U;
  assert(!motor_control_submit_config(&ctx, &nid_dup, 240));

  motor_protocol_config_request_t nid_ok = {};
  nid_ok.request_id = 506U; nid_ok.motor_id = 5U;
  nid_ok.kind = MOTOR_PROTOCOL_CONFIG_SET_NODE_ID;
  nid_ok.new_node_id = 7U;
  assert(motor_control_submit_config(&ctx, &nid_ok, 250));
  motor_control_service(&ctx, 250);
  assert(flush_tx(&ctx, tx, 8) >= 1);
  uint8_t nid_ack[8] = {0x60, 0x30, 0x25, 0x00, 0, 0, 0, 0};
  motor_protocol_raw_frame_t new_sdo = raw_frame(0, 0x587, 8, nid_ack, 251);
  motor_control_on_raw_frame(&ctx, &new_sdo);
  assert(e5->tx_stage == 1U);
}

static size_t count_motion_enabled(const motor_control_context_t *ctx) {
  size_t n = 0U;
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    if (ctx->entries[i].used && ctx->entries[i].motion_enabled) {
      ++n;
    }
  }
  return n;
}

static void test_enable_stagger_by_can_bus() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  auto vaxor_reply_bus = [](uint8_t bus, uint16_t node, uint32_t tick) {
    motor_protocol_joint_state_t wire = {0.0, 0.0, 0.0};
    uint8_t data[12];
    motor_protocol_pack_vaxor_reply(node, &wire, data);
    return raw_frame(bus, motor_protocol_vaxor_reply_id(node), 12, data, tick);
  };
  // 故意按 bus 3, 2, 1, 0 逆序注册，验证按 bus_index 升序 0->1->2->3 错峰。
  for (uint16_t id = 1U; id <= 8U; ++id) {
    const uint8_t bus = (uint8_t)(3U - (id - 1U) / 2U);
    motor_protocol_raw_frame_t f = vaxor_reply_bus(bus, id, 95U);
    motor_control_on_raw_frame(&ctx, &f);
    motor_control_service(&ctx, 96U);
    motor_protocol_raw_frame_t f2 = vaxor_reply_bus(bus, id, 96U);
    motor_control_on_raw_frame(&ctx, &f2);
  }
  motor_control_set_agent_connected(&ctx, true, 96U);
  assert(motor_control_set_authorization(&ctx, true, 96U));
  for (uint16_t id = 1U; id <= 8U; ++id) {
    enable_test_motor(&ctx, id, 98U);
  }
  motor_protocol_tx_frame_t dump[MOTOR_CONTROL_MAX_TX_PENDING];
  (void)flush_tx(&ctx, dump, MOTOR_CONTROL_MAX_TX_PENDING);

  auto feed_and_snap = [&](uint32_t t, uint32_t seq) {
    for (uint16_t id = 1U; id <= 8U; ++id) {
      const uint8_t bus = (uint8_t)(3U - (id - 1U) / 2U);
      motor_protocol_raw_frame_t fb = vaxor_reply_bus(bus, id, t);
      motor_control_on_raw_frame(&ctx, &fb);
    }
    motor_control_command_snapshot_t s = make_snapshot(seq, t);
    for (uint16_t id = 1U; id <= 8U; ++id) {
      snapshot_add(&s, id, 0.1f, 0.0f, 0.0f);
    }
    assert(motor_control_apply_command_snapshot(&ctx, &s, t));
  };

  // t=100ms：仅 bus 0（id 7, 8）使能。
  feed_and_snap(100U, 1U);
  assert(count_motion_enabled(&ctx) == 2U);
  assert(entry_of(&ctx, 7)->motion_enabled && entry_of(&ctx, 8)->motion_enabled);
  assert(!entry_of(&ctx, 5)->motion_enabled && !entry_of(&ctx, 1)->motion_enabled);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) == 2U);

  // 500ms 窗口内（120..580ms）：始终保持仅 bus 0。
  uint32_t seq = 2U;
  for (uint32_t t = 120U; t <= 580U; t += 20U) {
    feed_and_snap(t, seq++);
    (void)flush_tx(&ctx, dump, MOTOR_CONTROL_MAX_TX_PENDING);
    assert(count_motion_enabled(&ctx) == 2U);
  }

  // t=600ms（100 + 500）：放行 bus 1（id 5, 6）。
  motor_control_hold_step(&ctx, 600U);
  assert(count_motion_enabled(&ctx) == 4U);
  assert(entry_of(&ctx, 5)->motion_enabled && entry_of(&ctx, 6)->motion_enabled);
  assert(!entry_of(&ctx, 3)->motion_enabled && !entry_of(&ctx, 1)->motion_enabled);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) == 2U);

  for (uint32_t t = 620U; t <= 1080U; t += 20U) {
    feed_and_snap(t, seq++);
    (void)flush_tx(&ctx, dump, MOTOR_CONTROL_MAX_TX_PENDING);
    assert(count_motion_enabled(&ctx) == 4U);
  }

  // t=1100ms（600 + 500）：放行 bus 2（id 3, 4）。
  motor_control_hold_step(&ctx, 1100U);
  assert(count_motion_enabled(&ctx) == 6U);
  assert(entry_of(&ctx, 3)->motion_enabled && entry_of(&ctx, 4)->motion_enabled);
  assert(!entry_of(&ctx, 1)->motion_enabled);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) == 2U);

  for (uint32_t t = 1120U; t <= 1580U; t += 20U) {
    feed_and_snap(t, seq++);
    (void)flush_tx(&ctx, dump, MOTOR_CONTROL_MAX_TX_PENDING);
    assert(count_motion_enabled(&ctx) == 6U);
  }

  // t=1600ms（1100 + 500）：放行 bus 3（id 1, 2），全部 8 台完成。
  motor_control_hold_step(&ctx, 1600U);
  assert(count_motion_enabled(&ctx) == 8U);
  assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P0) == 2U);

  // uint32_t 回绕边界验证：t0 = UINT32_MAX - 100U。
  motor_control_context_t wrap;
  motor_control_init(&wrap, g_adapters, 2);
  const uint32_t t0 = UINT32_MAX - 100U;
  for (uint16_t id = 1U; id <= 4U; ++id) {
    const uint8_t bus = (uint8_t)((id - 1U) / 2U);
    motor_protocol_raw_frame_t f = vaxor_reply_bus(bus, id, t0 - 5U);
    motor_control_on_raw_frame(&wrap, &f);
    motor_control_service(&wrap, t0 - 4U);
    motor_protocol_raw_frame_t f2 = vaxor_reply_bus(bus, id, t0 - 4U);
    motor_control_on_raw_frame(&wrap, &f2);
  }
  motor_control_set_agent_connected(&wrap, true, t0 - 4U);
  assert(motor_control_set_authorization(&wrap, true, t0 - 4U));
  for (uint16_t id = 1U; id <= 4U; ++id) {
    enable_test_motor(&wrap, id, t0 - 2U);
  }
  (void)flush_tx(&wrap, dump, MOTOR_CONTROL_MAX_TX_PENDING);
  auto feed_and_snap_wrap = [&](uint32_t t, uint32_t s_seq) {
    for (uint16_t id = 1U; id <= 4U; ++id) {
      const uint8_t bus = (uint8_t)((id - 1U) / 2U);
      motor_protocol_raw_frame_t fb = vaxor_reply_bus(bus, id, t);
      motor_control_on_raw_frame(&wrap, &fb);
    }
    motor_control_command_snapshot_t s = make_snapshot(s_seq, t);
    for (uint16_t id = 1U; id <= 4U; ++id) {
      snapshot_add(&s, id, 0.1f, 0.0f, 0.0f);
    }
    assert(motor_control_apply_command_snapshot(&wrap, &s, t));
  };
  uint32_t wseq = 1U;
  feed_and_snap_wrap(t0, wseq++);
  assert(count_motion_enabled(&wrap) == 2U);
  for (uint32_t dt = 20U; dt <= 480U; dt += 20U) {
    feed_and_snap_wrap(t0 + dt, wseq++);
    (void)flush_tx(&wrap, dump, MOTOR_CONTROL_MAX_TX_PENDING);
    assert(count_motion_enabled(&wrap) == 2U);
  }
  motor_control_hold_step(&wrap, t0 + 499U);
  assert(count_motion_enabled(&wrap) == 2U);
  motor_control_hold_step(&wrap, t0 + 500U);
  assert(count_motion_enabled(&wrap) == 4U);
}

static void test_save_device_flash_dwells_500ms_between_stages() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  disable_for_zero(&ctx, 7);
  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}

  motor_protocol_config_request_t save{};
  save.request_id = 950U;
  save.motor_id = 7U;
  save.kind = MOTOR_PROTOCOL_CONFIG_SAVE_DEVICE_FLASH;
  save.save_slots = MOTOR_PROTOCOL_PARAM_SAVE_SLOTS_MASK;
  assert(motor_control_submit_config(&ctx, &save, 200U));

  // t=200: stage 0 (code 1) sent; enters 500ms dwell.
  motor_control_service(&ctx, 200U);
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U && frames[0].can_id == 0x607U && frames[0].data[4] == 1U);
  assert(entry_of(&ctx, 7)->tx_active);

  // Optional 0x60 ACK during dwell must not terminate dwell early.
  motor_protocol_raw_frame_t ack = sdo_write_ack(7U, 0x2539U, 0U, 210U);
  motor_control_on_raw_frame(&ctx, &ack);
  for (uint32_t t = 250U; t <= 650U; t += 50U) {
    motor_protocol_raw_frame_t fb = cerb_feedback(7U, t);
    motor_control_on_raw_frame(&ctx, &fb);
    motor_control_service(&ctx, t);
  }
  motor_control_service(&ctx, 699U);
  assert(flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) == 0U);
  assert(entry_of(&ctx, 7)->tx_active);

  // t=700 (>=500ms): stage 1 (code 4) sent.
  motor_control_service(&ctx, 700U);
  n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U && frames[0].can_id == 0x607U && frames[0].data[4] == 4U);

  for (uint32_t t = 750U; t <= 1150U; t += 50U) {
    motor_protocol_raw_frame_t fb = cerb_feedback(7U, t);
    motor_control_on_raw_frame(&ctx, &fb);
    motor_control_service(&ctx, t);
  }
  // t=1200 (>=500ms): stage 2 (code 2) sent.
  motor_control_service(&ctx, 1200U);
  n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U && frames[0].can_id == 0x607U && frames[0].data[4] == 2U);
  assert(entry_of(&ctx, 7)->tx_active);

  for (uint32_t t = 1250U; t <= 1650U; t += 50U) {
    motor_protocol_raw_frame_t fb = cerb_feedback(7U, t);
    motor_control_on_raw_frame(&ctx, &fb);
    motor_control_service(&ctx, t);
  }
  // t=1699: still dwelling after final save code.
  motor_control_service(&ctx, 1699U);
  assert(entry_of(&ctx, 7)->tx_active);

  // t=1700: completes OK.
  motor_control_service(&ctx, 1700U);
  assert(!entry_of(&ctx, 7)->tx_active);
  assert(has_result_event(&ctx, 950U, MOTOR_PROTOCOL_CONFIG_OK));
}

static void test_effective_profile_uses_device_p_max_and_v_max() {
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
  auto *entry = &ctx.entries[0];
  assert(entry->motor_id == 7U);
  entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX] = 628U; // 6.28 rad
  entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX] = 628U; // 6.28 rad/s
  entry->dev_raw_present |= (uint16_t)((1U << MOTOR_PROTOCOL_PARAM_SLOT_P_MAX) |
      (1U << MOTOR_PROTOCOL_PARAM_SLOT_V_MAX));

  motor_protocol_tx_frame_t frames[MOTOR_CONTROL_MAX_TX_PENDING];
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}

  motor_control_command_snapshot_t s = make_snapshot(1U, 120U);
  snapshot_add(&s, 7U, 3.14f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s, 125U));
  for (uint32_t t = 140U; t <= 260U; t += 20U) {
    motor_protocol_raw_frame_t fb = cerb_feedback(7U, t);
    motor_control_on_raw_frame(&ctx, &fb);
    motor_control_service(&ctx, t);
  }
  while (flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING) > 0) {}
  motor_control_command_snapshot_t s2 = make_snapshot(2U, 270U);
  snapshot_add(&s2, 7U, 3.14f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &s2, 275U));
  size_t n = flush_tx(&ctx, frames, MOTOR_CONTROL_MAX_TX_PENDING);
  assert(n == 1U && frames[0].can_id == 0x117U);
  const uint32_t pos_raw = ((uint32_t)frames[0].data[1] << 8U) | frames[0].data[2];
  // 3.14 rad out of +/-6.28 rad -> ~0.75 * 65535 = 49151
  assert(pos_raw >= 49140U && pos_raw <= 49160U);
}

static void test_bus_sync_mode() {
  // 1) VAXOR-only registry: never needs 0x080 SYNC.
  const motor_protocol_adapter_t *vaxor_only[1] = {&motor_protocol_vaxor_adapter};
  motor_control_context_t vctx;
  motor_control_init(&vctx, vaxor_only, 1);
  assert(motor_control_bus_sync_mode(&vctx, 0, 100) == MOTOR_CONTROL_BUS_SYNC_NONE);

  // 2) CERB-capable registry: empty bus starts IDLE.
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);
  assert(motor_control_bus_sync_mode(&ctx, 0, 100) == MOTOR_CONTROL_BUS_SYNC_IDLE);

  // Discover & bind motor 1 and 2 on bus 0, and motor 3 on bus 1 (disabled).
  bring_cerb_to_bound(&ctx, 1, "cerb_r58_101", 100);
  bring_cerb_to_bound(&ctx, 2, "cerb_r58_101", 100);

  motor_protocol_raw_frame_t f3 = cerb_feedback(3, 100);
  f3.bus_index = 1;
  motor_control_on_raw_frame(&ctx, &f3);
  size_t idx = 0;
  assert(find_profile("cerb_r58_101", &idx));
  const motor_protocol_model_profile_t *prof = motor_control_profile_at(idx);
  feed_identity(&ctx, 3, prof->identity_string, 101);
  motor_protocol_raw_frame_t f3b = cerb_feedback(3, 102);
  f3b.bus_index = 1;
  motor_control_on_raw_frame(&ctx, &f3b);
  auto *ent3 = motor_control_find_entry(&ctx, 3);
  ent3->dev_raw_present |= (uint16_t)((1U << MOTOR_PROTOCOL_PARAM_SLOT_T_MAX) |
                                      (1U << MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX) |
                                      (1U << MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX) |
                                      (1U << MOTOR_PROTOCOL_PARAM_SLOT_P_MAX) |
                                      (1U << MOTOR_PROTOCOL_PARAM_SLOT_V_MAX));
  ent3->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] = 300;
  ent3->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] = 50000;
  ent3->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX] = 500;
  ent3->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX] = 1250;
  ent3->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX] = 3000;
  // Motor 3 stays disabled (policy_enable = false).
  assert(motor_control_bus_sync_mode(&ctx, 0, 102) == MOTOR_CONTROL_BUS_SYNC_IDLE);
  assert(motor_control_bus_sync_mode(&ctx, 1, 102) == MOTOR_CONTROL_BUS_SYNC_IDLE);

  // Apply snapshot for motor 1 only -> bus 0 is PARTIAL (motor 2 has no target).
  motor_control_command_snapshot_t snap1 = make_snapshot(1, 104);
  snap1.target_count = 1;
  snap1.targets[0].motor_id = 1;
  assert(motor_control_apply_command_snapshot(&ctx, &snap1, 104));
  assert(motor_control_bus_sync_mode(&ctx, 0, 104) == MOTOR_CONTROL_BUS_SYNC_PARTIAL);
  assert(motor_control_bus_sync_mode(&ctx, 1, 104) == MOTOR_CONTROL_BUS_SYNC_IDLE);

  // Apply snapshot for both motor 1 & 2 on bus 0 -> during 100ms enable settle window,
  // both are actively receiving control frames (0xCC), so bus 0 is NONE while bus 1 stays IDLE.
  motor_control_command_snapshot_t snap12 = make_snapshot(2, 106);
  snap12.target_count = 2;
  snap12.targets[0].motor_id = 1;
  snap12.targets[1].motor_id = 2;
  assert(motor_control_apply_command_snapshot(&ctx, &snap12, 106));
  assert(entry_of(&ctx, 1)->enable_pending && entry_of(&ctx, 2)->enable_pending);
  assert(motor_control_bus_sync_mode(&ctx, 0, 106) == MOTOR_CONTROL_BUS_SYNC_NONE);
  assert(motor_control_bus_sync_mode(&ctx, 1, 106) == MOTOR_CONTROL_BUS_SYNC_IDLE);

  // Refresh feedback at t=115 and check age=20ms (t=135) vs age=21ms (t=136).
  motor_protocol_raw_frame_t fb1 = cerb_feedback(1, 115);
  motor_protocol_raw_frame_t fb2 = cerb_feedback(2, 115);
  motor_control_on_raw_frame(&ctx, &fb1);
  motor_control_on_raw_frame(&ctx, &fb2);
  motor_control_command_snapshot_t snap_fresh = make_snapshot(3, 120);
  snap_fresh.target_count = 2;
  snap_fresh.targets[0].motor_id = 1;
  snap_fresh.targets[1].motor_id = 2;
  assert(motor_control_apply_command_snapshot(&ctx, &snap_fresh, 120));
  assert(motor_control_bus_sync_mode(&ctx, 0, 135) == MOTOR_CONTROL_BUS_SYNC_NONE);  // age=20ms
  assert(motor_control_bus_sync_mode(&ctx, 0, 136) == MOTOR_CONTROL_BUS_SYNC_PARTIAL); // age=21ms

  // Fresh 0x300+node restores NONE.
  fb1 = cerb_feedback(1, 136);
  fb2 = cerb_feedback(2, 136);
  motor_control_on_raw_frame(&ctx, &fb1);
  motor_control_on_raw_frame(&ctx, &fb2);
  assert(motor_control_bus_sync_mode(&ctx, 0, 136) == MOTOR_CONTROL_BUS_SYNC_NONE);

  // Advance past 100ms settle window (t=206) -> service clears enable_pending while
  // lifecycle is still READY_DISABLED for 1ms before next control_boundary: stays NONE.
  // Keep motor 3 on bus 1 alive so its offline timeout doesn't set require_new_snapshot.
  f3b = cerb_feedback(3, 180);
  f3b.bus_index = 1;
  motor_control_on_raw_frame(&ctx, &f3b);
  fb1 = cerb_feedback(1, 206);
  fb2 = cerb_feedback(2, 206);
  motor_control_on_raw_frame(&ctx, &fb1);
  motor_control_on_raw_frame(&ctx, &fb2);
  motor_control_command_snapshot_t snap_active = make_snapshot(4, 206);
  snap_active.target_count = 2;
  snap_active.targets[0].motor_id = 1;
  snap_active.targets[1].motor_id = 2;
  assert(motor_control_apply_command_snapshot(&ctx, &snap_active, 206));
  motor_control_service(&ctx, 206);
  assert(!entry_of(&ctx, 1)->enable_pending);
  assert(motor_control_bus_sync_mode(&ctx, 0, 206) == MOTOR_CONTROL_BUS_SYNC_NONE);

  // Soft-stop motor 2 via absence in snapshot -> bus 0 switches to PARTIAL.
  motor_control_command_snapshot_t snap_only1 = make_snapshot(5, 208);
  snap_only1.target_count = 1;
  snap_only1.targets[0].motor_id = 1;
  assert(motor_control_apply_command_snapshot(&ctx, &snap_only1, 208));
  assert(entry_of(&ctx, 2)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
  assert(motor_control_bus_sync_mode(&ctx, 0, 208) == MOTOR_CONTROL_BUS_SYNC_PARTIAL);

  // Revoke motion -> bus 0 returns to IDLE.
  motor_control_revoke_motion(&ctx, 210);
  assert(motor_control_bus_sync_mode(&ctx, 0, 210) == MOTOR_CONTROL_BUS_SYNC_IDLE);
}

static void test_motor_core_audit_regressions() {
  auto mut_entry_of = [](motor_control_context_t *ctx, uint16_t id) {
    return const_cast<motor_control_entry_t *>(entry_of(ctx, id));
  };
  // 1) Finding #4: SET_T_MAX failure while OFFLINE must not overwrite OFFLINE
  //    lifecycle with IDENTIFYING, while still clearing dev_raw_present/read state.
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
    auto *e = mut_entry_of(&ctx, 7);
    e->dev_raw_present = MOTOR_CONTROL_DEV_RAW_ALL;
    e->dev_read_done = true;
    e->dev_read_attempts = 2U;
    e->online = false;
    e->lifecycle = MOTOR_CONTROL_LIFECYCLE_OFFLINE;
    e->tx_active = true;
    e->tx_kind = MOTOR_PROTOCOL_CONFIG_SET_T_MAX;
    e->tx_request_id = 701U;
    motor_control_finish_tx(&ctx, e, MOTOR_PROTOCOL_CONFIG_UNCONFIRMED, 200U);
    assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_OFFLINE);
    assert(e->profile != nullptr);
    assert(!e->dev_read_done);
    assert(e->dev_read_attempts == 0U);
    assert((e->dev_raw_present & (1U << MOTOR_PROTOCOL_PARAM_SLOT_T_MAX)) == 0U);
  }

  // 2) Finding #8 & #7: motor_control_disable_mask uses apply_entry_disable,
  //    and motor_control_clear_record_dirty clears record_dirty_slots.
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_cerb_to_ready(&ctx, 1, "cerb_r58_101", 100);
    auto *e = mut_entry_of(&ctx, 1);
    e->lifecycle = MOTOR_CONTROL_LIFECYCLE_ACTIVE;
    e->policy_enable = true;
    e->motion_authorized = true;
    e->motion_enabled = true;
    e->has_target = true;
    e->record_dirty_slots = 0x000FU;
    motor_control_disable_mask(&ctx, 1ULL, 150U);
    assert(!e->policy_enable);
    assert(!e->motion_authorized);
    assert(!e->motion_enabled);
    assert(!e->has_target);
    assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
    motor_control_clear_record_dirty(&ctx);
    assert(e->record_dirty_slots == 0U);
  }

  // 3) Finding #9: hold_step emitting fresh_target_pending preserves limit_flags
  //    and target_start_tick_ms / target_span_ms.
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    motor_control_set_agent_connected(&ctx, true, 100U);
    motor_control_set_authorization(&ctx, true, 100U);
    const motor_protocol_raw_frame_t vax_fb = vaxor_reply(2, 0.0, 0.0, 0.0, 100);
    motor_control_on_raw_frame(&ctx, &vax_fb);
    motor_control_service(&ctx, 101U);
    const motor_protocol_raw_frame_t vax_fb2 = vaxor_reply(2, 0.0, 0.0, 0.0, 102U);
    motor_control_on_raw_frame(&ctx, &vax_fb2);
    auto *e = mut_entry_of(&ctx, 2);
    assert(e != nullptr && e->profile != nullptr);
    e->policy_enable = true;
    e->motion_authorized = true;
    e->motion_enabled = true;
    e->lifecycle = MOTOR_CONTROL_LIFECYCLE_ACTIVE;
    e->has_soft_limits = true;
    e->soft_min_rad = -1.0f;
    e->soft_max_rad = 1.0f;

    motor_control_command_snapshot_t snap = make_snapshot(10U, 102U);
    snap.target_count = 1U;
    snap.targets[0].motor_id = 2U;
    snap.targets[0].position_rad = 5.0f; // exceeds soft_max_rad
    assert(motor_control_admit_command_snapshot(&ctx, &snap, 102U));
    assert(e->fresh_target_pending);
    assert((e->limit_flags & MOTOR_PROTOCOL_LIMIT_POS_MAX) != 0U);
    assert(e->target_start_tick_ms == 102U);
    assert(e->target_span_ms == 20U);

    motor_control_hold_step(&ctx, 106U);
    assert(!e->fresh_target_pending);
    assert((e->limit_flags & MOTOR_PROTOCOL_LIMIT_POS_MAX) != 0U);
    assert(e->target_start_tick_ms == 102U);
    assert(e->target_span_ms == 20U);
  }

  // 4) Finding #15: submit_config clamps velocity/torque and rejects collapsed CERB pos limits.
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 100);
    disable_for_zero(&ctx, 7);
    auto *e = mut_entry_of(&ctx, 7);

    motor_protocol_config_request_t pos_bad{};
    pos_bad.request_id = 801U;
    pos_bad.motor_id = 7U;
    pos_bad.kind = MOTOR_PROTOCOL_CONFIG_SET_POSITION_LIMITS;
    pos_bad.position_limits.min_position_rad = 10.0f;
    pos_bad.position_limits.max_position_rad = 20.0f;
    assert(!motor_control_submit_config(&ctx, &pos_bad, 200U));
    assert(has_result_event(&ctx, 801U, MOTOR_PROTOCOL_CONFIG_INVALID));

    motor_protocol_config_request_t vel_hi{};
    vel_hi.request_id = 802U;
    vel_hi.motor_id = 7U;
    vel_hi.kind = MOTOR_PROTOCOL_CONFIG_SET_VELOCITY_LIMIT;
    vel_hi.max_velocity_rad_s = 1000.0f;
    assert(motor_control_submit_config(&ctx, &vel_hi, 201U));
    assert(e->tx_request.max_velocity_rad_s == e->profile->rated_speed_rad_s);
    motor_control_abort_tx(&ctx, e, 202U);

    motor_protocol_config_request_t tq_hi{};
    tq_hi.request_id = 803U;
    tq_hi.motor_id = 7U;
    tq_hi.kind = MOTOR_PROTOCOL_CONFIG_SET_TORQUE_LIMIT;
    tq_hi.max_torque_nm = 1000.0f;
    assert(motor_control_submit_config(&ctx, &tq_hi, 203U));
    const float nm_per_amp = motor_protocol_profile_limit_nm_per_amp(e->profile);
    const float expected_max =
        fminf(e->profile->peak_torque_nm, e->profile->peak_current_amp * nm_per_amp);
    assert(e->tx_request.max_torque_nm == expected_max);
    motor_control_abort_tx(&ctx, e, 204U);
  }

  // 5) Finding #17: negative signed tick delta clamps state_age_ms to 0.
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_cerb_to_ready(&ctx, 7, "cerb_r58_101", 1000);
    auto *e = mut_entry_of(&ctx, 7);
    e->last_motion_rx_tick_ms = 1005U;
    motor_control_motion_state_t ms[1]{};
    assert(motor_control_copy_motion_states(&ctx, ms, 1U, 1000U) == 1U);
    assert(ms[0].state_age_ms == 0U);
    motor_control_status_t st[1]{};
    assert(motor_control_copy_statuses(&ctx, st, 1U, 1000U) == 1U);
    assert(st[0].state_age_ms == 0U);
  }

  // 6) Finding #18: SET_NODE_ID Stage 1 uses tx_node_override, and
  //    SAVE_DEVICE_FLASH dwell is not marked offline before dwell finishes.
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_cerb_to_ready(&ctx, 5, "cerb_r58_101", 100);
    disable_for_zero(&ctx, 5);
    motor_protocol_tx_frame_t tx[8]{};
    while (flush_tx(&ctx, tx, 8) > 0) {}

    motor_protocol_config_request_t nid{};
    nid.request_id = 804U;
    nid.motor_id = 5U;
    nid.kind = MOTOR_PROTOCOL_CONFIG_SET_NODE_ID;
    nid.new_node_id = 9U;
    assert(motor_control_submit_config(&ctx, &nid, 200U));
    motor_control_service(&ctx, 200U);
    assert(flush_tx(&ctx, tx, 8) == 1U);
    assert(tx[0].can_id == 0x605U);
    // Stage 0 ACK arrives from new node ID 0x589
    motor_protocol_raw_frame_t ack = sdo_write_ack(9U, 0x2530U, 0U, 201U);
    motor_control_on_raw_frame(&ctx, &ack);
    assert(entry_of(&ctx, 5)->tx_node_override == 9U);
    motor_control_service(&ctx, 202U);
    assert(flush_tx(&ctx, tx, 8) == 1U);
    assert(tx[0].can_id == 0x609U); // Stage 1 readback targets new node ID!
    motor_control_abort_tx(&ctx, mut_entry_of(&ctx, 5), 203U);
    assert(entry_of(&ctx, 5)->tx_node_override == 0U);

    // SAVE_DEVICE_FLASH dwell vs offline
    motor_protocol_config_request_t save{};
    save.request_id = 805U;
    save.motor_id = 5U;
    save.kind = MOTOR_PROTOCOL_CONFIG_SAVE_DEVICE_FLASH;
    save.save_slots = MOTOR_PROTOCOL_PARAM_SAVE_SLOTS_MASK;
    assert(motor_control_submit_config(&ctx, &save, 300U));
    motor_control_service(&ctx, 300U);
    (void)flush_tx(&ctx, tx, 8);
    assert(entry_of(&ctx, 5)->tx_active && entry_of(&ctx, 5)->tx_dwelling);
    // Advance past offline_timeout_ms without feedback while dwelling
    motor_control_service(&ctx, 650U);
    assert(entry_of(&ctx, 5)->online);
    assert(entry_of(&ctx, 5)->lifecycle != MOTOR_CONTROL_LIFECYCLE_OFFLINE);
    // Complete all 3 dwell stages (800, 1300, 1800) without feedback;
    // grace window keeps motor online right after dwell ends, then marks offline after offline_timeout_ms.
    motor_control_service(&ctx, 800U);
    (void)flush_tx(&ctx, tx, 8);
    motor_control_service(&ctx, 1300U);
    (void)flush_tx(&ctx, tx, 8);
    motor_control_service(&ctx, 1800U);
    assert(!entry_of(&ctx, 5)->tx_active);
    assert(has_result_event(&ctx, 805U, MOTOR_PROTOCOL_CONFIG_OK));
    motor_control_service(&ctx, 1850U);
    assert(entry_of(&ctx, 5)->online);
    motor_control_service(&ctx, 1950U);
    assert(!entry_of(&ctx, 5)->online);
    assert(entry_of(&ctx, 5)->lifecycle == MOTOR_CONTROL_LIFECYCLE_OFFLINE);
  }
}

static void test_batch1_4_regressions() {
  // 1. Soft-stop 100ms escalation (SAFE_STOP -> P0_DISABLE)
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
    motor_control_command_snapshot_t snap = {};
    snap.sequence = 1U;
    snap.received_tick_ms = 105U;
    snap.valid_until_tick_ms = 200U;
    snap.target_count = 1U;
    snap.targets[0].motor_id = 5U;
    snap.targets[0].position_rad = 0.25f;
    assert(motor_control_apply_command_snapshot(&ctx, &snap, 106U));
    motor_protocol_tx_frame_t tx[8] = {};
    (void)motor_control_collect_tx(&ctx, tx, 8U);
    assert(entry_of(&ctx, 5U)->motion_enabled);
    snap.sequence = 2U;
    snap.received_tick_ms = 107U;
    snap.valid_until_tick_ms = 120U;
    assert(motor_control_apply_command_snapshot(&ctx, &snap, 107U));
    (void)motor_control_collect_tx(&ctx, tx, 8U);
    assert(entry_of(&ctx, 5U)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);

    motor_control_service(&ctx, 121U);
    assert(entry_of(&ctx, 5U)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
    (void)motor_control_collect_tx(&ctx, tx, 8U);
    assert(entry_of(&ctx, 5U)->motion_enabled);

    for (uint32_t t = 150U; t <= 210U; t += 30U) {
      motor_protocol_raw_frame_t fb = vaxor_reply(5U, 0.25, 0.0, 0.0, t);
      motor_control_on_raw_frame(&ctx, &fb);
    }
    motor_control_service(&ctx, 221U);
    assert(entry_of(&ctx, 5U)->motion_enabled);
    motor_control_service(&ctx, 222U);
    assert(!entry_of(&ctx, 5U)->motion_enabled);
    const size_t n = motor_control_collect_tx(&ctx, tx, 8U);
    assert(n >= 1U);
  }

  // 2. Vaxor 12B status frame does not clear a latched fault
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
    motor_control_entry_t *e = motor_control_find_entry(&ctx, 5U);
    assert(e != nullptr);
    e->unified_fault_code = MOTOR_CONTROL_FAULT_VENDOR;
    e->protection_flags = MOTOR_PROTOCOL_PROT_VENDOR_FAULT;
    e->lifecycle = MOTOR_CONTROL_LIFECYCLE_FAULT;
    motor_protocol_raw_frame_t f12 = vaxor_reply(5U, 0.1, 0.0, 0.0, 120U);
    motor_control_on_raw_frame(&ctx, &f12);
    assert(e->unified_fault_code == MOTOR_CONTROL_FAULT_VENDOR);
    assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_FAULT);
  }

  // 3. Vaxor CAP_LIMIT_SOFTWARE runtime limits
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
    motor_protocol_config_request_t req = {};
    req.motor_id = 5U;
    req.request_id = 10U;
    req.kind = MOTOR_PROTOCOL_CONFIG_SET_POSITION_LIMITS;
    req.position_limits.min_position_rad = -1.0f;
    req.position_limits.max_position_rad = 1.0f;
    assert(motor_control_submit_config(&ctx, &req, 110U));
    req.request_id = 11U;
    req.kind = MOTOR_PROTOCOL_CONFIG_SET_VELOCITY_LIMIT;
    req.max_velocity_rad_s = 3.0f;
    assert(motor_control_submit_config(&ctx, &req, 111U));
    req.request_id = 12U;
    req.kind = MOTOR_PROTOCOL_CONFIG_SET_TORQUE_LIMIT;
    req.max_torque_nm = 0.5f;
    assert(motor_control_submit_config(&ctx, &req, 112U));
    const motor_control_entry_t *e = entry_of(&ctx, 5U);
    assert(e->has_soft_limits && e->soft_min_rad == -1.0f && e->soft_max_rad == 1.0f);
    assert(e->has_soft_vel_limit && e->soft_max_velocity_rad_s == 3.0f);
    assert(e->has_soft_torque_limit && e->soft_max_torque_nm == 0.5f);
  }

  // 4. motor_control_clear_record_dirty_matching preserves mutated slots
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_cerb_to_bound(&ctx, 7, "cerb_r58_101", 100);
    motor_control_entry_t *e = motor_control_find_entry(&ctx, 7U);
    assert(e != nullptr);
    e->record_raw_present = 0x03U;
    e->record_raw[0] = 10U;
    e->record_raw[1] = 20U;
    e->record_dirty_slots = 0x03U;
    motor_control_param_view_t view = {};
    view.motor_id = 7U;
    view.record_raw_present = 0x03U;
    view.record_raw[0] = 10U;
    view.record_raw[1] = 99U;
    motor_control_clear_record_dirty_matching(&ctx, &view, 1U);
    assert(e->record_dirty_slots == 0x02U);
  }

  // 5. SET_POLICY(enable=false) succeeds with NaN gains and keeps generation
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_vaxor_to_ready(&ctx, 5, "vaxor_2550", 100);
    motor_control_entry_t *e = motor_control_find_entry(&ctx, 5U);
    assert(e != nullptr);
    e->policy_generation = 5U;
    motor_protocol_config_request_t req = {};
    req.motor_id = 5U;
    req.request_id = 20U;
    req.kind = MOTOR_PROTOCOL_CONFIG_SET_POLICY;
    req.enable = false;
    req.policy_generation = 1U;
    req.kp = NAN;
    req.kd = NAN;
    assert(motor_control_submit_config(&ctx, &req, 120U));
    assert(!e->policy_enable);
    assert(e->policy_generation == 5U);
  }
}

static void test_cerb_over_temperature_protection() {
  bind_real_adapters();
  motor_control_context_t ctx;
  motor_control_init(&ctx, g_adapters, 2);

  auto cerb_fb_temp = [](uint16_t node, int16_t deci_c, bool vendor_fault, uint32_t tick) {
    motor_protocol_raw_frame_t f = cerb_feedback(node, tick);
    f.data[8] = (uint8_t)((deci_c >> 8) & 0xFF);
    f.data[9] = (uint8_t)(deci_c & 0xFF);
    if (vendor_fault) {
      f.data[11] |= 0x20U;
    }
    return f;
  };
  auto feed = [&](const motor_protocol_raw_frame_t &frame) {
    motor_control_on_raw_frame(&ctx, &frame);
  };

  // 发现并绑定 node 1 为 cerb_r58_101（over_temp_c = 80.0 °C）。
  bring_cerb_to_ready(&ctx, 1, "cerb_r58_101", 10);
  motor_protocol_tx_frame_t tx[16];
  (void)flush_tx(&ctx, tx, 16);
  assert(entry_of(&ctx, 1)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);

  // 武装使能 + 整定期内每 20 ms 喂心跳与快照，100 ms 后进入 ACTIVE。
  motor_control_policy_snapshot_t arm = {};
  arm.policy_generation = 1;
  arm.target_count = 1;
  arm.targets[0].motor_id = 1;
  arm.targets[0].enabled = true;
  arm.targets[0].kp = 30.0f;
  arm.targets[0].kd = 1.0f;
  arm.targets[0].confirm_unprotected = true;
  assert(motor_control_apply_policy(&ctx, &arm, 20));
  uint32_t snap_seq = 1U;
  for (uint32_t t = 25U; t <= 145U; t += 20U) {
    feed(cerb_fb_temp(1, 300, false, t));
    motor_control_command_snapshot_t s = make_snapshot(snap_seq++, t);
    snapshot_add(&s, 1U, 0.0f, 0.0f, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &s, t));
    motor_control_service(&ctx, t);
    (void)flush_tx(&ctx, tx, 16);
  }
  assert(entry_of(&ctx, 1)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  assert(entry_of(&ctx, 1)->motion_enabled);

  // 4 帧 80.0 °C 不足以触发（去抖为 5 帧），第 5 帧触发 FAULT + 失能。
  for (uint32_t k = 0; k < 4U; ++k) {
    feed(cerb_fb_temp(1, 800, false, 148 + k * 2));
    assert(entry_of(&ctx, 1)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
  }
  (void)flush_tx(&ctx, tx, 16);
  feed(cerb_fb_temp(1, 800, false, 156));
  const motor_control_entry_t *e = entry_of(&ctx, 1);
  assert(e->lifecycle == MOTOR_CONTROL_LIFECYCLE_FAULT);
  assert(!e->motion_enabled);
  assert(!e->policy_enable);
  assert((e->protection_flags & MOTOR_PROTOCOL_PROT_OVERTEMPERATURE) != 0U);
  assert(e->unified_fault_code == MOTOR_CONTROL_FAULT_OVER_TEMP);
  assert(e->last_failure_reason == MOTOR_CONTROL_FAULT_OVER_TEMP);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_FAULT, 1));

  // 迟滞带内（78.0 °C > 75.0 °C）保持 FAULT，禁止恢复与重新武装。
  feed(cerb_fb_temp(1, 780, false, 150));
  assert(entry_of(&ctx, 1)->lifecycle == MOTOR_CONTROL_LIFECYCLE_FAULT);
  arm.policy_generation = 2;
  assert(motor_control_apply_policy(&ctx, &arm, 155));
  assert(!entry_of(&ctx, 1)->policy_enable);

  // 叠加厂家故障，先清厂家故障时因仍过温不得提前回到 READY_DISABLED。
  feed(cerb_fb_temp(1, 780, true, 160));
  assert(entry_of(&ctx, 1)->unified_fault_code == MOTOR_CONTROL_FAULT_VENDOR);
  feed(cerb_fb_temp(1, 780, false, 165));
  assert(entry_of(&ctx, 1)->lifecycle == MOTOR_CONTROL_LIFECYCLE_FAULT);
  assert(entry_of(&ctx, 1)->unified_fault_code == MOTOR_CONTROL_FAULT_OVER_TEMP);

  // 降至 75.0 °C（80 - 5）以下，清除过温保护并恢复 READY_DISABLED。
  feed(cerb_fb_temp(1, 750, false, 170));
  assert(entry_of(&ctx, 1)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert((entry_of(&ctx, 1)->protection_flags & MOTOR_PROTOCOL_PROT_OVERTEMPERATURE) == 0U);
  assert(entry_of(&ctx, 1)->unified_fault_code == MOTOR_CONTROL_FAULT_NONE);
  assert(events_contain(&ctx, MOTOR_CONTROL_EVENT_READY, 1));

  // VAXOR（over_temp_c = 0.0f）无温度来源，不触发软件过温保护。
  feed(vaxor_reply(2, 0.0, 0.0, 0.0, 180));
  motor_control_service(&ctx, 180);
  assert(entry_of(&ctx, 2)->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED);
  assert((entry_of(&ctx, 2)->protection_flags & MOTOR_PROTOCOL_PROT_OVERTEMPERATURE) == 0U);

  // 50 Hz 快照（20 ms 间隔）在多个 2 ms / 500 Hz 控制边界下持续保持 EXECUTION_COMMAND。
  assert(motor_control_apply_policy(&ctx, &arm, 190));
  for (uint32_t t = 195U; t <= 315U; t += 20U) {
    feed(cerb_fb_temp(1, 300, false, t));
    motor_control_command_snapshot_t s = make_snapshot(snap_seq++, t);
    snapshot_add(&s, 1U, 0.0f, 0.0f, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &s, t));
    motor_control_service(&ctx, t);
    (void)flush_tx(&ctx, tx, 16);
  }
  motor_control_command_snapshot_t snap = make_snapshot(snap_seq++, 320U);
  snap.valid_until_tick_ms = 350U;
  snapshot_add(&snap, 1U, 0.25f, 0.0f, 0.0f);
  assert(motor_control_apply_command_snapshot(&ctx, &snap, 320U));
  for (uint32_t t = 322U; t <= 340U; t += 2U) {
    feed(cerb_fb_temp(1, 300, false, t));
    motor_control_service(&ctx, t);
    assert(entry_of(&ctx, 1)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
    assert(entry_of(&ctx, 1)->target_position_rad == 0.25f);
  }
}

static void test_phase1_p0_safety_invariants() {
  // 1) 单轴离线与重连只隔离本轴（entry->require_new_snapshot），不冻结健康同袍轴。
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    motor_control_set_agent_connected(&ctx, true, 100U);
    motor_control_set_authorization(&ctx, true, 100U);

    motor_protocol_raw_frame_t fb1 = vaxor_reply(1, 0.0, 0.0, 0.0, 100U);
    motor_protocol_raw_frame_t fb2 = vaxor_reply(2, 0.0, 0.0, 0.0, 100U);
    motor_control_on_raw_frame(&ctx, &fb1);
    motor_control_on_raw_frame(&ctx, &fb2);
    assert(motor_control_bind_profile(&ctx, 1, 0, 100U));
    assert(motor_control_bind_profile(&ctx, 2, 0, 100U));
    enable_test_motor(&ctx, 1, 101U);
    enable_test_motor(&ctx, 2, 101U);
    motor_protocol_raw_frame_t fb1_fresh = vaxor_reply(1, 0.0, 0.0, 0.0, 245U);
    motor_protocol_raw_frame_t fb2_fresh = vaxor_reply(2, 0.0, 0.0, 0.0, 245U);
    motor_control_on_raw_frame(&ctx, &fb1_fresh);
    motor_control_on_raw_frame(&ctx, &fb2_fresh);
    motor_control_service(&ctx, 250U);

    motor_control_command_snapshot_t snap = make_snapshot(1, 250U);
    snapshot_add(&snap, 1, 0.2f, 0.0f, 0.0f);
    snapshot_add(&snap, 2, 0.3f, 0.0f, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &snap, 255U));
    assert(entry_of(&ctx, 1)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
    assert(entry_of(&ctx, 2)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);

    // 保持主机命令流新鲜（模拟 50Hz/200Hz 正常控制），仅刷新轴 1 反馈直至轴 2 离线超时（>500ms）
    uint32_t seq = 2U;
    for (uint32_t t = 300U; t <= 900U; t += 50U) {
      motor_protocol_raw_frame_t keep1 = vaxor_reply(1, 0.2, 0.0, 0.0, t);
      motor_control_on_raw_frame(&ctx, &keep1);
      motor_control_command_snapshot_t cur = make_snapshot(seq++, t);
      snapshot_add(&cur, 1, 0.2f, 0.0f, 0.0f);
      snapshot_add(&cur, 2, 0.3f, 0.0f, 0.0f);
      assert(motor_control_apply_command_snapshot(&ctx, &cur, t));
      motor_control_service(&ctx, t);
    }
    assert(entry_of(&ctx, 2)->lifecycle == MOTOR_CONTROL_LIFECYCLE_OFFLINE);
    assert(entry_of(&ctx, 2)->require_new_snapshot);
    assert(!ctx.require_new_snapshot);
    assert(!entry_of(&ctx, 1)->require_new_snapshot);
    assert(motor_control_entry_may_move(&ctx, entry_of(&ctx, 1), 900U));

    // 轴 2 重连也只隔离轴 2，不冻结轴 1
    motor_protocol_raw_frame_t back2 = vaxor_reply(2, 0.0, 0.0, 0.0, 910U);
    motor_control_on_raw_frame(&ctx, &back2);
    assert(entry_of(&ctx, 2)->require_new_snapshot);
    assert(!ctx.require_new_snapshot);
    assert(motor_control_entry_may_move(&ctx, entry_of(&ctx, 1), 910U));
  }

  // 2) 局部 disable 关掉最后一台使能电机后，同步清理全局 authorized 与兄弟轴 motion_authorized，
  //    使未曾使能的兄弟轴可立即执行 SET_ZERO。
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    bring_cerb_to_ready(&ctx, 1, "cerb_r58_101", 100U);
    bring_cerb_to_ready(&ctx, 2, "cerb_r58_101", 100U);
    // 复现真实场景：轴 2 未使能（policy_enable=false），仅轴 1 使能，但全局授权给轴 2 置了 motion_authorized=true。
    auto *e2 = motor_control_find_entry(&ctx, 2);
    e2->policy_enable = false;
    e2->motion_enabled = false;
    e2->enable_pending = false;
    motor_control_set_agent_connected(&ctx, true, 120U);
    assert(motor_control_set_authorization(&ctx, true, 120U));
    assert(entry_of(&ctx, 2)->motion_authorized);
    enable_test_motor(&ctx, 1, 125U);

    // 仅禁用轴 1（唯一已使能轴）
    motor_control_disable_mask(&ctx, 1ULL << 0U, 150U);
    assert(!ctx.authorized);
    assert(!entry_of(&ctx, 1)->motion_authorized);
    assert(!entry_of(&ctx, 2)->motion_authorized);

    // 兄弟轴 2 应可立即受理 SET_ZERO，不被残留 motion_authorized 误拒
    motor_protocol_config_request_t zero_req{};
    zero_req.kind = MOTOR_PROTOCOL_CONFIG_SET_ZERO;
    zero_req.motor_id = 2U;
    zero_req.request_id = 0x40000055U;
    assert(motor_control_submit_config(&ctx, &zero_req, 160U));
  }

  // 3) 独占配置完成槽：即使其他事务结果紧随其后且 128 项事件环被故障风暴冲刷丢旧，
  //    被 watch 的目标 request_id 仍不被覆写且可精确 peek。
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    motor_control_watch_config_result(&ctx, 0x40000099U);
    motor_control_report_config_result(&ctx, 0x40000099U, 7U,
                                       MOTOR_PROTOCOL_CONFIG_OK, 200U);
    // 无关事务完成结果不能覆写已监听的独占完成槽
    motor_control_report_config_result(&ctx, 0x400000AAU, 8U,
                                       MOTOR_PROTOCOL_CONFIG_BUSY, 201U);
    for (uint32_t i = 0U; i < MOTOR_CONTROL_MAX_EVENTS + 32U; ++i) {
      motor_control_push_event(&ctx, 202U + i, MOTOR_CONTROL_EVENT_OFFLINE,
                               1U, 0U, MOTOR_CONTROL_FAULT_OFFLINE, 0U);
    }
    assert(ctx.event_dropped_count > 0U);
    uint16_t reason = 0xFFFFU;
    uint16_t mid = 0U;
    assert(motor_control_peek_config_result(&ctx, 0x40000099U, &reason, &mid));
    assert(reason == MOTOR_PROTOCOL_CONFIG_OK);
    assert(mid == 7U);
    assert(!motor_control_peek_config_result(&ctx, 0x400000AAU, &reason, &mid));
    assert(!motor_control_peek_config_result(&ctx, 0x40000098U, &reason, &mid));
  }

  // 4) motor_control_is_safely_quiescent: 使能态或待发 P0 失能帧未排空时返回 false，
  //    仅在失能完成且内核 TX 缓冲全部排空后返回 true。
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    assert(motor_control_is_safely_quiescent(&ctx));
    motor_control_set_agent_connected(&ctx, true, 100U);
    assert(motor_control_set_authorization(&ctx, true, 100U));
    motor_protocol_raw_frame_t fb1 = vaxor_reply(1, 0.0, 0.0, 0.0, 100U);
    motor_control_on_raw_frame(&ctx, &fb1);
    assert(motor_control_bind_profile(&ctx, 1, 0, 100U));
    enable_test_motor(&ctx, 1, 101U);
    motor_protocol_raw_frame_t fb1_fresh = vaxor_reply(1, 0.0, 0.0, 0.0, 245U);
    motor_control_on_raw_frame(&ctx, &fb1_fresh);
    motor_control_service(&ctx, 250U);
    motor_control_command_snapshot_t snap = make_snapshot(1, 250U);
    snapshot_add(&snap, 1, 0.1f, 0.0f, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &snap, 255U));
    motor_protocol_tx_frame_t tx_buf[MOTOR_CONTROL_MAX_TX_PENDING];
    while (flush_tx(&ctx, tx_buf, MOTOR_CONTROL_MAX_TX_PENDING) > 0U) {
    }
    assert(entry_of(&ctx, 1)->motion_enabled);
    assert(!motor_control_is_safely_quiescent(&ctx));

    motor_control_disable_mask(&ctx, 1ULL << 0U, 260U);
    // 失能刚产生 P0_DISABLE 待发帧，未排空前仍不得判为静默
    assert(ctx.tx_count > 0U);
    assert(!motor_control_is_safely_quiescent(&ctx));

    while (flush_tx(&ctx, tx_buf, MOTOR_CONTROL_MAX_TX_PENDING) > 0U) {
    }
    assert(motor_control_is_safely_quiescent(&ctx));
  }
}

static void test_tx_loss_p0_rearm() {
  // 1) bus 3 上电机发 DISABLE 且已出队，纪元推进后重新挂起 DISABLE 并计入 p0_rearm；
  //    同纪元及初始 epoch=0 为空操作；不误伤其他总线与 ENABLE 电机。
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    motor_control_set_agent_connected(&ctx, true, 100U);
    assert(motor_control_set_authorization(&ctx, true, 100U));

    // bus 3 轴 1（将走 DISABLE）、bus 3 轴 2（将保持 ENABLE）、bus 0 轴 3（将走 DISABLE）
    motor_protocol_raw_frame_t f1 = vaxor_reply(1, 0.0, 0.0, 0.0, 100U);
    f1.bus_index = 3U;
    motor_protocol_raw_frame_t f2 = vaxor_reply(2, 0.0, 0.0, 0.0, 100U);
    f2.bus_index = 3U;
    motor_protocol_raw_frame_t f3 = vaxor_reply(3, 0.0, 0.0, 0.0, 100U);
    f3.bus_index = 0U;
    motor_control_on_raw_frame(&ctx, &f1);
    motor_control_on_raw_frame(&ctx, &f2);
    motor_control_on_raw_frame(&ctx, &f3);
    assert(motor_control_bind_profile(&ctx, 1, 0, 100U));
    assert(motor_control_bind_profile(&ctx, 2, 0, 100U));
    assert(motor_control_bind_profile(&ctx, 3, 0, 100U));
    // 绑定后补一帧真实反馈建立运动新鲜度（首帧在绑定前解码为 NaN）
    f1.rx_tick_ms = f2.rx_tick_ms = f3.rx_tick_ms = 102U;
    motor_control_on_raw_frame(&ctx, &f1);
    motor_control_on_raw_frame(&ctx, &f2);
    motor_control_on_raw_frame(&ctx, &f3);
    enable_test_motor(&ctx, 1, 101U);
    enable_test_motor(&ctx, 2, 101U);
    enable_test_motor(&ctx, 3, 101U);

    motor_control_command_snapshot_t snap = make_snapshot(1, 105U);
    snapshot_add(&snap, 1, 0.1f, 0.0f, 0.0f);
    snapshot_add(&snap, 2, 0.2f, 0.0f, 0.0f);
    snapshot_add(&snap, 3, 0.3f, 0.0f, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &snap, 105U));
    // 跳过 500ms 错峰使能，让 bus 0 与 bus 3 都完成使能
    f1.rx_tick_ms = f2.rx_tick_ms = f3.rx_tick_ms = 610U;
    motor_control_on_raw_frame(&ctx, &f1);
    motor_control_on_raw_frame(&ctx, &f2);
    motor_control_on_raw_frame(&ctx, &f3);
    snap = make_snapshot(2, 610U);
    snapshot_add(&snap, 1, 0.1f, 0.0f, 0.0f);
    snapshot_add(&snap, 2, 0.2f, 0.0f, 0.0f);
    snapshot_add(&snap, 3, 0.3f, 0.0f, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &snap, 610U));
    motor_protocol_tx_frame_t tx_buf[MOTOR_CONTROL_MAX_TX_PENDING];
    while (flush_tx(&ctx, tx_buf, MOTOR_CONTROL_MAX_TX_PENDING) > 0U) {}
    assert(entry_of(&ctx, 1)->last_p0_kind == MOTOR_CONTROL_P0_ENABLE);
    assert(entry_of(&ctx, 2)->last_p0_kind == MOTOR_CONTROL_P0_ENABLE);
    assert(entry_of(&ctx, 3)->last_p0_kind == MOTOR_CONTROL_P0_ENABLE);

    // 仅失能轴 1（bus 3）与轴 3（bus 0）；轴 2（bus 3）保持 ENABLE
    motor_control_disable_mask(&ctx, (1ULL << 0U) | (1ULL << 2U), 620U);
    while (flush_tx(&ctx, tx_buf, MOTOR_CONTROL_MAX_TX_PENDING) > 0U) {}
    assert(entry_of(&ctx, 1)->last_p0_kind == MOTOR_CONTROL_P0_DISABLE);
    assert(!entry_of(&ctx, 1)->p0_pending);
    assert(entry_of(&ctx, 2)->last_p0_kind == MOTOR_CONTROL_P0_ENABLE);
    assert(entry_of(&ctx, 3)->last_p0_kind == MOTOR_CONTROL_P0_DISABLE);

    // epoch=0 首次调用为空操作
    motor_control_note_tx_loss(&ctx, 3U, 0U, 621U);
    assert(!entry_of(&ctx, 1)->p0_pending);
    assert(ctx.p0_rearm_count == 0U);

    // bus 3 纪元推进到 1：仅轴 1 重新挂起，轴 2（ENABLE）与轴 3（bus 0）不受影响
    motor_control_note_tx_loss(&ctx, 3U, 1U, 622U);
    assert(entry_of(&ctx, 1)->p0_pending && entry_of(&ctx, 1)->p0_kind == MOTOR_CONTROL_P0_DISABLE);
    assert(!entry_of(&ctx, 2)->p0_pending);
    assert(!entry_of(&ctx, 3)->p0_pending);
    assert(ctx.p0_rearm_count == 1U);
    assert((motor_control_take_tx_cancellations(&ctx) & (1ULL << 0U)) != 0U);

    // 已 pending 的轴不重复计数（推进 epoch=2 时轴 1 仍未出队）
    motor_control_note_tx_loss(&ctx, 3U, 2U, 623U);
    assert(ctx.p0_rearm_count == 1U);

    // 相同纪元重复调用为空操作；service 后产出 bus 3 轴 1 的 P0 DISABLE 帧
    motor_control_note_tx_loss(&ctx, 3U, 2U, 624U);
    motor_control_service(&ctx, 625U);
    const size_t n = flush_tx(&ctx, tx_buf, MOTOR_CONTROL_MAX_TX_PENDING);
    bool found_disable = false;
    for (size_t i = 0U; i < n; ++i) {
      if (tx_buf[i].bus_index == 3U && tx_buf[i].tx_class == MOTOR_PROTOCOL_TX_CLASS_P0 &&
          tx_buf[i].tx_slot == 0U) {
        found_disable = true;
      }
    }
    assert(found_disable);
    motor_control_diagnostics_t diag = {};
    motor_control_copy_diagnostics(&ctx, &diag);
    assert(diag.p0_rearm == 1U);
  }

  // 2) SOFT_STOP 受 may_move 门控，且重新挂起的 P0 在送出前阻止运动帧。
  {
    motor_control_context_t ctx;
    motor_control_init(&ctx, g_adapters, 2);
    motor_control_set_agent_connected(&ctx, true, 100U);
    assert(motor_control_set_authorization(&ctx, true, 100U));
    motor_protocol_raw_frame_t f1 = vaxor_reply(1, 0.0, 0.0, 0.0, 100U);
    f1.bus_index = 3U;
    motor_control_on_raw_frame(&ctx, &f1);
    assert(motor_control_bind_profile(&ctx, 1, 0, 100U));
    f1.rx_tick_ms = 102U;
    motor_control_on_raw_frame(&ctx, &f1);
    enable_test_motor(&ctx, 1, 101U);
    motor_control_command_snapshot_t snap = make_snapshot(1, 105U);
    snapshot_add(&snap, 1, 0.1f, 0.0f, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &snap, 105U));
    motor_protocol_tx_frame_t tx_buf[MOTOR_CONTROL_MAX_TX_PENDING];
    while (flush_tx(&ctx, tx_buf, MOTOR_CONTROL_MAX_TX_PENDING) > 0U) {}

    // 处于 SAFE_STOP 态时即使授权与反馈仍新鲜，tx_loss 也必须立即重挂 SOFT_STOP（不得等到 100ms 后才失能），
    // 且重挂期间阻塞运动帧，直到 P0 出队。
    motor_control_soft_stop_all(&ctx, 110U);
    while (flush_tx(&ctx, tx_buf, MOTOR_CONTROL_MAX_TX_PENDING) > 0U) {}
    assert(entry_of(&ctx, 1)->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP);
    assert(entry_of(&ctx, 1)->last_p0_kind == MOTOR_CONTROL_P0_SOFT_STOP);
    motor_control_note_tx_loss(&ctx, 3U, 1U, 115U);
    assert(entry_of(&ctx, 1)->p0_pending && entry_of(&ctx, 1)->p0_kind == MOTOR_CONTROL_P0_SOFT_STOP);
    assert(ctx.p0_rearm_count == 1U);
    assert(!motor_control_target_valid(&ctx, 0U, 115U));
    motor_control_hold_step(&ctx, 115U);
    assert(count_tx_class(&ctx, MOTOR_PROTOCOL_TX_CLASS_P1) == 0U);

    // service 重发 SOFT_STOP 出队后，再经新快照恢复 ACTIVE（may_move=true 且 lifecycle=ACTIVE）：
    // 此时 tx_loss 不得误重放已过时的 SOFT_STOP。
    motor_control_service(&ctx, 116U);
    while (flush_tx(&ctx, tx_buf, MOTOR_CONTROL_MAX_TX_PENDING) > 0U) {}
    f1.rx_tick_ms = 120U;
    motor_control_on_raw_frame(&ctx, &f1);
    snap = make_snapshot(2, 120U);
    snapshot_add(&snap, 1, 0.2f, 0.0f, 0.0f);
    assert(motor_control_apply_command_snapshot(&ctx, &snap, 120U));
    while (flush_tx(&ctx, tx_buf, MOTOR_CONTROL_MAX_TX_PENDING) > 0U) {}
    assert(entry_of(&ctx, 1)->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE);
    motor_control_note_tx_loss(&ctx, 3U, 2U, 122U);
    assert(!entry_of(&ctx, 1)->p0_pending && ctx.p0_rearm_count == 1U);
  }
}

int main() {
  bind_real_adapters();
  test_cerb_spring_torque_uses_wire_clamped_kp_and_torque_limit();
  test_driver_kp_kd_max_write_verifies_updates_mit_and_rejects_invalid();
  test_spring_torque_limit_directional_rebound_and_keep();
  test_spring_torque_limit_suppresses_pushing_velocity();
  test_vaxor_spring_torque_limit_converts_protocol_kp();
  test_driver_direction_and_save_require_idle_and_block_enable();
  test_vendor_admission_preserves_pointer_identity();
  test_driver_direction_value_whitelist_and_cerb_only();
  test_driver_direction_write_verifies_and_marks_record_dirty();
  test_set_zero_waits_for_device_ack_and_invalidates_old_feedback();
  test_set_zero_rejects_active_pending_unbound_offline_and_busy();
  test_set_zero_timeout_and_unsupported_never_enable_or_save();
  test_runtime_device_parameter_writes_are_retired();
  test_missing_motion_feedback_blocks_snapshot_hold_and_target_valid();
  test_aged_motion_feedback_soft_stops_and_requires_explicit_enable();
  test_command_execution_deadline_is_not_renewed();
  test_control_state_projection_is_authoritative_without_motion();
  test_device_param_boot_verify_ok();
  test_boot_normalize_runs_before_refresh();
  test_boot_normalize_failure_state_before_refresh();
  test_boot_normalize_not_advanced_by_manual_write();
  test_manual_refresh_rejected_during_normalize_window();
  test_boot_normalize_skips_direction_without_record();
  test_dev_init_no_record_reports_without_gate();
  test_boot_normalize_skips_illegal_direction_value();
  test_enable_without_protection_needs_confirm();
  test_dev_init_flags_safety_mismatch_at_runtime();
  test_device_param_mismatch_reports_without_gate();
  test_device_param_migrated_record_flags_protect_off();
  test_device_param_missing_direction_baseline_reports();
  test_device_param_no_record_reports_on_direction();
  test_device_param_read_retry_recovers();
  test_device_param_unverified_reports_without_gate();
  test_device_param_pending_does_not_block_enable();
  test_device_param_runtime_mismatch_reports_only();
  test_device_param_partial_record_compare();
  test_device_param_view_exposes_record();
  test_param_view_carries_report_fields();
  test_device_param_four_reads_per_motor();
  test_device_param_reconnect_keeps_record();
  test_device_param_na_for_software_limit_models();
  test_stored_apply_does_not_override_refreshed_shadow();
  test_stored_params_apply_after_bind();
  test_cerb_refresh_params_transaction();
  test_vaxor_refresh_params_unsupported();
  test_refresh_rejected_before_bind();
  test_copy_topology();
  test_hold_step_emits_held_target_every_boundary();
  test_hold_step_yields_to_pending_p0();
  test_hold_step_linear_interpolation();
  test_hold_step_200hz_to_500hz_interpolation();
  test_impedance_limit_deducts_damping_and_caps_kd();
  test_clear_fault_protocol_capability();
  test_clear_fault_kernel_unsupported_without_protocol_support();
  test_policy_arms_atomically_with_clamped_gains();
  test_policy_generation_blocks_replay_rearm();
  test_policy_rejects_invalid_and_unbound();
  test_motion_state_reports_target_source();
  test_event_seq_is_monotonic();
  test_diagnostics_counters_are_exposed();
  test_status_exposes_device_safety_facts();
  run_all_tests();
  test_execute_config_five_kinds_and_node_id_routing();
  test_enable_stagger_by_can_bus();
  test_save_device_flash_dwells_500ms_between_stages();
  test_effective_profile_uses_device_p_max_and_v_max();
  test_bus_sync_mode();
  test_motor_core_audit_regressions();
  test_batch1_4_regressions();
  test_cerb_over_temperature_protection();
  test_phase1_p0_safety_invariants();
  test_tx_loss_p0_rearm();
  printf("test_motor_control: all passed\n");
  return 0;
}

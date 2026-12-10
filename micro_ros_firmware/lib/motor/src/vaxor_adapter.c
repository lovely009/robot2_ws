// Vaxor 25/30mm 协议 adapter：厂家字节布局、CAN-ID 推导、帧长与 FD 属性的唯一归属地，
// 内核只见 SI 关节侧量。编解码复用 motor_protocol.h 的纯 codec，本层只做「方向 + 单位 + ID」缝合。
// 单位：线协议位置/速度为电机轴（关节侧 × 减速比），前馈字段是 Iq 电流 A；关节扭矩 =
// Iq × Kt × 减速比 × 效率。反馈分 12B 回显帧 @0x701+4n（跟随控制边界）与 20B 状态帧
// @0x702+4n（20ms 心跳）。限位只在软件侧（Profile/Policy），无设备侧限位。

#include "motor_protocol_adapter.h"

#include <math.h>
#include <string.h>

// ===========================================================================
// VAXOR：MIT 控制、状态反馈与本地配置边界
// ===========================================================================
static bool vaxor_match_rx_frame(const motor_protocol_raw_frame_t *frame,
    uint16_t *out_node) {
  if (frame == NULL || out_node == NULL || frame->is_extended) {
    return false;
  }
  // 反馈段：reply = 基址 + stride*n（12B）、status = 基址 + stride*n（20B），
  // n ∈ 1..60。基址即 node 0 槽位，node 0 非法故用 > 基址排除。
  // 基址与 stride 取自 motor_protocol.h 的唯一来源，勿在此重定义。
  const uint32_t id = frame->can_id;
  const uint32_t stride = MOTOR_PROTOCOL_VAXOR_NODE_STRIDE;
  if (frame->dlc == 12U && id > MOTOR_PROTOCOL_VAXOR_REPLY_ID_BASE &&
      (id - MOTOR_PROTOCOL_VAXOR_REPLY_ID_BASE) % stride == 0U) {
    *out_node = (uint16_t)((id - MOTOR_PROTOCOL_VAXOR_REPLY_ID_BASE) / stride);
    return true;
  }
  if (frame->dlc == 20U && id > MOTOR_PROTOCOL_VAXOR_STATUS_ID_BASE &&
      (id - MOTOR_PROTOCOL_VAXOR_STATUS_ID_BASE) % stride == 0U) {
    *out_node = (uint16_t)((id - MOTOR_PROTOCOL_VAXOR_STATUS_ID_BASE) / stride);
    return true;
  }
  return false;
}

static void vaxor_fill_si(const motor_protocol_model_profile_t *profile,
    const motor_protocol_joint_state_t *wire,
    motor_protocol_measured_state_t *out) {
  // 线协议值 = 电机轴量；effort 字段由 codec 暂存 Iq(A)。
  out->current_a = (float)wire->effort;
  if (profile == NULL || profile->gear_ratio <= 0.0f) {
    out->position_rad = NAN;
    out->velocity_rad_s = NAN;
    out->effort_nm = NAN;
    return;
  }
  out->position_rad = (float)(wire->position / profile->gear_ratio);
  out->velocity_rad_s = (float)(wire->velocity / profile->gear_ratio);
  out->effort_nm = (float)(wire->effort * profile->torque_constant_nm_per_amp *
      profile->gear_ratio * profile->gear_efficiency);
}

static bool vaxor_decode_frame(const motor_protocol_model_profile_t *profile,
    uint16_t node,
    const motor_protocol_raw_frame_t *frame,
    motor_protocol_measured_state_t *out) {
  if (profile != NULL && profile->protocol != &motor_protocol_vaxor_adapter) {
    return false;
  }
  if (frame == NULL || out == NULL || frame->is_extended) {
    return false;
  }
  memset(out, 0, sizeof(*out));
  out->temperature_c = NAN; // vaxor 反馈帧（12B/20B）无温度字段
  out->voltage_v = NAN;
  out->position_rad = NAN;
  out->velocity_rad_s = NAN;
  out->effort_nm = NAN;

  motor_protocol_joint_state_t wire = {0};
  if (frame->can_id == motor_protocol_vaxor_reply_id(node) &&
      frame->dlc == 12U) {
    // 回显帧恒 12B（实时反馈，跟随控制边界 500Hz）；20B 状态帧只在 status-id。
    if (!motor_protocol_unpack_vaxor_feedback(frame->data, frame->dlc, &wire)) {
      return false;
    }
    out->has_motion_state = true;
    out->has_fault_status = false;
    out->has_status_fields = false;
    out->has_temperature = false;
    vaxor_fill_si(profile, &wire, out);
    return true;
  }
  if (frame->can_id == motor_protocol_vaxor_status_id(node) &&
      frame->dlc == 20U) {
    motor_protocol_vaxor_status_t status = {0};
    if (!motor_protocol_unpack_vaxor_status(frame->data, frame->dlc, &status)) {
      return false;
    }
    // 状态帧前 10 字节与 reply 同布局，运动量同样有效。
    if (!motor_protocol_unpack_vaxor_feedback(frame->data, frame->dlc, &wire)) {
      return false;
    }
    out->has_motion_state = true;
    vaxor_fill_si(profile, &wire, out);
    out->is_status_frame = true;
    out->has_fault_status = true;
    out->has_status_fields = true;
    out->has_temperature = false;
    out->voltage_v = (float)status.voltage_v;
    out->vendor_fault_code = status.fault;
    out->vendor_state = status.motor_state;
    out->calibration_state = status.calibration_state;
    out->drive_mode = status.mode;
    out->motor_type = status.motor_type;
    out->fault_active = status.fault != 0U;
    return true;
  }
  return false;
}

static bool vaxor_encode_mit_command(const motor_protocol_model_profile_t *profile,
    uint16_t node, uint8_t bus_index,
    const motor_protocol_control_intent_t *intent,
    motor_protocol_tx_frame_t *out) {
  if (profile == NULL || profile->protocol != &motor_protocol_vaxor_adapter ||
      intent == NULL || out == NULL) {
    return false;
  }
  if (!isfinite(intent->position_rad) || !isfinite(intent->velocity_rad_s) ||
      !isfinite(intent->effort_nm) || !isfinite(intent->kp) ||
      !isfinite(intent->kd) || profile->gear_ratio <= 0.0f) {
    return false;
  }
  const double torque_per_amp = (double)profile->torque_constant_nm_per_amp *
      profile->gear_ratio * profile->gear_efficiency;
  if (torque_per_amp <= 0.0) {
    return false; // Profile 换算参数不完整，拒绝生成运动帧
  }
  motor_protocol_joint_command_t wire = {0};
  wire.position = (double)intent->position_rad * profile->gear_ratio; // → 电机轴
  wire.velocity = (double)intent->velocity_rad_s * profile->gear_ratio;
  wire.kp = intent->kp;
  wire.kd = intent->kd;
  wire.feedforward = (double)intent->effort_nm / torque_per_amp; // N·m → Iq(A)
  memset(out, 0, sizeof(*out));
  out->bus_index = bus_index;
  out->tx_class = MOTOR_PROTOCOL_TX_CLASS_P1;
  out->can_id = motor_protocol_vaxor_command_id(node);
  out->size = 12U;
  out->is_fd = true;
  out->is_extended = false;
  out->is_brs = true;
  motor_protocol_pack_vaxor_command(&wire, out->data);
  return true;
}

static bool vaxor_encode_control_frame(uint16_t node, uint8_t bus_index,
    bool run, bool set_zero, uint8_t mode, motor_protocol_tx_class_t tx_class,
    motor_protocol_tx_frame_t *out) {
  if (out == NULL) {
    return false;
  }
  const motor_protocol_vaxor_control_t control = {run, set_zero, mode};
  memset(out, 0, sizeof(*out));
  out->bus_index = bus_index;
  out->tx_class = tx_class;
  out->can_id = motor_protocol_vaxor_control_id(node);
  out->size = 8U;
  out->is_fd = false;
  out->is_extended = false;
  out->is_brs = false;
  motor_protocol_pack_vaxor_control(&control, out->data);
  return true;
}

static bool vaxor_encode_control(uint16_t node, uint8_t bus_index, bool run,
    motor_protocol_tx_class_t tx_class,
    motor_protocol_tx_frame_t *out) {
  return vaxor_encode_control_frame(node, bus_index, run, false,
      MOTOR_PROTOCOL_MODE_MIT, tx_class, out);
}

static bool vaxor_encode_enable(const motor_protocol_model_profile_t *profile,
    uint16_t node, uint8_t bus_index,
    motor_protocol_tx_frame_t *out) {
  (void)profile;
  return vaxor_encode_control(node, bus_index, true, MOTOR_PROTOCOL_TX_CLASS_P1,
      out);
}

// TBD-SAFETY-01：软停暂取 MIT 阻尼帧（零目标 + 默认 kd，保持使能），
// 与既有经验行为一致；升级为 100ms 硬停的路径由内核负责。
static bool vaxor_encode_soft_stop(const motor_protocol_model_profile_t *profile,
    uint16_t node, uint8_t bus_index,
    motor_protocol_tx_frame_t *out) {
  if (profile == NULL || profile->protocol != &motor_protocol_vaxor_adapter ||
      out == NULL) {
    return false;
  }
  motor_protocol_control_intent_t damping = {0};
  damping.kd = profile->default_kd;
  damping.enable = true;
  if (!vaxor_encode_mit_command(profile, node, bus_index, &damping, out)) {
    return false;
  }
  out->tx_class = MOTOR_PROTOCOL_TX_CLASS_P0;
  return true;
}

static bool vaxor_encode_disable(const motor_protocol_model_profile_t *profile,
    uint16_t node, uint8_t bus_index,
    motor_protocol_tx_frame_t *out) {
  (void)profile;
  if (!vaxor_encode_control(node, bus_index, false, MOTOR_PROTOCOL_TX_CLASS_P0,
      out)) {
    return false;
  }
  return true;
}

static bool vaxor_encode_discovery_sync(uint8_t bus_index,
    motor_protocol_tx_frame_t *out) {
  (void)bus_index;
  (void)out;
  return false; // vaxor 靠 ~20ms 自主上报发现，无 SYNC 帧（ARD §25）
}

static uint8_t
vaxor_config_stage_count(const motor_protocol_model_profile_t *profile,
    const motor_protocol_config_request_t *request) {
  if (request == NULL) {
    return 0U;
  }
  (void)profile;
  // 模式切换 = 单阶段无响应事务：仅下发 stop(run=0,mode)，
  // 通电使能统一走受授权/STOP 门禁保护的 P0 武装链（禁止通过 P2 发送 run=1）。
  if (request->kind == MOTOR_PROTOCOL_CONFIG_SET_MODE) {
    return 1U;
  }
  if (request->kind == MOTOR_PROTOCOL_CONFIG_SET_ZERO) {
    return 1U;
  }
  return 0U; // 增益是本地 Policy；限位仅软件（不走设备事务）；
             // READ_IDENTITY 无读对象（设备无自报型号串）→ 内核回退到
             // "协议内唯一型号"兜底绑定。
}

static bool vaxor_config_stage_info(uint8_t stage,
    const motor_protocol_model_profile_t *profile,
    const motor_protocol_config_request_t *request,
    motor_protocol_config_stage_info_t *out) {
  (void)profile;
  if (request == NULL || out == NULL) {
    return false;
  }
  if (request->kind == MOTOR_PROTOCOL_CONFIG_SET_ZERO && stage == 0U) {
    out->waits_response = true;
    out->timeout_ms = 500U;
    out->param_raw_valid = false;
    out->param_slot = MOTOR_PROTOCOL_PARAM_SLOT_NONE;
    out->param_raw = 0U;
    return true;
  }
  if (request->kind != MOTOR_PROTOCOL_CONFIG_SET_MODE || stage >= 1U) {
    return false;
  }
  out->waits_response = false;
  out->timeout_ms = 0U;
  // Vaxor 限位是内核本地软限位（CAP_LIMIT_SOFTWARE），没有设备端参数对象：
  // 阶段不带设备端原值，不参与上电比对。
  out->param_raw_valid = false;
  out->param_slot = MOTOR_PROTOCOL_PARAM_SLOT_NONE;
  out->param_raw = 0U;
  return true;
}

static bool vaxor_config_encode_stage(
    uint8_t stage, const motor_protocol_model_profile_t *profile, uint16_t node,
    uint8_t bus_index, const motor_protocol_config_request_t *request,
    motor_protocol_tx_frame_t *out) {
  if (request == NULL || out == NULL) {
    return false;
  }
  (void)profile;
  if (request->kind == MOTOR_PROTOCOL_CONFIG_SET_ZERO && stage == 0U) {
    // 厂家协议指令 0004：停机(Data0=0) + 设当前位置为零点(Data1=1) + 切 MIT 模式(Data2=0)
    return vaxor_encode_control_frame(node, bus_index, false, true,
        MOTOR_PROTOCOL_MODE_MIT, MOTOR_PROTOCOL_TX_CLASS_P2, out);
  }
  if (request->kind != MOTOR_PROTOCOL_CONFIG_SET_MODE || stage >= 1U ||
      request->mode > (uint8_t)MOTOR_PROTOCOL_MODE_POSITION) {
    return false;
  }
  if (!vaxor_encode_control(node, bus_index, false, MOTOR_PROTOCOL_TX_CLASS_P2, out)) {
    return false;
  }
  out->data[2] = request->mode; // control 帧第 3 字节为模式
  return true;
}

static motor_protocol_stage_outcome_t vaxor_config_on_response(
    uint8_t stage, const motor_protocol_model_profile_t *profile,
    const motor_protocol_config_request_t *request,
    const motor_protocol_raw_frame_t *response,
    motor_protocol_read_buffer_t *read_out) {
  (void)read_out;
  if (request != NULL && request->kind == MOTOR_PROTOCOL_CONFIG_SET_ZERO &&
      stage == 0U) {
    if (response == NULL || response->is_extended || response->dlc != 20U ||
        profile == NULL || profile->gear_ratio <= 0.0f) {
      return MOTOR_PROTOCOL_STAGE_IGNORE;
    }
    motor_protocol_vaxor_status_t status = {0};
    if (!motor_protocol_unpack_vaxor_status(response->data, response->dlc, &status)) {
      return MOTOR_PROTOCOL_STAGE_IGNORE;
    }
    if (status.fault != 0U) {
      return MOTOR_PROTOCOL_STAGE_FAIL;
    }
    motor_protocol_joint_state_t wire = {0};
    if (!motor_protocol_unpack_vaxor_feedback(response->data, response->dlc,
            &wire)) {
      return MOTOR_PROTOCOL_STAGE_IGNORE;
    }
    const double joint_pos = wire.position / (double)profile->gear_ratio;
    if (isfinite(joint_pos) && fabs(joint_pos) <= 0.05) {
      return MOTOR_PROTOCOL_STAGE_ADVANCE;
    }
    return MOTOR_PROTOCOL_STAGE_IGNORE;
  }
  return MOTOR_PROTOCOL_STAGE_ADVANCE; // 无响应阶段，不可达
}

const motor_protocol_adapter_t motor_protocol_vaxor_adapter = {
  .protocol_name = "vaxor",
  .protocol_id = MOTOR_PROTOCOL_ID_VAXOR,
  .adapter_caps = 0U,
  .sdo_response_id_base = 0U,
  .node_id_min = 1U,
  .node_id_max = 60U,
  .offline_timeout_ms = 100U,   // TBD-SAFETY-03 占位：5×20ms 自主上报
  .enable_settle_ms = 0U,       // 使能后即可发运动目标（既有经验行为）
  .autonomous_feedback = true,
  .config_verify_required = true,   // 模式切换无厂家确认对象（TBD-CONFIG-01）
  .p1_batch_max = 1U,
  .validate_position_limits = NULL,
  .match_rx_frame = vaxor_match_rx_frame,
  // 无 SDO/事务应答对象：match 命中的 12B 回显帧与 20B 状态帧都是存在证据。
  .is_discovery_frame = NULL,
  .decode_frame = vaxor_decode_frame,
  .encode_mit_command = vaxor_encode_mit_command,
  .encode_enable = vaxor_encode_enable,
  .encode_soft_stop = vaxor_encode_soft_stop,
  .encode_disable = vaxor_encode_disable,
  .encode_discovery_sync = vaxor_encode_discovery_sync,
  .config_stage_count = vaxor_config_stage_count,
  .config_stage_info = vaxor_config_stage_info,
  .config_encode_stage = vaxor_config_encode_stage,
  .config_on_response = vaxor_config_on_response,
};

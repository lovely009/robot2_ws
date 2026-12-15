// motor_control 内核主体：初始化、会话/授权、2ms/500Hz 控制边界、1ms 服务、TX 收集与状态/事件副本。
//
// 不依赖 ROS/HAL/FreeRTOS/control_mailbox；厂家字节只经 motor_protocol 的 adapter 接口；一切时序
// 判定用 MCU 单调时基毫秒。
// 安全要点：P0 帧（软停/失能）推送失败不静默丢弃——先驱逐最旧非 P0 帧腾位，仍失败则挂 p0_pending
// 由 service 逐节拍重发，新 MIT/使能帧成功出队后作废（过期重试帧不得晚于新安全意图出门）。
// 受控集合 = ACTIVE ∪ READY_DISABLED(已使能)；apply 前置 staleness 门：age>30ms 不下发目标、
// age>100ms 撤权，过期快照不记录、不复位级联去重标志。

#include "motor_control_internal.h"

#include <math.h>
#include <string.h>

// ---------------------------------------------------------------------------
// 内部工具
// ---------------------------------------------------------------------------

motor_control_entry_t *motor_control_find_entry(motor_control_context_t *ctx,
    uint16_t motor_id) {
  if (ctx == NULL) {
    return NULL;
  }
  if (motor_id < sizeof(ctx->id_slot_hint)) {
    const uint8_t hint = ctx->id_slot_hint[motor_id];
    if (hint < ctx->entry_count && ctx->entries[hint].used &&
        ctx->entries[hint].motor_id == motor_id) {
      return &ctx->entries[hint];
    }
  }
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    if (ctx->entries[i].used && ctx->entries[i].motor_id == motor_id) {
      if (motor_id < sizeof(ctx->id_slot_hint)) {
        ctx->id_slot_hint[motor_id] = (uint8_t)i;
      }
      return &ctx->entries[i];
    }
  }
  return NULL;
}

// ---------------------------------------------------------------------------
// 生命周期管理
// ---------------------------------------------------------------------------

// 生产单例（库内静态分配；app 经 motor_control_instance() 只拿到不透明指针）。
static motor_control_context_t g_motor_control_instance;

motor_control_context_t *motor_control_instance(void) {
  return &g_motor_control_instance;
}

void motor_control_init(motor_control_context_t *ctx,
    const motor_protocol_adapter_t *const *adapters,
    size_t adapter_count) {
  if (ctx == NULL) {
    return;
  }
  memset(ctx, 0, sizeof(*ctx));
  ctx->adapters = adapters;
  ctx->adapter_count = adapters != NULL ? adapter_count : 0U;
  // 安全默认：未授权、无快照。任务层启动时把 mailbox 的授权电平转发进来。
  ctx->authorized = false;
  ctx->require_new_snapshot = false;
  ctx->enable_bus_index = UINT8_MAX;
  ctx->param_revision = 1U;
}

// 撤销运动授权的统一安全路径（ARD §13.2/§13.3/§33）。
void motor_control_revoke_motion(motor_control_context_t *ctx, uint32_t now_ms) {
  if (ctx == NULL) {
    return;
  }
  const bool was_authorized = ctx->authorized;
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used) {
      continue;
    }
    if (entry->motion_enabled) {
      // 推送失败不静默：p0_pending 挂起，service 逐节拍重发失能帧。
      (void)motor_control_send_p0(ctx, entry, MOTOR_CONTROL_P0_DISABLE);
    }
    entry->motion_enabled = false;
    entry->enable_pending = false;
    motor_control_clear_motion_intent(entry);
    entry->motion_authorized = false;
    // Revoking a host lease/session also disarms policy. The stored generation
    // remains the high-water mark, so a replay cannot arm the next lease.
    entry->policy_enable = false;
    // 中止进行中的事务（配置请求回 UNCONFIRMED；身份读取待重连重发）。
    motor_control_abort_tx(ctx, entry, now_ms);
    if (entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE ||
        entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP) {
      entry->lifecycle = MOTOR_CONTROL_LIFECYCLE_READY_DISABLED;
      motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_DISABLE,
          entry->motor_id, entry->bus_index,
          MOTOR_CONTROL_FAULT_NONE, 0U);
    }
  }
  ctx->authorized = false;
  ctx->require_new_snapshot = true; // 恢复必须等新的完整快照（禁止复用旧目标）
  if (was_authorized) {
    motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_AUTHORIZATION_LOST,
        0U, 0U, MOTOR_CONTROL_FAULT_NONE, 0U);
  }
}

void motor_control_set_agent_connected(motor_control_context_t *ctx, bool connected,
    uint32_t now_ms) {
  if (ctx == NULL) {
    return;
  }
  if (connected) {
    ctx->agent_connected = true;
    ctx->agent_ever_connected = true;
    return;
  }
  ctx->agent_connected = false;
  if (ctx->agent_ever_connected) {
    // 曾连接后断链：立即协议级停机/失能并清授权，不等 100ms（ARD §13.2）。
    motor_control_revoke_motion(ctx, now_ms);
  }
}

bool motor_control_is_authorized(const motor_control_context_t *ctx) {
  return ctx != NULL && ctx->authorized;
}

bool motor_control_set_authorization(motor_control_context_t *ctx, bool authorized,
    uint32_t now_ms) {
  if (ctx == NULL) {
    return false;
  }
  if (authorized) {
    if (ctx->agent_ever_connected && !ctx->agent_connected) {
      return false; // 断链期间不得授权
    }
    ctx->authorized = true;
    // 全局授权重立非冻结态表项的逐电机授权位（断链/超时撤权的恢复路径）。
    // FAULT/OFFLINE/CONFIG_CONFLICT 冻结态不自动复立——逐电机恢复只能显式
    // SET_ENABLE(true) + 新鲜完整快照；其中跨总线身份冲突锁存无运行期解除
    // 路径，只能整机重启（ARD §36 安全语义）。
    for (size_t i = 0; i < ctx->entry_count; ++i) {
      if (ctx->entries[i].used &&
          ctx->entries[i].lifecycle != MOTOR_CONTROL_LIFECYCLE_FAULT &&
          ctx->entries[i].lifecycle != MOTOR_CONTROL_LIFECYCLE_OFFLINE &&
          ctx->entries[i].lifecycle !=
          MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT) {
        ctx->entries[i].motion_authorized = true;
      }
    }
    return true;
  }
  motor_control_revoke_motion(ctx, now_ms);
  return true;
}

bool motor_control_bind_profile(motor_control_context_t *ctx, uint16_t motor_id,
    size_t profile_index, uint32_t now_ms) {
  if (ctx == NULL || profile_index >= motor_control_profile_count()) {
    return false;
  }
  return motor_control_bind_profile_ptr(ctx, motor_id,
      motor_control_profile_at(profile_index),
      now_ms);
}

bool motor_control_bind_profile_ptr(motor_control_context_t *ctx, uint16_t motor_id,
    const motor_protocol_model_profile_t *profile,
    uint32_t now_ms) {
  if (ctx == NULL || profile == NULL) {
    return false;
  }
  motor_control_entry_t *entry = motor_control_find_entry(ctx, motor_id);
  if (entry == NULL) {
    // 设备未发现：无表项（bus_index=0），仍回告 PROFILE_REJECTED，避免
    // 上层请求悬挂。
    motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_PROFILE_REJECTED,
        motor_id, 0U,
        MOTOR_CONTROL_FAULT_PROFILE_UNAVAILABLE, 0U);
    return false;
  }
  // 门禁：只允许未定型的发现/识别/就绪态换绑；运行中（ACTIVE/SAFE_STOP）与
  // 异常态（FAULT/OFFLINE/CONFIG_CONFLICT）一律拒绝，防止运动中换算比突变。
  if (entry->lifecycle != MOTOR_CONTROL_LIFECYCLE_DISCOVERED &&
      entry->lifecycle != MOTOR_CONTROL_LIFECYCLE_IDENTIFYING &&
      entry->lifecycle != MOTOR_CONTROL_LIFECYCLE_READY_DISABLED) {
    entry->last_failure_reason = MOTOR_CONTROL_FAULT_PROFILE_UNAVAILABLE;
    motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_PROFILE_REJECTED,
        motor_id, entry->bus_index,
        MOTOR_CONTROL_FAULT_PROFILE_UNAVAILABLE, 0U);
    return false;
  }
  if (profile->protocol != entry->adapter) {
    // 协议身份不符：按能力冲突拒绝，不得绑定（ARD §9.3）。
    entry->last_failure_reason = MOTOR_CONTROL_FAULT_PROFILE_UNAVAILABLE;
    motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_PROFILE_REJECTED,
        motor_id, entry->bus_index,
        MOTOR_CONTROL_FAULT_PROFILE_UNAVAILABLE, 0U);
    return false;
  }
  entry->profile = profile;
  motor_control_set_default_device_shadow(entry);
  motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_PROFILE_BOUND, motor_id,
      entry->bus_index, MOTOR_CONTROL_FAULT_NONE, 0U);
  // 身份确认完成 → 识别态收敛到 READY_DISABLED（ARD §9：DISCOVERED→IDENTIFYING
  // →READY_DISABLED；绑定即识别来源，Vaxor-80 不在目录 → 永远无法到这）。
  if (entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_DISCOVERED ||
      entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_IDENTIFYING) {
    entry->lifecycle = MOTOR_CONTROL_LIFECYCLE_READY_DISABLED;
    motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_READY, motor_id,
        entry->bus_index, MOTOR_CONTROL_FAULT_NONE, 0U);
  }
  return true;
}

// ---------------------------------------------------------------------------
// 2ms/500Hz 控制边界（当前运行时配置）
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// 逐电机目标应用（快照通道与轨迹通道共用）
//
// 两条命令源（完整快照 / 多点轨迹）必须共用同一套门禁与钳制：否则会
// 出现「快照走限位、轨迹不走」这类只有一条路径才有的安全缺口。
// ---------------------------------------------------------------------------

#define MOTOR_CONTROL_MOTION_FEEDBACK_TIMEOUT_MS 100U

// 真实运动反馈门：链路在线或 SDO 应答不能替代位置/速度测量。
bool motor_control_entry_motion_feedback_fresh(const motor_control_entry_t *entry,
    uint32_t now_ms) {
  if (!entry->has_measured || !entry->has_motion_rx) {
    return false;
  }
  // ISR 帧戳可比任务采样超前数毫秒；最多容忍 2ms。真正的过期仍按
  // >100ms 拒绝，且用有符号差避免超前时间戳被无符号下溢成“超老”。
  const int32_t age_ms =
      (int32_t)(now_ms - entry->last_motion_rx_tick_ms);
  return age_ms >= -2 &&
         age_ms <= (int32_t)MOTOR_CONTROL_MOTION_FEEDBACK_TIMEOUT_MS;
}

// 生命周期门：目标只作用于受控集合与使能序列窗口（ARD §13.1）。
bool motor_control_entry_target_eligible(const motor_control_entry_t *entry) {
  return entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE ||
         entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP ||
         entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED;
}

// 运动前置门：全局授权、逐电机使能与授权、型号绑定、模式事务互斥。
// 设备参数核对仅报告，不参与运动授权。
bool motor_control_entry_may_move(const motor_control_context_t *ctx,
    const motor_control_entry_t *entry, uint32_t now_ms) {
  if (!ctx->authorized || ctx->require_new_snapshot ||
      entry->require_new_snapshot) {
    return false; // 无授权/全局或单轴待新证据：不得产生运动帧
  }
  if (!entry->policy_enable) {
    return false; // 逐电机 Enable 关闭（恢复须显式 SET_ENABLE(true)）
  }
  if (!entry->motion_authorized) {
    return false; // 授权位已清（故障/离线/撤权）：不得自动恢复（ARD §36）
  }
  if (!motor_control_entry_motion_feedback_fresh(entry, now_ms)) {
    return false; // 真实运动量缺失/过期：其它帧刷新 last_rx 也不得续租
  }
  if (entry->profile == NULL) {
    return false; // 未绑定型号：不可控
  }
  if (!motor_control_dev_params_allow_motion(entry)) {
    return false; // 无有效表项；参数核对结果不拦截运动
  }
  if (entry->tx_active && entry->tx_kind == MOTOR_PROTOCOL_CONFIG_SET_MODE) {
    return false; // 模式事务独占该电机的使能序列
  }
  return true;
}

// 调用方必须先过 entry_target_eligible 与 entry_may_move。
static void entry_apply_target(motor_control_context_t *ctx,
    motor_control_entry_t *entry, size_t index,
    float position, float velocity, float effort,
    const motor_control_command_snapshot_t *snapshot,
    uint32_t now_ms, bool emit) {
  // Policy 软件限位（Vaxor，打包前钳制——ARD §26.1）；限位标志逐拍重算，
  // 不粘滞（目标回到限内即清除）。
  float target_pos = position;
  float target_vel = velocity;
  float target_effort = effort;
  const motor_protocol_model_profile_t *profile = entry->profile;
  entry->limit_flags &= ~(MOTOR_PROTOCOL_LIMIT_POS_MIN | MOTOR_PROTOCOL_LIMIT_POS_MAX |
      MOTOR_PROTOCOL_LIMIT_VEL |
      MOTOR_PROTOCOL_LIMIT_EFFORT);
  if (entry->has_soft_limits &&
      (profile->capability_flags & MOTOR_PROTOCOL_CAP_LIMIT_SOFTWARE) != 0U) {
    if (target_pos < entry->soft_min_rad) {
      target_pos = entry->soft_min_rad;
      entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_POS_MIN;
    } else if (target_pos > entry->soft_max_rad) {
      target_pos = entry->soft_max_rad;
      entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_POS_MAX;
    }
  }
  // 软件速度限值（仅 CAP_LIMIT_SOFTWARE 型号；双向对称）。
  if (entry->has_soft_vel_limit &&
      (profile->capability_flags & MOTOR_PROTOCOL_CAP_LIMIT_SOFTWARE) != 0U) {
    if (target_vel > entry->soft_max_velocity_rad_s) {
      target_vel = entry->soft_max_velocity_rad_s;
      entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_VEL;
    } else if (target_vel < -entry->soft_max_velocity_rad_s) {
      target_vel = -entry->soft_max_velocity_rad_s;
      entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_VEL;
    }
  }
  // Profile 峰值钳制（已确认型号才有峰值；0 = 未确认不钳）。
  if (profile->peak_torque_nm > 0.0f) {
    if (target_effort > profile->peak_torque_nm) {
      target_effort = profile->peak_torque_nm;
      entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_EFFORT;
    } else if (target_effort < -profile->peak_torque_nm) {
      target_effort = -profile->peak_torque_nm;
      entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_EFFORT;
    }
  }
  // 软件力矩限值（在峰值钳制之后，只可能更严——设置时已钳到型号峰值）。
  if (entry->has_soft_torque_limit &&
      (profile->capability_flags & MOTOR_PROTOCOL_CAP_LIMIT_SOFTWARE) != 0U) {
    if (target_effort > entry->soft_max_torque_nm) {
      target_effort = entry->soft_max_torque_nm;
      entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_EFFORT;
    } else if (target_effort < -entry->soft_max_torque_nm) {
      target_effort = -entry->soft_max_torque_nm;
      entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_EFFORT;
    }
  }

  if (entry->has_target && entry->motion_enabled && !entry->enable_pending) {
    float cur_pos = target_pos;
    float cur_vel = target_vel;
    motor_control_entry_interpolated_state(entry, now_ms, &cur_pos, &cur_vel);
    entry->prev_target_position_rad = cur_pos;
    entry->prev_target_velocity_rad_s = cur_vel;
    const uint32_t dt = now_ms - entry->target_start_tick_ms;
    entry->target_span_ms = (dt >= 2U && dt <= 25U) ? dt : 20U;
    entry->has_prev_target = true;
  } else {
    entry->has_prev_target = false;
    entry->target_span_ms = 20U;
  }
  entry->target_start_tick_ms = now_ms;
  entry->has_target = true;
  entry->target_position_rad = target_pos;
  entry->target_velocity_rad_s = target_vel;
  entry->target_effort_nm = target_effort;
  motor_control_entry_interpolated_state(entry, now_ms, &entry->interp_position_rad,
      &entry->interp_velocity_rad_s);
  // motion_authorized 不因目标出现而自动复立：撤销后只能由
  // set_authorization(true) 或 SET_ENABLE(true) 显式重立（ARD §36）。

  if (!emit) {
    entry->fresh_target_pending = true;
    return; // admit the new values/deadline now; no physical motion until a boundary
  }
  entry->fresh_target_pending = false;
  motor_control_entry_emit_target(ctx, entry, index, snapshot, now_ms, true);
}

bool motor_control_snapshot_contains(const motor_control_command_snapshot_t *snapshot,
    uint16_t motor_id, const motor_control_snapshot_target_t **out) {
  for (uint8_t i = 0; i < snapshot->target_count; ++i) {
    if (snapshot->targets[i].motor_id == motor_id) {
      *out = &snapshot->targets[i];
      return true;
    }
  }
  return false;
}

static bool apply_command_snapshot(
    motor_control_context_t *ctx, const motor_control_command_snapshot_t *snapshot,
    uint32_t now_ms, bool emit) {
  if (ctx == NULL || snapshot == NULL) {
    return false;
  }

  // 校验（ARD §11.3 步骤 2-6 / §15.5）：非法快照整体拒绝，绝不部分采纳。
  // 用 37B 槽位索引表将查重与下方受控集合匹配均降至 O(N)，消除 37×37 线性扫描。
  uint8_t target_idx_by_slot[MOTOR_CONTROL_MAX_MOTORS];
  memset(target_idx_by_slot, 0xFF, sizeof(target_idx_by_slot));
  bool rejected = false;
  uint16_t reject_reason = MOTOR_CONTROL_FAULT_NONE;
  if (snapshot->target_count > MOTOR_CONTROL_MAX_SNAPSHOT_TARGETS) {
    rejected = true;
    reject_reason = MOTOR_CONTROL_FAULT_PROTOCOL_ERROR;
  }
  for (uint8_t i = 0; !rejected && i < snapshot->target_count; ++i) {
    const motor_control_snapshot_target_t *t = &snapshot->targets[i];
    if (!isfinite(t->position_rad) || !isfinite(t->velocity_rad_s) ||
        !isfinite(t->effort_nm)) {
      rejected = true;
      reject_reason = MOTOR_CONTROL_FAULT_PROTOCOL_ERROR;
      break;
    }
    const motor_control_entry_t *found = motor_control_find_entry(ctx, t->motor_id);
    if (found == NULL) {
      rejected = true; // 不存在/未注册设备（ARD §15.5）
      reject_reason = MOTOR_CONTROL_FAULT_CONFIG_CONFLICT;
      break;
    }
    const size_t slot = (size_t)(found - ctx->entries);
    if (target_idx_by_slot[slot] != 0xFFU) {
      rejected = true; // 重复 motor_id
      reject_reason = MOTOR_CONTROL_FAULT_CONFIG_CONFLICT;
      break;
    }
    target_idx_by_slot[slot] = i;
  }
  // 序号仅作诊断；时效门采用本地接收时间的 30/100ms 级联。
  if (rejected) {
    ctx->snapshot_rejected_count++;
    motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_SNAPSHOT_REJECTED,
        0U, 0U, reject_reason, 0U);
    return false;
  }

  // 拒绝超前于当前单调时钟超过 2ms 的异常未来时间戳，防后续无符号下溢。
  if ((int32_t)(now_ms - snapshot->received_tick_ms) < -2) {
    ctx->snapshot_rejected_count++;
    motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_SNAPSHOT_REJECTED,
        0U, 0U, MOTOR_CONTROL_FAULT_PROTOCOL_ERROR, 0U);
    return false;
  }

  // staleness 门（ARD §51.3：先判定会话/100ms/30ms，再做逐电机处理）。
  // 过期快照触发对应安全动作但不记录、不复位级联去重标志——它不是"新鲜证据"。
  const uint32_t snapshot_age =
      motor_control_signed_age_ms(now_ms, snapshot->received_tick_ms);
  if (snapshot_age > MOTOR_CONTROL_SNAPSHOT_DISABLE_MS) {
    motor_control_revoke_motion(ctx, now_ms);
    ctx->snapshot_disable_done = true;
    ctx->snapshot_soft_stop_active = true;
    return true;
  }
  if (snapshot_age > MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS) {
    for (size_t i = 0; i < ctx->entry_count; ++i) {
      motor_control_soft_stop_entry(ctx, &ctx->entries[i], now_ms);
    }
    ctx->snapshot_soft_stop_active = true;
    return true;
  }

  // 同一个绝对截止贯穿接收、排队、执行；无效输入不刷新租约。
  const uint32_t remaining = snapshot->valid_until_tick_ms - now_ms;
  if (remaining == 0U || remaining > MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS) {
    ++ctx->snapshot_rejected_count;
    return false;
  }

  // 接受：freshness 基准 = mailbox 记录的本地接收 tick（ARD §12.2）。
  ctx->have_snapshot = true;
  ctx->last_snapshot_tick_ms = snapshot->received_tick_ms;
  ctx->last_snapshot_sequence = snapshot->sequence;
  ctx->snapshot_deadline_tick_ms = snapshot->valid_until_tick_ms;
  ctx->require_new_snapshot = false;
  ctx->snapshot_soft_stop_active = false;
  ctx->snapshot_disable_done = false;
  ctx->snapshot_accepted_count++;

  // 受控集合逐台处理（ARD §11.3 步骤 10-12 / §51.3）。
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used || !motor_control_entry_target_eligible(entry)) {
      continue;
    }

    const uint8_t target_idx = target_idx_by_slot[i];
    if (target_idx == 0xFFU) {
      // 受控集合缺席 → 软停（ARD §13.1，禁止沿用旧目标）。
      motor_control_soft_stop_entry(ctx, entry, now_ms);
      continue;
    }
    const motor_control_snapshot_target_t *target = &snapshot->targets[target_idx];
    // 新鲜快照已显式包含本轴：解除该轴的离线/重连旧快照隔离门禁。
    entry->require_new_snapshot = false;
    if (!motor_control_entry_may_move(ctx, entry, now_ms)) {
      continue;
    }
    entry_apply_target(ctx, entry, i, target->position_rad, target->velocity_rad_s,
        target->effort_nm, snapshot, now_ms, emit);
  }
  return true;
}

bool motor_control_apply_command_snapshot(motor_control_context_t *ctx,
    const motor_control_command_snapshot_t *snapshot, uint32_t now_ms) {
  return apply_command_snapshot(ctx, snapshot, now_ms, true);
}
bool motor_control_admit_command_snapshot(motor_control_context_t *ctx,
    const motor_control_command_snapshot_t *snapshot, uint32_t now_ms) {
  return apply_command_snapshot(ctx, snapshot, now_ms, false);
}

// ---------------------------------------------------------------------------
// 每控制边界对快照目标进行 50Hz→200Hz 线性插帧并重发，命令率不依赖上行到达率。
// 仅保持 ≤30ms 的新鲜快照；超时不外推，保持在目标值并由 freshness 门软停。
void motor_control_hold_step(motor_control_context_t *ctx, uint32_t now_ms) {
  if (ctx == NULL || !ctx->have_snapshot) {
    return;
  }
  // 快照过期即停发：过了这条线由 service_snapshot_freshness 走软停/撤权，
  // 保持重发绝不能把它盖过去。
  const uint32_t remaining = ctx->snapshot_deadline_tick_ms - now_ms;
  if (remaining == 0U || remaining > MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS ||
      motor_control_signed_age_ms(now_ms, ctx->last_snapshot_tick_ms) >
          MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS) {
    return;
  }
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used || !motor_control_entry_target_eligible(entry)) {
      continue;
    }
    // 只在"有已受理目标"时保持；缺席快照已在受理时软停并清 has_target。
    if (!entry->has_target) {
      continue;
    }
    // 同拍内刚由 apply_command_snapshot(emit=true) 发出过目标帧，避免 control_boundary 重复编码 37 轴。
    if (entry->has_commanded && entry->last_commanded_tick_ms == now_ms &&
        !entry->fresh_target_pending && entry->motion_enabled) {
      continue;
    }
    if ((entry->fresh_target_pending || !entry->motion_enabled) &&
        motor_control_entry_may_move(ctx, entry, now_ms)) {
      const bool fresh = entry->fresh_target_pending;
      entry->fresh_target_pending = false;
      motor_control_entry_emit_target(ctx, entry, i, NULL, now_ms, fresh);
      continue;
    }
    // 未使能（错峰排队中）/整定窗内不发运动目标；整定窗内续发对齐实测角的零增益 0xCC。
    // 有挂起的 P0（软停/失能/使能重试）时必须让安全帧先出去。
    if (!entry->motion_enabled || entry->p0_pending) {
      continue;
    }
    if (!motor_control_entry_may_move(ctx, entry, now_ms)) {
      continue;
    }
    if (entry->enable_pending) {
      (void)motor_control_entry_push_enable_hold(ctx, entry, i, now_ms);
      continue;
    }
    motor_control_entry_interpolated_state(entry, now_ms, &entry->interp_position_rad,
        &entry->interp_velocity_rad_s);
    (void)motor_control_entry_push_mit(ctx, entry, i, now_ms, false);
  }
}

bool motor_control_apply_policy(motor_control_context_t *ctx,
    const motor_control_policy_snapshot_t *snapshot,
    uint32_t now_ms) {
  if (ctx == NULL || snapshot == NULL) {
    return false;
  }
  // 整条校验：非法即整条拒绝，绝不部分采纳（与命令快照同口径）。
  if (snapshot->target_count > MOTOR_CONTROL_MAX_MOTORS) {
    ctx->policy_rejected_count++;
    return false;
  }
  for (uint8_t i = 0U; i < snapshot->target_count; ++i) {
    const motor_control_policy_target_t *target = &snapshot->targets[i];
    if (!isfinite(target->kp) || !isfinite(target->kd) || target->kp < 0.0f ||
        target->kd < 0.0f || !isfinite(target->max_spring_torque_nm) ||
        (target->max_spring_torque_nm < 0.0f &&
         target->max_spring_torque_nm != MOTOR_CONTROL_SPRING_TORQUE_KEEP)) {
      ctx->policy_rejected_count++;
      return false;
    }
    for (uint8_t j = (uint8_t)(i + 1U); j < snapshot->target_count; ++j) {
      if (snapshot->targets[j].motor_id == target->motor_id) {
        ctx->policy_rejected_count++; // 同一台出现两次：哪一条算数没有定义
        return false;
      }
    }
  }
  ctx->policy_accepted_count++;
  // 稀疏策略逐台处理；单台拒绝不影响其余，结果经 CONFIG_RESULT 可见。
  for (uint8_t i = 0U; i < snapshot->target_count; ++i) {
    motor_control_entry_t *entry =
        motor_control_find_entry(ctx, snapshot->targets[i].motor_id);
    if (entry == NULL) {
      motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_CONFIG_RESULT,
          snapshot->targets[i].motor_id, 0U,
          MOTOR_PROTOCOL_CONFIG_INVALID,
          snapshot->request_id);
      continue;
    }
    motor_protocol_config_request_t request = {0};
    request.request_id = snapshot->request_id;
    request.motor_id = snapshot->targets[i].motor_id;
    request.kind = MOTOR_PROTOCOL_CONFIG_SET_POLICY;
    request.enable = snapshot->targets[i].enabled;
    request.kp = snapshot->targets[i].kp;
    request.kd = snapshot->targets[i].kd;
    request.policy_generation = snapshot->policy_generation;
    // 显式确认位须传到保护关闭时的武装门禁。
    request.confirm_unprotected = snapshot->targets[i].confirm_unprotected;
    request.max_spring_torque_nm = snapshot->targets[i].max_spring_torque_nm;
    (void)motor_control_apply_policy_entry(ctx, entry, &request, now_ms);
  }
  return true;
}

void motor_control_soft_stop_entry(motor_control_context_t *ctx,
    motor_control_entry_t *entry, uint32_t now_ms) {
  if (entry == NULL || !entry->used) {
    return;
  }
  // 受控集合（ARD §13.1 DERIVED）：ACTIVE，或已使能但尚在使能序列中的
  // READY_DISABLED（CERB 使能整定窗内的电机同样必须被软停覆盖）。
  const bool in_controlled_set =
      entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE ||
      (entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED &&
      entry->motion_enabled);
  if (in_controlled_set) {
    // 仅在进入软停的迁移沿发帧（去重，防 500Hz P0 刷屏）。
    // 编码失败/队列满都挂起重试（安全帧不静默消失），计数在 helper 内。
    (void)motor_control_send_p0(ctx, entry, MOTOR_CONTROL_P0_SOFT_STOP);
    entry->lifecycle = MOTOR_CONTROL_LIFECYCLE_SAFE_STOP;
    entry->soft_stop_started_tick_ms = now_ms;
    motor_control_clear_motion_intent(entry);
    motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_SOFT_STOP,
        entry->motor_id, entry->bus_index,
        MOTOR_CONTROL_FAULT_NONE, 0U);
  }
}

// ---------------------------------------------------------------------------
// 1ms 服务节拍（ARD §11.2 / §51.2 的运行时侧）
// ---------------------------------------------------------------------------

static void service_lifecycle_advance(motor_control_context_t *ctx, uint32_t now_ms) {
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used) {
      continue;
    }
    // 重连后的识别流（ARD §36）：DISCOVERED → IDENTIFYING；身份此前已确认且
    // Profile 仍在 → 识别立即完成，收敛 READY_DISABLED。
    if (entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_IDENTIFYING &&
        entry->profile != NULL) {
      entry->lifecycle = MOTOR_CONTROL_LIFECYCLE_READY_DISABLED;
      motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_READY,
          entry->motor_id, entry->bus_index,
          MOTOR_CONTROL_FAULT_NONE, 0U);
    }
  }
}

static void service_p0_retries(motor_control_context_t *ctx, uint32_t now_ms) {
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used || !entry->p0_pending) {
      continue;
    }
    const uint8_t kind = entry->p0_kind;
    motor_protocol_tx_frame_t frame = {0};
    bool encoded = false;
    if (entry->p0_retry_frame_valid) {
      frame = entry->p0_retry_frame;
      encoded = true;
    } else {
      motor_protocol_model_profile_t scratch;
      const motor_protocol_model_profile_t *eff = motor_control_effective_profile(entry, &scratch);
      if (kind == MOTOR_CONTROL_P0_SOFT_STOP &&
          entry->adapter != NULL && eff != NULL &&
          entry->adapter->encode_soft_stop != NULL) {
        encoded = entry->adapter->encode_soft_stop(eff, entry->node,
            entry->bus_index, &frame);
      } else if (kind == MOTOR_CONTROL_P0_DISABLE &&
          entry->adapter != NULL && entry->adapter->encode_disable != NULL) {
        encoded = entry->adapter->encode_disable(eff, entry->node,
            entry->bus_index, &frame);
      } else if (kind == MOTOR_CONTROL_P0_ENABLE &&
          entry->adapter != NULL && eff != NULL &&
          entry->adapter->encode_enable != NULL) {
        encoded = entry->adapter->encode_enable(eff, entry->node,
            entry->bus_index, &frame);
      } else {
        encoded = false;
      }
    }
    if (!encoded) {
      entry->p0_pending = false; // 编码不了的安全帧不再重试（计数可见）
      entry->p0_kind = MOTOR_CONTROL_P0_NONE;
      entry->p0_retry_frame_valid = false;
      entry->protocol_error_count++;
      continue;
    }
    frame.tx_class = MOTOR_PROTOCOL_TX_CLASS_P0;
    frame.tx_slot = (uint16_t)i; // 循环变量即表项索引
    entry->last_p0_kind = kind;
    if (motor_control_push_tx_p0(ctx, entry, &frame)) {
      entry->p0_retry_frame_valid = false;
      if (kind == MOTOR_CONTROL_P0_ENABLE && entry->adapter != NULL &&
          entry->adapter->enable_settle_ms > 0U) {
        entry->enable_started_tick_ms = now_ms;
      }
    }
    // 仍满：保持挂起，下一节拍继续（不静默丢安全帧）。
  }
}

static void service_offline_checks(motor_control_context_t *ctx, uint32_t now_ms) {
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used || !entry->online ||
        entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_OFFLINE) {
      continue;
    }
    if (entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT) {
      // 冲突锁存不降级 OFFLINE：冲突态本就禁运动，且 §9.3 禁止任何
      // "离线→重连"周期被用来自动解除冲突。
      continue;
    }
    const motor_protocol_adapter_t *adapter = entry->adapter;
    if (adapter == NULL) {
      continue;
    }
    // VAXOR/CERB 均有 20ms 状态心跳，按反馈龄判离线；
    // 非自主反馈协议仅在持续发命令而无反馈时判定。
    if (entry->tx_active && entry->tx_dwelling) {
      continue;
    }
    bool offline = false;
    if (adapter->autonomous_feedback) {
      offline = motor_control_tick_elapsed(now_ms, entry->last_rx_tick_ms,
          adapter->offline_timeout_ms);
    } else if (entry->has_commanded &&
        !motor_control_tick_elapsed(now_ms, entry->last_commanded_tick_ms,
        adapter->offline_timeout_ms) &&
        motor_control_tick_elapsed(now_ms, entry->last_rx_tick_ms,
        adapter->offline_timeout_ms)) {
      offline = true;
    }
    if (!offline) {
      continue;
    }
    // 撤销该电机的运动帧输出：正在发命令的设备必须先收到失能帧（§36）。
    if (entry->motion_enabled) {
      (void)motor_control_send_p0(ctx, entry, MOTOR_CONTROL_P0_DISABLE);
    }
    entry->online = false;
    entry->lifecycle = MOTOR_CONTROL_LIFECYCLE_OFFLINE;
    motor_control_clear_motion_intent(entry);
    entry->motion_enabled = false;
    entry->enable_pending = false;
    entry->motion_authorized = false; // 逐电机授权冻结（§36）
    entry->policy_enable = false;     // 冻结为 false：恢复需显式重发 Enable
    // 中止进行中的事务（配置请求回 UNCONFIRMED；身份读取待重连重发）。
    motor_control_abort_tx(ctx, entry, now_ms);
    entry->unified_fault_code = MOTOR_CONTROL_FAULT_OFFLINE;
    entry->last_failure_reason = MOTOR_CONTROL_FAULT_OFFLINE;
    entry->require_new_snapshot = true; // 仅隔离离线本轴，不冻结其余健康轴（ARD §10.4）
    motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_OFFLINE,
        entry->motor_id, entry->bus_index,
        MOTOR_CONTROL_FAULT_OFFLINE, 0U);
  }
}

bool motor_control_target_valid(const motor_control_context_t *ctx,
    uint16_t slot, uint32_t now_ms) {
  if (ctx == NULL || slot >= ctx->entry_count || !ctx->have_snapshot ||
      motor_control_signed_age_ms(now_ms, ctx->last_snapshot_tick_ms) >
          MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS) {
    return false;
  }
  const motor_control_entry_t *entry = &ctx->entries[slot];
  if (!entry->used || !entry->has_target || !motor_control_entry_target_eligible(entry) ||
      !motor_control_entry_may_move(ctx, entry, now_ms) || entry->p0_pending) return false;
  const uint32_t remaining = ctx->snapshot_deadline_tick_ms - now_ms;
  return remaining > 0U && remaining <= MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS;
}

void motor_control_stop_all(motor_control_context_t *ctx, uint32_t now_ms) {
  if (ctx == NULL) return;
  motor_control_revoke_motion(ctx, now_ms);
  // 新会话/安全停止后，稀疏新策略不能顺带复活未列出的旧电机策略。
  for (size_t i = 0; i < ctx->entry_count; ++i) ctx->entries[i].policy_enable = false;
}

// 租约断流对全部运动源生效；软停后轨迹不因心跳恢复而续播。
void motor_control_soft_stop_all(motor_control_context_t *ctx, uint32_t now_ms) {
  if (ctx == NULL) return;
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    motor_control_soft_stop_entry(ctx, &ctx->entries[i], now_ms);
  }
}

// 运动反馈过期与链路离线分开处置：保留在线链路，但该电机立即安全停机并使
// 恢复必须经过显式策略授权；SDO/状态帧刷新 last_rx 不得掩盖该事实。
static void service_motion_feedback_checks(motor_control_context_t *ctx,
    uint32_t now_ms) {
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used || !entry->online ||
        (!entry->has_target && !entry->motion_enabled &&
         entry->lifecycle != MOTOR_CONTROL_LIFECYCLE_ACTIVE) ||
        motor_control_entry_motion_feedback_fresh(entry, now_ms)) {
      continue;
    }
    motor_control_soft_stop_entry(ctx, entry, now_ms);
    motor_control_clear_motion_intent(entry);
    entry->motion_authorized = false;
    entry->policy_enable = false;
  }
}

// SAFE_STOP 限时升级：驻留超过 100ms 自动升级为 P0_DISABLE 断电失能（防止单轴永远带电保持）。
static void service_soft_stop_escalation(motor_control_context_t *ctx,
    uint32_t now_ms) {
  const uint32_t safe_stop_max_ms =
      MOTOR_CONTROL_SNAPSHOT_DISABLE_MS - MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS;
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used || entry->lifecycle != MOTOR_CONTROL_LIFECYCLE_SAFE_STOP) {
      continue;
    }
    if ((uint32_t)(now_ms - entry->soft_stop_started_tick_ms) > safe_stop_max_ms) {
      if (entry->motion_enabled) {
        (void)motor_control_send_p0(ctx, entry, MOTOR_CONTROL_P0_DISABLE);
      }
      entry->motion_enabled = false;
      entry->enable_pending = false;
      entry->motion_authorized = false;
      entry->policy_enable = false;
      motor_control_clear_motion_intent(entry);
      entry->lifecycle = MOTOR_CONTROL_LIFECYCLE_READY_DISABLED;
      motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_DISABLE,
          entry->motor_id, entry->bus_index, MOTOR_CONTROL_FAULT_NONE, 0U);
    }
  }
}

static void service_snapshot_freshness(motor_control_context_t *ctx, uint32_t now_ms) {
  if (!ctx->have_snapshot) {
    return;
  }
  const uint32_t age = motor_control_signed_age_ms(now_ms, ctx->last_snapshot_tick_ms);
  if (age > MOTOR_CONTROL_SNAPSHOT_DISABLE_MS && !ctx->snapshot_disable_done) {
    motor_control_revoke_motion(ctx, now_ms);
    ctx->snapshot_disable_done = true;
    ctx->snapshot_soft_stop_active = true;
    return;
  }
  if (age > MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS && !ctx->snapshot_soft_stop_active &&
      !ctx->snapshot_disable_done) {
    motor_control_soft_stop_all(ctx, now_ms);
    ctx->snapshot_soft_stop_active = true;
    return;
  }
  const uint32_t remaining = ctx->snapshot_deadline_tick_ms - now_ms;
  if (remaining == 0U || remaining > MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS) {
    for (size_t i = 0; i < ctx->entry_count; ++i) {
      motor_control_soft_stop_entry(ctx, &ctx->entries[i], now_ms);
    }
  }
}

void motor_control_service(motor_control_context_t *ctx, uint32_t now_ms) {
  if (ctx == NULL) {
    return;
  }
  service_offline_checks(ctx, now_ms);
  service_motion_feedback_checks(ctx, now_ms);
  service_soft_stop_escalation(ctx, now_ms);
  service_snapshot_freshness(ctx, now_ms);
  service_lifecycle_advance(ctx, now_ms);
  service_p0_retries(ctx, now_ms);

  // 使能整定到期（vendor 门，adapter 常量）。
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (entry->used && entry->enable_pending && entry->adapter != NULL &&
        motor_control_tick_elapsed(now_ms, entry->enable_started_tick_ms,
        entry->adapter->enable_settle_ms)) {
      entry->enable_pending = false;
    }
  }

  motor_control_config_step(ctx, now_ms);
}

// ---------------------------------------------------------------------------
// 发现探测与输出副本
// ---------------------------------------------------------------------------

bool motor_control_probe_discovery(motor_control_context_t *ctx, uint8_t bus_index) {
  if (ctx == NULL) {
    return false;
  }
  bool pushed = false;
  for (size_t i = 0; i < ctx->adapter_count; ++i) {
    const motor_protocol_adapter_t *adapter = ctx->adapters[i];
    if (adapter == NULL || adapter->encode_discovery_sync == NULL) {
      continue; // vaxor 靠自主上报，无探测帧
    }
    motor_protocol_tx_frame_t frame = {0};
    if (adapter->encode_discovery_sync(bus_index, &frame)) {
      pushed = motor_control_push_tx(ctx, &frame) || pushed;
    }
  }
  return pushed;
}


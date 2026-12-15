// motor_control 事件队列与 TX 帧编码/调度出队模块。
#include "motor_control_internal.h"

#include <math.h>
#include <string.h>

void motor_control_push_event(motor_control_context_t *ctx, uint32_t now_ms,
    motor_control_event_type_t type, uint16_t motor_id,
    uint8_t bus_index, uint16_t reason,
    uint32_t request_id) {
  if (ctx == NULL) {
    return;
  }
  if (ctx->event_count >= MOTOR_CONTROL_MAX_EVENTS) {
    memmove(&ctx->events[0], &ctx->events[1],
        (MOTOR_CONTROL_MAX_EVENTS - 1U) * sizeof(ctx->events[0]));
    ctx->event_count = MOTOR_CONTROL_MAX_EVENTS - 1U;
    ctx->event_dropped_count++;
  }
  motor_control_event_t *event = &ctx->events[ctx->event_count++];
  event->type = type;
  event->tick_ms = now_ms;
  event->motor_id = motor_id;
  event->bus_index = bus_index;
  event->reason = reason;
  event->request_id = request_id;
  event->seq = ++ctx->event_seq;
  if (type == MOTOR_CONTROL_EVENT_CONFIG_RESULT && request_id != 0U &&
      request_id == ctx->watched_config_request_id && !ctx->watched_config_done) {
    ctx->watched_config_done = true;
    ctx->watched_config_motor_id = motor_id;
    ctx->watched_config_reason = reason;
  }
  motor_control_bump_param_revision(ctx);
}

void motor_control_watch_config_result(motor_control_context_t *ctx,
    uint32_t request_id) {
  if (ctx == NULL) {
    return;
  }
  ctx->watched_config_request_id = request_id;
  ctx->watched_config_done = false;
  ctx->watched_config_motor_id = 0U;
  ctx->watched_config_reason = 0U;
}

bool motor_control_peek_config_result(const motor_control_context_t *ctx,
    uint32_t request_id, uint16_t *reason_out, uint16_t *motor_id_out) {
  if (ctx == NULL || request_id == 0U ||
      !ctx->watched_config_done ||
      ctx->watched_config_request_id != request_id) {
    return false;
  }
  if (reason_out != NULL) {
    *reason_out = ctx->watched_config_reason;
  }
  if (motor_id_out != NULL) {
    *motor_id_out = ctx->watched_config_motor_id;
  }
  return true;
}

bool motor_control_push_tx(motor_control_context_t *ctx,
    const motor_protocol_tx_frame_t *frame) {
  if (ctx == NULL || frame == NULL) {
    return false;
  }
  if (frame->tx_class == MOTOR_PROTOCOL_TX_CLASS_P1) {
    const bool track_mask = frame->tx_slot < 64U;
    if (!track_mask ||
        (ctx->tx_p1_present_mask & (UINT64_C(1) << frame->tx_slot)) != 0U) {
      for (size_t i = 0U; i < ctx->tx_count; ++i) {
        motor_protocol_tx_frame_t *queued = &ctx->tx_pending[i];
        if (queued->tx_class == MOTOR_PROTOCOL_TX_CLASS_P1 &&
            queued->bus_index == frame->bus_index && queued->tx_slot == frame->tx_slot) {
          *queued = *frame;
          return true;
        }
      }
    }
  }
  if (ctx->tx_count >= MOTOR_CONTROL_MAX_TX_PENDING) {
    ctx->tx_dropped_count++;
    return false;
  }
  ctx->tx_pending[ctx->tx_count++] = *frame;
  if (frame->tx_class == MOTOR_PROTOCOL_TX_CLASS_P1 && frame->tx_slot < 64U) {
    ctx->tx_p1_present_mask |= UINT64_C(1) << frame->tx_slot;
  }
  return true;
}

bool motor_control_push_tx_p0(motor_control_context_t *ctx,
    motor_control_entry_t *entry,
    const motor_protocol_tx_frame_t *frame) {
  if (ctx == NULL || frame == NULL) {
    return false;
  }
  if (ctx->tx_count < MOTOR_CONTROL_MAX_TX_PENDING) {
    ctx->tx_pending[ctx->tx_count++] = *frame;
    entry->p0_pending = false;
    entry->p0_kind = MOTOR_CONTROL_P0_NONE;
    entry->p0_retry_frame_valid = false;
    return true;
  }
  for (size_t i = 0; i < ctx->tx_count; ++i) {
    if (ctx->tx_pending[i].tx_class != MOTOR_PROTOCOL_TX_CLASS_P0) {
      memmove(&ctx->tx_pending[i], &ctx->tx_pending[i + 1],
          (ctx->tx_count - i - 1U) * sizeof(ctx->tx_pending[0]));
      ctx->tx_count--;
      ctx->tx_dropped_count++;
      ctx->tx_pending[ctx->tx_count++] = *frame;
      entry->p0_pending = false;
      entry->p0_kind = MOTOR_CONTROL_P0_NONE;
      entry->p0_retry_frame_valid = false;
      return true;
    }
  }
  ctx->p0_retry_count++;
  entry->p0_pending = true;
  entry->p0_kind = entry->last_p0_kind;
  entry->p0_retry_frame = *frame;
  entry->p0_retry_frame_valid = true;
  return false;
}

bool motor_control_requeue_p0(motor_control_context_t *ctx,
    const motor_protocol_tx_frame_t *frame) {
  if (ctx == NULL || frame == NULL ||
      frame->tx_class != MOTOR_PROTOCOL_TX_CLASS_P0 ||
      frame->tx_slot >= ctx->entry_count) {
    return false;
  }
  motor_control_entry_t *entry = &ctx->entries[frame->tx_slot];
  if (!entry->used) {
    return false;
  }
  return motor_control_push_tx_p0(ctx, entry, frame);
}

void motor_control_note_tx_loss(motor_control_context_t *ctx, uint8_t bus_index,
    uint32_t loss_epoch, uint32_t now_ms) {
  if (ctx == NULL || bus_index >= MOTOR_CONTROL_MAX_BUSES ||
      ctx->tx_loss_epoch[bus_index] == loss_epoch) {
    return;
  }
  ctx->tx_loss_epoch[bus_index] = loss_epoch;
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    motor_control_entry_t *e = &ctx->entries[i];
    if (!e->used || e->bus_index != bus_index || e->p0_pending) {
      continue;
    }
    const bool replay = e->last_p0_kind == MOTOR_CONTROL_P0_DISABLE ||
        (e->last_p0_kind == MOTOR_CONTROL_P0_SOFT_STOP &&
         (e->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP ||
          !motor_control_entry_may_move(ctx, e, now_ms)));
    if (!replay) {
      continue;
    }
    // 同步取消本槽在队列与下游调度器里的旧 P1/P0，确保重新挂起的停机 P0 最先发出。
    size_t kept = 0U;
    for (size_t q = 0U; q < ctx->tx_count; ++q) {
      const motor_protocol_tx_frame_t *queued = &ctx->tx_pending[q];
      if (queued->tx_slot == i &&
          queued->tx_class != MOTOR_PROTOCOL_TX_CLASS_P2) {
        continue;
      }
      ctx->tx_pending[kept++] = *queued;
    }
    ctx->tx_count = kept;
    ctx->tx_cancel_pending |= UINT64_C(1) << i;
    e->p0_pending = true;
    e->p0_kind = e->last_p0_kind;
    e->p0_retry_frame_valid = false;
    ++ctx->p0_rearm_count;
  }
}

const motor_protocol_model_profile_t *motor_control_effective_profile(
    const motor_control_entry_t *entry,
    motor_protocol_model_profile_t *scratch) {
  if (entry == NULL || entry->profile == NULL) {
    return NULL;
  }
  const uint16_t override_mask =
      (uint16_t)((1U << MOTOR_PROTOCOL_PARAM_SLOT_T_MAX) |
                 (1U << MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX) |
                 (1U << MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX) |
                 (1U << MOTOR_PROTOCOL_PARAM_SLOT_P_MAX) |
                 (1U << MOTOR_PROTOCOL_PARAM_SLOT_V_MAX));
  if ((entry->dev_raw_present & override_mask) == 0U) {
    return entry->profile;
  }
  *scratch = *entry->profile;
  const uint16_t t_bit = (uint16_t)(1U << MOTOR_PROTOCOL_PARAM_SLOT_T_MAX);
  if ((entry->dev_raw_present & t_bit) &&
      entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] > 0U) {
    scratch->mit_torque_limit_nm =
        (float)entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX];
  }
  const uint16_t kp_bit = (uint16_t)(1U << MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX);
  if ((entry->dev_raw_present & kp_bit) &&
      entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] > 0U) {
    scratch->mit_kp_limit =
        (float)entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX];
  }
  const uint16_t kd_bit = (uint16_t)(1U << MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX);
  if ((entry->dev_raw_present & kd_bit) &&
      entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX] > 0U) {
    scratch->mit_kd_limit =
        (float)entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX];
  }
  const uint16_t p_bit = (uint16_t)(1U << MOTOR_PROTOCOL_PARAM_SLOT_P_MAX);
  if ((entry->dev_raw_present & p_bit) &&
      entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX] > 0U) {
    scratch->mit_position_limit_rad =
        (float)entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX] *
        motor_protocol_param_slot_raw_scale(MOTOR_PROTOCOL_PARAM_SLOT_P_MAX);
  }
  const uint16_t v_bit = (uint16_t)(1U << MOTOR_PROTOCOL_PARAM_SLOT_V_MAX);
  if ((entry->dev_raw_present & v_bit) &&
      entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX] > 0U) {
    scratch->mit_velocity_limit_rad_s =
        (float)entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX] *
        motor_protocol_param_slot_raw_scale(MOTOR_PROTOCOL_PARAM_SLOT_V_MAX);
  }
  return scratch;
}

bool motor_control_send_p0(motor_control_context_t *ctx,
    motor_control_entry_t *entry, uint8_t kind) {
  if (ctx == NULL || entry == NULL) {
    return false;
  }
  const size_t slot = motor_control_entry_index(ctx, entry);
  size_t kept = 0U;
  for (size_t i = 0U; i < ctx->tx_count; ++i) {
    const motor_protocol_tx_frame_t *queued = &ctx->tx_pending[i];
    if (queued->tx_slot == slot &&
        queued->tx_class != MOTOR_PROTOCOL_TX_CLASS_P2) {
      continue;
    }
    ctx->tx_pending[kept++] = *queued;
  }
  ctx->tx_count = kept;
  ctx->tx_cancel_pending |= UINT64_C(1) << slot;
  entry->last_p0_kind = kind;
  motor_protocol_tx_frame_t frame = {0};
  motor_protocol_model_profile_t scratch;
  const motor_protocol_model_profile_t *eff =
      motor_control_effective_profile(entry, &scratch);
  bool encoded = false;
  if (entry->adapter != NULL && kind == MOTOR_CONTROL_P0_DISABLE) {
    encoded = entry->adapter->encode_disable != NULL &&
        entry->adapter->encode_disable(eff, entry->node,
        entry->bus_index, &frame);
  } else if (entry->adapter != NULL && kind == MOTOR_CONTROL_P0_SOFT_STOP) {
    encoded = eff != NULL &&
        entry->adapter->encode_soft_stop != NULL &&
        entry->adapter->encode_soft_stop(eff, entry->node,
        entry->bus_index, &frame);
  }
  if (!encoded) {
    entry->p0_pending = true;
    entry->p0_kind = kind;
    entry->p0_retry_frame_valid = false;
    entry->protocol_error_count++;
    return false;
  }
  frame.tx_class = MOTOR_PROTOCOL_TX_CLASS_P0;
  frame.tx_slot = (uint16_t)motor_control_entry_index(ctx, entry);
  return motor_control_push_tx_p0(ctx, entry, &frame);
}

void motor_control_entry_interpolated_state(const motor_control_entry_t *entry,
    uint32_t now_ms, float *pos_out, float *vel_out) {
  if (!entry->has_prev_target || entry->target_span_ms == 0U) {
    *pos_out = entry->target_position_rad;
    *vel_out = entry->target_velocity_rad_s;
    return;
  }
  const uint32_t elapsed = now_ms - entry->target_start_tick_ms;
  if (elapsed >= entry->target_span_ms) {
    *pos_out = entry->target_position_rad;
    *vel_out = entry->target_velocity_rad_s;
    return;
  }
  const float alpha = (float)elapsed / (float)entry->target_span_ms;
  *pos_out = entry->prev_target_position_rad +
      alpha * (entry->target_position_rad - entry->prev_target_position_rad);
  *vel_out = entry->prev_target_velocity_rad_s +
      alpha * (entry->target_velocity_rad_s - entry->prev_target_velocity_rad_s);
}

bool motor_control_entry_push_mit(motor_control_context_t *ctx,
    motor_control_entry_t *entry, size_t index,
    uint32_t now_ms, bool supersede_p0) {
  motor_protocol_model_profile_t effective;
  const motor_protocol_model_profile_t *profile =
      motor_control_effective_profile(entry, &effective);
  motor_protocol_control_intent_t intent = {0};
  intent.position_rad = entry->interp_position_rad;
  intent.velocity_rad_s = entry->interp_velocity_rad_s;
  intent.effort_nm = entry->target_effort_nm;
  intent.kp = entry->has_kp_kd ? entry->kp : profile->default_kp;
  intent.kd = entry->has_kp_kd ? entry->kd : profile->default_kd;
  if (profile->mit_kp_limit > 0.0f) {
    intent.kp = fminf(fmaxf(intent.kp, 0.0f), profile->mit_kp_limit);
  }
  if (profile->mit_kd_limit > 0.0f) {
    intent.kd = fminf(fmaxf(intent.kd, 0.0f), profile->mit_kd_limit);
  }
  if (profile->mit_torque_limit_nm > 0.0f) {
    intent.effort_nm = fminf(
        fmaxf(intent.effort_nm, -profile->mit_torque_limit_nm),
        profile->mit_torque_limit_nm);
  }
  intent.enable = true;
  entry->limit_flags &= ~MOTOR_PROTOCOL_LIMIT_SPRING;
  if (entry->max_spring_torque_nm > 0.0f && intent.kp > 0.0f &&
      entry->has_measured && isfinite(entry->measured.position_rad)) {
    float kp_joint = intent.kp;
    if (profile->kp_current_gain_scale > 0.0f) {
      const float joint_nm_per_amp = profile->torque_constant_nm_per_amp *
          profile->gear_ratio * profile->gear_efficiency;
      kp_joint = (intent.kp / profile->kp_current_gain_scale) *
          profile->gear_ratio * joint_nm_per_amp;
    }
    float tau_total_max =
        profile->peak_torque_nm > 0.0f ? profile->peak_torque_nm : 0.0f;
    if ((profile->capability_flags & MOTOR_PROTOCOL_CAP_LIMIT_DEVICE_SIDE) != 0U &&
        entry->dev_limits_valid && isfinite(entry->dev_max_torque_nm) &&
        entry->dev_max_torque_nm > 0.0f) {
      tau_total_max = tau_total_max > 0.0f
          ? fminf(tau_total_max, entry->dev_max_torque_nm)
          : entry->dev_max_torque_nm;
    } else if ((profile->capability_flags & MOTOR_PROTOCOL_CAP_LIMIT_SOFTWARE) != 0U &&
        entry->has_soft_torque_limit && isfinite(entry->soft_max_torque_nm) &&
        entry->soft_max_torque_nm > 0.0f) {
      tau_total_max = tau_total_max > 0.0f
          ? fminf(tau_total_max, entry->soft_max_torque_nm)
          : entry->soft_max_torque_nm;
    }
    if (tau_total_max <= 0.0f) {
      tau_total_max = entry->max_spring_torque_nm;
    }
    const float tau_ff = intent.effort_nm;
    const float cap = entry->max_spring_torque_nm;
    const float budget_pos = fminf(cap, fmaxf(0.0f, tau_total_max - tau_ff));
    const float budget_neg = fminf(cap, fmaxf(0.0f, tau_total_max + tau_ff));
    const float v_meas = isfinite(entry->measured.velocity_rad_s)
        ? entry->measured.velocity_rad_s : 0.0f;
    float q_est = entry->measured.position_rad;
    if (entry->has_motion_rx && v_meas != 0.0f) {
      const uint32_t age_ms =
          motor_control_signed_age_ms(now_ms, entry->last_motion_rx_tick_ms);
      const float dt_s = (age_ms <= 10U ? (float)age_ms : 10.0f) * 0.001f;
      q_est += v_meas * dt_s;
    }
    if (kp_joint > 0.0f && isfinite(kp_joint)) {
      const float q_hi_static = q_est + budget_pos / kp_joint;
      const float q_lo_static = q_est - budget_neg / kp_joint;
      if (intent.position_rad > q_hi_static && intent.velocity_rad_s > 0.0f) {
        intent.velocity_rad_s = 0.0f;
      } else if (intent.position_rad < q_lo_static && intent.velocity_rad_s < 0.0f) {
        intent.velocity_rad_s = 0.0f;
      }
      float tau_spring_pos = budget_pos;
      float tau_spring_neg = budget_neg;
      if (profile->kp_current_gain_scale <= 0.0f && intent.kd > 0.0f) {
        const float v_err = intent.velocity_rad_s - v_meas;
        const float tau_damp = intent.kd * v_err;
        if (tau_damp > 0.0f) {
          if (tau_damp > budget_pos && fabsf(v_err) > 1e-4f) {
            intent.kd = fminf(intent.kd, budget_pos / fabsf(v_err));
            tau_spring_pos = 0.0f;
            entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_SPRING;
          } else {
            tau_spring_pos = fmaxf(0.0f, budget_pos - tau_damp);
          }
        } else if (tau_damp < 0.0f) {
          const float damp_mag = -tau_damp;
          if (damp_mag > budget_neg && fabsf(v_err) > 1e-4f) {
            intent.kd = fminf(intent.kd, budget_neg / fabsf(v_err));
            tau_spring_neg = 0.0f;
            entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_SPRING;
          } else {
            tau_spring_neg = fmaxf(0.0f, budget_neg - damp_mag);
          }
        }
      }
      const float q_hi = q_est + tau_spring_pos / kp_joint;
      const float q_lo = q_est - tau_spring_neg / kp_joint;
      if (intent.position_rad > q_hi) {
        intent.position_rad = q_hi;
        if (intent.velocity_rad_s > 0.0f) {
          intent.velocity_rad_s = 0.0f;
        }
        entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_SPRING;
      } else if (intent.position_rad < q_lo) {
        intent.position_rad = q_lo;
        if (intent.velocity_rad_s < 0.0f) {
          intent.velocity_rad_s = 0.0f;
        }
        entry->limit_flags |= MOTOR_PROTOCOL_LIMIT_SPRING;
      }
    }
  }
  motor_protocol_tx_frame_t mit_frame;
  if (entry->adapter->encode_mit_command == NULL ||
      !entry->adapter->encode_mit_command(profile, entry->node, entry->bus_index,
      &intent, &mit_frame)) {
    entry->protocol_error_count++;
    entry->last_failure_reason = MOTOR_CONTROL_FAULT_PROTOCOL_ERROR;
    return false;
  }
  mit_frame.tx_class = MOTOR_PROTOCOL_TX_CLASS_P1;
  mit_frame.tx_slot = (uint16_t)index;
  if (!motor_control_push_tx(ctx, &mit_frame)) {
    return false;
  }
  (void)supersede_p0;
  entry->last_commanded_tick_ms = now_ms;
  entry->has_commanded = true;
  if (entry->lifecycle != MOTOR_CONTROL_LIFECYCLE_ACTIVE) {
    entry->lifecycle = MOTOR_CONTROL_LIFECYCLE_ACTIVE;
    motor_control_push_event(ctx, now_ms, MOTOR_CONTROL_EVENT_ACTIVE,
        entry->motor_id, entry->bus_index,
        MOTOR_CONTROL_FAULT_NONE, 0U);
  }
  return true;
}

bool motor_control_entry_push_enable_hold(motor_control_context_t *ctx,
    motor_control_entry_t *entry, size_t index, uint32_t now_ms) {
  if (entry->adapter == NULL || entry->adapter->encode_mit_command == NULL) {
    return false;
  }
  motor_protocol_model_profile_t effective;
  const motor_protocol_model_profile_t *profile =
      motor_control_effective_profile(entry, &effective);
  if (profile == NULL) {
    return false;
  }
  motor_protocol_control_intent_t intent = {0};
  intent.position_rad = (entry->has_measured && isfinite(entry->measured.position_rad))
      ? entry->measured.position_rad : 0.0f;
  intent.enable = true;
  motor_protocol_tx_frame_t frame = {0};
  if (!entry->adapter->encode_mit_command(profile, entry->node, entry->bus_index,
      &intent, &frame)) {
    return false;
  }
  frame.tx_class = MOTOR_PROTOCOL_TX_CLASS_P1;
  frame.tx_slot = (uint16_t)index;
  if (!motor_control_push_tx(ctx, &frame)) {
    return false;
  }
  entry->last_commanded_tick_ms = now_ms;
  entry->has_commanded = true;
  return true;
}

static uint8_t enable_bus_next_pending(const motor_control_context_t *ctx,
    const motor_control_command_snapshot_t *snapshot, uint32_t now_ms) {
  uint8_t next_after = UINT8_MAX;
  uint8_t min_wrap = UINT8_MAX;
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    const motor_control_entry_t *e = &ctx->entries[i];
    if (!e->used || e->motion_enabled || !motor_control_entry_target_eligible(e) ||
        !motor_control_entry_may_move(ctx, e, now_ms)) {
      continue;
    }
    if (snapshot != NULL) {
      const motor_control_snapshot_target_t *dummy = NULL;
      if (!motor_control_snapshot_contains(snapshot, e->motor_id, &dummy)) {
        continue;
      }
    } else if (!e->has_target) {
      continue;
    }
    if (e->bus_index > ctx->enable_bus_index && e->bus_index < next_after) {
      next_after = e->bus_index;
    }
    if (e->bus_index < min_wrap) {
      min_wrap = e->bus_index;
    }
  }
  return next_after != UINT8_MAX ? next_after : min_wrap;
}

static bool enable_bus_can_emit(motor_control_context_t *ctx,
    uint8_t bus_index, const motor_control_command_snapshot_t *snapshot,
    uint32_t now_ms) {
  if (ctx->enable_bus_active &&
      !motor_control_tick_elapsed(now_ms, ctx->enable_bus_tick_ms,
          MOTOR_CONTROL_ENABLE_BUS_INTERVAL_MS)) {
    return bus_index == ctx->enable_bus_index;
  }
  ctx->enable_bus_active = false;
  return bus_index == enable_bus_next_pending(ctx, snapshot, now_ms);
}

static void enable_bus_note_emit(motor_control_context_t *ctx,
    uint8_t bus_index, uint32_t now_ms) {
  if (!ctx->enable_bus_active) {
    ctx->enable_bus_active = true;
    ctx->enable_bus_index = bus_index;
    ctx->enable_bus_tick_ms = now_ms;
  }
}

void motor_control_entry_emit_target(motor_control_context_t *ctx,
    motor_control_entry_t *entry, size_t index,
    const motor_control_command_snapshot_t *snapshot,
    uint32_t now_ms, bool supersede_p0) {
  if (!entry->motion_enabled) {
    if (entry->p0_pending && entry->p0_kind == MOTOR_CONTROL_P0_ENABLE) {
      return;
    }
    if (!enable_bus_can_emit(ctx, entry->bus_index, snapshot, now_ms)) {
      return;
    }
    motor_protocol_tx_frame_t enable_frame = {0};
    motor_protocol_model_profile_t effective;
    const motor_protocol_model_profile_t *eff_profile =
        motor_control_effective_profile(entry, &effective);
    bool enable_ok = false;
    if ((entry->adapter->adapter_caps & MOTOR_PROTOCOL_ADAPTER_CAP_ALIGNED_ENABLE) != 0U &&
        entry->adapter->encode_mit_command != NULL &&
        eff_profile != NULL &&
        entry->has_measured && isfinite(entry->measured.position_rad)) {
      motor_protocol_control_intent_t align = {0};
      align.position_rad = entry->measured.position_rad;
      align.enable = true;
      enable_ok = entry->adapter->encode_mit_command(
          eff_profile, entry->node, entry->bus_index, &align, &enable_frame);
      if (enable_ok && enable_frame.aggregate_only &&
          entry->adapter->aggregate_p1_frames != NULL) {
        motor_protocol_tx_frame_t expanded = {0};
        if (entry->adapter->aggregate_p1_frames(&enable_frame, 1U, &expanded) == 1U) {
          enable_frame = expanded;
        } else {
          enable_ok = false;
        }
      }
    } else if (entry->adapter->encode_enable != NULL) {
      enable_ok = entry->adapter->encode_enable(
          eff_profile, entry->node, entry->bus_index, &enable_frame);
    }
    if (!enable_ok) {
      entry->protocol_error_count++;
      entry->last_failure_reason = MOTOR_CONTROL_FAULT_PROTOCOL_ERROR;
      return;
    }
    enable_frame.tx_class = MOTOR_PROTOCOL_TX_CLASS_P0;
    enable_frame.tx_slot = (uint16_t)index;
    if (!motor_control_push_tx(ctx, &enable_frame)) {
      return;
    }
    entry->last_p0_kind = MOTOR_CONTROL_P0_ENABLE;
    enable_bus_note_emit(ctx, entry->bus_index, now_ms);
    entry->motion_enabled = true;
    entry->last_commanded_tick_ms = now_ms;
    entry->has_commanded = true;
    if (entry->p0_pending && entry->p0_kind != MOTOR_CONTROL_P0_ENABLE) {
      entry->p0_pending = false;
      entry->p0_kind = MOTOR_CONTROL_P0_NONE;
      entry->p0_retry_frame_valid = false;
    }
    if (entry->adapter->enable_settle_ms > 0U) {
      entry->enable_pending = true;
      entry->enable_started_tick_ms = now_ms;
      return;
    }
  }
  if (entry->enable_pending) {
    if (entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP) {
      entry->lifecycle = MOTOR_CONTROL_LIFECYCLE_READY_DISABLED;
    }
    (void)motor_control_entry_push_enable_hold(ctx, entry, index, now_ms);
    return;
  }

  motor_control_entry_interpolated_state(entry, now_ms, &entry->interp_position_rad,
      &entry->interp_velocity_rad_s);
  (void)motor_control_entry_push_mit(ctx, entry, index, now_ms, supersede_p0);
}

uint64_t motor_control_take_tx_cancellations(motor_control_context_t *ctx) {
  if (ctx == NULL) {
    return 0U;
  }
  const uint64_t slots = ctx->tx_cancel_pending;
  ctx->tx_cancel_pending = 0U;
  return slots;
}

uint64_t motor_control_take_zero_tx_cancellations(motor_control_context_t *ctx) {
  if (ctx == NULL) return 0U;
  const uint64_t slots = ctx->zero_tx_cancel_pending;
  ctx->zero_tx_cancel_pending = 0U;
  return slots;
}

size_t motor_control_collect_tx(motor_control_context_t *ctx,
    motor_protocol_tx_frame_t *out, size_t capacity) {
  if (ctx == NULL || out == NULL || capacity == 0U) {
    return 0U;
  }
  const size_t count = ctx->tx_count < capacity ? ctx->tx_count : capacity;
  memcpy(out, ctx->tx_pending, count * sizeof(ctx->tx_pending[0]));
  const size_t remainder = ctx->tx_count - count;
  if (remainder > 0U) {
    memmove(&ctx->tx_pending[0], &ctx->tx_pending[count],
        remainder * sizeof(ctx->tx_pending[0]));
  }
  ctx->tx_count = remainder;
  if (remainder == 0U) {
    ctx->tx_p1_present_mask = 0U;
  }
  return count;
}

// motor_control 只读查询、状态投影与诊断模块。
#include "motor_control_internal.h"

#include <math.h>
#include <string.h>

static bool adapter_supports_sync(const motor_protocol_adapter_t *adapter) {
  return adapter != NULL &&
         (adapter->adapter_caps & MOTOR_PROTOCOL_ADAPTER_CAP_DISCOVERY_SYNC) != 0U;
}

motor_control_bus_sync_mode_t motor_control_bus_sync_mode(
    const motor_control_context_t *ctx, uint8_t bus_index, uint32_t now_ms) {
  if (ctx == NULL) {
    return MOTOR_CONTROL_BUS_SYNC_NONE;
  }
  bool has_sync_adapter = false;
  for (size_t i = 0U; i < ctx->adapter_count; ++i) {
    if (adapter_supports_sync(ctx->adapters[i])) {
      has_sync_adapter = true;
      break;
    }
  }
  if (!has_sync_adapter) {
    return MOTOR_CONTROL_BUS_SYNC_NONE;
  }

  const uint32_t remaining = ctx->snapshot_deadline_tick_ms - now_ms;
  const bool snapshot_fresh = ctx->have_snapshot &&
      !ctx->snapshot_soft_stop_active && !ctx->snapshot_disable_done &&
      motor_control_signed_age_ms(now_ms, ctx->last_snapshot_tick_ms) <=
          MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS &&
      remaining > 0U && remaining <= MOTOR_CONTROL_SNAPSHOT_SOFT_STOP_MS;

  size_t active_count = 0U;
  size_t inactive_count = 0U;
  bool any_active_stale = false;
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    const motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used || entry->bus_index != bus_index ||
        !adapter_supports_sync(entry->adapter)) {
      continue;
    }
    const bool actively_controlled = snapshot_fresh &&
        entry->online && entry->motion_enabled && entry->has_target &&
        !entry->p0_pending &&
        (entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE ||
         entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_READY_DISABLED) &&
        motor_control_entry_may_move(ctx, entry, now_ms);
    if (actively_controlled) {
      ++active_count;
      const int32_t age_ms =
          (int32_t)(now_ms - entry->last_motion_rx_tick_ms);
      if (!entry->has_measured || !entry->has_motion_rx ||
          age_ms > (int32_t)MOTOR_CONTROL_SYNC_FALLBACK_AGE_MS) {
        any_active_stale = true;
      }
    } else {
      ++inactive_count;
    }
  }
  if (active_count == 0U) {
    return MOTOR_CONTROL_BUS_SYNC_IDLE;
  }
  if (inactive_count > 0U || any_active_stale) {
    return MOTOR_CONTROL_BUS_SYNC_PARTIAL;
  }
  return MOTOR_CONTROL_BUS_SYNC_NONE;
}

const motor_control_entry_t *motor_control_entry_take_sorted(
    const motor_control_context_t *ctx, bool *taken) {
  if (ctx == NULL || taken == NULL) {
    return NULL;
  }
  int best = -1;
  for (size_t i = 0; i < ctx->entry_count; ++i) {
    if (!ctx->entries[i].used || taken[i]) {
      continue;
    }
    if (best < 0 || ctx->entries[i].motor_id < ctx->entries[best].motor_id) {
      best = (int)i;
    }
  }
  if (best < 0) {
    return NULL;
  }
  taken[best] = true;
  return &ctx->entries[best];
}

// 单次收集有效表项索引后做插入排序（表项近乎有序，避免 N 次全表扫描）。
static size_t collect_sorted_indices(const motor_control_context_t *ctx,
    uint8_t *indices, size_t capacity) {
  size_t count = 0U;
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    if (!ctx->entries[i].used) {
      continue;
    }
    const uint16_t id = ctx->entries[i].motor_id;
    size_t pos = count;
    if (count < capacity) {
      ++count;
    } else if (count == 0U || id >= ctx->entries[indices[count - 1U]].motor_id) {
      continue;
    } else {
      pos = count - 1U;
    }
    while (pos > 0U && ctx->entries[indices[pos - 1U]].motor_id > id) {
      indices[pos] = indices[pos - 1U];
      --pos;
    }
    indices[pos] = (uint8_t)i;
  }
  return count;
}

size_t motor_control_copy_motion_states(motor_control_context_t *ctx,
    motor_control_motion_state_t *out,
    size_t capacity, uint32_t now_ms) {
  if (ctx == NULL || out == NULL || capacity == 0U) {
    return 0U;
  }
  uint8_t order[MOTOR_CONTROL_MAX_MOTORS];
  const size_t limit = capacity < MOTOR_CONTROL_MAX_MOTORS ? capacity : MOTOR_CONTROL_MAX_MOTORS;
  const size_t count = collect_sorted_indices(ctx, order, limit);
  for (size_t i = 0U; i < count; ++i) {
    const motor_control_entry_t *entry = &ctx->entries[order[i]];
    motor_control_motion_state_t *state = &out[i];
    state->motor_id = entry->motor_id;
    state->bus_index = entry->bus_index;
    state->lifecycle = entry->lifecycle;
    state->online = entry->online;
    state->position_rad = entry->has_measured ? entry->measured.position_rad : NAN;
    state->velocity_rad_s =
        entry->has_measured ? entry->measured.velocity_rad_s : NAN;
    state->effort_nm = entry->has_measured ? entry->measured.effort_nm : NAN;
    state->state_age_ms = entry->has_motion_rx
                              ? motor_control_signed_age_ms(now_ms, entry->last_motion_rx_tick_ms)
                              : 0xFFFFFFFFU;
    state->target_source =
        entry->has_target ? MOTOR_CONTROL_TARGET_SOURCE_SNAPSHOT
                          : MOTOR_CONTROL_TARGET_SOURCE_NONE;
  }
  return count;
}

static uint8_t control_lifecycle_of(const motor_control_entry_t *entry) {
  if (entry->profile == NULL) {
    return entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_IDENTIFYING
        ? MOTOR_CONTROL_CONTROL_LIFECYCLE_CONFIGURING
        : MOTOR_CONTROL_CONTROL_LIFECYCLE_UNCONFIGURED;
  }
  const bool activated = entry->policy_generation != 0U ||
      entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE;
  if (entry->online && entry->unified_fault_code == MOTOR_CONTROL_FAULT_NONE &&
      entry->lifecycle != MOTOR_CONTROL_LIFECYCLE_CONFIG_CONFLICT &&
      entry->policy_enable && entry->motion_authorized && activated) {
    return MOTOR_CONTROL_CONTROL_LIFECYCLE_ACTIVE;
  }
  return MOTOR_CONTROL_CONTROL_LIFECYCLE_INACTIVE;
}

static uint8_t execution_state_of(const motor_control_entry_t *entry) {
  if (!entry->online || entry->unified_fault_code != MOTOR_CONTROL_FAULT_NONE) {
    return MOTOR_CONTROL_EXECUTION_UNKNOWN;
  }
  if (entry->p0_pending && entry->p0_kind == MOTOR_CONTROL_P0_DISABLE) {
    return MOTOR_CONTROL_EXECUTION_DISABLING;
  }
  if (entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP) {
    return MOTOR_CONTROL_EXECUTION_SOFT_STOP;
  }
  if (entry->enable_pending) {
    return MOTOR_CONTROL_EXECUTION_ENABLING;
  }
  if (!entry->has_target || !entry->motion_enabled) {
    return MOTOR_CONTROL_EXECUTION_IDLE;
  }
  if (entry->target_velocity_rad_s != 0.0f ||
      (entry->has_measured && (fabsf(entry->measured.velocity_rad_s) > 0.001f ||
      fabsf(entry->target_position_rad - entry->measured.position_rad) > 0.001f))) {
    return MOTOR_CONTROL_EXECUTION_COMMAND;
  }
  return MOTOR_CONTROL_EXECUTION_HOLDING;
}

size_t motor_control_copy_statuses(motor_control_context_t *ctx,
    motor_control_status_t *out, size_t capacity,
    uint32_t now_ms) {
  if (ctx == NULL || out == NULL || capacity == 0U) {
    return 0U;
  }
  uint8_t order[MOTOR_CONTROL_MAX_MOTORS];
  const size_t limit = capacity < MOTOR_CONTROL_MAX_MOTORS ? capacity : MOTOR_CONTROL_MAX_MOTORS;
  const size_t count = collect_sorted_indices(ctx, order, limit);
  for (size_t i = 0U; i < count; ++i) {
    const motor_control_entry_t *entry = &ctx->entries[order[i]];
    motor_control_status_t *status = &out[i];
    status->motor_id = entry->motor_id;
    status->bus_index = entry->bus_index;
    status->lifecycle = entry->lifecycle;
    status->control_lifecycle = control_lifecycle_of(entry);
    status->execution_state = execution_state_of(entry);
    status->policy_enabled = entry->policy_enable;
    status->motion_enabled = entry->motion_enabled;
    status->state_age_ms = entry->has_motion_rx
        ? motor_control_signed_age_ms(now_ms, entry->last_motion_rx_tick_ms) : UINT32_MAX;
    status->policy_generation = entry->policy_generation;
    status->online = entry->online;
    status->temperature_c =
        entry->has_measured ? entry->measured.temperature_c : NAN;
    status->current_a = entry->has_measured ? entry->measured.current_a : NAN;
    status->voltage_v = entry->has_measured ? entry->measured.voltage_v : NAN;
    status->drive_mode = entry->has_measured ? entry->measured.drive_mode : 0U;
    status->unified_fault_code = entry->unified_fault_code;
    status->vendor_fault_code = entry->vendor_fault_code;
    status->protection_flags = entry->protection_flags;
    status->limit_flags = entry->limit_flags;
    status->transaction_state = entry->tx_active ? 1U : 0U;
    status->last_failure_reason = entry->last_failure_reason;
    const uint8_t safety_bit =
        (uint8_t)(1U << MOTOR_PROTOCOL_PARAM_SLOT_SAFETY);
    const uint8_t dir_bit = (uint8_t)(1U << MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION);
    status->device_protect_known = (entry->dev_raw_present & safety_bit) != 0U;
    status->device_protect_enabled =
        status->device_protect_known &&
        entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_SAFETY] == 0U;
    status->device_direction_known = (entry->dev_raw_present & dir_bit) != 0U;
    status->device_direction =
        (uint8_t)entry->dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION];
  }
  return count;
}

void motor_control_copy_diagnostics(const motor_control_context_t *ctx,
    motor_control_diagnostics_t *out) {
  if (ctx == NULL || out == NULL) {
    return;
  }
  out->rx_frame_count = ctx->rx_frame_count;
  out->unknown_frame_count = ctx->unknown_frame_count;
  out->decode_error_count = ctx->decode_error_count;
  out->snapshot_accepted = ctx->snapshot_accepted_count;
  out->snapshot_rejected = ctx->snapshot_rejected_count;
  out->config_rejected = ctx->config_rejected_count;
  out->event_dropped = ctx->event_dropped_count;
  out->tx_dropped = ctx->tx_dropped_count;
  out->p0_retry = ctx->p0_retry_count;
  out->policy_accepted = ctx->policy_accepted_count;
  out->policy_rejected = ctx->policy_rejected_count;
}

size_t motor_control_copy_topology_with_diag(motor_control_context_t *ctx,
    motor_control_topology_entry_t *out,
    motor_control_identity_diag_snapshot_t *diag_out,
    size_t capacity) {
  if (ctx == NULL || out == NULL || capacity == 0U) {
    return 0U;
  }
  uint8_t order[MOTOR_CONTROL_MAX_MOTORS];
  const size_t limit = capacity < MOTOR_CONTROL_MAX_MOTORS ? capacity : MOTOR_CONTROL_MAX_MOTORS;
  const size_t count = collect_sorted_indices(ctx, order, limit);
  for (size_t i = 0U; i < count; ++i) {
    const motor_control_entry_t *entry = &ctx->entries[order[i]];
    motor_control_topology_entry_t *t = &out[i];
    t->motor_id = entry->motor_id;
    t->bus_index = entry->bus_index;
    t->protocol = entry->adapter;
    t->model_name = entry->profile != NULL ? entry->profile->model_name : NULL;
    t->capability_flags =
        entry->profile != NULL ? entry->profile->capability_flags : 0U;
    t->online = entry->online;
    t->lifecycle = entry->lifecycle;
    if (diag_out != NULL) {
      motor_control_identity_diag_snapshot_t *d = &diag_out[i];
      d->bound = entry->profile != NULL;
      d->identity_read_done = entry->identity_read_done;
      d->identity_read_overflow = entry->identity_read_overflow;
      d->identity_read_result = entry->identity_read_result;
      const size_t sz = entry->identity_size <= sizeof(d->identity)
                            ? entry->identity_size
                            : sizeof(d->identity);
      d->identity_size = (uint8_t)sz;
      if (sz > 0U) {
        memcpy(d->identity, entry->identity, sz);
      }
    }
  }
  return count;
}

size_t motor_control_copy_topology(motor_control_context_t *ctx,
    motor_control_topology_entry_t *out,
    size_t capacity) {
  return motor_control_copy_topology_with_diag(ctx, out, NULL, capacity);
}

static size_t diag_copy_str(char *out, size_t capacity, const char *text) {
  size_t len = 0U;
  while (text[len] != '\0' && len + 1U < capacity) {
    out[len] = text[len];
    ++len;
  }
  out[len] = '\0';
  return len;
}

size_t motor_control_format_identity_diag_snapshot(
    const motor_control_identity_diag_snapshot_t *diag,
    char *out, size_t capacity) {
  if (out == NULL || capacity == 0U) {
    return 0U;
  }
  out[0] = '\0';
  if (diag == NULL || diag->bound) {
    return 0U;
  }
  if (!diag->identity_read_done) {
    return diag_copy_str(out, capacity, "?sdo:pending");
  }
  if (diag->identity_read_overflow) {
    return diag_copy_str(out, capacity, "?sdo:overflow");
  }
  if (diag->identity_read_result != MOTOR_PROTOCOL_CONFIG_OK) {
    if (diag->identity_read_result == MOTOR_PROTOCOL_CONFIG_TIMEOUT) {
      return diag_copy_str(out, capacity, "?sdo:timeout");
    }
    size_t pos = diag_copy_str(out, capacity, "?sdo:err_");
    uint16_t code = diag->identity_read_result;
    char digits[6];
    size_t d = 0U;
    do {
      digits[d++] = (char)('0' + (code % 10U));
      code /= 10U;
    } while (code > 0U && d < sizeof(digits));
    while (d > 0U && pos + 1U < capacity) {
      out[pos++] = digits[--d];
    }
    out[pos] = '\0';
    return pos;
  }
  size_t raw_len = diag->identity_size;
  if (raw_len > sizeof(diag->identity)) {
    raw_len = sizeof(diag->identity);
  }
  while (raw_len > 0U && diag->identity[raw_len - 1U] == '\0') {
    --raw_len;
  }
  if (raw_len == 0U) {
    return diag_copy_str(out, capacity, "?id:<empty>");
  }
  size_t pos = diag_copy_str(out, capacity, "?id:");
  for (size_t i = 0U; i < raw_len && pos + 1U < capacity; ++i) {
    const uint8_t b = diag->identity[i];
    out[pos++] = (b >= 0x20U && b <= 0x7EU) ? (char)b : '.';
  }
  out[pos] = '\0';
  return pos;
}

size_t motor_control_format_identity_diag(const motor_control_context_t *ctx,
    uint16_t motor_id, char *out, size_t capacity) {
  if (out == NULL || capacity == 0U) {
    return 0U;
  }
  out[0] = '\0';
  if (ctx == NULL) {
    return 0U;
  }
  const motor_control_entry_t *entry = NULL;
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    if (ctx->entries[i].used && ctx->entries[i].motor_id == motor_id) {
      entry = &ctx->entries[i];
      break;
    }
  }
  if (entry == NULL || entry->profile != NULL) {
    return 0U;
  }
  motor_control_identity_diag_snapshot_t snap = {0};
  snap.bound = false;
  snap.identity_read_done = entry->identity_read_done;
  snap.identity_read_overflow = entry->identity_read_overflow;
  snap.identity_read_result = entry->identity_read_result;
  const size_t sz = entry->identity_size <= sizeof(snap.identity)
                        ? entry->identity_size
                        : sizeof(snap.identity);
  snap.identity_size = (uint8_t)sz;
  if (sz > 0U) {
    memcpy(snap.identity, entry->identity, sz);
  }
  return motor_control_format_identity_diag_snapshot(&snap, out, capacity);
}

bool motor_control_has_unresolved_identity(const motor_control_context_t *ctx) {
  if (ctx == NULL) {
    return false;
  }
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    const motor_control_entry_t *entry = &ctx->entries[i];
    if (entry->used && entry->online && entry->profile == NULL &&
        entry->identity_read_done && !entry->tx_active &&
        (entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_DISCOVERED ||
         entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_IDENTIFYING)) {
      return true;
    }
  }
  return false;
}

bool motor_control_has_pending_stored_params(const motor_control_context_t *ctx,
    size_t stored_count) {
  if (ctx == NULL) {
    return false;
  }
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    const motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used) {
      continue;
    }
    if (!entry->boot_record_offered) {
      return true;
    }
    if (stored_count > 0U && !entry->record_valid) {
      return true;
    }
    if (entry->profile != NULL && (entry->stored_apply_mask & 0x03U) != 0U) {
      return true;
    }
  }
  return false;
}

uint32_t motor_control_param_revision(const motor_control_context_t *ctx) {
  if (ctx == NULL) {
    return 0U;
  }
  return __atomic_load_n(&ctx->param_revision, __ATOMIC_ACQUIRE);
}

bool motor_control_is_identity_unresolved(const motor_control_context_t *ctx,
    uint16_t motor_id) {
  if (ctx == NULL) {
    return false;
  }
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    const motor_control_entry_t *entry = &ctx->entries[i];
    if (entry->used && entry->motor_id == motor_id) {
      return entry->online && entry->profile == NULL &&
             entry->identity_read_done && !entry->tx_active &&
             (entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_DISCOVERED ||
              entry->lifecycle == MOTOR_CONTROL_LIFECYCLE_IDENTIFYING);
    }
  }
  return false;
}

size_t motor_control_drain_events(motor_control_context_t *ctx,
    motor_control_event_t *out, size_t capacity) {
  if (ctx == NULL || out == NULL || capacity == 0U) {
    return 0U;
  }
  const size_t count = ctx->event_count < capacity ? ctx->event_count : capacity;
  memcpy(out, ctx->events, count * sizeof(ctx->events[0]));
  const size_t remainder = ctx->event_count - count;
  if (remainder > 0U) {
    memmove(&ctx->events[0], &ctx->events[count],
        remainder * sizeof(ctx->events[0]));
  }
  ctx->event_count = remainder;
  return count;
}

void motor_control_clear_record_dirty(motor_control_context_t *ctx) {
  if (ctx == NULL) {
    return;
  }
  bool changed = false;
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    if (ctx->entries[i].used && ctx->entries[i].record_dirty_slots != 0U) {
      ctx->entries[i].record_dirty_slots = 0U;
      changed = true;
    }
  }
  if (changed) {
    motor_control_bump_param_revision(ctx);
  }
}

void motor_control_clear_record_dirty_matching(motor_control_context_t *ctx,
    const motor_control_param_view_t *views, size_t count) {
  if (ctx == NULL || views == NULL || count == 0U) {
    return;
  }
  bool changed = false;
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used || entry->record_dirty_slots == 0U) {
      continue;
    }
    for (size_t j = 0U; j < count; ++j) {
      if (views[j].motor_id != entry->motor_id) {
        continue;
      }
      for (uint8_t slot = 0U; slot < MOTOR_PROTOCOL_PARAM_SLOT_COUNT; ++slot) {
        const uint16_t bit = (uint16_t)(1U << slot);
        if ((entry->record_dirty_slots & bit) != 0U &&
            (entry->record_raw_present & bit) == (views[j].record_raw_present & bit) &&
            entry->record_raw[slot] == views[j].record_raw[slot]) {
          entry->record_dirty_slots &= (uint16_t)(~bit);
          changed = true;
        }
      }
      break;
    }
  }
  if (changed) {
    motor_control_bump_param_revision(ctx);
  }
}

void motor_control_clear_record_dirty_matching_stored(
    motor_control_context_t *ctx,
    const motor_control_stored_params_t *records, size_t count) {
  if (ctx == NULL || records == NULL || count == 0U) {
    return;
  }
  bool changed = false;
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    motor_control_entry_t *entry = &ctx->entries[i];
    if (!entry->used || entry->record_dirty_slots == 0U) {
      continue;
    }
    for (size_t j = 0U; j < count; ++j) {
      if (records[j].motor_id != entry->motor_id) {
        continue;
      }
      for (uint8_t slot = 0U; slot < MOTOR_PROTOCOL_PARAM_SLOT_COUNT; ++slot) {
        const uint16_t bit = (uint16_t)(1U << slot);
        if ((entry->record_dirty_slots & bit) != 0U &&
            (entry->record_raw_present & bit) == (records[j].device_raw_present & bit) &&
            entry->record_raw[slot] == records[j].device_raw[slot]) {
          entry->record_dirty_slots &= (uint16_t)(~bit);
          changed = true;
        }
      }
      break;
    }
  }
  if (changed) {
    motor_control_bump_param_revision(ctx);
  }
}

bool motor_control_any_policy_enabled(const motor_control_context_t *ctx) {
  if (ctx == NULL) {
    return false;
  }
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    const motor_control_entry_t *e = &ctx->entries[i];
    if (e->used && (e->policy_enable || e->motion_enabled || e->enable_pending ||
                    e->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE ||
                    e->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP)) {
      return true;
    }
  }
  return false;
}

bool motor_control_is_safely_quiescent(const motor_control_context_t *ctx) {
  if (ctx == NULL) {
    return true;
  }
  if (ctx->tx_count != 0U) {
    return false;
  }
  for (size_t i = 0U; i < ctx->entry_count; ++i) {
    const motor_control_entry_t *e = &ctx->entries[i];
    if (!e->used) {
      continue;
    }
    if (e->policy_enable || e->motion_enabled || e->enable_pending ||
        e->p0_pending ||
        e->lifecycle == MOTOR_CONTROL_LIFECYCLE_ACTIVE ||
        e->lifecycle == MOTOR_CONTROL_LIFECYCLE_SAFE_STOP) {
      return false;
    }
  }
  return true;
}

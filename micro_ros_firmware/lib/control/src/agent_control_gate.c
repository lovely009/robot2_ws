#include "agent_control_gate.h"
#include "session_sync.h"
#include <string.h>

static void command_guard_reset(control_command_guard_t *g, uint64_t session_id) {
  g->session_id = session_id;
  g->last_sequence = 0U;
  g->has_command = false;
}

static bool command_guard_allows(const control_command_guard_t *g,
    uint64_t session_id, uint32_t sequence) {
  if (session_id == 0U || session_id != g->session_id || sequence == 0U) {
    return false;
  }
  return !g->has_command || sequence > g->last_sequence;
}

static void command_guard_commit(control_command_guard_t *g, uint32_t sequence) {
  g->last_sequence = sequence;
  g->has_command = true;
}

void agent_gate_begin_session(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, uint64_t session_id) {
  memset(gate, 0, sizeof(*gate));
  command_guard_reset(&gate->command_guard, session_id);
  control_lease_set_session(&gate->authority, session_id);
  control_mailbox_clear_command(mailbox);
  control_mailbox_clear_policy(mailbox);
  control_mailbox_clear_config(mailbox);
  gate->session_pending = true;
}

void agent_gate_set_connected(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, bool connected) {
  if (mailbox != NULL) {
    control_mailbox_request_agent_connected(mailbox, connected);
  }
  if (gate == NULL) return;
  if (!connected) {
    if (gate->link.connected) {
      agent_gate_request_stop(gate);
    }
    gate->link.connected = false;
  } else {
    // 同临界区内立即同步 connected，消除 begin_session 后 1ms 窗口的虚假拒绝。
    gate->link.connected = true;
  }
}

void agent_gate_set_clock_valid(agent_control_gate_t *gate, bool valid) {
  if (gate == NULL) return;
  if (gate->link.clock_valid && !valid) {
    agent_gate_request_stop(gate);
  }
  gate->link.clock_valid = valid;
}

bool agent_gate_submit_lease(agent_control_gate_t *gate, uint64_t session_id,
    uint64_t lease_id, uint32_t sequence, uint32_t deadline, bool active,
    uint32_t now_ms) {
  if (gate == NULL) return false;
  return control_lease_submit(&gate->authority, session_id, lease_id, sequence,
      deadline, active, now_ms);
}

void agent_gate_copy_status(const agent_control_gate_t *gate, uint32_t now_ms,
    agent_gate_status_t *out) {
  if (gate == NULL || out == NULL) return;
  out->command_sequence = gate->link.command_sequence;
  out->stop_generation = gate->link.stop_generation;
  out->required_policy_generation = gate->link.barrier_generation;
  out->lease_valid = gate->link.lease_valid;
  out->authorized = gate->link.authorized && gate->kernel_authorized;
  out->authority = gate->authority;
  out->authority.active = control_lease_allows(
      &out->authority, out->authority.lease_id, now_ms);
}

static bool prepare_lease_candidate(const agent_control_gate_t *gate,
    uint64_t session_id, uint64_t *lease_id_io, uint32_t *lease_seq_io,
    uint32_t *lease_epoch_io, uint32_t lease_timeout_ms, uint32_t now_ms,
    control_lease_state_t *cand_auth) {
  if (gate == NULL || session_id == 0U ||
      session_id > UINT64_MAX / CONTROL_LEASE_SESSION_STRIDE ||
      lease_id_io == NULL || lease_seq_io == NULL || lease_epoch_io == NULL ||
      cand_auth == NULL) {
    return false;
  }
  *cand_auth = gate->authority;
  const bool active = control_lease_allows(cand_auth, cand_auth->lease_id, now_ms);
  uint64_t lease_id = *lease_id_io;
  uint32_t lease_seq = *lease_seq_io;
  uint32_t lease_epoch = *lease_epoch_io;
  if (!active || lease_id == 0U || cand_auth->lease_id != lease_id ||
      lease_seq == UINT32_MAX) {
    if (lease_epoch + 1U >= CONTROL_LEASE_SESSION_STRIDE) {
      return false;
    }
    ++lease_epoch;
    lease_id = session_id * CONTROL_LEASE_SESSION_STRIDE + lease_epoch;
    lease_seq = 0U;
  }
  ++lease_seq;
  if (!control_lease_submit(cand_auth, session_id, lease_id, lease_seq,
      now_ms + lease_timeout_ms, true, now_ms)) {
    return false;
  }
  *lease_id_io = lease_id;
  *lease_seq_io = lease_seq;
  *lease_epoch_io = lease_epoch;
  return true;
}

bool agent_gate_submit_command_with_lease(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, control_command_snapshot_t *snapshot,
    uint64_t session_id, uint64_t *lease_id_io, uint32_t *lease_seq_io,
    uint32_t *lease_epoch_io, uint32_t lease_timeout_ms,
    bool require_matching_lease, uint32_t now_ms) {
  if (gate == NULL || mailbox == NULL || snapshot == NULL) return false;
  // 空心跳不涉及运动目标：不得铸造新租约，仅续命命令通道健康（agent_link）。
  if (snapshot->target_count == 0U && !require_matching_lease) {
    return agent_gate_submit_command(gate, mailbox, snapshot, now_ms);
  }
  if (lease_id_io == NULL || lease_seq_io == NULL || lease_epoch_io == NULL) {
    ++mailbox->command_rejected_count;
    return false;
  }
  if (gate->link.stop_pending || !gate->link.connected || !gate->link.clock_valid) {
    ++mailbox->command_rejected_count;
    return false;
  }
  if (require_matching_lease &&
      (snapshot->lease_id == 0U ||
       !control_lease_allows(&gate->authority, snapshot->lease_id, now_ms))) {
    ++mailbox->command_rejected_count;
    return false;
  }
  const control_lease_state_t saved_auth = gate->authority;
  uint64_t next_id = *lease_id_io;
  uint32_t next_seq = *lease_seq_io;
  uint32_t next_epoch = *lease_epoch_io;
  control_lease_state_t cand_auth = {0};
  if (!prepare_lease_candidate(gate, session_id, &next_id, &next_seq,
      &next_epoch, lease_timeout_ms, now_ms, &cand_auth)) {
    ++mailbox->command_rejected_count;
    return false;
  }
  gate->authority = cand_auth;
  if (!require_matching_lease) {
    snapshot->lease_id = next_id;
  }
  const bool ok = agent_gate_submit_command(gate, mailbox, snapshot, now_ms);
  if (ok) {
    *lease_id_io = next_id;
    *lease_seq_io = next_seq;
    *lease_epoch_io = next_epoch;
  } else {
    gate->authority = saved_auth;
  }
  return ok;
}

bool agent_gate_submit_policy_with_lease(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, control_policy_snapshot_t *snapshot,
    uint64_t session_id, uint64_t *lease_id_io, uint32_t *lease_seq_io,
    uint32_t *lease_epoch_io, uint32_t lease_timeout_ms, uint32_t now_ms) {
  if (gate == NULL || mailbox == NULL || snapshot == NULL) return false;
  if (lease_id_io == NULL || lease_seq_io == NULL || lease_epoch_io == NULL ||
      gate->link.stop_pending || !gate->link.connected || !gate->link.clock_valid) {
    ++mailbox->policy_rejected_count;
    return false;
  }
  const control_lease_state_t saved_auth = gate->authority;
  uint64_t next_id = *lease_id_io;
  uint32_t next_seq = *lease_seq_io;
  uint32_t next_epoch = *lease_epoch_io;
  control_lease_state_t cand_auth = {0};
  if (!prepare_lease_candidate(gate, session_id, &next_id, &next_seq,
      &next_epoch, lease_timeout_ms, now_ms, &cand_auth)) {
    ++mailbox->policy_rejected_count;
    return false;
  }
  gate->authority = cand_auth;
  snapshot->lease_id = next_id;
  const bool ok = agent_gate_submit_policy(gate, mailbox, snapshot, now_ms);
  if (ok) {
    *lease_id_io = next_id;
    *lease_seq_io = next_seq;
    *lease_epoch_io = next_epoch;
  } else {
    gate->authority = saved_auth;
  }
  return ok;
}

void agent_gate_request_stop(agent_control_gate_t *gate) {
  control_lease_revoke(&gate->authority);
  agent_link_request_stop(&gate->link);
}

void agent_gate_request_disable(agent_control_gate_t *gate, uint64_t motor_mask) {
  gate->disable_pending_mask |= motor_mask;
}

static void reject_policy(motor_control_context_t *ctx,
    const control_policy_snapshot_t *policy, uint32_t now_ms) {
  for (uint8_t i = 0; i < policy->target_count; ++i)
    motor_control_report_config_result(ctx, policy->request_id,
        policy->targets[i].motor_id, MOTOR_PROTOCOL_CONFIG_INVALID, now_ms);
}

bool agent_gate_submit_command(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, const control_command_snapshot_t *snapshot,
    uint32_t now_ms) {
  if (gate == NULL || mailbox == NULL) return false;
  if (snapshot == NULL || (snapshot->target_count &&
      !control_lease_allows(&gate->authority, snapshot->lease_id, now_ms)) || !gate->link.connected || !gate->link.clock_valid ||
      gate->link.stop_pending || !agent_deadline_valid(now_ms, snapshot->valid_until_tick_ms) ||
      !command_guard_allows(&gate->command_guard, snapshot->session_id, snapshot->sequence)) {
    ++mailbox->command_rejected_count;
    return false;
  }
  control_lease_state_t authority = gate->authority;
  if (snapshot->lease_sequence != 0U || snapshot->lease_valid_until_tick_ms != 0U) {
    // 合帧只续租已建立的授权；无效目标/重放不得推进授权水位。
    if (!control_lease_allows(&authority, snapshot->lease_id, now_ms) ||
        !control_lease_submit(&authority, snapshot->session_id, snapshot->lease_id,
            snapshot->lease_sequence, snapshot->lease_valid_until_tick_ms, true, now_ms)) {
      ++mailbox->command_rejected_count;
      return false;
    }
  }
  // 心跳必须在撤权状态仍可受理，但它不改变运动授权。
  if (!control_command_mailbox_publish(&mailbox->command, snapshot)) return false;
  gate->authority = authority;
  command_guard_commit(&gate->command_guard, snapshot->sequence);
  agent_link_accept_command(&gate->link, snapshot->sequence, now_ms);
  return true;
}

bool agent_gate_submit_policy(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, const control_policy_snapshot_t *snapshot,
    uint32_t now_ms) {
  if (gate == NULL || mailbox == NULL || snapshot == NULL) return false;
  if (snapshot->target_count > CONTROL_POLICY_MAILBOX_MAX_TARGETS) {
    ++mailbox->policy_rejected_count;
    return false;
  }
  bool enabling = false;
  for (uint8_t i = 0; i < snapshot->target_count; ++i) enabling |= snapshot->targets[i].enabled;
  if (enabling && !control_lease_allows(&gate->authority, snapshot->lease_id, now_ms)) {
    ++mailbox->policy_rejected_count; return false;
  }
  const uint32_t remaining = snapshot->valid_until_tick_ms - now_ms;
  agent_link_t candidate = gate->link;
  if (mailbox->policy.pending || gate->disable_pending_mask != 0U ||
      remaining == 0U || remaining > 100U ||
      !agent_link_accept_policy(&candidate, snapshot->policy_generation, now_ms)) {
    ++mailbox->policy_rejected_count;
    return false;
  }
  if (!control_policy_mailbox_publish(&mailbox->policy, snapshot)) return false;
  if (!enabling) candidate.authorized = gate->link.authorized;
  // 只在成功入邮箱后推进最高受理代数；包括还没执行的策略。
  gate->link = candidate;
  return true;
}

static bool pop_pending_command(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, uint32_t now_ms, bool emit,
    agent_gate_actions_t *out) {
  if (control_mailbox_take_command(mailbox, &out->command_in) &&
      agent_deadline_valid(now_ms, out->command_in.valid_until_tick_ms) &&
      (!out->command_in.target_count ||
          control_lease_allows(&gate->authority, out->command_in.lease_id, now_ms))) {
    out->has_command = true;
    out->command_emit = emit;
    return true;
  }
  return false;
}

void agent_gate_pop_service_actions(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, uint32_t now_ms, bool clock_valid,
    bool admit_command, agent_gate_actions_t *out) {
  if (out == NULL) {
    return;
  }
  // 仅清零控制标志字段（~24B），避免每 1ms 临界区内 memset 超过 5KB 的载荷槽。
  memset(&out->events, 0, sizeof(out->events));
  out->do_session_stop = false;
  out->do_revoke_stop = false;
  out->do_soft_stop = false;
  out->action_flags = 0U;
  out->disable_mask = 0U;
  out->session_sync_authorized = false;
  out->has_discarded_policy = false;
  out->has_discarded_policy_on_disable = false;
  out->has_policy = false;
  out->policy_rejected = false;
  out->policy_enables = false;
  out->policy_set_kernel_auth = false;
  out->has_command = false;
  out->command_emit = false;
  if (gate == NULL || mailbox == NULL) {
    return;
  }
  (void)control_mailbox_take_events(mailbox, &out->events);
  if (out->events.agent_disconnect_edge) agent_gate_request_stop(gate);
  if (gate->session_pending) {
    out->do_session_stop = true;
    gate->session_pending = false;
  }
  const bool connected = mailbox->agent_state_seen && mailbox->agent_connected_requested;
  control_lease_service(&gate->authority, now_ms);
  if (control_lease_take_revocation(&gate->authority)) agent_link_request_stop(&gate->link);
  // agent_link_poll() 会清掉 link.have_command，必须在调用前先采样命令超时状态。
  const bool cmd_timed_out = gate->link.have_command &&
      (uint32_t)(now_ms - gate->link.command_tick_ms) > AGENT_COMMAND_REVOKE_MS;
  const uint8_t action = agent_link_poll(&gate->link, now_ms, connected, clock_valid);
  out->action_flags = action;
  if (action & AGENT_LINK_REVOKE) {
    if (gate->authority.active && (!connected || !clock_valid || cmd_timed_out)) {
      control_lease_revoke(&gate->authority);
      (void)control_lease_take_revocation(&gate->authority); // this barrier already services it
    }
    out->do_revoke_stop = true;
    gate->kernel_authorized = false;
    const bool preserve_new_lease =
        gate->authority.active && gate->authority.lease_id != 0U;
    const control_command_snapshot_t *pending_cmd =
        mailbox->command.pending
            ? &mailbox->command.buffers[
                  mailbox->command.published_buffer % CONTROL_COMMAND_MAILBOX_BUFFER_COUNT]
            : NULL;
    if (!preserve_new_lease || pending_cmd == NULL ||
        pending_cmd->lease_id != gate->authority.lease_id) {
      control_mailbox_clear_command(mailbox);
    } else {
      agent_link_accept_command(&gate->link, pending_cmd->sequence,
          gate->link.command_tick_ms);
      gate->link.lease_valid =
          (uint32_t)(now_ms - gate->link.command_tick_ms) <= AGENT_COMMAND_SOFT_STOP_MS;
      gate->link.soft_stopped = !gate->link.lease_valid;
    }
    const control_policy_snapshot_t *pending_pol =
        mailbox->policy.pending
            ? &mailbox->policy.buffers[
                  mailbox->policy.published_buffer % CONTROL_POLICY_MAILBOX_BUFFER_COUNT]
            : NULL;
    const uint32_t pol_remaining = pending_pol != NULL
        ? (pending_pol->valid_until_tick_ms - now_ms) : 0U;
    if (!preserve_new_lease || !gate->link.lease_valid || pending_pol == NULL ||
        pending_pol->lease_id != gate->authority.lease_id ||
        pending_pol->policy_generation <= gate->applied_policy_generation ||
        pol_remaining == 0U || pol_remaining > 100U) {
      if (control_mailbox_take_policy(mailbox, &out->discarded_policy)) {
        out->has_discarded_policy = true;
      }
    } else {
      bool enabling = false;
      for (uint8_t i = 0; i < pending_pol->target_count; ++i) {
        enabling |= pending_pol->targets[i].enabled;
      }
      if (enabling) {
        gate->link.authorized = true;
      }
      gate->link.revoked = false;
      gate->link.barrier_generation = gate->applied_policy_generation;
    }
  }
  if (gate->disable_pending_mask != 0U) {
    out->disable_mask = gate->disable_pending_mask;
    gate->disable_pending_mask = 0U;
    gate->link.barrier_generation = gate->link.highest_policy_generation;
    ++gate->link.stop_generation;
    // 禁用前已排队的策略不得在下一拍重新武装。
    if (control_mailbox_take_policy(mailbox, &out->discarded_policy_on_disable)) {
      out->has_discarded_policy_on_disable = true;
    }
  }
  // session_sync 的授权参数来自显式策略，而不是 Agent 在线电平。
  out->session_sync_authorized = gate->kernel_authorized && gate->link.authorized;
  out->do_soft_stop = (action & AGENT_LINK_SOFT_STOP) != 0U;
  if (admit_command) {
    (void)pop_pending_command(gate, mailbox, now_ms, false, out);
  }
}

void agent_gate_pop_step_actions(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, uint32_t now_ms, bool clock_valid,
    agent_gate_actions_t *out) {
  agent_gate_pop_service_actions(gate, mailbox, now_ms, clock_valid, false, out);
  if (gate == NULL || mailbox == NULL || out == NULL) {
    return;
  }
  if (control_mailbox_take_policy(mailbox, &out->policy_in)) {
    const control_policy_snapshot_t *policy_in = &out->policy_in;
    const uint32_t remaining = policy_in->valid_until_tick_ms - now_ms;
    out->has_policy = true;
    if (remaining > 0U && remaining <= 100U && gate->link.lease_valid &&
        policy_in->policy_generation > gate->link.barrier_generation) {
      bool enables = false;
      for (uint8_t i = 0; i < policy_in->target_count; ++i) {
        enables |= policy_in->targets[i].enabled;
      }
      if (enables && !control_lease_allows(&gate->authority, policy_in->lease_id, now_ms)) {
        gate->link.authorized = gate->kernel_authorized;
        out->policy_rejected = true;
      } else {
        out->policy_rejected = false;
        out->policy_enables = enables;
        out->policy_set_kernel_auth = (enables && gate->link.authorized);
      }
    } else {
      gate->link.authorized = gate->kernel_authorized;
      out->policy_rejected = true;
    }
  }
  (void)pop_pending_command(gate, mailbox, now_ms, true, out);
}

uint8_t agent_gate_execute_actions(const agent_gate_actions_t *actions,
    motor_control_context_t *ctx, uint32_t now_ms, agent_gate_feedback_t *fb) {
  if (fb != NULL) {
    memset(fb, 0, sizeof(*fb));
  }
  if (actions == NULL) {
    return 0U;
  }
  if (actions->do_session_stop) {
    motor_control_stop_all(ctx, now_ms);
  }
  if (actions->do_revoke_stop) {
    motor_control_stop_all(ctx, now_ms);
  }
  if (actions->has_discarded_policy) {
    reject_policy(ctx, &actions->discarded_policy, now_ms);
  }
  if (actions->disable_mask != 0U) {
    motor_control_disable_mask(ctx, actions->disable_mask, now_ms);
  }
  if (actions->has_discarded_policy_on_disable) {
    reject_policy(ctx, &actions->discarded_policy_on_disable, now_ms);
  }
  session_sync_apply(ctx, &actions->events, actions->session_sync_authorized, now_ms);
  if (actions->do_soft_stop) {
    motor_control_soft_stop_all(ctx, now_ms);
  }
  if (actions->has_policy) {
    const control_policy_snapshot_t *policy_in = &actions->policy_in;
    if (actions->policy_rejected) {
      reject_policy(ctx, policy_in, now_ms);
    } else {
      // 单一实时写者共用静态转换区，避免 4KB 任务栈上出现两份全容量快照。
      static motor_control_policy_snapshot_t policy;
      memset(&policy, 0, sizeof(policy));
      policy.received_tick_ms = policy_in->received_tick_ms;
      policy.request_id = policy_in->request_id;
      policy.policy_generation = policy_in->policy_generation;
      policy.target_count = policy_in->target_count;
      for (uint8_t i = 0; i < policy.target_count; ++i) {
        policy.targets[i].motor_id = policy_in->targets[i].motor_id;
        policy.targets[i].enabled = policy_in->targets[i].enabled;
        policy.targets[i].kp = policy_in->targets[i].kp;
        policy.targets[i].kd = policy_in->targets[i].kd;
        policy.targets[i].confirm_unprotected = policy_in->targets[i].confirm_unprotected;
        policy.targets[i].max_spring_torque_nm = policy_in->targets[i].max_spring_torque_nm;
      }
      if (actions->policy_set_kernel_auth) {
        const bool kauth = motor_control_set_authorization(ctx, true, now_ms);
        if (fb != NULL) {
          fb->update_kernel_auth = true;
          fb->kernel_auth_value = kauth;
        }
      }
      const bool applied = motor_control_apply_policy(ctx, &policy, now_ms);
      if (!applied) {
        reject_policy(ctx, policy_in, now_ms);
      } else if (fb != NULL) {
        fb->update_applied_gen = true;
        fb->applied_gen = policy_in->policy_generation;
      }
      if (actions->policy_enables && (!applied || !motor_control_any_policy_enabled(ctx))) {
        if (fb != NULL) {
          fb->clear_auth_on_fail = true;
        }
        (void)motor_control_set_authorization(ctx, false, now_ms);
      }
    }
  }
  if (actions->has_command) {
    static motor_control_command_snapshot_t command;
    const control_command_snapshot_t *command_in = &actions->command_in;
    memset(&command, 0, sizeof(command));
    command.sequence = command_in->sequence;
    command.received_tick_ms = command_in->received_tick_ms;
    command.valid_until_tick_ms = command_in->valid_until_tick_ms;
    command.target_count = command_in->target_count;
    for (uint8_t i = 0; i < command.target_count; ++i) {
      command.targets[i].motor_id = command_in->targets[i].motor_id;
      command.targets[i].position_rad = command_in->targets[i].position;
      command.targets[i].velocity_rad_s = command_in->targets[i].velocity;
      command.targets[i].effort_nm = command_in->targets[i].effort;
    }
    if (actions->command_emit) {
      (void)motor_control_apply_command_snapshot(ctx, &command, now_ms);
    } else {
      (void)motor_control_admit_command_snapshot(ctx, &command, now_ms);
    }
  }
  return actions->action_flags;
}

void agent_gate_commit_feedback(agent_control_gate_t *gate,
    const agent_gate_feedback_t *fb) {
  if (gate == NULL || fb == NULL) {
    return;
  }
  if (fb->update_kernel_auth) {
    gate->kernel_authorized = fb->kernel_auth_value;
  }
  if (fb->update_applied_gen && fb->applied_gen > gate->applied_policy_generation) {
    gate->applied_policy_generation = fb->applied_gen;
  }
  if (fb->clear_auth_on_fail) {
    gate->kernel_authorized = false;
    gate->link.authorized = false;
  }
}

#ifdef HOST_TEST
static agent_gate_actions_t g_gate_actions_scratch;

uint8_t agent_gate_service(agent_control_gate_t *gate, control_mailbox_t *mailbox,
    motor_control_context_t *ctx, uint32_t now_ms, bool clock_valid) {
  if (gate == NULL || mailbox == NULL) {
    return 0U;
  }
  agent_gate_pop_service_actions(gate, mailbox, now_ms, clock_valid, false,
      &g_gate_actions_scratch);
  return agent_gate_execute_actions(&g_gate_actions_scratch, ctx, now_ms, NULL);
}

void agent_gate_admit_command(agent_control_gate_t *gate, control_mailbox_t *mailbox,
    motor_control_context_t *ctx, uint32_t now_ms) {
  if (gate == NULL || mailbox == NULL) {
    return;
  }
  memset(&g_gate_actions_scratch, 0, sizeof(g_gate_actions_scratch));
  if (pop_pending_command(gate, mailbox, now_ms, false, &g_gate_actions_scratch)) {
    (void)agent_gate_execute_actions(&g_gate_actions_scratch, ctx, now_ms, NULL);
  }
}

void agent_gate_step(agent_control_gate_t *gate, control_mailbox_t *mailbox,
    motor_control_context_t *ctx, uint32_t now_ms, bool clock_valid) {
  if (gate == NULL || mailbox == NULL) {
    return;
  }
  agent_gate_feedback_t fb = {0};
  agent_gate_pop_step_actions(gate, mailbox, now_ms, clock_valid,
      &g_gate_actions_scratch);
  (void)agent_gate_execute_actions(&g_gate_actions_scratch, ctx, now_ms, &fb);
  agent_gate_commit_feedback(gate, &fb);
}
#endif

#ifndef AGENT_CONTROL_GATE_H
#define AGENT_CONTROL_GATE_H

#include "agent_protocol.h"
#include "control_lease.h"
#include "control_mailbox.h"
#include "motor_control.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint64_t session_id;
  uint32_t last_sequence;
  bool has_command;
} control_command_guard_t;

// 与 mailbox 共用调用方临界区；step/service 只由内核唯一写任务调用。
typedef struct {
  agent_link_t link;
  control_lease_state_t authority;
  control_command_guard_t command_guard;
  bool kernel_authorized;
  bool session_pending;
  uint32_t applied_policy_generation;
  uint64_t disable_pending_mask;
} agent_control_gate_t;

typedef struct {
  control_mailbox_events_t events;
  bool do_session_stop;
  bool do_revoke_stop;
  bool do_soft_stop;
  uint8_t action_flags;
  uint64_t disable_mask;
  bool session_sync_authorized;
  bool has_discarded_policy;
  control_policy_snapshot_t discarded_policy;
  bool has_discarded_policy_on_disable;
  control_policy_snapshot_t discarded_policy_on_disable;
  bool has_policy;
  bool policy_rejected;
  bool policy_enables;
  bool policy_set_kernel_auth;
  control_policy_snapshot_t policy_in;
  bool has_command;
  bool command_emit;
  control_command_snapshot_t command_in;
} agent_gate_actions_t;

typedef struct {
  bool update_kernel_auth;
  bool kernel_auth_value;
  bool update_applied_gen;
  uint32_t applied_gen;
  bool clear_auth_on_fail;
} agent_gate_feedback_t;

typedef struct {
  uint32_t command_sequence;
  uint32_t stop_generation;
  uint32_t required_policy_generation;
  bool lease_valid;
  bool authorized;
  control_lease_state_t authority;
} agent_gate_status_t;

void agent_gate_begin_session(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, uint64_t session_id);
void agent_gate_set_connected(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, bool connected);
void agent_gate_set_clock_valid(agent_control_gate_t *gate, bool valid);
void agent_gate_request_stop(agent_control_gate_t *gate);
void agent_gate_request_disable(agent_control_gate_t *gate, uint64_t motor_mask);
bool agent_gate_submit_lease(agent_control_gate_t *gate, uint64_t session_id,
    uint64_t lease_id, uint32_t sequence, uint32_t deadline, bool active,
    uint32_t now_ms);
void agent_gate_copy_status(const agent_control_gate_t *gate, uint32_t now_ms,
    agent_gate_status_t *out);
bool agent_gate_submit_command(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, const control_command_snapshot_t *snapshot,
    uint32_t now_ms);
bool agent_gate_submit_command_with_lease(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, control_command_snapshot_t *snapshot,
    uint64_t session_id, uint64_t *lease_id_io, uint32_t *lease_seq_io,
    uint32_t *lease_epoch_io, uint32_t lease_timeout_ms,
    bool require_matching_lease, uint32_t now_ms);
bool agent_gate_submit_policy(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, const control_policy_snapshot_t *snapshot,
    uint32_t now_ms);
bool agent_gate_submit_policy_with_lease(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, control_policy_snapshot_t *snapshot,
    uint64_t session_id, uint64_t *lease_id_io, uint32_t *lease_seq_io,
    uint32_t *lease_epoch_io, uint32_t lease_timeout_ms, uint32_t now_ms);
void agent_gate_pop_service_actions(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, uint32_t now_ms, bool clock_valid,
    bool admit_command, agent_gate_actions_t *out);
void agent_gate_pop_step_actions(agent_control_gate_t *gate,
    control_mailbox_t *mailbox, uint32_t now_ms, bool clock_valid,
    agent_gate_actions_t *out);
uint8_t agent_gate_execute_actions(const agent_gate_actions_t *actions,
    motor_control_context_t *ctx, uint32_t now_ms, agent_gate_feedback_t *fb);
void agent_gate_commit_feedback(agent_control_gate_t *gate,
    const agent_gate_feedback_t *fb);
#ifdef HOST_TEST
uint8_t agent_gate_service(agent_control_gate_t *gate, control_mailbox_t *mailbox,
    motor_control_context_t *ctx, uint32_t now_ms, bool clock_valid);
void agent_gate_admit_command(agent_control_gate_t *gate, control_mailbox_t *mailbox,
    motor_control_context_t *ctx, uint32_t now_ms);
void agent_gate_step(agent_control_gate_t *gate, control_mailbox_t *mailbox,
    motor_control_context_t *ctx, uint32_t now_ms, bool clock_valid);
#endif

#ifdef __cplusplus
}
#endif
#endif

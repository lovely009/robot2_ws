#include "motor_bridge_schedule.h"

#include <stddef.h>

void motor_bridge_status_sched_reset(motor_bridge_status_sched_t *sched,
    uint32_t now_ms, uint32_t status_period_ms) {
  if (sched == NULL) return;
  sched->last_status_tick_ms = now_ms - status_period_ms;
  sched->sent_fingerprint = 0U;
  sched->have_sent_status = false;
  sched->status_dirty = true;
}

void motor_bridge_status_sched_mark_dirty(motor_bridge_status_sched_t *sched) {
  if (sched == NULL) return;
  sched->status_dirty = true;
}

bool motor_bridge_status_sched_should_sample(
    const motor_bridge_status_sched_t *sched, uint32_t now_ms,
    uint32_t status_period_ms, uint32_t min_interval_ms) {
  if (sched == NULL) return false;
  if (!sched->have_sent_status) return true;
  const uint32_t elapsed = (uint32_t)(now_ms - sched->last_status_tick_ms);
  return elapsed >= status_period_ms || elapsed >= min_interval_ms;
}

bool motor_bridge_status_sched_should_publish(
    motor_bridge_status_sched_t *sched, uint32_t now_ms,
    uint32_t status_period_ms, uint32_t fingerprint) {
  if (sched == NULL) return false;
  const bool periodic_due = !sched->have_sent_status ||
      (uint32_t)(now_ms - sched->last_status_tick_ms) >= status_period_ms;
  if (!sched->have_sent_status || fingerprint != sched->sent_fingerprint) {
    sched->status_dirty = true;
  }
  return periodic_due || sched->status_dirty;
}

void motor_bridge_status_sched_on_published(
    motor_bridge_status_sched_t *sched, uint32_t now_ms,
    uint32_t fingerprint, bool ok) {
  if (sched == NULL) return;
  sched->last_status_tick_ms = now_ms;
  if (ok) {
    sched->sent_fingerprint = fingerprint;
    sched->have_sent_status = true;
    sched->status_dirty = false;
  }
}

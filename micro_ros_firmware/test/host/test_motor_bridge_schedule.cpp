// 直接测试真实 motor_bridge_schedule 模块（无源码切片 hack）。
#include <cassert>
#include <cstdint>

#include "motor_bridge_schedule.h"

int main() {
  constexpr uint32_t kPeriodMs = 100U;
  constexpr uint32_t kMinIntervalMs = 50U;

  motor_bridge_status_sched_t sched{};
  motor_bridge_status_sched_reset(&sched, 0U, kPeriodMs);
  assert(!sched.have_sent_status && sched.status_dirty);

  // 首次必发。
  assert(motor_bridge_status_sched_should_sample(&sched, 0U, kPeriodMs, kMinIntervalMs));
  assert(motor_bridge_status_sched_should_publish(&sched, 0U, kPeriodMs, 42U));
  motor_bridge_status_sched_on_published(&sched, 0U, 42U, true);
  assert(sched.have_sent_status && !sched.status_dirty && sched.sent_fingerprint == 42U);

  // 未达最小间隔（49ms < 50ms）：不采样不发。
  assert(!motor_bridge_status_sched_should_sample(&sched, 49U, kPeriodMs, kMinIntervalMs));

  // 达最小间隔但未达周期且指纹未变：采样但不发。
  assert(motor_bridge_status_sched_should_sample(&sched, 50U, kPeriodMs, kMinIntervalMs));
  assert(!motor_bridge_status_sched_should_publish(&sched, 50U, kPeriodMs, 42U));

  // 达周期（100ms）：即使指纹未变也必发。
  assert(motor_bridge_status_sched_should_sample(&sched, 100U, kPeriodMs, kMinIntervalMs));
  assert(motor_bridge_status_sched_should_publish(&sched, 100U, kPeriodMs, 42U));
  motor_bridge_status_sched_on_published(&sched, 100U, 42U, true);
  assert(sched.last_status_tick_ms == 100U);

  // 指纹变化（43U）在 50ms 最小间隔触发脏发布；发布失败保留脏位与旧指纹。
  assert(motor_bridge_status_sched_should_sample(&sched, 150U, kPeriodMs, kMinIntervalMs));
  assert(motor_bridge_status_sched_should_publish(&sched, 150U, kPeriodMs, 43U));
  motor_bridge_status_sched_on_published(&sched, 150U, 43U, false);
  assert(sched.status_dirty && sched.sent_fingerprint == 42U);

  // 下一最小间隔（200ms）重试成功：清脏并刷新指纹。
  assert(motor_bridge_status_sched_should_sample(&sched, 200U, kPeriodMs, kMinIntervalMs));
  assert(motor_bridge_status_sched_should_publish(&sched, 200U, kPeriodMs, 43U));
  motor_bridge_status_sched_on_published(&sched, 200U, 43U, true);
  assert(!sched.status_dirty && sched.sent_fingerprint == 43U);

  // 显式标脏（例如 /control/stop）在达到最小间隔时立即发布。
  motor_bridge_status_sched_mark_dirty(&sched);
  assert(motor_bridge_status_sched_should_publish(&sched, 250U, kPeriodMs, 43U));
  return 0;
}

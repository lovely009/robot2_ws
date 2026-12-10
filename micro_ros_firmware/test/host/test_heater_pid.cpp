// heater 回归：纯 PID 特征 + 真实安全状态机（HOST_TEST 下 heater.cpp 的
// 故障分类、看门狗与 CCR 门禁全部按线上代码执行）。
#include "heater.h"

#include <cassert>
#include <cmath>
#include <cstdio>

static bool near(float a, float b) {
  return std::fabs(a - b) < 1e-4f;
}

static void test_pid_pure_function(void) {
  heater_pid_state_t s{};

  // 冷板（0°C）：首轮 P=100*40 + I=50*40 = 6000 → 钳到上限 500。
  assert(near(heater_pid_update(&s, 0.0f), 500.0f));

  // 高温（80°C，误差 -40）：输出钳到 0。
  heater_pid_state_t hot{};
  assert(near(heater_pid_update(&hot, 80.0f), 0.0f));

  // 恰在目标：稳态输出 0，状态误差归零。
  heater_pid_state_t at{};
  assert(near(heater_pid_update(&at, 40.0f), 0.0f));
  assert(near(at.err_l, 0.0f) && near(at.err_ll, 0.0f));

  // 误差递推：连续两次 39°C（e=1），第二次用上历史项
  // out = 100*1 + 50*(1+1+0) + 10*(1-1) = 200。
  heater_pid_state_t warm{};
  (void)heater_pid_update(&warm, 39.0f);
  assert(near(heater_pid_update(&warm, 39.0f), 200.0f));

  // P0 #2: NaN / Inf / -105°C(0x800) / 超温硬关断 >=55°C / 过低 <-20°C 必须清零状态并返回 0。
  heater_pid_state_t fault = warm;
  assert(near(heater_pid_update(&fault, NAN), 0.0f));
  assert(near(fault.err_l, 0.0f) && near(fault.err_ll, 0.0f));
  fault = warm;
  assert(near(heater_pid_update(&fault, INFINITY), 0.0f));
  assert(near(fault.err_l, 0.0f) && near(fault.err_ll, 0.0f));
  fault = warm;
  assert(near(heater_pid_update(&fault, -INFINITY), 0.0f));
  assert(near(fault.err_l, 0.0f) && near(fault.err_ll, 0.0f));
  fault = warm;
  assert(near(heater_pid_update(&fault, -105.0f), 0.0f));
  assert(near(fault.err_l, 0.0f) && near(fault.err_ll, 0.0f));
  fault = warm;
  assert(near(heater_pid_update(&fault, -20.1f), 0.0f));
  assert(near(fault.err_l, 0.0f) && near(fault.err_ll, 0.0f));
  fault = warm;
  assert(near(heater_pid_update(&fault, 55.0f), 0.0f));
  assert(near(fault.err_l, 0.0f) && near(fault.err_ll, 0.0f));
}

static void test_duty_clamp(void) {
  heater_host_reset();
  heater_set_duty(400U);
  assert(heater_host_get_ccr() == 400U);
  heater_set_duty(600U);  // 超过 kMaxCcr (500) 必须钳位
  assert(heater_host_get_ccr() == 500U);
  heater_set_duty(0U);
  assert(heater_host_get_ccr() == 0U);
}

static void test_comm_fault_is_recoverable(void) {
  heater_host_reset();
  heater_set_duty(400U);
  assert(heater_host_get_ccr() == 400U);

  // 瞬态通信故障：立即清零 CCR 并挡住后续写入。
  heater_latch_comm_fault();
  assert(heater_host_get_ccr() == 0U);
  assert(heater_is_comm_fault_latched());
  assert(heater_is_fault_latched());
  heater_set_duty(400U);
  assert(heater_host_get_ccr() == 0U);

  // 只有显式清除后才恢复输出。
  heater_clear_comm_fault();
  assert(!heater_is_comm_fault_latched());
  assert(!heater_is_fault_latched());
  heater_set_duty(400U);
  assert(heater_host_get_ccr() == 400U);
}

static void test_safety_fault_is_permanent(void) {
  heater_host_reset();
  heater_set_duty(400U);
  assert(heater_host_get_ccr() == 400U);

  // 永久安全故障：立即硬件清零 CCR 并挡住后续写入。
  heater_latch_safety_fault();
  assert(heater_host_get_ccr() == 0U);
  assert(heater_is_safety_fault_latched());
  assert(heater_is_fault_latched());

  // 通信故障恢复路径绝不能解锁永久安全故障。
  heater_clear_comm_fault();
  assert(heater_is_safety_fault_latched());
  assert(heater_is_fault_latched());
  heater_set_duty(400U);
  assert(heater_host_get_ccr() == 0U);
  heater_set_duty(500U);
  assert(heater_host_get_ccr() == 0U);

  // heater_init() 也不是复位：上电初始化不得清安全锁存。
  heater_init();
  assert(heater_is_safety_fault_latched());
}

static void test_watchdog_trips_permanent_safety_fault(void) {
  heater_host_reset();
  heater_note_alive(1000U, true);
  heater_set_duty(400U);
  assert(heater_host_get_ccr() == 400U);

  // 恰好 250ms 不超时（判定为 > 250ms）。
  heater_watchdog_check(1250U);
  assert(!heater_is_safety_fault_latched());
  assert(heater_host_get_ccr() == 400U);

  // 251ms 无心跳：永久安全锁存 + 硬件 CCR 清零。
  heater_watchdog_check(1251U);
  assert(heater_is_safety_fault_latched());
  assert(heater_is_fault_latched());
  assert(heater_host_get_ccr() == 0U);

  // 恢复路径（通信故障清除）不得解锁看门狗锁存。
  heater_clear_comm_fault();
  assert(heater_is_safety_fault_latched());
  heater_set_duty(400U);
  assert(heater_host_get_ccr() == 0U);
}

static void test_watchdog_ignores_inactive_heater(void) {
  heater_host_reset();
  heater_note_alive(0U, false);
  heater_watchdog_check(100000U);
  assert(!heater_is_safety_fault_latched());
  assert(!heater_is_fault_latched());
  assert(heater_host_get_ccr() == 0U);

  // 未锁存，后续仍可正常输出。
  heater_set_duty(400U);
  assert(heater_host_get_ccr() == 400U);

  // 写入 0 占空比后即使心跳陈旧也不算“正在加热”。
  heater_note_alive(200000U, true);
  heater_set_duty(0U);
  heater_watchdog_check(300000U);
  assert(!heater_is_safety_fault_latched());
}

static void test_legacy_aliases_map_to_comm_fault(void) {
  heater_host_reset();
  heater_latch_fault();
  assert(heater_is_comm_fault_latched());
  assert(!heater_is_safety_fault_latched());
  assert(heater_is_fault_latched());
  heater_clear_fault_latch();
  assert(!heater_is_fault_latched());
  heater_set_duty(400U);
  assert(heater_host_get_ccr() == 400U);
}

static void test_apply_control_atomic_and_watchdog(void) {
  heater_host_reset();
  heater_apply_control(350U, 500U);
  assert(heater_host_get_ccr() == 350U);
  heater_watchdog_check(750U);
  assert(!heater_is_safety_fault_latched());
  // apply_control(0) atomically zeroes CCR and clears active so watchdog won't false-trip
  heater_apply_control(0U, 750U);
  assert(heater_host_get_ccr() == 0U);
  heater_watchdog_check(2000U);
  assert(!heater_is_safety_fault_latched());
  // Re-arm and verify watchdog catches stall
  heater_apply_control(400U, 2000U);
  heater_watchdog_check(2251U);
  assert(heater_is_safety_fault_latched());
  assert(heater_host_get_ccr() == 0U);
  heater_apply_control(400U, 2260U);
  assert(heater_host_get_ccr() == 0U);
}

int main() {
  test_pid_pure_function();
  test_duty_clamp();
  test_comm_fault_is_recoverable();
  test_safety_fault_is_permanent();
  test_apply_control_atomic_and_watchdog();
  test_watchdog_trips_permanent_safety_fault();
  test_watchdog_ignores_inactive_heater();
  test_legacy_aliases_map_to_comm_fault();
  std::printf("test_heater_pid: ok\n");
  return 0;
}

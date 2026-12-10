// 加热器：TIM3 HardwareTimer 唯一所有者 + 纯 PID（官方 imu_temp_ctrl 系数）。
//
// 安全状态机（跨任务，sensor_task prio 2 写入 / motor_rt_task prio 3 监督）：
//   - 瞬态通信故障 comm_fault：DRDY 超时、SPI 读失败、温度 NaN；
//     连续 5 帧有效采样后可由 heater_clear_comm_fault() 清除。
//   - 永久安全故障 safety_fault：热失控、看门狗超时、硬超温；
//     任何恢复路径都不清除，只能 MCU 复位。
// 故障判断、CCR 写入与 active 标志更新都在同一临界区内完成，避免
// “检查通过 → 被抢占 → 锁存故障 → 覆盖写 CCR” 的 TOCTOU 竞态。
#include "heater.h"

#include <math.h>
#include <stddef.h>

#ifndef HOST_TEST
#include <Arduino.h>
#include <HardwareTimer.h>
#include <STM32FreeRTOS.h>
#endif

// 输出单位为 TIM3 CCR 计数：ARR=10000 → PWM 500Hz，占空比 = duty/(ARR+1)。
static constexpr float kDesiredTempC = 40.0f;
static constexpr float kPidKp = 100.0f;  // 每 °C 误差的 CCR 增量
static constexpr float kPidKi = 50.0f;
static constexpr float kPidKd = 10.0f;
static constexpr float kMaxCcr = 500.0f; // CCR 上限（≤ ARR=10000，即 5%）
static constexpr uint16_t kMaxCcrCount = 500U;
static constexpr float kMinTempC = -20.0f;
static constexpr float kHardShutdownTempC = 55.0f;
static constexpr uint32_t kWatchdogTimeoutMs = 250U;

extern "C" void heater_pid_reset(heater_pid_state_t *state) {
  if (state == NULL) {
    return;
  }
  state->err_l = 0.0f;
  state->err_ll = 0.0f;
}

extern "C" float heater_pid_update(heater_pid_state_t *state,
    float measured_c) {
  if (state == NULL || !isfinite(measured_c) ||
      measured_c < kMinTempC || measured_c >= kHardShutdownTempC) {
    heater_pid_reset(state);
    return 0.0f;
  }
  const float err = kDesiredTempC - measured_c;
  float out = kPidKp * err +
      kPidKi * (err + state->err_l + state->err_ll) +
      kPidKd * (err - state->err_l);
  if (!isfinite(out)) {
    heater_pid_reset(state);
    return 0.0f;
  }
  state->err_ll = state->err_l;
  state->err_l = err;
  if (out > kMaxCcr) {
    out = kMaxCcr;
  }
  if (out < 0.0f) {
    out = 0.0f;
  }
  return out;
}

namespace {

// 跨任务共享状态：只在 heater_crit_enter()/heater_crit_exit() 之间读写。
volatile uint32_t g_heater_heartbeat_ms = 0U;
volatile bool g_heater_active = false;
volatile bool g_comm_fault_latched = false;
volatile bool g_safety_fault_latched = false;

#ifndef HOST_TEST
inline void heater_crit_enter(void) {
  taskENTER_CRITICAL();
}

inline void heater_crit_exit(void) {
  taskEXIT_CRITICAL();
}

// heater_init() 已完成 TIM3 CH4 PWM 配置，直接写 CCR4 是单条寄存器存储，
// 与 HardwareTimer::setCaptureCompare 等价，可在临界区内安全调用。
inline void heater_hw_write_ccr(uint16_t ccr) {
  TIM3->CCR4 = ccr;
}
#else
// HOST_TEST：用普通变量替代 TIM3->CCR4，临界区退化为普通执行。
volatile uint16_t g_heater_host_ccr = 0U;

inline void heater_crit_enter(void) {}

inline void heater_crit_exit(void) {}

inline void heater_hw_write_ccr(uint16_t ccr) {
  g_heater_host_ccr = ccr;
}
#endif

#ifndef HOST_TEST
HardwareTimer &heater_timer() {
  static HardwareTimer tim3(TIM3);
  return tim3;
}
#endif

} // namespace

#ifndef HOST_TEST
extern "C" void heater_init(void) {
  // 配置 TIM3 为 500Hz、ARR = 10000 ticks（匹配 kMaxCcr = 500.0f = 5% 占空比）；
  // setPrescaleFactor() 接收 1-based 分频系数，内部写入 PSC = prescaler - 1。
  HardwareTimer &tim = heater_timer();
  const uint32_t clk_hz = tim.getTimerClkFreq();
  uint32_t psc = clk_hz / (500U * 10000U);
  if (psc == 0U) {
    psc = 1U;
  }
  tim.pause();
  tim.setMode(4, TIMER_OUTPUT_COMPARE_PWM1, PB1_ALT1);
  tim.setPrescaleFactor(psc);
  tim.setOverflow(10000U, TICK_FORMAT);
  tim.setCaptureCompare(4, 0U, TICK_COMPARE_FORMAT);
  tim.resume();
}
#else
extern "C" void heater_init(void) {
  heater_crit_enter();
  g_heater_host_ccr = 0U;
  g_heater_heartbeat_ms = 0U;
  g_heater_active = false;
  heater_crit_exit();
}

extern "C" uint16_t heater_host_get_ccr(void) {
  return g_heater_host_ccr;
}

extern "C" void heater_host_reset(void) {
  heater_crit_enter();
  g_heater_host_ccr = 0U;
  g_heater_heartbeat_ms = 0U;
  g_heater_active = false;
  g_comm_fault_latched = false;
  g_safety_fault_latched = false;
  heater_crit_exit();
}
#endif

extern "C" void heater_set_duty(uint16_t ccr) {
  heater_crit_enter();
  if (g_comm_fault_latched || g_safety_fault_latched) {
    ccr = 0U;
  } else if (ccr > kMaxCcrCount) {
    ccr = kMaxCcrCount;
  }
  heater_hw_write_ccr(ccr);
  // 供 motor_rt_task 的看门狗判断“本拍是否真的在加热”。
  g_heater_active = (ccr > 0U);
  heater_crit_exit();
}

extern "C" void heater_apply_control(uint16_t ccr, uint32_t now_ms) {
  heater_crit_enter();
  if (g_comm_fault_latched || g_safety_fault_latched) {
    ccr = 0U;
  } else if (ccr > kMaxCcrCount) {
    ccr = kMaxCcrCount;
  }
  heater_hw_write_ccr(ccr);
  g_heater_heartbeat_ms = now_ms;
  g_heater_active = (ccr > 0U);
  heater_crit_exit();
}

extern "C" void heater_note_alive(uint32_t now_ms, bool active) {
  heater_crit_enter();
  g_heater_heartbeat_ms = now_ms;
  if (!active || g_comm_fault_latched || g_safety_fault_latched) {
    heater_hw_write_ccr(0U);
    g_heater_active = false;
  } else {
    g_heater_active = true;
  }
  heater_crit_exit();
}

extern "C" void heater_watchdog_check(uint32_t now_ms) {
  heater_crit_enter();
  if (g_heater_active &&
      (uint32_t)(now_ms - g_heater_heartbeat_ms) > kWatchdogTimeoutMs) {
    g_safety_fault_latched = true;
    g_heater_active = false;
    heater_hw_write_ccr(0U);
  }
  heater_crit_exit();
}

extern "C" void heater_latch_comm_fault(void) {
  heater_crit_enter();
  g_comm_fault_latched = true;
  g_heater_active = false;
  heater_hw_write_ccr(0U);
  heater_crit_exit();
}

extern "C" void heater_clear_comm_fault(void) {
  heater_crit_enter();
  g_comm_fault_latched = false;
  heater_crit_exit();
}

extern "C" bool heater_is_comm_fault_latched(void) {
  heater_crit_enter();
  const bool latched = g_comm_fault_latched;
  heater_crit_exit();
  return latched;
}

extern "C" void heater_latch_safety_fault(void) {
  heater_crit_enter();
  g_safety_fault_latched = true;
  g_heater_active = false;
  heater_hw_write_ccr(0U);
  heater_crit_exit();
}

extern "C" bool heater_is_safety_fault_latched(void) {
  heater_crit_enter();
  const bool latched = g_safety_fault_latched;
  heater_crit_exit();
  return latched;
}

extern "C" bool heater_is_fault_latched(void) {
  heater_crit_enter();
  const bool latched = g_comm_fault_latched || g_safety_fault_latched;
  heater_crit_exit();
  return latched;
}

// 兼容旧接口：历史调用方语义都是“瞬态故障，可恢复”，映射到通信故障类。
extern "C" void heater_latch_fault(void) {
  heater_latch_comm_fault();
}

extern "C" void heater_clear_fault_latch(void) {
  heater_clear_comm_fault();
}

// 板温加热（TIM3_CH4/PB1）：PWM 所有权在 .cpp，PID 为不依赖 Arduino 的
// 纯函数（HOST_TEST 下直编，真实安全状态机也可在 host 测试，见 test_heater_pid）。
#ifndef HEATER_H
#define HEATER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  float err_l;  // 上一次误差（°C）
  float err_ll; // 上两次误差（°C）
} heater_pid_state_t;

// 目标 40°C 3 拍滑窗 PD 控制器：返回 TIM3 CCR，钳在 [0,500]
// （PWM 500Hz/ARR=10000，500 即占空比上限 5%；无真积分项，稳态存在 1-2°C 静差）。
float heater_pid_update(heater_pid_state_t *state, float measured_c);

// 清零加热 PID 历史误差状态（传感器超时或故障恢复时调用）。
void heater_pid_reset(heater_pid_state_t *state);

// TIM3_CH4/PB1 初始化（500Hz、初始占空比 0）。
void heater_init(void);

// 设置 CCR（内部钳在 [0, 500]；任一故障锁存生效时强制归 0）。
// 故障检查、CCR 写入与 active 标志更新在同一临界区内完成（跨任务原子）。
void heater_set_duty(uint16_t ccr);
// 单一临界区内原子提交占空比 + 心跳时刻 + 活跃标志，消除看门狗空窗。
void heater_apply_control(uint16_t ccr, uint32_t now_ms);

// 跨任务活性监督：sensor_task 汇报心跳，motor_rt_task 监督超时（>250ms）后
// 直接硬件写 TIM3->CCR4=0 并锁存“永久安全故障”，防止 sensor_task 挂死或恢复后覆盖。
void heater_note_alive(uint32_t now_ms, bool active);
void heater_watchdog_check(uint32_t now_ms);

// 故障分类 1：瞬态通信故障（DRDY 超时 / SPI 读失败 / 温度 NaN）。
// 只能由 heater_clear_comm_fault() 在连续 5 帧有效 IMU 采样后清除。
void heater_latch_comm_fault(void);
void heater_clear_comm_fault(void);
bool heater_is_comm_fault_latched(void);

// 故障分类 2：永久安全故障（热失控 / 跨任务看门狗超时 / 硬超温）。
// 任何恢复路径都不得清除，只能 MCU 复位（host 测试用 heater_host_reset）。
void heater_latch_safety_fault(void);
bool heater_is_safety_fault_latched(void);

// 任一故障锁存的合并查询（comm || safety）。
bool heater_is_fault_latched(void);

// 兼容旧接口：映射到瞬态通信故障类。
void heater_latch_fault(void);
void heater_clear_fault_latch(void);

#ifdef HOST_TEST
// 仅 host 测试：读取 HOST_TEST 下替代 TIM3->CCR4 的假寄存器，并复位全部状态。
uint16_t heater_host_get_ccr(void);
void heater_host_reset(void);
#endif

#ifdef __cplusplus
}
#endif

#endif

#ifndef NECK_SERVO_BUS_H
#define NECK_SERVO_BUS_H

// UART9（PD14=RX / PD15=TX，1 Mbps 半双工）板级舵机总线驱动。
// TX 走 DMA1_Stream2（.dma_noinit/RAM_D2）+ UART9 TC 完成中断；
// RX 启用 16 字节硬件 FIFO + RXFT/IDLE 中断即时唤醒任务，独立占用 UART9_IRQHandler。

#include <stdbool.h>
#include <stdint.h>

#include "neck_servo_core.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*neck_servo_bus_sleep_fn)(void);

// 初始化 UART9（1 Mbps, 8N1, DMA1_Stream2 TX + FIFO RXFT/IDLE/EIE 中断）并注册延时回调。
bool neck_servo_bus_init(neck_servo_bus_sleep_fn sleep_1ms_fn);

// 由独占 UART9 的 neck_task 实现（弱符号兜底）：等待 TX 完成或 RX 帧到达通知；
// timeout_ms=0 时仅排空残留通知。
bool neck_servo_bus_wait_event(uint32_t timeout_ms);
void neck_servo_bus_wake_from_isr(void);

// 获取适配 neck_servo_core_t 的板级总线操作表。
const neck_servo_bus_ops_t *neck_servo_bus_ops(void);

// 获取/清零 UART9 接收统计。
void neck_servo_bus_get_stats(neck_bus_stats_t *stats);
void neck_servo_bus_reset_stats(void);

#ifdef __cplusplus
}
#endif

#endif // NECK_SERVO_BUS_H

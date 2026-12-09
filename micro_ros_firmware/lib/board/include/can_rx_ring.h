// 每总线静态 RX 环：前三路由各自 FDCAN ISR 生产，CAN4 由 motor_rt 轮询生产。
// 每个环只有一个生产者，均由 motor_rt 消费（SPSC）。
// push 只推进 head，pop 只推进 tail；head/tail 均为
// 32 位自然对齐，Cortex-M7 上单加载/存储原子。**环满丢弃新帧并计数、不移动 tail**——ISR 侧不能
// 回收仍可能被消费者读取的槽位。
// 帧元素含 ISR 盖章的 MCU 单调接收时戳（rx_tick_ms，与内核 millis() 同一 HAL 计数器）与 is_brs，
// bus_index 由 ISR 填写。

#ifndef CAN_RX_RING_H
#define CAN_RX_RING_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "firmware_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_RX_BUS_COUNT FIRMWARE_CAN_BUS_COUNT
#define CAN_RX_RING_CAPACITY 64U // ARD §21.1：初始深度 64，仅台架数据可调
#define CAN_RX_FRAME_BYTES 64U

typedef struct {
  uint8_t bus_index;
  uint32_t can_id;
  bool is_extended;
  bool is_fd;
  bool is_brs;
  uint8_t dlc;
  uint32_t rx_tick_ms; // ISR 盖章：HAL/millis 同一单调时基毫秒（勿用 FreeRTOS
                       // tick——其起点为调度器启动，与 millis 存在启动期恒定偏移）
  uint8_t data[CAN_RX_FRAME_BYTES];
} can_rx_frame_t;

typedef struct {
  can_rx_frame_t slots[CAN_RX_RING_CAPACITY];
  volatile uint32_t head; // ISR 写序号（单调递增，槽位 = head % CAPACITY）
  volatile uint32_t tail; // 任务读序号（单调递增，槽位 = tail % CAPACITY）
  // 诊断（ARD §21.4）：投递总数与环满丢弃数，统计对账 rx_count = 弹出 + 在环。
  uint32_t rx_count;
  uint32_t overflow_count;
} can_rx_ring_t;

// 静态初始化（零态即可用，此函数用于显式复位与可读性）。
void can_rx_ring_init(can_rx_ring_t *ring);

// 单生产者入环，可在 ISR 或任务中使用。环满时丢弃新帧并计数。
bool can_rx_ring_push_from_isr(can_rx_ring_t *ring, const can_rx_frame_t *frame);

// 任务侧批量弹出（最多 max_count 帧），返回实际弹出数。
uint32_t can_rx_ring_pop(can_rx_ring_t *ring, can_rx_frame_t *out, uint32_t max_count);

// 任务侧查询在环帧数。
uint32_t can_rx_ring_pending(const can_rx_ring_t *ring);

// 跨任务安全读取累计溢出丢帧数（与 prio-4 FDCAN ISR 原子配合）。
uint32_t can_rx_ring_overflow_count(const can_rx_ring_t *ring);

#ifdef __cplusplus
}
#endif

#endif // CAN_RX_RING_H

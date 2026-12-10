// 每总线静态 RX 环实现（SPSC：ISR 生产 / 任务消费，见 can_rx_ring.h）。
// head/tail 为单调递增序号：差值 (head - tail) 即在环帧数（uint32 回绕安全），
// 槽位取模；环满判定 head - tail >= CAPACITY，不牺牲槽位。

#include "can_rx_ring.h"

#include <string.h>

void can_rx_ring_init(can_rx_ring_t *ring) {
  if (ring == NULL) {
    return;
  }
  memset(ring, 0, sizeof(*ring));
}

bool can_rx_ring_push_from_isr(can_rx_ring_t *ring, const can_rx_frame_t *frame) {
  if (ring == NULL || frame == NULL) {
    return false;
  }
  const uint32_t head = __atomic_load_n(&ring->head, __ATOMIC_ACQUIRE);
  const uint32_t tail = __atomic_load_n(&ring->tail, __ATOMIC_ACQUIRE);
  if ((uint32_t)(head - tail) >= CAN_RX_RING_CAPACITY) {
    // 环满：丢新帧（ISR 不动 tail——SPSC 单写者约定），计数可见（ARD §21.3）。
    __atomic_fetch_add(&ring->overflow_count, 1U, __ATOMIC_RELAXED);
    __atomic_fetch_add(&ring->rx_count, 1U, __ATOMIC_RELAXED);
    return false;
  }
  ring->slots[head % CAN_RX_RING_CAPACITY] = *frame;
  __atomic_fetch_add(&ring->rx_count, 1U, __ATOMIC_RELAXED);
  __atomic_store_n(&ring->head, head + 1U, __ATOMIC_RELEASE);
  return true;
}

uint32_t can_rx_ring_pop(can_rx_ring_t *ring, can_rx_frame_t *out,
    uint32_t max_count) {
  if (ring == NULL || out == NULL || max_count == 0U) {
    return 0U;
  }
  uint32_t tail = __atomic_load_n(&ring->tail, __ATOMIC_RELAXED);
  const uint32_t head = __atomic_load_n(&ring->head, __ATOMIC_ACQUIRE);
  const uint32_t avail = (uint32_t)(head - tail);
  const uint32_t count = avail < max_count ? avail : max_count;
  for (uint32_t popped = 0U; popped < count; ++popped) {
    out[popped] = ring->slots[(tail + popped) % CAN_RX_RING_CAPACITY];
  }
  if (count > 0U) {
    __atomic_store_n(&ring->tail, tail + count, __ATOMIC_RELEASE);
  }
  return count;
}

uint32_t can_rx_ring_pending(const can_rx_ring_t *ring) {
  if (ring == NULL) {
    return 0U;
  }
  const uint32_t head = __atomic_load_n(&ring->head, __ATOMIC_ACQUIRE);
  const uint32_t tail = __atomic_load_n(&ring->tail, __ATOMIC_ACQUIRE);
  return (uint32_t)(head - tail);
}

uint32_t can_rx_ring_overflow_count(const can_rx_ring_t *ring) {
  if (ring == NULL) {
    return 0U;
  }
  return __atomic_load_n(&ring->overflow_count, __ATOMIC_RELAXED);
}

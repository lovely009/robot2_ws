#ifndef MCP2518FD_H
#define MCP2518FD_H

#include "can_rx_ring.h"
#include "can_tx_scheduler.h"

#ifdef __cplusplus
extern "C" {
#endif

// 上电通过内部回环验证 SPI、消息 RAM、FIFO 与 INT，再切换到正常模式。
// 所有 SPI 操作均由 motor_rt 执行。某一路离线不会中断主控启动。
enum { MCP2518FD_TX_SLOTS = 8U };

typedef struct {
  uint32_t stage;
  uint32_t trec;
  uint32_t spi_errors;
  uint32_t crc_errors;
  uint32_t reinit_attempts;
  uint32_t power_cycles;
  uint32_t tx_stalls;
  uint32_t tx_flushes;
} mcp2518fd_diag_t;

bool mcp2518fd_init(void);
bool mcp2518fd_ready(void);
bool mcp2518fd_transmit(const can_tx_frame_t *frame, uint8_t dlc);
void mcp2518fd_drain(can_rx_ring_t *ring, uint32_t now_ms);
void mcp2518fd_drain_budget(can_rx_ring_t *ring, uint32_t now_ms,
    uint32_t rx_byte_budget, uint32_t tick_byte_budget);
uint32_t mcp2518fd_rx_overflows(void);
uint32_t mcp2518fd_bus_off_count(void);
uint32_t mcp2518fd_tx_flush_count(void);
void mcp2518fd_copy_diag(mcp2518fd_diag_t *out);

#ifdef __cplusplus
}
#endif

#endif

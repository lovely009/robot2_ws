// DM-MC-Board02 扩展板 H1，SPI3 由 motor_rt 任务独占。
#ifndef CAN4_SPI_H
#define CAN4_SPI_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
  CAN4_SPI_MAX_BYTES = 77,
  CAN4_SPI_DMA_MIN_BYTES = 32,
  // 外部电源 VCC_IN（12~24V）滞回门槛；USB 仅供电时 VCC_IN=0V，避免使能扩展 5V 轨。
  CAN4_EXT_POWER_ON_MV = 8000,
  CAN4_EXT_POWER_OFF_MV = 6500
};

bool can4_spi_init(void);
void can4_spi_power_set(bool on);
// 采样外部电源 VCC_IN（PC4 / ADC1_CH4，100k/10k 分压），写入估测毫伏；ADC 异常返回 false。
bool can4_ext_power_mv(uint32_t *out_mv);
// 只有控制门禁之前的 RX 消息 RAM 读取可挂起任务。TX 提交期间保留调用方优先级。
bool can4_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t length, bool may_block);
// 由独占 SPI3 的 motor_rt 实现。一次可挂起的 DMA 事务对应一次通知；timeout_ms=0 仅排空残留通知。
bool can4_spi_wait_dma(uint32_t timeout_ms);
void can4_spi_wake_from_isr(void);
bool can4_irq_asserted(void);
// 默认弱实现走 HAL_Delay，RTOS 环境下由 motor_rt_task.cpp 覆盖为 vTaskDelay。
void can4_init_delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif
#endif

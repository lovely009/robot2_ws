#include "neck_servo_bus.h"

#include <string.h>

#include "board_irq.h"
#include "stm32h7xx_hal.h"

#define NECK_BUS_TX_TIMEOUT_MS 5U
#define NECK_BUS_QUERY_TIMEOUT_MS 10U
#define NECK_BUS_WRITE_GUARD_MS 2U
#define NECK_BUS_RX_RING_SIZE 128U
#define NECK_BUS_UART_IRQ_PRIO (BOARD_ISR_SYSCALL_THRESHOLD + 1U)

#define UART7_DMA_ERRORS (DMA_LISR_TEIF2 | DMA_LISR_DMEIF2)
#define UART7_DMA_CLEAR (DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | \
                         DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2)

_Static_assert(NECK_BUS_UART_IRQ_PRIO > BOARD_ISR_SYSCALL_THRESHOLD,
    "UART7 IRQ priority must stay below FDCAN/syscall threshold");
_Static_assert((NECK_BUS_RX_RING_SIZE & (NECK_BUS_RX_RING_SIZE - 1U)) == 0U,
    "NECK_BUS_RX_RING_SIZE must be a power of two");
_Static_assert(NECK_BUS_RX_RING_SIZE > NECK_SERVO_STATUS_MAX_BYTES,
    "NECK_BUS_RX_RING_SIZE must exceed longest status packet");

// DMA1 无法访问 DTCM：UART7 TX 暂存区固定位于非缓存 D2 SRAM（MPU Region 6）。
static uint8_t g_uart7_dma_tx[NECK_SERVO_FRAME_MAX_BYTES]
    __attribute__((section(".dma_noinit"), aligned(32)));

enum {
  NECK_TX_IDLE = 0U,
  NECK_TX_DMA_BUSY = 1U,
  NECK_TX_WAIT_TC = 2U,
  NECK_TX_DONE = 3U,
  NECK_TX_ERROR = 4U
};

static UART_HandleTypeDef g_huart7;
static uint8_t g_rx_ring[NECK_BUS_RX_RING_SIZE];
static volatile uint16_t g_rx_head = 0U;
static volatile uint16_t g_rx_tail = 0U;
static volatile uint8_t g_tx_state = NECK_TX_IDLE;
static bool g_tx_stream_faulted = false;
static volatile neck_bus_stats_t g_bus_stats;
static neck_servo_bus_sleep_fn g_sleep_1ms_fn = NULL;
static bool g_uart7_msp_done = false;
static bool g_uart7_ready = false;

__attribute__((weak)) bool neck_servo_bus_wait_event(uint32_t timeout_ms) {
  if (timeout_ms > 0U && g_sleep_1ms_fn != NULL) {
    g_sleep_1ms_fn();
  }
  return false;
}

__attribute__((weak)) void neck_servo_bus_wake_from_isr(void) {
}

static bool stop_tx_dma_stream(void) {
  CLEAR_BIT(DMA1_Stream2->CR, DMA_SxCR_EN);
  const uint32_t start = HAL_GetTick();
  while ((DMA1_Stream2->CR & DMA_SxCR_EN) != 0U) {
    if ((uint32_t)(HAL_GetTick() - start) >= 2U) {
      return false;
    }
  }
  return true;
}

static void uart7_msp_init(void) {
  if (g_uart7_msp_done) {
    return;
  }
  g_uart7_msp_done = true;

  RCC_PeriphCLKInitTypeDef periph = {0};
  periph.PeriphClockSelection = RCC_PERIPHCLK_UART7;
  periph.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
  (void)HAL_RCCEx_PeriphCLKConfig(&periph);

  __HAL_RCC_UART7_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  // PE7 = UART7_RX（上拉防外部转接板空闲浮空噪声），PE8 = UART7_TX（AF7）
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF7_UART7;
  HAL_GPIO_Init(GPIOE, &gpio);

  gpio.Pin = GPIO_PIN_8;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &gpio);
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart) {
  if (huart != NULL && huart->Instance == UART7) {
    uart7_msp_init();
  }
}

static void uart7_irq_lock(void) {
  NVIC_DisableIRQ(UART7_IRQn);
  __DSB();
  __ISB();
}

static void uart7_irq_unlock(void) {
  __DMB();
  NVIC_EnableIRQ(UART7_IRQn);
}

static void flush_rx(void) {
  uart7_irq_lock();
  g_rx_tail = g_rx_head;
  __HAL_UART_SEND_REQ(&g_huart7, UART_RXDATA_FLUSH_REQUEST);
  WRITE_REG(UART7->ICR,
            USART_ICR_IDLECF | USART_ICR_ORECF | USART_ICR_NECF |
            USART_ICR_FECF | USART_ICR_PECF);
  NVIC_ClearPendingIRQ(UART7_IRQn);
  uart7_irq_unlock();
}

static bool pop_rx(uint8_t *byte) {
  const uint16_t tail = g_rx_tail;
  if (tail == g_rx_head) {
    return false;
  }
  *byte = g_rx_ring[tail];
  __DMB();
  g_rx_tail = (uint16_t)((tail + 1U) & (NECK_BUS_RX_RING_SIZE - 1U));
  return true;
}

static void neck_servo_bus_uart_irq(void) {
  USART_TypeDef *instance = UART7;
  const uint32_t status = READ_REG(instance->ISR);
  const uint32_t cr1 = READ_REG(instance->CR1);
  const uint32_t errors =
      status & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE);
  const bool had_idle = (status & USART_ISR_IDLE) != 0U;
  uint32_t received = 0U;
  bool should_wake = false;

  // 两级完成链第二级：仅在 DMA1_Stream2 TCIF2（NDTR=0）打开 TCIE 后，
  // 由 UART7 TC 确认最后一位停止位已移出线缆，避免前缀排空误判整帧完成。
  if ((cr1 & USART_CR1_TCIE) != 0U && (status & USART_ISR_TC) != 0U) {
    CLEAR_BIT(instance->CR1, USART_CR1_TCIE);
    WRITE_REG(instance->ICR, USART_ICR_TCCF);
    if (g_tx_state == NECK_TX_WAIT_TC) {
      g_tx_state = NECK_TX_DONE;
      should_wake = true;
    }
  }

  // 先清除本次捕获的 IDLE 标志再排空 RX FIFO，避免排空期间被高优先级 IRQ 抢占后
  // 新到达的短尾包 IDLE 被滞后清除吞掉。
  if (had_idle) {
    WRITE_REG(instance->ICR, USART_ICR_IDLECF);
    should_wake = true;
  }

  while ((READ_REG(instance->ISR) & USART_ISR_RXNE_RXFNE) != 0U) {
    const uint8_t byte = (uint8_t)READ_REG(instance->RDR);
    const uint16_t head = g_rx_head;
    const uint16_t next =
        (uint16_t)((head + 1U) & (NECK_BUS_RX_RING_SIZE - 1U));
    if (next == g_rx_tail) {
      ++g_bus_stats.rx_overflow_count;
    } else {
      g_rx_ring[head] = byte;
      __DMB();
      g_rx_head = next;
    }
    ++received;
  }

  if (errors != 0U) {
    WRITE_REG(instance->ICR,
              USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF);
    ++g_bus_stats.uart_error_count;
    g_bus_stats.last_uart_error = errors;
  }
  if (received > 0U) {
    ++g_bus_stats.rx_irq_count;
    g_bus_stats.rx_byte_count += received;
    should_wake = true;
  } else if (had_idle) {
    ++g_bus_stats.rx_irq_count;
  }
  if (should_wake) {
    __DSB();
    neck_servo_bus_wake_from_isr();
  }
}

// 独占接管 UART7 中断（不再尾调 HAL_UART_IRQHandler，规避原工程双调与 EIE 误关缺陷）。
void UART7_IRQHandler(void) {
  neck_servo_bus_uart_irq();
}

// 两级完成链第一级（DMA1 Stream2）：优先判错误，再判 TCIF2（NDTR=0）。
// 全部字节搬入 UART TX FIFO 后关闭 DMAT 并打开 UART7 TCIE（不清除已置位的 TC）。
void DMA1_Stream2_IRQHandler(void) {
  const uint32_t lisr = DMA1->LISR;
  DMA1->LIFCR = UART7_DMA_CLEAR;
  if ((lisr & UART7_DMA_ERRORS) != 0U) {
    CLEAR_BIT(UART7->CR1, USART_CR1_TCIE);
    CLEAR_BIT(UART7->CR3, USART_CR3_DMAT);
    CLEAR_BIT(DMA1_Stream2->CR, DMA_SxCR_EN);
    if (g_tx_state == NECK_TX_DMA_BUSY || g_tx_state == NECK_TX_WAIT_TC) {
      g_tx_state = NECK_TX_ERROR;
      __DSB();
      neck_servo_bus_wake_from_isr();
    }
    return;
  }
  if ((lisr & DMA_LISR_TCIF2) != 0U && g_tx_state == NECK_TX_DMA_BUSY) {
    CLEAR_BIT(UART7->CR3, USART_CR3_DMAT);
    if (DMA1_Stream2->NDTR == 0U) {
      g_tx_state = NECK_TX_WAIT_TC;
      __DSB();
      SET_BIT(UART7->CR1, USART_CR1_TCIE);
    } else {
      g_tx_state = NECK_TX_ERROR;
      __DSB();
      neck_servo_bus_wake_from_isr();
    }
  }
}

static bool transmit_dma(const uint8_t *data, uint16_t length) {
  if (g_tx_stream_faulted || data == NULL || length == 0U ||
      length > NECK_SERVO_FRAME_MAX_BYTES) {
    return false;
  }
  if ((DMA1_Stream2->CR & DMA_SxCR_EN) != 0U) {
    if (!stop_tx_dma_stream()) {
      g_tx_stream_faulted = true;
      return false;
    }
  }

  memcpy(g_uart7_dma_tx, data, length);
  __DMB();
  (void)neck_servo_bus_wait_event(0U); // 武装前排空残留通知

  DMA1->LIFCR = UART7_DMA_CLEAR;
  DMA1_Stream2->NDTR = length;

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  g_tx_state = NECK_TX_DMA_BUSY;
  CLEAR_BIT(UART7->CR1, USART_CR1_TCIE);
  WRITE_REG(UART7->ICR, USART_ICR_TCCF);
  // ES0491 §2.5.1：STM32H723 UART DMA 必须置位 DMA_SxCR_TRBUFF（bit 20），
  // 防止与同控制器上 CAN4 SPI3 DMA 并发时发生 DMA 流锁死。
  DMA1_Stream2->CR = DMA_SxCR_TRBUFF | DMA_SxCR_MINC | DMA_SxCR_DIR_0 |
                     DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE |
                     DMA_SxCR_EN;
  SET_BIT(UART7->CR3, USART_CR3_DMAT);
  __set_PRIMASK(primask);

  const uint32_t start = HAL_GetTick();
  while (g_tx_state == NECK_TX_DMA_BUSY || g_tx_state == NECK_TX_WAIT_TC) {
    const uint32_t elapsed = (uint32_t)(HAL_GetTick() - start);
    if (elapsed >= NECK_BUS_TX_TIMEOUT_MS) {
      break;
    }
    (void)neck_servo_bus_wait_event(NECK_BUS_TX_TIMEOUT_MS - elapsed);
  }

  const uint32_t cleanup_primask = __get_PRIMASK();
  __disable_irq();
  CLEAR_BIT(UART7->CR1, USART_CR1_TCIE);
  CLEAR_BIT(UART7->CR3, USART_CR3_DMAT);
  const bool ok = (g_tx_state == NECK_TX_DONE);
  g_tx_state = NECK_TX_IDLE;
  __set_PRIMASK(cleanup_primask);

  if (!stop_tx_dma_stream()) {
    // 停流失败进入故障态：禁止后续帧复用 g_uart7_dma_tx 缓冲，直至重新初始化。
    g_tx_stream_faulted = true;
    return false;
  }
  DMA1->LIFCR = UART7_DMA_CLEAR;

  if (!ok) {
    // 异常中止时排空 TX FIFO 并等待正在移出的最后字节发送完毕，防止污染下一帧。
    __HAL_UART_SEND_REQ(&g_huart7, UART_TXDATA_FLUSH_REQUEST);
    const uint32_t drain_start = HAL_GetTick();
    while ((READ_REG(UART7->ISR) & USART_ISR_TC) == 0U) {
      if ((uint32_t)(HAL_GetTick() - drain_start) >= 2U) {
        break;
      }
    }
    WRITE_REG(UART7->ICR, USART_ICR_TCCF);
    return false;
  }

  WRITE_REG(UART7->ICR, USART_ICR_TCCF);
  return true;
}

static bool receive_status(
    uint8_t expected_id, uint8_t expected_data_length,
    neck_servo_status_packet_t *out_status,
    neck_servo_protocol_result_t *out_proto_result, uint32_t timeout_ms) {
  neck_servo_rx_parser_t parser;
  neck_servo_rx_parser_init(&parser, expected_id, expected_data_length);
  const uint32_t start = HAL_GetTick();
  uint8_t byte = 0U;

  for (;;) {
    while (pop_rx(&byte)) {
      if (neck_servo_rx_parser_feed(&parser, byte, out_status, out_proto_result)) {
        return true;
      }
    }
    const uint32_t elapsed = (uint32_t)(HAL_GetTick() - start);
    if (elapsed >= timeout_ms) {
      break;
    }
    // 阻塞等待 RXFT/IDLE 中断即时唤醒（微秒级响应，取代原先 1ms 轮询休眠）。
    (void)neck_servo_bus_wait_event(timeout_ms - elapsed);
  }
  return false;
}

bool neck_servo_bus_init(neck_servo_bus_sleep_fn sleep_1ms_fn) {
  g_sleep_1ms_fn = sleep_1ms_fn;
  HAL_NVIC_DisableIRQ(UART7_IRQn);
  uart7_msp_init();

  memset(&g_huart7, 0, sizeof(g_huart7));
  g_huart7.Instance = UART7;
  g_huart7.Init.BaudRate = 1000000U;
  g_huart7.Init.WordLength = UART_WORDLENGTH_8B;
  g_huart7.Init.StopBits = UART_STOPBITS_1;
  g_huart7.Init.Parity = UART_PARITY_NONE;
  g_huart7.Init.Mode = UART_MODE_TX_RX;
  g_huart7.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  g_huart7.Init.OverSampling = UART_OVERSAMPLING_16;
  g_huart7.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  g_huart7.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  g_huart7.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&g_huart7) != HAL_OK ||
      HAL_UARTEx_SetTxFifoThreshold(&g_huart7, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK ||
      HAL_UARTEx_SetRxFifoThreshold(&g_huart7, UART_RXFIFO_THRESHOLD_1_2) != HAL_OK ||
      HAL_UARTEx_EnableFifoMode(&g_huart7) != HAL_OK) {
    g_uart7_ready = false;
    return false;
  }

  g_rx_head = 0U;
  g_rx_tail = 0U;
  g_tx_state = NECK_TX_IDLE;
  g_tx_stream_faulted = false;
  memset((void *)&g_bus_stats, 0, sizeof(g_bus_stats));
  CLEAR_BIT(UART7->CR1, USART_CR1_TCIE);
  CLEAR_BIT(UART7->CR3, USART_CR3_DMAT);
  if (!stop_tx_dma_stream()) {
    g_uart7_ready = false;
    return false;
  }
  DMA1->LIFCR = UART7_DMA_CLEAR;
  // DMA1 Stream2 对应 DMAMUX1 Channel2：字节宽、源地址自增、普通单次发送模式。
  DMAMUX1_Channel2->CCR = DMA_REQUEST_UART7_TX;
  DMA1_Stream2->PAR = (uintptr_t)&UART7->TDR;
  DMA1_Stream2->M0AR = (uintptr_t)g_uart7_dma_tx;
  DMA1_Stream2->FCR = 0U;

  __HAL_UART_SEND_REQ(&g_huart7, UART_RXDATA_FLUSH_REQUEST);
  WRITE_REG(UART7->ICR,
            USART_ICR_IDLECF | USART_ICR_TCCF | USART_ICR_ORECF |
            USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF);
  NVIC_ClearPendingIRQ(UART7_IRQn);
  NVIC_ClearPendingIRQ(DMA1_Stream2_IRQn);
  SET_BIT(UART7->CR3, USART_CR3_RXFTIE | USART_CR3_EIE);
  SET_BIT(UART7->CR1, USART_CR1_IDLEIE);

  HAL_NVIC_SetPriority(UART7_IRQn, NECK_BUS_UART_IRQ_PRIO, 0U);
  HAL_NVIC_EnableIRQ(UART7_IRQn);
  g_uart7_ready = true;
  return true;
}

void neck_servo_bus_get_stats(neck_bus_stats_t *stats) {
  if (stats == NULL) {
    return;
  }
  uart7_irq_lock();
  *stats = g_bus_stats;
  uart7_irq_unlock();
}

void neck_servo_bus_reset_stats(void) {
  uart7_irq_lock();
  memset((void *)&g_bus_stats, 0, sizeof(g_bus_stats));
  uart7_irq_unlock();
}

static neck_bus_result_t bus_transfer_impl(
    void *ctx, const neck_servo_frame_t *frame, bool require_reply,
    neck_servo_status_packet_t *status,
    neck_servo_protocol_result_t *proto_result) {
  (void)ctx;
  if (!g_uart7_ready || frame == NULL || frame->length == 0U) {
    return NECK_BUS_TX_ERROR;
  }
  flush_rx();
  if (!transmit_dma(frame->data, frame->length)) {
    return NECK_BUS_TX_ERROR;
  }
  if (frame->expects_reply == 0U || !require_reply) {
    if (frame->expects_reply != 0U) {
      neck_servo_status_packet_t sink;
      neck_servo_protocol_result_t sink_proto = NECK_SERVO_PROTO_OK;
      (void)receive_status(
          frame->target_id, 0U, &sink, &sink_proto, NECK_BUS_WRITE_GUARD_MS);
    }
    if (proto_result != NULL) {
      *proto_result = NECK_SERVO_PROTO_OK;
    }
    return NECK_BUS_OK;
  }

  neck_servo_status_packet_t sink;
  neck_servo_status_packet_t *out = (status != NULL) ? status : &sink;
  neck_servo_protocol_result_t parsed = NECK_SERVO_PROTO_OK;
  if (!receive_status(frame->target_id, frame->reply_data_length, out, &parsed,
                      NECK_BUS_QUERY_TIMEOUT_MS)) {
    return NECK_BUS_TIMEOUT;
  }
  if (proto_result != NULL) {
    *proto_result = parsed;
  }
  return (parsed == NECK_SERVO_PROTO_OK ||
          parsed == NECK_SERVO_PROTO_ERROR_DEVICE)
             ? NECK_BUS_OK
             : NECK_BUS_BAD_REPLY;
}

static uint32_t bus_now_ms_impl(void *ctx) {
  (void)ctx;
  return HAL_GetTick();
}

static void bus_delay_ms_impl(void *ctx, uint32_t ms) {
  (void)ctx;
  if (ms == 0U) {
    return;
  }
  if (g_sleep_1ms_fn != NULL) {
    for (uint32_t i = 0U; i < ms; ++i) {
      g_sleep_1ms_fn();
    }
  } else {
    HAL_Delay(ms);
  }
}

static void bus_get_stats_impl(void *ctx, neck_bus_stats_t *stats) {
  (void)ctx;
  neck_servo_bus_get_stats(stats);
}

static const neck_servo_bus_ops_t g_neck_bus_ops = {
    NULL,
    bus_transfer_impl,
    bus_now_ms_impl,
    bus_delay_ms_impl,
    bus_get_stats_impl,
    NULL,
};

const neck_servo_bus_ops_t *neck_servo_bus_ops(void) {
  return &g_neck_bus_ops;
}

#include "can4_spi.h"
#include "stm32h7xx_hal.h"
#include "clock.h"
#include <string.h>

static SPI_HandleTypeDef spi3;
static ADC_HandleTypeDef adc1_vbat;
static bool spi3_initialized = false;
static bool adc1_vbat_ready = false;
static uint32_t g_cached_ext_power_mv = 0U;
static uint8_t g_cached_ext_power_valid = 0U;
enum { TRANSFER_TIMEOUT_US = 400 };

// DMA1 不能访问 DTCM，调用方的栈也可能在可缓存内存。D2 暂存区由 MPU 设为非缓存。
static uint8_t dma_tx[CAN4_SPI_MAX_BYTES] __attribute__((section(".dma_noinit"), aligned(32)));
static uint8_t dma_rx[CAN4_SPI_MAX_BYTES] __attribute__((section(".dma_noinit"), aligned(32)));
static volatile enum { IDLE, WAIT_TASK, WAIT_EVENT, WAIT_DMA_TAIL, COMPLETE, FAILED } dma_state;
static volatile struct can4_dma_diagnostics {
  uint32_t reads, writes, timeouts, max_eot_us;
} g_can4_dma_diag __attribute__((section(".dtcm_noinit")));

static void ensure_dma_diag_initialized(void) {
  static bool g_dma_diag_initialized = false;
  if (!g_dma_diag_initialized) {
    g_can4_dma_diag = (struct can4_dma_diagnostics){0};
    g_dma_diag_initialized = true;
  }
}

static void cs_delay_ns(uint32_t ns) {
  // 480 MHz SYSCLK 下 1 ns ≈ 0.48 周期；向上取整保障 MCP2518FD t_CSS/t_CSH>=25ns、t_CSHI>=50ns。
  const uint32_t cycles = (ns * 480U + 999U) / 1000U;
  __DSB();
  if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U) {
    const uint32_t start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
      __NOP();
    }
    return;
  }
  for (uint32_t i = 0U; i < cycles; ++i) {
    __NOP();
  }
}

static bool stop_streams(void);

#define SPI_ERRORS (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_UDR | SPI_SR_TIFRE)
#define SPI_CLEAR (SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC | SPI_IFCR_MODFC | SPI_IFCR_UDRC | SPI_IFCR_TIFREC)
#define DMA_ERRORS (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0 | DMA_LISR_TEIF1 | DMA_LISR_DMEIF1)
#define DMA_DONE (DMA_LISR_TCIF0 | DMA_LISR_TCIF1)
#define DMA_CLEAR (DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0 | \
                   DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1)

bool can4_spi_init(void) {
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_SPI3_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
  GPIO_InitTypeDef pin = {0};
  pin.Pin = GPIO_PIN_9; // H1.1 nCS
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  // 经过 H1 排针至外部模块：H723 MEDIUM 压摆率额定 45 MHz，15 MHz 下边沿干净且抑制振铃与串扰。
  pin.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOB, &pin);

  pin.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12; // SCK, MISO, MOSI
  pin.Mode = GPIO_MODE_AF_PP;
  pin.Alternate = GPIO_AF6_SPI3;
  HAL_GPIO_Init(GPIOC, &pin);

  pin.Pin = GPIO_PIN_14; // H1.9 INT，低有效，在任务内按电平读取
  pin.Mode = GPIO_MODE_INPUT;
  pin.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOE, &pin);

  spi3.Instance = SPI3;
  spi3.Init.Mode = SPI_MODE_MASTER;
  spi3.Init.Direction = SPI_DIRECTION_2LINES;
  spi3.Init.DataSize = SPI_DATASIZE_8BIT;
  spi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  spi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  spi3.Init.NSS = SPI_NSS_SOFT;
  // PLL1Q 240 MHz / 16 = 15 MHz（半周期 33.3 ns > MCP2518FD t_DO=25 ns，低于 40 MHz 晶振勘误上限 17 MHz）。
  spi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  spi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  spi3.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  spi3.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
  CLEAR_BIT(SPI3->CR1, SPI_CR1_SPE);
  CLEAR_BIT(SPI3->CFG1, SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN);
  if (!stop_streams()) return false;
  dma_state = IDLE;
  if (HAL_SPI_Init(&spi3) != HAL_OK) return false;
  ensure_dma_diag_initialized();

  // Stream0/1 对应 DMAMUX1 通道 0/1，字节宽、地址自增、普通模式。
  DMAMUX1_Channel0->CCR = DMA_REQUEST_SPI3_RX;
  DMAMUX1_Channel1->CCR = DMA_REQUEST_SPI3_TX;
  DMA1_Stream0->PAR = (uintptr_t)&SPI3->RXDR;
  DMA1_Stream1->PAR = (uintptr_t)&SPI3->TXDR;
  DMA1_Stream0->M0AR = (uintptr_t)dma_rx;
  DMA1_Stream1->M0AR = (uintptr_t)dma_tx;
  DMA1_Stream0->FCR = DMA1_Stream1->FCR = 0U; // direct mode

  __HAL_RCC_TIM23_CLK_ENABLE();
  // 板级时钟校验 HCLK=240 MHz、APB1=/2，所以 TIM23 内核时钟等于 HCLK。
  TIM23->PSC = HAL_RCC_GetHCLKFreq() / 1000000U - 1U;
  TIM23->ARR = TRANSFER_TIMEOUT_US - 1U;
  TIM23->EGR = TIM_EGR_UG;
  TIM23->SR = 0U;
  spi3_initialized = true;
  return true;
}

static bool transfer_polled(const uint8_t *tx, uint8_t *rx, uint16_t length) {
  // 短事务轮询：H723 SPI3 拥有 16 字节硬件 FIFO，在途字节严格 <16 从根源杜绝 RX OVR；
  // 每次有收发进展即刷新截止起点，防止 500Hz 下高优先级 FDCAN/USB ISR 抢占造成伪超时。
  uint32_t progress_us = getCurrentMicros();
  uint16_t sent = 0, received = 0;
  MODIFY_REG(SPI3->CR2, SPI_CR2_TSIZE, length);
  SPI3->IFCR = SPI_CLEAR;
  GPIOB->BSRR = (uint32_t)GPIO_PIN_9 << 16U;
  cs_delay_ns(40U); // t_CSS >= 25 ns
  SET_BIT(SPI3->CR1, SPI_CR1_SPE);
  SET_BIT(SPI3->CR1, SPI_CR1_CSTART);
  bool complete = false;
  for (;;) {
    if (SPI3->SR & SPI_ERRORS) break;
    bool progressed = false;
    while ((SPI3->SR & SPI_SR_RXP) != 0U && received < length) {
      rx[received++] = *(volatile uint8_t *)&SPI3->RXDR;
      progressed = true;
    }
    while ((SPI3->SR & SPI_SR_TXP) != 0U && sent < length &&
           (uint16_t)(sent - received) < 15U) {
      *(volatile uint8_t *)&SPI3->TXDR = tx[sent++];
      progressed = true;
    }
    if (received == length && (SPI3->SR & SPI_SR_EOT) != 0U) {
      complete = true;
      break;
    }
    const uint32_t now_us = getCurrentMicros();
    if (progressed) {
      progress_us = now_us;
      continue;
    }
    if ((uint32_t)(now_us - progress_us) >= TRANSFER_TIMEOUT_US) {
      while ((SPI3->SR & SPI_SR_RXP) != 0U && received < length) {
        rx[received++] = *(volatile uint8_t *)&SPI3->RXDR;
      }
      if ((SPI3->SR & SPI_ERRORS) == 0U && received == length &&
          (SPI3->SR & SPI_SR_EOT) != 0U) {
        complete = true;
      }
      break;
    }
  }
  cs_delay_ns(40U); // t_CSH >= 25 ns
  GPIOB->BSRR = GPIO_PIN_9;
  CLEAR_BIT(SPI3->CR1, SPI_CR1_SPE);
  SPI3->IFCR = SPI_CLEAR;
  cs_delay_ns(80U); // t_CSHI >= 50 ns，确保背靠背事务间芯片完成 SPI 状态机复位
  return complete;
}

// SPI3 EOT 与 TIM23 同一抢占优先级。先关两个事件源再唤醒，早到的通知也可被任务取走。
static void finish_dma_from_isr(void) {
  bool wake_task = dma_state == WAIT_TASK;
  if (!wake_task && dma_state != WAIT_EVENT) {
    // 伪中断防护：状态不匹配时必须清外设中断使能与挂起位，避免无限重入形成中断风暴。
    SPI3->IER = 0U;
    SPI3->IFCR = SPI_CLEAR;
    TIM23->DIER = 0U;
    TIM23->SR = 0U;
    TIM23->CR1 = TIM_CR1_OPM;
    NVIC_ClearPendingIRQ(SPI3_IRQn);
    NVIC_ClearPendingIRQ(TIM23_IRQn);
    return;
  }
  uint32_t status = SPI3->SR;
  uint32_t flags = DMA1->LISR;
  uint32_t elapsed = TIM23->CNT;
  // 若无错 EOT 与双路 DMA TC 均已完成，即使优先级 6 的 IRQ 晚于 TIM23 UIF 响应，传输本身仍成功。
  bool expired = (TIM23->SR & TIM_SR_UIF) != 0U;
  bool clean_eot = (status & (SPI_SR_EOT | SPI_ERRORS)) == SPI_SR_EOT &&
                   !(flags & DMA_ERRORS);
  bool dma_done = (flags & DMA_DONE) == DMA_DONE;
  bool valid_eot = clean_eot && (dma_done || !expired);
  bool wait_tail = valid_eot && !dma_done;
  SPI3->IER = 0U;
  TIM23->DIER = 0U;
  if (!wait_tail) {
    TIM23->CR1 = TIM_CR1_OPM;
    TIM23->SR = 0U;
  }
  if (!valid_eot) {
    if (expired) ++g_can4_dma_diag.timeouts;
    CLEAR_BIT(SPI3->CR1, SPI_CR1_SPE);
  } else if (!expired && elapsed > g_can4_dma_diag.max_eot_us) {
    g_can4_dma_diag.max_eot_us = elapsed;
  }
  if (valid_eot) {
    cs_delay_ns(40U); // t_CSH >= 25 ns
  }
  GPIOB->BSRR = GPIO_PIN_9; // EOT 或超时，均及时释放 nCS
  // H723 的 EOT 请求保持到 IFCR 确认。只关 IER 会反复进 SPI3 IRQ，任务无法收尾。
  SPI3->IFCR = SPI_CLEAR;
  if (!valid_eot) dma_state = FAILED;
  else dma_state = wait_tail ? WAIT_DMA_TAIL : COMPLETE;
  __DSB();
  if (wake_task) can4_spi_wake_from_isr();
}

void SPI3_IRQHandler(void) {
  if (SPI3->SR & SPI3->IER) finish_dma_from_isr();
}

void TIM23_IRQHandler(void) {
  if ((TIM23->DIER & TIM_DIER_UIE) && (TIM23->SR & TIM_SR_UIF)) finish_dma_from_isr();
}

static bool stop_streams(void) {
  CLEAR_BIT(DMA1_Stream0->CR, DMA_SxCR_EN);
  CLEAR_BIT(DMA1_Stream1->CR, DMA_SxCR_EN);
  const uint32_t start = getCurrentMicros();
  while ((DMA1_Stream0->CR | DMA1_Stream1->CR) & DMA_SxCR_EN) {
    if ((uint32_t)(getCurrentMicros() - start) >= 8U) return false;
  }
  return true;
}

static bool transfer_dma(const uint8_t *tx, uint8_t *rx, uint16_t length, bool may_block) {
  // 上次故障后仍未停流时，不能复用 .dma_noinit 缓冲或重写 NDTR。
  if ((DMA1_Stream0->CR | DMA1_Stream1->CR) & DMA_SxCR_EN) return false;
  memcpy(dma_tx, tx, length);
  __DMB();
  DMA1->LIFCR = DMA_CLEAR;
  DMA1_Stream0->NDTR = DMA1_Stream1->NDTR = length;
  DMA1_Stream0->CR = DMA_SxCR_MINC | DMA_SxCR_PL_0 | DMA_SxCR_EN;
  DMA1_Stream1->CR = DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_EN;

  MODIFY_REG(SPI3->CR2, SPI_CR2_TSIZE, length);
  SET_BIT(SPI3->CFG1, SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN);
  if (may_block) {
    (void)can4_spi_wait_dma(0U); // 武装前排空残留通知
  }
  SPI3->IFCR = SPI_CLEAR;
  TIM23->CNT = 0U;
  TIM23->SR = 0U;
  __DSB();
  NVIC_ClearPendingIRQ(SPI3_IRQn);
  NVIC_ClearPendingIRQ(TIM23_IRQn);
  dma_state = may_block ? WAIT_TASK : WAIT_EVENT;
  SPI3->IER = SPI_IER_EOTIE | SPI_IER_OVRIE | SPI_IER_MODFIE | SPI_IER_UDRIE | SPI_IER_TIFREIE;
  TIM23->DIER = TIM_DIER_UIE;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  GPIOB->BSRR = (uint32_t)GPIO_PIN_9 << 16U;
  cs_delay_ns(40U); // t_CSS >= 25 ns
  SET_BIT(SPI3->CR1, SPI_CR1_SPE);
  TIM23->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
  SET_BIT(SPI3->CR1, SPI_CR1_CSTART);
  __set_PRIMASK(primask);

  if (may_block) {
    // 以微秒时钟而非 1ms SysTick 差分作为兜底上限，避免跨 tick 边沿仅数微秒就误判超时中止在途 DMA。
    const uint32_t wait_start_us = getCurrentMicros();
    while (dma_state == WAIT_TASK) {
      if ((uint32_t)(getCurrentMicros() - wait_start_us) >= (TRANSFER_TIMEOUT_US + 100U)) {
        break;
      }
      (void)can4_spi_wait_dma(1U);
    }
  } else {
    // TX 从调度器出队到 UINC|TXREQ 之间不让低优先级任务插入（~40 us 短等，不进 C-Sleep）。
    const uint32_t spin_start_us = getCurrentMicros();
    while (dma_state == WAIT_EVENT) {
      if ((uint32_t)(getCurrentMicros() - spin_start_us) >= (TRANSFER_TIMEOUT_US + 100U)) {
        break;
      }
      __NOP();
    }
  }
  bool ok = dma_state == COMPLETE;
  if (!ok && dma_state == COMPLETE) {
    ok = true;
  } else if (!ok && (dma_state == WAIT_TASK || dma_state == WAIT_EVENT)) {
    const uint32_t status = SPI3->SR;
    const uint32_t flags = DMA1->LISR;
    if ((status & (SPI_SR_EOT | SPI_ERRORS)) == SPI_SR_EOT &&
        !(flags & DMA_ERRORS) && (flags & DMA_DONE) == DMA_DONE) {
      ok = true;
    } else {
      ++g_can4_dma_diag.timeouts;
    }
  }
  while (dma_state == WAIT_DMA_TAIL) {
    // EOT 按时到达但末拍 RX DMA 晚观察到 TC：先判错误与双 TC，最后才判 UIF 超时。
    uint32_t flags = DMA1->LISR;
    if (flags & DMA_ERRORS) break;
    if ((flags & DMA_DONE) == DMA_DONE) {
      ok = true;
      break;
    }
    if (TIM23->SR & TIM_SR_UIF) {
      ++g_can4_dma_diag.timeouts;
      break;
    }
  }
  primask = __get_PRIMASK();
  __disable_irq();
  SPI3->IER = 0U;
  TIM23->DIER = 0U;
  TIM23->CR1 = TIM_CR1_OPM;
  TIM23->SR = 0U;
  CLEAR_BIT(SPI3->CR1, SPI_CR1_SPE);
  CLEAR_BIT(SPI3->CFG1, SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN);
  SPI3->IFCR = SPI_CLEAR;
  NVIC_ClearPendingIRQ(SPI3_IRQn);
  NVIC_ClearPendingIRQ(TIM23_IRQn);
  GPIOB->BSRR = GPIO_PIN_9; // 无论正常完成或超时中止，强制释放 nCS
  dma_state = IDLE;
  __set_PRIMASK(primask);
  cs_delay_ns(80U); // t_CSHI >= 50 ns
  if (may_block) {
    (void)can4_spi_wait_dma(0U); // 恢复中断后排空关中断前夕迟到的通知
  }
  if (!stop_streams()) ok = false;
  __DMB();
  if (ok) {
    memcpy(rx, dma_rx, length);
    if (may_block) ++g_can4_dma_diag.reads;
    else ++g_can4_dma_diag.writes;
  }
  return ok;
}

bool can4_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t length, bool may_block) {
  if (!spi3_initialized || !tx || !rx || !length || length > CAN4_SPI_MAX_BYTES) return false;
  if (length < CAN4_SPI_DMA_MIN_BYTES) return transfer_polled(tx, rx, length);
  return transfer_dma(tx, rx, length, may_block);
}

bool can4_irq_asserted(void) {
  return HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == GPIO_PIN_RESET;
}

void can4_spi_power_set(bool on) {
  ensure_dma_diag_initialized();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  GPIO_InitTypeDef pin = {0};
  if (!on) {
    if (spi3_initialized) {
      const uint32_t primask = __get_PRIMASK();
      __disable_irq();
      TIM23->CR1 = TIM_CR1_OPM;
      TIM23->DIER = 0U;
      TIM23->SR = 0U;
      SPI3->IER = 0U;
      CLEAR_BIT(SPI3->CR1, SPI_CR1_SPE);
      CLEAR_BIT(SPI3->CFG1, SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN);
      SPI3->IFCR = SPI_CLEAR;
      NVIC_ClearPendingIRQ(SPI3_IRQn);
      NVIC_ClearPendingIRQ(TIM23_IRQn);
      dma_state = IDLE;
      spi3_initialized = false;
      __set_PRIMASK(primask);
      (void)stop_streams();
    }

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_RESET);
    pin.Pin = GPIO_PIN_15;
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &pin);

    // 断电期间拉低输出并断开上拉，防止经 H1 引脚 ESD 二极管反向寄生供电导致芯片无法彻底复位。
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10 | GPIO_PIN_12, GPIO_PIN_RESET);
    pin.Pin = GPIO_PIN_9;
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &pin);

    pin.Pin = GPIO_PIN_10 | GPIO_PIN_12;
    HAL_GPIO_Init(GPIOC, &pin);

    pin.Pin = GPIO_PIN_11;
    pin.Mode = GPIO_MODE_INPUT;
    pin.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOC, &pin);

    pin.Pin = GPIO_PIN_14;
    pin.Mode = GPIO_MODE_INPUT;
    pin.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOE, &pin);
  } else {
    pin.Mode = GPIO_MODE_INPUT;
    pin.Pull = GPIO_NOPULL;
    pin.Pin = GPIO_PIN_9;
    HAL_GPIO_Init(GPIOB, &pin);
    pin.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12;
    HAL_GPIO_Init(GPIOC, &pin);
    pin.Pin = GPIO_PIN_14;
    HAL_GPIO_Init(GPIOE, &pin);

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);
    pin.Pin = GPIO_PIN_15;
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &pin);
  }
}

void can4_ext_power_sample_once(void) {
  static bool adc1_init_backoff = false;
  static uint32_t adc1_fail_tick_ms = 0U;
  enum { ADC1_INIT_RETRY_MS = 5000U };
  if (!adc1_vbat_ready) {
    if (adc1_init_backoff &&
        (uint32_t)(HAL_GetTick() - adc1_fail_tick_ms) < ADC1_INIT_RETRY_MS) {
      return;
    }
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_ADC12_CLK_ENABLE();

    GPIO_InitTypeDef pin = {0};
    pin.Pin = GPIO_PIN_4;  // ADC1_INP4 (VCC_IN 经 R86=100k / R87=10k 分压)
    pin.Mode = GPIO_MODE_ANALOG;
    pin.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &pin);

    adc1_vbat.Instance = ADC1;
    adc1_vbat.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    adc1_vbat.Init.Resolution = ADC_RESOLUTION_12B;
    adc1_vbat.Init.ScanConvMode = ADC_SCAN_DISABLE;
    adc1_vbat.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    adc1_vbat.Init.LowPowerAutoWait = DISABLE;
    adc1_vbat.Init.ContinuousConvMode = DISABLE;
    adc1_vbat.Init.NbrOfConversion = 1U;
    adc1_vbat.Init.DiscontinuousConvMode = DISABLE;
    adc1_vbat.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    adc1_vbat.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    adc1_vbat.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
    adc1_vbat.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    adc1_vbat.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
    adc1_vbat.Init.OversamplingMode = DISABLE;
    if (HAL_ADC_Init(&adc1_vbat) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&adc1_vbat, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK) {
      (void)HAL_ADC_DeInit(&adc1_vbat);
      adc1_init_backoff = true;
      adc1_fail_tick_ms = HAL_GetTick();
      return;
    }

    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel = ADC_CHANNEL_4;
    ch.Rank = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_64CYCLES_5;
    ch.SingleDiff = ADC_SINGLE_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    ch.Offset = 0U;
    if (HAL_ADC_ConfigChannel(&adc1_vbat, &ch) != HAL_OK) {
      (void)HAL_ADC_DeInit(&adc1_vbat);
      adc1_init_backoff = true;
      adc1_fail_tick_ms = HAL_GetTick();
      return;
    }

    adc1_vbat_ready = true;
    adc1_init_backoff = false;
  }

  if (HAL_ADC_Start(&adc1_vbat) != HAL_OK) return;
  if (HAL_ADC_PollForConversion(&adc1_vbat, 1U) != HAL_OK) {
    (void)HAL_ADC_Stop(&adc1_vbat);
    return;
  }
  const uint32_t raw = HAL_ADC_GetValue(&adc1_vbat);
  (void)HAL_ADC_Stop(&adc1_vbat);
  // VREF = 3.3 V，R86=100k / R87=10k（1:11 分压），12-bit 满量程 4095。
  const uint32_t mv = (raw * 3300U * 11U) / 4095U;
  __atomic_store_n(&g_cached_ext_power_mv, mv, __ATOMIC_RELAXED);
  __atomic_store_n(&g_cached_ext_power_valid, 1U, __ATOMIC_RELEASE);
}

bool can4_ext_power_mv(uint32_t *out_mv) {
  if (!out_mv) return false;
  if (__atomic_load_n(&g_cached_ext_power_valid, __ATOMIC_ACQUIRE) == 0U) {
    return false;
  }
  *out_mv = __atomic_load_n(&g_cached_ext_power_mv, __ATOMIC_RELAXED);
  return true;
}

__attribute__((weak)) void can4_init_delay_ms(uint32_t ms) {
  HAL_Delay(ms);
}

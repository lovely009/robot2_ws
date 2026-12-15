// FDCAN 板级收发：ISR 入 RX ring，任务经调度器提交 TX，并统计硬件错误。
// motor_rt_task 是 RX ring 唯一消费者；ISR 不解码、不建立运行时状态。

#include "fatal_error.h"
#include "can_bsp.h"
#include "mcp2518fd.h"
#include "stm32_def.h" // Error_Handler 宏（_Error_Handler(file, line)）+ HAL_GetTick

#include <string.h>

static FDCAN_HandleTypeDef *const kCanHandles[] = {
  &hfdcan1, &hfdcan2, &hfdcan3
};
enum { NATIVE_BUS_COUNT = sizeof(kCanHandles) / sizeof(kCanHandles[0]) };
_Static_assert(NATIVE_BUS_COUNT == FIRMWARE_CAN4_INDEX, "CAN4 紧随三路片内控制器");

static can_rx_ring_t g_rx_rings[CAN_RX_BUS_COUNT];
static can_tx_scheduler_t g_tx_schedulers[CAN_TX_BUS_COUNT];

can_rx_ring_t *can_bsp_rx_ring(uint8_t bus_index) {
  if (bus_index >= CAN_RX_BUS_COUNT) {
    return NULL;
  }
  return &g_rx_rings[bus_index];
}

can_tx_scheduler_t *can_bsp_tx_scheduler(uint8_t bus_index) {
  if (bus_index >= CAN_TX_BUS_COUNT) {
    return NULL;
  }
  return &g_tx_schedulers[bus_index];
}

// FD 帧仅允许 0-8/12/16/20/24/32/48/64 字节；DLC 代码即 HAL 宏值
static uint32_t fdcan_bytes_to_dlc(uint32_t len) {
  switch (len) {
  case 0: return FDCAN_DLC_BYTES_0;
  case 1: return FDCAN_DLC_BYTES_1;
  case 2: return FDCAN_DLC_BYTES_2;
  case 3: return FDCAN_DLC_BYTES_3;
  case 4: return FDCAN_DLC_BYTES_4;
  case 5: return FDCAN_DLC_BYTES_5;
  case 6: return FDCAN_DLC_BYTES_6;
  case 7: return FDCAN_DLC_BYTES_7;
  case 8: return FDCAN_DLC_BYTES_8;
  case 12: return FDCAN_DLC_BYTES_12;
  case 16: return FDCAN_DLC_BYTES_16;
  case 20: return FDCAN_DLC_BYTES_20;
  case 24: return FDCAN_DLC_BYTES_24;
  case 32: return FDCAN_DLC_BYTES_32;
  case 48: return FDCAN_DLC_BYTES_48;
  case 64: return FDCAN_DLC_BYTES_64;
  default: return 0xFFFFFFFFU;
  }
}

static uint32_t fdcan_dlc_to_bytes(uint32_t dlc) {
  switch (dlc) {
  case FDCAN_DLC_BYTES_0:
  case FDCAN_DLC_BYTES_1:
  case FDCAN_DLC_BYTES_2:
  case FDCAN_DLC_BYTES_3:
  case FDCAN_DLC_BYTES_4:
  case FDCAN_DLC_BYTES_5:
  case FDCAN_DLC_BYTES_6:
  case FDCAN_DLC_BYTES_7:
  case FDCAN_DLC_BYTES_8:
    return dlc;
  case FDCAN_DLC_BYTES_12: return 12;
  case FDCAN_DLC_BYTES_16: return 16;
  case FDCAN_DLC_BYTES_20: return 20;
  case FDCAN_DLC_BYTES_24: return 24;
  case FDCAN_DLC_BYTES_32: return 32;
  case FDCAN_DLC_BYTES_48: return 48;
  case FDCAN_DLC_BYTES_64: return 64;
  default: return 0;
  }
}

static bool g_native_bus_ready[NATIVE_BUS_COUNT] = {false, false, false};

void can_filter_init(void) {
  FDCAN_FilterTypeDef filter = {0};
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = 0x00;
  filter.FilterID2 = 0x00;

  // Mask=0：不过滤任何标准 ID（发现/热插拔依赖全收，TBD-CAN-02 再收敛）；
  // 非匹配/远程帧仍按例程拒绝。
  for (uint32_t i = 0; i < NATIVE_BUS_COUNT; i++) {
    if (HAL_FDCAN_ConfigFilter(kCanHandles[i], &filter) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(kCanHandles[i], FDCAN_REJECT, FDCAN_REJECT,
            FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
      Error_Handler();
    }
  }
}

void bsp_can_init(void) {
  for (uint8_t bus = 0U; bus < CAN_RX_BUS_COUNT; ++bus) {
    can_rx_ring_init(&g_rx_rings[bus]);
  }
  for (uint8_t bus = 0U; bus < CAN_TX_BUS_COUNT; ++bus) {
    can_tx_scheduler_init(&g_tx_schedulers[bus]);
  }
  can_filter_init();
  const uint32_t rx_notifications =
      FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL |
      FDCAN_IT_RX_FIFO0_MESSAGE_LOST;
  for (uint32_t i = 0U; i < NATIVE_BUS_COUNT; ++i) {
    const bool ok =
        HAL_FDCAN_Start(kCanHandles[i]) == HAL_OK &&
        HAL_FDCAN_ActivateNotification(kCanHandles[i], rx_notifications, 0) == HAL_OK &&
        HAL_FDCAN_ActivateNotification(kCanHandles[i], FDCAN_IT_BUS_OFF, 0) == HAL_OK;
    g_native_bus_ready[i] = ok;
  }
  (void)mcp2518fd_init();
}

bool can_bsp_bus_ready(uint8_t bus_index) {
  if (bus_index < NATIVE_BUS_COUNT) {
    return g_native_bus_ready[bus_index];
  }
  return bus_index == FIRMWARE_CAN4_INDEX && mcp2518fd_ready();
}

void can_bsp_poll_can4(uint32_t now_ms) {
  mcp2518fd_drain(&g_rx_rings[FIRMWARE_CAN4_INDEX], now_ms);
}

void can_bsp_poll_can4_budget(uint32_t now_ms, bool is_control_boundary,
    uint32_t ctrl_period_ms) {
  static bool s_prev_rx_capped = false;
  if (!is_control_boundary || s_prev_rx_capped) {
    s_prev_rx_capped = false;
    mcp2518fd_drain(&g_rx_rings[FIRMWARE_CAN4_INDEX], now_ms);
    return;
  }
  s_prev_rx_capped = true;
  // 15 MHz SPI 控制边界拍（默认 2ms/500Hz）：RX<=60B(1 帧=44B)，整拍<=400B，
  // 同拍即可发完右臂全部 4 帧 TX（2×64B+2×8B=308B，含 17B 诊断共 369B<=400B），
  // 剩余 8 帧 RX 由奇数空闲拍（480B/560B）一次清完，确保边界拍稳定 <1ms 零超拍。
  const uint32_t rx_budget = (ctrl_period_ms <= 1U) ? 220U : 60U;
  const uint32_t tick_budget = (ctrl_period_ms <= 1U) ? 540U : 400U;
  mcp2518fd_drain_budget(
      &g_rx_rings[FIRMWARE_CAN4_INDEX], now_ms, rx_budget, tick_budget);
}

// 每总线成功提交到硬件 FIFO 的帧数，包含 20ms/50Hz SYNC，不仅是运动命令。
static uint32_t g_tx_frame_count[CAN_TX_BUS_COUNT] = {0U};

uint32_t can_bsp_tx_frame_count(uint8_t bus_index) {
  return bus_index < CAN_TX_BUS_COUNT
      ? __atomic_load_n(&g_tx_frame_count[bus_index], __ATOMIC_RELAXED) : 0U;
}

bool can_bsp_submit_tx(uint8_t bus_index, const can_tx_frame_t *frame) {
  if (bus_index >= CAN_TX_BUS_COUNT || frame == NULL ||
      frame->size > CAN_TX_FRAME_BYTES) {
    return false;
  }
  const uint32_t dlc = fdcan_bytes_to_dlc(frame->size);
  if (dlc == 0xFFFFFFFFU) {
    can_tx_scheduler_note_hw_reject(&g_tx_schedulers[bus_index]);
    return false;
  }
  if (bus_index == FIRMWARE_CAN4_INDEX) {
    _Static_assert(FDCAN_DLC_BYTES_64 == 15U, "HAL DLC 必须为四位编码");
    if (!mcp2518fd_transmit(frame, (uint8_t)dlc)) {
      can_tx_scheduler_note_hw_reject(&g_tx_schedulers[bus_index]);
      return false;
    }
    __atomic_fetch_add(&g_tx_frame_count[bus_index], 1U, __ATOMIC_RELAXED);
    return true;
  }
  FDCAN_TxHeaderTypeDef tx = {0};
  tx.Identifier = frame->can_id;
  tx.IdType = frame->is_extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
  tx.TxFrameType = FDCAN_DATA_FRAME;
  tx.DataLength = dlc;
  tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx.BitRateSwitch = (frame->is_fd && frame->is_brs) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
  tx.FDFormat = frame->is_fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
  tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx.MessageMarker = 0;
  if (HAL_FDCAN_AddMessageToTxFifoQ(kCanHandles[bus_index], &tx,
      (uint8_t *)frame->data) != HAL_OK) {
    // 硬件 FIFO 满/拒绝：记账后交由上层策略（调度器下轮重泵）。
    can_tx_scheduler_note_hw_reject(&g_tx_schedulers[bus_index]);
    return false;
  }
  __atomic_fetch_add(&g_tx_frame_count[bus_index], 1U, __ATOMIC_RELAXED); // 只计**成功**进硬件 FIFO 的
  return true;
}

static int8_t can_bus_index(FDCAN_HandleTypeDef *hfdcan) {
  for (uint8_t bus_index = 0U; bus_index < NATIVE_BUS_COUNT; ++bus_index) {
    if (hfdcan == kCanHandles[bus_index]) {
      return (int8_t)bus_index;
    }
  }
  return -1;
}

// 单调时基毫秒（ISR 上下文安全）：HAL_GetTick 读 32 位对齐 volatile uwTick，
// 单加载无读改写，Cortex-M7 上原子。必须与内核 millis()（= HAL_GetTick）同基——
// 内核用帧时戳与 now_ms 做帧龄比较（离线判定/状态新鲜度），两侧若不同基
// （如 FreeRTOS tick，起点为调度器启动）会引入启动期恒定偏移导致误判。
static uint32_t isr_now_ms(void) {
  return HAL_GetTick();
}

static bool fdcan_receive_into_frame(FDCAN_HandleTypeDef *hfdcan,
    uint8_t bus_index, uint32_t rx_tick_ms,
    can_rx_frame_t *frame) {
  FDCAN_RxHeaderTypeDef rx = {0};
  *frame = (can_rx_frame_t){0};
  if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, frame->data) !=
      HAL_OK) {
    return false;
  }
  frame->bus_index = bus_index;
  frame->can_id = rx.Identifier;
  frame->dlc = (uint8_t)fdcan_dlc_to_bytes(rx.DataLength);
  frame->is_extended = (rx.IdType == FDCAN_EXTENDED_ID);
  frame->is_fd = (rx.FDFormat == FDCAN_FD_CAN);
  frame->is_brs = (rx.BitRateSwitch == FDCAN_BRS_ON);
  frame->rx_tick_ms = rx_tick_ms;
  return true;
}

static uint32_t g_rx_hw_lost[CAN_TX_BUS_COUNT] = {0U};

uint32_t can_bsp_rx_hw_lost(uint8_t bus_index) {
  if (bus_index == FIRMWARE_CAN4_INDEX) return mcp2518fd_rx_overflows();
  return bus_index < CAN_TX_BUS_COUNT
      ? __atomic_load_n(&g_rx_hw_lost[bus_index], __ATOMIC_RELAXED) : 0U;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
  int8_t bus_index = can_bus_index(hfdcan);
  if (bus_index < 0) {
    return;
  }
  const uint8_t bus = (uint8_t)bus_index;

  const uint32_t handled_notifications =
      FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL |
      FDCAN_IT_RX_FIFO0_MESSAGE_LOST;
  if ((RxFifo0ITs & handled_notifications) == 0U) {
    return;
  }

  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U) {
    __atomic_fetch_add(&g_rx_hw_lost[bus], 1U, __ATOMIC_RELAXED);
  }
  // 硬件 FIFO 深度为 8；只处理进入回调时已挂起的帧，后到帧由下一次 IRQ
  // 继续承接，避免持续满载时在单次 ISR 中无界循环。
  const uint32_t rx_tick_ms = isr_now_ms();
  uint32_t pending_frames =
      HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0);
  for (uint32_t index = 0U; index < pending_frames; ++index) {
    can_rx_frame_t frame = {0};
    if (!fdcan_receive_into_frame(hfdcan, bus, rx_tick_ms, &frame)) {
      break;
    }
    // SPSC 入环：满则丢新帧并计数（can_rx_ring 内部完成，ARD §21.3）。
    (void)can_rx_ring_push_from_isr(&g_rx_rings[bus], &frame);
  }
}

static uint32_t g_bus_off_count[NATIVE_BUS_COUNT] = {0U};
static uint32_t g_bus_off_last_tick_ms[NATIVE_BUS_COUNT] = {0U};
static uint8_t g_bus_off_recover_pending[NATIVE_BUS_COUNT] = {0U};
static const uint32_t kBusOffMinRecoverIntervalMs = 20U;

uint32_t can_bsp_bus_off_count(uint8_t bus_index) {
  if (bus_index == FIRMWARE_CAN4_INDEX) {
    return mcp2518fd_bus_off_count();
  }
  return bus_index < NATIVE_BUS_COUNT
      ? __atomic_load_n(&g_bus_off_count[bus_index], __ATOMIC_RELAXED) : 0U;
}

uint32_t can_bsp_tx_loss_count(uint8_t bus_index) {
  if (bus_index == FIRMWARE_CAN4_INDEX) {
    return mcp2518fd_bus_off_count() + mcp2518fd_tx_flush_count();
  }
  return can_bsp_bus_off_count(bus_index);
}

void can_bsp_service_bus_off(uint32_t now_ms) {
  for (uint8_t bus = 0U; bus < NATIVE_BUS_COUNT; ++bus) {
    if (__atomic_load_n(&g_bus_off_recover_pending[bus], __ATOMIC_ACQUIRE) == 0U) {
      continue;
    }
    const uint32_t last_ms =
        __atomic_load_n(&g_bus_off_last_tick_ms[bus], __ATOMIC_RELAXED);
    if ((uint32_t)(now_ms - last_ms) < kBusOffMinRecoverIntervalMs) {
      continue;
    }
    // 先清待恢复标志再清 CCCR.INIT：若清 INIT 后立刻再次触发 Bus-Off ISR，新标志不会丢失。
    __atomic_store_n(&g_bus_off_recover_pending[bus], 0U, __ATOMIC_RELEASE);
    CLEAR_BIT(kCanHandles[bus]->Instance->CCCR, FDCAN_CCCR_INIT);
  }
}

// bus-off 时硬件置 CCCR.INIT 停机；ISR 只记账并置待恢复标志，由 1ms 任务按 20ms
// 最小间隔清 CCCR.INIT，既防止短路总线 ISR 风暴，又保证故障解除后必然恢复。
// 注意：FDCAN IT0 优先级为 4（< BASEPRI），此处不得调用 FreeRTOS API 或读 HAL_FDCAN_GetError。
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan,
    uint32_t ErrorStatusITs) {
  int8_t bus_index = can_bus_index(hfdcan);
  if (bus_index < 0) {
    return;
  }
  const uint8_t bus = (uint8_t)bus_index;
  if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U &&
      (hfdcan->Instance->PSR & FDCAN_PSR_BO) != 0U) {
    __atomic_fetch_add(&g_bus_off_count[bus], 1U, __ATOMIC_RELAXED);
    __atomic_store_n(&g_bus_off_last_tick_ms[bus], isr_now_ms(), __ATOMIC_RELAXED);
    __atomic_store_n(&g_bus_off_recover_pending[bus], 1U, __ATOMIC_RELEASE);
  }
}

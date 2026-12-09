#include "serial_transport.h"
#include <STM32FreeRTOS.h>
#include <micro_ros_platformio.h>
#include <cdc_queue.h>
#include "serial_write_budget.h"
#if defined(USBCON) && defined(USE_USB_HS) && defined(USE_USB_HS_IN_FS)
#include <usbd_core.h>
#include <stm32h7xx_hal.h>
#include <stm32h7xx_ll_usb.h>
#endif

static_assert(CDC_TRANSMIT_QUEUE_BUFFER_SIZE >= 4096,
    "USB CDC TX queue must hold a complete reliable telemetry publication");
static_assert(CDC_RECEIVE_QUEUE_BUFFER_SIZE >= 4096,
    "USB CDC RX queue must hold multi-packet 37-motor commands without overflow");

#if defined(USBCON) && defined(USE_USB_HS) && defined(USE_USB_HS_IN_FS)
// STM32H723 USB_OTG_HS FIFO SRAM 仅 4096 B (1024 words)；stm32duino 在 HS-in-FS 下
// 把 512 字节直接当 words 分配共 2056 words，导致 TX2 (CDC_IN) 与 EP0 混叠、TX3 < 16 words。
static constexpr uint16_t kUsbRxFifoWords = 256U;
static constexpr uint16_t kUsbTx0FifoWords = 64U;
static constexpr uint16_t kUsbTx1FifoWords = 16U;   // EP1 为 OUT，按 RM0468 最小 16 words 占位
static constexpr uint16_t kUsbTx2FifoWords = 512U;  // CDC_IN_EP (0x82): 2048 B
static constexpr uint16_t kUsbTx3FifoWords = 16U;   // CDC_CMD_EP (0x83): 64 B (>=16)
static constexpr uint16_t kUsbTxChunkMaxBytes = 500U;
static_assert(kUsbTx0FifoWords >= 16U && kUsbTx1FifoWords >= 16U &&
              kUsbTx2FifoWords >= 16U && kUsbTx3FifoWords >= 16U,
    "RM0468 requires every DWC2 TX FIFO >= 16 words");
static_assert(static_cast<uint32_t>(kUsbRxFifoWords + kUsbTx0FifoWords +
              kUsbTx1FifoWords + kUsbTx2FifoWords + kUsbTx3FifoWords) * 4U <= USB_OTG_FIFO_SIZE,
    "USB OTG_HS FIFO allocation must fit in STM32H723 4096B SRAM");

extern "C" {
extern PCD_HandleTypeDef g_hpcd;
USBD_StatusTypeDef __real_USBD_LL_Init(USBD_HandleTypeDef *pdev);
USBD_StatusTypeDef __wrap_USBD_LL_Init(USBD_HandleTypeDef *pdev) {
  const USBD_StatusTypeDef status = __real_USBD_LL_Init(pdev);
  if (status == USBD_OK) {
    // RM0468: 复位后 RCC_AHB1LPENR.USB1OTGHSULPILPEN 默认为 1；HS-in-FS 下若不关闭，
    // CPU 进入 WFI/WFE 睡眠时会把 USB_OTG_HS 切到不存在的 ULPI 时钟导致 USB 断链。
    __HAL_RCC_USB1_OTG_HS_ULPI_CLK_SLEEP_DISABLE();
    HAL_PCDEx_SetRxFiFo(&g_hpcd, kUsbRxFifoWords);
    HAL_PCDEx_SetTxFiFo(&g_hpcd, 0U, kUsbTx0FifoWords);
    HAL_PCDEx_SetTxFiFo(&g_hpcd, 1U, kUsbTx1FifoWords);
    HAL_PCDEx_SetTxFiFo(&g_hpcd, 2U, kUsbTx2FifoWords);
    HAL_PCDEx_SetTxFiFo(&g_hpcd, 3U, kUsbTx3FifoWords);
    (void)USB_FlushTxFifo(g_hpcd.Instance, 0x10U);
    (void)USB_FlushRxFifo(g_hpcd.Instance);
  }
  return status;
}
// HS-in-FS 下 stm32duino 的 USBD_CDC_ClearBuffer 会重置端点发送状态导致后续 IN 包卡死，
// 故链接期 --wrap 为空操作；会话切换时的旧字节清理改由上层 serial_transport_flush_rx() 排空 RX 队列完成。
uint8_t __wrap_USBD_CDC_ClearBuffer(USBD_HandleTypeDef *pdev) {
  (void)pdev;
  return (uint8_t)USBD_OK;
}
uint8_t *__real_CDC_TransmitQueue_ReadBlock(CDC_TransmitQueue_TypeDef *queue, uint16_t *size);
// FS 64B MPS 下把单次提交上限压到 500B（非 512/64 整数倍），避免跨越 512B 边界触发 ZLP 竞态。
uint8_t *__wrap_CDC_TransmitQueue_ReadBlock(CDC_TransmitQueue_TypeDef *queue, uint16_t *size) {
  uint8_t *ptr = __real_CDC_TransmitQueue_ReadBlock(queue, size);
  if (size != nullptr && *size > kUsbTxChunkMaxBytes) {
    *size = kUsbTxChunkMaxBytes;
    if (queue != nullptr) {
      queue->reserved = kUsbTxChunkMaxBytes;
    }
  }
  return ptr;
}
}
#else
#error "platformio.ini enables -Wl,--wrap=USBD_LL_Init/USBD_CDC_ClearBuffer/CDC_TransmitQueue_ReadBlock; requires USBCON + USE_USB_HS + USE_USB_HS_IN_FS"
#endif
static constexpr uint32_t kWriteBudgetMs = 25U;
static constexpr size_t kMinFrameHeadroomBytes = 6200U;
static constexpr size_t kMinHeadroomFloorBytes = 256U;
static constexpr uint8_t kXrceFramingBeginFlag = 0x7EU;
static_assert(CDC_TRANSMIT_QUEUE_BUFFER_SIZE >= kMinFrameHeadroomBytes * 2U,
    "USB CDC TX queue must have headroom for atomic whole-frame writes");
static bool g_send_budget_active = false;
static uint32_t g_send_deadline_ms = 0U;
static size_t g_send_headroom_bytes = kMinFrameHeadroomBytes;

void serial_transport_send_begin_sized(size_t min_headroom_bytes) {
  if (min_headroom_bytes < kMinHeadroomFloorBytes) {
    min_headroom_bytes = kMinHeadroomFloorBytes;
  } else if (min_headroom_bytes > kMinFrameHeadroomBytes) {
    min_headroom_bytes = kMinFrameHeadroomBytes;
  }
  g_send_headroom_bytes = min_headroom_bytes;
  g_send_deadline_ms = millis() + kWriteBudgetMs;
  g_send_budget_active = true;
}

void serial_transport_send_begin(void) {
  serial_transport_send_begin_sized(kMinFrameHeadroomBytes);
}

void serial_transport_send_end(void) {
  g_send_budget_active = false;
  g_send_headroom_bytes = kMinFrameHeadroomBytes;
}

static size_t bounded_write(uxrCustomTransport *transport,
    const uint8_t *data, size_t size, uint8_t *error) {
  // micro_ros 是唯一写者；IRQ 只释放队列，按可写空间切片避免进入 USBSerial 的等待循环。
  const serial_write_ports_t ports = {
    transport->args,
    [](void *) -> uint32_t { return millis(); },
    [](void *p) -> int { return static_cast<Stream *>(p)->availableForWrite(); },
    [](void *p, const uint8_t *bytes, size_t n) -> size_t {
      return static_cast<Stream *>(p)->write(bytes, n);
    },
    [](void *) { vTaskDelay(pdMS_TO_TICKS(1U)); },
  };
  if (size > 0U && data[0] == kXrceFramingBeginFlag && g_send_budget_active) {
    g_send_deadline_ms = millis() + kWriteBudgetMs;
  }
  const uint32_t deadline = g_send_budget_active
      ? g_send_deadline_ms : (millis() + kWriteBudgetMs);
  const size_t headroom = g_send_budget_active
      ? g_send_headroom_bytes : kMinFrameHeadroomBytes;
  if (size > 0U && data[0] == kXrceFramingBeginFlag &&
      !serial_write_wait_space(&ports, headroom, deadline)) {
    *error = 1U;
    return 0U;
  }
  const size_t sent = serial_write_until(&ports, data, size, deadline);
  *error = sent == size ? 0U : 1U;
  return sent;
}

static size_t bounded_read(uxrCustomTransport *transport,
    uint8_t *buf, size_t len, int timeout, uint8_t *errcode) {
  if (errcode != nullptr) {
    *errcode = 0U;
  }
  if (transport == nullptr || transport->args == nullptr || buf == nullptr || len == 0U) {
    return 0U;
  }
  Stream *stream = static_cast<Stream *>(transport->args);
  const uint32_t budget_ms = timeout > 0 ? static_cast<uint32_t>(timeout) : 0U;
  const uint32_t deadline = millis() + budget_ms;
  size_t received = 0U;
  while (received < len) {
    const int avail = stream->available();
    if (avail > 0) {
      const size_t want = len - received;
      const size_t to_read = static_cast<size_t>(avail) < want
          ? static_cast<size_t>(avail) : want;
      const size_t n = stream->readBytes(reinterpret_cast<char *>(buf + received), to_read);
      received += n;
      if (n == 0U) {
        break;
      }
      continue;
    }
    if (received > 0U) {
      break;
    }
    const uint32_t remaining = deadline - millis();
    if (remaining == 0U || remaining >= 0x80000000U) {
      break;
    }
    vTaskDelay(pdMS_TO_TICKS(1U));
  }
  return received;
}

static Stream *g_serial_stream = nullptr;

void serial_transport_flush_rx(void) {
  if (g_serial_stream == nullptr) return;
  uint8_t discard[64];
  for (uint32_t guard = 0U; guard < 128U; ++guard) {
    const int avail = g_serial_stream->available();
    if (avail <= 0) break;
    const size_t n = static_cast<size_t>(avail) < sizeof(discard)
        ? static_cast<size_t>(avail) : sizeof(discard);
    if (g_serial_stream->readBytes(reinterpret_cast<char *>(discard), n) == 0U) {
      break;
    }
  }
}

void serial_transport_setup(Stream &serial) {
  g_serial_stream = &serial;
  serial.setTimeout(0UL);
  rmw_uros_set_custom_transport(true, &serial,
      platformio_transport_open, platformio_transport_close,
      bounded_write, bounded_read);
}

#include "dfu_boot.h"

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <atomic>
#include <stm32h7xx.h>

#if defined(USBCON) && defined(USBD_USE_CDC)
#include "usbd_cdc_if.h"
#endif

#include "dfu_trigger.h"
#include "motor_rt_task.h"
#include "neck_task.h"
#include "storage_boot.h"

namespace {

constexpr uint32_t kRomBootloaderAddr = 0x1FF09800UL;
constexpr uint32_t kRosFlushDelayMs = 150U;
constexpr uint32_t kTouchFlushDelayMs = 50U;
constexpr uint32_t kUsbDropDelayMs = 20U;
constexpr uint32_t kKeySettleLoops = 16000U;
constexpr uint32_t kKeyDebounceSamples = 15U;

void dfu_bkp_write_magic(uint64_t magic0, uint64_t magic1) {
  RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN;
  (void)RCC->APB4ENR;
  PWR->CR1 |= PWR_CR1_DBP;
  for (uint32_t i = 0U; i < 10000U && (PWR->CR1 & PWR_CR1_DBP) == 0U; ++i) {
    __NOP();
  }
  RTC->BKP0R = static_cast<uint32_t>(magic0 & 0xFFFFFFFFULL);
  RTC->BKP1R = static_cast<uint32_t>(magic0 >> 32);
  RTC->BKP2R = static_cast<uint32_t>(magic1 & 0xFFFFFFFFULL);
  RTC->BKP3R = static_cast<uint32_t>(magic1 >> 32);
  (void)RTC->BKP3R;
  __DSB();
}

bool dfu_bkp_consume_magic(void) {
  const uint32_t prev_apb4 = RCC->APB4ENR;
  const uint32_t prev_pwr_cr1 = PWR->CR1;
  RCC->APB4ENR = prev_apb4 | RCC_APB4ENR_RTCAPBEN;
  (void)RCC->APB4ENR;

  const uint64_t magic0 = static_cast<uint64_t>(RTC->BKP0R) |
                          (static_cast<uint64_t>(RTC->BKP1R) << 32);
  const uint64_t magic1 = static_cast<uint64_t>(RTC->BKP2R) |
                          (static_cast<uint64_t>(RTC->BKP3R) << 32);
  const bool valid = dfu_boot_magic_is_valid(magic0, magic1);
  if (valid) {
    PWR->CR1 = prev_pwr_cr1 | PWR_CR1_DBP;
    for (uint32_t i = 0U; i < 10000U && (PWR->CR1 & PWR_CR1_DBP) == 0U; ++i) {
      __NOP();
    }
    RTC->BKP0R = 0U;
    RTC->BKP1R = 0U;
    RTC->BKP2R = 0U;
    RTC->BKP3R = 0U;
    (void)RTC->BKP3R;
    __DSB();
    PWR->CR1 = prev_pwr_cr1;
  }
  RCC->APB4ENR = prev_apb4;
  (void)RCC->APB4ENR;
  return valid;
}

static dfu_touch_detector_t g_touch_det = {false};
static volatile bool g_touch_triggered = false;
static dfu_reboot_gate_t g_reboot_gate = {false, 0U};
static std::atomic<bool> g_dfu_reboot_latched{false};

#if defined(USBCON) && defined(USBD_USE_CDC)
extern "C" volatile bool dtrState;
static int8_t (*g_orig_cdc_control)(uint8_t cmd, uint8_t *pbuf, uint16_t length) = nullptr;

static int8_t hooked_cdc_control(uint8_t cmd, uint8_t *pbuf, uint16_t length) {
  const int8_t rc = (g_orig_cdc_control != nullptr)
                        ? g_orig_cdc_control(cmd, pbuf, length)
                        : static_cast<int8_t>(USBD_OK);
  if (cmd == CDC_SET_LINE_CODING || cmd == CDC_SET_CONTROL_LINE_STATE) {
    if (dfu_touch_detector_update(&g_touch_det, CDC_getBaudrate(), dtrState)) {
      g_touch_triggered = true;
    }
  }
  return rc;
}
#endif

[[noreturn]] void jump_to_rom_bootloader(void) {
  __disable_irq();

  // 防御性关闭 I/D-Cache 与 MPU，确保 ROM bootloader 运行在干净的默认内存映射下。
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
    SCB_CleanInvalidateDCache();
    SCB_DisableDCache();
  }
#endif
#if defined(__ICACHE_PRESENT) && (__ICACHE_PRESENT == 1U)
  if ((SCB->CCR & SCB_CCR_IC_Msk) != 0U) {
    SCB_DisableICache();
    SCB_InvalidateICache();
  }
#endif
#if defined(__MPU_PRESENT) && (__MPU_PRESENT == 1U)
  MPU->CTRL = 0U;
  __DSB();
  __ISB();
#endif

  SysTick->CTRL = 0U;
  SysTick->LOAD = 0U;
  SysTick->VAL = 0U;

  for (uint32_t i = 0U; i < 8U; ++i) {
    NVIC->ICER[i] = 0xFFFFFFFFUL;
    NVIC->ICPR[i] = 0xFFFFFFFFUL;
  }

  SCB->VTOR = kRomBootloaderAddr;
  __DSB();
  __ISB();

  const uint32_t rom_sp = *reinterpret_cast<const volatile uint32_t *>(kRomBootloaderAddr);
  const uint32_t rom_entry =
      *reinterpret_cast<const volatile uint32_t *>(kRomBootloaderAddr + 4UL);

  __set_MSP(rom_sp);
  __set_CONTROL(0U);
  __DSB();
  __ISB();
  __enable_irq();

  reinterpret_cast<void (*)(void)>(rom_entry)();
  for (;;) {
    __NOP();
  }
}

void delay_loops(uint32_t count) {
  for (volatile uint32_t i = 0U; i < count; ++i) {
    __NOP();
  }
}

bool user_key_held_at_boot(void) {
  // DM-MC-Board02 schematic: SW1 USER_KEY(PA15) has external 10K pull-up R61 to VCC_3V3
  // and shorts to GND when pressed (active-low). At reset PA15 defaults to AF0 (JTDI).
  const uint32_t prev_ahb4 = RCC->AHB4ENR;
  RCC->AHB4ENR = prev_ahb4 | RCC_AHB4ENR_GPIOAEN;
  (void)RCC->AHB4ENR;

  const uint32_t orig_moder = GPIOA->MODER;
  const uint32_t orig_pupdr = GPIOA->PUPDR;

  GPIOA->MODER = (orig_moder & ~(3UL << (15U * 2U)));
  GPIOA->PUPDR = (orig_pupdr & ~(3UL << (15U * 2U))) | (1UL << (15U * 2U));
  delay_loops(kKeySettleLoops);

  if ((GPIOA->IDR & GPIO_IDR_ID15) != 0U) {
    GPIOA->MODER = orig_moder;
    GPIOA->PUPDR = orig_pupdr;
    RCC->AHB4ENR = prev_ahb4;
    return false;
  }

  bool all_low = true;
  for (uint32_t i = 0U; i < kKeyDebounceSamples; ++i) {
    delay_loops(kKeySettleLoops);
    if ((GPIOA->IDR & GPIO_IDR_ID15) != 0U) {
      all_low = false;
      break;
    }
  }

  if (all_low) {
    RCC->AHB4RSTR |= RCC_AHB4RSTR_GPIOARST;
    __DSB();
    RCC->AHB4RSTR &= ~RCC_AHB4RSTR_GPIOARST;
    RCC->AHB4ENR = prev_ahb4;
    return true;
  }

  GPIOA->MODER = orig_moder;
  GPIOA->PUPDR = orig_pupdr;
  RCC->AHB4ENR = prev_ahb4;
  return false;
}

}  // namespace

extern "C" {
extern uint32_t __isr_vector_flash_start__[];
extern uint32_t __isr_vector_flash_end__[];
extern uint32_t __itcm_vector_start__[];
extern uint32_t __itcm_text_load__[];
extern uint32_t __itcm_text_start__[];
extern uint32_t __itcm_text_end__[];
extern uint32_t __dtcm_data_load__[];
extern uint32_t __dtcm_data_start__[];
extern uint32_t __dtcm_data_end__[];
extern uint32_t __dtcm_bss_start__[];
extern uint32_t __dtcm_bss_end__[];
void Board_HardFault_Handler(void);
void MemManage_Handler(void);
void Board_BusFault_Handler(void);
void Board_UsageFault_Handler(void);
}

namespace {

inline uintptr_t linker_sym_addr(const void *sym) {
  uintptr_t addr = reinterpret_cast<uintptr_t>(sym);
  asm("" : "+r"(addr));
  return addr;
}

// 在 DFU 检测之后、I/D-Cache 使能之前完成 ITCM/DTCM 装载并重映射中断向量表。
// 纯字循环零外部库依赖，且此时 Cache 处于复位关闭态，无需额外 Cache 维护。
void init_tcm_sections_and_vtor(void) {
  // 1. 拷贝中断向量表到 ITCM 0x00000000（经优化屏障防 GCC 把 0x0 写视为 NULL UB）
  const uintptr_t vec_src_end = linker_sym_addr(__isr_vector_flash_end__);
  const volatile uint32_t *src =
      reinterpret_cast<const volatile uint32_t *>(linker_sym_addr(__isr_vector_flash_start__));
  const uintptr_t itcm_vec_base = linker_sym_addr(__itcm_vector_start__);
  volatile uint32_t *const itcm_vec =
      reinterpret_cast<volatile uint32_t *>(itcm_vec_base);
  volatile uint32_t *dst = itcm_vec;
  while (reinterpret_cast<uintptr_t>(src) < vec_src_end) {
    *dst++ = *src++;
  }
  // 覆写 ITCM 向量表的 HardFault/MemManage/BusFault/UsageFault 槽（3..6）为板级安全关断入口，
  // 绕开 STM32FreeRTOS.c 强定义的死循环 errorBlink，随后由 MPU 将 ITCM 锁为只读。
  itcm_vec[3] = reinterpret_cast<uint32_t>(&Board_HardFault_Handler);
  itcm_vec[4] = reinterpret_cast<uint32_t>(&MemManage_Handler);
  itcm_vec[5] = reinterpret_cast<uint32_t>(&Board_BusFault_Handler);
  itcm_vec[6] = reinterpret_cast<uint32_t>(&Board_UsageFault_Handler);

  // 2. 拷贝硬实时热代码段到 ITCM
  const uintptr_t itcm_end = linker_sym_addr(__itcm_text_end__);
  src = reinterpret_cast<const volatile uint32_t *>(linker_sym_addr(__itcm_text_load__));
  dst = reinterpret_cast<volatile uint32_t *>(linker_sym_addr(__itcm_text_start__));
  while (reinterpret_cast<uintptr_t>(dst) < itcm_end) {
    *dst++ = *src++;
  }

  // 3. 拷贝硬实时初始化数据到 DTCM
  const uintptr_t dtcm_data_end = linker_sym_addr(__dtcm_data_end__);
  src = reinterpret_cast<const volatile uint32_t *>(linker_sym_addr(__dtcm_data_load__));
  dst = reinterpret_cast<volatile uint32_t *>(linker_sym_addr(__dtcm_data_start__));
  while (reinterpret_cast<uintptr_t>(dst) < dtcm_data_end) {
    *dst++ = *src++;
  }

  // 4. 清零硬实时零初始化数据段（.dtcm_bss）
  const uintptr_t dtcm_bss_end = linker_sym_addr(__dtcm_bss_end__);
  dst = reinterpret_cast<volatile uint32_t *>(linker_sym_addr(__dtcm_bss_start__));
  while (reinterpret_cast<uintptr_t>(dst) < dtcm_bss_end) {
    *dst++ = 0U;
  }

  __DSB();
  __ISB();

  // 5. 中断向量表切换至 ITCM（0x00000000），获得 480MHz 零等待异常/中断响应。
  SCB->VTOR = static_cast<uint32_t>(itcm_vec_base);
  __DSB();
  __ISB();
}

}  // namespace

extern "C" void __real_SystemInit(void);
extern "C" void __wrap_SystemInit(void) {
  __real_SystemInit();

  if (dfu_bkp_consume_magic()) {
    jump_to_rom_bootloader();
  }

  if (user_key_held_at_boot()) {
    jump_to_rom_bootloader();
  }

  // 在返回 Reset_Handler 清零 AXI .bss（延伸至 ~0x24037800）之前校验出厂默认
  // TCM_AXI_SHARED == 00（64 KiB ITCM + 320 KiB AXI SRAM），避免选项字节 10/11
  // 下 .bss 清零先越界触发异常；两条 DFU 入口仍在上方，保证可按键/魔数恢复。
  if ((FLASH->OPTSR2_CUR & FLASH_OPTSR2_TCM_AXI_SHARED_Msk) != 0U) {
    __disable_irq();
    for (;;) {
      __NOP();
    }
  }

  init_tcm_sections_and_vtor();
}

extern "C" void dfu_boot_install_usb_hook(void) {
#if defined(USBCON) && defined(USBD_USE_CDC)
  // premain() 已启动 USB CDC；改写回调表与触摸状态机时屏蔽 OTG_HS 中断防并发。
  NVIC_DisableIRQ(OTG_HS_IRQn);
  __DSB();
  __ISB();
  dfu_touch_detector_init(&g_touch_det);
  g_touch_triggered = false;
  if (USBD_CDC_fops.Control != hooked_cdc_control) {
    g_orig_cdc_control = USBD_CDC_fops.Control;
    USBD_CDC_fops.Control = hooked_cdc_control;
  }
  NVIC_EnableIRQ(OTG_HS_IRQn);
#endif
}

extern "C" bool dfu_boot_request_from_ros(const char **reason_out) {
  const bool motors_enabled = motor_rt_any_motor_enabled();
  const bool neck_unsafe = !neck_task_is_safe_for_dfu();
  const uint32_t now_ms = millis();
  taskENTER_CRITICAL();
  const bool accepted = dfu_reboot_gate_request(
      &g_reboot_gate, now_ms, kRosFlushDelayMs, motors_enabled || neck_unsafe);
  taskEXIT_CRITICAL();
  if (reason_out != nullptr) {
    *reason_out = accepted
                      ? "entering USB DFU bootloader"
                      : (motors_enabled
                             ? "motors enabled; disable all motors first"
                             : "neck servos active/busy/unknown; disable neck servos first");
  }
  return accepted;
}

extern "C" bool dfu_boot_is_reboot_pending(void) {
  if (g_dfu_reboot_latched.load(std::memory_order_acquire)) {
    return true;
  }
  taskENTER_CRITICAL();
  const bool pending = dfu_reboot_gate_is_pending(&g_reboot_gate);
  taskEXIT_CRITICAL();
  return pending;
}

extern "C" void dfu_boot_poll_runtime(void) {
  bool touch_fired = false;
  taskENTER_CRITICAL();
  if (g_touch_triggered) {
    g_touch_triggered = false;
    touch_fired = true;
  }
  taskEXIT_CRITICAL();

  // 严格门禁：躯干无使能且无在途停机、颈部确认全部已卸力且无在途服务/未知力矩，方可跳 ROM DFU。
  const bool any_unsafe =
      motor_rt_any_motor_enabled() || !neck_task_is_safe_for_dfu();
  const bool flash_busy = storage_save_is_busy();
  const uint32_t now_ms = millis();
  bool should_reboot = false;
  taskENTER_CRITICAL();
  if (touch_fired) {
    (void)dfu_reboot_gate_request(&g_reboot_gate, now_ms, kTouchFlushDelayMs,
                                  any_unsafe);
  }
  if (!flash_busy && dfu_reboot_gate_poll(&g_reboot_gate, now_ms, any_unsafe)) {
    g_dfu_reboot_latched.store(true, std::memory_order_release);
    should_reboot = true;
  }
  taskEXIT_CRITICAL();

  if (should_reboot) {
    motor_rt_request_stop_all();
    neck_task_request_stop_all();
#if defined(USBCON) && defined(USBD_USE_CDC)
    CDC_deInit();
#endif
    vTaskDelay(pdMS_TO_TICKS(kUsbDropDelayMs));
    __disable_irq();
    dfu_bkp_write_magic(DFU_BOOT_MAGIC_VALUE, ~DFU_BOOT_MAGIC_VALUE);
    __DSB();
    __ISB();
    NVIC_SystemReset();
  }
}

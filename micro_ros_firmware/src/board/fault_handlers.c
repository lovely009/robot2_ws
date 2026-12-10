// 统一 Cortex-M7 硬件异常 / configASSERT / OOM / 栈溢出安全关断与故障快照。
// 必须驻留 FLASH（不进 ITCM），首级入口零栈依赖：先在裸汇编里直接切断危险硬件输出、
// 切换至独立应急 MSP，再写 .dtcm_noinit 故障快照并复位，且绝不调用 ITCM 或 FreeRTOS API。

#include "fault_record.h"

#include <STM32FreeRTOS.h>
#include <stm32h7xx.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// 编译期校验裸汇编直接操作的寄存器物理地址与位掩码。
_Static_assert(TIM3_BASE == 0x40000400UL, "TIM3_BASE mismatch");
_Static_assert(offsetof(TIM_TypeDef, CCR4) == 0x40U, "TIM3->CCR4 offset mismatch");
_Static_assert(GPIOC_BASE == 0x58020800UL, "GPIOC_BASE mismatch");
_Static_assert(offsetof(GPIO_TypeDef, BSRR) == 0x18U, "GPIOC->BSRR offset mismatch");
_Static_assert(GPIO_BSRR_BR15 == 0x80000000UL, "GPIO_BSRR_BR15 mismatch");

// 跨软件复位保留的故障快照（供 SWD/GDB 或重启后诊断读取）。
volatile boot_fault_record_t g_boot_fault_record
    __attribute__((section(".dtcm_noinit"), aligned(8)));

// 兼容既有 GDB 观测符号：记录最近栈溢出任务名指针。
const char *volatile g_stack_overflow_task
    __attribute__((section(".dtcm_noinit")));

// 独立故障应急栈（256 B，位于 .dtcm_noinit）：即使原 MSP/PSP 溢出损坏也能安全执行快照与复位。
static uint32_t g_fault_emerg_stack[64]
    __attribute__((section(".dtcm_noinit"), aligned(8)));

// 供裸汇编使用的应急栈顶常量指针（放 .rodata/FLASH，不依赖 RAM 初始化）。
__attribute__((used)) static uint32_t *const kFaultEmergStackTop =
    &g_fault_emerg_stack[64];

void board_emergency_hardware_safe_off(void) {
  // STM32H7 上写时钟未使能外设会被硬件静默忽略、不会 BusFault；
  // 加热器 PWM（TIM3->CCR4）与共享 5V 轨（PC15）均通过单次原子写切断。
  TIM3->CCR4 = 0U;
  GPIOC->BSRR = GPIO_BSRR_BR15;
  __DSB();
}

static bool stack_frame_addr_safe(uint32_t addr, uint32_t frame_bytes) {
  if ((addr & 0x3U) != 0U) {
    return false;
  }
  const bool in_dtcm = (addr >= 0x20000000UL && addr <= (0x20020000UL - frame_bytes));
  const bool in_axi = (addr >= 0x24000000UL && addr <= (0x24050000UL - frame_bytes));
  return in_dtcm || in_axi;
}

static void zero_fault_record(boot_fault_record_t *rec) {
  uint32_t *words = (uint32_t *)rec;
  const size_t n = sizeof(*rec) / sizeof(uint32_t);
  for (size_t i = 0U; i < n; ++i) {
    words[i] = 0U;
  }
}

static const char *fault_kind_label(uint32_t kind) {
  switch (kind) {
  case BOOT_FAULT_HARD: return "HardFault";
  case BOOT_FAULT_MEMMANAGE: return "MemManage";
  case BOOT_FAULT_BUS: return "BusFault";
  case BOOT_FAULT_USAGE: return "UsageFault";
  default: return "Fault";
  }
}

__attribute__((noreturn)) static void finalize_fault_reset(
    const boot_fault_record_t *local) {
  volatile uint32_t *dst = (volatile uint32_t *)&g_boot_fault_record;
  const uint32_t *src = (const uint32_t *)local;
  const size_t n = sizeof(g_boot_fault_record) / sizeof(uint32_t);
  for (size_t i = 0U; i < n; ++i) {
    dst[i] = src[i];
  }
  board_emergency_hardware_safe_off();
  __DSB();
  __ISB();
  NVIC_SystemReset();
  for (;;) {
    __NOP();
  }
}

// 纯 FLASH 实现、零 RTOS/ITCM 调用：在裸汇编已切断硬件并切换应急 MSP 后调用。
__attribute__((used, noreturn)) static void fault_capture_and_reset(
    const uint32_t *frame, uint32_t fault_kind, uint32_t exc_return) {
  boot_fault_record_t rec;
  zero_fault_record(&rec);
  rec.fault_kind = fault_kind;
  rec.line = exc_return; // 保留 EXC_RETURN 供事后判断 MSP/PSP 与 FPU 扩展帧
  rec.sp = (uint32_t)(uintptr_t)frame;
  const uint32_t cfsr = SCB->CFSR;
  rec.cfsr = cfsr;
  rec.hfsr = SCB->HFSR;
  rec.mmfar = SCB->MMFAR;
  rec.bfar = SCB->BFAR;

  // 若 CFSR 指示入栈失败（MSTKERR/MLSPERR/STKERR/LSPERR），异常帧不可信，跳过解引用。
  const uint32_t stacking_err_mask =
      SCB_CFSR_MSTKERR_Msk | SCB_CFSR_MLSPERR_Msk |
      SCB_CFSR_STKERR_Msk | SCB_CFSR_LSPERR_Msk;
  const uint32_t frame_bytes = ((exc_return & 0x10UL) == 0U) ? 104UL : 32UL;
  if ((cfsr & stacking_err_mask) == 0U &&
      stack_frame_addr_safe(rec.sp, frame_bytes)) {
    rec.lr = frame[5];
    rec.pc = frame[6];
    rec.psr = frame[7];
  }
  boot_fault_record_fill_detail(&rec, fault_kind_label(fault_kind));
  boot_fault_record_seal(&rec);
  finalize_fault_reset(&rec);
}

// 公共无栈汇编入口：立即关中断、直写寄存器切断 TIM3/PC15、提取原 SP/EXC_RETURN、
// 切换至独立应急 MSP 后跳入纯 FLASH 的 fault_capture_and_reset。
__attribute__((used, naked)) static void fault_asm_common(void) {
  __asm volatile(
      "cpsid i                     \n"
      "ldr r0, =0x40000440         \n" /* TIM3->CCR4 */
      "movs r2, #0                 \n"
      "str r2, [r0]                \n"
      "ldr r0, =0x58020818         \n" /* GPIOC->BSRR */
      "mov.w r2, #0x80000000       \n" /* GPIO_BSRR_BR15 */
      "str r2, [r0]                \n"
      "dsb sy                      \n"
      "tst lr, #4                  \n"
      "ite eq                      \n"
      "mrseq r0, msp               \n"
      "mrsne r0, psp               \n"
      "mov r2, lr                  \n" /* exc_return */
      "ldr r3, =kFaultEmergStackTop\n"
      "ldr r3, [r3]                \n"
      "msr msp, r3                 \n"
      "isb                         \n"
      "b fault_capture_and_reset   \n");
}

// STM32FreeRTOS.c 强定义了 HardFault/BusFault/UsageFault 死循环；本固件通过
// __wrap_SystemInit 在将中断向量表拷贝到 ITCM(0x00000000) 时直接覆写向量槽 3/4/5/6
// 为下述安全关断入口（随后 ITCM 经 MPU 锁为只读），不修改第三方库源码。
__attribute__((used, naked)) void Board_HardFault_Handler(void) {
  __asm volatile("movs r1, #1 \n b fault_asm_common \n");
}

__attribute__((used, naked)) void MemManage_Handler(void) {
  __asm volatile("movs r1, #2 \n b fault_asm_common \n");
}

__attribute__((used, naked)) void Board_BusFault_Handler(void) {
  __asm volatile("movs r1, #3 \n b fault_asm_common \n");
}

__attribute__((used, naked)) void Board_UsageFault_Handler(void) {
  __asm volatile("movs r1, #4 \n b fault_asm_common \n");
}

__attribute__((noreturn)) void firmware_fault_record_and_reset(
    boot_fault_kind_t kind, uint32_t line, const char *detail) {
  __disable_irq();
  board_emergency_hardware_safe_off();

  boot_fault_record_t rec;
  zero_fault_record(&rec);
  rec.fault_kind = (uint32_t)kind;
  rec.line = line;
  rec.pc = (uint32_t)(uintptr_t)__builtin_return_address(0);
  rec.sp = __get_MSP();
  rec.cfsr = SCB->CFSR;
  rec.hfsr = SCB->HFSR;
  rec.mmfar = SCB->MMFAR;
  rec.bfar = SCB->BFAR;
  if (detail != NULL) {
    boot_fault_record_fill_detail(&rec, detail);
  }
  boot_fault_record_seal(&rec);
  finalize_fault_reset(&rec);
}

__attribute__((noreturn)) void firmware_assert_failed(
    const char *file, uint32_t line) {
  firmware_fault_record_and_reset(BOOT_FAULT_ASSERT, line, file);
}

void vApplicationMallocFailedHook(void) {
  firmware_fault_record_and_reset(BOOT_FAULT_MALLOC_FAILED, 0U, "malloc_failed");
}

void vApplicationStackOverflowHook(TaskHandle_t pxTask, char *pcTaskName) {
  (void)pxTask;
  __disable_irq();
  g_stack_overflow_task = pcTaskName;
  firmware_fault_record_and_reset(BOOT_FAULT_STACK_OVERFLOW, 0U, pcTaskName);
}

void firmware_fatal_error_handler(void) {
  firmware_fault_record_and_reset(BOOT_FAULT_FATAL, 0U, "fatal");
}

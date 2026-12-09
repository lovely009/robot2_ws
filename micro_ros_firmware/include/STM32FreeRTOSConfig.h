#ifndef PROJECT_STM32FREE_RTOS_CONFIG_H
#define PROJECT_STM32FREE_RTOS_CONFIG_H

// 项目级 FreeRTOS 配置入口：STM32FreeRTOS 的 FreeRTOSConfig.h 以 __has_include
// 优先包含本文件（完全替换库内 Default 路径）。先取库默认值，再按项目安全
// 要求覆盖；升级库时只需复查本文件的覆盖项。库内 Default.h 的部分宏无
// #ifndef 保护，且 extra 文件先于 Default 包含，故不能用 -D/extra 方式覆盖。
// 动态堆（newlib + FreeRTOS）迁至 RAM_D1 尾部，与 DTCM 顶部 MSP 栈彻底解耦：
// STM32FreeRTOS 默认 heap_useNewlib_ST.c 写死了 _estack - end 在同一段内存，
// 改为 heap_3（包装 newlib malloc/free）+ src/board/ram_d1_heap.c 提供的线程安全 _sbrk_r。
#define configMEMMANG_HEAP_NB 3

#include "FreeRTOSConfig_Default.h"

// 关闭未使用的 FreeRTOS 软件定时器守护任务（回收 1 KiB RAM_D1 栈、移除 prio-2 空转任务与 ITCM timers.c.o）。
#ifdef configUSE_TIMERS
#undef configUSE_TIMERS
#endif
#define configUSE_TIMERS 0

// 开启 OOM 钩子：heap_3 分配失败进入 vApplicationMallocFailedHook 安全关断并复位。
#ifdef configUSE_MALLOC_FAILED_HOOK
#undef configUSE_MALLOC_FAILED_HOOK
#endif
#define configUSE_MALLOC_FAILED_HOOK 1

// 覆写 configASSERT：异常时写故障快照、立即切断危险硬件输出并软件复位，不再关中断死循环。
#ifdef configASSERT
#undef configASSERT
#endif
#if !defined(__ASSEMBLER__)
#ifdef __cplusplus
extern "C"
#endif
void firmware_assert_failed(const char *file, uint32_t line);
#endif
#define configASSERT(x) \
  do { \
    if ((x) == 0) { \
      firmware_assert_failed(__FILE__, (uint32_t)__LINE__); \
    } \
  } while (0)

#ifdef configTOTAL_HEAP_SIZE
#undef configTOTAL_HEAP_SIZE
#endif
extern char __ram_d1_heap_start__;
extern char __ram_d1_heap_end__;
#define configTOTAL_HEAP_SIZE \
  ((size_t)((uintptr_t)&__ram_d1_heap_end__ - (uintptr_t)&__ram_d1_heap_start__))

#ifdef configCHECK_FOR_STACK_OVERFLOW
#undef configCHECK_FOR_STACK_OVERFLOW
#endif
// 栈溢出检测 mode 2：每次上下文切换检查栈边界水印；命中时进应用侧
// vApplicationStackOverflowHook（main.cpp）。库默认 blink hook 因
// configCHECK_FOR_STACK_OVERFLOW_BLINK=0 不参与编译，无符号冲突。
#define configCHECK_FOR_STACK_OVERFLOW 2

#endif /* PROJECT_STM32FREE_RTOS_CONFIG_H */

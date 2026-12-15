/*
 * DM-MC-Board02 / STM32H723VGT6 链接脚本（硬实时 ITCM/DTCM 极致重排布局）
 *
 * 默认选项字节（TCM_AXI_SHARED = 00）下的 SRAM 布局：
 *   ITCM     64 KiB  @ 0x00000000  （中断向量表镜像 + 1kHz 硬实时热代码 + FreeRTOS 内核）
 *   DTCM    128 KiB  @ 0x20000000  （1kHz 硬实时数据 .dtcm_data/.dtcm_bss + 硬实时静态栈 + 顶部 MSP 栈）
 *   AXI SRAM 320 KiB @ 0x24000000  （micro-ROS / USB CDC / 低频数据 .data/.bss/.noinit + 尾部动态堆）
 *   SRAM1+2  32 KiB  @ 0x30000000  （.dma_noinit：DMA1/DMA2 非缓存缓冲池，CAN4 SPI3 + Neck UART9 TX）
 *   SRAM4    16 KiB  @ 0x38000000  （.bdma_noinit：BDMA 非缓存缓冲池，WS2812 SPI6）
 *
 * 4 KiB 备份 SRAM 有意不纳入常规分配器（DFU 魔数使用 RTC->BKP0R..3R）。
 *
 * 关键不变量：
 * - Reset_Handler / dfu_boot / system_clock 留在 FLASH，由 __wrap_SystemInit 在 DFU 检测后、
 *   I/D-Cache 开启前完成 ITCM（向量表 + .itcm_text）与 DTCM（.dtcm_data/.dtcm_bss）的装载，
 *   随后切换 SCB->VTOR = 0x00000000。
 * - MPU 区域在 src/board/system_clock.cpp 的 ConfigureMpuNonCacheRegions() 中配置：
 *     Region 4: 0x70000000 / 0x90000000（屏蔽未映射外部区，防 Cortex-M7 投机预取）
 *     Region 5: ITCM 0x00000000 / 64 KiB（只读 + 可执行，防空指针误写破坏向量表）
 *     Region 6: D2 SRAM1+2 0x30000000 / 32 KiB（Non-Cacheable + XN）
 *     Region 7: D3 SRAM4   0x38000000 / 16 KiB（Non-Cacheable + XN）
 * - 动态堆（newlib _sbrk_r + FreeRTOS heap_3）位于 RAM_D1 尾部（__ram_d1_heap_start__..__ram_d1_heap_end__），
 *   与 DTCM 顶部的 MSP 主栈彻底解耦。
 */

ENTRY(Reset_Handler)

_Min_Heap_Size  = 0x10000; /* RAM_D1 动态堆最小保底 64 KiB（micro-ROS + newlib） */
_Min_Stack_Size = 0x2000;  /* DTCM 顶部 MSP/ISR 主栈最小保底 8 KiB */

MEMORY
{
  ITCMRAM (xrw) : ORIGIN = 0x00000000, LENGTH = 64K
  DTCMRAM (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
  FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
  RAM_D1  (xrw) : ORIGIN = 0x24000000, LENGTH = 320K
  RAM_D2  (xrw) : ORIGIN = 0x30000000, LENGTH = 32K
  RAM_D3  (xrw) : ORIGIN = 0x38000000, LENGTH = 16K
}

_estack = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);
__StackTop = _estack;

/* 区域边界符号，供启动加载、MPU 校验与诊断使用。 */
__itcm_start__   = ORIGIN(ITCMRAM);
__itcm_end__     = ORIGIN(ITCMRAM) + LENGTH(ITCMRAM);
__dtcm_start__   = ORIGIN(DTCMRAM);
__dtcm_end__     = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);
__ram_d1_start__ = ORIGIN(RAM_D1);
__ram_d1_end__   = ORIGIN(RAM_D1) + LENGTH(RAM_D1);
__ram_d2_start__ = ORIGIN(RAM_D2);
__ram_d2_end__   = ORIGIN(RAM_D2) + LENGTH(RAM_D2);
__ram_d3_start__ = ORIGIN(RAM_D3);
__ram_d3_end__   = ORIGIN(RAM_D3) + LENGTH(RAM_D3);

SECTIONS
{
  /* 复位入口中断向量表必须位于 FLASH 0x08000000；启动后镜像拷贝到 ITCM 0x00000000 并切 VTOR。 */
  .isr_vector :
  {
    . = ALIGN(4);
    __isr_vector_flash_start__ = .;
    KEEP(*(.isr_vector))
    . = ALIGN(4);
    __isr_vector_flash_end__ = .;
  } > FLASH

  /* ITCM 0x00000000 预留中断向量表镜像（满足 Cortex-M7 VTOR 1 KiB 对齐约束）。 */
  .itcm_vector (NOLOAD) :
  {
    . = ALIGN(4);
    __itcm_vector_start__ = .;
    . = . + (__isr_vector_flash_end__ - __isr_vector_flash_start__);
    . = ALIGN(32);
    __itcm_vector_end__ = .;
  } > ITCMRAM

  /*
   * ITCM 零等待热代码段（64 KiB）：按目标文件/归档成员整块装入，不侵入业务源码与 host 单测。
   * 必须位于 .text 之前以优先匹配。
   */
  __itcm_text_load__ = LOADADDR(.itcm_text);
  .itcm_text :
  {
    . = ALIGN(4);
    __itcm_text_start__ = .;

    *(.itcm_text)
    *(.itcm_text.*)
    *(.RamFunc)
    *(.RamFunc*)

    /* 1. FreeRTOS 实时调度内核（排除 cdc_queue.c.o，使用路径前缀精确匹配；configUSE_TIMERS=0） */
    */tasks.c.o(.text .text.*)
    *:tasks.c.o(.text .text.*)
    */queue.c.o(.text .text.*)
    *:queue.c.o(.text .text.*)
    */list.c.o(.text .text.*)
    *:list.c.o(.text .text.*)
    */port.c.o(.text .text.*)
    *:port.c.o(.text .text.*)

    /* 2. CAN1-4 驱动与 HAL FDCAN */
    */can_bsp.c.o(.text .text.*)
    *:can_bsp.c.o(.text .text.*)
    */fdcan.c.o(.text .text.*)
    *:fdcan.c.o(.text .text.*)
    */stm32yyxx_hal_fdcan.c.o(.text .text.*)
    *:stm32yyxx_hal_fdcan.c.o(.text .text.*)
    */can4_spi.c.o(.text .text.*)
    *:can4_spi.c.o(.text .text.*)
    */mcp2518fd.c.o(.text .text.*)
    *:mcp2518fd.c.o(.text .text.*)
    */can_rx_ring.c.o(.text .text.*)
    *:can_rx_ring.c.o(.text .text.*)
    */can_tx_scheduler.c.o(.text .text.*)
    *:can_tx_scheduler.c.o(.text .text.*)

    /* 3. 1kHz Motor RT 任务、控制核、协议适配与门控 */
    */motor_rt_task.cpp.o(.text .text.*)
    */motor_control.c.o(.text .text.*)
    *:motor_control.c.o(.text .text.*)
    */motor_control_discovery.c.o(.text .text.*)
    *:motor_control_discovery.c.o(.text .text.*)
    */motor_control_tx.c.o(.text .text.*)
    *:motor_control_tx.c.o(.text .text.*)
    */motor_tx_router.c.o(.text .text.*)
    *:motor_tx_router.c.o(.text .text.*)
    */motor_protocol.c.o(.text .text.*)
    *:motor_protocol.c.o(.text .text.*)
    */motor_protocol_batch.c.o(.text .text.*)
    *:motor_protocol_batch.c.o(.text .text.*)
    */cerb_adapter.c.o(.text .text.*)
    *:cerb_adapter.c.o(.text .text.*)
    */vaxor_adapter.c.o(.text .text.*)
    *:vaxor_adapter.c.o(.text .text.*)
    */agent_control_gate.c.o(.text .text.*)
    *:agent_control_gate.c.o(.text .text.*)
    */control_command_mailbox.c.o(.text .text.*)
    *:control_command_mailbox.c.o(.text .text.*)
    */control_policy_mailbox.c.o(.text .text.*)
    *:control_policy_mailbox.c.o(.text .text.*)
    */control_mailbox.c.o(.text .text.*)
    *:control_mailbox.c.o(.text .text.*)

    /* 4. IMU 400Hz 采样与姿态解算 */
    */sensor_task.cpp.o(.text .text.*)
    */imu.c.o(.text .text.*)
    *:imu.c.o(.text .text.*)
    */bmi088_driver.c.o(.text .text.*)
    *:bmi088_driver.c.o(.text .text.*)
    */bmi088_middleware.c.o(.text .text.*)
    *:bmi088_middleware.c.o(.text .text.*)
    */MahonyAHRS.c.o(.text .text.*)
    *:MahonyAHRS.c.o(.text .text.*)

    /* 5. 颈部舵机 UART9 中断/DMA 总线与流式协议 */
    */neck_servo_bus.c.o(.text .text.*)
    *:neck_servo_bus.c.o(.text .text.*)
    */neck_servo_protocol.c.o(.text .text.*)
    *:neck_servo_protocol.c.o(.text .text.*)
    */neck_task.cpp.o(.text .text.*)

    *(.glue_7)
    *(.glue_7t)
    . = ALIGN(4);
    __itcm_text_end__ = .;
  } > ITCMRAM AT> FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } > FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } > FLASH

  .ARM.extab (READONLY) :
  {
    *(.ARM.extab* .gnu.linkonce.armextab.*)
  } > FLASH

  .ARM (READONLY) :
  {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } > FLASH

  .preinit_array (READONLY) :
  {
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } > FLASH

  .init_array (READONLY) :
  {
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
  } > FLASH

  .fini_array (READONLY) :
  {
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } > FLASH

  /*
   * DTCM 硬实时初始化数据段（.dtcm_data）与零初始化段（.dtcm_bss）。
   * 必须在 .data / .bss 之前匹配；注意 .dma_noinit / .bdma_noinit 为独立命名段，不会被吸入 DTCM。
   */
  __dtcm_data_load__ = LOADADDR(.dtcm_data);
  .dtcm_data :
  {
    . = ALIGN(4);
    __dtcm_data_start__ = .;
    *(.dtcm_data)
    *(.dtcm_data.*)

    */can_bsp.c.o(.data .data.*)
    *:can_bsp.c.o(.data .data.*)
    */fdcan.c.o(.data .data.*)
    *:fdcan.c.o(.data .data.*)
    */can4_spi.c.o(.data .data.*)
    *:can4_spi.c.o(.data .data.*)
    */mcp2518fd.c.o(.data .data.*)
    *:mcp2518fd.c.o(.data .data.*)

    */motor_rt_task.cpp.o(.data .data.*)
    */motor_control.c.o(.data .data.*)
    *:motor_control.c.o(.data .data.*)
    */motor_control_tx.c.o(.data .data.*)
    *:motor_control_tx.c.o(.data .data.*)
    */motor_tx_router.c.o(.data .data.*)
    *:motor_tx_router.c.o(.data .data.*)
    */agent_control_gate.c.o(.data .data.*)
    *:agent_control_gate.c.o(.data .data.*)

    */neck_servo_bus.c.o(.data .data.*)
    *:neck_servo_bus.c.o(.data .data.*)
    */neck_task.cpp.o(.data .data.*)

    */sensor_task.cpp.o(.data .data.*)
    */imu.c.o(.data .data.*)
    *:imu.c.o(.data .data.*)
    */bmi088_driver.c.o(.data .data.*)
    *:bmi088_driver.c.o(.data .data.*)
    */bmi088_middleware.c.o(.data .data.*)
    *:bmi088_middleware.c.o(.data .data.*)
    */MahonyAHRS.c.o(.data .data.*)
    *:MahonyAHRS.c.o(.data .data.*)
    */heater.cpp.o(.data .data.*)

    . = ALIGN(4);
    __dtcm_data_end__ = .;
  } > DTCMRAM AT> FLASH

  .dtcm_bss (NOLOAD) :
  {
    . = ALIGN(4);
    __dtcm_bss_start__ = .;
    *(.dtcm_bss)
    *(.dtcm_bss.*)

    */can_bsp.c.o(.bss .bss.* COMMON)
    *:can_bsp.c.o(.bss .bss.* COMMON)
    */fdcan.c.o(.bss .bss.* COMMON)
    *:fdcan.c.o(.bss .bss.* COMMON)
    */can4_spi.c.o(.bss .bss.* COMMON)
    *:can4_spi.c.o(.bss .bss.* COMMON)
    */mcp2518fd.c.o(.bss .bss.* COMMON)
    *:mcp2518fd.c.o(.bss .bss.* COMMON)

    */motor_rt_task.cpp.o(.bss .bss.* COMMON)
    */motor_control.c.o(.bss .bss.* COMMON)
    *:motor_control.c.o(.bss .bss.* COMMON)
    */motor_control_tx.c.o(.bss .bss.* COMMON)
    *:motor_control_tx.c.o(.bss .bss.* COMMON)
    */motor_tx_router.c.o(.bss .bss.* COMMON)
    *:motor_tx_router.c.o(.bss .bss.* COMMON)
    */agent_control_gate.c.o(.bss .bss.* COMMON)
    *:agent_control_gate.c.o(.bss .bss.* COMMON)

    */neck_servo_bus.c.o(.bss .bss.* COMMON)
    *:neck_servo_bus.c.o(.bss .bss.* COMMON)
    */neck_task.cpp.o(.bss .bss.* COMMON)

    */sensor_task.cpp.o(.bss .bss.* COMMON)
    */imu.c.o(.bss .bss.* COMMON)
    *:imu.c.o(.bss .bss.* COMMON)
    */bmi088_driver.c.o(.bss .bss.* COMMON)
    *:bmi088_driver.c.o(.bss .bss.* COMMON)
    */bmi088_middleware.c.o(.bss .bss.* COMMON)
    *:bmi088_middleware.c.o(.bss .bss.* COMMON)
    */MahonyAHRS.c.o(.bss .bss.* COMMON)
    *:MahonyAHRS.c.o(.bss .bss.* COMMON)
    */heater.cpp.o(.bss .bss.* COMMON)

    . = ALIGN(4);
    __dtcm_bss_end__ = .;
  } > DTCMRAM

  /* 软复位后保持不变的 DTCM 诊断对象 + 硬实时静态任务栈（motor_rt / sensor）。禁止放 DMA 缓冲。 */
  .dtcm_noinit (NOLOAD) :
  {
    . = ALIGN(8);
    __dtcm_noinit_start__ = .;
    *(.dtcm_noinit)
    *(.dtcm_noinit.*)
    . = ALIGN(8);
    __dtcm_noinit_end__ = .;
  } > DTCMRAM

  /* DTCM 顶部专供 MSP/ISR 主栈（向下增长至 __dtcm_noinit_end__）。 */
  ._dtcm_msp_stack (NOLOAD) :
  {
    . = ALIGN(8);
    __dtcm_msp_reserve_start__ = .;
    . = . + _Min_Stack_Size;
    __dtcm_msp_reserve_end__ = .;
    . = ALIGN(8);
  } > DTCMRAM

  /* 常规数据与通信/低频缓冲落在 64-bit AXI SRAM（RAM_D1），独享 32 KiB D-Cache。 */
  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } > RAM_D1 AT> FLASH

  .bss (NOLOAD) :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } > RAM_D1

  /* RAM_D1 不清零段（软复位保留对象 + 低优先级静态任务栈）。 */
  .noinit (NOLOAD) :
  {
    . = ALIGN(8);
    __noinit_start__ = .;
    *(.noinit)
    *(.noinit.*)
    *(.ram_d1_noinit)
    *(.ram_d1_noinit.*)
    . = ALIGN(8);
    __noinit_end__ = .;
  } > RAM_D1

  /* RAM_D1 尾部全部剩余空间作为 newlib _sbrk_r 与 FreeRTOS heap_3 共享动态堆。 */
  ._ram_d1_heap (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    __HeapBase = .;
    __ram_d1_heap_start__ = .;
    . = . + _Min_Heap_Size;
    __ram_d1_heap_min_end__ = .;
    . = ALIGN(8);
  } > RAM_D1

  __ram_d1_heap_end__ = ORIGIN(RAM_D1) + LENGTH(RAM_D1);

  /* 适配 DMA1/DMA2 的非缓存缓冲池（MPU Region 6）。32 字节对齐对应 Cortex-M7 D-cache 行大小。 */
  .dma_noinit (NOLOAD) :
  {
    . = ALIGN(32);
    __dma_noinit_start__ = .;
    *(.dma_noinit)
    *(.dma_noinit.*)
    . = ALIGN(32);
    __dma_noinit_end__ = .;
  } > RAM_D2

  /* SRAM4（D3）中可供 BDMA 访问的非缓存缓冲池（MPU Region 7）。 */
  .bdma_noinit (NOLOAD) :
  {
    . = ALIGN(32);
    __bdma_noinit_start__ = .;
    *(.bdma_noinit)
    *(.bdma_noinit.*)
    . = ALIGN(32);
    __bdma_noinit_end__ = .;
  } > RAM_D3

  /* 保留编译器属性段；无用库代码由 --gc-sections 剔除。 */
  .ARM.attributes 0 :
  {
    *(.ARM.attributes)
  }

  ASSERT(__itcm_text_end__ <= __itcm_end__, "ITCM overflow: vector + hot code exceed 64 KiB")
  ASSERT(__dtcm_msp_reserve_end__ <= __StackTop, "DTCM overflow: static DTCM + MSP stack exceed 128 KiB")
  ASSERT(__ram_d1_heap_min_end__ <= __ram_d1_heap_end__, "RAM_D1 overflow: remaining heap below 64 KiB floor")
  ASSERT(SIZEOF(.dma_noinit) <= LENGTH(RAM_D2), "RAM_D2 DMA pool overflow")
  ASSERT(SIZEOF(.bdma_noinit) <= LENGTH(RAM_D3), "RAM_D3 BDMA pool overflow")
}

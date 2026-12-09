// 板级中断优先级共享常量（不依赖 FreeRTOS）：板级组件（lib/board、src/board/dma.c）
// 不得反向 include RTOS 头，统一引用本常量做编译期合规断言。
// 必须与 FreeRTOS configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 一致；
// 反向断言在 main.cpp（同时可见两侧定义），漂移即编译失败。
#ifndef BOARD_IRQ_H
#define BOARD_IRQ_H

// 数值越大紧迫度越低；仅 >= 此阈值的 ISR 允许调用 FreeRTOS FromISR API（< 此阈值严禁调用）。
#define BOARD_ISR_SYSCALL_THRESHOLD 5U

// 片内 FDCAN1..3 IT0 优先级高于 FreeRTOS BASEPRI（4 < 5），不受 taskENTER_CRITICAL() 屏蔽；
// 回调内严禁调用任何 FreeRTOS FromISR API，仅允许无锁 SPSC 入环与原子计数。
#define BOARD_ISR_FDCAN_PRIO (BOARD_ISR_SYSCALL_THRESHOLD - 1U)

#endif

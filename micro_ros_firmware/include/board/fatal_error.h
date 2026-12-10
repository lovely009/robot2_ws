// 全局致命错误处理拦截：保证 NDEBUG 构建下所有翻译单元（含 lib/board 与 HAL）
// 调用的 Error_Handler() / _Error_Handler() 均落入 firmware_fatal_error_handler()，
// 关中断、切断危险硬件输出并立即软件复位，而非 stm32_def.h 的开中断死循环。
#ifndef FIRMWARE_FATAL_ERROR_H
#define FIRMWARE_FATAL_ERROR_H

#ifdef __cplusplus
extern "C" {
#endif

void firmware_fatal_error_handler(void);

#ifdef __cplusplus
}
#endif

#if defined(NDEBUG)
#ifndef Error_Handler
#define Error_Handler() firmware_fatal_error_handler()
#endif
#ifndef _Error_Handler
#define _Error_Handler(file, line) \
  do { \
    (void)(file); \
    (void)(line); \
    firmware_fatal_error_handler(); \
  } while (0)
#endif
#endif

#endif // FIRMWARE_FATAL_ERROR_H

#ifndef BOARD_FAULT_RECORD_H
#define BOARD_FAULT_RECORD_H

// 跨软复位保留的板级故障快照（位于 .dtcm_noinit，供 SWD/GDB 与后续 Schema 9 上报使用）。
// 纯 C、零 HAL/RTOS 依赖，可在宿主单测直接编译验证。

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BOOT_FAULT_RECORD_MAGIC 0x4641554CUL /* "FAUL" */
#define BOOT_FAULT_RECORD_VERSION 1U
#define BOOT_FAULT_DETAIL_LEN 32U

typedef enum {
  BOOT_FAULT_NONE = 0U,
  BOOT_FAULT_HARD = 1U,
  BOOT_FAULT_MEMMANAGE = 2U,
  BOOT_FAULT_BUS = 3U,
  BOOT_FAULT_USAGE = 4U,
  BOOT_FAULT_ASSERT = 5U,
  BOOT_FAULT_MALLOC_FAILED = 6U,
  BOOT_FAULT_STACK_OVERFLOW = 7U,
  BOOT_FAULT_HEARTBEAT_TIMEOUT = 8U,
  BOOT_FAULT_CLOCK_CSS = 9U,
  BOOT_FAULT_FATAL = 10U
} boot_fault_kind_t;

typedef struct {
  uint32_t magic;
  uint32_t version;
  uint32_t fault_kind;
  uint32_t line;
  uint32_t pc;
  uint32_t lr;
  uint32_t psr;
  uint32_t sp;
  uint32_t cfsr;
  uint32_t hfsr;
  uint32_t mmfar;
  uint32_t bfar;
  char detail[BOOT_FAULT_DETAIL_LEN];
  uint32_t crc32;
} boot_fault_record_t;

uint32_t boot_fault_record_crc32(const boot_fault_record_t *rec);
void boot_fault_record_fill_detail(boot_fault_record_t *rec, const char *detail);
void boot_fault_record_seal(boot_fault_record_t *rec);
bool boot_fault_record_is_valid(const boot_fault_record_t *rec);

#ifndef HOST_TEST
// 紧急切断危险硬件输出（TIM3 加热器 PWM + PC15 5V 扩展轨），安全用于异常/关中断上下文。
void board_emergency_hardware_safe_off(void);

// 记录故障快照、紧急切断硬件并立即软件复位。
void firmware_fault_record_and_reset(boot_fault_kind_t kind, uint32_t line,
                                     const char *detail);

// configASSERT 统一故障入口。
void firmware_assert_failed(const char *file, uint32_t line);

// 注册禁止在运行期调用 malloc/_sbrk 的硬实时任务句柄（motor_rt / sensor）。
void ram_d1_heap_forbid_task(void *task_handle);
#endif

#ifdef __cplusplus
}
#endif

#endif // BOARD_FAULT_RECORD_H

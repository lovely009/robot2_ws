// RAM_D1 动态堆后端：为 newlib malloc 族与 FreeRTOS heap_3 提供线程安全的 _sbrk_r。
// 堆空间独占 RAM_D1 尾部（__ram_d1_heap_start__ .. __ram_d1_heap_end__），
// 与位于 DTCM 顶部的 MSP 中断栈完全解耦，彻底避免跨段地址计算下溢。

#include <errno.h>
#include <malloc.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "FreeRTOS.h"
#include "task.h"
#include "fault_record.h"

extern char __ram_d1_heap_start__;
extern char __ram_d1_heap_end__;

static char *g_heap_brk = &__ram_d1_heap_start__;

// 运行期禁堆分配保护：硬实时任务（motor_rt / sensor）不得调用 malloc/_sbrk。
#define MAX_FORBIDDEN_RT_TASKS 4U
static TaskHandle_t g_forbidden_rt_tasks[MAX_FORBIDDEN_RT_TASKS];
static size_t g_forbidden_rt_count = 0U;

void ram_d1_heap_forbid_task(void *task_handle) {
  if (task_handle == NULL || g_forbidden_rt_count >= MAX_FORBIDDEN_RT_TASKS) {
    return;
  }
  TaskHandle_t handle = (TaskHandle_t)task_handle;
  for (size_t i = 0U; i < g_forbidden_rt_count; ++i) {
    if (g_forbidden_rt_tasks[i] == handle) {
      return;
    }
  }
  g_forbidden_rt_tasks[g_forbidden_rt_count++] = handle;
}

static inline bool is_forbidden_rt_task(void) {
  // 调度器启动后（含 SUSPENDED 状态）一律拦截硬实时任务调堆，消除挂起调度时的检查盲区。
  if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED ||
      g_forbidden_rt_count == 0U) {
    return false;
  }
  TaskHandle_t cur = xTaskGetCurrentTaskHandle();
  for (size_t i = 0U; i < g_forbidden_rt_count; ++i) {
    if (g_forbidden_rt_tasks[i] == cur) {
      return true;
    }
  }
  return false;
}

static inline bool scheduler_running(void) {
  return xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED;
}

void __malloc_lock(struct _reent *reent) {
  (void)reent;
  configASSERT(!xPortIsInsideInterrupt());
  configASSERT(!is_forbidden_rt_task());
  if (scheduler_running()) {
    vTaskSuspendAll();
  }
}

void __malloc_unlock(struct _reent *reent) {
  (void)reent;
  if (scheduler_running()) {
    (void)xTaskResumeAll();
  }
}

void __env_lock(struct _reent *reent) {
  (void)reent;
  configASSERT(!xPortIsInsideInterrupt());
  if (scheduler_running()) {
    vTaskSuspendAll();
  }
}

void __env_unlock(struct _reent *reent) {
  (void)reent;
  if (scheduler_running()) {
    (void)xTaskResumeAll();
  }
}

void *_sbrk_r(struct _reent *reent, ptrdiff_t incr) {
  configASSERT(!xPortIsInsideInterrupt());
  configASSERT(!is_forbidden_rt_task());
  const bool locked = scheduler_running();
  if (locked) {
    vTaskSuspendAll();
  }

  char *const prev = g_heap_brk;
  const uintptr_t cur = (uintptr_t)prev;
  const uintptr_t base = (uintptr_t)&__ram_d1_heap_start__;
  const uintptr_t limit = (uintptr_t)&__ram_d1_heap_end__;

  bool ok = true;
  uintptr_t next = cur;
  if (incr >= 0) {
    const uintptr_t inc_u = (uintptr_t)incr;
    if (inc_u > (limit - cur)) {
      ok = false;
    } else {
      next = cur + inc_u;
    }
  } else {
    // 规避 incr == PTRDIFF_MIN 时有符号一元取负 UB。
    const uintptr_t dec_u = (uintptr_t)0U - (uintptr_t)incr;
    if (dec_u > (cur - base)) {
      ok = false;
    } else {
      next = cur - dec_u;
    }
  }

  if (!ok) {
    if (reent != NULL) {
      reent->_errno = ENOMEM;
    }
    if (locked) {
      (void)xTaskResumeAll();
    }
    return (void *)-1;
  }

  g_heap_brk = (char *)next;
  if (locked) {
    (void)xTaskResumeAll();
  }
  return prev;
}

void *sbrk(ptrdiff_t incr) {
  return _sbrk_r(_impure_ptr, incr);
}

void *_sbrk(ptrdiff_t incr) {
  return _sbrk_r(_impure_ptr, incr);
}

size_t xPortGetFreeHeapSize(void) {
  configASSERT(!xPortIsInsideInterrupt());
  const bool locked = scheduler_running();
  if (locked) {
    // 外层挂起调度覆盖 mallinfo() 与 g_heap_brk 采样（FreeRTOS 支持嵌套 suspend），
    // 确保 fordblks 与未分配尾空间来自同一堆快照。
    vTaskSuspendAll();
  }
  const struct mallinfo mi = mallinfo();
  const uintptr_t cur = (uintptr_t)g_heap_brk;
  const uintptr_t limit = (uintptr_t)&__ram_d1_heap_end__;
  const size_t unallocated = (limit > cur) ? (size_t)(limit - cur) : 0U;
  if (locked) {
    (void)xTaskResumeAll();
  }
  return (size_t)mi.fordblks + unallocated;
}

void vPortInitialiseBlocks(void) {
}

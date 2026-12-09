// W25Q64 boot read & runtime cache sync (dual-slot A/B, 2 sectors per slot).
#include "storage_boot.h"
#include "storage_projection.h"
#include "param_store_blob.h"
#include "w25q64.h"

#include <cstring>
#include <math.h>

#if defined(ARDUINO) || defined(STM32H7xx)
#include <STM32FreeRTOS.h>
#include <stm32h7xx_hal.h>

extern "C" void w25q64_delay_ms(uint32_t ms) {
  if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
    vTaskDelay(pdMS_TO_TICKS(ms == 0U ? 1U : ms));
  } else {
    HAL_Delay(ms);
  }
}

static inline void storage_crit_enter(void) {
  if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
    taskENTER_CRITICAL();
  }
}
static inline void storage_crit_exit(void) {
  if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
    taskEXIT_CRITICAL();
  }
}
static inline uint32_t storage_now_ms(void) {
  return HAL_GetTick();
}
#else
static inline void storage_crit_enter(void) {}
static inline void storage_crit_exit(void) {}
static uint32_t g_host_storage_tick_ms = 0U;
static inline uint32_t storage_now_ms(void) {
  return g_host_storage_tick_ms;
}
#endif

static constexpr uint32_t kAsyncEraseSectorTimeoutMs = 1500U;
static constexpr uint32_t kAsyncWritePageTimeoutMs = 100U;

static constexpr uint32_t kSlotBase[2] = {0U, 0x2000U};
static constexpr uint32_t kLegacySlotBBase = 0x1000U;
static uint32_t slot_base(uint8_t slot) { return kSlotBase[slot & 1U]; }

// 双缓冲存储启动/最新落盘投影：写侧（micro_ros_task）写非活动槽，校验通过后在临界区内
// 原子翻转索引并递增修订号，读侧（motor_rt_task prio 3）无竞争读取。
static motor_control_stored_params_t g_boot_records[2][PARAM_STORE_RECORD_COUNT];
static size_t g_boot_count[2] = {0U, 0U};
static volatile uint8_t g_boot_active_buf = 0U;
static volatile uint32_t g_boot_revision = 0U;

static uint8_t g_active_slot = 0U;
static uint32_t g_active_addr = 0U;
static uint32_t g_active_seq = 0U;
static bool g_storage_ready = false;

// 大尺寸临时读写/迁移缓冲属于低频存储路径，放回 RAM_D1 .bss，把 DTCM 留给硬实时内核。
alignas(8) static uint8_t g_blob_scratch[PARAM_STORE_BLOB_SIZE];
alignas(8) static uint8_t g_migrate_buf[PARAM_STORE_BLOB_SIZE_V2];

enum class AsyncPhase : uint8_t {
  kIdle = 0,
  kEraseSector0,
  kEraseSector1,
  kWritePages,
  kWaitLastPage,
  kDone,
  kFailed,
};

struct AsyncSaveCtx {
  AsyncPhase phase = AsyncPhase::kIdle;
  uint32_t token = 0U;
  uint32_t completed_token = 0U;
  storage_save_state_t completed_result = STORAGE_SAVE_IDLE;
  uint8_t target_slot = 0U;
  uint32_t target_base = 0U;
  uint32_t next_seq = 0U;
  uint32_t write_offset = 0U;
  uint32_t phase_start_ms = 0U;
};
static AsyncSaveCtx g_async_save;
static uint32_t g_next_save_token = 1U;

static void commit_boot_projection(const param_store_blob_t *blob) {
  const uint8_t next_buf = static_cast<uint8_t>(g_boot_active_buf ^ 1U);
  const size_t n = (blob != nullptr)
      ? storage_projection_blob_to_boot(
            blob, g_boot_records[next_buf], PARAM_STORE_RECORD_COUNT)
      : 0U;
  g_boot_count[next_buf] = n;
  storage_crit_enter();
  g_boot_active_buf = next_buf;
  g_boot_revision = g_boot_revision + 1U;
  storage_crit_exit();
}

static bool read_blob_at(uint32_t addr, uint8_t *buf,
    uint16_t *raw_version_out = nullptr) {
  if (w25q64_read(addr, buf, PARAM_STORE_BLOB_SIZE) != W25Q64_OK) {
    return false;
  }
  if (param_store_blob_validate(
      reinterpret_cast<const param_store_blob_t *>(buf))) {
    if (raw_version_out != nullptr) *raw_version_out = PARAM_STORE_VERSION;
    return true;
  }
  std::memcpy(g_migrate_buf, buf, PARAM_STORE_BLOB_SIZE_V2);
  if (param_store_blob_migrate_v2(g_migrate_buf, PARAM_STORE_BLOB_SIZE_V2, buf,
      PARAM_STORE_BLOB_SIZE) != nullptr &&
      param_store_blob_validate(
      reinterpret_cast<const param_store_blob_t *>(buf))) {
    if (raw_version_out != nullptr) *raw_version_out = PARAM_STORE_VERSION_V2;
    return true;
  }
  if (param_store_blob_migrate_v1(g_migrate_buf, PARAM_STORE_LEGACY_BLOB_SIZE,
      buf, PARAM_STORE_BLOB_SIZE) != nullptr &&
      param_store_blob_validate(
      reinterpret_cast<const param_store_blob_t *>(buf))) {
    if (raw_version_out != nullptr) *raw_version_out = PARAM_STORE_VERSION_LEGACY;
    return true;
  }
  return false;
}

static bool read_slot(uint8_t slot, uint8_t *buf,
    uint16_t *raw_version_out = nullptr) {
  return read_blob_at(slot_base(slot), buf, raw_version_out);
}

static void load_boot_params() {
  uint8_t *scratch = g_blob_scratch;
  uint16_t ver_a = 0U;
  const bool ok_a = read_slot(0U, scratch, &ver_a);
  const uint32_t seq_a =
      ok_a ? reinterpret_cast<const param_store_blob_t *>(scratch)->seq : 0U;
  uint16_t ver_b = 0U;
  const bool ok_b = read_slot(1U, scratch, &ver_b);
  const uint32_t seq_b =
      ok_b ? reinterpret_cast<const param_store_blob_t *>(scratch)->seq : 0U;

  // 仅当 slot 1 (0x2000) 无效且 slot 0 (0x0000) 为空或为旧单扇区 v1/v2 时，才探测
  // kLegacySlotBBase (0x1000)——v3 双扇区 blob 尾部落在 0x1000，绝不误把其当旧槽。
  if (!ok_b && (!ok_a || ver_a < PARAM_STORE_VERSION)) {
    uint16_t ver_leg_b = 0U;
    if (read_blob_at(kLegacySlotBBase, scratch, &ver_leg_b)) {
      const param_store_blob_t *leg_b =
          reinterpret_cast<const param_store_blob_t *>(scratch);
      if (!ok_a || (int32_t)(leg_b->seq - seq_a) > 0) {
        g_active_slot = 0U;
        g_active_addr = kLegacySlotBBase;
        g_active_seq = leg_b->seq;
        commit_boot_projection(leg_b);
        return;
      }
    }
  }

  bool use_b;
  if (ok_a && ok_b) {
    use_b = (int32_t)(seq_b - seq_a) > 0;
  } else if (ok_b) {
    use_b = true;
  } else if (ok_a) {
    use_b = false;
  } else {
    return;
  }
  if (!use_b && !read_slot(0U, scratch)) {
    if (!read_slot(1U, scratch)) {
      return;
    }
    use_b = true;
  }
  const param_store_blob_t *chosen =
      reinterpret_cast<const param_store_blob_t *>(scratch);
  g_active_slot = use_b ? 1U : 0U;
  g_active_addr = slot_base(g_active_slot);
  g_active_seq = chosen->seq;
  commit_boot_projection(chosen);
}

static bool prepare_save_blob(const motor_control_param_view_t *views,
    size_t count, uint8_t *target_slot_out, uint32_t *next_seq_out) {
  if (!g_storage_ready || (views == nullptr && count > 0U)) {
    return false;
  }
  param_store_blob_t *blob = nullptr;
  if (g_active_seq > 0U) {
    if (!read_blob_at(g_active_addr, g_blob_scratch)) {
      return false;
    }
    blob = reinterpret_cast<param_store_blob_t *>(g_blob_scratch);
  } else if (read_blob_at(g_active_addr, g_blob_scratch)) {
    blob = reinterpret_cast<param_store_blob_t *>(g_blob_scratch);
  } else {
    blob = param_store_blob_reset(g_blob_scratch, sizeof(g_blob_scratch));
  }
  if (blob == nullptr) {
    return false;
  }
  if (!storage_projection_apply_views_to_blob(blob, views, count)) {
    return false;
  }
  const uint32_t next_seq = g_active_seq + 1U;
  param_store_blob_finalize(blob, next_seq);
  *target_slot_out = static_cast<uint8_t>(g_active_slot ^ 1U);
  *next_seq_out = next_seq;
  return true;
}

static bool verify_and_commit_slot(uint8_t target_slot, uint32_t next_seq) {
  if (!read_slot(target_slot, g_blob_scratch)) {
    return false;
  }
  const param_store_blob_t *verified =
      reinterpret_cast<const param_store_blob_t *>(g_blob_scratch);
  if (verified->seq != next_seq) {
    return false;
  }
  g_active_slot = target_slot;
  g_active_addr = slot_base(target_slot);
  g_active_seq = next_seq;
  commit_boot_projection(verified);
  return true;
}

void storage_boot_load(void) {
  g_async_save = AsyncSaveCtx{};
  g_active_slot = 0U;
  g_active_addr = 0U;
  g_active_seq = 0U;
  commit_boot_projection(nullptr);
  g_storage_ready = (w25q64_init() == W25Q64_OK);
  if (g_storage_ready) load_boot_params();
}

const motor_control_stored_params_t *storage_boot_params(size_t *count) {
  storage_crit_enter();
  const uint8_t idx = g_boot_active_buf;
  const size_t n = g_boot_count[idx];
  storage_crit_exit();
  if (count != nullptr) *count = n;
  return g_boot_records[idx];
}

uint32_t storage_boot_params_revision(void) {
  return __atomic_load_n(&g_boot_revision, __ATOMIC_ACQUIRE);
}

bool storage_save_records(const motor_control_param_view_t *views, size_t count) {
  if (storage_save_is_busy()) {
    return false;
  }
  uint8_t target_slot = 0U;
  uint32_t next_seq = 0U;
  if (!prepare_save_blob(views, count, &target_slot, &next_seq)) {
    return false;
  }
  const uint32_t base = slot_base(target_slot);
  if (w25q64_erase_sector(base) != W25Q64_OK ||
      w25q64_erase_sector(base + W25Q64_SECTOR_SIZE) != W25Q64_OK ||
      w25q64_write(base, g_blob_scratch, PARAM_STORE_BLOB_SIZE) != W25Q64_OK) {
    return false;
  }
  return verify_and_commit_slot(target_slot, next_seq);
}

bool storage_save_is_busy(void) {
  return g_async_save.phase == AsyncPhase::kEraseSector0 ||
         g_async_save.phase == AsyncPhase::kEraseSector1 ||
         g_async_save.phase == AsyncPhase::kWritePages ||
         g_async_save.phase == AsyncPhase::kWaitLastPage;
}

bool storage_save_begin_token(const motor_control_param_view_t *views,
    size_t count, uint32_t *token_out) {
  if (storage_save_is_busy()) {
    return false;
  }
  uint8_t target_slot = 0U;
  uint32_t next_seq = 0U;
  if (!prepare_save_blob(views, count, &target_slot, &next_seq)) {
    return false;
  }
  bool busy = true;
  if (w25q64_is_busy(&busy) != W25Q64_OK || busy) {
    return false;
  }
  const uint32_t base = slot_base(target_slot);
  if (w25q64_erase_sector_start(base) != W25Q64_OK) {
    return false;
  }
  if (++g_next_save_token == 0U) {
    ++g_next_save_token;
  }
  g_async_save.token = g_next_save_token;
  g_async_save.target_slot = target_slot;
  g_async_save.target_base = base;
  g_async_save.next_seq = next_seq;
  g_async_save.write_offset = 0U;
  g_async_save.phase_start_ms = storage_now_ms();
  g_async_save.phase = AsyncPhase::kEraseSector0;
  if (token_out != nullptr) {
    *token_out = g_async_save.token;
  }
  return true;
}

bool storage_save_begin(const motor_control_param_view_t *views, size_t count) {
  return storage_save_begin_token(views, count, nullptr);
}

storage_save_state_t storage_save_poll(void) {
  if (!storage_save_is_busy()) {
    return STORAGE_SAVE_IDLE;
  }

  auto finish = [](storage_save_state_t result) {
    g_async_save.completed_token = g_async_save.token;
    g_async_save.completed_result = result;
    g_async_save.token = 0U;
    g_async_save.phase = AsyncPhase::kIdle;
    return result;
  };

  bool busy = true;
  if (w25q64_is_busy(&busy) != W25Q64_OK) {
    return finish(STORAGE_SAVE_FAILED);
  }
  if (busy) {
#if !defined(ARDUINO) && !defined(STM32H7xx)
    g_host_storage_tick_ms += 10U;
#endif
    const uint32_t limit_ms =
        (g_async_save.phase == AsyncPhase::kEraseSector0 ||
         g_async_save.phase == AsyncPhase::kEraseSector1)
            ? kAsyncEraseSectorTimeoutMs
            : kAsyncWritePageTimeoutMs;
    if (static_cast<uint32_t>(storage_now_ms() - g_async_save.phase_start_ms) >=
        limit_ms) {
      (void)w25q64_reset();
      return finish(STORAGE_SAVE_FAILED);
    }
    return STORAGE_SAVE_BUSY;
  }

  switch (g_async_save.phase) {
    case AsyncPhase::kEraseSector0:
      if (w25q64_erase_sector_start(
              g_async_save.target_base + W25Q64_SECTOR_SIZE) != W25Q64_OK) {
        return finish(STORAGE_SAVE_FAILED);
      }
      g_async_save.phase_start_ms = storage_now_ms();
      g_async_save.phase = AsyncPhase::kEraseSector1;
      return STORAGE_SAVE_BUSY;

    case AsyncPhase::kEraseSector1:
      g_async_save.write_offset = 0U;
      g_async_save.phase_start_ms = storage_now_ms();
      g_async_save.phase = AsyncPhase::kWritePages;
      // 紧接着发出首页编程，减少一拍空转。
      [[fallthrough]];

    case AsyncPhase::kWritePages: {
      const uint32_t offset = g_async_save.write_offset;
      const uint32_t addr = g_async_save.target_base + offset;
      const uint32_t page_rem = W25Q64_PAGE_SIZE - (addr % W25Q64_PAGE_SIZE);
      const uint32_t remaining = PARAM_STORE_BLOB_SIZE - offset;
      const uint32_t chunk = remaining < page_rem ? remaining : page_rem;
      if (w25q64_write_page_start(addr, g_blob_scratch + offset, chunk) !=
          W25Q64_OK) {
        return finish(STORAGE_SAVE_FAILED);
      }
      g_async_save.phase_start_ms = storage_now_ms();
      g_async_save.write_offset = offset + chunk;
      if (g_async_save.write_offset >= PARAM_STORE_BLOB_SIZE) {
        g_async_save.phase = AsyncPhase::kWaitLastPage;
      }
      return STORAGE_SAVE_BUSY;
    }

    case AsyncPhase::kWaitLastPage: {
      const bool ok = verify_and_commit_slot(
          g_async_save.target_slot, g_async_save.next_seq);
      return finish(ok ? STORAGE_SAVE_DONE : STORAGE_SAVE_FAILED);
    }

    default:
      return finish(STORAGE_SAVE_FAILED);
  }
}

void storage_save_service(void) {
  if (storage_save_is_busy()) {
    (void)storage_save_poll();
  }
}

storage_save_state_t storage_save_status(uint32_t token) {
  if (token == 0U) {
    return STORAGE_SAVE_IDLE;
  }
  if (storage_save_is_busy() && g_async_save.token == token) {
    return STORAGE_SAVE_BUSY;
  }
  if (g_async_save.completed_token == token) {
    return g_async_save.completed_result;
  }
  return STORAGE_SAVE_FAILED;
}

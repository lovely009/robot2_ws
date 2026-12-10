#include <array>
#include <cassert>
#include <cstring>
#include "storage_boot.h"
#include "param_store_blob.h"
#include "w25q64.h"

static std::array<uint8_t, 0x4000> flash;
static bool available = true;
static uint32_t fake_busy_polls = 0U;
static bool stuck_busy = false;
static uint32_t reset_count = 0U;

static uint32_t crc32_ieee(const uint8_t *data, size_t len) {
  uint32_t crc = 0xFFFFFFFFU;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 1U) ? ((crc >> 1U) ^ 0xEDB88320U) : (crc >> 1U);
    }
  }
  return ~crc;
}

extern "C" w25q64_status_t w25q64_init(void) {
  return available ? W25Q64_OK : W25Q64_ERROR_ID;
}
extern "C" w25q64_status_t w25q64_reset(void) {
  ++reset_count;
  stuck_busy = false;
  fake_busy_polls = 0U;
  return W25Q64_OK;
}
extern "C" w25q64_status_t w25q64_read(uint32_t address, uint8_t *out, uint32_t size) {
  if (address > flash.size() || size > flash.size() - address) return W25Q64_ERROR_ARGUMENT;
  std::memcpy(out, flash.data() + address, size);
  return W25Q64_OK;
}
extern "C" w25q64_status_t w25q64_erase_sector(uint32_t address) {
  if (!available) return W25Q64_ERROR_ID;
  if ((address & 0xfffU) != 0U || address + 0x1000U > flash.size()) return W25Q64_ERROR_ARGUMENT;
  std::memset(flash.data() + address, 0xff, 0x1000U);
  return W25Q64_OK;
}
extern "C" w25q64_status_t w25q64_write(uint32_t address, const uint8_t *data, uint32_t size) {
  if (!available) return W25Q64_ERROR_ID;
  if (address > flash.size() || size > flash.size() - address) return W25Q64_ERROR_ARGUMENT;
  for (uint32_t i = 0; i < size; ++i) flash[address + i] &= data[i];
  return W25Q64_OK;
}
extern "C" w25q64_status_t w25q64_is_busy(bool *busy_out) {
  if (!available) return W25Q64_ERROR_ID;
  if (stuck_busy) {
    *busy_out = true;
  } else if (fake_busy_polls > 0U) {
    --fake_busy_polls;
    *busy_out = true;
  } else {
    *busy_out = false;
  }
  return W25Q64_OK;
}
extern "C" w25q64_status_t w25q64_erase_sector_start(uint32_t address) {
  const auto rc = w25q64_erase_sector(address);
  if (rc == W25Q64_OK) fake_busy_polls = 2U;
  return rc;
}
extern "C" w25q64_status_t w25q64_write_page_start(uint32_t address, const uint8_t *data, uint32_t size) {
  const auto rc = w25q64_write(address, data, size);
  if (rc == W25Q64_OK) fake_busy_polls = 1U;
  return rc;
}

static void write_legacy_v2_slot(uint32_t address, uint32_t sequence, uint16_t motor_id, float kp) {
  struct LegacyV2Rec {
    uint32_t present;
    uint16_t motor_id;
    uint16_t device_raw_present;
    float kp, kd, pos_min, pos_max, vel_limit, torque_limit;
    uint32_t device_raw[4];
  };
  static_assert(sizeof(LegacyV2Rec) == PARAM_STORE_RECORD_SIZE_V2);
  struct LegacyV2Blob {
    uint32_t magic;
    uint16_t version;
    uint16_t header_size;
    uint32_t seq;
    uint32_t record_count;
    uint32_t crc32;
    uint32_t reserved[3];
    LegacyV2Rec records[PARAM_STORE_RECORD_COUNT];
  };
  static_assert(sizeof(LegacyV2Blob) == PARAM_STORE_BLOB_SIZE_V2);
  LegacyV2Blob blob{};
  blob.magic = PARAM_STORE_MAGIC;
  blob.version = PARAM_STORE_VERSION_V2;
  blob.header_size = PARAM_STORE_HEADER_SIZE;
  blob.seq = sequence;
  blob.record_count = PARAM_STORE_RECORD_COUNT;
  blob.records[0].motor_id = motor_id;
  blob.records[0].present = (1U << PARAM_FIELD_KP) | (1U << PARAM_FIELD_KD);
  blob.records[0].kp = kp;
  blob.records[0].kd = 1.0f;
  blob.crc32 = 0U;
  blob.crc32 = crc32_ieee(reinterpret_cast<const uint8_t *>(&blob), sizeof(blob));
  std::memcpy(flash.data() + address, &blob, sizeof(blob));
}
static void slot(uint32_t address, uint32_t sequence, uint32_t direction) {
  param_store_blob_t blob{};
  assert(param_store_blob_reset(&blob, sizeof(blob)));
  assert(param_store_blob_set_device_raw(&blob, 7, PARAM_DEVICE_SLOT_DIRECTION, direction));
  param_store_blob_finalize(&blob, sequence);
  std::memcpy(flash.data() + address, &blob, sizeof(blob));
}
static void expect_direction(uint32_t direction) {
  const auto before = flash;
  storage_boot_load();
  size_t count = 0;
  const auto *records = storage_boot_params(&count);
  assert(count == 1 && records[0].motor_id == 7);
  assert(records[0].device_raw[PARAM_DEVICE_SLOT_DIRECTION] == direction);
  assert(flash == before);
}
int main() {
  flash.fill(0xff);
  slot(0, 10, 0); slot(0x2000, 11, 1);
  expect_direction(1);
  flash[0x2000] ^= 1;
  expect_direction(0);
  flash.fill(0xff);
  slot(0, UINT32_MAX, 0); slot(0x2000, 1, 1);
  expect_direction(1);
  flash.fill(0xff);
  slot(0x1000, 3, 1);
  expect_direction(1);
  available = false;
  storage_boot_load();
  size_t count = 99;
  storage_boot_params(&count);
  assert(count == 0);

  // Test 37-motor W25 dual-slot save + boot load roundtrip
  available = true;
  flash.fill(0xff);
  storage_boot_load();
  std::array<motor_control_param_view_t, 37> views37{};
  for (uint16_t i = 0; i < 37; ++i) {
    views37[i].motor_id = static_cast<uint16_t>(i + 1U);
    views37[i].record_raw_present = (1U << PARAM_DEVICE_SLOT_DIRECTION) | (1U << PARAM_DEVICE_SLOT_VEL_LIMIT);
    views37[i].record_raw[PARAM_DEVICE_SLOT_DIRECTION] = i % 2U;
    views37[i].record_raw[PARAM_DEVICE_SLOT_VEL_LIMIT] = 1000U + i;
  }
  assert(storage_save_records(views37.data(), views37.size()));
  storage_boot_load();
  size_t loaded_count = 0;
  const auto *loaded = storage_boot_params(&loaded_count);
  assert(loaded_count == 37);
  assert(loaded[0].motor_id == 1 && loaded[36].motor_id == 37);
  assert(loaded[36].device_raw[PARAM_DEVICE_SLOT_VEL_LIMIT] == 1036U);

  // Offline motor preservation + record_si overlay + g_boot_count refresh on save
  flash.fill(0xff);
  storage_boot_load();
  std::array<motor_control_param_view_t, 2> both{};
  both[0].motor_id = 1;
  both[0].kp = 10.0f; both[0].kd = 1.0f;
  both[0].pos_min_rad = -1.0f; both[0].pos_max_rad = 1.0f;
  both[0].velocity_limit_rad_s = 2.0f; both[0].torque_limit_nm = 5.0f;
  both[0].record_raw_present = (1U << PARAM_DEVICE_SLOT_DIRECTION);
  both[0].record_raw[PARAM_DEVICE_SLOT_DIRECTION] = 1U;
  both[1].motor_id = 2;
  both[1].kp = 20.0f; both[1].kd = 2.0f;
  both[1].pos_min_rad = -2.0f; both[1].pos_max_rad = 2.0f;
  both[1].velocity_limit_rad_s = 3.0f; both[1].torque_limit_nm = 6.0f;
  assert(storage_save_records(both.data(), both.size()));

  // Save only motor 2 with record_si[VEL_LIMIT]; motor 1 must remain preserved.
  motor_control_param_view_t only_m2{};
  only_m2.motor_id = 2;
  only_m2.kp = 25.0f; only_m2.kd = 2.5f;
  only_m2.pos_min_rad = -2.0f; only_m2.pos_max_rad = 2.0f;
  only_m2.velocity_limit_rad_s = 99.0f;
  only_m2.torque_limit_nm = 6.0f;
  only_m2.record_raw_present = (1U << PARAM_DEVICE_SLOT_VEL_LIMIT);
  only_m2.record_raw[PARAM_DEVICE_SLOT_VEL_LIMIT] = 4444U;
  only_m2.record_si[PARAM_DEVICE_SLOT_VEL_LIMIT] = 4.5f;
  assert(storage_save_records(&only_m2, 1));

  storage_boot_load();
  size_t refreshed_count = 0;
  const auto *refreshed = storage_boot_params(&refreshed_count);
  assert(refreshed_count == 2);
  assert(refreshed[0].motor_id == 1 && refreshed[0].kp == 10.0f);
  assert(refreshed[0].device_raw[PARAM_DEVICE_SLOT_DIRECTION] == 1U);
  assert(refreshed[1].motor_id == 2 && refreshed[1].kp == 25.0f);
  assert(refreshed[1].velocity_limit_rad_s == 4.5f);
  assert(refreshed[1].device_raw[PARAM_DEVICE_SLOT_VEL_LIMIT] == 4444U);

  // Legacy 0x1000 blob save writes to 0x2000 without overwriting 0x1000,
  // and immediately refreshes double-buffered g_boot_records on verified commit.
  flash.fill(0xff);
  slot(0x1000, 5, 1);
  storage_boot_load();
  const uint32_t rev_before = storage_boot_params_revision();
  std::array<uint8_t, 0x1000> legacy_before{};
  std::memcpy(legacy_before.data(), flash.data() + 0x1000, legacy_before.size());
  assert(storage_save_records(&only_m2, 1));
  assert(std::memcmp(flash.data() + 0x1000, legacy_before.data(), legacy_before.size()) == 0);
  assert(storage_boot_params_revision() == rev_before + 1U);
  size_t merged_count = 0;
  const auto *merged_rec = storage_boot_params(&merged_count);
  assert(merged_count == 2);
  assert(merged_rec[0].motor_id == 7 && merged_rec[1].motor_id == 2);

  // Regression: v2 -> v3 upgrade where legacy slot A (0x0000, seq=10) AND
  // legacy slot B (0x1000, seq=11) are both valid must adopt newer slot B (0x1000)!
  flash.fill(0xff);
  write_legacy_v2_slot(0x0000, 10, 7, 12.0f);
  write_legacy_v2_slot(0x1000, 11, 7, 34.0f);
  storage_boot_load();
  size_t mig_count = 0;
  const auto *mig_rec = storage_boot_params(&mig_count);
  assert(mig_count == 1 && mig_rec[0].motor_id == 7 && mig_rec[0].kp == 34.0f);

  // Non-blocking async save FSM test via independent storage_save_service() + token status
  fake_busy_polls = 0U;
  uint32_t save_token = 0U;
  assert(storage_save_begin_token(&only_m2, 1, &save_token));
  assert(save_token != 0U);
  assert(storage_save_is_busy());
  assert(storage_save_status(save_token) == STORAGE_SAVE_BUSY);
  int guard = 0;
  while (storage_save_status(save_token) == STORAGE_SAVE_BUSY && guard++ < 500) {
    storage_save_service();
  }
  assert(storage_save_status(save_token) == STORAGE_SAVE_DONE);
  assert(!storage_save_is_busy());
  size_t async_count = 0;
  const auto *async_rec = storage_boot_params(&async_count);
  assert(async_count == 2 && async_rec[0].motor_id == 7 && async_rec[1].motor_id == 2);

  // Stuck SR1.BUSY must time out, reset flash, and return FSM to idle so future saves & DFU work.
  uint32_t stuck_token = 0U;
  reset_count = 0U;
  assert(storage_save_begin_token(&only_m2, 1, &stuck_token));
  stuck_busy = true;
  guard = 0;
  while (storage_save_status(stuck_token) == STORAGE_SAVE_BUSY && guard++ < 500) {
    storage_save_service();
  }
  assert(storage_save_status(stuck_token) == STORAGE_SAVE_FAILED);
  assert(!storage_save_is_busy());
  assert(reset_count == 1U);

  // Active-slot read failure aborts save without wiping flash or offline records.
  available = false;
  assert(!storage_save_records(&only_m2, 1));
}

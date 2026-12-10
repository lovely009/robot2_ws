#include "fault_record.h"

#include <stddef.h>

static uint32_t crc32_update(uint32_t crc, uint8_t byte) {
  crc ^= (uint32_t)byte;
  for (uint8_t bit = 0U; bit < 8U; ++bit) {
    crc = (crc & 1U) != 0U ? ((crc >> 1U) ^ 0xEDB88320UL) : (crc >> 1U);
  }
  return crc;
}

uint32_t boot_fault_record_crc32(const boot_fault_record_t *rec) {
  if (rec == NULL) {
    return 0U;
  }
  const uint8_t *bytes = (const uint8_t *)rec;
  const size_t len = offsetof(boot_fault_record_t, crc32);
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0U; i < len; ++i) {
    crc = crc32_update(crc, bytes[i]);
  }
  return crc ^ 0xFFFFFFFFUL;
}

void boot_fault_record_fill_detail(boot_fault_record_t *rec, const char *detail) {
  if (rec == NULL) {
    return;
  }
  for (size_t i = 0U; i < BOOT_FAULT_DETAIL_LEN; ++i) {
    rec->detail[i] = '\0';
  }
  if (detail == NULL) {
    return;
  }
  // 路径名只取 basename，确保有限 31 字节槽位保留最有用的文件名或任务名。
  const char *start = detail;
  for (const char *p = detail; *p != '\0'; ++p) {
    if (*p == '/' || *p == '\\') {
      start = p + 1;
    }
  }
  for (size_t i = 0U; i + 1U < BOOT_FAULT_DETAIL_LEN && start[i] != '\0'; ++i) {
    rec->detail[i] = start[i];
  }
}

void boot_fault_record_seal(boot_fault_record_t *rec) {
  if (rec == NULL) {
    return;
  }
  rec->magic = BOOT_FAULT_RECORD_MAGIC;
  rec->version = BOOT_FAULT_RECORD_VERSION;
  rec->crc32 = boot_fault_record_crc32(rec);
}

bool boot_fault_record_is_valid(const boot_fault_record_t *rec) {
  if (rec == NULL) {
    return false;
  }
  if (rec->magic != BOOT_FAULT_RECORD_MAGIC ||
      rec->version != BOOT_FAULT_RECORD_VERSION ||
      rec->fault_kind == BOOT_FAULT_NONE) {
    return false;
  }
  return rec->crc32 == boot_fault_record_crc32(rec);
}

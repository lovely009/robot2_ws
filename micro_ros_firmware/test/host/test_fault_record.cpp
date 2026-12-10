#include "fault_record.h"

#include <cassert>
#include <cstdio>
#include <cstring>

int main() {
  boot_fault_record_t rec{};
  assert(!boot_fault_record_is_valid(&rec));

  rec.fault_kind = BOOT_FAULT_MEMMANAGE;
  rec.line = 42U;
  rec.pc = 0x08012345UL;
  rec.lr = 0x00001234UL;
  rec.mmfar = 0x00000000UL;
  boot_fault_record_fill_detail(&rec, "/home/ly/robot2-dev/micro_ros_firmware/src/board/ram_d1_heap.c");
  assert(std::strcmp(rec.detail, "ram_d1_heap.c") == 0);

  boot_fault_record_seal(&rec);
  assert(boot_fault_record_is_valid(&rec));

  // 单比特篡改必须被 CRC32 拒绝。
  rec.pc ^= 0x1UL;
  assert(!boot_fault_record_is_valid(&rec));
  rec.pc ^= 0x1UL;
  assert(boot_fault_record_is_valid(&rec));

  // 超长任务名/文件名安全截断且保持 NUL 结尾。
  boot_fault_record_fill_detail(&rec, "abcdefghijklmnopqrstuvwxyz0123456789_extra");
  assert(rec.detail[BOOT_FAULT_DETAIL_LEN - 1U] == '\0');
  assert(std::strlen(rec.detail) == BOOT_FAULT_DETAIL_LEN - 1U);

  std::printf("test_fault_record: all passed\n");
  return 0;
}

#include <cassert>
#include <cstdint>

#include "dfu_trigger.h"

namespace {

void test_magic_validation() {
  assert(dfu_boot_magic_is_valid(DFU_BOOT_MAGIC_VALUE, ~DFU_BOOT_MAGIC_VALUE));
  assert(!dfu_boot_magic_is_valid(0ULL, 0ULL));
  assert(!dfu_boot_magic_is_valid(DFU_BOOT_MAGIC_VALUE, 0ULL));
  assert(!dfu_boot_magic_is_valid(DFU_BOOT_MAGIC_VALUE ^ 1ULL, ~DFU_BOOT_MAGIC_VALUE));
}

void test_touch_detector() {
  dfu_touch_detector_t det;
  dfu_touch_detector_init(&det);

  // DTR drop without prior 1200+DTR must not trigger.
  assert(!dfu_touch_detector_update(&det, 1200U, false));
  // Normal 115200 open/close must not trigger.
  assert(!dfu_touch_detector_update(&det, 115200U, true));
  assert(!dfu_touch_detector_update(&det, 115200U, false));

  // 1200 + DTR high arms, then DTR drop triggers once.
  assert(!dfu_touch_detector_update(&det, 1200U, true));
  assert(dfu_touch_detector_update(&det, 1200U, false));
  assert(!dfu_touch_detector_update(&det, 1200U, false));

  // Switching away from 1200 before DTR drop cancels arming.
  assert(!dfu_touch_detector_update(&det, 1200U, true));
  assert(!dfu_touch_detector_update(&det, 115200U, false));
  assert(!dfu_touch_detector_update(&det, 1200U, false));
}

void test_reboot_gate() {
  dfu_reboot_gate_t gate;
  dfu_reboot_gate_init(&gate);
  assert(!dfu_reboot_gate_is_pending(&gate));

  // Reject when motors are enabled.
  assert(!dfu_reboot_gate_request(&gate, 100U, 50U, true));
  assert(!dfu_reboot_gate_is_pending(&gate));

  // Accept when motors are disabled and honor delay.
  assert(dfu_reboot_gate_request(&gate, 100U, 150U, false));
  assert(dfu_reboot_gate_is_pending(&gate));
  assert(!dfu_reboot_gate_poll(&gate, 249U, false));
  assert(dfu_reboot_gate_is_pending(&gate));

  // Duplicate request with shorter deadline pulls deadline earlier.
  assert(dfu_reboot_gate_request(&gate, 200U, 20U, false));
  assert(dfu_reboot_gate_poll(&gate, 220U, false));
  assert(!dfu_reboot_gate_is_pending(&gate));

  // Motor enabled during delay aborts pending reboot.
  assert(dfu_reboot_gate_request(&gate, 300U, 100U, false));
  assert(!dfu_reboot_gate_poll(&gate, 350U, true));
  assert(!dfu_reboot_gate_is_pending(&gate));

  // uint32_t wrap-around handling.
  assert(dfu_reboot_gate_request(&gate, 0xFFFFFFE0U, 64U, false));
  assert(!dfu_reboot_gate_poll(&gate, 0xFFFFFFF0U, false));
  assert(dfu_reboot_gate_poll(&gate, 0x00000020U, false));
}

}  // namespace

int main() {
  test_magic_validation();
  test_touch_detector();
  test_reboot_gate();
  return 0;
}

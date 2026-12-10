#include "dfu_trigger.h"

#include <stddef.h>

bool dfu_boot_magic_is_valid(uint64_t magic0, uint64_t magic1) {
  return (magic0 == DFU_BOOT_MAGIC_VALUE) && (magic1 == ~DFU_BOOT_MAGIC_VALUE);
}

void dfu_touch_detector_init(dfu_touch_detector_t *det) {
  if (det == NULL) {
    return;
  }
  det->armed_at_1200 = false;
}

bool dfu_touch_detector_update(dfu_touch_detector_t *det, uint32_t baud, bool dtr) {
  if (det == NULL) {
    return false;
  }
  if (baud == DFU_TOUCH_BAUD_RATE) {
    if (dtr) {
      det->armed_at_1200 = true;
      return false;
    }
    if (det->armed_at_1200) {
      det->armed_at_1200 = false;
      return true;
    }
    return false;
  }
  det->armed_at_1200 = false;
  return false;
}

void dfu_reboot_gate_init(dfu_reboot_gate_t *gate) {
  if (gate == NULL) {
    return;
  }
  gate->pending = false;
  gate->deadline_ms = 0U;
}

bool dfu_reboot_gate_request(dfu_reboot_gate_t *gate, uint32_t now_ms,
                             uint32_t delay_ms, bool motors_enabled) {
  if (gate == NULL || motors_enabled) {
    return false;
  }
  const uint32_t target_ms = now_ms + delay_ms;
  if (gate->pending) {
    if ((int32_t)(target_ms - gate->deadline_ms) < 0) {
      gate->deadline_ms = target_ms;
    }
    return true;
  }
  gate->pending = true;
  gate->deadline_ms = target_ms;
  return true;
}

bool dfu_reboot_gate_poll(dfu_reboot_gate_t *gate, uint32_t now_ms,
                          bool motors_enabled) {
  if (gate == NULL || !gate->pending) {
    return false;
  }
  if (motors_enabled) {
    gate->pending = false;
    return false;
  }
  if ((int32_t)(now_ms - gate->deadline_ms) >= 0) {
    gate->pending = false;
    return true;
  }
  return false;
}

bool dfu_reboot_gate_is_pending(const dfu_reboot_gate_t *gate) {
  return (gate != NULL) && gate->pending;
}

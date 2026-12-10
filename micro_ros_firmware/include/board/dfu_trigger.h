// Pure-logic DFU boot magic, USB CDC 1200-bps touch detector, and motor-safe reboot gate.
#ifndef BOARD_DFU_TRIGGER_H
#define BOARD_DFU_TRIGGER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DFU_BOOT_MAGIC_VALUE 0x4446555F424F4F54ULL  // "DFU_BOOT"
#define DFU_TOUCH_BAUD_RATE 1200U

bool dfu_boot_magic_is_valid(uint64_t magic0, uint64_t magic1);

typedef struct {
  bool armed_at_1200;
} dfu_touch_detector_t;

void dfu_touch_detector_init(dfu_touch_detector_t *det);
bool dfu_touch_detector_update(dfu_touch_detector_t *det, uint32_t baud, bool dtr);

typedef struct {
  bool pending;
  uint32_t deadline_ms;
} dfu_reboot_gate_t;

void dfu_reboot_gate_init(dfu_reboot_gate_t *gate);
bool dfu_reboot_gate_request(dfu_reboot_gate_t *gate, uint32_t now_ms,
                             uint32_t delay_ms, bool motors_enabled);
bool dfu_reboot_gate_poll(dfu_reboot_gate_t *gate, uint32_t now_ms,
                          bool motors_enabled);
bool dfu_reboot_gate_is_pending(const dfu_reboot_gate_t *gate);

#ifdef __cplusplus
}
#endif

#endif  // BOARD_DFU_TRIGGER_H

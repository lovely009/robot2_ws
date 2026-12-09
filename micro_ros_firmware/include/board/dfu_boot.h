// STM32H723 USB DFU bootloader entry, 1200-bps CDC touch hook, and ROS reboot gate.
#ifndef BOARD_DFU_BOOT_H
#define BOARD_DFU_BOOT_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void dfu_boot_install_usb_hook(void);
bool dfu_boot_request_from_ros(const char **reason_out);
bool dfu_boot_is_reboot_pending(void);
void dfu_boot_poll_runtime(void);

#ifdef __cplusplus
}
#endif

#endif  // BOARD_DFU_BOOT_H

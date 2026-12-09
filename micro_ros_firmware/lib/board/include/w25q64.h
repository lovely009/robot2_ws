// W25Q64 NOR Flash 驱动（支持启动读与同步/分步非阻塞擦写）。
#ifndef W25Q64_H
#define W25Q64_H

#include <stdbool.h>
#include <stdint.h>

#include "w25q64_geometry.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  W25Q64_OK = 0,
  W25Q64_ERROR_ARGUMENT = -1,
  W25Q64_ERROR_HAL = -2,
  W25Q64_ERROR_TIMEOUT = -3,
  W25Q64_ERROR_ID = -4,
  W25Q64_ERROR_STATE = -5,
} w25q64_status_t;

#define W25Q64_JEDEC_ID 0xEF4017U

w25q64_status_t w25q64_init(void);
w25q64_status_t w25q64_reset(void);
uint32_t w25q64_read_id(void);
w25q64_status_t w25q64_read(uint32_t address, uint8_t *data, uint32_t size);
w25q64_status_t w25q64_erase_sector(uint32_t address);
w25q64_status_t w25q64_write(uint32_t address, const uint8_t *data, uint32_t size);
// 非阻塞分步擦写原语：供运行期异步保存状态机逐拍推进，不阻塞调用任务。
w25q64_status_t w25q64_is_busy(bool *busy_out);
w25q64_status_t w25q64_erase_sector_start(uint32_t address);
w25q64_status_t w25q64_write_page_start(uint32_t address, const uint8_t *data,
    uint32_t size);
#ifdef __cplusplus
}
#endif

#endif  // W25Q64_H

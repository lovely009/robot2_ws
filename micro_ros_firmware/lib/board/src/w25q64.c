// W25Q64 NOR Flash 驱动：识别、四线读取、以及同步/非阻塞分步扇区擦除与页编程。
#include "w25q64.h"
#include "octospi.h"

// octospi 层状态枚举与本层数值对齐：跨层返回值依赖等值，编译期锁死。
_Static_assert((int)W25Q64_ERROR_HAL == (int)OCTOSPI_ERROR_HAL,
    "W25Q64/octospi 错误码 HAL 必须等值");
_Static_assert((int)W25Q64_ERROR_TIMEOUT == (int)OCTOSPI_ERROR_TIMEOUT,
    "W25Q64/octospi 错误码 TIMEOUT 必须等值");
_Static_assert((int)W25Q64_ERROR_STATE == (int)OCTOSPI_ERROR_STATE,
    "W25Q64/octospi 错误码 STATE 必须等值");

#define W25Q64_CMD_ENABLE_RESET 0x66U
#define W25Q64_CMD_RESET_DEVICE 0x99U
#define W25Q64_CMD_READ_JEDEC_ID 0x9FU
#define W25Q64_CMD_WRITE_ENABLE 0x06U
#define W25Q64_CMD_PAGE_PROGRAM 0x02U
#define W25Q64_CMD_SECTOR_ERASE 0x20U
#define W25Q64_CMD_FAST_READ_QUAD_IO 0xEBU
#define W25Q64_CMD_READ_STATUS_REG1 0x05U
#define W25Q64_CMD_READ_STATUS_REG2 0x35U
#define W25Q64_CMD_WRITE_ENABLE_VSR 0x50U
#define W25Q64_CMD_WRITE_STATUS_REG2 0x31U
#define W25Q64_SR2_QE 0x02U

#define W25Q64_STATUS_BUSY 0x01U
#define W25Q64_HAL_TIMEOUT_MS 1000U

static w25q64_status_t w25q64_hal_status(const OSPI_HandleTypeDef *handle,
    HAL_StatusTypeDef status) {
  if (status == HAL_TIMEOUT ||
      (handle != NULL &&
      (HAL_OSPI_GetError(handle) & HAL_OSPI_ERROR_TIMEOUT) != 0U)) {
    return W25Q64_ERROR_TIMEOUT;
  }
  return W25Q64_ERROR_HAL;
}

static void w25q64_abort_if_busy(OSPI_HandleTypeDef *handle) {
  if (handle != NULL && handle->State != HAL_OSPI_STATE_READY) {
    (void)HAL_OSPI_Abort(handle);
  }
}

// HAL 状态 → 本层状态：超时单独成一类（上层据此区分可重试与否）。
static w25q64_status_t w25q64_map_status(OSPI_HandleTypeDef *handle,
    HAL_StatusTypeDef hal_status) {
  if (hal_status == HAL_OK) {
    return W25Q64_OK;
  }
  const w25q64_status_t mapped = w25q64_hal_status(handle, hal_status);
  w25q64_abort_if_busy(handle);
  return mapped;
}

// 下发一条常规命令（超时统一 W25Q64_HAL_TIMEOUT_MS），返回值已是本层状态。
static w25q64_status_t w25q64_send_command(OSPI_HandleTypeDef *handle,
    OSPI_RegularCmdTypeDef *command) {
  return w25q64_map_status(
      handle, HAL_OSPI_Command(handle, command, W25Q64_HAL_TIMEOUT_MS));
}

static OSPI_HandleTypeDef *w25q64_handle(void) {
  return octospi2_handle();
}

static void w25q64_command_init(OSPI_RegularCmdTypeDef *command,
    uint32_t instruction) {
  *command = (OSPI_RegularCmdTypeDef){0};
  command->OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
  command->FlashId = HAL_OSPI_FLASH_ID_1;
  command->Instruction = instruction;
  command->InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
  command->InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
  command->InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE;
  command->AddressMode = HAL_OSPI_ADDRESS_NONE;
  command->AddressSize = HAL_OSPI_ADDRESS_24_BITS;
  command->AddressDtrMode = HAL_OSPI_ADDRESS_DTR_DISABLE;
  command->AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
  command->AlternateBytesDtrMode = HAL_OSPI_ALTERNATE_BYTES_DTR_DISABLE;
  command->DataMode = HAL_OSPI_DATA_NONE;
  command->DataDtrMode = HAL_OSPI_DATA_DTR_DISABLE;
  command->DQSMode = HAL_OSPI_DQS_DISABLE;
  command->SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;
}

__attribute__((weak)) void w25q64_delay_ms(uint32_t ms) {
  HAL_Delay(ms);
}

w25q64_status_t w25q64_is_busy(bool *busy_out) {
  if (busy_out == NULL) {
    return W25Q64_ERROR_ARGUMENT;
  }
  OSPI_HandleTypeDef *handle = w25q64_handle();
  if (handle == NULL) {
    return W25Q64_ERROR_STATE;
  }
  OSPI_RegularCmdTypeDef command;
  w25q64_command_init(&command, W25Q64_CMD_READ_STATUS_REG1);
  command.DataMode = HAL_OSPI_DATA_1_LINE;
  command.NbData = 1U;
  w25q64_status_t status = w25q64_send_command(handle, &command);
  if (status != W25Q64_OK) {
    return status;
  }
  uint8_t sr1 = W25Q64_STATUS_BUSY;
  status = w25q64_map_status(
      handle, HAL_OSPI_Receive(handle, &sr1, W25Q64_HAL_TIMEOUT_MS));
  if (status != W25Q64_OK) {
    return status;
  }
  *busy_out = (sr1 & W25Q64_STATUS_BUSY) != 0U;
  return W25Q64_OK;
}

static w25q64_status_t w25q64_wait_ready(uint32_t timeout_ms) {
  const uint32_t start_ms = HAL_GetTick();
  for (;;) {
    bool busy = true;
    const w25q64_status_t status = w25q64_is_busy(&busy);
    if (status != W25Q64_OK) {
      return status;
    }
    if (!busy) {
      return W25Q64_OK;
    }
    if ((uint32_t)(HAL_GetTick() - start_ms) >= timeout_ms) {
      return W25Q64_ERROR_TIMEOUT;
    }
    w25q64_delay_ms(1U);
  }
}

w25q64_status_t w25q64_init(void) {
  w25q64_status_t status = octospi2_init();
  if (status != W25Q64_OK) {
    return status;
  }
  status = w25q64_reset();
  if (status != W25Q64_OK) {
    return status;
  }
  status = w25q64_wait_ready(W25Q64_HAL_TIMEOUT_MS);
  if (status != W25Q64_OK) {
    return status;
  }
  if (w25q64_read_id() != W25Q64_JEDEC_ID) {
    return W25Q64_ERROR_ID;
  }
  OSPI_HandleTypeDef *handle = w25q64_handle();
  if (handle == NULL) {
    return W25Q64_ERROR_STATE;
  }
  OSPI_RegularCmdTypeDef cmd;
  uint8_t sr2 = 0U;
  w25q64_command_init(&cmd, W25Q64_CMD_READ_STATUS_REG2);
  cmd.DataMode = HAL_OSPI_DATA_1_LINE;
  cmd.NbData = 1U;
  status = w25q64_send_command(handle, &cmd);
  if (status != W25Q64_OK) {
    return status;
  }
  status = w25q64_map_status(
      handle, HAL_OSPI_Receive(handle, &sr2, W25Q64_HAL_TIMEOUT_MS));
  if (status != W25Q64_OK) {
    return status;
  }
  if ((sr2 & W25Q64_SR2_QE) == 0U) {
    w25q64_command_init(&cmd, W25Q64_CMD_WRITE_ENABLE_VSR);
    status = w25q64_send_command(handle, &cmd);
    if (status != W25Q64_OK) {
      return status;
    }
    sr2 |= W25Q64_SR2_QE;
    w25q64_command_init(&cmd, W25Q64_CMD_WRITE_STATUS_REG2);
    cmd.DataMode = HAL_OSPI_DATA_1_LINE;
    cmd.NbData = 1U;
    status = w25q64_send_command(handle, &cmd);
    if (status != W25Q64_OK) {
      return status;
    }
    status = w25q64_map_status(
        handle, HAL_OSPI_Transmit(handle, &sr2, W25Q64_HAL_TIMEOUT_MS));
    if (status != W25Q64_OK) {
      return status;
    }
    w25q64_command_init(&cmd, W25Q64_CMD_READ_STATUS_REG2);
    cmd.DataMode = HAL_OSPI_DATA_1_LINE;
    cmd.NbData = 1U;
    sr2 = 0U;
    status = w25q64_send_command(handle, &cmd);
    if (status != W25Q64_OK) {
      return status;
    }
    status = w25q64_map_status(
        handle, HAL_OSPI_Receive(handle, &sr2, W25Q64_HAL_TIMEOUT_MS));
    if (status != W25Q64_OK) {
      return status;
    }
    if ((sr2 & W25Q64_SR2_QE) == 0U) {
      return W25Q64_ERROR_STATE;
    }
  }
  return W25Q64_OK;
}

w25q64_status_t w25q64_reset(void) {
  OSPI_HandleTypeDef *handle = w25q64_handle();
  if (handle == NULL) {
    return W25Q64_ERROR_STATE;
  }

  OSPI_RegularCmdTypeDef command;
  w25q64_command_init(&command, W25Q64_CMD_ENABLE_RESET);
  w25q64_status_t status = w25q64_send_command(handle, &command);
  if (status != W25Q64_OK) {
    return status;
  }
  w25q64_command_init(&command, W25Q64_CMD_RESET_DEVICE);
  status = w25q64_send_command(handle, &command);
  if (status != W25Q64_OK) {
    return status;
  }
  // W25Q64 tRST >= 30 us；通过可注入延时等待复位完成，调度器运行后不忙等。
  w25q64_delay_ms(1U);
  return W25Q64_OK;
}

uint32_t w25q64_read_id(void) {
  OSPI_HandleTypeDef *handle = w25q64_handle();
  if (handle == NULL) {
    return 0U;
  }

  OSPI_RegularCmdTypeDef command;
  w25q64_command_init(&command, W25Q64_CMD_READ_JEDEC_ID);
  command.DataMode = HAL_OSPI_DATA_1_LINE;
  command.NbData = 3U;
  if (HAL_OSPI_Command(handle, &command, W25Q64_HAL_TIMEOUT_MS) != HAL_OK) {
    w25q64_abort_if_busy(handle);
    return 0U;
  }
  uint8_t id[3] = {0};
  if (HAL_OSPI_Receive(handle, id, W25Q64_HAL_TIMEOUT_MS) != HAL_OK) {
    w25q64_abort_if_busy(handle);
    return 0U;
  }
  return ((uint32_t)id[0] << 16U) | ((uint32_t)id[1] << 8U) | id[2];
}

w25q64_status_t w25q64_read(uint32_t address, uint8_t *data, uint32_t size) {
  if (data == NULL && size != 0U) {
    return W25Q64_ERROR_ARGUMENT;
  }
  if (!w25q64_range_valid(address, size)) {
    return W25Q64_ERROR_ARGUMENT;
  }
  if (size == 0U) {
    return W25Q64_OK;
  }

  OSPI_HandleTypeDef *handle = w25q64_handle();
  if (handle == NULL) {
    return W25Q64_ERROR_STATE;
  }
  OSPI_RegularCmdTypeDef command;
  w25q64_command_init(&command, W25Q64_CMD_FAST_READ_QUAD_IO);
  command.Address = address;
  command.AddressMode = HAL_OSPI_ADDRESS_4_LINES;
  command.AlternateBytes = 0xFFU;
  command.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_4_LINES;
  command.AlternateBytesSize = HAL_OSPI_ALTERNATE_BYTES_8_BITS;
  command.DataMode = HAL_OSPI_DATA_4_LINES;
  command.NbData = size;
  command.DummyCycles = 4U;
  w25q64_status_t status = w25q64_send_command(handle, &command);
  if (status != W25Q64_OK) {
    return status;
  }
  return w25q64_map_status(
      handle, HAL_OSPI_Receive(handle, data, W25Q64_HAL_TIMEOUT_MS));
}

static w25q64_status_t w25q64_write_enable(OSPI_HandleTypeDef *handle) {
  OSPI_RegularCmdTypeDef command;
  w25q64_command_init(&command, W25Q64_CMD_WRITE_ENABLE);
  return w25q64_send_command(handle, &command);
}

w25q64_status_t w25q64_erase_sector_start(uint32_t address) {
  if ((address % W25Q64_SECTOR_SIZE) != 0U ||
      !w25q64_range_valid(address, W25Q64_SECTOR_SIZE)) {
    return W25Q64_ERROR_ARGUMENT;
  }
  OSPI_HandleTypeDef *handle = w25q64_handle();
  if (handle == NULL) {
    return W25Q64_ERROR_STATE;
  }
  w25q64_status_t status = w25q64_write_enable(handle);
  if (status != W25Q64_OK) {
    return status;
  }
  OSPI_RegularCmdTypeDef command;
  w25q64_command_init(&command, W25Q64_CMD_SECTOR_ERASE);
  command.Address = address;
  command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
  return w25q64_send_command(handle, &command);
}

w25q64_status_t w25q64_write_page_start(uint32_t address, const uint8_t *data,
    uint32_t size) {
  if (data == NULL && size != 0U) {
    return W25Q64_ERROR_ARGUMENT;
  }
  if (size == 0U) {
    return W25Q64_OK;
  }
  const uint32_t page_rem = W25Q64_PAGE_SIZE - (address % W25Q64_PAGE_SIZE);
  if (size > page_rem || !w25q64_range_valid(address, size)) {
    return W25Q64_ERROR_ARGUMENT;
  }
  OSPI_HandleTypeDef *handle = w25q64_handle();
  if (handle == NULL) {
    return W25Q64_ERROR_STATE;
  }
  w25q64_status_t status = w25q64_write_enable(handle);
  if (status != W25Q64_OK) {
    return status;
  }
  OSPI_RegularCmdTypeDef command;
  w25q64_command_init(&command, W25Q64_CMD_PAGE_PROGRAM);
  command.Address = address;
  command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
  command.DataMode = HAL_OSPI_DATA_1_LINE;
  command.NbData = size;
  status = w25q64_send_command(handle, &command);
  if (status != W25Q64_OK) {
    return status;
  }
  return w25q64_map_status(
      handle, HAL_OSPI_Transmit(handle, (uint8_t *)data, W25Q64_HAL_TIMEOUT_MS));
}

w25q64_status_t w25q64_erase_sector(uint32_t address) {
  w25q64_status_t status = w25q64_wait_ready(W25Q64_HAL_TIMEOUT_MS);
  if (status != W25Q64_OK) {
    return status;
  }
  status = w25q64_erase_sector_start(address);
  if (status != W25Q64_OK) {
    return status;
  }
  return w25q64_wait_ready(W25Q64_HAL_TIMEOUT_MS);
}

w25q64_status_t w25q64_write(uint32_t address, const uint8_t *data, uint32_t size) {
  if (data == NULL && size != 0U) {
    return W25Q64_ERROR_ARGUMENT;
  }
  if (!w25q64_range_valid(address, size)) {
    return W25Q64_ERROR_ARGUMENT;
  }
  if (size == 0U) {
    return W25Q64_OK;
  }
  uint32_t offset = 0U;
  while (offset < size) {
    const uint32_t addr = address + offset;
    const uint32_t page_rem = W25Q64_PAGE_SIZE - (addr % W25Q64_PAGE_SIZE);
    const uint32_t chunk = (size - offset) < page_rem ? (size - offset) : page_rem;
    w25q64_status_t status = w25q64_wait_ready(W25Q64_HAL_TIMEOUT_MS);
    if (status != W25Q64_OK) {
      return status;
    }
    status = w25q64_write_page_start(addr, data + offset, chunk);
    if (status != W25Q64_OK) {
      return status;
    }
    status = w25q64_wait_ready(W25Q64_HAL_TIMEOUT_MS);
    if (status != W25Q64_OK) {
      return status;
    }
    offset += chunk;
  }
  return W25Q64_OK;
}

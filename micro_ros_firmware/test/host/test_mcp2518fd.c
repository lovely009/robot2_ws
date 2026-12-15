// SPI 对端替身只模拟芯片寄存器和 FIFO。初始化、帧编解码及错误处理均跑实际驱动。
#include "can4_spi.h"
#include "mcp2518fd.h"
#include <assert.h>
#include <string.h>

static uint8_t chip[4096];
static bool connected, int_connected = true, int_stuck_low;
static unsigned corrupt_read_count = 0U;
static int drop_write_crc_addr = -1; // >=0 时模拟该地址一次 MOSI WRITE_CRC 校验失败（芯片拒绝落盘）
static bool unplug_on_ram_write, brownout_latched;
static bool power_on = true;
static bool ext_power_read_ok = true;
static bool fail_spi_once = false;
static bool fail_spi_write_once = false;
static bool spi_init_ok = true;
static bool nack_mode = false;
static bool freset_ignored = false;
static bool bus_off_on_tx_ua = false;
static unsigned freset_delay_polls = 0U;
static uint32_t ext_power_mv = 24000U;
enum { SIM_TX_SLOTS = 8U, SIM_RX_SLOTS = 20U };
static unsigned resets, normal_tx, tx_pending, fresets, rx_pending, power_off_count, power_on_count, spi_transfers, spi_inits;
static uint32_t init_delay_ms_total;

static void put32(unsigned reg, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) chip[reg + i] = value >> (8 * i);
}

static unsigned fifo_ua(unsigned reg) {
  return chip[reg] | ((unsigned)chip[reg + 1] << 8);
}

static void reset_fifos(void) {
  put32(0x64, 0);
  put32(0x70, SIM_TX_SLOTS * 72U);
  tx_pending = 0;
  rx_pending = 0;
  chip[0x5d] &= ~4U;
  chip[0x60] = 5U; // TFNRFNIF (bit0) | TFERFFIF (bit2, TX FIFO empty)
  chip[0x6c] = 0;
}

static void set_trec(uint8_t tec, bool txbp, bool txbo) {
  uint32_t v = ((uint32_t)tec << 8U) | (txbp ? (1U << 20U) : 0U) | (txbo ? (1U << 21U) : 0U);
  put32(0x34, v);
}

static void latch_bus_off(void) {
  chip[0x3e] |= 0x80U;
}

// 微芯 CRC-16 的逐位参考算法（多项式 x^16+x^15+x^2+1）。
static uint16_t crc(const uint8_t *bytes, unsigned size) {
  unsigned value = 0xffff;
  for (unsigned i = 0; i < size; ++i) {
    for (unsigned mask = 128; mask; mask >>= 1) {
      bool feedback = !!(value & 0x8000) != !!(bytes[i] & mask);
      value <<= 1;
      if (feedback) value ^= 0x8005;
    }
  }
  return value;
}

static void reset_registers(void) {
  memset(chip, 0, sizeof(chip));
  chip[2] = 4U << 5;
  chip[3] = 4U;
  put32(0xe00, 0x460); // OSCRDY、CLKODIV
  chip[0xe14] = 0x01;
  reset_fifos();
}

bool can4_spi_init(void) { ++spi_inits; return spi_init_ok; }
void can4_spi_power_set(bool on) {
  if (!on) {
    if (power_on) ++power_off_count;
    power_on = false;
  } else {
    if (!power_on) {
      ++power_on_count;
      brownout_latched = false;
    }
    power_on = true;
  }
}
bool can4_ext_power_mv(uint32_t *out_mv) {
  if (!out_mv || !ext_power_read_ok) return false;
  *out_mv = ext_power_mv;
  return true;
}
void can4_init_delay_ms(uint32_t ms) { init_delay_ms_total += ms; }
bool can4_irq_asserted(void) {
  return int_stuck_low || (int_connected && (chip[0x6c] & 9U) &&
      (chip[0x68] & 1U) && (chip[0x1e] & 2U));
}

bool can4_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t length, bool may_block) {
  ++spi_transfers;
  unsigned addr = ((tx[0] & 15U) << 8) | tx[1];
  assert(length <= CAN4_SPI_MAX_BYTES);
  assert(may_block == (tx[0] >> 4 == 11 && addr >= 0x400 && addr < 0xc00));
  memset(rx, 0xff, length);
  if (fail_spi_once) {
    fail_spi_once = false;
    return false;
  }
  if (!connected || !power_on || brownout_latched) return true; // 拔掉/欠压锁死时 H7 传输仍返回 true但读回 0xFF
  switch (tx[0] >> 4) {
  case 0:
    assert(length == 2 && addr == 0 && (chip[2] >> 5) == 4);
    ++resets;
    reset_registers();
    return true;
  case 10: {
    // WRITE_CRC (0xA0): byte 2 对 RAM 为 32 位字数，对 SFR 为字节数；末尾 2 字节大端 CRC16。
    const bool is_ram = addr >= 0x400U && addr < 0xc00U;
    const unsigned size = is_ram ? 4U * tx[2] : tx[2];
    assert(size > 0U && length == size + 5U && addr + size <= sizeof(chip));
    const uint16_t expected_crc = crc(tx, size + 3U);
    const uint16_t actual_crc = ((uint16_t)tx[size + 3U] << 8) | tx[size + 4U];
    assert(actual_crc == expected_crc);
    if (is_ram && fail_spi_write_once) {
      fail_spi_write_once = false;
      return false;
    }
    if (is_ram && unplug_on_ram_write) {
      connected = false;
      return true;
    }
    if (drop_write_crc_addr >= 0 && (unsigned)drop_write_crc_addr == addr) {
      drop_write_crc_addr = -1;
      return true; // 模拟 MOSI 位翻转导致芯片拒绝落盘
    }
    const uint8_t *payload = tx + 3;
    memcpy(chip + addr, payload, size);
    if (addr <= 3 && addr + size > 3) {
      chip[2] = (chip[2] & 31U) | ((chip[3] & 7U) << 5);
      if ((chip[3] & 7U) == 4) reset_fifos();
    }
    if (addr == 0x5d && (payload[0] & 4U) != 0U) {
      if (!freset_ignored && freset_delay_polls == 0U) {
        tx_pending = 0;
        chip[0x5d] &= ~4U; // 硬件自清 FRESET
        chip[0x60] = 5U;   // FIFO 可用且空
        put32(0x64, 0);
        ++fresets;
      }
      // freset_ignored 或 freset_delay_polls > 0 时保留 chip[0x5d] bit2=1 模拟异步未完成/卡死
    }
    if (addr == 0x5d && (payload[0] & 3U) == 3U) {
      unsigned head = fifo_ua(0x64);
      if ((chip[2] >> 5) == 2) {
        assert(chip[0x1d0] == 0x82);
        assert(chip[0x404 + head] == 0xcf); // 64 字节 FD+BRS；启动回环必须覆盖长写和长读
        memcpy(chip + 0x400 + fifo_ua(0x70), chip + 0x400 + head, 72);
        rx_pending = 1;
        chip[0x6c] |= 1;
      } else {
        assert((chip[2] >> 5) == 0);
        if (nack_mode) {
          ++tx_pending;
          chip[0x60] &= ~4U; // FIFO 非空（TFERFFIF=0）
          if (tx_pending >= SIM_TX_SLOTS) chip[0x60] &= ~1U;
        } else {
          ++normal_tx;
        }
      }
      if (bus_off_on_tx_ua) {
        // 模拟 UINC 后恰逢 Bus-Off 导致硬件清空/变动 TX FIFO UA，同时置 TXBO 与 TXBOERR。
        bus_off_on_tx_ua = false;
        put32(0x64, 0x90U); // 与 expected 不一致，但 SPI 正常
        set_trec(255U, true, true);
        latch_bus_off();
      } else {
        put32(0x64, (head + 72U) % (SIM_TX_SLOTS * 72U));
      }
    }
    if (addr == 0x6c && rx_pending) chip[0x6c] |= 1;
    if (addr == 0x69 && (payload[0] & 1U)) {
      assert(rx_pending);
      put32(0x70, SIM_TX_SLOTS * 72U +
          (fifo_ua(0x70) - SIM_TX_SLOTS * 72U + 72U) % (SIM_RX_SLOTS * 72U));
      if (--rx_pending == 0) chip[0x6c] &= ~1U;
    }
    return true;
  }
  case 11: {
    unsigned size = (addr >= 0x400 && addr < 0xc00) ? 4U * tx[2] : tx[2];
    assert(length == size + 5 && addr + size <= sizeof(chip));
    // 模拟 FRESET 跨拍自清：读取 CiFIFOCON1(0x05C) 时推进延迟计数，归零时清 FRESET 且清空 FIFO。
    if (addr == 0x5c && (chip[0x5d] & 4U) != 0U && !freset_ignored && freset_delay_polls > 0U) {
      if (--freset_delay_polls == 0U) {
        tx_pending = 0U;
        chip[0x5d] &= ~4U;
        chip[0x60] = 5U;
        put32(0x64, 0);
        ++fresets;
      }
    }
    memcpy(rx, tx, 3);
    memcpy(rx + 3, chip + addr, size);
    uint16_t expected = crc(rx, size + 3);
    rx[size + 3] = expected >> 8;
    const bool corrupt = corrupt_read_count > 0U;
    if (corrupt) --corrupt_read_count;
    rx[size + 4] = expected ^ (corrupt ? 1U : 0U);
    return true;
  }
  default: assert(false); return false;
  }
}

int main(void) {
  reset_registers();
  assert(!mcp2518fd_init() && !mcp2518fd_ready());
  connected = true;
  chip[2] = 0; // 只复位了 MCU，外部控制器仍处在正常模式
  corrupt_read_count = 1U;
  assert(mcp2518fd_init() && resets == 1 && normal_tx == 0);
  assert(mcp2518fd_ready() && (chip[2] >> 5) == 0);
  assert(chip[6] == 30 && chip[5] == 7 && chip[10] == 4 && chip[9] == 1);
  can_tx_frame_t frame = {.can_id = 0x1abcdef1, .is_extended = true,
                          .is_fd = true, .is_brs = true, .size = 64};
  for (unsigned i = 0; i < sizeof(frame.data); ++i) frame.data[i] = 0xf0 ^ i;
  assert(mcp2518fd_transmit(&frame, 15) && normal_tx == 1);
  uint32_t id = (frame.can_id >> 18) | ((frame.can_id & 0x3ffffU) << 11);
  for (unsigned i = 0; i < 4; ++i) assert(chip[0x400 + i] == (uint8_t)(id >> (8 * i)));
  assert(chip[0x404] == 0xdf && !memcmp(chip + 0x408, frame.data, 64));
  can_rx_ring_t ring;
  can_rx_ring_init(&ring);
  for (unsigned n = 1; n < 8; ++n) {
    if (n == 5U) mcp2518fd_drain(&ring, 122); // 15MHz 空闲拍预算 560B 容纳 5 帧 64B(525B)，跨拍续发完成 8 槽回绕
    frame.data[0] = n;
    assert(mcp2518fd_transmit(&frame, 15) && chip[0x408 + n * 72] == n);
  }
  assert(fifo_ua(0x64) == 0);
  chip[0x60] = 0;
  assert(!mcp2518fd_transmit(&frame, 15) && normal_tx == 8 && mcp2518fd_ready());

  const unsigned slot = 0x400 + 8 * 72;
  put32(slot, 0x456);
  put32(slot + 4, 0xc9); // 标准 CAN FD + BRS、12 字节
  memcpy(chip + slot + 8, frame.data, 12);
  rx_pending = 1;
  chip[0x6c] = 9; // 非空且曾溢出
  mcp2518fd_drain(&ring, 123);
  can_rx_frame_t received;
  assert(can_rx_ring_pop(&ring, &received, 1) == 1);
  assert(received.bus_index == 3 && received.can_id == 0x456 && received.rx_tick_ms == 123);
  assert(received.dlc == 12 && received.is_fd && received.is_brs && !received.is_extended);
  assert(!memcmp(received.data, frame.data, 12) && mcp2518fd_rx_overflows() == 1);
  // 末槽 RTR 后紧跟首槽的有效帧，两者同拍消费。
  put32(0x70, (SIM_TX_SLOTS + SIM_RX_SLOTS - 1U) * 72U);
  chip[slot + (SIM_RX_SLOTS - 1U) * 72U + 4] = 0x28;
  rx_pending = 2;
  chip[0x6c] = 1;
  mcp2518fd_drain(&ring, 124);
  assert((chip[0x6c] & 1U) == 0 && can_rx_ring_pop(&ring, &received, 1) == 1);
  assert(received.can_id == 0x456 && received.rx_tick_ms == 124);
  chip[0x60] = 1;
  unplug_on_ram_write = true;
  assert(!mcp2518fd_transmit(&frame, 15) && !mcp2518fd_ready() && normal_tx == 8);
  unplug_on_ram_write = false;
  connected = true;
  int_connected = false;
  assert(!mcp2518fd_init() && !mcp2518fd_ready() && normal_tx == 8);
  int_stuck_low = true;
  assert(!mcp2518fd_init() && !mcp2518fd_ready());

  // 1) 开机未上电失败后，后续上电通过非阻塞 drain() 自动重初始化恢复上线。
  int_stuck_low = false;
  int_connected = true;
  connected = false;
  assert(!mcp2518fd_init() && !mcp2518fd_ready());
  connected = true;
  chip[2] = 4U << 5;
  uint32_t t = 100U;
  mcp2518fd_drain(&ring, t); // arm backoff
  for (int i = 0; i < 60 && !mcp2518fd_ready(); ++i) {
    t += 50U;
    mcp2518fd_drain(&ring, t);
  }
  assert(mcp2518fd_ready() && mcp2518fd_transmit(&frame, 15));

  // 2) 模拟欠压锁死（SPI 读全 0xFF 直到 PC15 硬断电再上电）：连续软件重试失败后触发 power cycle 并恢复。
  brownout_latched = true;
  unsigned prev_off = power_off_count, prev_on = power_on_count;
  t += 600U;
  mcp2518fd_drain(&ring, t); // 触发 HEALTH_CHECK 发现 CRC/SPI 错误
  assert(!mcp2518fd_ready());
  for (int i = 0; i < 120 && !mcp2518fd_ready(); ++i) {
    t += 100U;
    mcp2518fd_drain(&ring, t);
  }
  assert(mcp2518fd_ready() && power_off_count > prev_off && power_on_count > prev_on && power_on);

  // 3) 静默掉电（模块被意外复位回 CONFIG 模式）：周期巡检发现后自动恢复 NORMAL。
  chip[2] = 4U << 5;
  t += 600U;
  mcp2518fd_drain(&ring, t);
  assert(!mcp2518fd_ready());
  for (int i = 0; i < 60 && !mcp2518fd_ready(); ++i) {
    t += 100U;
    mcp2518fd_drain(&ring, t);
  }
  assert(mcp2518fd_ready() && (chip[2] >> 5) == 0);

  // 4) 运行期 TX FIFO1 卡死（连续 8 次满且持续 >=500ms）：自动触发软件重初始化恢复。
  chip[0x60] = 0;
  for (int i = 0; i < 8; ++i) assert(!mcp2518fd_transmit(&frame, 15));
  t += 10U;
  mcp2518fd_drain(&ring, t); // 记录卡死起点
  assert(mcp2518fd_ready());
  t += 600U;
  mcp2518fd_drain(&ring, t); // 超过 500ms 触发重初始化
  assert(!mcp2518fd_ready());
  for (int i = 0; i < 60 && !mcp2518fd_ready(); ++i) {
    t += 100U;
    mcp2518fd_drain(&ring, t);
  }
  assert(mcp2518fd_ready() && (chip[0x60] & 1U) == 1U && mcp2518fd_transmit(&frame, 15));

  // 5) 仅 USB 供电开机（VCC_IN=0）：不使能 PC15、不初始化 SPI、不发 SPI，轮询数秒仍保持静默；滞回区间 7V 不误触发。
  ext_power_mv = 0U;
  unsigned prev_spi = spi_transfers, prev_spi_inits = spi_inits;
  prev_on = power_on_count;
  assert(!mcp2518fd_init() && !mcp2518fd_ready() && !power_on);
  assert(spi_transfers == prev_spi && spi_inits == prev_spi_inits && power_on_count == prev_on);
  for (int i = 0; i < 30; ++i) {
    t += 100U;
    mcp2518fd_drain(&ring, t);
  }
  assert(!mcp2518fd_ready() && !power_on && spi_transfers == prev_spi &&
         spi_inits == prev_spi_inits && power_on_count == prev_on);
  ext_power_mv = 7000U; // 低于 CAN4_EXT_POWER_ON_MV(8000)，保持关闭
  t += 250U;
  mcp2518fd_drain(&ring, t);
  assert(!mcp2518fd_ready() && !power_on && spi_transfers == prev_spi &&
         spi_inits == prev_spi_inits && power_on_count == prev_on);

  // 5b) 模拟 USB 枚举期间插入外接电源：power_on 初始为 false，mcp2518fd_init() 使能 PC15、等待稳定时间再初始化上线。
  ext_power_mv = 24000U;
  uint32_t prev_delay = init_delay_ms_total;
  prev_on = power_on_count;
  assert(mcp2518fd_init() && mcp2518fd_ready() && power_on);
  assert(power_on_count == prev_on + 1U && init_delay_ms_total >= prev_delay + 30U);
  // 复位回仅 USB 无电状态以测场景 6（运行期插电热恢复）
  ext_power_mv = 0U;
  assert(!mcp2518fd_init() && !mcp2518fd_ready() && !power_on);
  prev_on = power_on_count;

  // 6) 运行中插上外接电源（24V）：使能 PC15 并完成非阻塞重初始化上线。
  ext_power_mv = 24000U;
  for (int i = 0; i < 40 && !mcp2518fd_ready(); ++i) {
    t += 50U;
    mcp2518fd_drain(&ring, t);
  }
  assert(mcp2518fd_ready() && power_on && power_on_count == prev_on + 1U && mcp2518fd_transmit(&frame, 15));

  // 7) 在线运行中拔掉外接电源：7V、单次 0V 毛刺或 ADC 读失败均不误断电；连续 2 次 <6.5V 才断电释放引脚。
  ext_power_mv = 7000U;
  t += 250U;
  mcp2518fd_drain(&ring, t);
  assert(mcp2518fd_ready() && power_on);
  ext_power_mv = 0U;
  t += 250U;
  mcp2518fd_drain(&ring, t); // 第 1 次低电压样本，消抖保持在线
  assert(mcp2518fd_ready() && power_on);
  ext_power_read_ok = false;
  t += 250U;
  mcp2518fd_drain(&ring, t); // ADC 采样异常保持当前电源态
  assert(mcp2518fd_ready() && power_on);
  ext_power_read_ok = true;
  ext_power_mv = 24000U;
  t += 250U;
  mcp2518fd_drain(&ring, t); // 电压恢复，清零低电压计数
  assert(mcp2518fd_ready() && power_on);
  ext_power_mv = 0U;
  t += 250U;
  mcp2518fd_drain(&ring, t); // 再次第 1 次低电压
  assert(mcp2518fd_ready() && power_on);
  t += 250U;
  mcp2518fd_drain(&ring, t); // 连续第 2 次低电压，确认断电
  assert(!mcp2518fd_ready() && !power_on);
  prev_spi = spi_transfers;
  prev_on = power_on_count;
  for (int i = 0; i < 30; ++i) {
    t += 100U;
    mcp2518fd_drain(&ring, t);
  }
  assert(!mcp2518fd_ready() && !power_on && spi_transfers == prev_spi && power_on_count == prev_on);

  // 8) 欠压重试进入 R_POWER_OFF 期间拔掉外接电源：等待到期后不得重新拉高 PC15。
  ext_power_mv = 24000U;
  for (int i = 0; i < 40 && !mcp2518fd_ready(); ++i) {
    t += 50U;
    mcp2518fd_drain(&ring, t);
  }
  assert(mcp2518fd_ready() && power_on);
  brownout_latched = true;
  prev_off = power_off_count;
  t += 600U;
  mcp2518fd_drain(&ring, t); // 触发健康检查失败进入离线重试
  assert(!mcp2518fd_ready());
  // 推进状态机直至进入 R_POWER_OFF（power_on 刚被拉低）
  for (int i = 0; i < 120 && power_off_count == prev_off; ++i) {
    t += 50U;
    mcp2518fd_drain(&ring, t);
  }
  assert(power_off_count == prev_off + 1U && !power_on);
  // 在 POWER_OFF_MS(60ms) 到期前拔掉外接电源，随后推进超过 60ms 及更长时间
  ext_power_mv = 0U;
  prev_on = power_on_count;
  for (int i = 0; i < 40; ++i) {
    t += 25U;
    mcp2518fd_drain(&ring, t);
  }
  // 9) 单次瞬态 SPI 读超时可通过有界重读自愈，不掉线。
  ext_power_mv = 24000U;
  for (int i = 0; i < 40 && !mcp2518fd_ready(); ++i) {
    t += 50U;
    mcp2518fd_drain(&ring, t);
  }
  assert(mcp2518fd_ready());
  fail_spi_once = true;
  t += 600U;
  mcp2518fd_drain(&ring, t);
  assert(mcp2518fd_ready());

  // 10) TX 满拒绝累计后，若硬件 FIFO1 已排空且无后续发送，不误触发 TX_STALL。
  chip[0x60] = 0;
  for (int i = 0; i < 8; ++i) assert(!mcp2518fd_transmit(&frame, 15));
  t += 10U;
  mcp2518fd_drain(&ring, t);
  assert(mcp2518fd_ready());
  chip[0x60] = 1; // 硬件 FIFO1 已发空
  t += 600U;
  mcp2518fd_drain(&ring, t);
  assert(mcp2518fd_ready());

  // 11) 模块缺失时 power-cycle 退避指数拉长，不保持固定 3s 高频开关 PC15，插回后仍可恢复。
  connected = false;
  prev_off = power_off_count;
  t += 600U;
  mcp2518fd_drain(&ring, t); // 触发离线
  assert(!mcp2518fd_ready());
  for (int i = 0; i < 120; ++i) {
    t += 100U; // 推进 12s
    mcp2518fd_drain(&ring, t);
  }
  // 若无退避，12s 内约触发 4 次 power cycle；退避后 12s 内不超过 3 次。
  assert(power_off_count - prev_off >= 1U && power_off_count - prev_off <= 3U);
  connected = true;
  for (int i = 0; i < 400 && !mcp2518fd_ready(); ++i) {
    t += 100U;
    mcp2518fd_drain(&ring, t);
  }
  assert(mcp2518fd_ready());

  // 12) can4_spi_init() 首次失败后，后续重初始化可补齐 SPI 初始化并上线。
  spi_init_ok = false;
  assert(!mcp2518fd_init() && !mcp2518fd_ready());
  spi_init_ok = true;
  mcp2518fd_drain(&ring, t);
  for (int i = 0; i < 60 && !mcp2518fd_ready(); ++i) {
    t += 50U;
    mcp2518fd_drain(&ring, t);
  }
  assert(mcp2518fd_ready());

  // 13) 12B 反馈走两段紧凑读（单帧 <=3 次 SPI 传输）；7.5MHz 单拍预算（450B）一次排空 9 轴 12B 突发，
  //     14 帧混合突发（12×12B + 2×20B）跨 2 拍无溢出排空。
  {
    unsigned obj = 0x400U + fifo_ua(0x70);
    put32(obj, 0x450U);
    put32(obj + 4U, 0xc9U); // 标准 CAN FD + BRS, 12B
    for (unsigned j = 0; j < 12U; ++j) chip[obj + 8U + j] = (uint8_t)(0x20U + j);
    rx_pending = 1U;
    chip[0x6c] = 1U;
    prev_spi = spi_transfers;
    t += 1U;
    mcp2518fd_drain(&ring, t);
    assert(spi_transfers - prev_spi == 3U);
    assert(can_rx_ring_pop(&ring, &received, 1) == 1U);
    assert(received.can_id == 0x450U && received.dlc == 12U);
    for (unsigned j = 0; j < 12U; ++j) assert(received.data[j] == (uint8_t)(0x20U + j));

    // 9 轴 500Hz 12B 反馈突发（9×44B=396B <= 480B）：15MHz 空闲拍单拍零延迟排空
    unsigned base9 = (fifo_ua(0x70) - SIM_TX_SLOTS * 72U) / 72U;
    for (unsigned k = 0; k < 9U; ++k) {
      unsigned slot_addr = 0x400U + (SIM_TX_SLOTS + ((base9 + k) % SIM_RX_SLOTS)) * 72U;
      put32(slot_addr, 0x186U + k);
      put32(slot_addr + 4U, 0xc9U);
      for (unsigned j = 0; j < 12U; ++j) chip[slot_addr + 8U + j] = (uint8_t)(0x10U + k + j);
    }
    rx_pending = 9U;
    chip[0x6c] = 1U;
    t += 1U;
    mcp2518fd_drain(&ring, t);
    assert(rx_pending == 0U && can_rx_ring_pending(&ring) == 9U);
    for (unsigned k = 0; k < 9U; ++k) assert(can_rx_ring_pop(&ring, &received, 1) == 1U);

    unsigned base_idx = (fifo_ua(0x70) - SIM_TX_SLOTS * 72U) / 72U;
    for (unsigned k = 0; k < 14U; ++k) {
      unsigned slot_addr = 0x400U + (SIM_TX_SLOTS + ((base_idx + k) % SIM_RX_SLOTS)) * 72U;
      put32(slot_addr, 0x301U + k);
      if (k < 12U) {
        put32(slot_addr + 4U, 0xc9U); // 12B
        for (unsigned j = 0; j < 12U; ++j) chip[slot_addr + 8U + j] = (uint8_t)(0x30U + k + j);
      } else {
        put32(slot_addr + 4U, 0xcbU); // 20B
        for (unsigned j = 0; j < 20U; ++j) chip[slot_addr + 8U + j] = (uint8_t)(0x70U + k + j);
      }
    }
    rx_pending = 14U;
    chip[0x6c] = 1U;
    uint32_t prev_ovf = mcp2518fd_rx_overflows();
    t += 1U;
    mcp2518fd_drain(&ring, t);
    assert(can_rx_ring_pending(&ring) == 10U && rx_pending == 4U && mcp2518fd_rx_overflows() == prev_ovf);
    t += 1U;
    mcp2518fd_drain(&ring, t);
    assert((chip[0x6c] & 1U) == 0U && rx_pending == 0U && mcp2518fd_rx_overflows() == prev_ovf);
    for (unsigned k = 0; k < 14U; ++k) {
      assert(can_rx_ring_pop(&ring, &received, 1) == 1U);
      assert(received.can_id == 0x301U + k);
      unsigned expected_dlc = (k < 12U) ? 12U : 20U;
      assert(received.dlc == expected_dlc);
      for (unsigned j = 0; j < expected_dlc; ++j) {
        assert(received.data[j] == (uint8_t)((k < 12U ? 0x30U : 0x70U) + k + j));
      }
    }
    assert(can_rx_ring_pop(&ring, &received, 1) == 0U);
  }

  // 14) 幂等 RAM 写遇到单次瞬态 SPI 故障时（空闲拍预算内）自动重试成功，不误触发 IO_FAULT 掉线。
  t += 1U;
  mcp2518fd_drain(&ring, t);
  fail_spi_write_once = true;
  assert(mcp2518fd_transmit(&frame, 15) && mcp2518fd_ready());

  // 15) 运行期偶发 IO_FAULT 后按首次短退避（<=100ms）快速自愈上线。
  t += 1U;
  mcp2518fd_drain(&ring, t); // 新拍刷新共享 SPI 预算（上一拍 14 含超时惩罚）
  unplug_on_ram_write = true;
  assert(!mcp2518fd_transmit(&frame, 15) && !mcp2518fd_ready());
  unplug_on_ram_write = false;
  connected = true;
  uint32_t recover_start = t;
  t += 1U;
  mcp2518fd_drain(&ring, t);
  for (int i = 0; i < 10 && !mcp2518fd_ready(); ++i) {
    t += 10U;
    mcp2518fd_drain(&ring, t);
  }
  assert(mcp2518fd_ready() && (t - recover_start) <= 100U);

  // 16) C1: 验证 TX FIFO1 配置为无限重发（TXAT=11）、TXEN=1、TXATIE=0、RTXAT=1、RXIE=2。
  assert(((chip[0x5e] >> 5) & 3U) == 3U);
  assert((chip[0x5c] & 0x80U) != 0U && (chip[0x5c] & 0x10U) == 0U);
  assert((chip[0x02] & 1U) != 0U && chip[0x1e] == 2U);

  // 17) C1/C2: 拔线 NACK（TEC=128, TXBP=1, TXBO=0）时持续提交帧，20ms 窗口就地 FRESET 冲刷过期帧，
  //     保持 ONLINE、不触发 reinit/power-cycle/tx_stalls，每次冲刷推进 tx_flush_count。
  {
    nack_mode = true;
    freset_ignored = false;
    set_trec(128U, true, false);
    const unsigned base_resets = resets;
    const unsigned base_power_off = power_off_count;
    const unsigned base_fresets = fresets;
    const uint32_t base_flushes = mcp2518fd_tx_flush_count();
    mcp2518fd_diag_t diag_before = {0};
    mcp2518fd_copy_diag(&diag_before);
    for (int i = 0; i < 2000; ++i) {
      ++t;
      (void)mcp2518fd_transmit(&frame, 15);
      mcp2518fd_drain(&ring, t);
      assert(mcp2518fd_ready());
    }
    mcp2518fd_diag_t diag_after = {0};
    mcp2518fd_copy_diag(&diag_after);
    assert(resets == base_resets && power_off_count == base_power_off);
    assert(diag_after.reinit_attempts == diag_before.reinit_attempts);
    assert(diag_after.tx_stalls == diag_before.tx_stalls);
    assert(fresets >= base_fresets + 2U);
    assert(mcp2518fd_tx_flush_count() - base_flushes == fresets - base_fresets);
    // 冲刷并恢复正常总线后，下一次提交立即成功。
    nack_mode = false;
    set_trec(0U, false, false);
    tx_pending = 0U;
    chip[0x60] = 5U;
    ++t;
    mcp2518fd_drain(&ring, t); // 若末拍刚好触发 FRESET，先确认自清完成
    assert(mcp2518fd_transmit(&frame, 15));
  }

  // 18) C1: 异步 FRESET 延迟自清期间阻断新提交（防复位抹掉新 P0）；确认自清与 FIFO 空后恢复提交。
  {
    ++t;
    mcp2518fd_drain(&ring, t); // 新拍刷新单拍 SPI 预算（3×105=315B <= 340B）
    nack_mode = true;
    freset_ignored = false;
    freset_delay_polls = 3U; // 第 3 次读 0x05C 时自清完成
    set_trec(128U, true, false);
    // 仅积压 3 帧（部分 FIFO NACK，远未满 8 槽）
    for (int i = 0; i < 3; ++i) assert(mcp2518fd_transmit(&frame, 15));
    assert(tx_pending == 3U && (chip[0x60] & 4U) == 0U && (chip[0x60] & 1U) != 0U);
    const uint32_t flushes_before = mcp2518fd_tx_flush_count();
    for (int i = 0; i < 21; ++i) {
      ++t;
      mcp2518fd_drain(&ring, t);
      if (mcp2518fd_tx_flush_count() > flushes_before) break;
    }
    assert(mcp2518fd_tx_flush_count() == flushes_before + 1U);
    // FRESET 尚未自清：新提交必须被阻断，保护新 P0 不被尚未完成的 FRESET 抹掉
    assert(!mcp2518fd_transmit(&frame, 15));
    ++t; mcp2518fd_drain(&ring, t); // poll 1 -> delay=2
    assert(!mcp2518fd_transmit(&frame, 15));
    ++t; mcp2518fd_drain(&ring, t); // poll 2 -> delay=1
    assert(!mcp2518fd_transmit(&frame, 15));
    ++t; mcp2518fd_drain(&ring, t); // poll 3 -> delay=0，自清完成且 FIFO 空
    assert(tx_pending == 0U && (chip[0x60] & 4U) != 0U);
    nack_mode = false;
    set_trec(0U, false, false);
    assert(mcp2518fd_transmit(&frame, 15));
  }

  // 19) C1: FRESET 失效（芯片卡死）时即使总线空闲/无新提交，也在 <=20ms 内超时升级走 tx_stalls + io_fault + reinit。
  {
    nack_mode = true;
    freset_ignored = true;
    set_trec(128U, true, false);
    const unsigned base_resets = resets;
    mcp2518fd_diag_t diag_before = {0};
    mcp2518fd_copy_diag(&diag_before);
    // 仅提交 2 帧（远小于 8 次拒绝），随后保持空闲不再提交
    assert(mcp2518fd_transmit(&frame, 15));
    assert(mcp2518fd_transmit(&frame, 15));
    bool left_online = false;
    for (int i = 0; i < 50; ++i) {
      ++t;
      mcp2518fd_drain(&ring, t);
      if (!mcp2518fd_ready()) {
        left_online = true;
        break;
      }
    }
    assert(left_online);
    nack_mode = false;
    freset_ignored = false;
    set_trec(0U, false, false);
    for (int i = 0; i < 60 && !mcp2518fd_ready(); ++i) {
      t += 50U;
      mcp2518fd_drain(&ring, t);
    }
    mcp2518fd_diag_t diag_after = {0};
    mcp2518fd_copy_diag(&diag_after);
    assert(mcp2518fd_ready());
    assert(resets == base_resets + 1U);
    assert(diag_after.tx_stalls == diag_before.tx_stalls + 1U);
    assert(diag_after.tx_flushes >= diag_before.tx_flushes + 2U); // FRESET + io_fault
  }

  // 20) C2: 瞬态 Bus-Off（TXBOERR 锁存位）在 <=20ms 内计数并清锁存，同时触发 FRESET 冲刷旧帧且不复位芯片；
  //     持续 TXBO=1 仅在上升沿计 1 次。
  {
    set_trec(0U, false, false);
    const unsigned base_resets = resets;
    const unsigned base_power_off = power_off_count;
    const uint32_t base_bo = mcp2518fd_bus_off_count();
    const unsigned base_fresets = fresets;
    nack_mode = true;
    for (int i = 0; i < 3; ++i) assert(mcp2518fd_transmit(&frame, 15));
    assert(tx_pending == 3U);
    latch_bus_off();
    for (int i = 0; i < 22; ++i) {
      ++t;
      mcp2518fd_drain(&ring, t);
    }
    assert(mcp2518fd_ready());
    assert(mcp2518fd_bus_off_count() == base_bo + 1U);
    assert(chip[0x3e] == 0U);
    assert(fresets == base_fresets + 1U && tx_pending == 0U);
    assert(resets == base_resets && power_off_count == base_power_off);
    // 后续 100ms 不再重复计数
    for (int i = 0; i < 100; ++i) {
      ++t;
      mcp2518fd_drain(&ring, t);
    }
    assert(mcp2518fd_bus_off_count() == base_bo + 1U);

    // 持续 TXBO=1 进入沿计 1 次；Bus-Off 期间阻断新提交（保留在软件 P0 队列）；
    // 随后硬件自动恢复并置锁存 TXBOERR=1：1ms 内解除阻断且去重不重复计数、不额外冲刷；
    // 恢复后再发第二次 Bus-Off 必须正常推进 bus_off_count！
    nack_mode = false;
    ++t; mcp2518fd_drain(&ring, t); // 新拍刷新 SPI 预算
    assert(mcp2518fd_transmit(&frame, 15));
    const unsigned fresets_before_bo = fresets;
    set_trec(255U, true, true);
    for (int i = 0; i < 45; ++i) {
      ++t;
      mcp2518fd_drain(&ring, t);
    }
    assert(mcp2518fd_bus_off_count() == base_bo + 2U);
    assert(!mcp2518fd_transmit(&frame, 15) && mcp2518fd_ready()); // Bus-Off 在途期阻断新提交
    // 模拟自动恢复：TXBO 清零同时硬件锁存 TXBOERR=1，下一 1ms 拍即确认恢复并放行提交
    set_trec(0U, false, false);
    latch_bus_off();
    ++t;
    mcp2518fd_drain(&ring, t);
    assert(mcp2518fd_bus_off_count() == base_bo + 2U); // 绝不重复计为 3
    assert(chip[0x3e] == 0U);                           // 锁存位已清
    assert(fresets == fresets_before_bo);               // 空 FIFO 不多余冲刷
    assert(mcp2518fd_transmit(&frame, 15));             // 恢复后立即放行

    // 连续第二次短暂 Bus-Off（已清 episode）：必须推进计数
    latch_bus_off();
    for (int i = 0; i < 21; ++i) {
      ++t;
      mcp2518fd_drain(&ring, t);
    }
    assert(mcp2518fd_bus_off_count() == base_bo + 3U);
    assert(chip[0x3e] == 0U);
  }

  // 21) 15MHz 共享单拍 SPI 预算（空闲拍 RX 480B / 整拍 560B，预检不超额）：
  //     (a) 16 帧 64B RX 洪峰（每帧 101B）单拍限流 5 帧（505B），同拍余 55B 推迟 64B TX(105B) 到下拍；
  //     (b) 单次 SPI 读超时重试计入 750B 惩罚，同拍剩余 64B TX 推迟到下拍而不掉线。
  {
    unsigned base_idx = (fifo_ua(0x70) - SIM_TX_SLOTS * 72U) / 72U;
    for (unsigned k = 0; k < 16U; ++k) {
      unsigned slot_addr = 0x400U + (SIM_TX_SLOTS + ((base_idx + k) % SIM_RX_SLOTS)) * 72U;
      put32(slot_addr, 0x350U + k);
      put32(slot_addr + 4U, 0xcfU); // 标准 CAN FD + BRS, 64B
    }
    rx_pending = 16U;
    chip[0x6c] = 1U;
    t += 1U;
    mcp2518fd_drain(&ring, t);
    assert(can_rx_ring_pending(&ring) == 5U && rx_pending == 11U);
    // 同一拍再提交 64B TX(105B)：5×101=505B，505+105>560，被预算推迟且保持 ONLINE
    assert(!mcp2518fd_transmit(&frame, 15) && mcp2518fd_ready());
    for (unsigned k = 0; k < 5U; ++k) assert(can_rx_ring_pop(&ring, &received, 1) == 1U);
    for (int round = 0; round < 2; ++round) {
      t += 1U;
      mcp2518fd_drain(&ring, t);
      assert(can_rx_ring_pending(&ring) == 5U);
      for (unsigned k = 0; k < 5U; ++k) assert(can_rx_ring_pop(&ring, &received, 1) == 1U);
    }
    t += 1U;
    mcp2518fd_drain(&ring, t);
    assert(can_rx_ring_pending(&ring) == 1U && rx_pending == 0U);
    assert(can_rx_ring_pop(&ring, &received, 1) == 1U);
    assert(mcp2518fd_transmit(&frame, 15));

    // (b) 400us SPI 超时重试惩罚：CON 巡检触发单次 fail_spi_once 后，同拍禁止继续发 64B TX，下拍恢复。
    fail_spi_once = true;
    t += 500U;
    mcp2518fd_drain(&ring, t);
    assert(mcp2518fd_ready());
    assert(!mcp2518fd_transmit(&frame, 15) && mcp2518fd_ready());
    ++t;
    mcp2518fd_drain(&ring, t);
    assert(mcp2518fd_transmit(&frame, 15));

    // (c) 满载拍中途超时门控：已收 2 帧 64B RX（202B）后，再发 64B TX 遇写超时：202+13+77+450=742 > 620，
    //     不执行同拍第二次 400us 重试，保持 ONLINE 退避到下拍。
    unsigned base2 = (fifo_ua(0x70) - SIM_TX_SLOTS * 72U) / 72U;
    for (unsigned k = 0; k < 2U; ++k) {
      unsigned slot_addr = 0x400U + (SIM_TX_SLOTS + ((base2 + k) % SIM_RX_SLOTS)) * 72U;
      put32(slot_addr, 0x360U + k);
      put32(slot_addr + 4U, 0xcfU);
    }
    rx_pending = 2U;
    chip[0x6c] = 1U;
    ++t;
    mcp2518fd_drain(&ring, t);
    assert(can_rx_ring_pending(&ring) == 2U);
    for (unsigned k = 0; k < 2U; ++k) assert(can_rx_ring_pop(&ring, &received, 1) == 1U);
    const unsigned spi_before_timeout = spi_transfers;
    fail_spi_write_once = true;
    assert(!mcp2518fd_transmit(&frame, 15));
    assert(mcp2518fd_ready()); // 单次退避不掉线
    assert(spi_transfers - spi_before_timeout == 2U); // TX_STA(1) + RAM write 仅 1 次失败，未重试第 2 次
    // 恢复正常传输后清零连续退避计数
    ++t;
    mcp2518fd_drain(&ring, t);
    assert(mcp2518fd_transmit(&frame, 15));
  }

  // 22) C2: send_object 写后读回 UA 变化恰逢 Bus-Off：按 Bus-Off 分类，保持 ONLINE（不误判 IO_FAULT 重初始化）。
  //     并且验证跨 reinit 必须清掉 episode 标志：reinit 恢复后的首个短暂 Bus-Off 锁存不得被误吞！
  {
    const unsigned base_resets = resets;
    const uint32_t base_bo = mcp2518fd_bus_off_count();
    ++t;
    mcp2518fd_drain(&ring, t);
    bus_off_on_tx_ua = true;
    assert(!mcp2518fd_transmit(&frame, 15));
    assert(mcp2518fd_ready()); // 绝不误判为 IO_FAULT 离线
    assert(resets == base_resets);
    assert(mcp2518fd_bus_off_count() == base_bo + 1U);
    assert(chip[0x3e] == 0U); // TXBOERR 已清
    // 此时仍在 Bus-Off（g_prev_txbo=true, g_bus_off_counted_in_episode=true），直接触发芯片掉线再 reinit，
    // 验证 R_WAIT_NORMAL 必须清除 episode 标志，使恢复后的首个短暂 Bus-Off（仅 TXBOERR）不被误吞！
    connected = false;
    ++t;
    mcp2518fd_drain(&ring, t); // g_prev_txbo=true 的 1ms 轮询遇断链 -> IO_FAULT
    assert(!mcp2518fd_ready());
    connected = true;
    chip[2] = 4U << 5;
    for (int i = 0; i < 60 && !mcp2518fd_ready(); ++i) {
      t += 50U;
      mcp2518fd_drain(&ring, t);
    }
    assert(mcp2518fd_ready());
    // reinit 恢复后的首个短暂 Bus-Off（仅置 TXBOERR 锁存）：绝不能被旧 episode 吞掉！
    latch_bus_off();
    for (int i = 0; i < 21; ++i) { ++t; mcp2518fd_drain(&ring, t); }
    assert(mcp2518fd_bus_off_count() == base_bo + 2U);
    assert(chip[0x3e] == 0U && mcp2518fd_transmit(&frame, 15));
  }

  // 23) C2 SPI 预算：ONLINE 空闲跑 1000 拍，CON(500ms) 与 TREC(20ms) 互斥，每拍 SPI <=1 次且总计 ~50 次。
  {
    assert(mcp2518fd_ready());
    const unsigned start_spi = spi_transfers;
    for (int i = 0; i < 1000; ++i) {
      const unsigned before = spi_transfers;
      ++t;
      mcp2518fd_drain(&ring, t);
      assert(spi_transfers - before <= 1U);
    }
    const unsigned total_spi = spi_transfers - start_spi;
    assert(total_spi >= 48U && total_spi <= 55U);
  }

  // 23) C1: 离开 ONLINE（io_fault / 掉电）推进 tx_flush_count；非 ONLINE 期间重试失败不重复计数。
  {
    const uint32_t base_flushes = mcp2518fd_tx_flush_count();
    unplug_on_ram_write = true;
    assert(!mcp2518fd_transmit(&frame, 15) && !mcp2518fd_ready());
    assert(mcp2518fd_tx_flush_count() == base_flushes + 1U);
    unplug_on_ram_write = false;
    connected = false;
    for (int i = 0; i < 20; ++i) {
      t += 100U;
      mcp2518fd_drain(&ring, t);
    }
    assert(mcp2518fd_tx_flush_count() == base_flushes + 1U);
    connected = true;
    for (int i = 0; i < 200 && !mcp2518fd_ready(); ++i) {
      t += 100U;
      mcp2518fd_drain(&ring, t);
    }
    assert(mcp2518fd_ready());
    const uint32_t flushes_before_poff = mcp2518fd_tx_flush_count();
    ext_power_mv = 0U;
    t += 250U; mcp2518fd_drain(&ring, t);
    t += 250U; mcp2518fd_drain(&ring, t);
    assert(!mcp2518fd_ready() && mcp2518fd_tx_flush_count() == flushes_before_poff + 1U);
  }

  // 24) WRITE_CRC 被芯片拒绝（如 FILTER_MASK 写丢）时，configure() 回读校验拦截上线；重试后正常恢复。
  {
    ext_power_mv = 24000U;
    drop_write_crc_addr = 0x1f4; // FILTER_MASK
    assert(!mcp2518fd_init() && !mcp2518fd_ready());
    assert(mcp2518fd_init() && mcp2518fd_ready());
  }

  // 25) 连续 2 次瞬态 READ_CRC 错可在第 3 次重读自愈，不误触发 IO_FAULT / tx_flush。
  {
    const uint32_t flushes_before = mcp2518fd_tx_flush_count();
    corrupt_read_count = 2U;
    t += 500U;
    mcp2518fd_drain(&ring, t);
    assert(mcp2518fd_ready() && mcp2518fd_tx_flush_count() == flushes_before);
  }

  // 26) 重初始化首轮失败（例如回读/配置遇瞬态错误）时，第 2 轮仍走 20ms 短退避，总断联 <=100ms（不触发电机离线）。
  {
    unplug_on_ram_write = true;
    assert(!mcp2518fd_transmit(&frame, 15) && !mcp2518fd_ready());
    unplug_on_ram_write = false;
    connected = true;
    drop_write_crc_addr = 0x1f4; // 首轮 reinit 的 configure() 失败一次
    const uint32_t recover_start = t;
    for (int i = 0; i < 100 && !mcp2518fd_ready(); ++i) {
      ++t;
      mcp2518fd_drain(&ring, t);
    }
    assert(mcp2518fd_ready() && (t - recover_start) <= 100U);
  }

  // 27) 15MHz 500Hz 控制边界拍收紧预算（RX 140B / 整拍 460B）+ 空闲拍（RX 480B / 整拍 560B）：
  //     真实右臂 Bus 3（2×64B 0x210 + 2×8B VAXOR = 308B TX 与 9×12B = 396B RX）在边界拍即使已积压 9 帧 RX，
  //     也限流 3 帧 RX(132B) 并在同拍发完全部 4 帧 TX(308B，共 440B <= 460B)；下一空闲拍一次清完剩余 6 帧 RX；
  //     RTR 洪峰同样受 140B 硬上限约束（最多 3 帧 RTR=132B）且同拍仍发完 4 帧 TX。
  {
    can_tx_frame_t tx64 = {.can_id = 0x210U, .is_fd = true, .is_brs = true, .size = 64U};
    can_tx_frame_t tx8 = {.can_id = 0x120U, .is_fd = true, .is_brs = true, .size = 8U};
    unsigned base = (fifo_ua(0x70) - SIM_TX_SLOTS * 72U) / 72U;
    for (unsigned k = 0; k < 9U; ++k) {
      unsigned slot_addr = 0x400U + (SIM_TX_SLOTS + ((base + k) % SIM_RX_SLOTS)) * 72U;
      put32(slot_addr, 0x315U + k);
      put32(slot_addr + 4U, 0xc9U);
    }
    rx_pending = 9U;
    chip[0x6c] = 1U;
    ++t;
    mcp2518fd_drain_budget(&ring, t, 140U, 460U);
    assert(can_rx_ring_pending(&ring) == 3U && rx_pending == 6U);
    assert(mcp2518fd_transmit(&tx64, 15));
    assert(mcp2518fd_transmit(&tx64, 15));
    assert(mcp2518fd_transmit(&tx8, 8));
    assert(mcp2518fd_transmit(&tx8, 8));
    assert(!mcp2518fd_transmit(&tx8, 8) && mcp2518fd_ready()); // 440+49 > 460
    for (unsigned k = 0; k < 3U; ++k) assert(can_rx_ring_pop(&ring, &received, 1) == 1U);
    // 下一空闲拍清完剩余 6 帧
    ++t;
    mcp2518fd_drain(&ring, t);
    assert(can_rx_ring_pending(&ring) == 6U && rx_pending == 0U);
    for (unsigned k = 0; k < 6U; ++k) assert(can_rx_ring_pop(&ring, &received, 1) == 1U);

    // 边界拍 RTR 洪峰受 140B 硬上限约束（最多消费 3 帧 RTR=132B），余 328B 仍可同拍发完 4 帧 TX(308B)
    base = (fifo_ua(0x70) - SIM_TX_SLOTS * 72U) / 72U;
    for (unsigned k = 0; k < 6U; ++k) {
      unsigned slot_addr = 0x400U + (SIM_TX_SLOTS + ((base + k) % SIM_RX_SLOTS)) * 72U;
      put32(slot_addr, 0x330U + k);
      put32(slot_addr + 4U, 0x28U); // RTR
    }
    rx_pending = 6U;
    chip[0x6c] = 1U;
    ++t;
    mcp2518fd_drain_budget(&ring, t, 140U, 460U);
    assert(rx_pending == 3U && can_rx_ring_pending(&ring) == 0U);
    assert(mcp2518fd_transmit(&tx64, 15));
    assert(mcp2518fd_transmit(&tx64, 15));
    assert(mcp2518fd_transmit(&tx8, 8));
    assert(mcp2518fd_transmit(&tx8, 8));
    ++t;
    mcp2518fd_drain(&ring, t);
    assert(rx_pending == 0U);
  }
}

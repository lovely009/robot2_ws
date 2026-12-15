// MCP2518FD，40 MHz 晶振，FIFO1 发送、FIFO2 接收。仅从一个任务调用。
#include "mcp2518fd.h"
#include "can4_spi.h"
#include <string.h>

enum {
  CON = 0x000, NBTCFG = 0x004, DBTCFG = 0x008, TDC = 0x00c, INT_ENABLE = 0x01e,
  TREC = 0x034, BDIAG1_TXBO_BYTE = 0x03e,
  TX_CTRL = 0x05c, TX_STA = 0x060, RX_CTRL = 0x068, RX_STA = 0x06c,
  FILTER_CTRL = 0x1d0, FILTER_OBJ = 0x1f0, FILTER_MASK = 0x1f4,
  RAM = 0x400, RAM_SIZE = 2048, OSC = 0xe00, DEVID = 0xe14,
  NORMAL = 0, INTERNAL_LOOPBACK = 2, CONFIG = 4,
  TX_SLOTS = MCP2518FD_TX_SLOTS, RX_SLOTS = 20, OBJECT_BYTES = 8 + 64,
  RX_FAST_OBJECT_BYTES = 8 + 12, RX_BUDGET = 16,
  // 单帧 12B RX 最小 SPI 开销：RX_STA/UA(13B) + 20B RAM(25B) + UINC(6B) = 44B。
  RX_MIN_FRAME_SPI_BYTES = 44,
  // 15 MHz SPI（0.533 us/B + 事务 CS/CRC 开销）单拍硬上限：
  // 空闲拍 RX 480B（单拍清完 9 轴 12B=396B + 20B 状态/17B 诊断，耗时 ~380us） / 整拍 560B（~440us）；
  // 500Hz 边界拍由上层收紧至 RX 140B / 整拍 460B，同拍可容纳 3 帧 RX(132B) + 右臂 4 帧 TX(308B)=440B(~360us)，
  // 叠加优化后 37 轴 control_boundary 稳居 1ms 内，杜绝超拍与锁死。
  RX_SPI_BYTE_BUDGET = 480, TICK_SPI_BYTE_BUDGET = 560,
  SPI_TIMEOUT_PENALTY_BYTES = 750, RETRY_SPI_BYTE_CEILING = 880,
  FIFO_AVAILABLE = 1, TX_FIFO_EMPTY = 4, RX_OVERFLOW = 8,
  UINC = 1, TXREQ = 2, FRESET = 4,
  IDE = 0x10, RTR = 0x20, BRS = 0x40, FDF = 0x80,
  TXBP = 1U << 20, TXBO = 1U << 21, TXBOERR = 0x80U
};
_Static_assert((TX_SLOTS + RX_SLOTS) * OBJECT_BYTES <= RAM_SIZE, "FIFO 超出消息 RAM");
_Static_assert(OBJECT_BYTES + 5 <= CAN4_SPI_MAX_BYTES, "SPI 缓冲须容纳完整 READ_CRC");

// 调试器可以在 CPU 运行时读取 DTCM，观察到哪一步以及实际收发计数。
enum { INIT_SPI = 1, INIT_RESET, INIT_TIMING, INIT_LOOPBACK, INIT_NORMAL, ONLINE, IO_FAULT, NO_EXT_POWER };
static volatile struct can4_diagnostics {
  uint32_t stage, device_id, crc_errors, spi_errors, last_error_address;
  uint32_t rx_overflows, rx_frames, tx_submitted, last_rx_id;
  uint32_t crc_expected, crc_received;
  uint32_t reinit_attempts, reinit_successes, power_cycles, tx_stalls, mode_faults;
  uint32_t ext_power_mv, trec, bdiag0, bdiag1;
  uint32_t tx_flushes, bus_off_count;
} g_can4_diag __attribute__((section(".dtcm_noinit")));

enum {
  FIRST_REINIT_DELAY_MS = 20U,
  REINIT_BACKOFF_MS = 1000U,
  REINIT_MAX_BACKOFF_MS = 16000U,
  POWER_CYCLE_FAIL_THRESHOLD = 2U,
  POWER_OFF_MS = 60U,
  POWER_ON_MS = 30U,
  BUS_DIAG_MS = 20U,
  FRESET_TIMEOUT_MS = 20U,
  HEALTH_CHECK_MS = 500U,
  EXT_POWER_POLL_MS = 200U,
  EXT_POWER_OFF_CONFIRM = 2U,
  TX_STALL_MS = 500U,
  TX_STALL_MIN_REJECTS = 8U,
  RESET_SETTLE_MS = 4U
};

enum reinit_state {
  R_IDLE = 0,
  R_POWER_OFF,
  R_POWER_ON,
  R_WAIT_CONFIG,
  R_WAIT_RESET,
  R_WAIT_LOOPBACK_MODE,
  R_WAIT_LOOPBACK_RX,
  R_WAIT_LOOPBACK_CLR,
  R_WAIT_NORMAL_CFG,
  R_WAIT_NORMAL
};

static enum reinit_state g_reinit_state;
static bool g_backoff_armed;
static bool g_tx_stall_active;
static bool g_flush_unconfirmed;
static bool g_freset_pending;
static uint32_t g_freset_started_ms;
static bool g_prev_txbo;
static bool g_bus_off_counted_in_episode;
static uint8_t g_spi_deferred_errors;
static uint32_t g_last_drain_ms;
static uint32_t g_tick_spi_bytes;
static uint32_t g_tick_spi_budget = TICK_SPI_BYTE_BUDGET;
static bool g_ext_power_on;
static bool g_ext_power_sampled;
static bool g_spi_ready;
static uint8_t g_ext_power_low_streak;
static uint8_t g_power_cycle_streak;
static uint32_t g_fail_streak;
static uint32_t g_tx_full_streak;
static uint32_t g_tx_stall_since_ms;
static uint32_t g_last_health_ms;
static uint32_t g_last_bus_diag_ms;
static uint32_t g_ext_power_last_ms;
static uint32_t g_last_attempt_ms;
static uint32_t g_step_start_ms;
static unsigned g_poll_count;

static const uint8_t dlc_bytes[16] = {0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
static uint32_t get_le32(const uint8_t *b) {
  return b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}
static void put_le32(uint8_t *b, uint32_t v) {
  for (unsigned i = 0; i < 4; ++i) b[i] = (uint8_t)(v >> (8U * i));
}

static uint16_t crc16(const uint8_t *p, size_t n) {
  static const uint16_t table[16] = {
    0x0000,0x8005,0x800f,0x000a,0x801b,0x001e,0x0014,0x8011,
    0x8033,0x0036,0x003c,0x8039,0x0028,0x802d,0x8027,0x0022
  };
  uint16_t crc = 0xffff;
  for (size_t i = 0; i < n; ++i) {
    crc ^= (uint16_t)p[i] << 8;
    crc = (uint16_t)(crc << 4) ^ table[crc >> 12];
    crc = (uint16_t)(crc << 4) ^ table[crc >> 12];
  }
  return crc;
}

static void clear_online_bus_flags(void) {
  g_tx_full_streak = 0U;
  g_tx_stall_active = false;
  g_flush_unconfirmed = false;
  g_freset_pending = false;
  g_freset_started_ms = 0U;
  g_prev_txbo = false;
  g_bus_off_counted_in_episode = false;
  g_spi_deferred_errors = 0U;
}

static bool io_fault(unsigned addr) {
  g_can4_diag.last_error_address = addr;
  g_freset_pending = false;
  g_spi_deferred_errors = 0U;
  if (g_can4_diag.stage == ONLINE) {
    g_can4_diag.stage = IO_FAULT;
    ++g_can4_diag.tx_flushes;
  }
  return false;
}

// DS80000789F 第 1 项：仅使用 READ_CRC，遇到 SDO 瞬态错误在拍预算内有界重读。
static bool read_bytes(unsigned addr, uint8_t *out, unsigned n) {
  uint8_t tx[OBJECT_BYTES + 5] = {0}, rx[sizeof(tx)];
  tx[0] = 0xb0 | (addr >> 8);
  tx[1] = (uint8_t)addr;
  bool message_ram = addr >= RAM && addr < RAM + RAM_SIZE;
  tx[2] = message_ram ? n / 4U : n;
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    g_tick_spi_bytes += n + 5U;
    if (!can4_spi_transfer(tx, rx, n + 5, message_ram)) {
      ++g_can4_diag.spi_errors;
      g_tick_spi_bytes += SPI_TIMEOUT_PENALTY_BYTES;
      // 本拍若已消耗较多时间，不再同拍连续打第二次 400us 超时；跨拍仍失败再判 IO_FAULT。
      if (attempt == 0 && g_can4_diag.stage == ONLINE &&
          g_tick_spi_bytes >= RETRY_SPI_BYTE_CEILING) {
        if (++g_spi_deferred_errors < 2U) return false;
        g_spi_deferred_errors = 0U;
        return io_fault(addr);
      }
      if (attempt >= 1U) break; // SPI 超时最多同拍重试 1 次（防叠加 800us+ 阻塞）
      continue;
    }
    memcpy(rx, tx, 3);
    uint16_t expected = crc16(rx, n + 3);
    uint16_t actual = (uint16_t)rx[n + 3] << 8 | rx[n + 4];
    if (expected == actual) {
      g_spi_deferred_errors = 0U;
      memcpy(out, rx + 3, n);
      return true;
    }
    ++g_can4_diag.crc_errors;
    g_can4_diag.crc_expected = expected;
    g_can4_diag.crc_received = actual;
  }
  return io_fault(addr);
}

// 写通道统一使用 WRITE_CRC（0xA0）：MOSI 发生位翻转时芯片拒绝落盘，防止静默污染过滤器或 TX RAM。
static bool write_bytes(unsigned addr, const uint8_t *data, unsigned n) {
  uint8_t tx[OBJECT_BYTES + 5], rx[sizeof(tx)];
  const bool message_ram = addr >= RAM && addr < RAM + RAM_SIZE;
  if (n == 0U || n > OBJECT_BYTES || (message_ram && (n & 3U) != 0U)) {
    return false;
  }
  tx[0] = 0xa0U | (addr >> 8);
  tx[1] = (uint8_t)addr;
  tx[2] = message_ram ? (uint8_t)(n / 4U) : (uint8_t)n;
  memcpy(tx + 3, data, n);
  const uint16_t crc = crc16(tx, n + 3U);
  tx[n + 3U] = (uint8_t)(crc >> 8);
  tx[n + 4U] = (uint8_t)crc;
  // UINC 推进硬件 FIFO 指针不可重放；其余消息 RAM 与控制寄存器写均幂等，允许拍预算内单次瞬态 SPI 重试。
  const unsigned attempts = (addr != (TX_CTRL + 1U) && addr != (RX_CTRL + 1U)) ? 2U : 1U;
  for (unsigned attempt = 0; attempt < attempts; ++attempt) {
    g_tick_spi_bytes += n + 5U;
    if (can4_spi_transfer(tx, rx, n + 5U, false)) {
      g_spi_deferred_errors = 0U;
      return true;
    }
    ++g_can4_diag.spi_errors;
    g_tick_spi_bytes += SPI_TIMEOUT_PENALTY_BYTES;
    if (attempt == 0 && attempts > 1U && g_can4_diag.stage == ONLINE &&
        g_tick_spi_bytes >= RETRY_SPI_BYTE_CEILING) {
      if (++g_spi_deferred_errors < 2U) return false;
      g_spi_deferred_errors = 0U;
      return io_fault(addr);
    }
  }
  return io_fault(addr);
}

static bool write_byte(unsigned addr, uint8_t value) {
  return write_bytes(addr, &value, 1);
}

static bool write_word(unsigned addr, uint32_t value) {
  uint8_t data[4];
  put_le32(data, value);
  return write_bytes(addr, data, sizeof(data));
}

static bool set_mode(uint8_t mode) {
  // MCU 单独复位时可能有待 ACK 的旧帧，先中止，再进入配置模式。
  uint8_t request = mode == CONFIG ? mode | 8U : mode;
  if (!write_byte(CON + 3, request)) return false;
  for (unsigned i = 0; i < 12; ++i) {
    uint8_t status;
    if (!read_bytes(CON + 2, &status, 1)) return false;
    if ((status >> 5) == mode) return true;
    can4_init_delay_ms(1);
  }
  return false;
}

static bool reset_controller(void) {
  uint8_t reset[2] = {0}, reply[2], osc[4], device[4];
  if (!set_mode(CONFIG) || !can4_spi_transfer(reset, reply, 2, false)) return false;
  can4_init_delay_ms(3);
  if (!read_bytes(OSC, osc, 4) || !read_bytes(DEVID, device, 4)) return false;
  g_can4_diag.device_id = get_le32(device);
  // OSCRDY=1，SCLKDIV=PLL倍频=0，使用模块的 40 MHz 原始时钟。
  return (get_le32(osc) & 0x411U) == 0x400U && (get_le32(device) & ~0xffU) == 0;
}

static bool configure(void) {
  // 仲裁 40 tq (1+31+8)、数据 8 tq (1+5+2)，BRP=1；寄存器编码减一。
  // 使用自动 TDC，按微芯 40 MHz / 5 Mbps 参考配置选 TDCO=5。
  const uint32_t payload64 = 7UL << 29;
  const uint32_t nbtcfg = (30U << 16) | (7U << 8) | 7U;
  const uint32_t dbtcfg = (4U << 16) | (1U << 8) | 1U;
  const uint32_t tdc = (2U << 16) | (5U << 8);
  const uint32_t tx_ctrl = payload64 | ((TX_SLOTS - 1U) << 24) | (3U << 21) | 0x80U;
  const uint32_t rx_ctrl = payload64 | ((RX_SLOTS - 1U) << 24) | RX_OVERFLOW | FIFO_AVAILABLE;
  const uint32_t filter_obj = 0U;
  const uint32_t filter_mask = 1UL << 30;
  const uint8_t filter_ctrl = 0x82U;
  const uint8_t int_enable = 2U;
  if (!write_word(CON, ((uint32_t)CONFIG << 24) | (1U << 16) | (1U << 5)) ||
      !write_word(NBTCFG, nbtcfg) ||
      !write_word(DBTCFG, dbtcfg) ||
      !write_word(TDC, tdc) ||
      // 禁用 TEF/TXQ。TXAT=11（无限重发，与 FDCAN1..3 一致），仅冲刷/离线会丢帧且计入 tx_flushes。
      !write_word(TX_CTRL, tx_ctrl) ||
      !write_word(RX_CTRL, rx_ctrl) ||
      !write_word(FILTER_OBJ, filter_obj) || !write_word(FILTER_MASK, filter_mask) ||
      !write_byte(FILTER_CTRL, filter_ctrl) || // 匹配全部标准 ID → FIFO2
      !write_byte(INT_ENABLE, int_enable)) {   // RXIE → H1.9；不启用 TX 非满中断
    return false;
  }
  // 关键寄存器带 CRC 回读确认：杜绝 WRITE_CRC 被芯片拒绝后带着残留过滤器/波特率进入 ONLINE。
  uint8_t timing[12], tx_rb[4], rx_rb[4], flt[8], flt_ctrl = 0U, ie_rb = 0U;
  if (!read_bytes(NBTCFG, timing, sizeof(timing)) ||
      !read_bytes(TX_CTRL, tx_rb, sizeof(tx_rb)) ||
      !read_bytes(RX_CTRL, rx_rb, sizeof(rx_rb)) ||
      !read_bytes(FILTER_OBJ, flt, sizeof(flt)) ||
      !read_bytes(FILTER_CTRL, &flt_ctrl, 1U) ||
      !read_bytes(INT_ENABLE, &ie_rb, 1U)) {
    return false;
  }
  return get_le32(timing) == nbtcfg &&
      get_le32(timing + 4) == dbtcfg &&
      (get_le32(timing + 8) & 0x00037F00U) == tdc &&
      (get_le32(tx_rb) & 0xFFE00080U) == tx_ctrl &&
      (get_le32(rx_rb) & 0xFF000009U) == rx_ctrl &&
      get_le32(flt) == filter_obj &&
      get_le32(flt + 4) == filter_mask &&
      flt_ctrl == filter_ctrl &&
      ie_rb == int_enable;
}

// 状态和对应 UA 连读。UA 是以字节计的 RAM 偏移，配置模式下不可用。
static bool fifo_object(unsigned sta, unsigned *addr) {
  uint8_t pair[8];
  if (!read_bytes(sta, pair, sizeof(pair))) return false;
  if (sta == RX_STA && (pair[0] & RX_OVERFLOW)) {
    ++g_can4_diag.rx_overflows;
    if (!write_byte(RX_STA, 0)) return false;
  }
  if (!(pair[0] & FIFO_AVAILABLE)) return false;
  uint32_t ua = get_le32(pair + 4);
  unsigned first = sta == TX_STA ? 0 : TX_SLOTS * OBJECT_BYTES;
  unsigned end = sta == TX_STA ? TX_SLOTS * OBJECT_BYTES : (TX_SLOTS + RX_SLOTS) * OBJECT_BYTES;
  if (ua < first || ua >= end || ua % OBJECT_BYTES != 0) return io_fault(sta + 4);
  *addr = RAM + ua;
  return true;
}

static bool sample_bus_and_count_bus_off(uint32_t now_ms, bool allow_early_flush);

static uint32_t tx_estimated_spi_bytes(uint8_t payload_size) {
  const uint32_t aligned = ((uint32_t)payload_size + 3U) & ~3U;
  // TX_STA/UA(13B) + RAM WRITE_CRC(13B + aligned) + UINC WRITE_CRC(6B) + UA readback(9B)
  return 41U + aligned;
}

static bool send_object(const can_tx_frame_t *f, uint8_t dlc) {
  unsigned addr;
  if (!fifo_object(TX_STA, &addr)) return false;
  uint8_t object[OBJECT_BYTES] = {0};
  uint32_t id = f->can_id;
  if (f->is_extended) id = (id >> 18) | ((id & 0x3ffffU) << 11);
  put_le32(object, id);
  object[4] = dlc | (f->is_extended ? IDE : 0) | (f->is_fd ? FDF : 0) | (f->is_brs ? BRS : 0);
  memcpy(object + 8, f->data, f->size);
  unsigned bytes = 8U + ((f->size + 3U) & ~3U);
  if (!write_bytes(addr, object, bytes) || !write_byte(TX_CTRL + 1, UINC | TXREQ)) return false;
  // SPI 写指令没有从机应答。确认芯片真的推进写指针，断线时不会把 P0 记为成功。
  uint8_t ua[4];
  if (!read_bytes(TX_STA + 4, ua, 4)) return false;
  uint32_t expected = (addr - RAM + OBJECT_BYTES) % (TX_SLOTS * OBJECT_BYTES);
  if (get_le32(ua) == expected) return true;
  // 在线态下若恰逢 Bus-Off 导致硬件复位/变动 TX 指针，先按 TREC/TXBOERR 分类，不误判芯片 IO_FAULT。
  if (g_can4_diag.stage == ONLINE && sample_bus_and_count_bus_off(g_last_drain_ms, true)) {
    const bool bo_detected = (g_can4_diag.trec & TXBO) != 0U ||
        (g_can4_diag.bdiag1 & ((uint32_t)TXBOERR << 16U)) != 0U;
    if (bo_detected) {
      return false;
    }
  }
  return io_fault(TX_STA + 4);
}

// 消费远程帧，其数据不交给上层。只有 UINC 成功后才发布帧。
// 两段式读取：首段 20B（8B 头 + 12B 数据，25B SPI 轮询，不阻塞 RT 任务），超 12B 再补读尾部。
enum rx_result { RX_STOP, RX_IGNORED, RX_DATA };
static enum rx_result receive_object(can_rx_frame_t *f) {
  unsigned addr;
  uint8_t object[OBJECT_BYTES];
  if (!fifo_object(RX_STA, &addr) || !read_bytes(addr, object, RX_FAST_OBJECT_BYTES)) {
    return RX_STOP;
  }
  uint8_t flags = object[4];
  if (flags & (IDE | RTR)) {
    return write_byte(RX_CTRL + 1, UINC) ? RX_IGNORED : RX_STOP;
  }
  f->can_id = get_le32(object) & 0x7ff;
  f->is_fd = (flags & FDF) != 0;
  f->is_brs = f->is_fd && (flags & BRS);
  uint8_t dlc = flags & 15U;
  f->dlc = f->is_fd || dlc <= 8U ? dlc_bytes[dlc] : 8U;
  if (f->dlc > 12U) {
    unsigned tail_bytes = (unsigned)((f->dlc - 12U + 3U) & ~3U);
    if (!read_bytes(addr + RX_FAST_OBJECT_BYTES, object + RX_FAST_OBJECT_BYTES, tail_bytes)) {
      return RX_STOP;
    }
  }
  if (!write_byte(RX_CTRL + 1, UINC)) return RX_STOP;
  memcpy(f->data, object + 8, f->dlc);
  return RX_DATA;
}

static bool loopback(void) {
  can_tx_frame_t probe = {
    .can_id = 0x5a5, .is_fd = true, .is_brs = true, .size = 64
  };
  for (unsigned i = 0; i < probe.size; ++i) probe.data[i] = (uint8_t)(0xa5U ^ (29U * i));
  if (!set_mode(INTERNAL_LOOPBACK) || can4_irq_asserted() || !send_object(&probe, 15)) return false;
  for (unsigned i = 0; i < 8; ++i) {
    if (can4_irq_asserted()) {
      can_rx_frame_t f = {0};
      if (receive_object(&f) != RX_DATA || !f.is_fd || !f.is_brs || f.can_id != probe.can_id ||
          f.dlc != probe.size || memcmp(f.data, probe.data, probe.size) != 0) return false;
      for (unsigned wait = 0; can4_irq_asserted() && wait < 3; ++wait) can4_init_delay_ms(1);
      return !can4_irq_asserted();
    }
    can4_init_delay_ms(1);
  }
  return false;
}

static void reset_runtime_recovery(void) {
  g_reinit_state = R_IDLE;
  g_backoff_armed = false;
  clear_online_bus_flags();
  g_ext_power_on = false;
  g_ext_power_sampled = false;
  g_spi_ready = false;
  g_ext_power_low_streak = 0U;
  g_power_cycle_streak = 0U;
  g_fail_streak = 0U;
  g_tx_stall_since_ms = 0U;
  g_last_health_ms = 0U;
  g_last_bus_diag_ms = 0U;
  g_ext_power_last_ms = 0U;
  g_last_attempt_ms = 0U;
  g_step_start_ms = 0U;
  g_poll_count = 0U;
}

static bool update_ext_power(uint32_t now_ms, bool force) {
  if (!force && g_ext_power_sampled &&
      (uint32_t)(now_ms - g_ext_power_last_ms) < EXT_POWER_POLL_MS) {
    return g_ext_power_on;
  }
  g_ext_power_sampled = true;
  g_ext_power_last_ms = now_ms;
  uint32_t mv = 0U;
  if (!can4_ext_power_mv(&mv)) {
    return g_ext_power_on;
  }
  g_can4_diag.ext_power_mv = mv;
  if (g_ext_power_on) {
    if (mv < CAN4_EXT_POWER_OFF_MV) {
      if (g_ext_power_low_streak < EXT_POWER_OFF_CONFIRM) {
        ++g_ext_power_low_streak;
      }
      if (!force && g_ext_power_low_streak < EXT_POWER_OFF_CONFIRM) {
        return true;
      }
      g_ext_power_on = false;
      g_spi_ready = false;
      g_ext_power_low_streak = 0U;
      g_power_cycle_streak = 0U;
      can4_spi_power_set(false);
      if (g_can4_diag.stage == ONLINE) {
        ++g_can4_diag.tx_flushes;
      }
      g_can4_diag.stage = NO_EXT_POWER;
      g_reinit_state = R_IDLE;
      g_backoff_armed = false;
      g_fail_streak = 0U;
      clear_online_bus_flags();
      return false;
    }
    g_ext_power_low_streak = 0U;
    return true;
  }
  if (mv >= CAN4_EXT_POWER_ON_MV) {
    g_ext_power_on = true;
    g_spi_ready = false;
    g_ext_power_low_streak = 0U;
    g_power_cycle_streak = 0U;
    can4_spi_power_set(true);
    g_can4_diag.stage = INIT_SPI;
    g_fail_streak = 0U;
    g_backoff_armed = true;
    g_step_start_ms = now_ms;
    g_reinit_state = R_POWER_ON;
    return true;
  }
  return false;
}

static bool probe_reset_and_configure(void) {
  uint8_t osc[4], device[4];
  if (!read_bytes(OSC, osc, 4) || !read_bytes(DEVID, device, 4)) return false;
  g_can4_diag.device_id = get_le32(device);
  if ((get_le32(osc) & 0x411U) != 0x400U || (get_le32(device) & ~0xffU) != 0) return false;
  g_can4_diag.stage = INIT_TIMING;
  return configure();
}

static bool send_loopback_probe(void) {
  can_tx_frame_t probe = {
    .can_id = 0x5a5, .is_fd = true, .is_brs = true, .size = 64
  };
  for (unsigned i = 0; i < probe.size; ++i) probe.data[i] = (uint8_t)(0xa5U ^ (29U * i));
  return !can4_irq_asserted() && send_object(&probe, 15);
}

static bool verify_loopback_probe(void) {
  can_rx_frame_t f = {0};
  if (receive_object(&f) != RX_DATA || !f.is_fd || !f.is_brs ||
      f.can_id != 0x5a5U || f.dlc != 64U) {
    return false;
  }
  for (unsigned i = 0; i < 64U; ++i) {
    if (f.data[i] != (uint8_t)(0xa5U ^ (29U * i))) return false;
  }
  return true;
}

static void fail_reinit_attempt(uint32_t now_ms) {
  ++g_fail_streak;
  g_last_attempt_ms = now_ms;
  g_backoff_armed = true;
  g_reinit_state = R_IDLE;
}

static void step_reinit(uint32_t now_ms) {
  switch (g_reinit_state) {
  case R_IDLE: {
    if (!g_backoff_armed) {
      g_last_attempt_ms = now_ms;
      g_backoff_armed = true;
      return;
    }
    uint32_t shift = g_power_cycle_streak > 4U ? 4U : g_power_cycle_streak;
    uint32_t backoff_ms = REINIT_BACKOFF_MS << shift;
    if (backoff_ms > REINIT_MAX_BACKOFF_MS) backoff_ms = REINIT_MAX_BACKOFF_MS;
    // 前两次软件重初始化保持 20ms 短退避，避免单次瞬态 CRC 错直接跌入 1000ms 退避触发 100ms 电机离线。
    if (g_fail_streak < POWER_CYCLE_FAIL_THRESHOLD && g_power_cycle_streak == 0U) {
      backoff_ms = FIRST_REINIT_DELAY_MS;
    }
    if ((uint32_t)(now_ms - g_last_attempt_ms) < backoff_ms) return;
    g_last_attempt_ms = now_ms;
    ++g_can4_diag.reinit_attempts;
    if (g_fail_streak >= POWER_CYCLE_FAIL_THRESHOLD) {
      can4_spi_power_set(false);
      g_spi_ready = false;
      ++g_can4_diag.power_cycles;
      if (g_power_cycle_streak < 4U) ++g_power_cycle_streak;
      g_step_start_ms = now_ms;
      g_reinit_state = R_POWER_OFF;
      return;
    }
    if (!g_spi_ready) {
      g_can4_diag.stage = INIT_SPI;
      if (!can4_spi_init()) {
        fail_reinit_attempt(now_ms);
        return;
      }
      g_spi_ready = true;
    }
    g_can4_diag.stage = INIT_RESET;
    if (!write_byte(CON + 3, CONFIG | 8U)) {
      fail_reinit_attempt(now_ms);
      return;
    }
    g_poll_count = 0U;
    g_reinit_state = R_WAIT_CONFIG;
    return;
  }

  case R_POWER_OFF:
    if ((uint32_t)(now_ms - g_step_start_ms) < POWER_OFF_MS) return;
    if (!update_ext_power(now_ms, true)) return;
    can4_spi_power_set(true);
    g_spi_ready = false;
    g_step_start_ms = now_ms;
    g_reinit_state = R_POWER_ON;
    return;

  case R_POWER_ON:
    if ((uint32_t)(now_ms - g_step_start_ms) < POWER_ON_MS) return;
    if (!can4_spi_init()) {
      fail_reinit_attempt(now_ms);
      return;
    }
    g_spi_ready = true;
    g_fail_streak = 0U;
    g_can4_diag.stage = INIT_RESET;
    if (!write_byte(CON + 3, CONFIG | 8U)) {
      fail_reinit_attempt(now_ms);
      return;
    }
    g_poll_count = 0U;
    g_reinit_state = R_WAIT_CONFIG;
    return;

  case R_WAIT_CONFIG: {
    uint8_t status;
    if (!read_bytes(CON + 2, &status, 1)) {
      fail_reinit_attempt(now_ms);
      return;
    }
    if ((status >> 5) == CONFIG) {
      uint8_t reset[2] = {0}, reply[2];
      if (!can4_spi_transfer(reset, reply, 2, false)) {
        ++g_can4_diag.spi_errors;
        fail_reinit_attempt(now_ms);
        return;
      }
      g_step_start_ms = now_ms;
      g_reinit_state = R_WAIT_RESET;
      return;
    }
    if (++g_poll_count >= 12U) fail_reinit_attempt(now_ms);
    return;
  }

  case R_WAIT_RESET:
    if ((uint32_t)(now_ms - g_step_start_ms) < RESET_SETTLE_MS) return;
    if (!probe_reset_and_configure()) {
      fail_reinit_attempt(now_ms);
      return;
    }
    g_can4_diag.stage = INIT_LOOPBACK;
    if (!write_byte(CON + 3, INTERNAL_LOOPBACK)) {
      fail_reinit_attempt(now_ms);
      return;
    }
    g_poll_count = 0U;
    g_reinit_state = R_WAIT_LOOPBACK_MODE;
    return;

  case R_WAIT_LOOPBACK_MODE: {
    uint8_t status;
    if (!read_bytes(CON + 2, &status, 1)) {
      fail_reinit_attempt(now_ms);
      return;
    }
    if ((status >> 5) == INTERNAL_LOOPBACK) {
      if (!send_loopback_probe()) {
        fail_reinit_attempt(now_ms);
        return;
      }
      g_poll_count = 0U;
      g_reinit_state = R_WAIT_LOOPBACK_RX;
      return;
    }
    if (++g_poll_count >= 12U) fail_reinit_attempt(now_ms);
    return;
  }

  case R_WAIT_LOOPBACK_RX:
    if (can4_irq_asserted()) {
      if (!verify_loopback_probe()) {
        fail_reinit_attempt(now_ms);
        return;
      }
      g_poll_count = 0U;
      g_reinit_state = R_WAIT_LOOPBACK_CLR;
      return;
    }
    if (++g_poll_count >= 8U) fail_reinit_attempt(now_ms);
    return;

  case R_WAIT_LOOPBACK_CLR:
    if (!can4_irq_asserted()) {
      g_can4_diag.stage = INIT_NORMAL;
      if (!write_byte(CON + 3, CONFIG | 8U)) {
        fail_reinit_attempt(now_ms);
        return;
      }
      g_poll_count = 0U;
      g_reinit_state = R_WAIT_NORMAL_CFG;
      return;
    }
    if (++g_poll_count >= 3U) fail_reinit_attempt(now_ms);
    return;

  case R_WAIT_NORMAL_CFG: {
    uint8_t status;
    if (!read_bytes(CON + 2, &status, 1)) {
      fail_reinit_attempt(now_ms);
      return;
    }
    if ((status >> 5) == CONFIG) {
      if (!write_byte(CON + 3, NORMAL)) {
        fail_reinit_attempt(now_ms);
        return;
      }
      g_poll_count = 0U;
      g_reinit_state = R_WAIT_NORMAL;
      return;
    }
    if (++g_poll_count >= 12U) fail_reinit_attempt(now_ms);
    return;
  }

  case R_WAIT_NORMAL: {
    uint8_t status;
    if (!read_bytes(CON + 2, &status, 1)) {
      fail_reinit_attempt(now_ms);
      return;
    }
    if ((status >> 5) == NORMAL) {
      g_can4_diag.stage = ONLINE;
      ++g_can4_diag.reinit_successes;
      g_fail_streak = 0U;
      g_power_cycle_streak = 0U;
      clear_online_bus_flags();
      g_last_health_ms = now_ms;
      g_last_bus_diag_ms = now_ms;
      g_reinit_state = R_IDLE;
      return;
    }
    if (++g_poll_count >= 12U) fail_reinit_attempt(now_ms);
    return;
  }

  default:
    fail_reinit_attempt(now_ms);
    return;
  }
}

static bool sample_bus_diag(void) {
  uint8_t buf[12];
  if (!read_bytes(TREC, buf, sizeof(buf))) return false;
  g_can4_diag.trec = get_le32(buf);
  g_can4_diag.bdiag0 = get_le32(buf + 4);
  g_can4_diag.bdiag1 = get_le32(buf + 8);
  return true;
}

static bool flush_tx_fifo_in_place(uint32_t now_ms) {
  // TXREQ=0 + FRESET=1：就地冲刷积压旧帧，不切 CONFIG、不断电；
  // 跨拍确认 FRESET 自清且 TX FIFO 空前阻断新提交，防止复位抹掉新写入的 P0 帧。
  if (!write_byte(TX_CTRL + 1, FRESET)) return false;
  ++g_can4_diag.tx_flushes;
  g_freset_pending = true;
  g_freset_started_ms = now_ms;
  g_flush_unconfirmed = true;
  return true;
}

static bool sample_bus_and_count_bus_off(uint32_t now_ms, bool allow_early_flush) {
  if (!sample_bus_diag()) return false;
  const bool sticky = (g_can4_diag.bdiag1 & ((uint32_t)TXBOERR << 16U)) != 0U;
  const bool now_bo = (g_can4_diag.trec & TXBO) != 0U;
  // 同一次 Bus-Off 去重：TXBO 进入沿记一次并置 episode 标志；恢复时置位的 TXBOERR 仅在未于进入沿计过时补记。
  bool bus_off_event = false;
  if (now_bo) {
    if (!g_prev_txbo) {
      bus_off_event = true;
      g_bus_off_counted_in_episode = true;
    }
  } else {
    if (sticky && !g_bus_off_counted_in_episode) {
      bus_off_event = true;
    }
    g_bus_off_counted_in_episode = false;
  }
  g_prev_txbo = now_bo;
  if (bus_off_event) {
    ++g_can4_diag.bus_off_count;
  }
  if (sticky && !write_byte(BDIAG1_TXBO_BYTE, 0U)) {
    return false;
  }
  if (allow_early_flush && !g_flush_unconfirmed && !g_freset_pending) {
    const bool bus_fault = (g_can4_diag.trec & (TXBP | TXBO)) != 0U;
    if (bus_off_event || bus_fault) {
      // 故障态检查 TX FIFO 非空位（TFERFFIF=0），覆盖仅积压 1..7 帧未满槽的 NACK 场景。
      uint8_t tx_sta = 0U;
      if (!read_bytes(TX_STA, &tx_sta, 1)) return false;
      if ((tx_sta & TX_FIFO_EMPTY) == 0U) {
        if (!flush_tx_fifo_in_place(now_ms)) return false;
      }
    }
  }
  return true;
}

static void check_online_health(uint32_t now_ms) {
  if (g_freset_pending) {
    // 单次 32 位对齐 8B 连读 CiFIFOCON1(0x05C) + CiFIFOSTA1(0x060)，确认 FRESET 自清且 FIFO 空。
    uint8_t ctrl_sta[8];
    if (!read_bytes(TX_CTRL, ctrl_sta, sizeof(ctrl_sta))) return;
    if ((ctrl_sta[1] & FRESET) == 0U && (ctrl_sta[4] & TX_FIFO_EMPTY) != 0U) {
      g_freset_pending = false;
      g_tx_full_streak = 0U;
      g_tx_stall_active = false;
      return;
    }
    if ((uint32_t)(now_ms - g_freset_started_ms) >= FRESET_TIMEOUT_MS) {
      g_freset_pending = false;
      ++g_can4_diag.tx_stalls;
      g_fail_streak = 0U;
      g_backoff_armed = false;
      (void)io_fault(TX_CTRL + 1);
    }
    return;
  }
  if (g_tx_full_streak >= TX_STALL_MIN_REJECTS) {
    if (!g_tx_stall_active) {
      g_tx_stall_active = true;
      g_tx_stall_since_ms = now_ms;
    } else if ((uint32_t)(now_ms - g_tx_stall_since_ms) >= TX_STALL_MS) {
      uint8_t tx_sta = 0U;
      if (!read_bytes(TX_STA, &tx_sta, 1)) return;
      g_tx_full_streak = 0U;
      g_tx_stall_active = false;
      if ((tx_sta & FIFO_AVAILABLE) == 0U) {
        if (!sample_bus_and_count_bus_off(now_ms, false)) return;
        const bool bus_fault = (g_can4_diag.trec & (TXBP | TXBO)) != 0U;
        if (bus_fault && !g_flush_unconfirmed) {
          (void)flush_tx_fifo_in_place(now_ms);
          return;
        }
        ++g_can4_diag.tx_stalls;
        g_fail_streak = 0U;
        g_backoff_armed = false;
        (void)io_fault(TX_STA);
        return;
      }
    }
  }
  // 在途 Bus-Off（TXBO=1）期间每 1ms 跟踪恢复，恢复瞬间即清 episode 标志并放行软件队列中的 P0。
  if (g_prev_txbo) {
    g_last_bus_diag_ms = now_ms;
    (void)sample_bus_and_count_bus_off(now_ms, true);
    return;
  }
  // CON 模式检查（500ms）与 TREC/BDIAG 采样（20ms）互斥，不增加单拍 SPI 最坏耗时。
  if ((uint32_t)(now_ms - g_last_health_ms) >= HEALTH_CHECK_MS) {
    g_last_health_ms = now_ms;
    uint8_t status;
    if (!read_bytes(CON + 2, &status, 1)) return;
    if ((status >> 5) != NORMAL) {
      ++g_can4_diag.mode_faults;
      g_fail_streak = 0U;
      g_backoff_armed = false;
      (void)io_fault(CON + 2);
      return;
    }
  } else if ((uint32_t)(now_ms - g_last_bus_diag_ms) >= BUS_DIAG_MS) {
    g_last_bus_diag_ms = now_ms;
    (void)sample_bus_and_count_bus_off(now_ms, true);
  }
}

bool mcp2518fd_init(void) {
  g_can4_diag = (struct can4_diagnostics){.stage = INIT_SPI};
  reset_runtime_recovery();
  uint32_t mv = 0U;
  const bool sampled = can4_ext_power_mv(&mv);
  g_can4_diag.ext_power_mv = sampled ? mv : 0U;
  if (!sampled || mv < CAN4_EXT_POWER_ON_MV) {
    g_can4_diag.stage = NO_EXT_POWER;
    can4_spi_power_set(false);
    return false;
  }
  g_ext_power_on = true;
  can4_spi_power_set(true);
  can4_init_delay_ms(POWER_ON_MS);
  if (!can4_spi_init()) return false;
  g_spi_ready = true;
  g_can4_diag.stage = INIT_RESET;
  if (!reset_controller()) return false;
  g_can4_diag.stage = INIT_TIMING;
  if (!configure()) return false;
  g_can4_diag.stage = INIT_LOOPBACK;
  if (!loopback()) return false;
  g_can4_diag.stage = INIT_NORMAL;
  if (!set_mode(CONFIG) || !set_mode(NORMAL)) return false;
  g_tick_spi_bytes = 0U;
  g_tick_spi_budget = TICK_SPI_BYTE_BUDGET;
  g_can4_diag.stage = ONLINE;
  return true;
}

bool mcp2518fd_ready(void) { return g_can4_diag.stage == ONLINE; }
uint32_t mcp2518fd_rx_overflows(void) { return g_can4_diag.rx_overflows; }
uint32_t mcp2518fd_bus_off_count(void) { return g_can4_diag.bus_off_count; }
uint32_t mcp2518fd_tx_flush_count(void) { return g_can4_diag.tx_flushes; }

void mcp2518fd_copy_diag(mcp2518fd_diag_t *out) {
  if (!out) return;
  out->stage = g_can4_diag.stage;
  out->trec = g_can4_diag.trec;
  out->spi_errors = g_can4_diag.spi_errors;
  out->crc_errors = g_can4_diag.crc_errors;
  out->reinit_attempts = g_can4_diag.reinit_attempts;
  out->power_cycles = g_can4_diag.power_cycles;
  out->tx_stalls = g_can4_diag.tx_stalls;
  out->tx_flushes = g_can4_diag.tx_flushes;
}

bool mcp2518fd_transmit(const can_tx_frame_t *frame, uint8_t dlc) {
  // FRESET 确认中或在途 Bus-Off（g_prev_txbo）期间均把 P0/TX 留在软件调度器队列，恢复后再上线。
  if (!mcp2518fd_ready() || g_freset_pending || g_prev_txbo || !frame || dlc > 15U ||
      dlc_bytes[dlc] != frame->size ||
      (!frame->is_fd && (frame->size > 8U || frame->is_brs)) ||
      frame->can_id > (frame->is_extended ? 0x1fffffffU : 0x7ffU)) return false;
  // 共享单拍 SPI 字节/时间预算：RX 与超时重试已耗尽预算时推迟到下一 1ms 拍，不计 TX 满拒绝。
  if (g_tick_spi_bytes + tx_estimated_spi_bytes(frame->size) > g_tick_spi_budget) {
    return false;
  }
  if (!send_object(frame, dlc)) {
    if (g_can4_diag.stage == ONLINE && !g_freset_pending && !g_prev_txbo &&
        g_spi_deferred_errors == 0U && g_tx_full_streak < UINT32_MAX) {
      ++g_tx_full_streak;
    }
    return false;
  }
  g_tx_full_streak = 0U;
  g_tx_stall_active = false;
  g_flush_unconfirmed = false;
  ++g_can4_diag.tx_submitted;
  return true;
}

void mcp2518fd_drain_budget(can_rx_ring_t *ring, uint32_t now_ms,
    uint32_t rx_byte_budget, uint32_t tick_byte_budget) {
  g_last_drain_ms = now_ms;
  g_tick_spi_bytes = 0U;
  g_tick_spi_budget = (tick_byte_budget > 0U && tick_byte_budget <= TICK_SPI_BYTE_BUDGET)
      ? tick_byte_budget : TICK_SPI_BYTE_BUDGET;
  uint32_t rx_limit = (rx_byte_budget > 0U && rx_byte_budget <= RX_SPI_BYTE_BUDGET)
      ? rx_byte_budget : RX_SPI_BYTE_BUDGET;
  if (rx_limit > g_tick_spi_budget) {
    rx_limit = g_tick_spi_budget;
  }
  if (!update_ext_power(now_ms, false)) return;
  if (!mcp2518fd_ready()) {
    step_reinit(now_ms);
    return;
  }
  check_online_health(now_ms);
  if (!mcp2518fd_ready()) return;
  unsigned drained = 0U;
  for (unsigned guard = 0U;
       guard < RX_SLOTS && drained < RX_BUDGET &&
       g_tick_spi_bytes + RX_MIN_FRAME_SPI_BYTES <= rx_limit &&
       can4_irq_asserted();
       ++guard) {
    can_rx_frame_t f = {.bus_index = FIRMWARE_CAN4_INDEX, .rx_tick_ms = now_ms};
    enum rx_result result = receive_object(&f);
    if (result == RX_STOP) break;
    if (result == RX_IGNORED) continue;
    ++drained;
    ++g_can4_diag.rx_frames;
    g_can4_diag.last_rx_id = f.can_id;
    (void)can_rx_ring_push_from_isr(ring, &f);
  }
}

void mcp2518fd_drain(can_rx_ring_t *ring, uint32_t now_ms) {
  mcp2518fd_drain_budget(ring, now_ms, RX_SPI_BYTE_BUDGET, TICK_SPI_BYTE_BUDGET);
}

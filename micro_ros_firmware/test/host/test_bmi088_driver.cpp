// BMI088 驱动回归：真实 lib/board/src/bmi088_driver.c + 本文件提供的假 SPI
// 中间层（寄存器数组回放），锁定温度解码与“失败必写 NaN”契约。
//
// 关键回归：TEMP_M/TEMP_L = 0x00,0x00 是 23.0°C 常温，不是总线故障。

#include "bmi088_driver.h"
#include "bmi088_middleware.h"
#include "bmi088_reg.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

constexpr int kChipNone = -1;
constexpr int kChipAccel = 0;
constexpr int kChipGyro = 1;

int g_chip = kChipNone;
uint8_t g_addr = 0U;
int g_addr_run = 0;
bool g_expect_dummy = false;
uint8_t g_accel_regs[128] = {};
uint8_t g_gyro_regs[128] = {};

bool near(float actual, float expected, float tolerance = 1.0e-5f) {
  if (std::fabs(actual - expected) <= tolerance) {
    return true;
  }
  std::fprintf(stderr, "actual=%f expected=%f tolerance=%f\n", actual,
      expected, tolerance);
  return false;
}

void set_temp_bytes(uint8_t m, uint8_t l) {
  g_accel_regs[BMI088_TEMP_M] = m;
  g_accel_regs[BMI088_TEMP_L] = l;
}

// 按 11-bit 原始码编码温度（T = raw * 0.125 + 23）。
void set_temp_c(float temp_c) {
  const long raw = std::lround(
      (temp_c - BMI088_TEMP_OFFSET) / BMI088_TEMP_FACTOR);
  const uint16_t raw_u = static_cast<uint16_t>(raw & 0x7FFL);
  set_temp_bytes(static_cast<uint8_t>(raw_u >> 3),
      static_cast<uint8_t>((raw_u & 0x7U) << 5));
}

void reset_fake(void) {
  g_chip = kChipNone;
  g_addr = 0U;
  g_addr_run = 0;
  g_expect_dummy = false;
  std::memset(g_accel_regs, 0, sizeof(g_accel_regs));
  std::memset(g_gyro_regs, 0, sizeof(g_gyro_regs));

  g_accel_regs[BMI088_ACC_CHIP_ID] = BMI088_ACC_CHIP_ID_VALUE;
  // X 轴 1g：raw = 5460 = 0x1554，避免命中“加速度数据全 0/全 FF”哨兵。
  g_accel_regs[BMI088_ACCEL_XOUT_L] = 0x54U;
  g_accel_regs[BMI088_ACCEL_XOUT_M] = 0x15U;

  g_gyro_regs[BMI088_GYRO_CHIP_ID] = BMI088_GYRO_CHIP_ID_VALUE;
  // X = 500°/s（raw 8192 = 0x2000），Z = 250°/s（raw 4096 = 0x1000）。
  g_gyro_regs[0x02] = 0x00U;  // GYRO_X_L
  g_gyro_regs[0x03] = 0x20U;  // GYRO_X_H
  g_gyro_regs[0x06] = 0x00U;  // GYRO_Z_L
  g_gyro_regs[0x07] = 0x10U;  // GYRO_Z_H

  set_temp_c(23.0f);
}

} // namespace

extern "C" {

// ---- 假中间层：按 BMI088 SPI 帧序回放寄存器数组 -------------------------
void BMI088_GPIO_init(void) {}

bool BMI088_com_init(void) {
  return true;
}

void BMI088_delay_ms(uint16_t ms) {
  (void)ms;
}

void BMI088_delay_us(uint16_t us) {
  (void)us;
}

void BMI088_ACCEL_NS_L(void) {
  g_chip = kChipAccel;
  g_addr_run = 0;
  g_expect_dummy = false;
}

void BMI088_ACCEL_NS_H(void) {}

void BMI088_GYRO_NS_L(void) {
  g_chip = kChipGyro;
  g_addr_run = 0;
  g_expect_dummy = false;
}

void BMI088_GYRO_NS_H(void) {}

uint8_t BMI088_read_write_byte(uint8_t byte) {
  if ((byte & 0x80U) != 0U) {
    // 读命令：记录寄存器地址并计数。ACC 单寄存器读在地址后需 1 个 dummy；
    // ACC 多寄存器读由宏 + 函数各发一次地址（addr_run == 2），随后直接是数据；
    // GYRO 单/多寄存器读都没有 dummy。
    g_addr = static_cast<uint8_t>(byte & 0x7FU);
    ++g_addr_run;
    g_expect_dummy = (g_chip == kChipAccel && g_addr_run == 1);
    return 0x00U;
  }
  if (g_expect_dummy) {
    g_expect_dummy = false;
    return 0x00U;
  }
  uint8_t value = 0U;
  if (g_chip == kChipGyro) {
    value = g_gyro_regs[g_addr];
  } else {
    value = g_accel_regs[g_addr];
  }
  if (g_addr < 127U) {
    ++g_addr;  // 多字节读自动递增
  }
  g_addr_run = 0;
  return value;
}

} // extern "C"

static void test_room_temperature_is_not_bus_fault(void) {
  reset_fake();
  set_temp_bytes(0x00U, 0x00U);  // raw = 0 → 23.0°C
  float gyro[3] = {};
  float accel[3] = {};
  float temp = NAN;
  assert(BMI088_read(gyro, accel, &temp));
  assert(!std::isnan(temp));
  assert(near(temp, 23.0f));

  // 同一帧的加速度/角速度换算必须保持原有量纲。
  assert(near(accel[0], 1.0f, 1.0e-4f));
  assert(near(accel[1], 0.0f));
  assert(near(accel[2], 0.0f));
  assert(near(gyro[0], 500.0f, 1.0e-3f));
  assert(near(gyro[1], 0.0f));
  assert(near(gyro[2], 250.0f, 1.0e-3f));
}

static void test_sentinel_temperature_bytes(void) {
  float gyro[3] = {};
  float accel[3] = {};

  // 0xFF,0xFF：传感器未驱动哨兵值。
  reset_fake();
  set_temp_bytes(0xFFU, 0xFFU);
  float temp = 123.0f;
  assert(!BMI088_read(gyro, accel, &temp));
  assert(std::isnan(temp));

  // 0x800 是 12-bit 哨兵；11-bit 解码下同一哨兵落到 raw 0x400（-105°C）。
  // 驱动必须拒绝该非法码而不是把 -105°C 交给 PID / 安全状态机。
  reset_fake();
  set_temp_bytes(0x80U, 0x00U);
  temp = 123.0f;
  assert(!BMI088_read(gyro, accel, &temp));
  assert(std::isnan(temp));
}

static void test_temperature_decode(void) {
  float gyro[3] = {};
  float accel[3] = {};
  float temp = NAN;

  reset_fake();
  set_temp_c(40.0f);
  assert(BMI088_read(gyro, accel, &temp));
  assert(near(temp, 40.0f));

  reset_fake();
  set_temp_c(0.0f);
  assert(BMI088_read(gyro, accel, &temp));
  assert(near(temp, 0.0f));

  reset_fake();
  set_temp_c(-10.0f);
  assert(BMI088_read(gyro, accel, &temp));
  assert(near(temp, -10.0f));
}

static void test_accel_chip_id_mismatch(void) {
  reset_fake();
  g_accel_regs[BMI088_ACC_CHIP_ID] = 0x00U;
  float gyro[3] = {};
  float accel[3] = {};
  float temp = 123.0f;
  assert(!BMI088_read(gyro, accel, &temp));
  assert(std::isnan(temp));
}

static void test_accel_data_sentinels(void) {
  float gyro[3] = {};
  float accel[3] = {};
  float temp = 123.0f;

  // 加速度寄存器全 0：断线/未初始化。
  reset_fake();
  for (uint8_t reg = BMI088_ACCEL_XOUT_L; reg <= BMI088_ACCEL_ZOUT_M; ++reg) {
    g_accel_regs[reg] = 0x00U;
  }
  assert(!BMI088_read(gyro, accel, &temp));
  assert(std::isnan(temp));

  // 加速度寄存器全 0xFF：MISO 常高。
  reset_fake();
  for (uint8_t reg = BMI088_ACCEL_XOUT_L; reg <= BMI088_ACCEL_ZOUT_M; ++reg) {
    g_accel_regs[reg] = 0xFFU;
  }
  temp = 123.0f;
  assert(!BMI088_read(gyro, accel, &temp));
  assert(std::isnan(temp));
}

static void test_gyro_chip_id_mismatch(void) {
  reset_fake();
  g_gyro_regs[BMI088_GYRO_CHIP_ID] = 0x00U;
  float gyro[3] = {};
  float accel[3] = {};
  float temp = 123.0f;
  assert(!BMI088_read(gyro, accel, &temp));
  assert(std::isnan(temp));
}

int main() {
  test_room_temperature_is_not_bus_fault();
  test_sentinel_temperature_bytes();
  test_temperature_decode();
  test_accel_chip_id_mismatch();
  test_accel_data_sentinels();
  test_gyro_chip_id_mismatch();
  std::printf("test_bmi088_driver: ok\n");
  return 0;
}

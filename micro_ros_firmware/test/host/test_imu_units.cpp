// IMU 单位边界回归：BMI088 驱动给出 °/s，Mahony 与 ROS 输出必须使用 rad/s。

#include "imu.h"
extern "C" {
#include "MahonyAHRS.h"
}

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

static bool g_mock_read_ok = true;
static float g_mock_gyro[3] = {0.0f, 0.0f, 1.0f};
static float g_mock_accel[3] = {0.0f, 0.0f, 0.0f};

extern "C" uint8_t BMI088_init(void) {
  return 0U;
}

extern "C" bool BMI088_read(float gyro[3], float accel[3], float *temperature) {
  if (!g_mock_read_ok) {
    return false;
  }
  gyro[0] = g_mock_gyro[0];
  gyro[1] = g_mock_gyro[1];
  gyro[2] = g_mock_gyro[2];
  accel[0] = g_mock_accel[0];
  accel[1] = g_mock_accel[1];
  accel[2] = g_mock_accel[2];
  *temperature = 25.0f;
  return true;
}

static bool near(float actual, float expected, float tolerance) {
  if (std::fabs(actual - expected) <= tolerance) {
    return true;
  }
  std::fprintf(stderr, "actual=%f expected=%f tolerance=%f\n", actual,
      expected, tolerance);
  return false;
}

int main() {
  constexpr float kOneDegreeRad = 3.14159265358979f / 180.0f;
  constexpr int kSamplesPerSecond = 400;

  g_mock_gyro[0] = 0.0f;
  g_mock_gyro[1] = 0.0f;
  g_mock_gyro[2] = 1.0f;
  g_mock_accel[0] = 0.0f;
  g_mock_accel[1] = 0.0f;
  g_mock_accel[2] = 0.0f;

  if (!imu_try_init()) {
    std::fprintf(stderr, "imu_try_init failed\n");
    return 1;
  }
  for (int sample = 0; sample < kSamplesPerSecond; ++sample) {
    if (!imu_update()) {
      std::fprintf(stderr, "imu_update failed at sample %d\n", sample);
      return 1;
    }
  }

  imu_data_t data{};
  imu_get_data(&data);
  if (!near(data.gyro[2], kOneDegreeRad, 1.0e-6f)) {
    return 1;
  }
  if (!near(data.angle[0], kOneDegreeRad, 5.0e-4f)) {
    return 1;
  }
  assert(!imu_gyro_calibrated());

  // 方案 A：静置 400 帧（1g + 小角速度）后应完成陀螺零偏标定并自动扣除。
  assert(imu_try_init());
  g_mock_gyro[0] = 0.5f;
  g_mock_gyro[1] = -0.25f;
  g_mock_gyro[2] = 1.0f;
  g_mock_accel[0] = 0.0f;
  g_mock_accel[1] = 0.0f;
  g_mock_accel[2] = 1.0f;
  for (int sample = 0; sample < 200; ++sample) {
    assert(imu_update_dt(0.0025f));
  }
  // 中途晃动一次应重置标定窗口，不得过早锁存。
  g_mock_gyro[0] = 25.0f;
  assert(imu_update_dt(0.0025f));
  assert(!imu_gyro_calibrated());

  g_mock_gyro[0] = 0.5f;
  for (int sample = 0; sample < 399; ++sample) {
    assert(imu_update_dt(0.0025f));
    assert(!imu_gyro_calibrated());
  }
  assert(imu_update_dt(0.0025f));
  assert(imu_gyro_calibrated());

  float bias[3] = {};
  imu_get_gyro_bias_rad_s(bias);
  assert(near(bias[0], 0.5f * kOneDegreeRad, 1.0e-5f));
  assert(near(bias[1], -0.25f * kOneDegreeRad, 1.0e-5f));
  assert(near(bias[2], 1.0f * kOneDegreeRad, 1.0e-5f));

  imu_get_data(&data);
  assert(near(data.gyro[0], 0.0f, 1.0e-5f));
  assert(near(data.gyro[1], 0.0f, 1.0e-5f));
  assert(near(data.gyro[2], 0.0f, 1.0e-5f));

  // P1 #11: BMI088_read 返回 false 时 imu_update 必须失败。
  g_mock_read_ok = false;
  assert(!imu_update());
  g_mock_read_ok = true;

  // P1 #10: MahonyAHRSupdateIMU 对 NaN / 极小加速度 / 零四元数必须安全。
  float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  MahonyAHRSupdateIMU(q, NAN, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
  assert(std::isfinite(q[0]) && std::isfinite(q[1]) &&
         std::isfinite(q[2]) && std::isfinite(q[3]));
  MahonyAHRSupdateIMU(q, 0.0f, 0.0f, 0.0f, 1e-20f, 1e-20f, 1e-20f);
  assert(std::isfinite(q[0]) && std::isfinite(q[1]) &&
         std::isfinite(q[2]) && std::isfinite(q[3]));
  float q_zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  MahonyAHRSupdateIMU_dt(q_zero, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, -1.0f);
  assert(std::isfinite(q_zero[0]) && near(q_zero[0], 1.0f, 5e-3f));
  return 0;
}

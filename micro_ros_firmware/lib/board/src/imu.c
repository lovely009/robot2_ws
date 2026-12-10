// IMU 传感器聚合模块：BMI088 读取 + Mahony 姿态解算。
// 加热 PWM 与温度 PID 在 sensor_task.cpp 中实现（官方 TempCtrl 任务层）。
// 单位边界：BMI088 保持 gyro °/s、accel g；Mahony 仅将 gyro 转 rad/s，
// accel 在算法内归一化；sensor_msgs 输出 rad/s 与 m/s^2。

#include "imu.h"
#include <math.h>
#include <stddef.h>
#include "bmi088_driver.h"
#include "bmi088_middleware.h"
#include "MahonyAHRS.h"

static float g_gyro[3];
static float g_gyro_bias_deg[3];
static float g_accel[3];
static float g_temp;
static float g_quat[4];
static float g_angle[3];
static volatile bool g_ready = false;
static volatile bool g_gyro_calibrated = false;

static uint16_t g_cal_count = 0U;
static float g_cal_sum_deg[3];
static float g_cal_min_deg[3];
static float g_cal_max_deg[3];

static const float kDeg2Rad = 3.14159265358979f / 180.0f;
static const float kNominalDt = 1.0f / 400.0f;
static const uint16_t kGyroCalSamples = 400U;
static const float kGyroCalMaxAbsDegS = 15.0f;
static const float kGyroCalMaxSpanDegS = 2.5f;
static const float kGyroCalAccelTolG = 0.08f;

static void reset_gyro_cal_window(void) {
  g_cal_count = 0U;
  for (int i = 0; i < 3; ++i) {
    g_cal_sum_deg[i] = 0.0f;
    g_cal_min_deg[i] = 0.0f;
    g_cal_max_deg[i] = 0.0f;
  }
}

static void reset_attitude_state(void) {
  for (int i = 0; i < 3; ++i) {
    g_gyro[i] = 0.0f;
    g_gyro_bias_deg[i] = 0.0f;
    g_accel[i] = 0.0f;
    g_angle[i] = 0.0f;
  }
  g_temp = 0.0f;
  g_quat[0] = 1.0f;
  g_quat[1] = g_quat[2] = g_quat[3] = 0.0f;
  // Mahony 积分项为模块内静态量，四元数由上层持有，两处一起复位。
  MahonyAHRS_reset();
  g_gyro_calibrated = false;
  reset_gyro_cal_window();
}

static void update_gyro_bias_calibration(const float raw_gyro[3], const float accel[3]) {
  if (g_gyro_calibrated) {
    return;
  }
  const float acc_norm_sq = accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2];
  if (!isfinite(acc_norm_sq)) {
    reset_gyro_cal_window();
    return;
  }
  const float acc_norm = sqrtf(acc_norm_sq);
  if (fabsf(acc_norm - 1.0f) > kGyroCalAccelTolG) {
    reset_gyro_cal_window();
    return;
  }
  for (int i = 0; i < 3; ++i) {
    if (!isfinite(raw_gyro[i]) || fabsf(raw_gyro[i]) > kGyroCalMaxAbsDegS) {
      reset_gyro_cal_window();
      return;
    }
    if (g_cal_count == 0U) {
      g_cal_min_deg[i] = raw_gyro[i];
      g_cal_max_deg[i] = raw_gyro[i];
    } else {
      if (raw_gyro[i] < g_cal_min_deg[i]) g_cal_min_deg[i] = raw_gyro[i];
      if (raw_gyro[i] > g_cal_max_deg[i]) g_cal_max_deg[i] = raw_gyro[i];
      if ((g_cal_max_deg[i] - g_cal_min_deg[i]) > kGyroCalMaxSpanDegS) {
        reset_gyro_cal_window();
        return;
      }
    }
    g_cal_sum_deg[i] += raw_gyro[i];
  }
  ++g_cal_count;
  if (g_cal_count >= kGyroCalSamples) {
    for (int i = 0; i < 3; ++i) {
      g_gyro_bias_deg[i] = g_cal_sum_deg[i] / (float)kGyroCalSamples;
    }
    g_gyro_calibrated = true;
    reset_gyro_cal_window();
  }
}

bool imu_try_init(void) {
  // BMI088_delay_ms 通过 bmi088_platform_delay_ms 调用 vTaskDelay，
  // 因此本函数只能在调度器启动后调用。每次调用只尝试一次，重试节奏由 sensor_task 管理。
  g_ready = false;
  BMI088_transport_error_clear();
  const uint8_t init_status = BMI088_init();
  if (init_status != BMI088_NO_ERROR || BMI088_transport_error_latched()) {
    return false;
  }

  reset_attitude_state();
  g_ready = true;
  return true;
}

bool imu_update_dt(float dt_s) {
  if (!g_ready) {
    return false;
  }

  // 先读入栈上临时量，只有整帧校验通过后才提交到全局状态，
  // 避免半帧失败时 g_accel/g_temp 被部分改写。
  float raw_gyro[3] = {0.0f, 0.0f, 0.0f};
  float raw_accel[3] = {0.0f, 0.0f, 0.0f};
  float raw_temp = NAN;
  BMI088_transport_error_clear();
  if (!BMI088_read(raw_gyro, raw_accel, &raw_temp) ||
      BMI088_transport_error_latched()) {
    return false;
  }
  for (int i = 0; i < 3; ++i) {
    g_accel[i] = raw_accel[i];
  }
  g_temp = raw_temp;

  update_gyro_bias_calibration(raw_gyro, g_accel);
  for (int i = 0; i < 3; ++i) {
    g_gyro[i] = raw_gyro[i] - g_gyro_bias_deg[i];
  }

  // BMI088 驱动输出 °/s；Mahony 的四元数微分要求 rad/s。
  MahonyAHRSupdateIMU_dt(g_quat, g_gyro[0] * kDeg2Rad,
      g_gyro[1] * kDeg2Rad, g_gyro[2] * kDeg2Rad,
      g_accel[0], g_accel[1], g_accel[2], dt_s);

  // 四元数 → 欧拉角（yaw/pitch/roll，rad）
  g_angle[0] = atan2f(2.0f * (g_quat[0] * g_quat[3] + g_quat[1] * g_quat[2]),
      2.0f * (g_quat[0] * g_quat[0] + g_quat[1] * g_quat[1]) - 1.0f);
  float sinp = -2.0f * (g_quat[1] * g_quat[3] - g_quat[0] * g_quat[2]);
  if (sinp > 1.0f) sinp = 1.0f;
  else if (sinp < -1.0f) sinp = -1.0f;
  g_angle[1] = asinf(sinp);
  g_angle[2] = atan2f(2.0f * (g_quat[0] * g_quat[1] + g_quat[2] * g_quat[3]),
      2.0f * (g_quat[0] * g_quat[0] + g_quat[3] * g_quat[3]) - 1.0f);
  return true;
}

bool imu_update(void) {
  return imu_update_dt(kNominalDt);
}

void imu_get_data(imu_data_t *out) {
  if (out == NULL) {
    return;
  }
  // 单位换算：°/s → rad/s；g → m/s^2
  const float kGravity = 9.80665f;
  for (int i = 0; i < 3; i++) {
    out->gyro[i] = g_gyro[i] * kDeg2Rad;
    out->accel[i] = g_accel[i] * kGravity;
    out->quat[i] = g_quat[i];
    out->angle[i] = g_angle[i];
  }
  out->quat[3] = g_quat[3];
  out->temp = g_temp;
}

bool imu_ready(void) {
  return g_ready;
}

bool imu_gyro_calibrated(void) {
  return g_gyro_calibrated;
}

void imu_get_gyro_bias_rad_s(float out[3]) {
  if (out == NULL) {
    return;
  }
  for (int i = 0; i < 3; ++i) {
    out[i] = g_gyro_bias_deg[i] * kDeg2Rad;
  }
}

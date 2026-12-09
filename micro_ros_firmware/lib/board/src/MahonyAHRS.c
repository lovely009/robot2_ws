// Madgwick 的实现版 Mahony AHRS（官方 CtrBoard-H7_ALL 例程移植）。
// 支持显式传入 dt_s（默认标称 400 Hz = 0.0025 s，与 BMI088 ODR=400Hz 对齐）。

#include "MahonyAHRS.h"
#include <math.h>
#include <stdint.h>

#define kNominalDt (1.0f / 400.0f)
#define kMinDt 0.0005f
#define kMaxDt 0.05f
#define twoKpDef (2.0f * 0.5f)
#define twoKiDef (2.0f * 0.0f)

static volatile float twoKp = twoKpDef;
static volatile float twoKi = twoKiDef;
static float integralFBx = 0.0f;
static float integralFBy = 0.0f;
static float integralFBz = 0.0f;

static float invSqrt(float x);

void MahonyAHRS_reset(void) {
  integralFBx = 0.0f;
  integralFBy = 0.0f;
  integralFBz = 0.0f;
}

void MahonyAHRSupdateIMU_dt(float q[4], float gx, float gy, float gz, float ax,
    float ay, float az, float dt_s) {
  float recipNorm;
  float halfvx, halfvy, halfvz;
  float halfex, halfey, halfez;
  float qa, qb, qc;

  if (!isfinite(dt_s) || dt_s <= 0.0f) {
    dt_s = kNominalDt;
  } else if (dt_s < kMinDt) {
    dt_s = kMinDt;
  } else if (dt_s > kMaxDt) {
    dt_s = kMaxDt;
  }

  if (!isfinite(q[0]) || !isfinite(q[1]) || !isfinite(q[2]) || !isfinite(q[3]) ||
      (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]) <= 1e-12f) {
    q[0] = 1.0f;
    q[1] = q[2] = q[3] = 0.0f;
    integralFBx = integralFBy = integralFBz = 0.0f;
  }
  if (!isfinite(gx) || !isfinite(gy) || !isfinite(gz) ||
      !isfinite(ax) || !isfinite(ay) || !isfinite(az)) {
    return;
  }

  const float acc_norm_sq = ax * ax + ay * ay + az * az;
  if (isfinite(acc_norm_sq) && acc_norm_sq > 1e-12f) {
    recipNorm = invSqrt(acc_norm_sq);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    halfvx = q[1] * q[3] - q[0] * q[2];
    halfvy = q[0] * q[1] + q[2] * q[3];
    halfvz = q[0] * q[0] - 0.5f + q[3] * q[3];

    halfex = (ay * halfvz - az * halfvy);
    halfey = (az * halfvx - ax * halfvz);
    halfez = (ax * halfvy - ay * halfvx);

    if (twoKi > 0.0f) {
      integralFBx += twoKi * halfex * dt_s;
      integralFBy += twoKi * halfey * dt_s;
      integralFBz += twoKi * halfez * dt_s;
      gx += integralFBx;
      gy += integralFBy;
      gz += integralFBz;
    } else {
      integralFBx = 0.0f;
      integralFBy = 0.0f;
      integralFBz = 0.0f;
    }

    gx += twoKp * halfex;
    gy += twoKp * halfey;
    gz += twoKp * halfez;
  }

  gx *= (0.5f * dt_s);
  gy *= (0.5f * dt_s);
  gz *= (0.5f * dt_s);
  qa = q[0];
  qb = q[1];
  qc = q[2];
  q[0] += (-qb * gx - qc * gy - q[3] * gz);
  q[1] += (qa * gx + qc * gz - q[3] * gy);
  q[2] += (qa * gy - qb * gz + q[3] * gx);
  q[3] += (qa * gz + qb * gy - qc * gx);

  const float q_norm_sq =
      q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
  if (!isfinite(q_norm_sq) || q_norm_sq <= 1e-12f) {
    q[0] = 1.0f;
    q[1] = q[2] = q[3] = 0.0f;
    integralFBx = integralFBy = integralFBz = 0.0f;
    return;
  }
  recipNorm = invSqrt(q_norm_sq);
  q[0] *= recipNorm;
  q[1] *= recipNorm;
  q[2] *= recipNorm;
  q[3] *= recipNorm;
}

void MahonyAHRSupdateIMU(float q[4], float gx, float gy, float gz, float ax,
    float ay, float az) {
  MahonyAHRSupdateIMU_dt(q, gx, gy, gz, ax, ay, az, kNominalDt);
}

// STM32H723 带单精度硬件 VSQRT.F32，直接 1/sqrtf(x) 比 Quake III 魔法数
// 近似更快也更准；x<=0/NaN 时返回 0 由调用方守卫（调用前均判 >1e-12f）。
static float invSqrt(float x) {
  if (!(x > 0.0f)) {
    return 0.0f;
  }
  return 1.0f / sqrtf(x);
}

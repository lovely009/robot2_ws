#ifndef MAHONY_AHRS_H
#define MAHONY_AHRS_H

#ifdef __cplusplus
extern "C" {
#endif

void MahonyAHRSupdateIMU_dt(float q[4], float gx, float gy, float gz, float ax,
    float ay, float az, float dt_s);
void MahonyAHRSupdateIMU(float q[4], float gx, float gy, float gz, float ax,
    float ay, float az);

// 清零积分反馈状态（积分项为模块内静态量，q 由调用方自行重置为 1/0/0/0）。
void MahonyAHRS_reset(void);

#ifdef __cplusplus
}
#endif

#endif

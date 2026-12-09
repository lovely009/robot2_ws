// BMI088 厂商驱动（移植自官方例程，经 middleware 挂 SPI2）。
// 标识符保持厂商原样（如 read_muli_reg、temperate 等拼写勿改），
// 单位以数据手册为准；中文适配注释加在 middleware 层。
#ifndef BMI088_DRIVER_H
#define BMI088_DRIVER_H

#include <stdbool.h>
#include <stdint.h>

#define BMI088_TEMP_FACTOR 0.125f
#define BMI088_TEMP_OFFSET 23.0f

#define BMI088_WRITE_ACCEL_REG_NUM 6
#define BMI088_WRITE_GYRO_REG_NUM 6

#define BMI088_LONG_DELAY_TIME 80
#define BMI088_COM_WAIT_SENSOR_TIME 150

#define BMI088_ACCEL_3G_SEN (1.0f / 10920.0f)
#define BMI088_ACCEL_6G_SEN (1.0f / 5460.0f)
#define BMI088_GYRO_2000_SEN (1.0f / 16.384f)

enum {
  BMI088_NO_ERROR = 0x00,
  BMI088_ACC_PWR_CTRL_ERROR = 0x01,
  BMI088_ACC_PWR_CONF_ERROR = 0x02,
  BMI088_ACC_CONF_ERROR = 0x03,
  BMI088_ACC_SELF_TEST_ERROR = 0x04,
  BMI088_ACC_RANGE_ERROR = 0x05,
  BMI088_INT1_IO_CTRL_ERROR = 0x06,
  BMI088_INT_MAP_DATA_ERROR = 0x07,
  BMI088_GYRO_RANGE_ERROR = 0x08,
  BMI088_GYRO_BANDWIDTH_ERROR = 0x09,
  BMI088_GYRO_LPM1_ERROR = 0x0A,
  BMI088_GYRO_CTRL_ERROR = 0x0B,
  BMI088_GYRO_INT3_INT4_IO_CONF_ERROR = 0x0C,
  BMI088_GYRO_INT3_INT4_IO_MAP_ERROR = 0x0D,
  BMI088_NO_SENSOR = 0xFF,
};

#ifdef __cplusplus
extern "C" {
#endif

extern float BMI088_ACCEL_SEN;
extern float BMI088_GYRO_SEN;

// SPI 模式下与例程一致：返回 BMI088_NO_ERROR 表示初始化成功
uint8_t BMI088_init(void);
uint8_t bmi088_accel_init(void);
uint8_t bmi088_gyro_init(void);
// 读取一帧数据；失败时返回 false 且 *temperate 一定写入 NAN（唯一失败契约）。
bool BMI088_read(float gyro[3], float accel[3], float *temperate);

#ifdef __cplusplus
}
#endif

#endif  // BMI088_DRIVER_H

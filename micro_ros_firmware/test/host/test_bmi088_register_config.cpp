// BMI088 ACC_CONF/ACC_RANGE 与 GYRO_BANDWIDTH 编码必须遵循芯片寄存器契约。

#include "bmi088_reg.h"
#include "bmi088_driver.h"

constexpr auto kAccConf400Hz =
    BMI088_ACC_CONF_MUST_Set | BMI088_ACC_NORMAL | BMI088_ACC_400_HZ;
static_assert(kAccConf400Hz == 0xAAU,
    "BMI088 400 Hz ACC_CONF must use the datasheet ODR code");

constexpr auto kAccRange6G = BMI088_ACC_RANGE_6G;
static_assert(kAccRange6G == 0x01U,
    "BMI088 6G ACC_RANGE must use the datasheet range code");

constexpr auto kGyroBw400Hz =
    BMI088_GYRO_400_47_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set;
static_assert(kGyroBw400Hz == 0x83U,
    "BMI088 400Hz/47Hz GYRO_BANDWIDTH must use the datasheet ODR code");

static_assert(BMI088_ACCEL_6G_SEN > BMI088_ACCEL_3G_SEN,
    "6G sensitivity scale must be 2x of 3G");

int main() {
  return 0;
}

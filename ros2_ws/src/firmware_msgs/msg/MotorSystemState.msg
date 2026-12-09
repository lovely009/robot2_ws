# 固件原生发布的系统与电机状态快照（Schema 8）。
uint16 SCHEMA_VERSION=8
uint16 LAST_ERROR_MOTOR_NONE=65535
std_msgs/Header header
uint16 schema_version
uint64 session_id
uint32 snapshot_tick_ms
uint32 sequence
uint32 info_revision
uint32 command_sequence
uint32 stop_generation
uint32 required_policy_generation

# 租约与时钟健康
bool lease_valid
uint64 lease_id
uint32 lease_sequence
uint32 lease_valid_until_tick_ms
bool lease_active
bool clock_valid
uint32 clock_sync_age_ms
uint32 clock_sync_failures
int64 clock_offset_ns

# 逐电机合并状态、总线诊断统计与系统级状态
MotorState[<=37] motors
MotorDiagnostics diagnostics
uint16 last_error
uint16 last_error_motor
bool firmware_values_valid
uint16[6] firmware_values
bool firmware_unsaved

# IMU 健康与上电静置陀螺零偏标定状态
bool imu_ready
bool imu_gyro_calibrated
float32[3] imu_gyro_bias

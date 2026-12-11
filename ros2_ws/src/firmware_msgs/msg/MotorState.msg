# 单台电机的合并控制与诊断状态（Schema 7）。
# 控制生命周期（ROS 2 控制授权态）与设备生命周期（内核九态）正交，各自独立命名。
uint8 CONTROL_LIFECYCLE_UNKNOWN=0
uint8 CONTROL_LIFECYCLE_UNCONFIGURED=1
uint8 CONTROL_LIFECYCLE_INACTIVE=2
uint8 CONTROL_LIFECYCLE_ACTIVE=3
uint8 CONTROL_LIFECYCLE_FINALIZED=4
uint8 CONTROL_LIFECYCLE_CONFIGURING=10
uint8 CONTROL_LIFECYCLE_ACTIVATING=13
uint8 CONTROL_LIFECYCLE_DEACTIVATING=14
uint8 CONTROL_LIFECYCLE_ERROR_PROCESSING=15

# 设备生命周期（ARD §9 九态，与 motor_control_lifecycle_t 对齐）
uint8 DEVICE_LIFECYCLE_ABSENT=0
uint8 DEVICE_LIFECYCLE_DISCOVERED=1
uint8 DEVICE_LIFECYCLE_IDENTIFYING=2
uint8 DEVICE_LIFECYCLE_READY_DISABLED=3
uint8 DEVICE_LIFECYCLE_ACTIVE=4
uint8 DEVICE_LIFECYCLE_SAFE_STOP=5
uint8 DEVICE_LIFECYCLE_FAULT=6
uint8 DEVICE_LIFECYCLE_CONFIG_CONFLICT=7
uint8 DEVICE_LIFECYCLE_OFFLINE=8

# 执行状态（保留枚举数值 0/1/2/3/5/6/7 以对齐固件 motor_control.h 与前端数组索引）
uint8 EXECUTION_UNKNOWN=0
uint8 EXECUTION_IDLE=1
uint8 EXECUTION_HOLDING=2
uint8 EXECUTION_COMMAND=3
uint8 EXECUTION_SOFT_STOP=5
uint8 EXECUTION_ENABLING=6
uint8 EXECUTION_DISABLING=7

uint16 motor_id
uint8 bus_index
bool online
uint8 control_lifecycle
uint8 lifecycle
uint8 execution_state
# policy_enabled 是 MCU 接受的策略位；ACTIVE 还要求逐电机授权有效、在线且健康。
bool policy_enabled
# 驱动使能序列的内核电平，不宣称是厂商驱动使能位的回读。
bool motion_enabled
uint32 state_age_ms
uint16 unified_fault_code
uint32 vendor_fault_code
uint16 last_failure_reason
uint32 policy_generation
float32 temperature        # °C，无来源 = NaN
float32 current            # A，电机侧 Iq（缺失=NaN）
float32 voltage            # V（缺失=NaN）
uint8 drive_mode           # 厂家模式字节透传
uint32 protection_flags
uint32 limit_flags
bool device_protect_known
bool device_protect_enabled
bool device_direction_known
uint8 device_direction

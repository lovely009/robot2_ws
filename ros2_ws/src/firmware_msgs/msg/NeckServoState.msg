# 颈部 8 轴 HLS3640M 舵机状态与诊断快照（/neck/state，固定容量）
uint8 STARTUP_CHECKING=0
uint8 STARTUP_READY=1
uint8 STARTUP_FAULT=2

uint8 FAULT_NONE=0
uint8 FAULT_STARTUP_TIMEOUT=1
uint8 FAULT_OFF_UNCONFIRMED=2
uint8 FAULT_UNEXPECTED_TORQUE=3
uint8 FAULT_TURN_CLEAR_CONFIG=4
uint8 FAULT_TURN_CLEAR_DRIFT=5
uint8 FAULT_TURN_CLEAR_POSITION=6
uint8 FAULT_TURN_CLEAR_REJECTED=7
uint8 FAULT_TURN_CLEAR_NO_ACK=8
uint8 FAULT_OFFLINE=9
uint8 FAULT_FEEDBACK_INVALID=10
uint8 FAULT_MOTION_RANGE=11
uint8 FAULT_BOOT_MOTION=12
uint8 FAULT_JAM=13
uint8 FAULT_COMMAND_TIMEOUT=14
uint8 FAULT_ENABLE_FAIL=15
uint8 FAULT_MOTION_TX=16
uint8 FAULT_CALIBRATION_TORQUE=17

std_msgs/Header header
uint64 session_id
uint32 tick_ms
uint32 sequence
uint8 startup_state
uint32 startup_epoch
uint8 fault_axis
uint8 fault_code
bool fault_latched
bool service_busy

# 位图 bit0..7 分别对应物理舵机 ID 1..8
uint8 detected_mask
uint8 online_mask
uint8 checked_mask
uint8 enabled_mask
uint8 position_valid_mask
uint8 current_valid_mask
uint8 moving_mask
uint8 torque_unknown_mask
uint8 released_mask
uint8 clear_no_ack_mask

int16[8] position_raw
int16[8] target_raw
int16[8] current_raw
uint16[8] position_age_ms
uint8[8] servo_error

uint32 bus_tx_errors
uint32 bus_timeouts
uint32 bus_bad_replies
uint32 uart_rx_overflows
uint32 uart_errors

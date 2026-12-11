# 颈部 8 轴 HLS3640M 舵机运动控制命令（独立轻量 /neck/command 通道）
# axis_mask bit0..7 对应物理舵机 ID 1..8；0 表示空包/保活。
std_msgs/Header header
uint64 session_id
uint32 sequence
uint8 axis_mask
int16[8] position_raw
uint16[8] speed
uint8[8] acceleration
uint16[8] torque_limit

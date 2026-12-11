# 配置/系统命令面：ParamSet 与 SystemCommand 合一，用 kind 区分。
# 两组字段互斥，无效组须填固定值，否则整条拒绝。PARAM_SET 要求 command = COMMAND_SAVE(0)、
# motor_id = MOTOR_ID_NONE(65535)；SYSTEM_COMMAND 要求 targets 为空。
# targets 上界 16 是内核约束不是带宽约束（CONTROL_MAILBOX_CONFIG_QUEUE_CAPACITY = 16）。
std_msgs/Header header
uint64 session_id
# 当前会话的幂等请求号：0 由主机 bridge 分配；bit30 = 固件内部命名空间（主机禁用）；
# bit31 已被内核身份读取占用。相同号相同业务内容只重发结果，已退休号拒绝。
uint32 request_id
uint8 CONFIG_KIND_PARAM_SET=0
uint8 CONFIG_KIND_SYSTEM_COMMAND=1
# 单项固件配置：motor_id=65535，command=0；targets[0].motor_id=65535，field=0..5。
uint8 CONFIG_KIND_FIRMWARE_PARAMETERS=2
uint8 kind
# 系统命令码（从原 SystemCommand.msg 迁入）
uint8 COMMAND_SAVE=0
uint8 COMMAND_REFRESH=1
uint8 COMMAND_SET_ZERO=2
uint8 COMMAND_CLEAR_FAULT=3
uint8 COMMAND_REPORT=4
uint8 COMMAND_SAVE_DEVICE=5
uint8 COMMAND_SYNC_W25=6
uint16 MOTOR_ID_NONE=65535
# kind = CONFIG_KIND_PARAM_SET 时有效
ParamSetTarget[<=16] targets
# kind = CONFIG_KIND_SYSTEM_COMMAND 时有效（取值 = COMMAND_*）
uint8 command
# MOTOR_ID_NONE(65535) = 不适用
uint16 motor_id

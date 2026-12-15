# 固件级诊断（MCU → 上层，默认 10Hz，运行期可配 1..50Hz）。
#
# 计数器为单调递增的生命周期累计值，上层求差分。
#
# 计数含义：
#   rx_frame_count        收到的原始帧总数（含未归属的）
#   unknown_frame_count   无法归属到任何注册设备的帧
#   decode_error_count    归属到设备但解码失败的帧
#   snapshot_accepted / snapshot_rejected   完整命令快照的受理/整条拒绝
#   config_rejected       被内核门禁拒绝的配置请求
#   event_dropped         事件环满而挤掉的最旧事件（>0 表示上层消费太慢）
#   tx_dropped            内核待发缓冲满而丢弃的帧（P1 路径；P0 不丢，改重试）
#   p0_retry              P0 安全帧因缓冲满而挂起重试的次数
#   ring_drop             每总线 RX ring 溢出丢弃数（索引 = bus_index）
uint32 rx_frame_count
uint32 unknown_frame_count
uint32 decode_error_count
uint32 snapshot_accepted
uint32 snapshot_rejected
uint32 config_rejected
uint32 event_dropped
uint32 tx_dropped
uint32 p0_retry
uint32 policy_accepted
uint32 policy_rejected
# 逐路计数覆盖 CAN1..4，索引 = bus_index（3 = CAN4/MCP2518FD）。
uint32[<=4] ring_drop
uint32 heap_free

# mailbox 层拒绝：尚未进入内核的非法快照或越权策略请求。
uint32 mailbox_rejected_command
uint32 mailbox_rejected_policy
# 出站发布失败总数，含 best-effort 单条超过传输上限的丢弃。
uint32 publish_fail
# 每总线硬件接收 FIFO 溢出事件计数（CAN1..4）。
uint32[<=4] rx_hw_lost
# 每总线成功提交到硬件 FIFO 的帧数，含 SYNC（CAN1..4）。
uint32[<=4] tx_frame_count
# IMU 话题发布失败次数
uint32 imu_publish_fail
# 1 ms 电机实时任务超拍次数
uint32 motor_rt_overrun_count
# 逐总线 Bus-Off 事件数；CAN4 按 20 ms 窗口合并计数
uint32[<=4] bus_off_count
# 总线发送丢失后重新挂起的停机类 P0 帧数
uint32 p0_rearm
# CAN4 板上诊断（MCP2518FD）
# can4_stage: 1 INIT_SPI 2 INIT_RESET 3 INIT_TIMING 4 INIT_LOOPBACK 5 INIT_NORMAL 6 ONLINE 7 IO_FAULT 8 NO_EXT_POWER
uint8 can4_stage
# CiTREC 原值：REC[7:0] TEC[15:8] TXBP bit20 TXBO bit21
uint32 can4_trec
uint32 can4_spi_errors
uint32 can4_crc_errors
uint32 can4_reinit_attempts
uint32 can4_power_cycles
# 归类为芯片故障并升级到 reinit 的 TX 卡死
uint32 can4_tx_stalls
# FIFO 内容丢失次数（FRESET 冲刷 + 离开 ONLINE）
uint32 can4_tx_flushes

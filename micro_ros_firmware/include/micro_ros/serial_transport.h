#ifndef SERIAL_TRANSPORT_H
#define SERIAL_TRANSPORT_H
#include <stddef.h>
#include <Arduino.h>
void serial_transport_setup(Stream &serial);
// 仅 micro_ros 任务使用；单帧（0x7E 起始）共享 25 ms 写预算。
void serial_transport_send_begin(void);
void serial_transport_send_begin_sized(size_t min_headroom_bytes);
void serial_transport_send_end(void);
// 会话销毁/重连前排空残留 USB CDC RX 字节，防止旧会话半截 XRCE 帧污染新会话。
void serial_transport_flush_rx(void);
#endif

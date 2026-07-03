/**
 * @file app_mavlink_monitor.h
 * @brief MAVLink 串口接收验证应用
 */
#ifndef APP_MAVLINK_MONITOR_H
#define APP_MAVLINK_MONITOR_H

#include "app.h"
#include "mavlink_receiver.h"
#include "mw.h"

#define APP_MAVLINK_RAW_SNAPSHOT_MAX 32U

typedef struct {
    mw_dev_t uart;                                  /* SerialManager 查找到的 MAVLink UART */
    mavlink_receiver_t rx;                         /* MAVLink 字节流解析器 */
    uint32_t last_print_ms;                        /* 上次 1Hz 打印时间 */
    uint32_t bytes_rx;                             /* 启动后累计接收字节数 */
    uint32_t frames_ok;                            /* 本 APP 统计的有效帧数 */
    uint32_t heartbeats;                           /* HEARTBEAT 帧计数 */
    uint32_t bad_crc_frames;                       /* CRC 错误帧计数 */
    uint32_t unsupported_crc_frames;               /* 兼容旧解析器字段；官方解析器下通常保持 0 */
    uint8_t raw_snapshot[APP_MAVLINK_RAW_SNAPSHOT_MAX]; /* 最近 1 秒收到的原始字节快照 */
    uint8_t raw_snapshot_len;                      /* raw_snapshot 有效长度 */
    uint8_t initialized;                           /* 初始化完成标志 */
} app_mavlink_monitor_t;

void app_mavlink_monitor_init(app_mavlink_monitor_t *mon);
void app_mavlink_monitor_update(app_mavlink_monitor_t *mon);

#endif /* APP_MAVLINK_MONITOR_H */

/**
 * @file app_gps_monitor.h
 * @brief GPS 串口接收与解析验证应用
 */
#ifndef APP_GPS_MONITOR_H
#define APP_GPS_MONITOR_H

#include "app.h"
#include "gps_dev.h"
#include "mw.h"

#define APP_GPS_RAW_SNAPSHOT_MAX 32U

typedef struct {
    mw_dev_t uart;                                  /* SerialManager 查找到的 GPS UART */
    gps_dev_t gps;                                  /* GPS 前端和协议后端上下文 */
    uint32_t last_print_ms;                         /* 上一次 1Hz 打印时间 */
    uint32_t read_err;                              /* UART 读取错误计数 */
    uint8_t raw_snapshot[APP_GPS_RAW_SNAPSHOT_MAX]; /* 最近 1 秒内收到的原始字节快照 */
    uint8_t raw_snapshot_len;                       /* raw_snapshot 有效长度 */
    uint8_t initialized;                            /* 初始化完成标记 */
} app_gps_monitor_t;

void app_gps_monitor_init(app_gps_monitor_t *mon);
void app_gps_monitor_update(app_gps_monitor_t *mon);

#endif /* APP_GPS_MONITOR_H */

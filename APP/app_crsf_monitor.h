/**
 * @file app_crsf_monitor.h
 * @brief CRSF/ELRS 接收验证应用
 */
#ifndef APP_CRSF_MONITOR_H
#define APP_CRSF_MONITOR_H

#include "app.h"
#include "elrs_receiver.h"
#include "mw.h"

#define APP_CRSF_RAW_SNAPSHOT_MAX 32U

typedef struct {
    mw_dev_t uart;                 /* SerialManager 查找到的 CRSF UART */
    elrs_receiver_t rx;            /* CRSF/ELRS 字节流解析器 */
    uint32_t last_print_ms;        /* 上次 1Hz 打印时间 */
    uint32_t bytes_rx;             /* 启动后累计接收字节数 */
    uint32_t rc_frames;            /* RC_CHANNELS_PACKED 帧计数 */
    uint32_t link_frames;          /* LINK_STATISTICS 帧计数 */
    uint32_t bad_crc_frames;       /* CRC 错误帧计数 */
    uint8_t raw_snapshot[APP_CRSF_RAW_SNAPSHOT_MAX]; /* 最近 1 秒收到的原始字节快照 */
    uint8_t raw_snapshot_len;       /* raw_snapshot 有效长度 */
    uint8_t initialized;           /* 初始化完成标志 */
} app_crsf_monitor_t;

/**
 * @brief 初始化 CRSF 监视器。
 */
void app_crsf_monitor_init(app_crsf_monitor_t *mon);

/**
 * @brief 周期性更新；建议 5~10ms 调用一次。
 */
void app_crsf_monitor_update(app_crsf_monitor_t *mon);

#endif /* APP_CRSF_MONITOR_H */

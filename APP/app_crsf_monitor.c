/**
 * @file app_crsf_monitor.c
 * @brief CRSF/ELRS 接收验证应用实现
 */
#include "app_crsf_monitor.h"
#include "debug.h"
#include <stdio.h>

#define TAG "CRSF"

#define APP_CRSF_PRINT_PERIOD_MS  1000U
#define APP_CRSF_POLL_BUDGET      128U

void app_crsf_monitor_init(app_crsf_monitor_t *mon)
{
    if (mon == NULL) {
        return;
    }

    mon->uart = mw_uart_find_serial(SERIAL_PROTOCOL_CRSF, 0);
    elrs_receiver_init(&mon->rx, ELRS_DEFAULT_LINK_TIMEOUT_MS);
    mon->last_print_ms = (uint32_t)mw_time_get_ms();
    mon->bytes_rx = 0;
    mon->rc_frames = 0;
    mon->link_frames = 0;
    mon->bad_crc_frames = 0;
    mon->raw_snapshot_len = 0U;
    mon->initialized = 1U;

    if (mon->uart == NULL) {
        MW_LOG_E(TAG, "CRSF serial not found");
        return;
    }

    MW_LOG_I(TAG, "monitor start: protocol=CRSF baud=%lu",
             (unsigned long)serial_manager_find_baudrate(SERIAL_PROTOCOL_CRSF, 0));
}

static void app_crsf_monitor_poll(app_crsf_monitor_t *mon, uint32_t now_ms)
{
    uint8_t byte;

    /* 使用短轮询读取，避免 defaultTask 被 UART 阻塞。
     * 每次 update 最多处理 APP_CRSF_POLL_BUDGET 字节，防止高流量时长期占用任务。
     * 底层 UART 已经用中断 FIFO 缓存数据，因此这里读不到数据时可以立即返回。
     */
    for (uint16_t i = 0; i < APP_CRSF_POLL_BUDGET; i++) {
        app_ret_t ret = mw_uart_receive(mon->uart, &byte, 1U, 0U);
        if (ret == APP_NO_DATA) {
            break;
        }
        if (ret != APP_OK) {
            break;
        }
        mon->bytes_rx++;
        if (mon->raw_snapshot_len < APP_CRSF_RAW_SNAPSHOT_MAX) {
            mon->raw_snapshot[mon->raw_snapshot_len++] = byte;
        }

        /* 监视 APP 不直接理解通道打包格式，只负责把字节流喂给 CRSF 后端。 */
        elrs_frame_result_t result = elrs_receiver_process_byte(&mon->rx, byte, now_ms);
        switch (result) {
        case ELRS_FRAME_RC_CHANNELS:
            mon->rc_frames++;
            break;
        case ELRS_FRAME_LINK_STATS:
            mon->link_frames++;
            break;
        case ELRS_FRAME_BAD_CRC:
            mon->bad_crc_frames++;
            break;
        default:
            break;
        }
    }
}

static const char *app_crsf_monitor_raw_hex(app_crsf_monitor_t *mon,
                                            char *buf,
                                            size_t buf_len)
{
    size_t pos = 0U;

    if (buf == NULL || buf_len == 0U) {
        return "";
    }

    if (mon->raw_snapshot_len == 0U) {
        buf[0] = '-';
        if (buf_len > 1U) {
            buf[1] = '\0';
        }
        return buf;
    }

    /* raw_snapshot 只用于调试串口连线/波特率/反相等基础问题。
     * 缓冲区有限，超过 APP_CRSF_RAW_SNAPSHOT_MAX 的字节仍会参与解析，只是不再打印。
     */
    for (uint8_t i = 0; i < mon->raw_snapshot_len && pos < buf_len; i++) {
        int written = snprintf(&buf[pos],
                               buf_len - pos,
                               (i == 0U) ? "%02X" : " %02X",
                               mon->raw_snapshot[i]);
        if (written <= 0) {
            break;
        }
        pos += (size_t)written;
    }

    buf[buf_len - 1U] = '\0';
    return buf;
}

static void app_crsf_monitor_print(app_crsf_monitor_t *mon, uint32_t now_ms)
{
    const elrs_link_stats_t *link = elrs_receiver_get_link_stats(&mon->rx);
    bool has_link = elrs_receiver_has_link(&mon->rx, now_ms);
    uint16_t ch[ELRS_RC_CHANNELS] = {0};
    char raw_hex[(APP_CRSF_RAW_SNAPSHOT_MAX * 3U) + 1U];
    const char *raw = app_crsf_monitor_raw_hex(mon, raw_hex, sizeof(raw_hex));

    /* 没有有效 RC 通道帧时仍然打印 raw，便于确认 UART 是否收到类似 C8 18 16 的 CRSF 帧头。 */
    if (elrs_receiver_get_channels_us(&mon->rx, ch, ELRS_RC_CHANNELS) != APP_OK) {
        MW_LOG_I(TAG, "rx=%lu frame_ok=%u rc=%lu link=%lu bad_crc=%lu valid=0 raw=%s",
                 (unsigned long)mon->bytes_rx,
                 mon->rx.frames_ok,
                 (unsigned long)mon->rc_frames,
                 (unsigned long)mon->link_frames,
                 (unsigned long)mon->bad_crc_frames,
                 raw);
        mon->raw_snapshot_len = 0U;
        return;
    }

    MW_LOG_I(TAG,
             "rx=%lu frame_ok=%u rc=%lu link=%lu bad_crc=%lu online=%u LQ=%u RSSI=%d ch=%u,%u,%u,%u raw=%s",
             (unsigned long)mon->bytes_rx,
             mon->rx.frames_ok,
             (unsigned long)mon->rc_frames,
             (unsigned long)mon->link_frames,
             (unsigned long)mon->bad_crc_frames,
             has_link ? 1U : 0U,
             (link != NULL) ? link->uplink_link_quality : 0U,
             (link != NULL) ? link->uplink_rssi_1_dbm : 0,
             ch[0], ch[1], ch[2], ch[3],
             raw);
    mon->raw_snapshot_len = 0U;
}

void app_crsf_monitor_update(app_crsf_monitor_t *mon)
{
    if (mon == NULL || mon->initialized == 0U || mon->uart == NULL) {
        return;
    }

    uint32_t now_ms = (uint32_t)mw_time_get_ms();
    app_crsf_monitor_poll(mon, now_ms);

    if ((now_ms - mon->last_print_ms) >= APP_CRSF_PRINT_PERIOD_MS) {
        app_crsf_monitor_print(mon, now_ms);
        mon->last_print_ms = now_ms;
    }
}

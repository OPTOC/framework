/**
 * @file app_mavlink_monitor.c
 * @brief MAVLink 串口接收验证应用实现
 */
#include "app_mavlink_monitor.h"
#include "debug.h"

#include <stdio.h>

#define TAG "MAV"

#define APP_MAVLINK_PRINT_PERIOD_MS  1000U
#define APP_MAVLINK_POLL_BUDGET      128U

void app_mavlink_monitor_init(app_mavlink_monitor_t *mon)
{
    if (mon == NULL) {
        return;
    }

    mon->uart = mw_uart_find_serial(SERIAL_PROTOCOL_MAVLINK, 0);
    mavlink_receiver_init(&mon->rx, MAVLINK_DEFAULT_TIMEOUT_MS);
    mon->last_print_ms = (uint32_t)mw_time_get_ms();
    mon->bytes_rx = 0U;
    mon->frames_ok = 0U;
    mon->heartbeats = 0U;
    mon->bad_crc_frames = 0U;
    mon->unsupported_crc_frames = 0U;
    mon->raw_snapshot_len = 0U;
    mon->initialized = 1U;

    if (mon->uart == NULL) {
        MW_LOG_E(TAG, "MAVLink serial not found");
        return;
    }
    /* 设置日志等级 */
    mw_log_set_module_level(TAG, MW_LOG_INF);
    
    MW_LOG_I(TAG, "monitor start: protocol=MAVLink baud=%lu",
             (unsigned long)serial_manager_find_baudrate(SERIAL_PROTOCOL_MAVLINK, 0));
}

static void app_mavlink_monitor_poll(app_mavlink_monitor_t *mon, uint32_t now_ms)
{
    uint8_t byte;

    /* MAVLink 和 CRSF 一样是连续串口流；底层 UART 中断 FIFO 负责兜住字节，
     * APP 每次只排空一小段，避免 defaultTask 被高频串口长期占用。
     */
    for (uint16_t i = 0; i < APP_MAVLINK_POLL_BUDGET; i++) {
        app_ret_t ret = mw_uart_receive(mon->uart, &byte, 1U, 0U);
        if (ret == APP_NO_DATA) {
            break;
        }
        if (ret != APP_OK) {
            break;
        }

        mon->bytes_rx++;
        if (mon->raw_snapshot_len < APP_MAVLINK_RAW_SNAPSHOT_MAX) {
            mon->raw_snapshot[mon->raw_snapshot_len++] = byte;
        }

        mavlink_frame_result_t result = mavlink_receiver_process_byte(&mon->rx, byte, now_ms);
        switch (result) {
        case MAVLINK_FRAME_OK:
            mon->frames_ok++;
            break;
        case MAVLINK_FRAME_HEARTBEAT:
            mon->frames_ok++;
            mon->heartbeats++;
            break;
        case MAVLINK_FRAME_UNSUPPORTED_CRC:
            mon->unsupported_crc_frames++;
            break;
        case MAVLINK_FRAME_BAD_CRC:
            mon->bad_crc_frames++;
            break;
        default:
            break;
        }
    }
}

static const char *app_mavlink_monitor_raw_hex(app_mavlink_monitor_t *mon,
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

    /* raw 用来确认是否能看到 MAVLink 帧头：v1 为 FE，v2 为 FD。 */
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

static void app_mavlink_monitor_print(app_mavlink_monitor_t *mon, uint32_t now_ms)
{
    const mavlink_heartbeat_t *hb = mavlink_receiver_get_heartbeat(&mon->rx);
    bool has_link = mavlink_receiver_has_link(&mon->rx, now_ms);
    char raw_hex[(APP_MAVLINK_RAW_SNAPSHOT_MAX * 3U) + 1U];
    const char *raw = app_mavlink_monitor_raw_hex(mon, raw_hex, sizeof(raw_hex));

    if (hb == NULL) {
        MW_LOG_D(TAG,
                 "rx=%lu ok=%lu v1=%lu v2=%lu hb=%lu bad_crc=%lu unsup=%lu online=%u last_msg=%lu raw=%s",
                 (unsigned long)mon->bytes_rx,
                 (unsigned long)mon->frames_ok,
                 (unsigned long)mon->rx.frames_v1,
                 (unsigned long)mon->rx.frames_v2,
                 (unsigned long)mon->heartbeats,
                 (unsigned long)mon->bad_crc_frames,
                 (unsigned long)mon->unsupported_crc_frames,
                 has_link ? 1U : 0U,
                 (unsigned long)mon->rx.last_msgid,
                 raw);
        mon->raw_snapshot_len = 0U;
        return;
    }

    MW_LOG_D(TAG,
             "rx=%lu ok=%lu v1=%lu v2=%lu hb=%lu bad_crc=%lu unsup=%lu online=%u sys=%u comp=%u msg=%lu type=%u autopilot=%u mode=0x%02X status=%u raw=%s",
             (unsigned long)mon->bytes_rx,
             (unsigned long)mon->frames_ok,
             (unsigned long)mon->rx.frames_v1,
             (unsigned long)mon->rx.frames_v2,
             (unsigned long)mon->heartbeats,
             (unsigned long)mon->bad_crc_frames,
             (unsigned long)mon->unsupported_crc_frames,
             has_link ? 1U : 0U,
             mon->rx.last_sysid,
             mon->rx.last_compid,
             (unsigned long)mon->rx.last_msgid,
             hb->type,
             hb->autopilot,
             hb->base_mode,
             hb->system_status,
             raw);
    mon->raw_snapshot_len = 0U;
}

void app_mavlink_monitor_update(app_mavlink_monitor_t *mon)
{
    if (mon == NULL || mon->initialized == 0U || mon->uart == NULL) {
        return;
    }

    uint32_t now_ms = (uint32_t)mw_time_get_ms();
    app_mavlink_monitor_poll(mon, now_ms);

    if ((now_ms - mon->last_print_ms) >= APP_MAVLINK_PRINT_PERIOD_MS) {
        app_mavlink_monitor_print(mon, now_ms);
        mon->last_print_ms = now_ms;
    }
}

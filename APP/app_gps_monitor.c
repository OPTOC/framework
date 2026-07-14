/**
 * @file app_gps_monitor.c
 * @brief GPS 串口接收与解析验证应用实现
 */
#include "app_gps_monitor.h"

#include "bsp_board_conf.h"
#include "debug.h"

#include <stdio.h>

#define TAG "GPS"

#define APP_GPS_PRINT_PERIOD_MS  1000U
#define APP_GPS_POLL_BUDGET      256U

#ifndef BSP_GPS_PROTOCOL
#define BSP_GPS_PROTOCOL GPS_PROTOCOL_AUTO
#endif

/* 把 deg*1e7 定点经纬度格式化为 "±ddd.ddddddd" 文本，避免日志里出现 double。 */
static void app_gps_format_deg_e7(int32_t value, char *buf, size_t buf_len)
{
    int32_t abs_value;

    if (buf == NULL || buf_len == 0U) {
        return;
    }

    abs_value = (value < 0) ? -value : value;
    (void)snprintf(buf,
                   buf_len,
                   "%s%ld.%07ld",
                   (value < 0) ? "-" : "",
                   (long)(abs_value / 10000000L),
                   (long)(abs_value % 10000000L));
}

/* 把“最近一次事件时间”渲染成距今毫秒数；从未发生（last_ms==0）显示 '-'。 */
static const char *app_gps_format_age(uint32_t last_ms,
                                      uint32_t now_ms,
                                      char *buf,
                                      size_t buf_len)
{
    if (buf == NULL || buf_len == 0U) {
        return "";
    }
    if (last_ms == 0U) {
        buf[0] = '-';
        if (buf_len > 1U) {
            buf[1] = '\0';
        }
        return buf;
    }

    (void)snprintf(buf, buf_len, "%lu", (unsigned long)(now_ms - last_ms));
    return buf;
}

static const char *app_gps_raw_hex(app_gps_monitor_t *mon, char *buf, size_t buf_len)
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

    /*
     * raw 快照用于快速判断串口层是否收到期望协议：
     * - NMEA 通常能看到 24('$') 开头的 ASCII；
     * - UBLOX 通常能看到 B5 62 帧头。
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

void app_gps_monitor_init(app_gps_monitor_t *mon)
{
    gps_protocol_t protocol = (gps_protocol_t)BSP_GPS_PROTOCOL;

    if (mon == NULL) {
        return;
    }

    mon->uart = mw_uart_find_serial(SERIAL_PROTOCOL_GPS, 0);
    gps_dev_init(&mon->gps, protocol);
    mon->last_print_ms = (uint32_t)mw_time_get_ms();
    mon->read_err = 0U;
    mon->raw_snapshot_len = 0U;
    mon->initialized = 1U;

    if (mon->uart == NULL) {
        MW_LOG_E(TAG, "GPS serial not found");
        return;
    }

    mw_log_set_module_level(TAG, MW_LOG_INF);
    MW_LOG_I(TAG,
             "monitor start: serial=GPS baud=%lu protocol=%s",
             (unsigned long)serial_manager_find_baudrate(SERIAL_PROTOCOL_GPS, 0),
             gps_protocol_name(protocol));
}

static void app_gps_monitor_poll(app_gps_monitor_t *mon, uint32_t now_ms)
{
    uint8_t byte;

    /*
     * GPS 串口也是连续字节流。底层 UART 中断 FIFO 先缓存字节，
     * 这里每个 defaultTask 周期只处理有限数量，避免长时间占用任务。
     */
    for (uint16_t i = 0; i < APP_GPS_POLL_BUDGET; i++) {
        app_ret_t ret = mw_uart_receive(mon->uart, &byte, 1U, 0U);
        if (ret == APP_NO_DATA) {
            break;
        }
        if (ret != APP_OK) {
            mon->read_err++;
            break;
        }

        if (mon->raw_snapshot_len < APP_GPS_RAW_SNAPSHOT_MAX) {
            mon->raw_snapshot[mon->raw_snapshot_len++] = byte;
        }

        (void)gps_dev_process_byte(&mon->gps, byte, now_ms);
    }
}

static void app_gps_monitor_print(app_gps_monitor_t *mon, uint32_t now_ms)
{
    const gps_state_t *state = gps_dev_get_state(&mon->gps);
    char lat_buf[18];
    char lon_buf[18];
    char msg_age_buf[12];
    char fix_age_buf[12];
    char raw_hex[(APP_GPS_RAW_SNAPSHOT_MAX * 3U) + 1U];
    const char *raw;
    bool online;
    bool fixed;

    if (state == NULL) {
        return;
    }

    if (state->location_valid != 0U) {
        app_gps_format_deg_e7(state->lat_deg_e7, lat_buf, sizeof(lat_buf));
        app_gps_format_deg_e7(state->lon_deg_e7, lon_buf, sizeof(lon_buf));
    } else {
        (void)snprintf(lat_buf, sizeof(lat_buf), "-");
        (void)snprintf(lon_buf, sizeof(lon_buf), "-");
    }

    online = gps_dev_has_link(&mon->gps, now_ms, GPS_DEFAULT_TIMEOUT_MS);
    fixed = gps_dev_has_fix(&mon->gps, now_ms, GPS_DEFAULT_TIMEOUT_MS);
    raw = app_gps_raw_hex(mon, raw_hex, sizeof(raw_hex));

    MW_LOG_I(TAG,
             "rx=%lu ok=%lu bad=%lu unsup=%lu read_err=%lu proto=%s online=%u"
             " fix=%s fixed=%u sats=%u lat=%s lon=%s alt=%ldmm"
             " spd=%lucm/s cog=%ldcd hdop=%u pdop=%u msg_age=%sms fix_age=%sms raw=%s",
             (unsigned long)state->bytes_rx,
             (unsigned long)state->frames_ok,
             (unsigned long)state->bad_checksum,
             (unsigned long)state->unsupported,
             (unsigned long)mon->read_err,
             gps_protocol_name(state->protocol),
             online ? 1U : 0U,
             gps_fix_type_name(state->fix_type),
             fixed ? 1U : 0U,
             state->satellites,
             lat_buf,
             lon_buf,
             (long)state->alt_mm,
             (unsigned long)state->ground_speed_cms,
             (long)state->ground_course_cd,
             state->hdop_x100,
             state->pdop_x100,
             app_gps_format_age(state->last_msg_ms, now_ms, msg_age_buf, sizeof(msg_age_buf)),
             app_gps_format_age(state->last_fix_ms, now_ms, fix_age_buf, sizeof(fix_age_buf)),
             raw);

    mon->raw_snapshot_len = 0U;
}

void app_gps_monitor_update(app_gps_monitor_t *mon)
{
    uint32_t now_ms;

    if (mon == NULL || mon->initialized == 0U || mon->uart == NULL) {
        return;
    }

    now_ms = (uint32_t)mw_time_get_ms();
    app_gps_monitor_poll(mon, now_ms);

    if ((now_ms - mon->last_print_ms) >= APP_GPS_PRINT_PERIOD_MS) {
        app_gps_monitor_print(mon, now_ms);
        mon->last_print_ms = now_ms;
    }
}

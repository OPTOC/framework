/**
 * @file gps_dev.c
 * @brief GPS/GNSS 统一前端实现
 */
#include "gps_dev.h"

#include "gps_nmea.h"
#include "gps_ublox.h"

#include <string.h>

static gps_protocol_t gps_sanitize_protocol(gps_protocol_t protocol)
{
    switch (protocol) {
    case GPS_PROTOCOL_AUTO:
    case GPS_PROTOCOL_NMEA:
    case GPS_PROTOCOL_UBLOX:
        return protocol;
    default:
        return GPS_PROTOCOL_AUTO;
    }
}

void gps_dev_init(gps_dev_t *gps, gps_protocol_t protocol)
{
    if (gps == NULL) {
        return;
    }

    memset(gps, 0, sizeof(*gps));
    gps->requested_protocol = gps_sanitize_protocol(protocol);
    gps->active_protocol = gps->requested_protocol;
    gps->state.protocol = gps->requested_protocol;
    gps->state.fix_type = GPS_DEV_FIX_NO_FIX;

    gps_nmea_init(&gps->nmea);
    gps_ublox_init(&gps->ublox);
}

gps_frame_result_t gps_dev_process_byte(gps_dev_t *gps, uint8_t byte, uint32_t now_ms)
{
    gps_frame_result_t nmea_ret;
    gps_frame_result_t ublox_ret;

    if (gps == NULL) {
        return GPS_FRAME_NONE;
    }

    gps->state.bytes_rx++;

    /*
     * 固定协议模式只把字节喂给指定后端，避免另一套状态机把二进制数据误当成文本。
     * AUTO 模式用于新设备接入验证：两个后端同时观察字节流，先解析出有效帧的协议会被锁定。
     */
    if (gps->active_protocol == GPS_PROTOCOL_NMEA) {
        return gps_nmea_process_byte(&gps->nmea, &gps->state, byte, now_ms);
    }
    if (gps->active_protocol == GPS_PROTOCOL_UBLOX) {
        return gps_ublox_process_byte(&gps->ublox, &gps->state, byte, now_ms);
    }

    nmea_ret = gps_nmea_process_byte(&gps->nmea, &gps->state, byte, now_ms);
    ublox_ret = gps_ublox_process_byte(&gps->ublox, &gps->state, byte, now_ms);

    if (nmea_ret == GPS_FRAME_OK) {
        gps->active_protocol = GPS_PROTOCOL_NMEA;
        gps->state.protocol = GPS_PROTOCOL_NMEA;
        return GPS_FRAME_OK;
    }
    if (ublox_ret == GPS_FRAME_OK) {
        gps->active_protocol = GPS_PROTOCOL_UBLOX;
        gps->state.protocol = GPS_PROTOCOL_UBLOX;
        return GPS_FRAME_OK;
    }
    if (nmea_ret == GPS_FRAME_BAD || ublox_ret == GPS_FRAME_BAD) {
        return GPS_FRAME_BAD;
    }
    return GPS_FRAME_NONE;
}

const gps_state_t *gps_dev_get_state(const gps_dev_t *gps)
{
    return (gps != NULL) ? &gps->state : NULL;
}

bool gps_dev_has_link(const gps_dev_t *gps, uint32_t now_ms, uint32_t timeout_ms)
{
    if (gps == NULL || gps->state.last_msg_ms == 0U) {
        return false;
    }
    return (now_ms - gps->state.last_msg_ms) <= timeout_ms;
}

bool gps_dev_has_fix(const gps_dev_t *gps, uint32_t now_ms, uint32_t timeout_ms)
{
    if (gps == NULL || gps->state.last_fix_ms == 0U) {
        return false;
    }
    if (gps->state.fix_type == GPS_DEV_FIX_NO_FIX || gps->state.location_valid == 0U) {
        return false;
    }
    return (now_ms - gps->state.last_fix_ms) <= timeout_ms;
}

const char *gps_protocol_name(gps_protocol_t protocol)
{
    switch (protocol) {
    case GPS_PROTOCOL_AUTO:
        return "AUTO";
    case GPS_PROTOCOL_NMEA:
        return "NMEA";
    case GPS_PROTOCOL_UBLOX:
        return "UBLOX";
    default:
        return "UNKNOWN";
    }
}

const char *gps_fix_type_name(gps_fix_type_t fix_type)
{
    switch (fix_type) {
    case GPS_DEV_FIX_NO_FIX:
        return "NO_FIX";
    case GPS_DEV_FIX_2D:
        return "2D";
    case GPS_DEV_FIX_3D:
        return "3D";
    default:
        return "UNKNOWN";
    }
}

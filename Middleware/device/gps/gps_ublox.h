/**
 * @file gps_ublox.h
 * @brief u-blox UBX GPS 协议后端解析器
 */
#ifndef GPS_UBLOX_H
#define GPS_UBLOX_H

#include "gps_dev.h"

#ifdef __cplusplus
extern "C" {
#endif

void gps_ublox_init(gps_ublox_parser_t *parser);

/**
 * @brief 输入一个字节并推进 UBX 帧状态机（B5 62 同步 → class/id/len → payload → 校验）。
 * @return 完整且 Fletcher 校验正确返回 GPS_FRAME_OK，校验/长度非法返回 GPS_FRAME_BAD，否则 GPS_FRAME_NONE。
 */
gps_frame_result_t gps_ublox_process_byte(gps_ublox_parser_t *parser,
                                          gps_state_t *state,
                                          uint8_t byte,
                                          uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* GPS_UBLOX_H */

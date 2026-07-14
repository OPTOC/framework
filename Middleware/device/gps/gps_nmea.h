/**
 * @file gps_nmea.h
 * @brief NMEA GPS 协议后端解析器
 */
#ifndef GPS_NMEA_H
#define GPS_NMEA_H

#include "gps_dev.h"

#ifdef __cplusplus
extern "C" {
#endif

void gps_nmea_init(gps_nmea_parser_t *parser);

/**
 * @brief 输入一个字节，按 '$'…CR/LF 收集一条 NMEA 语句，行尾做异或校验并解析 GGA/RMC。
 * @return 完整且校验正确返回 GPS_FRAME_OK，校验失败/超长返回 GPS_FRAME_BAD，否则 GPS_FRAME_NONE。
 */
gps_frame_result_t gps_nmea_process_byte(gps_nmea_parser_t *parser,
                                         gps_state_t *state,
                                         uint8_t byte,
                                         uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* GPS_NMEA_H */

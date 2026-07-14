/**
 * @file gps_dev.h
 * @brief GPS/GNSS 串口设备统一前端
 * @details 参考 ArduPilot AP_GPS 的前后端思路：APP 只面对 gps_dev_t，
 *          NMEA/UBLOX 等具体协议放在后端解析器中，便于后续继续添加协议。
 */
#ifndef GPS_DEV_H
#define GPS_DEV_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GPS_DEFAULT_TIMEOUT_MS       2000U
#define GPS_NMEA_MAX_SENTENCE_LEN   96U
#define GPS_UBLOX_MAX_PAYLOAD_LEN   128U

typedef enum {
    GPS_PROTOCOL_AUTO = 0,   /* 自动识别：同时喂给 NMEA/UBLOX，先解析成功者成为活动后端 */
    GPS_PROTOCOL_NMEA = 1,   /* 固定 NMEA 文本协议 */
    GPS_PROTOCOL_UBLOX = 2,  /* 固定 u-blox UBX 二进制协议 */
} gps_protocol_t;

typedef enum {
    GPS_DEV_FIX_NO_FIX = 0, /* 未定位或定位无效，使用 GPS_DEV_ 前缀避免和 MAVLink 枚举重名 */
    GPS_DEV_FIX_2D = 2,     /* 二维定位 */
    GPS_DEV_FIX_3D = 3,     /* 三维定位 */
} gps_fix_type_t;

typedef enum {
    GPS_FRAME_NONE = 0,      /* 当前字节尚未组成完整帧 */
    GPS_FRAME_OK,            /* 完整且校验正确的帧 */
    GPS_FRAME_BAD,           /* 完整帧校验错误或长度非法 */
} gps_frame_result_t;

/**
 * @brief GPS 前端对外暴露的统一定位状态。
 *
 * 坐标采用飞控常见的整数定点格式，避免在日志和跨模块传递时引入不必要的 double：
 * - lat/lon: 度 * 1e7
 * - alt: 毫米
 * - 速度: cm/s
 * - 航向: centi-degree，0.01 度
 */
typedef struct {
    gps_protocol_t protocol;       /* 最近成功解析的协议 */
    gps_fix_type_t fix_type;       /* 当前定位状态 */
    uint8_t satellites;            /* 卫星数 */
    uint16_t hdop_x100;            /* HDOP * 100，NMEA GGA 提供 */
    uint16_t pdop_x100;            /* PDOP * 100，UBX NAV-PVT 提供 */

    int32_t lat_deg_e7;            /* 纬度，deg * 1e7 */
    int32_t lon_deg_e7;            /* 经度，deg * 1e7 */
    int32_t alt_mm;                /* 海拔高度，mm；UBX 优先使用 hMSL */

    int32_t vel_n_cms;             /* 北向速度，cm/s */
    int32_t vel_e_cms;             /* 东向速度，cm/s */
    int32_t vel_d_cms;             /* 地向速度，cm/s */
    uint32_t ground_speed_cms;     /* 水平地速，cm/s */
    int32_t ground_course_cd;      /* 地速航向，centi-degree */

    uint32_t hacc_mm;              /* 水平精度估计，mm；UBX 提供 */
    uint32_t vacc_mm;              /* 垂直精度估计，mm；UBX 提供 */

    uint32_t last_msg_ms;          /* 最近一次收到有效协议帧的时间 */
    uint32_t last_fix_ms;          /* 最近一次定位有效的时间 */

    uint32_t bytes_rx;             /* 累计输入字节数 */
    uint32_t frames_ok;            /* 校验通过的协议帧数 */
    uint32_t bad_checksum;         /* 校验失败或长度非法帧数 */
    uint32_t unsupported;          /* 校验正确但当前未使用的消息数 */

    uint8_t location_valid;        /* lat/lon/alt 是否来自有效定位 */
    uint8_t velocity_valid;        /* 速度字段是否有效 */
} gps_state_t;

/**
 * @brief NMEA 后端状态。
 *
 * 该结构放在公共头文件中是为了让 gps_dev_t 可以静态分配，不使用动态内存。
 * 上层 APP 不应直接读写这些字段。
 */
typedef struct {
    char sentence[GPS_NMEA_MAX_SENTENCE_LEN];
    uint8_t len;
    uint8_t collecting;
    uint8_t overflow;
} gps_nmea_parser_t;

typedef enum {
    GPS_UBLOX_PARSE_SYNC1 = 0,
    GPS_UBLOX_PARSE_SYNC2,
    GPS_UBLOX_PARSE_CLASS,
    GPS_UBLOX_PARSE_ID,
    GPS_UBLOX_PARSE_LEN1,
    GPS_UBLOX_PARSE_LEN2,
    GPS_UBLOX_PARSE_PAYLOAD,
    GPS_UBLOX_PARSE_CKA,
    GPS_UBLOX_PARSE_CKB,
} gps_ublox_parse_state_t;

/**
 * @brief UBLOX 后端状态，同样用于静态分配。
 */
typedef struct {
    gps_ublox_parse_state_t parse_state;
    uint8_t msg_class;
    uint8_t msg_id;
    uint16_t payload_len;
    uint16_t payload_index;
    uint8_t ck_a;
    uint8_t ck_b;
    uint8_t payload[GPS_UBLOX_MAX_PAYLOAD_LEN];
} gps_ublox_parser_t;

typedef struct {
    gps_protocol_t requested_protocol; /* 板级/APP 要求的协议，AUTO 表示自动识别 */
    gps_protocol_t active_protocol;    /* 自动识别后锁定的实际协议 */
    gps_state_t state;                 /* 协议无关的定位状态 */
    gps_nmea_parser_t nmea;            /* NMEA 后端上下文 */
    gps_ublox_parser_t ublox;          /* UBLOX 后端上下文 */
} gps_dev_t;

void gps_dev_init(gps_dev_t *gps, gps_protocol_t protocol);

/**
 * @brief 输入一个串口字节并推进协议解析；AUTO 模式下同时喂给 NMEA/UBX 后端，
 *        先解析出有效帧的协议会被锁定为活动后端。
 */
gps_frame_result_t gps_dev_process_byte(gps_dev_t *gps, uint8_t byte, uint32_t now_ms);

const gps_state_t *gps_dev_get_state(const gps_dev_t *gps);
bool gps_dev_has_link(const gps_dev_t *gps, uint32_t now_ms, uint32_t timeout_ms); /* 最近协议帧是否在 timeout_ms 内 */
bool gps_dev_has_fix(const gps_dev_t *gps, uint32_t now_ms, uint32_t timeout_ms);  /* 在线且当前为有效定位 */
const char *gps_protocol_name(gps_protocol_t protocol);
const char *gps_fix_type_name(gps_fix_type_t fix_type);

#ifdef __cplusplus
}
#endif

#endif /* GPS_DEV_H */

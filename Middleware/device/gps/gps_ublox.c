/**
 * @file gps_ublox.c
 * @brief u-blox UBX 二进制协议后端解析实现
 */
#include "gps_ublox.h"

#include <string.h>

#define UBX_SYNC1          0xB5U
#define UBX_SYNC2          0x62U
#define UBX_CLASS_NAV      0x01U
#define UBX_NAV_POSLLH     0x02U
#define UBX_NAV_SOL        0x06U
#define UBX_NAV_PVT        0x07U
#define UBX_NAV_VELNED     0x12U

/* UBX 采用小端字节序；以下 le16/le32/le32s 从 payload 缓冲按小端组装整数。 */
static uint16_t gps_ublox_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t gps_ublox_le32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static int32_t gps_ublox_le32s(const uint8_t *p)
{
    return (int32_t)gps_ublox_le32(p);
}

/* UBX 8-bit Fletcher 校验：对 class 到 payload 末尾的每个字节累加 ck_a、再累加 ck_b。 */
static void gps_ublox_checksum_add(gps_ublox_parser_t *parser, uint8_t byte)
{
    parser->ck_a = (uint8_t)(parser->ck_a + byte);
    parser->ck_b = (uint8_t)(parser->ck_b + parser->ck_a);
}

static void gps_ublox_reset(gps_ublox_parser_t *parser)
{
    parser->parse_state = GPS_UBLOX_PARSE_SYNC1;
    parser->msg_class = 0U;
    parser->msg_id = 0U;
    parser->payload_len = 0U;
    parser->payload_index = 0U;
    parser->ck_a = 0U;
    parser->ck_b = 0U;
}

static gps_fix_type_t gps_ublox_fix_from_type(uint8_t fix_type, uint8_t flags)
{
    /*
     * UBX NAV-PVT/SOL 中 flags bit0 为 gnssFixOK/GPSfixOK。
     * fixType: 0/1 无效，2=2D，3=3D，4/5 也可视为有效 3D。
     */
    if ((flags & 0x01U) == 0U || fix_type < 2U) {
        return GPS_DEV_FIX_NO_FIX;
    }
    if (fix_type == 2U) {
        return GPS_DEV_FIX_2D;
    }
    return GPS_DEV_FIX_3D;
}

static void gps_ublox_mark_fix_time(gps_state_t *state, uint32_t now_ms)
{
    if (state->fix_type != GPS_DEV_FIX_NO_FIX) {
        state->last_fix_ms = now_ms;
        state->location_valid = 1U;
    } else {
        state->location_valid = 0U;
        state->velocity_valid = 0U;
    }
}

static void gps_ublox_parse_nav_pvt(const uint8_t *p,
                                    uint16_t len,
                                    gps_state_t *state,
                                    uint32_t now_ms)
{
    uint8_t fix_type;
    uint8_t flags;

    if (len < 92U) {
        state->unsupported++;
        return;
    }

    /*
     * NAV-PVT 是新款 u-blox 最常用的整合定位消息，字段单位如下：
     * - lon/lat: deg * 1e-7，直接匹配工程统一格式；
     * - hMSL/height: mm；
     * - velN/E/D/gSpeed: mm/s，需要 /10 转 cm/s；
     * - headMot: deg * 1e-5，需要 /1000 转 centi-degree；
     * - pDOP: 0.01。
     */
    fix_type = p[20];
    flags = p[21];
    state->fix_type = gps_ublox_fix_from_type(fix_type, flags);
    state->satellites = p[23];

    state->lon_deg_e7 = gps_ublox_le32s(&p[24]);
    state->lat_deg_e7 = gps_ublox_le32s(&p[28]);
    state->alt_mm = gps_ublox_le32s(&p[36]);       /* hMSL，比 ellipsoid height 更适合日志观察 */
    state->hacc_mm = gps_ublox_le32(&p[40]);
    state->vacc_mm = gps_ublox_le32(&p[44]);

    state->vel_n_cms = gps_ublox_le32s(&p[48]) / 10;
    state->vel_e_cms = gps_ublox_le32s(&p[52]) / 10;
    state->vel_d_cms = gps_ublox_le32s(&p[56]) / 10;
    state->ground_speed_cms = gps_ublox_le32(&p[60]) / 10U;
    state->ground_course_cd = gps_ublox_le32s(&p[64]) / 1000;
    state->pdop_x100 = gps_ublox_le16(&p[76]);

    gps_ublox_mark_fix_time(state, now_ms);
    state->velocity_valid = (state->fix_type != GPS_DEV_FIX_NO_FIX) ? 1U : 0U;
}

static void gps_ublox_parse_nav_posllh(const uint8_t *p,
                                       uint16_t len,
                                       gps_state_t *state,
                                       uint32_t now_ms)
{
    if (len < 28U) {
        state->unsupported++;
        return;
    }

    /*
     * 旧配置可能只输出 POSLLH + VELNED + SOL。POSLLH 本身不带 fixType，
     * 因此只更新坐标字段，是否有效由 SOL/PVT 最近给出的 fix 状态决定。
     */
    state->lon_deg_e7 = gps_ublox_le32s(&p[4]);
    state->lat_deg_e7 = gps_ublox_le32s(&p[8]);
    state->alt_mm = gps_ublox_le32s(&p[16]);       /* hMSL */
    state->hacc_mm = gps_ublox_le32(&p[20]);
    state->vacc_mm = gps_ublox_le32(&p[24]);
    if (state->fix_type != GPS_DEV_FIX_NO_FIX) {
        state->location_valid = 1U;
        state->last_fix_ms = now_ms;
    }
}

static void gps_ublox_parse_nav_velned(const uint8_t *p,
                                       uint16_t len,
                                       gps_state_t *state)
{
    if (len < 36U) {
        state->unsupported++;
        return;
    }

    state->vel_n_cms = gps_ublox_le32s(&p[4]);
    state->vel_e_cms = gps_ublox_le32s(&p[8]);
    state->vel_d_cms = gps_ublox_le32s(&p[12]);
    state->ground_speed_cms = gps_ublox_le32(&p[20]);
    state->ground_course_cd = gps_ublox_le32s(&p[24]) / 1000;

    /*
     * NAV-VELNED 的速度单位是 cm/s，和工程统一格式一致，不需要缩放。
     * 只有当前已有有效 fix 时才把速度标记为可用。
     */
    state->velocity_valid = (state->fix_type != GPS_DEV_FIX_NO_FIX) ? 1U : 0U;
}

static void gps_ublox_parse_nav_sol(const uint8_t *p,
                                    uint16_t len,
                                    gps_state_t *state,
                                    uint32_t now_ms)
{
    uint8_t fix_type;
    uint8_t flags;

    if (len < 52U) {
        state->unsupported++;
        return;
    }

    fix_type = p[10];
    flags = p[11];
    state->fix_type = gps_ublox_fix_from_type(fix_type, flags);
    state->satellites = p[47];
    if (state->fix_type != GPS_DEV_FIX_NO_FIX) {
        state->last_fix_ms = now_ms;
    } else {
        state->location_valid = 0U;
        state->velocity_valid = 0U;
    }
}

static gps_frame_result_t gps_ublox_handle_packet(gps_ublox_parser_t *parser,
                                                  gps_state_t *state,
                                                  uint32_t now_ms)
{
    state->frames_ok++;
    state->last_msg_ms = now_ms;
    state->protocol = GPS_PROTOCOL_UBLOX;

    if (parser->msg_class != UBX_CLASS_NAV) {
        state->unsupported++;
        return GPS_FRAME_OK;
    }

    switch (parser->msg_id) {
    case UBX_NAV_PVT:
        gps_ublox_parse_nav_pvt(parser->payload, parser->payload_len, state, now_ms);
        break;
    case UBX_NAV_POSLLH:
        gps_ublox_parse_nav_posllh(parser->payload, parser->payload_len, state, now_ms);
        break;
    case UBX_NAV_VELNED:
        gps_ublox_parse_nav_velned(parser->payload, parser->payload_len, state);
        break;
    case UBX_NAV_SOL:
        gps_ublox_parse_nav_sol(parser->payload, parser->payload_len, state, now_ms);
        break;
    default:
        state->unsupported++;
        break;
    }

    return GPS_FRAME_OK;
}

void gps_ublox_init(gps_ublox_parser_t *parser)
{
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    gps_ublox_reset(parser);
}

gps_frame_result_t gps_ublox_process_byte(gps_ublox_parser_t *parser,
                                          gps_state_t *state,
                                          uint8_t byte,
                                          uint32_t now_ms)
{
    gps_frame_result_t result;

    if (parser == NULL || state == NULL) {
        return GPS_FRAME_NONE;
    }

    switch (parser->parse_state) {
    case GPS_UBLOX_PARSE_SYNC1:
        if (byte == UBX_SYNC1) {
            parser->parse_state = GPS_UBLOX_PARSE_SYNC2;
        }
        break;

    case GPS_UBLOX_PARSE_SYNC2:
        if (byte == UBX_SYNC2) {
            parser->parse_state = GPS_UBLOX_PARSE_CLASS;
            parser->ck_a = 0U;
            parser->ck_b = 0U;
        } else {
            parser->parse_state = (byte == UBX_SYNC1) ? GPS_UBLOX_PARSE_SYNC2
                                                      : GPS_UBLOX_PARSE_SYNC1;
        }
        break;

    case GPS_UBLOX_PARSE_CLASS:
        parser->msg_class = byte;
        gps_ublox_checksum_add(parser, byte);
        parser->parse_state = GPS_UBLOX_PARSE_ID;
        break;

    case GPS_UBLOX_PARSE_ID:
        parser->msg_id = byte;
        gps_ublox_checksum_add(parser, byte);
        parser->parse_state = GPS_UBLOX_PARSE_LEN1;
        break;

    case GPS_UBLOX_PARSE_LEN1:
        parser->payload_len = byte;
        gps_ublox_checksum_add(parser, byte);
        parser->parse_state = GPS_UBLOX_PARSE_LEN2;
        break;

    case GPS_UBLOX_PARSE_LEN2:
        parser->payload_len |= (uint16_t)((uint16_t)byte << 8);
        gps_ublox_checksum_add(parser, byte);
        parser->payload_index = 0U;
        if (parser->payload_len > GPS_UBLOX_MAX_PAYLOAD_LEN) {
            /*
             * 当前仅接收 NAV-PVT/POSLLH/VELNED/SOL，128 字节足够。
             * 超长包直接丢弃并重新同步，避免缓冲区溢出。
             */
            state->bad_checksum++;
            gps_ublox_reset(parser);
            return GPS_FRAME_BAD;
        }
        parser->parse_state = (parser->payload_len == 0U) ? GPS_UBLOX_PARSE_CKA
                                                          : GPS_UBLOX_PARSE_PAYLOAD;
        break;

    case GPS_UBLOX_PARSE_PAYLOAD:
        parser->payload[parser->payload_index++] = byte;
        gps_ublox_checksum_add(parser, byte);
        if (parser->payload_index >= parser->payload_len) {
            parser->parse_state = GPS_UBLOX_PARSE_CKA;
        }
        break;

    case GPS_UBLOX_PARSE_CKA:
        if (byte != parser->ck_a) {
            state->bad_checksum++;
            gps_ublox_reset(parser);
            return GPS_FRAME_BAD;
        }
        parser->parse_state = GPS_UBLOX_PARSE_CKB;
        break;

    case GPS_UBLOX_PARSE_CKB:
        if (byte != parser->ck_b) {
            state->bad_checksum++;
            gps_ublox_reset(parser);
            return GPS_FRAME_BAD;
        }
        result = gps_ublox_handle_packet(parser, state, now_ms);
        gps_ublox_reset(parser);
        return result;

    default:
        gps_ublox_reset(parser);
        break;
    }

    return GPS_FRAME_NONE;
}

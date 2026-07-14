/**
 * @file gps_nmea.c
 * @brief NMEA GPS 协议后端解析实现
 */
#include "gps_nmea.h"

#include <ctype.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

static void gps_nmea_reset_sentence(gps_nmea_parser_t *parser)
{
    parser->len = 0U;
    parser->collecting = 0U;
    parser->overflow = 0U;
}

/* 单个 ASCII 十六进制字符转数值，用于解析 '*' 后两位校验和；非法字符返回 -1。 */
static int gps_nmea_hex_value(char ch)
{
    if (ch >= '0' && ch <= '9') {
        return ch - '0';
    }
    if (ch >= 'A' && ch <= 'F') {
        return ch - 'A' + 10;
    }
    if (ch >= 'a' && ch <= 'f') {
        return ch - 'a' + 10;
    }
    return -1;
}

/*
 * 从逗号分隔的语句体中取出第 index 个字段（0 基，index 0 为语句类型），复制到 out。
 * 字段可能为空（连续逗号），此时返回长度为 0 的字符串；索引越界返回 false。
 */
static bool gps_nmea_get_field(const char *body, uint8_t index, char *out, size_t out_len)
{
    const char *field_start;
    const char *p;
    uint8_t current = 0U;
    size_t copy_len;

    if (body == NULL || out == NULL || out_len == 0U) {
        return false;
    }

    field_start = body;
    for (p = body; ; p++) {
        if (*p != ',' && *p != '\0') {
            continue;
        }

        if (current == index) {
            copy_len = (size_t)(p - field_start);
            if (copy_len >= out_len) {
                copy_len = out_len - 1U;
            }
            memcpy(out, field_start, copy_len);
            out[copy_len] = '\0';
            return true;
        }

        if (*p == '\0') {
            break;
        }
        current++;
        field_start = p + 1;
    }

    out[0] = '\0';
    return false;
}

static bool gps_nmea_sentence_is(const char *type, const char *suffix)
{
    size_t type_len;

    if (type == NULL || suffix == NULL) {
        return false;
    }

    /*
     * NMEA 语句前两位是 talker，例如 GP/GN/BD，后 3 位才是语句类型。
     * 因此 GPGGA、GNGGA、BDGGA 都按 GGA 处理。
     */
    type_len = strlen(type);
    if (type_len < 3U) {
        return false;
    }
    return strcmp(&type[type_len - 3U], suffix) == 0;
}

/* 以下 parse_* 均把单个 NMEA 文本字段转成工程定点单位；空字段或非数字返回 false，调用方据此跳过更新。 */
static bool gps_nmea_parse_int(const char *field, int32_t *out)
{
    char *endp;
    long value;

    if (field == NULL || out == NULL || field[0] == '\0') {
        return false;
    }

    value = strtol(field, &endp, 10);
    if (endp == field) {
        return false;
    }
    *out = (int32_t)value;
    return true;
}

static bool gps_nmea_parse_u8(const char *field, uint8_t *out)
{
    int32_t value;

    if (!gps_nmea_parse_int(field, &value) || value < 0 || value > 255) {
        return false;
    }
    *out = (uint8_t)value;
    return true;
}

/* 解析 HDOP 等小数字段并按 ×100 定点化（如 "1.25" → 125）。 */
static bool gps_nmea_parse_float_x100(const char *field, uint16_t *out)
{
    char *endp;
    float value;

    if (field == NULL || out == NULL || field[0] == '\0') {
        return false;
    }

    value = strtof(field, &endp);
    if (endp == field || value < 0.0f) {
        return false;
    }
    *out = (uint16_t)(value * 100.0f + 0.5f);
    return true;
}

/* 海拔字段单位为米，转成毫米整数（四舍五入，兼顾负值）。 */
static bool gps_nmea_parse_alt_mm(const char *field, int32_t *out)
{
    char *endp;
    float value_m;

    if (field == NULL || out == NULL || field[0] == '\0') {
        return false;
    }

    value_m = strtof(field, &endp);
    if (endp == field) {
        return false;
    }
    *out = (int32_t)(value_m * 1000.0f + ((value_m >= 0.0f) ? 0.5f : -0.5f));
    return true;
}

static bool gps_nmea_parse_deg_e7(const char *field, char hemi, int32_t *out)
{
    char *endp;
    float raw;
    int32_t degrees;
    float minutes;
    float value_deg;

    if (field == NULL || out == NULL || field[0] == '\0') {
        return false;
    }

    raw = strtof(field, &endp);
    if (endp == field) {
        return false;
    }

    /*
     * NMEA 经纬度格式为 ddmm.mmmm 或 dddmm.mmmm：
     * - 整数除以 100 得到度；
     * - 剩余部分是角分，需要 /60 转成度；
     * - 半球字段 S/W 表示负值。
     */
    degrees = (int32_t)(raw / 100.0f);
    minutes = raw - ((float)degrees * 100.0f);
    value_deg = (float)degrees + minutes / 60.0f;
    if (hemi == 'S' || hemi == 's' || hemi == 'W' || hemi == 'w') {
        value_deg = -value_deg;
    }

    *out = (int32_t)(value_deg * 10000000.0f + ((value_deg >= 0.0f) ? 0.5f : -0.5f));
    return true;
}

static bool gps_nmea_parse_speed_knots_cms(const char *field, uint32_t *out)
{
    char *endp;
    float knots;

    if (field == NULL || out == NULL || field[0] == '\0') {
        return false;
    }

    knots = strtof(field, &endp);
    if (endp == field || knots < 0.0f) {
        return false;
    }

    /* 1 knot = 0.514444 m/s = 51.4444 cm/s。 */
    *out = (uint32_t)(knots * 51.4444f + 0.5f);
    return true;
}

static bool gps_nmea_parse_course_cd(const char *field, int32_t *out)
{
    char *endp;
    float deg;
    int32_t cd;

    if (field == NULL || out == NULL || field[0] == '\0') {
        return false;
    }

    deg = strtof(field, &endp);
    if (endp == field) {
        return false;
    }

    cd = (int32_t)(deg * 100.0f + ((deg >= 0.0f) ? 0.5f : -0.5f));
    while (cd < 0) {
        cd += 36000;
    }
    while (cd >= 36000) {
        cd -= 36000;
    }
    *out = cd;
    return true;
}

static void gps_nmea_parse_gga(const char *body, gps_state_t *state, uint32_t now_ms)
{
    char field[20];
    char lat_field[20];
    char lon_field[20];
    char ns_field[4];
    char ew_field[4];
    int32_t quality = 0;
    int32_t lat;
    int32_t lon;
    int32_t alt;
    uint8_t satellites;
    uint16_t hdop;

    /*
     * GGA 字段（0 基，body 已去掉 '$' 与 '*校验'）：
     *   0=类型 1=UTC 2=纬度 3=N/S 4=经度 5=E/W 6=fix质量
     *   7=卫星数 8=HDOP 9=海拔(m) 10=海拔单位 11=大地水准面差 ...
     */
    (void)gps_nmea_get_field(body, 6U, field, sizeof(field));
    (void)gps_nmea_parse_int(field, &quality);

    if (gps_nmea_get_field(body, 7U, field, sizeof(field)) &&
        gps_nmea_parse_u8(field, &satellites)) {
        state->satellites = satellites;
    }

    if (gps_nmea_get_field(body, 8U, field, sizeof(field)) &&
        gps_nmea_parse_float_x100(field, &hdop)) {
        state->hdop_x100 = hdop;
    }

    if (quality <= 0) {
        state->fix_type = GPS_DEV_FIX_NO_FIX;
        state->location_valid = 0U;
        state->velocity_valid = 0U;
        return;
    }

    (void)gps_nmea_get_field(body, 2U, lat_field, sizeof(lat_field));
    (void)gps_nmea_get_field(body, 3U, ns_field, sizeof(ns_field));
    (void)gps_nmea_get_field(body, 4U, lon_field, sizeof(lon_field));
    (void)gps_nmea_get_field(body, 5U, ew_field, sizeof(ew_field));

    if (gps_nmea_parse_deg_e7(lat_field, ns_field[0], &lat) &&
        gps_nmea_parse_deg_e7(lon_field, ew_field[0], &lon)) {
        state->lat_deg_e7 = lat;
        state->lon_deg_e7 = lon;
        state->location_valid = 1U;
    }

    if (gps_nmea_get_field(body, 9U, field, sizeof(field)) &&
        gps_nmea_parse_alt_mm(field, &alt)) {
        state->alt_mm = alt;
    }

    /*
     * GGA 只给 fix quality，不直接给 2D/3D。这里按常见规则用卫星数粗略区分：
     * >=4 颗可形成 3D，低于 4 颗保守标记为 2D。
     */
    state->fix_type = (state->satellites >= 4U) ? GPS_DEV_FIX_3D : GPS_DEV_FIX_2D;
    state->last_fix_ms = now_ms;
}

static void gps_nmea_parse_rmc(const char *body, gps_state_t *state, uint32_t now_ms)
{
    char field[20];
    char lat_field[20];
    char lon_field[20];
    char ns_field[4];
    char ew_field[4];
    int32_t lat;
    int32_t lon;
    uint32_t speed_cms;
    int32_t course_cd;

    /*
     * RMC 字段（0 基）：
     *   0=类型 1=UTC 2=状态(A有效/V无效) 3=纬度 4=N/S 5=经度 6=E/W
     *   7=地速(knots) 8=航向(deg) 9=日期 ...
     */
    (void)gps_nmea_get_field(body, 2U, field, sizeof(field));
    if (field[0] != 'A') {
        state->fix_type = GPS_DEV_FIX_NO_FIX;
        state->location_valid = 0U;
        state->velocity_valid = 0U;
        return;
    }

    (void)gps_nmea_get_field(body, 3U, lat_field, sizeof(lat_field));
    (void)gps_nmea_get_field(body, 4U, ns_field, sizeof(ns_field));
    (void)gps_nmea_get_field(body, 5U, lon_field, sizeof(lon_field));
    (void)gps_nmea_get_field(body, 6U, ew_field, sizeof(ew_field));

    if (gps_nmea_parse_deg_e7(lat_field, ns_field[0], &lat) &&
        gps_nmea_parse_deg_e7(lon_field, ew_field[0], &lon)) {
        state->lat_deg_e7 = lat;
        state->lon_deg_e7 = lon;
        state->location_valid = 1U;
    }

    if (gps_nmea_get_field(body, 7U, field, sizeof(field)) &&
        gps_nmea_parse_speed_knots_cms(field, &speed_cms)) {
        state->ground_speed_cms = speed_cms;
        state->velocity_valid = 1U;
    }

    if (gps_nmea_get_field(body, 8U, field, sizeof(field)) &&
        gps_nmea_parse_course_cd(field, &course_cd)) {
        state->ground_course_cd = course_cd;
    }

    if (state->fix_type == GPS_DEV_FIX_NO_FIX) {
        state->fix_type = GPS_DEV_FIX_2D;
    }
    state->last_fix_ms = now_ms;
}

static gps_frame_result_t gps_nmea_parse_sentence(gps_nmea_parser_t *parser,
                                                  gps_state_t *state,
                                                  uint32_t now_ms)
{
    char *star;
    char body[GPS_NMEA_MAX_SENTENCE_LEN];
    char type[12];
    uint8_t calc = 0U;
    uint8_t expected;
    size_t body_len;
    int high;
    int low;

    parser->sentence[parser->len] = '\0';
    star = strchr(parser->sentence, '*');
    if (star == NULL || star[1] == '\0' || star[2] == '\0') {
        state->bad_checksum++;
        return GPS_FRAME_BAD;
    }

    high = gps_nmea_hex_value(star[1]);
    low = gps_nmea_hex_value(star[2]);
    if (high < 0 || low < 0) {
        state->bad_checksum++;
        return GPS_FRAME_BAD;
    }
    expected = (uint8_t)(((uint8_t)high << 4) | (uint8_t)low);

    for (char *p = parser->sentence; p < star; p++) {
        calc ^= (uint8_t)(*p);
    }
    if (calc != expected) {
        state->bad_checksum++;
        return GPS_FRAME_BAD;
    }

    body_len = (size_t)(star - parser->sentence);
    if (body_len >= sizeof(body)) {
        body_len = sizeof(body) - 1U;
    }
    memcpy(body, parser->sentence, body_len);
    body[body_len] = '\0';

    state->frames_ok++;
    state->last_msg_ms = now_ms;
    state->protocol = GPS_PROTOCOL_NMEA;

    if (!gps_nmea_get_field(body, 0U, type, sizeof(type))) {
        state->unsupported++;
        return GPS_FRAME_OK;
    }

    if (gps_nmea_sentence_is(type, "GGA")) {
        gps_nmea_parse_gga(body, state, now_ms);
    } else if (gps_nmea_sentence_is(type, "RMC")) {
        gps_nmea_parse_rmc(body, state, now_ms);
    } else {
        /*
         * GSA/GSV/VTG 等语句虽然暂时不参与定位状态更新，但它们通过校验后仍说明
         * 当前串口协议是 NMEA，因此返回 OK，前端可据此完成协议识别。
         */
        state->unsupported++;
    }

    return GPS_FRAME_OK;
}

void gps_nmea_init(gps_nmea_parser_t *parser)
{
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
}

gps_frame_result_t gps_nmea_process_byte(gps_nmea_parser_t *parser,
                                         gps_state_t *state,
                                         uint8_t byte,
                                         uint32_t now_ms)
{
    gps_frame_result_t result;

    if (parser == NULL || state == NULL) {
        return GPS_FRAME_NONE;
    }

    if (byte == '$') {
        parser->len = 0U;
        parser->collecting = 1U;
        parser->overflow = 0U;
        return GPS_FRAME_NONE;
    }

    if (parser->collecting == 0U) {
        return GPS_FRAME_NONE;
    }

    if (byte == '\r' || byte == '\n') {
        if (parser->len == 0U) {
            gps_nmea_reset_sentence(parser);
            return GPS_FRAME_NONE;
        }
        if (parser->overflow != 0U) {
            state->bad_checksum++;
            gps_nmea_reset_sentence(parser);
            return GPS_FRAME_BAD;
        }

        result = gps_nmea_parse_sentence(parser, state, now_ms);
        gps_nmea_reset_sentence(parser);
        return result;
    }

    /*
     * sentence 缓冲区只保存 '$' 之后、CR/LF 之前的内容。超长时不继续写入，
     * 等到行结束再统一返回 BAD，避免半帧残留影响下一条语句。
     */
    if (parser->len < (GPS_NMEA_MAX_SENTENCE_LEN - 1U)) {
        parser->sentence[parser->len++] = (char)byte;
    } else {
        parser->overflow = 1U;
    }

    return GPS_FRAME_NONE;
}

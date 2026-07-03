/**
 * @file elrs_receiver.c
 * @brief 基于 CRSF 帧的 ELRS 接收机后端
 */
#include "elrs_receiver.h"

#include <string.h>

#define CRSF_ADDRESS_FLIGHT_CONTROLLER  0xC8U
#define CRSF_ADDRESS_CRSF_RECEIVER      0xECU
#define CRSF_ADDRESS_RADIO_TRANSMITTER  0xEAU
#define CRSF_ADDRESS_BROADCAST          0x00U

#define CRSF_FRAMETYPE_LINK_STATISTICS  0x14U
#define CRSF_FRAMETYPE_RC_CHANNELS      0x16U

#define CRSF_FRAME_MIN_LEN              2U
#define CRSF_FRAME_MAX_LEN              62U
#define CRSF_RC_CHANNEL_PAYLOAD_LEN     22U
#define CRSF_LINK_STATS_PAYLOAD_LEN     10U

#define CRSF_CHANNEL_VALUE_MIN          172
#define CRSF_CHANNEL_VALUE_MID          992
#define CRSF_CHANNEL_VALUE_MAX          1811

/* CRSF 帧以设备地址开头，不是固定单字节同步头。这里接受接收机到飞控链路中
 * 常见的地址，便于解析器从原始 UART 字节流中重新同步。
 */
static bool crsf_is_address(uint8_t byte)
{
    return byte == CRSF_ADDRESS_FLIGHT_CONTROLLER ||
           byte == CRSF_ADDRESS_CRSF_RECEIVER ||
           byte == CRSF_ADDRESS_RADIO_TRANSMITTER ||
           byte == CRSF_ADDRESS_BROADCAST;
}

static uint8_t crsf_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;

    while (len-- > 0U) {
        crc ^= *data++;
        for (uint8_t bit = 0; bit < 8U; bit++) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((crc << 1U) ^ 0xD5U);
            } else {
                crc <<= 1U;
            }
        }
    }

    return crc;
}

/* 将 CRSF 11-bit 通道值转换为常见的 RC 微秒值。
 * 常见 CRSF 范围为 172..1811，中位值约为 992。
 */
static uint16_t crsf_channel_to_us(uint16_t raw)
{
    if (raw < CRSF_CHANNEL_VALUE_MIN) {
        raw = CRSF_CHANNEL_VALUE_MIN;
    } else if (raw > CRSF_CHANNEL_VALUE_MAX) {
        raw = CRSF_CHANNEL_VALUE_MAX;
    }

    int32_t us = 1500 + (((int32_t)raw - CRSF_CHANNEL_VALUE_MID) * 5) / 8;

    if (us < 800) {
        us = 800;
    } else if (us > 2200) {
        us = 2200;
    }

    return (uint16_t)us;
}

static uint16_t crsf_read_11bit_channel(const uint8_t *payload, uint8_t channel)
{
    /* CRSF 将 16 个通道按连续 little-endian 11-bit 值打包：
     * 16 * 11 = 176 bit = 22 byte。
     */
    uint16_t bit_offset = (uint16_t)channel * 11U;
    uint8_t byte_offset = (uint8_t)(bit_offset / 8U);
    uint8_t shift = (uint8_t)(bit_offset % 8U);
    uint32_t packed = payload[byte_offset];

    if ((byte_offset + 1U) < CRSF_RC_CHANNEL_PAYLOAD_LEN) {
        packed |= (uint32_t)payload[byte_offset + 1U] << 8U;
    }
    if ((byte_offset + 2U) < CRSF_RC_CHANNEL_PAYLOAD_LEN) {
        packed |= (uint32_t)payload[byte_offset + 2U] << 16U;
    }

    return (uint16_t)((packed >> shift) & 0x07FFU);
}

static void elrs_parse_rc_channels(elrs_receiver_t *rx,
                                   const uint8_t *payload,
                                   uint32_t now_ms)
{
    for (uint8_t i = 0; i < ELRS_RC_CHANNELS; i++) {
        uint16_t raw = crsf_read_11bit_channel(payload, i);
        rx->channels_raw[i] = raw;
        rx->channels_us[i] = crsf_channel_to_us(raw);
    }

    rx->channels_valid = true;
    rx->last_rc_frame_ms = now_ms;
}

static void elrs_parse_link_stats(elrs_receiver_t *rx, const uint8_t *payload)
{
    /* CRSF 帧内 RSSI 是正数幅值；这里统一保存成 dBm 风格的负值，
     * 上层读取时不需要再记忆协议内部约定。
     */
    rx->link_stats.uplink_rssi_1_dbm = -(int8_t)payload[0];
    rx->link_stats.uplink_rssi_2_dbm = -(int8_t)payload[1];
    rx->link_stats.uplink_link_quality = payload[2];
    rx->link_stats.uplink_snr_db = (int8_t)payload[3];
    rx->link_stats.active_antenna = payload[4];
    rx->link_stats.rf_mode = payload[5];
    rx->link_stats.uplink_tx_power = payload[6];
    rx->link_stats.downlink_rssi_dbm = -(int8_t)payload[7];
    rx->link_stats.downlink_link_quality = payload[8];
    rx->link_stats.downlink_snr_db = (int8_t)payload[9];
}

static elrs_frame_result_t elrs_process_frame(elrs_receiver_t *rx, uint32_t now_ms)
{
    /* CRSF 帧格式：
     *   [0] 地址
     *   [1] 长度 = type + payload + crc
     *   [2] 类型
     *   [3..] 负载
     *   [length+1] crc8(type + payload)
     */
    uint8_t frame_len = rx->parser_buf[1];
    uint8_t frame_type = rx->parser_buf[2];
    uint8_t payload_len = (uint8_t)(frame_len - 2U);
    const uint8_t *payload = &rx->parser_buf[3];
    uint8_t expected_crc = rx->parser_buf[frame_len + 1U];
    uint8_t actual_crc = crsf_crc8(&rx->parser_buf[2], (uint8_t)(frame_len - 1U));

    /* CRSF CRC 的计算范围是 type + payload，不包含 address 和 length。
     * 如果这里持续 bad_crc，优先排查波特率、反相、电平和接线，而不是通道解包。
     */
    if (actual_crc != expected_crc) {
        rx->frames_bad_crc++;
        return ELRS_FRAME_BAD_CRC;
    }

    rx->frames_ok++;
    rx->last_frame_ms = now_ms;

    switch (frame_type) {
    case CRSF_FRAMETYPE_RC_CHANNELS:
        if (payload_len == CRSF_RC_CHANNEL_PAYLOAD_LEN) {
            elrs_parse_rc_channels(rx, payload, now_ms);
            return ELRS_FRAME_RC_CHANNELS;
        }
        break;

    case CRSF_FRAMETYPE_LINK_STATISTICS:
        if (payload_len == CRSF_LINK_STATS_PAYLOAD_LEN) {
            elrs_parse_link_stats(rx, payload);
            return ELRS_FRAME_LINK_STATS;
        }
        break;

    default:
        break;
    }

    return ELRS_FRAME_IGNORED;
}

void elrs_receiver_init(elrs_receiver_t *rx, uint32_t failsafe_timeout_ms)
{
    if (rx == NULL) {
        return;
    }

    memset(rx, 0, sizeof(*rx));
    rx->failsafe_timeout_ms = (failsafe_timeout_ms == 0U) ?
                              ELRS_DEFAULT_LINK_TIMEOUT_MS :
                              failsafe_timeout_ms;

    for (uint8_t i = 0; i < ELRS_RC_CHANNELS; i++) {
        rx->channels_raw[i] = CRSF_CHANNEL_VALUE_MID;
        rx->channels_us[i] = 1500U;
    }
}

void elrs_receiver_reset(elrs_receiver_t *rx)
{
    uint32_t timeout_ms;

    if (rx == NULL) {
        return;
    }

    timeout_ms = rx->failsafe_timeout_ms;
    elrs_receiver_init(rx, timeout_ms);
}

elrs_frame_result_t elrs_receiver_process_byte(elrs_receiver_t *rx,
                                               uint8_t byte,
                                               uint32_t now_ms)
{
    if (rx == NULL) {
        return ELRS_FRAME_NONE;
    }

    if (rx->parser_len == 0U) {
        if (!crsf_is_address(byte)) {
            return ELRS_FRAME_NONE;
        }
        rx->parser_buf[rx->parser_len++] = byte;
        return ELRS_FRAME_NONE;
    }

    if (rx->parser_len == 1U) {
        /* length 不包含地址和 length 字节本身，但包含 type 和 CRC。 */
        if (byte < CRSF_FRAME_MIN_LEN || byte > CRSF_FRAME_MAX_LEN) {
            rx->parser_len = 0;
            rx->expected_len = 0;
            return ELRS_FRAME_NONE;
        }
        rx->parser_buf[rx->parser_len++] = byte;
        /* parser_buf 保存 address + length + 后续 length 个字节，所以完整帧总长为 length + 2。 */
        rx->expected_len = (uint8_t)(byte + 2U);
        return ELRS_FRAME_NONE;
    }

    rx->parser_buf[rx->parser_len++] = byte;
    if (rx->parser_len < rx->expected_len) {
        return ELRS_FRAME_NONE;
    }

    elrs_frame_result_t result = elrs_process_frame(rx, now_ms);
    rx->parser_len = 0;
    rx->expected_len = 0;
    return result;
}

bool elrs_receiver_process(elrs_receiver_t *rx,
                           const uint8_t *data,
                           size_t len,
                           uint32_t now_ms)
{
    bool updated = false;

    if (rx == NULL || data == NULL) {
        return false;
    }

    for (size_t i = 0; i < len; i++) {
        if (elrs_receiver_process_byte(rx, data[i], now_ms) == ELRS_FRAME_RC_CHANNELS) {
            updated = true;
        }
    }

    return updated;
}

bool elrs_receiver_channels_valid(const elrs_receiver_t *rx)
{
    return rx != NULL && rx->channels_valid;
}

bool elrs_receiver_has_link(const elrs_receiver_t *rx, uint32_t now_ms)
{
    if (rx == NULL || !rx->channels_valid) {
        return false;
    }

    return (now_ms - rx->last_rc_frame_ms) <= rx->failsafe_timeout_ms;
}

app_ret_t elrs_receiver_get_channel_us(const elrs_receiver_t *rx,
                                       uint8_t channel,
                                       uint16_t *value_us)
{
    if (rx == NULL || value_us == NULL) {
        return APP_NULL;
    }
    if (channel >= ELRS_RC_CHANNELS || !rx->channels_valid) {
        return APP_ERR;
    }

    *value_us = rx->channels_us[channel];
    return APP_OK;
}

app_ret_t elrs_receiver_get_channels_us(const elrs_receiver_t *rx,
                                        uint16_t *channels,
                                        size_t channel_count)
{
    if (rx == NULL || channels == NULL) {
        return APP_NULL;
    }
    if (!rx->channels_valid || channel_count < ELRS_RC_CHANNELS) {
        return APP_ERR;
    }

    memcpy(channels, rx->channels_us, sizeof(rx->channels_us));
    return APP_OK;
}

const elrs_link_stats_t *elrs_receiver_get_link_stats(const elrs_receiver_t *rx)
{
    if (rx == NULL) {
        return NULL;
    }

    return &rx->link_stats;
}

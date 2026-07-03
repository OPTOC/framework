/**
 * @file elrs_receiver.h
 * @brief 基于 CRSF 串口协议的 ELRS 接收机后端
 * @details 本模块不直接持有 UART。串口前端从 SerialManager 选中的端口取数，
 *          再把字节流喂给本解析器；本模块只输出通道值和链路状态。
 */
#ifndef ELRS_RECEIVER_H
#define ELRS_RECEIVER_H

#include "app.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ELRS_RC_CHANNELS              16U
#define ELRS_CRSF_BAUDRATE            420000U
#define ELRS_DEFAULT_LINK_TIMEOUT_MS  250U

/**
 * @brief 收到完整 CRSF 帧后的解析结果
 */
typedef enum {
    ELRS_FRAME_NONE = 0,
    ELRS_FRAME_RC_CHANNELS,
    ELRS_FRAME_LINK_STATS,
    ELRS_FRAME_IGNORED,
    ELRS_FRAME_BAD_CRC,
} elrs_frame_result_t;

/**
 * @brief CRSF 链路统计帧解码后的结果
 */
typedef struct {
    int8_t  uplink_rssi_1_dbm;
    int8_t  uplink_rssi_2_dbm;
    uint8_t uplink_link_quality;
    int8_t  uplink_snr_db;
    uint8_t active_antenna;
    uint8_t rf_mode;
    uint8_t uplink_tx_power;
    int8_t  downlink_rssi_dbm;
    uint8_t downlink_link_quality;
    int8_t  downlink_snr_db;
} elrs_link_stats_t;

/**
 * @brief 有状态的 ELRS/CRSF 接收机解析器
 *
 * `channels_raw` 保存 CRSF 原始 11-bit 通道值；`channels_us` 保存换算后的
 * PWM 微秒值，方便后续控制逻辑直接使用。解析状态保存在对象内部，后续如需
 * 支持多个接收机，只需要创建多个实例。
 */
typedef struct {
    uint16_t channels_us[ELRS_RC_CHANNELS];
    uint16_t channels_raw[ELRS_RC_CHANNELS];
    elrs_link_stats_t link_stats;
    uint32_t last_frame_ms;
    uint32_t last_rc_frame_ms;
    uint32_t failsafe_timeout_ms;
    uint16_t frames_ok;
    uint16_t frames_bad_crc;
    uint8_t parser_buf[64];
    uint8_t parser_len;
    uint8_t expected_len;
    bool channels_valid;
} elrs_receiver_t;

/**
 * @brief 初始化解析器状态，并把通道置为中位值。
 */
void elrs_receiver_init(elrs_receiver_t *rx, uint32_t failsafe_timeout_ms);
void elrs_receiver_reset(elrs_receiver_t *rx);

/**
 * @brief 输入从串口读取到的单个字节。
 */
elrs_frame_result_t elrs_receiver_process_byte(elrs_receiver_t *rx,
                                               uint8_t byte,
                                               uint32_t now_ms);

/**
 * @brief 输入一段字节流；如果通道帧被更新则返回 true。
 */
bool elrs_receiver_process(elrs_receiver_t *rx,
                           const uint8_t *data,
                           size_t len,
                           uint32_t now_ms);

bool elrs_receiver_channels_valid(const elrs_receiver_t *rx);
bool elrs_receiver_has_link(const elrs_receiver_t *rx, uint32_t now_ms);
app_ret_t elrs_receiver_get_channel_us(const elrs_receiver_t *rx,
                                       uint8_t channel,
                                       uint16_t *value_us);
app_ret_t elrs_receiver_get_channels_us(const elrs_receiver_t *rx,
                                        uint16_t *channels,
                                        size_t channel_count);
const elrs_link_stats_t *elrs_receiver_get_link_stats(const elrs_receiver_t *rx);

#ifdef __cplusplus
}
#endif

#endif /* ELRS_RECEIVER_H */

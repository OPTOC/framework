/**
 * @file mavlink_receiver.c
 * @brief MAVLink 串口帧解析适配层
 */
#include "mavlink_receiver.h"

#include <string.h>

static void mavlink_receiver_record_message(mavlink_receiver_t *rx,
                                            const mavlink_message_t *msg,
                                            uint32_t now_ms)
{
    /* 本函数只做工程侧状态记录，不参与 MAVLink 协议本身的解析与校验。 */
    rx->message = *msg;
    rx->frames_ok++;
    rx->last_frame_ms = now_ms;
    rx->last_msgid = msg->msgid;
    rx->last_seq = msg->seq;
    rx->last_sysid = msg->sysid;
    rx->last_compid = msg->compid;
    rx->last_payload_len = msg->len;

    /* magic 字段由官方解析器填充，用于区分 MAVLink v1/v2 帧。 */
    if (msg->magic == MAVLINK_STX_MAVLINK1) {
        rx->last_version = 1U;
        rx->frames_v1++;
    } else {
        rx->last_version = 2U;
        rx->frames_v2++;
    }

    if (msg->msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        mavlink_msg_heartbeat_decode(msg, &rx->heartbeat);
        rx->heartbeat_valid = true;
        rx->last_heartbeat_ms = now_ms;
        rx->heartbeats++;
    }
}

void mavlink_receiver_init(mavlink_receiver_t *rx, uint32_t timeout_ms)
{
    if (rx == NULL) {
        return;
    }

    memset(rx, 0, sizeof(*rx));
    rx->failsafe_timeout_ms = (timeout_ms == 0U) ?
                              MAVLINK_DEFAULT_TIMEOUT_MS :
                              timeout_ms;

    /* 官方解析器按 channel 保存内部状态，初始化时一起清掉半帧和错误计数。
     * 当前工程只接入一个 MAVLink 验证串口，因此固定使用 MAVLINK_COMM_0。
     */
    mavlink_reset_channel_status(MAVLINK_COMM_0);
}

void mavlink_receiver_reset(mavlink_receiver_t *rx)
{
    uint32_t timeout_ms;

    if (rx == NULL) {
        return;
    }

    timeout_ms = rx->failsafe_timeout_ms;
    mavlink_receiver_init(rx, timeout_ms);
}

mavlink_frame_result_t mavlink_receiver_process_byte(mavlink_receiver_t *rx,
                                                     uint8_t byte,
                                                     uint32_t now_ms)
{
    mavlink_message_t msg;
    mavlink_status_t status;
    uint16_t old_drop_count;
    uint16_t new_drop_count;
    uint16_t drop_delta;

    if (rx == NULL) {
        return MAVLINK_FRAME_NONE;
    }

    old_drop_count = rx->last_drop_count;

    /* 官方 c_library_v2 负责帧同步、长度检查、CRC_EXTRA 和 v1/v2 差异处理。
     * 返回非 0 表示当前输入字节刚好完成了一帧有效 MAVLink 消息。
     */
    if (mavlink_parse_char(MAVLINK_COMM_0, byte, &msg, &status) != 0U) {
        rx->status = status;
        rx->last_drop_count = status.packet_rx_drop_count;
        mavlink_receiver_record_message(rx, &msg, now_ms);

        if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            return MAVLINK_FRAME_HEARTBEAT;
        }
        return MAVLINK_FRAME_OK;
    }

    rx->status = status;
    new_drop_count = status.packet_rx_drop_count;
    rx->last_drop_count = new_drop_count;

    /* 官方解析器不会暴露“缺失 CRC_EXTRA”这种状态；失败统一按丢帧/坏帧统计。 */
    if (new_drop_count != old_drop_count) {
        drop_delta = (uint16_t)(new_drop_count - old_drop_count);
        rx->frames_bad_crc += drop_delta;
        return MAVLINK_FRAME_BAD_CRC;
    }

    return MAVLINK_FRAME_NONE;
}

bool mavlink_receiver_process(mavlink_receiver_t *rx,
                              const uint8_t *data,
                              size_t len,
                              uint32_t now_ms)
{
    bool updated = false;

    if (rx == NULL || data == NULL) {
        return false;
    }

    for (size_t i = 0; i < len; i++) {
        mavlink_frame_result_t result = mavlink_receiver_process_byte(rx, data[i], now_ms);
        if (result == MAVLINK_FRAME_OK || result == MAVLINK_FRAME_HEARTBEAT) {
            updated = true;
        }
    }

    return updated;
}

bool mavlink_receiver_has_link(const mavlink_receiver_t *rx, uint32_t now_ms)
{
    if (rx == NULL || rx->last_frame_ms == 0U) {
        return false;
    }

    return (now_ms - rx->last_frame_ms) <= rx->failsafe_timeout_ms;
}

const mavlink_heartbeat_t *mavlink_receiver_get_heartbeat(const mavlink_receiver_t *rx)
{
    if (rx == NULL || !rx->heartbeat_valid) {
        return NULL;
    }

    return &rx->heartbeat;
}

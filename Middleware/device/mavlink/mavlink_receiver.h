/**
 * @file mavlink_receiver.h
 * @brief MAVLink 字节流解析后端
 * @details 本模块不直接操作 UART。上层从 SerialManager 选中的串口取字节，
 *          再喂给本适配层；MAVLink 协议解析由官方 c_library_v2 完成。
 */
#ifndef MAVLINK_RECEIVER_H
#define MAVLINK_RECEIVER_H

#include "app.h"
#include "common/mavlink.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAVLINK_DEFAULT_BAUDRATE       460800U
#define MAVLINK_DEFAULT_TIMEOUT_MS     3000U

typedef enum {
    MAVLINK_FRAME_NONE = 0,
    MAVLINK_FRAME_OK,
    MAVLINK_FRAME_HEARTBEAT,
    /* 官方解析器已内置 common dialect 的 CRC_EXTRA，本状态仅保留给上层兼容统计。 */
    MAVLINK_FRAME_UNSUPPORTED_CRC,
    MAVLINK_FRAME_BAD_CRC,
} mavlink_frame_result_t;

typedef struct {
    uint32_t last_frame_ms;              /* 最近一次成功解析到完整 MAVLink 帧的时间 */
    uint32_t last_heartbeat_ms;          /* 最近一次收到 HEARTBEAT 的时间 */
    uint32_t failsafe_timeout_ms;        /* 链路在线判定超时时间 */
    uint32_t frames_ok;                  /* 官方解析器确认 CRC 正确的帧数 */
    uint32_t frames_bad_crc;             /* 官方解析器统计到的丢帧/坏帧数量 */
    uint32_t frames_unsupported_crc;     /* 兼容旧接口保留；官方 common dialect 不需要手动 CRC_EXTRA 表 */
    uint32_t frames_v1;                  /* MAVLink v1 帧计数 */
    uint32_t frames_v2;                  /* MAVLink v2 帧计数 */
    uint32_t heartbeats;                 /* HEARTBEAT 消息计数 */
    uint32_t last_msgid;                 /* 最近一次成功解析的消息 ID */
    uint8_t last_version;                /* 最近一次成功解析的协议版本：1 或 2 */
    uint8_t last_seq;                    /* 最近一次成功解析的 MAVLink 序号 */
    uint8_t last_sysid;                  /* 最近一次成功解析的系统 ID */
    uint8_t last_compid;                 /* 最近一次成功解析的组件 ID */
    uint8_t last_payload_len;            /* 最近一次成功解析的 payload 长度 */
    mavlink_heartbeat_t heartbeat;       /* 官方结构体解码后的 HEARTBEAT 内容 */
    mavlink_message_t message;           /* 最近一次成功解析的官方原始消息结构 */
    mavlink_status_t status;             /* 官方解析器返回的通道状态快照 */
    uint16_t last_drop_count;            /* 上一次记录的官方丢帧计数，用于计算增量 */
    bool heartbeat_valid;                /* heartbeat 字段是否已经收到过有效数据 */
} mavlink_receiver_t;

void mavlink_receiver_init(mavlink_receiver_t *rx, uint32_t timeout_ms);
void mavlink_receiver_reset(mavlink_receiver_t *rx);

/**
 * @brief 输入一个串口字节并推进官方 MAVLink 帧状态机。
 */
mavlink_frame_result_t mavlink_receiver_process_byte(mavlink_receiver_t *rx,
                                                     uint8_t byte,
                                                     uint32_t now_ms);

bool mavlink_receiver_process(mavlink_receiver_t *rx,
                              const uint8_t *data,
                              size_t len,
                              uint32_t now_ms);
bool mavlink_receiver_has_link(const mavlink_receiver_t *rx, uint32_t now_ms);
const mavlink_heartbeat_t *mavlink_receiver_get_heartbeat(const mavlink_receiver_t *rx);

#ifdef __cplusplus
}
#endif

#endif /* MAVLINK_RECEIVER_H */

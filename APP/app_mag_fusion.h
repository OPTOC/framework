/**
 * @file app_mag_fusion.h
 * @brief 磁力计给姿态融合使用的跨线程快照接口
 * @details
 *  - defaultTask 负责读取 I2C 磁力计、应用校准参数并旋转到机体系；
 *  - imuThread 只读取这里发布的快照，不直接访问 I2C，避免高优先级线程被总线阻塞；
 *  - 快照内部使用 seqlock，保证三轴磁场、时间戳和有效标志来自同一次发布。
 */
#ifndef APP_MAG_FUSION_H
#define APP_MAG_FUSION_H

#include "math/vector3.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    vector3f_t body_ut;       /* 已校准并旋转到机体系的磁场，单位 uT */
    uint32_t timestamp_ms;    /* 该帧磁力计数据读取完成时刻 */
    uint32_t publish_count;   /* 成功发布次数，便于日志判断是否有新磁场进入融合链路 */
    bool valid;               /* true=快照有效；false=磁力计未就绪或校准期间主动失效 */
} app_mag_fusion_sample_t;

void app_mag_fusion_init(void);
void app_mag_fusion_publish(const vector3f_t *body_ut, uint32_t timestamp_ms);
void app_mag_fusion_invalidate(uint32_t timestamp_ms);

/**
 * @brief 非阻塞读取磁力计融合快照
 * @return true 表示拿到稳定且有效的快照；false 表示未发布、已失效或正好写入中。
 * @note  imuThread 看到 false 应直接退回 6 轴 Mahony，不能等待 defaultTask。
 */
bool app_mag_fusion_get_snapshot(app_mag_fusion_sample_t *out);

#ifdef __cplusplus
}
#endif

#endif /* APP_MAG_FUSION_H */

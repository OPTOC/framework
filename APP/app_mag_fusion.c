/**
 * @file app_mag_fusion.c
 * @brief 磁力计姿态融合快照实现
 */
#include "app_mag_fusion.h"

#include <string.h>

#if defined(__GNUC__)
#define APP_MAG_FUSION_BARRIER()  __asm volatile ("" ::: "memory")
#else
#define APP_MAG_FUSION_BARRIER()  do { } while (0)
#endif

/*
 * 单写多读 seqlock：
 * - writer：defaultTask 中的磁力计监控/校准流程；
 * - reader：imuThread 中的 250Hz 姿态融合流程；
 * - seq 为奇数表示写入中，偶数表示快照稳定。
 *
 * 磁力计是低速外设，不能放到 imuThread 内直接 I2C 读取。这里用快照把
 * “外设访问线程”和“姿态融合线程”隔离开，同时保证三轴和时间戳一致。
 *
 * 注意优先级方向：writer(defaultTask) 低于 reader(imuThread)，reader 不能自旋等待
 * writer 完成，否则可能抢占低优先级 writer 后形成忙等。读取失败时直接返回 false，
 * 由 imuThread 本拍退回 6 轴 Mahony。
 */
static struct {
    volatile uint32_t seq;
    vector3f_t body_ut;
    uint32_t timestamp_ms;
    uint32_t publish_count;
    bool valid;
} s_mag_fusion;

static void app_mag_fusion_write_begin(void)
{
    s_mag_fusion.seq++;
    APP_MAG_FUSION_BARRIER();
}

static void app_mag_fusion_write_end(void)
{
    APP_MAG_FUSION_BARRIER();
    s_mag_fusion.seq++;
}

void app_mag_fusion_init(void)
{
    app_mag_fusion_write_begin();
    memset(&s_mag_fusion.body_ut, 0, sizeof(s_mag_fusion.body_ut));
    s_mag_fusion.timestamp_ms = 0U;
    s_mag_fusion.publish_count = 0U;
    s_mag_fusion.valid = false;
    app_mag_fusion_write_end();
}

void app_mag_fusion_publish(const vector3f_t *body_ut, uint32_t timestamp_ms)
{
    if (body_ut == NULL) {
        app_mag_fusion_invalidate(timestamp_ms);
        return;
    }

    app_mag_fusion_write_begin();
    s_mag_fusion.body_ut = *body_ut;
    s_mag_fusion.timestamp_ms = timestamp_ms;
    s_mag_fusion.publish_count++;
    s_mag_fusion.valid = true;
    app_mag_fusion_write_end();
}

void app_mag_fusion_invalidate(uint32_t timestamp_ms)
{
    /*
     * 校准开始、磁力计未初始化等场景会调用失效接口。
     * 不清 publish_count，便于日志区分“从未发布”和“曾经发布但当前不可用”。
     */
    app_mag_fusion_write_begin();
    s_mag_fusion.timestamp_ms = timestamp_ms;
    s_mag_fusion.valid = false;
    app_mag_fusion_write_end();
}

bool app_mag_fusion_get_snapshot(app_mag_fusion_sample_t *out)
{
    uint32_t seq_begin;
    uint32_t seq_end;
    app_mag_fusion_sample_t snap;

    if (out == NULL) {
        return false;
    }

    memset(&snap, 0, sizeof(snap));

    seq_begin = s_mag_fusion.seq;
    APP_MAG_FUSION_BARRIER();
    if ((seq_begin & 1U) != 0U) {
        *out = snap;
        return false;
    }

    snap.body_ut = s_mag_fusion.body_ut;
    snap.timestamp_ms = s_mag_fusion.timestamp_ms;
    snap.publish_count = s_mag_fusion.publish_count;
    snap.valid = s_mag_fusion.valid;

    APP_MAG_FUSION_BARRIER();
    seq_end = s_mag_fusion.seq;
    if (seq_begin != seq_end || ((seq_end & 1U) != 0U)) {
        memset(&snap, 0, sizeof(snap));
        *out = snap;
        return false;
    }

    *out = snap;
    return snap.valid;
}

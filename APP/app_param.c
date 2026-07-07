/**
 * @file app_param.c
 * @brief APP - 集中注册并加载所有持久化参数 group
 */
#include "app_param.h"
#include "app_imu_param.h"
#include "app_mag_param.h"
#include "app_pid_param.h"
#include "mw.h"
#include "debug.h"

#define TAG "PARAM"

void app_param_init_and_load(void)
{
    /* ── 在这里登记每一个 group ─────────────────────────────── */
    app_imu_param_register();   /* IMU 校准 18 个 float */
    app_mag_param_register();   /* 磁力计校准 hard-iron + scale */
    app_pid_param_register();   /* PID 增益 9 个 float（示例） */
    /* 新增 group：在这里加一行 app_xxx_param_register(); 即可 */
    /* ────────────────────────────────────────────────────── */

    /* 从 Flash 加载到 RAM；失败时已自动加载默认值 */
    int r = mw_param_load_all();
    if (r == MW_PARAM_OK) {
        MW_LOG_I(TAG, "all groups loaded from flash (slot=%d, seq=%lu)",
                 mw_param_get_active_slot(),
                 (unsigned long)mw_param_get_seq());
    } else {
        /* 首次烧录 / Flash 损坏 → 默认值；可在调试时手动 save 一次写入 */
        MW_LOG_W(TAG, "load failed (rc=%d), defaults applied", r);
    }
}

int app_param_save(void)
{
    int r = mw_param_save_all();
    if (r != MW_PARAM_OK) {
        MW_LOG_E(TAG, "save fail (rc=%d)", r);
    }
    return r;
}

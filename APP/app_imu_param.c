/**
 * @file app_imu_param.c
 * @brief APP - IMU 校准参数（陀螺 + 加速度计）实现
 * @details 见 app_imu_param.h 顶部说明。
 */
#include "app_imu_param.h"
#include "accel_calibrator.h"
#include "mw.h"
#include "debug.h"
#include <string.h>

#define TAG "IMU.PARAM"

/* ============================================================
 * RAM 存储（持久化目标）
 * ============================================================ */

static app_imu_calib_t s_calib;

/* ============================================================
 * 默认值回调
 *   Flash 中无该 group / version 不匹配 / CRC 错时被调用。
 *   offset=0, scale=1.0, cross=0 时校准公式退化为"原始数据直通"。
 * ============================================================ */

static void imu_calib_load_default(void *data)
{
    app_imu_calib_t *c = (app_imu_calib_t *)data;
    memset(c, 0, sizeof(*c));
    c->gyro_scale[0]  = 1.0f;
    c->gyro_scale[1]  = 1.0f;
    c->gyro_scale[2]  = 1.0f;
    c->accel_scale[0] = 1.0f;
    c->accel_scale[1] = 1.0f;
    c->accel_scale[2] = 1.0f;
    /* offset/cross 全 0；不需要显式置 0（memset 已处理） */
}

/* ============================================================
 * Group 描述符（必须为 const、静态生命周期）
 *   实际数据指针 (data) 指向上面 s_calib —— RAM 中由参数管理器更新。
 * ============================================================ */

static const mw_param_group_t s_calib_group = {
    .group_id        = MW_PARAM_GROUP_IMU,
    .version         = APP_IMU_CALIB_VERSION,
    .data            = &s_calib,
    .data_size       = sizeof(s_calib),
    .on_load_default = imu_calib_load_default,
    .name            = "IMU_CALIB",
};

/* ============================================================
 * 公共 API
 * ============================================================ */

int app_imu_param_register(void)
{
    int r = mw_param_register(&s_calib_group);
    if (r != MW_PARAM_OK) {
        MW_LOG_E(TAG, "register fail (%d)", r);
    }
    /* 防御：失败时也确保 RAM 内为合理默认值（业务即使不 load_all 也可用） */
    imu_calib_load_default(&s_calib);
    return r;
}

const app_imu_calib_t *app_imu_param_get(void)
{
    return &s_calib;
}

app_imu_calib_t *app_imu_param_get_mut(void)
{
    return &s_calib;
}

void app_imu_param_reset(void)
{
    imu_calib_load_default(&s_calib);
    MW_LOG_I(TAG, "calibration -> defaults");
}

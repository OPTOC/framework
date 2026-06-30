/**
 * @file app_imu_cal.c
 * @brief APP层IMU校准管理实现
 */
#include "app_imu_cal.h"
#include "app_imu_param.h"
#include "mw.h"
#include "debug.h"
#include <string.h>
#include <stdio.h>

#define TAG "IMU_CAL"

/* ============================================================
 * 状态切换辅助
 * ============================================================ */

static void set_state(app_imu_cal_t *cal, imu_cal_state_t new_state, uint32_t now_ms)
{
    if (cal->state == new_state) {
        return;
    }

    MW_LOG_I(TAG, "state: %u -> %u", (unsigned)cal->state, (unsigned)new_state);
    cal->state = new_state;
    cal->state_start_ms = now_ms;
}

/* ============================================================
 * 保存校准结果
 * ============================================================ */

static bool save_calibration(app_imu_cal_t *cal)
{
    app_imu_calib_t *calib = app_imu_param_get_mut();
    if (calib == NULL) {
        MW_LOG_E(TAG, "cannot get param");
        return false;
    }

    /* 更新陀螺仪参数 */
    calib->gyro_offset[0] = cal->gyro_offset.x;
    calib->gyro_offset[1] = cal->gyro_offset.y;
    calib->gyro_offset[2] = cal->gyro_offset.z;

    /* 更新加速度计参数 */
    calib->accel_offset[0] = cal->accel_offset.x;
    calib->accel_offset[1] = cal->accel_offset.y;
    calib->accel_offset[2] = cal->accel_offset.z;
    calib->accel_scale[0] = cal->accel_scale.x;
    calib->accel_scale[1] = cal->accel_scale.y;
    calib->accel_scale[2] = cal->accel_scale.z;
    calib->accel_cross[0] = cal->accel_cross.x;
    calib->accel_cross[1] = cal->accel_cross.y;
    calib->accel_cross[2] = cal->accel_cross.z;

    MW_LOG_I(TAG, "saving to flash...");
    mw_param_ret_t ret = mw_param_save_all();

    if (ret == MW_PARAM_OK) {
        MW_LOG_I(TAG, "save OK");
        return true;
    } else {
        MW_LOG_E(TAG, "save failed: %d", (int)ret);
        return false;
    }
}

/* ============================================================
 * 公共API实现
 * ============================================================ */

void app_imu_cal_init(app_imu_cal_t *cal, imu_dev_t *imu_dev)
{
    if (cal == NULL) {
        return;
    }

    memset(cal, 0, sizeof(*cal));
    cal->state = IMU_CAL_STATE_IDLE;
    cal->imu_dev = imu_dev;

    gyro_cal_init(&cal->gyro_cal);
    accel_cal_init(&cal->accel_cal);

    /* 从Flash加载参数 */
    const app_imu_calib_t *saved = app_imu_param_get();
    if (saved != NULL) {
        cal->gyro_offset.x = saved->gyro_offset[0];
        cal->gyro_offset.y = saved->gyro_offset[1];
        cal->gyro_offset.z = saved->gyro_offset[2];
        cal->accel_offset.x = saved->accel_offset[0];
        cal->accel_offset.y = saved->accel_offset[1];
        cal->accel_offset.z = saved->accel_offset[2];
        cal->accel_scale.x = saved->accel_scale[0];
        cal->accel_scale.y = saved->accel_scale[1];
        cal->accel_scale.z = saved->accel_scale[2];
        cal->accel_cross.x = saved->accel_cross[0];
        cal->accel_cross.y = saved->accel_cross[1];
        cal->accel_cross.z = saved->accel_cross[2];
    }
}

void app_imu_cal_update(app_imu_cal_t *cal,
                        const vector3f_t *gyro_raw,
                        const vector3f_t *accel_raw,
                        uint32_t now_ms,
                        float dt)
{
    if (cal == NULL || gyro_raw == NULL || accel_raw == NULL) {
        return;
    }

    /* 检查长按触发 */
    if (cal->state == IMU_CAL_STATE_IDLE) {
        if (cal->button_pressed &&
            now_ms - cal->button_press_start_ms >= IMU_CAL_LONG_PRESS_MS) {
            app_imu_cal_start(cal, now_ms);
            cal->button_pressed = false;  /* 消费这次长按 */
        }
        return;
    }

    /* 处理各个状态 */
    switch (cal->state) {
    case IMU_CAL_STATE_IDLE:
        break;

    case IMU_CAL_STATE_WAIT_TRIGGER:
        /* 这里可以有个确认提示，暂直接进入陀螺仪校准 */
        set_state(cal, IMU_CAL_STATE_GYRO, now_ms);
        gyro_cal_start(&cal->gyro_cal);
        break;

    case IMU_CAL_STATE_GYRO: {
        gyro_cal_new_sample(&cal->gyro_cal, gyro_raw, accel_raw);
        gyro_cal_status_t g_status = gyro_cal_get_status(&cal->gyro_cal);

        if (g_status == GYRO_CAL_SUCCESS) {
            if (gyro_cal_get_offset(&cal->gyro_cal, &cal->gyro_offset)) {
                MW_LOG_I(TAG, "gyro cal OK: (%.4f,%.4f,%.4f)",
                         cal->gyro_offset.x, cal->gyro_offset.y, cal->gyro_offset.z);

                /* 进入加速度计校准 */
                accel_cal_start(&cal->accel_cal,
                                ACCEL_CAL_AXIS_ALIGNED_ELLIPSOID,
                                IMU_CAL_ACCEL_SAMPLES,
                                IMU_CAL_ACCEL_TIME);
                cal->current_face = 0;
                set_state(cal, IMU_CAL_STATE_ACCEL_WAIT_ORIENT, now_ms);
            }
        } else if (g_status == GYRO_CAL_FAILED) {
            set_state(cal, IMU_CAL_STATE_FAILED, now_ms);
        }
        break;
    }

    case IMU_CAL_STATE_ACCEL_WAIT_ORIENT:
        /* 等待用户点击按键确认位置 */
        if (cal->button_clicked) {
            cal->button_clicked = false;
            accel_cal_collect_sample(&cal->accel_cal);
            set_state(cal, IMU_CAL_STATE_ACCEL_SAMPLING, now_ms);
        }
        break;

    case IMU_CAL_STATE_ACCEL_SAMPLING: {
        /* 输入样本 */
        accel_cal_new_sample(&cal->accel_cal, accel_raw, dt, now_ms);

        accel_cal_status_t a_status = accel_cal_get_status(&cal->accel_cal);

        if (a_status == ACCEL_CAL_WAITING_FOR_ORIENTATION) {
            /* 进入下一个面 */
            cal->current_face = accel_cal_get_samples_collected(&cal->accel_cal);
            set_state(cal, IMU_CAL_STATE_ACCEL_WAIT_ORIENT, now_ms);
        } else if (a_status == ACCEL_CAL_SUCCESS) {
            /* 获取结果 */
            accel_cal_get_param(&cal->accel_cal,
                                &cal->accel_offset,
                                &cal->accel_scale,
                                &cal->accel_cross);
            MW_LOG_I(TAG, "accel cal OK:");
            MW_LOG_I(TAG, "  offset=(%.4f,%.4f,%.4f)",
                     cal->accel_offset.x, cal->accel_offset.y, cal->accel_offset.z);
            MW_LOG_I(TAG, "  scale=(%.4f,%.4f,%.4f)",
                     cal->accel_scale.x, cal->accel_scale.y, cal->accel_scale.z);

            /* 保存 */
            set_state(cal, IMU_CAL_STATE_SAVING, now_ms);
            if (save_calibration(cal)) {
                set_state(cal, IMU_CAL_STATE_SUCCESS, now_ms);
            } else {
                set_state(cal, IMU_CAL_STATE_FAILED, now_ms);
            }
        } else if (a_status == ACCEL_CAL_FAILED) {
            set_state(cal, IMU_CAL_STATE_FAILED, now_ms);
        }
        break;
    }

    case IMU_CAL_STATE_SAVING:
        /* 上面已经处理了保存 */
        break;

    case IMU_CAL_STATE_SUCCESS:
    case IMU_CAL_STATE_FAILED:
        /* 超时后自动返回IDLE */
        if (now_ms - cal->state_start_ms > 5000) {
            gyro_cal_clear(&cal->gyro_cal);
            accel_cal_clear(&cal->accel_cal);
            set_state(cal, IMU_CAL_STATE_IDLE, now_ms);
        }
        break;
    }
}

void app_imu_cal_on_button_down(app_imu_cal_t *cal, uint32_t now_ms)
{
    if (cal == NULL) {
        return;
    }

    if (!cal->button_pressed) {
        cal->button_pressed = true;
        cal->button_press_start_ms = now_ms;
    }
}

void app_imu_cal_on_button_up(app_imu_cal_t *cal, uint32_t now_ms)
{
    if (cal == NULL) {
        return;
    }

    if (cal->button_pressed) {
        uint32_t duration = now_ms - cal->button_press_start_ms;
        if (duration < IMU_CAL_LONG_PRESS_MS) {
            /* 短按点击 */
            cal->button_clicked = true;
        }
        cal->button_pressed = false;
    }
}

imu_cal_state_t app_imu_cal_get_state(const app_imu_cal_t *cal)
{
    if (cal == NULL) {
        return IMU_CAL_STATE_IDLE;
    }
    return cal->state;
}

const char *app_imu_cal_get_message(const app_imu_cal_t *cal)
{
    if (cal == NULL) {
        return "";
    }

    switch (cal->state) {
    case IMU_CAL_STATE_IDLE:
        return "Hold button to calibrate";
    case IMU_CAL_STATE_WAIT_TRIGGER:
        return "Starting...";
    case IMU_CAL_STATE_GYRO:
        return "Keep still (gyro cal)...";
    case IMU_CAL_STATE_ACCEL_WAIT_ORIENT:
        return accel_cal_position_name(accel_cal_get_current_position(&cal->accel_cal));
    case IMU_CAL_STATE_ACCEL_SAMPLING:
        return "Sampling...";
    case IMU_CAL_STATE_SAVING:
        return "Saving...";
    case IMU_CAL_STATE_SUCCESS:
        return "Success!";
    case IMU_CAL_STATE_FAILED:
        return "Failed :(";
    default:
        return "";
    }
}

float app_imu_cal_get_progress(const app_imu_cal_t *cal)
{
    if (cal == NULL) {
        return 0.0f;
    }

    switch (cal->state) {
    case IMU_CAL_STATE_IDLE:
        return 0.0f;
    case IMU_CAL_STATE_WAIT_TRIGGER:
        return 0.01f;
    case IMU_CAL_STATE_GYRO:
        return gyro_cal_get_progress(&cal->gyro_cal) * 0.3f;
    case IMU_CAL_STATE_ACCEL_WAIT_ORIENT:
    case IMU_CAL_STATE_ACCEL_SAMPLING:
        return 0.3f + (float)accel_cal_get_samples_collected(&cal->accel_cal) /
               (float)IMU_CAL_ACCEL_SAMPLES * 0.6f;
    case IMU_CAL_STATE_SAVING:
        return 0.95f;
    case IMU_CAL_STATE_SUCCESS:
    case IMU_CAL_STATE_FAILED:
        return 1.0f;
    default:
        return 0.0f;
    }
}

void app_imu_cal_start(app_imu_cal_t *cal, uint32_t now_ms)
{
    if (cal == NULL) {
        return;
    }

    if (cal->state != IMU_CAL_STATE_IDLE) {
        return;
    }

    MW_LOG_I(TAG, "calibration started!");

    /* 重置校准器 */
    gyro_cal_clear(&cal->gyro_cal);
    accel_cal_clear(&cal->accel_cal);

    set_state(cal, IMU_CAL_STATE_WAIT_TRIGGER, now_ms);
}

void app_imu_cal_cancel(app_imu_cal_t *cal)
{
    if (cal == NULL) {
        return;
    }

    gyro_cal_clear(&cal->gyro_cal);
    accel_cal_clear(&cal->accel_cal);
    set_state(cal, IMU_CAL_STATE_IDLE, mw_time_get_ms());
}

void app_imu_apply_calibration(const app_imu_calib_t *calib,
                               const imu_data_t *raw,
                               vector3f_t *gyro_cal,
                               vector3f_t *accel_cal)
{
    if (calib == NULL || raw == NULL) {
        return;
    }

    /* 获取量程 */
    uint16_t gyro_fs_dps = 2000;  /* 默认 */
    uint16_t accel_fs_g = 16;    /* 默认 */

    /* 转换为物理单位 */
    float gx = imu_gyro_raw_to_dps(raw->gyro_x, gyro_fs_dps);
    float gy = imu_gyro_raw_to_dps(raw->gyro_y, gyro_fs_dps);
    float gz = imu_gyro_raw_to_dps(raw->gyro_z, gyro_fs_dps);
    float ax = imu_accel_raw_to_g(raw->accel_x, accel_fs_g);
    float ay = imu_accel_raw_to_g(raw->accel_y, accel_fs_g);
    float az = imu_accel_raw_to_g(raw->accel_z, accel_fs_g);

    /* 陀螺仪校准：减去零偏 */
    if (gyro_cal != NULL) {
        gyro_cal->x = gx - calib->gyro_offset[0];
        gyro_cal->y = gy - calib->gyro_offset[1];
        gyro_cal->z = gz - calib->gyro_offset[2];
    }

    /* 加速度计校准：offset + scale + cross
     * corrected = M * (raw + offset_raw)
     * 其中 offset_raw = -offset_cal
     */
    if (accel_cal != NULL) {
        /* 先应用offset */
        float ax1 = ax + calib->accel_offset[0];
        float ay1 = ay + calib->accel_offset[1];
        float az1 = az + calib->accel_offset[2];

        /* 再应用scale和cross矩阵
         * [ sx  cx  cy ] [ax1]
         * [ cx  sy  cz ] [ay1]
         * [ cy  cz  sz ] [az1]
         */
        float sx = calib->accel_scale[0];
        float sy = calib->accel_scale[1];
        float sz = calib->accel_scale[2];
        float cx = calib->accel_cross[0];
        float cy = calib->accel_cross[1];
        float cz = calib->accel_cross[2];

        accel_cal->x = sx * ax1 + cx * ay1 + cy * az1;
        accel_cal->y = cx * ax1 + sy * ay1 + cz * az1;
        accel_cal->z = cy * ax1 + cz * ay1 + sz * az1;
    }
}

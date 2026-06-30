/**
 * @file gyro_calibrator.c
 * @brief IMU陀螺仪校准器实现
 * @details
 *  - 静置时收集样本，计算零偏
 *  - 使用多批次平均加收敛检测
 *
 * @see reference/ardupilot/libraries/AP_InertialSensor/AP_InertialSensor.cpp
 */
#include "gyro_calibrator.h"
#include "debug.h"
#include <string.h>
#include <math.h>

#define TAG "GYRO_CAL"

/* ============================================================
 * 内部辅助函数
 * ============================================================ */

static inline float vector_length_sq(const vector3f_t *v)
{
    return v->x * v->x + v->y * v->y + v->z * v->z;
}

/* ============================================================
 * 公共API实现
 * ============================================================ */

void gyro_cal_init(gyro_calibrator_t *cal)
{
    if (cal == NULL) {
        return;
    }
    memset(cal, 0, sizeof(*cal));
    cal->status = GYRO_CAL_NOT_STARTED;
    cal->best_diff = -1.0f;
}

void gyro_cal_clear(gyro_calibrator_t *cal)
{
    if (cal == NULL) {
        return;
    }
    gyro_cal_init(cal);
}

bool gyro_cal_start(gyro_calibrator_t *cal)
{
    if (cal == NULL) {
        return false;
    }

    if (cal->status == GYRO_CAL_COLLECTING) {
        return false;
    }

    /* 重置状态 */
    cal->sum.x = 0.0f;
    cal->sum.y = 0.0f;
    cal->sum.z = 0.0f;
    cal->count = 0;
    cal->batch = 0;
    cal->converged = false;
    cal->best_diff = -1.0f;
    cal->best_avg.x = 0.0f;
    cal->best_avg.y = 0.0f;
    cal->best_avg.z = 0.0f;
    cal->last_accel.x = 0.0f;
    cal->last_accel.y = 0.0f;
    cal->last_accel.z = 0.0f;

    cal->status = GYRO_CAL_WAITING_STILL;
    MW_LOG_I(TAG, "start calibration... (keep still!)");
    return true;
}

void gyro_cal_new_sample(gyro_calibrator_t *cal,
                         const vector3f_t *gyro,
                         const vector3f_t *accel)
{
    if (cal == NULL || gyro == NULL || accel == NULL) {
        return;
    }

    switch (cal->status) {
    case GYRO_CAL_NOT_STARTED:
    case GYRO_CAL_SUCCESS:
    case GYRO_CAL_FAILED:
        return;

    case GYRO_CAL_WAITING_STILL:
        /* 检查是否静止（通过加速度变化） */
        if (cal->count == 0) {
            cal->last_accel = *accel;
            cal->count = 1;
            return;
        }

        vector3f_t delta_a;
        delta_a.x = accel->x - cal->last_accel.x;
        delta_a.y = accel->y - cal->last_accel.y;
        delta_a.z = accel->z - cal->last_accel.z;

        float delta_a_len_sq = vector_length_sq(&delta_a);

        if (delta_a_len_sq > GYRO_CAL_MAX_DELTA_G * GYRO_CAL_MAX_DELTA_G) {
            /* 正在移动，重置 */
            cal->count = 0;
            MW_LOG_D(TAG, "waiting still... (moving detected)");
            return;
        }

        /* 静止了，开始收集 */
        cal->status = GYRO_CAL_COLLECTING;
        cal->count = 0;
        cal->sum.x = 0.0f;
        cal->sum.y = 0.0f;
        cal->sum.z = 0.0f;
        MW_LOG_I(TAG, "still detected, collecting samples...");
        /* fallthrough */

    case GYRO_CAL_COLLECTING: {
        /* 再次检查运动 */
        vector3f_t delta_a2;
        delta_a2.x = accel->x - cal->last_accel.x;
        delta_a2.y = accel->y - cal->last_accel.y;
        delta_a2.z = accel->z - cal->last_accel.z;

        cal->last_accel = *accel;

        float delta_a2_len_sq = vector_length_sq(&delta_a2);

        if (delta_a2_len_sq > GYRO_CAL_MAX_DELTA_G * GYRO_CAL_MAX_DELTA_G) {
            /* 动了，放弃这批 */
            cal->count = 0;
            cal->sum.x = 0.0f;
            cal->sum.y = 0.0f;
            cal->sum.z = 0.0f;
            MW_LOG_W(TAG, "movement detected, restarting batch");
            return;
        }

        /* 累加样本 */
        cal->sum.x += gyro->x;
        cal->sum.y += gyro->y;
        cal->sum.z += gyro->z;
        cal->count++;

        /* 检查批次是否完成 */
        if (cal->count >= GYRO_CAL_SAMPLES) {
            vector3f_t avg;
            avg.x = cal->sum.x / (float)cal->count;
            avg.y = cal->sum.y / (float)cal->count;
            avg.z = cal->sum.z / (float)cal->count;

            MW_LOG_D(TAG, "batch %u: (%.3f, %.3f, %.3f) dps",
                     (unsigned)cal->batch, avg.x, avg.y, avg.z);

            if (cal->batch == 0) {
                /* 第一批次 */
                cal->best_avg = avg;
                cal->best_diff = 1.0e10f;
            } else {
                /* 计算与上次平均的差异 */
                vector3f_t diff;
                diff.x = avg.x - cal->best_avg.x;
                diff.y = avg.y - cal->best_avg.y;
                diff.z = avg.z - cal->best_avg.z;

                float diff_len = sqrtf(vector_length_sq(&diff));

                MW_LOG_D(TAG, "diff=%.4f dps", diff_len);

                if (diff_len < cal->best_diff) {
                    cal->best_diff = diff_len;
                    /* 指数平滑 */
                    cal->best_avg.x = avg.x * 0.5f + cal->best_avg.x * 0.5f;
                    cal->best_avg.y = avg.y * 0.5f + cal->best_avg.y * 0.5f;
                    cal->best_avg.z = avg.z * 0.5f + cal->best_avg.z * 0.5f;
                }

                if (diff_len < GYRO_CAL_TOLERANCE_DPS) {
                    /* 收敛！ */
                    cal->offset = cal->best_avg;
                    cal->status = GYRO_CAL_SUCCESS;
                    cal->converged = true;
                    MW_LOG_I(TAG, "CONVERGED! offset=(%.4f, %.4f, %.4f) dps",
                             cal->offset.x, cal->offset.y, cal->offset.z);
                    return;
                }
            }

            cal->batch++;
            cal->count = 0;
            cal->sum.x = 0.0f;
            cal->sum.y = 0.0f;
            cal->sum.z = 0.0f;

            if (cal->batch >= GYRO_CAL_MAX_BATCHES) {
                /* 超时，用最好的结果 */
                cal->offset = cal->best_avg;
                cal->status = GYRO_CAL_SUCCESS;
                MW_LOG_W(TAG, "timeout, using best result: (%.4f, %.4f, %.4f) dps",
                         cal->offset.x, cal->offset.y, cal->offset.z);
            }
        }
        break;
    }
    }
}

gyro_cal_status_t gyro_cal_get_status(const gyro_calibrator_t *cal)
{
    if (cal == NULL) {
        return GYRO_CAL_NOT_STARTED;
    }
    return cal->status;
}

float gyro_cal_get_progress(const gyro_calibrator_t *cal)
{
    if (cal == NULL) {
        return 0.0f;
    }

    switch (cal->status) {
    case GYRO_CAL_NOT_STARTED:
        return 0.0f;
    case GYRO_CAL_WAITING_STILL:
        return 0.05f;
    case GYRO_CAL_COLLECTING:
        return (float)cal->batch / (float)GYRO_CAL_MAX_BATCHES * 0.9f + 0.05f;
    case GYRO_CAL_SUCCESS:
        return 1.0f;
    case GYRO_CAL_FAILED:
        return 1.0f;
    default:
        return 0.0f;
    }
}

bool gyro_cal_get_offset(const gyro_calibrator_t *cal, vector3f_t *offset)
{
    if (cal == NULL || offset == NULL) {
        return false;
    }

    if (cal->status != GYRO_CAL_SUCCESS) {
        return false;
    }

    *offset = cal->offset;
    return true;
}

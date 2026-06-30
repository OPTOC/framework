/**
 * @file gyro_calibrator.h
 * @brief IMU陀螺仪校准器（参考ArduPilot）
 * @details
 *  - 静置时收集样本，计算零偏
 *  - 简单平均，带收敛检测
 *  - 位置：middleware/utils/
 *
 * @see reference/ardupilot/libraries/AP_InertialSensor/AP_InertialSensor.cpp
 */
#ifndef MW_GYRO_CALIBRATOR_H
#define MW_GYRO_CALIBRATOR_H

#include "math/vector3.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 配置常量
 * ============================================================ */

#define GYRO_CAL_SAMPLES            50       /* 每批次样本数 */
#define GYRO_CAL_MAX_BATCHES        30       /* 最大批次数 */
#define GYRO_CAL_TOLERANCE_DPS      0.5f     /* 收敛容忍度（度/秒）*/
#define GYRO_CAL_MAX_DELTA_G        0.2f     /* 加速度变化容忍度（检测是否静止）*/

/* ============================================================
 * 校准状态
 * ============================================================ */

typedef enum {
    GYRO_CAL_NOT_STARTED = 0,
    GYRO_CAL_WAITING_STILL,
    GYRO_CAL_COLLECTING,
    GYRO_CAL_SUCCESS,
    GYRO_CAL_FAILED
} gyro_cal_status_t;

/* ============================================================
 * 校准器结构
 * ============================================================ */

typedef struct {
    /* 状态 */
    gyro_cal_status_t status;

    /* 收集的样本 */
    vector3f_t sum;
    uint32_t count;
    uint8_t batch;

    /* 上次加速度（检测静止）*/
    vector3f_t last_accel;

    /* 收敛检测 */
    vector3f_t best_avg;
    float best_diff;
    bool converged;

    /* 结果 */
    vector3f_t offset;  /* 零偏（度/秒）*/
} gyro_calibrator_t;

/* ============================================================
 * 公共API
 * ============================================================ */

/**
 * @brief 初始化校准器
 * @param cal 校准器实例指针
 */
void gyro_cal_init(gyro_calibrator_t *cal);

/**
 * @brief 清除状态
 * @param cal 校准器实例指针
 */
void gyro_cal_clear(gyro_calibrator_t *cal);

/**
 * @brief 开始校准
 * @param cal 校准器实例指针
 * @return 成功返回true
 */
bool gyro_cal_start(gyro_calibrator_t *cal);

/**
 * @brief 输入新样本
 * @param cal 校准器实例指针
 * @param gyro 陀螺仪数据（度/秒）
 * @param accel 加速度数据（g）
 */
void gyro_cal_new_sample(gyro_calibrator_t *cal,
                         const vector3f_t *gyro,
                         const vector3f_t *accel);

/**
 * @brief 获取当前状态
 * @param cal 校准器实例指针
 */
gyro_cal_status_t gyro_cal_get_status(const gyro_calibrator_t *cal);

/**
 * @brief 获取进度（0-1）
 * @param cal 校准器实例指针
 */
float gyro_cal_get_progress(const gyro_calibrator_t *cal);

/**
 * @brief 获取校准结果
 * @param cal 校准器实例指针
 * @param offset 输出零偏（度/秒）
 * @return 成功返回true
 */
bool gyro_cal_get_offset(const gyro_calibrator_t *cal, vector3f_t *offset);

#ifdef __cplusplus
}
#endif

#endif /* MW_GYRO_CALIBRATOR_H */

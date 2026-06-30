/**
 * @file accel_calibrator.h
 * @brief IMU加速度计校准器（参考ArduPilot AccelCalibrator）
 * @details
 *  - 实现加速度计六面校准，使用高斯-牛顿最小二乘法拟合椭球
 *  - 支持轴对齐椭球拟合（6参数）和通用椭球拟合（9参数）
 *  - 校准结果为：offset（零偏）、scale（缩放）、cross（交叉耦合）
 *  - 位置：middleware/utils/
 *
 * @see reference/ardupilot/libraries/AP_AccelCal/AccelCalibrator.h
 */
#ifndef MW_ACCEL_CALIBRATOR_H
#define MW_ACCEL_CALIBRATOR_H

#include "math/vector3.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 常量配置
 * ============================================================ */

#define ACCEL_CAL_TOLERANCE       0.1f     /* 拟合容忍度 */
#define ACCEL_CAL_MAX_SAMPLES     6        /* 最多采样6个面 */
#define ACCEL_CAL_MAX_ITERATIONS  50       /* 最大迭代次数 */
#define ACCEL_CAL_SAMPLE_TIME_MS  500      /* 每个面采样时间（毫秒）*/
#define ACCEL_CAL_MIN_DISTANCE    0.5f     /* 样本间最小距离（g）*/

/* 标准重力（单位：g，因为我们用g作为加速度单位）*/
#define GRAVITY_MSS               1.0f

/* ============================================================
 * 校准状态枚举
 * ============================================================ */

typedef enum {
    ACCEL_CAL_NOT_STARTED = 0,
    ACCEL_CAL_WAITING_FOR_ORIENTATION,
    ACCEL_CAL_COLLECTING_SAMPLE,
    ACCEL_CAL_SUCCESS,
    ACCEL_CAL_FAILED
} accel_cal_status_t;

/* ============================================================
 * 拟合类型枚举
 * ============================================================ */

typedef enum {
    ACCEL_CAL_AXIS_ALIGNED_ELLIPSOID = 0,  /* 轴对齐椭球，6参数 */
    ACCEL_CAL_ELLIPSOID                   /* 通用椭球，9参数 */
} accel_cal_fit_type_t;

/* ============================================================
 * 六面位置提示枚举（对应ArduPilot ACCELCAL_VEHICLE_POS）
 * ============================================================ */

typedef enum {
    ACCEL_CAL_POS_LEVEL = 0,        /* 水平放置 */
    ACCEL_CAL_POS_LEFT,             /* 左侧 */
    ACCEL_CAL_POS_RIGHT,            /* 右侧 */
    ACCEL_CAL_POS_NOSEDOWN,         /* 机头朝下 */
    ACCEL_CAL_POS_NOSEUP,           /* 机头朝上 */
    ACCEL_CAL_POS_BACK,             /* 背面 */
    ACCEL_CAL_POS_SUCCESS,
    ACCEL_CAL_POS_FAILED
} accel_cal_position_t;

/* ============================================================
 * 校准参数结构
 * ============================================================ */

typedef struct {
    vector3f_t offset;      /* 零偏（g） */
    vector3f_t scale;       /* 缩放系数（无量纲，标称1.0） */
    vector3f_t cross;       /* 交叉耦合（无量纲，标称0） */
} accel_cal_param_t;

/* ============================================================
 * 采样缓冲结构
 * ============================================================ */

typedef struct {
    vector3f_t delta_velocity;  /* 速度增量累加 */
    float delta_time;           /* 采样时间累加 */
} accel_cal_sample_t;

/* ============================================================
 * 校准器主结构
 * ============================================================ */

typedef struct {
    /* 配置 */
    accel_cal_fit_type_t fit_type;
    uint8_t num_samples;
    float sample_time;
    float tolerance;

    /* 状态 */
    accel_cal_status_t status;
    accel_cal_sample_t *sample_buffer;
    uint8_t samples_collected;
    accel_cal_param_t param;
    float fitness;
    uint32_t last_sample_ms;
    float min_sample_dist;
} accel_calibrator_t;

/* ============================================================
 * 公共API
 * ============================================================ */

/**
 * @brief 初始化校准器
 * @param cal 校准器实例指针
 */
void accel_cal_init(accel_calibrator_t *cal);

/**
 * @brief 清除校准器状态，释放缓冲
 * @param cal 校准器实例指针
 */
void accel_cal_clear(accel_calibrator_t *cal);

/**
 * @brief 开始校准
 * @param cal 校准器实例指针
 * @param fit_type 拟合类型
 * @param num_samples 采样面数（最少6）
 * @param sample_time 每面采样时间（秒）
 * @return 成功返回true
 */
bool accel_cal_start(accel_calibrator_t *cal,
                     accel_cal_fit_type_t fit_type,
                     uint8_t num_samples,
                     float sample_time);

/**
 * @brief 检查校准器是否正在运行
 * @param cal 校准器实例指针
 * @return 运行中返回true
 */
bool accel_cal_is_running(const accel_calibrator_t *cal);

/**
 * @brief 开始收集当前面的样本
 * @param cal 校准器实例指针
 */
void accel_cal_collect_sample(accel_calibrator_t *cal);

/**
 * @brief 输入新的加速度样本（每次调用一次）
 * @param cal 校准器实例指针
 * @param accel 加速度向量（g）
 * @param dt 距离上次调用的时间增量（秒）
 * @param now_ms 当前系统时间（毫秒）
 */
void accel_cal_new_sample(accel_calibrator_t *cal,
                          const vector3f_t *accel,
                          float dt,
                          uint32_t now_ms);

/**
 * @brief 检查超时（没有新样本时调用）
 * @param cal 校准器实例指针
 * @param now_ms 当前系统时间（毫秒）
 */
void accel_cal_check_timeout(accel_calibrator_t *cal, uint32_t now_ms);

/**
 * @brief 获取当前校准状态
 * @param cal 校准器实例指针
 * @return 状态枚举
 */
accel_cal_status_t accel_cal_get_status(const accel_calibrator_t *cal);

/**
 * @brief 获取已收集的样本数
 * @param cal 校准器实例指针
 * @return 样本数
 */
uint8_t accel_cal_get_samples_collected(const accel_calibrator_t *cal);

/**
 * @brief 获取拟合优度
 * @param cal 校准器实例指针
 * @return 均方误差
 */
float accel_cal_get_fitness(const accel_calibrator_t *cal);

/**
 * @brief 获取校准参数（仅在SUCCESS状态有效）
 * @param cal 校准器实例指针
 * @param offset 输出零偏（g）
 * @param scale 输出缩放系数
 * @param cross 输出交叉耦合
 */
void accel_cal_get_param(const accel_calibrator_t *cal,
                         vector3f_t *offset,
                         vector3f_t *scale,
                         vector3f_t *cross);

/**
 * @brief 获取当前需要的位置提示
 * @param cal 校准器实例指针
 * @return 位置枚举
 */
accel_cal_position_t accel_cal_get_current_position(const accel_calibrator_t *cal);

/**
 * @brief 获取位置名称字符串
 * @param pos 位置枚举
 * @return 静态字符串
 */
const char *accel_cal_position_name(accel_cal_position_t pos);

#ifdef __cplusplus
}
#endif

#endif /* MW_ACCEL_CALIBRATOR_H */

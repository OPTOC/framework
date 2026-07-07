/**
 * @file mag_calibrator.h
 * @brief 磁力计校准器（参考 ArduPilot CompassCalibrator 的轻量 C 实现）
 * @details
 *  - 只处理磁力计物理量样本（单位 uT），不读取硬件、不保存 Flash。
 *  - 采样阶段参考 ArduPilot 的“样本间距接受”思路，避免大量重复姿态样本。
 *  - 当前先实现硬铁 offset + 三轴 diagonal scale；offdiag 预留给后续软铁矩阵扩展。
 *  - APP 层负责触发、读取传感器、打印进度和保存参数。
 */
#ifndef MW_MAG_CALIBRATOR_H
#define MW_MAG_CALIBRATOR_H

#include "math/vector3.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 编译期配置
 * ============================================================ */

#ifndef MAG_CAL_MAX_SAMPLES
#define MAG_CAL_MAX_SAMPLES          160U    /* 最多保留的离散姿态样本；越大覆盖越细，但 RAM 占用越高 */
#endif

#ifndef MAG_CAL_MIN_SAMPLES
#define MAG_CAL_MIN_SAMPLES           45U    /* 允许拟合的最小样本数；低于该值直接拒绝拟合 */
#endif

#ifndef MAG_CAL_AUTO_FIT_SAMPLES
#define MAG_CAL_AUTO_FIT_SAMPLES      90U    /* 覆盖完整后达到该样本数自动拟合；失败则继续收集到 MAX */
#endif

#ifndef MAG_CAL_DEFAULT_RADIUS_UT
#define MAG_CAL_DEFAULT_RADIUS_UT     45.0f  /* 地磁场强度常见量级，仅用于采样间距估计 */
#endif

#ifndef MAG_CAL_FIELD_RADIUS_MIN_UT
#define MAG_CAL_FIELD_RADIUS_MIN_UT   15.0f  /* 地磁场合理下限，约等于 ArduPilot 150mG */
#endif

#ifndef MAG_CAL_FIELD_RADIUS_MAX_UT
#define MAG_CAL_FIELD_RADIUS_MAX_UT   95.0f  /* 地磁场合理上限，约等于 ArduPilot 950mG */
#endif

#ifndef MAG_CAL_OFFSET_MAX_UT
#define MAG_CAL_OFFSET_MAX_UT        250.0f  /* 硬铁偏置保护阈值，避免异常样本写入 Flash */
#endif

#ifndef MAG_CAL_FITNESS_MAX_UT
#define MAG_CAL_FITNESS_MAX_UT         8.0f  /* RMS 残差阈值，单位 uT */
#endif

/* 六个方向都覆盖后才认为姿态覆盖足够。 */
#define MAG_CAL_COVER_POS_X          (1U << 0)
#define MAG_CAL_COVER_NEG_X          (1U << 1)
#define MAG_CAL_COVER_POS_Y          (1U << 2)
#define MAG_CAL_COVER_NEG_Y          (1U << 3)
#define MAG_CAL_COVER_POS_Z          (1U << 4)
#define MAG_CAL_COVER_NEG_Z          (1U << 5)
#define MAG_CAL_COVER_ALL            (MAG_CAL_COVER_POS_X | MAG_CAL_COVER_NEG_X | \
                                      MAG_CAL_COVER_POS_Y | MAG_CAL_COVER_NEG_Y | \
                                      MAG_CAL_COVER_POS_Z | MAG_CAL_COVER_NEG_Z)

/* ============================================================
 * 类型定义
 * ============================================================ */

typedef enum {
    MW_MAG_CAL_NOT_STARTED = 0,
    MW_MAG_CAL_RUNNING,
    MW_MAG_CAL_SUCCESS,
    MW_MAG_CAL_FAILED,
} mag_cal_status_t;

typedef struct {
    vector3f_t offset_ut;     /* 硬铁偏置，单位 uT；应用时 corrected = raw - offset */
    vector3f_t scale;         /* 三轴比例尺；把中心化后的椭球主轴拉回近似球面 */
    vector3f_t offdiag;       /* 软铁非对角项预留；当前轻量拟合不计算，固定输出 0 */
    float radius_ut;          /* 拟合得到的地磁半径，单位 uT；用于结果合理性和残差计算 */
    float fitness_ut;         /* RMS 残差，单位 uT；越小说明校准后点云越接近球面 */
    uint16_t sample_count;    /* 参与拟合的有效样本数，不包含 rejected_close/invalid */
    uint8_t coverage_mask;    /* 六方向覆盖情况，bit 定义见 MAG_CAL_COVER_* */
} mag_cal_param_t;

typedef struct {
    mag_cal_status_t status;

    /* 采样统计。samples 使用静态数组，避免校准时动态分配内存。 */
    vector3f_t samples[MAG_CAL_MAX_SAMPLES];
    uint16_t sample_count;    /* 已接受样本数 */
    uint32_t seen_count;      /* 输入过的样本总数，包含被拒绝的样本 */
    uint32_t rejected_close;  /* 因与已有样本距离过近而拒绝的次数 */
    uint32_t rejected_invalid;/* 因 NaN/Inf/异常幅值等非法数据而拒绝的次数 */

    /* 覆盖度与进度。min/max 使用原始 uT 更新，用于初始 hard-iron 估计。 */
    vector3f_t min_ut;
    vector3f_t max_ut;
    uint8_t coverage_mask;    /* 当前样本集合覆盖了哪些主方向 */
    float min_sample_dist_ut; /* 样本最小接受距离，参考 ArduPilot 球面打点间距估计 */
    float progress;           /* 日志进度，综合样本数和覆盖度估算 */

    /* 拟合输出。 */
    mag_cal_param_t param;
} mag_calibrator_t;

/* ============================================================
 * API
 * ============================================================ */

void mag_cal_init(mag_calibrator_t *cal);
void mag_cal_start(mag_calibrator_t *cal);
void mag_cal_reset(mag_calibrator_t *cal);

bool mag_cal_is_running(const mag_calibrator_t *cal);
mag_cal_status_t mag_cal_get_status(const mag_calibrator_t *cal);

void mag_cal_new_sample(mag_calibrator_t *cal, vector3f_t sample_ut);

float mag_cal_get_progress(const mag_calibrator_t *cal);
uint16_t mag_cal_get_sample_count(const mag_calibrator_t *cal);
uint8_t mag_cal_get_coverage_mask(const mag_calibrator_t *cal);
uint32_t mag_cal_get_rejected_close(const mag_calibrator_t *cal);
uint32_t mag_cal_get_rejected_invalid(const mag_calibrator_t *cal);

bool mag_cal_get_param(const mag_calibrator_t *cal, mag_cal_param_t *out);

#ifdef __cplusplus
}
#endif

#endif /* MW_MAG_CALIBRATOR_H */

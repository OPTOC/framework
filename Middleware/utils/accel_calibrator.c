/**
 * @file accel_calibrator.c
 * @brief IMU加速度计校准器实现（参考ArduPilot AccelCalibrator）
 * @details
 *  - 使用高斯-牛顿最小二乘法拟合椭球
 *  - 6个面采样后计算offset/scale/cross
 *
 * @see reference/ardupilot/libraries/AP_AccelCal/AccelCalibrator.cpp
 */
#include "accel_calibrator.h"
#include "debug.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

#define TAG "ACCEL_CAL"

/* ============================================================
 * 内部常量
 * ============================================================ */

#define HALF_SQRT_2  0.70710678118654752440f
#define PARAM_SQRT_TOLERANCE  1.0e-10f

/* ============================================================
 * 内部辅助函数
 * ============================================================ */

/**
 * @brief 计算向量叉积
 */
static inline void vector_cross(const vector3f_t *a, const vector3f_t *b, vector3f_t *out)
{
    out->x = a->y * b->z - a->z * b->y;
    out->y = a->z * b->x - a->x * b->z;
    out->z = a->x * b->y - a->y * b->x;
}

/**
 * @brief 计算向量点积
 */
static inline float vector_dot(const vector3f_t *a, const vector3f_t *b)
{
    return a->x * b->x + a->y * b->y + a->z * b->z;
}

/**
 * @brief 计算向量长度
 */
static inline float vector_length(const vector3f_t *v)
{
    return sqrtf(v->x * v->x + v->y * v->y + v->z * v->z);
}

/**
 * @brief 向量相减
 */
static inline void vector_sub(const vector3f_t *a, const vector3f_t *b, vector3f_t *out)
{
    out->x = a->x - b->x;
    out->y = a->y - b->y;
    out->z = a->z - b->z;
}

/**
 * @brief 获取拟合所需的参数数量
 */
static uint8_t get_num_params(accel_cal_fit_type_t fit_type)
{
    switch (fit_type) {
    case ACCEL_CAL_AXIS_ALIGNED_ELLIPSOID:
        return 6;
    case ACCEL_CAL_ELLIPSOID:
        return 9;
    default:
        return 6;
    }
}

/**
 * @brief 设置校准器状态
 */
static void set_status(accel_calibrator_t *cal, accel_cal_status_t status)
{
    switch (status) {
    case ACCEL_CAL_NOT_STARTED:
        cal->status = ACCEL_CAL_NOT_STARTED;
        cal->samples_collected = 0;
        if (cal->sample_buffer != NULL) {
            free(cal->sample_buffer);
            cal->sample_buffer = NULL;
        }
        break;

    case ACCEL_CAL_WAITING_FOR_ORIENTATION:
        if (!accel_cal_is_running(cal)) {
            cal->samples_collected = 0;
            if (cal->sample_buffer == NULL) {
                cal->sample_buffer = (accel_cal_sample_t *)calloc(cal->num_samples, sizeof(accel_cal_sample_t));
                if (cal->sample_buffer == NULL) {
                    MW_LOG_E(TAG, "malloc failed");
                    cal->status = ACCEL_CAL_FAILED;
                    return;
                }
            }
        }
        if (cal->samples_collected >= cal->num_samples) {
            break;
        }
        cal->status = ACCEL_CAL_WAITING_FOR_ORIENTATION;
        break;

    case ACCEL_CAL_COLLECTING_SAMPLE:
        if (cal->status != ACCEL_CAL_WAITING_FOR_ORIENTATION) {
            break;
        }
        cal->status = ACCEL_CAL_COLLECTING_SAMPLE;
        break;

    case ACCEL_CAL_SUCCESS:
        if (cal->status != ACCEL_CAL_COLLECTING_SAMPLE) {
            break;
        }
        cal->status = ACCEL_CAL_SUCCESS;
        break;

    case ACCEL_CAL_FAILED:
        if (cal->status == ACCEL_CAL_NOT_STARTED) {
            break;
        }
        cal->status = ACCEL_CAL_FAILED;
        break;
    }
}

/**
 * @brief 检查新样本是否与已有样本足够不同
 */
static bool accept_sample(accel_calibrator_t *cal, const vector3f_t *sample)
{
    if (cal->sample_buffer == NULL) {
        return false;
    }

    for (uint8_t i = 0; i < cal->samples_collected; i++) {
        vector3f_t other_sample;
        other_sample.x = cal->sample_buffer[i].delta_velocity.x / cal->sample_buffer[i].delta_time;
        other_sample.y = cal->sample_buffer[i].delta_velocity.y / cal->sample_buffer[i].delta_time;
        other_sample.z = cal->sample_buffer[i].delta_velocity.z / cal->sample_buffer[i].delta_time;

        vector3f_t diff;
        vector_sub(&other_sample, sample, &diff);

        if (vector_length(&diff) < cal->min_sample_dist) {
            MW_LOG_W(TAG, "sample too close to previous");
            return false;
        }
    }
    return true;
}

/**
 * @brief 检查校准结果是否合理
 */
static bool accept_result(const accel_calibrator_t *cal)
{
    if (fabsf(cal->param.offset.x) > 1.0f ||
        fabsf(cal->param.offset.y) > 1.0f ||
        fabsf(cal->param.offset.z) > 1.0f ||
        cal->param.scale.x < 0.8f || cal->param.scale.x > 1.2f ||
        cal->param.scale.y < 0.8f || cal->param.scale.y > 1.2f ||
        cal->param.scale.z < 0.8f || cal->param.scale.z > 1.2f) {
        return false;
    }
    return true;
}

/**
 * @brief 计算单个样本的残差 
 * 公式： r = 1 - || M * (s + offset) || 
 */
static float calc_residual(const vector3f_t *sample, const accel_cal_param_t *param)
{
    /* 构造矩阵 M
     * [ sx  cx  cy ]
     * [ cx  sy  cz ]
     * [ cy  cz  sz ]
     */
    const vector3f_t *offset = &param->offset;
    const vector3f_t *scale = &param->scale;
    const vector3f_t *cross = &param->cross;

    float A =  scale->x * (sample->x + offset->x) + cross->x * (sample->y + offset->y) + cross->y * (sample->z + offset->z);
    float B = cross->x * (sample->x + offset->x) +  scale->y * (sample->y + offset->y) + cross->z * (sample->z + offset->z);
    float C = cross->y * (sample->x + offset->x) + cross->z * (sample->y + offset->y) +  scale->z * (sample->z + offset->z);

    float length = sqrtf(A*A + B*B + C*C);

    return 1.0f - length;  /* 期望长度是1g */
}

/**
 * @brief 计算均方残差
 */
static float calc_mean_squared_residuals(accel_calibrator_t *cal, const accel_cal_param_t *param)
{
    if (cal->sample_buffer == NULL || cal->samples_collected == 0) {
        return 1.0e10f;
    }

    float sum = 0.0f;
    for (uint8_t i = 0; i < cal->samples_collected; i++) {
        vector3f_t sample;
        sample.x = cal->sample_buffer[i].delta_velocity.x / cal->sample_buffer[i].delta_time;
        sample.y = cal->sample_buffer[i].delta_velocity.y / cal->sample_buffer[i].delta_time;
        sample.z = cal->sample_buffer[i].delta_velocity.z / cal->sample_buffer[i].delta_time;

        float resid = calc_residual(&sample, param);
        sum += resid * resid;
    }
    sum /= (float)cal->samples_collected;
    return sum;
}

/**
 * @brief 计算雅可比矩阵（数值微分）
 */
static void calc_jacobian(accel_calibrator_t *cal, const vector3f_t *sample, const accel_cal_param_t *param, float *jacobian)
{
    uint8_t num_params = get_num_params(cal->fit_type);

    const float ox = param->offset.x;
    const float oy = param->offset.y;
    const float oz = param->offset.z;
    const float sx = param->scale.x;
    const float sy = param->scale.y;
    const float sz = param->scale.z;
    const float cx = param->cross.x;
    const float cy = param->cross.y;
    const float cz = param->cross.z;

    const float x = sample->x + ox;
    const float y = sample->y + oy;
    const float z = sample->z + oz;

    const float A = sx * x + cx * y + cy * z;
    const float B = cx * x + sy * y + cz * z;
    const float C = cy * x + cz * y + sz * z;
    const float len = sqrtf(A*A + B*B + C*C);

    for (uint8_t i = 0; i < 9; i++) {
        jacobian[i] = 0.0f;
    }

    if (len < 1.0e-6f) {
        return;
    }

    jacobian[0] = -(A * sx + B * cx + C * cy) / len;
    jacobian[1] = -(A * cx + B * sy + C * cz) / len;
    jacobian[2] = -(A * cy + B * cz + C * sz) / len;
    jacobian[3] = -(A * x) / len;
    jacobian[4] = -(B * y) / len;
    jacobian[5] = -(C * z) / len;

    if (num_params > 6) {
        jacobian[6] = -(A * y + B * x) / len;
        jacobian[7] = -(A * z + C * x) / len;
        jacobian[8] = -(B * z + C * y) / len;
    }

    return;
}

/**
 * @brief 矩阵求逆（简化版，只处理6x6和9x9）
 */
static bool matrix_inverse(float *mat, float *inv, uint8_t n)
{
    /* 使用高斯消元法求逆 */
    float aug[18][18];  /* 最大9x18 */

    if (n > 9) {
        return false;
    }

    /* 构造增广矩阵 [A | I] */
    for (uint8_t i = 0; i < n; i++) {
        for (uint8_t j = 0; j < n; j++) {
            aug[i][j] = mat[i * n + j];
        }
        for (uint8_t j = n; j < 2 * n; j++) {
            aug[i][j] = (i == (j - n)) ? 1.0f : 0.0f;
        }
    }

    /* 前向消去 */
    for (uint8_t i = 0; i < n; i++) {
        /* 找主元 */
        uint8_t pivot = i;
        for (uint8_t j = i + 1; j < n; j++) {
            if (fabsf(aug[j][i]) > fabsf(aug[pivot][i])) {
                pivot = j;
            }
        }

        /* 交换行 */
        if (pivot != i) {
            for (uint8_t j = i; j < 2 * n; j++) {
                float tmp = aug[i][j];
                aug[i][j] = aug[pivot][j];
                aug[pivot][j] = tmp;
            }
        }

        float div = aug[i][i];
        if (fabsf(div) < 1.0e-12f) {
            return false;
        }

        /* 归一化当前行 */
        for (uint8_t j = i; j < 2 * n; j++) {
            aug[i][j] /= div;
        }

        /* 消去其他行 */
        for (uint8_t j = 0; j < n; j++) {
            if (j != i && fabsf(aug[j][i]) > 1.0e-12f) {
                float factor = aug[j][i];
                for (uint8_t k = i; k < 2 * n; k++) {
                    aug[j][k] -= factor * aug[i][k];
                }
            }
        }
    }

    /* 提取逆矩阵 */
    for (uint8_t i = 0; i < n; i++) {
        for (uint8_t j = 0; j < n; j++) {
            inv[i * n + j] = aug[i][j + n];
        }
    }

    return true;
}

/**
 * @brief 运行高斯-牛顿拟合
 */
static bool run_fit(accel_calibrator_t *cal)
{
    if (cal->sample_buffer == NULL) {
        return false;
    }
    // 获取需要标定的参数数量
    uint8_t num_params = get_num_params(cal->fit_type);
    // 计算当前参数和样本的均方残差作为初始适应度
    accel_cal_param_t fit_param = cal->param;
    float best_fitness = calc_mean_squared_residuals(cal, &fit_param);
    bool fit_valid = false;
    /* (J_T J)Δp=−J_T F  Δp = (J_T J)^(-1) J_T F   F就是r就是残差 */
    for (uint8_t iter = 0; iter < ACCEL_CAL_MAX_ITERATIONS; iter++) {
        float JTJ[9][9] = {{0}};  /* J^T * J */
        float JTF[9] = {0};       /* J^T * F */

        /* 累加所有样本 */
        for (uint8_t s = 0; s < cal->samples_collected; s++) {
            vector3f_t sample;
            sample.x = cal->sample_buffer[s].delta_velocity.x / cal->sample_buffer[s].delta_time;
            sample.y = cal->sample_buffer[s].delta_velocity.y / cal->sample_buffer[s].delta_time;
            sample.z = cal->sample_buffer[s].delta_velocity.z / cal->sample_buffer[s].delta_time;
            /* 计算雅可比矩阵 J */
            float jacobian[9];
            calc_jacobian(cal, &sample, &fit_param, jacobian);
            float residual = calc_residual(&sample, &fit_param);

            /* JTJ += J * J^T */
            for (uint8_t i = 0; i < num_params; i++) {
                for (uint8_t j = 0; j < num_params; j++) {
                    JTJ[i][j] += jacobian[i] * jacobian[j];
                }
                JTF[i] += jacobian[i] * residual;
            }
        }

        /* 求逆 JTJ */
        float JTJ_flat[81];
        float JTJ_inv_flat[81];
        for (uint8_t i = 0; i < num_params; i++) {
            for (uint8_t j = 0; j < num_params; j++) {
                JTJ_flat[i * num_params + j] = JTJ[i][j];
            }
        }
        
        if (!matrix_inverse(JTJ_flat, JTJ_inv_flat, num_params)) {
            MW_LOG_W(TAG, "matrix inverse failed at iter %u", iter);
            break;
        }

        /* 计算 delta = JTJ_inv * JTF */
        float delta[9] = {0};
        for (uint8_t i = 0; i < num_params; i++) {
            for (uint8_t j = 0; j < num_params; j++) {
                delta[i] += JTJ_inv_flat[i * num_params + j] * JTF[j];
            }
        }

        /* 更新参数 */
        float *vars[9];
        vars[0] = &fit_param.offset.x;
        vars[1] = &fit_param.offset.y;
        vars[2] = &fit_param.offset.z;
        vars[3] = &fit_param.scale.x;
        vars[4] = &fit_param.scale.y;
        vars[5] = &fit_param.scale.z;
        vars[6] = &fit_param.cross.x;
        vars[7] = &fit_param.cross.y;
        vars[8] = &fit_param.cross.z;

        for (uint8_t i = 0; i < num_params; i++) {
            *vars[i] -= delta[i];
        }

        /* 评估新参数 */
        float fitness = calc_mean_squared_residuals(cal, &fit_param);

        if (isnan(fitness) || isinf(fitness)) {
            MW_LOG_W(TAG, "fitness NaN/Inf at iter %u", iter);
            break;
        }

        fit_valid = true;

        if (fitness < best_fitness) {
            best_fitness = fitness;
            cal->param = fit_param;
            MW_LOG_D(TAG, "iter %u, fitness %.6f", iter, best_fitness);
        }
    }

    cal->fitness = best_fitness;
    return fit_valid;
}

/* ============================================================
 * 公共API实现
 * ============================================================ */

void accel_cal_init(accel_calibrator_t *cal)
{
    if (cal == NULL) {
        return;
    }
    memset(cal, 0, sizeof(*cal));
    cal->tolerance = ACCEL_CAL_TOLERANCE;
    cal->status = ACCEL_CAL_NOT_STARTED;
    cal->param.scale.x = 1.0f;
    cal->param.scale.y = 1.0f;
    cal->param.scale.z = 1.0f;
}

void accel_cal_clear(accel_calibrator_t *cal)
{
    if (cal == NULL) {
        return;
    }
    set_status(cal, ACCEL_CAL_NOT_STARTED);
}

bool accel_cal_start(accel_calibrator_t *cal,
                     accel_cal_fit_type_t fit_type,
                     uint8_t num_samples,
                     float sample_time)
{
    if (cal == NULL) {
        return false;
    }

    if (cal->status == ACCEL_CAL_FAILED || cal->status == ACCEL_CAL_SUCCESS) {
        accel_cal_clear(cal);
    }

    if (cal->status != ACCEL_CAL_NOT_STARTED) {
        return false;
    }

    /* 检查样本数是否足够 */
    switch (fit_type) {
    case ACCEL_CAL_AXIS_ALIGNED_ELLIPSOID:
        if (num_samples < 6) {
            MW_LOG_E(TAG, "need at least 6 samples for axis-aligned fit");
            return false;
        }
        break;
    case ACCEL_CAL_ELLIPSOID:
        if (num_samples < 8) {
            MW_LOG_E(TAG, "need at least 8 samples for generic fit");
            return false;
        }
        break;
    }

    cal->fit_type = fit_type;
    cal->num_samples = num_samples;
    cal->sample_time = sample_time;

    /* 计算样本间最小距离（参考ArduPilot算法）
     * 使用正多面体的最近顶点距离 */
    uint16_t faces = 2 * num_samples - 4;
    float a = (4.0f * (float)M_PI / (3.0f * (float)faces)) + (float)M_PI / 3.0f;
    float theta = 0.5f * acosf(cosf(a) / (1.0f - cosf(a)));
    cal->min_sample_dist = 2.0f * sinf(theta / 2.0f);

    /* 重置参数为初始值 */
    cal->param.offset.x = 0.0f;
    cal->param.offset.y = 0.0f;
    cal->param.offset.z = 0.0f;
    cal->param.scale.x = 1.0f;
    cal->param.scale.y = 1.0f;
    cal->param.scale.z = 1.0f;
    cal->param.cross.x = 0.0f;
    cal->param.cross.y = 0.0f;
    cal->param.cross.z = 0.0f;

    MW_LOG_I(TAG, "start fit_type=%u samples=%u min_dist=%.3f",
             (unsigned)fit_type, (unsigned)num_samples, cal->min_sample_dist);

    set_status(cal, ACCEL_CAL_WAITING_FOR_ORIENTATION);
    return true;
}

bool accel_cal_is_running(const accel_calibrator_t *cal)
{
    if (cal == NULL) {
        return false;
    }
    return cal->status == ACCEL_CAL_WAITING_FOR_ORIENTATION ||
           cal->status == ACCEL_CAL_COLLECTING_SAMPLE;
}

void accel_cal_collect_sample(accel_calibrator_t *cal)
{
    if (cal == NULL) {
        return;
    }
    set_status(cal, ACCEL_CAL_COLLECTING_SAMPLE);
}

void accel_cal_new_sample(accel_calibrator_t *cal,
                          const vector3f_t *accel,
                          float dt,
                          uint32_t now_ms)
{
    if (cal == NULL || accel == NULL) {
        return;
    }

    if (cal->status != ACCEL_CAL_COLLECTING_SAMPLE) {
        return;
    }

    if (cal->samples_collected >= cal->num_samples) {
        set_status(cal, ACCEL_CAL_FAILED);
        return;
    }

    if (cal->sample_buffer == NULL) {
        return;
    }

    /* 累加样本 */
    cal->sample_buffer[cal->samples_collected].delta_velocity.x += accel->x * dt;
    cal->sample_buffer[cal->samples_collected].delta_velocity.y += accel->y * dt;
    cal->sample_buffer[cal->samples_collected].delta_velocity.z += accel->z * dt;
    cal->sample_buffer[cal->samples_collected].delta_time += dt;
    cal->last_sample_ms = now_ms;

    /* 检查是否收集足够长时间 */
    if (cal->sample_buffer[cal->samples_collected].delta_time >= cal->sample_time) {
        vector3f_t avg_sample;
        avg_sample.x = cal->sample_buffer[cal->samples_collected].delta_velocity.x /
                        cal->sample_buffer[cal->samples_collected].delta_time;
        avg_sample.y = cal->sample_buffer[cal->samples_collected].delta_velocity.y /
                        cal->sample_buffer[cal->samples_collected].delta_time;
        avg_sample.z = cal->sample_buffer[cal->samples_collected].delta_velocity.z /
                        cal->sample_buffer[cal->samples_collected].delta_time;

        MW_LOG_I(TAG, "sample %u: (%.3f, %.3f, %.3f) g len=%.3f",
                 (unsigned)cal->samples_collected,
                 avg_sample.x, avg_sample.y, avg_sample.z, vector_length(&avg_sample));

        if (!accept_sample(cal, &avg_sample)) {
            set_status(cal, ACCEL_CAL_FAILED);
            return;
        }

        cal->samples_collected++;

        if (cal->samples_collected >= cal->num_samples) {
            /* 所有样本收集完毕，运行拟合 */
            MW_LOG_I(TAG, "running fit...");
            bool fit_ok = run_fit(cal);

            MW_LOG_I(TAG, "fit done: fitness=%.6f", cal->fitness);
            MW_LOG_I(TAG, "offset=(%.4f,%.4f,%.4f) scale=(%.4f,%.4f,%.4f)",
                     cal->param.offset.x, cal->param.offset.y, cal->param.offset.z,
                     cal->param.scale.x, cal->param.scale.y, cal->param.scale.z);

            if (fit_ok && cal->fitness < cal->tolerance && accept_result(cal)) {
                set_status(cal, ACCEL_CAL_SUCCESS);
                MW_LOG_I(TAG, "calibration SUCCESS");
            } else {
                set_status(cal, ACCEL_CAL_FAILED);
                if (!fit_ok) {
                    MW_LOG_E(TAG, "calibration FAILED: fit did not converge");
                } else {
                    MW_LOG_E(TAG, "calibration FAILED");
                }
            }
        } else {
            /* 继续等待下一个面 */
            set_status(cal, ACCEL_CAL_WAITING_FOR_ORIENTATION);
        }
    }
}

void accel_cal_check_timeout(accel_calibrator_t *cal, uint32_t now_ms)
{
    if (cal == NULL) {
        return;
    }

    if (cal->status == ACCEL_CAL_COLLECTING_SAMPLE) {
        uint32_t timeout_ms = (uint32_t)(cal->sample_time * 2000.0f + 500.0f);
        if (now_ms - cal->last_sample_ms > timeout_ms) {
            MW_LOG_W(TAG, "sample timeout");
            set_status(cal, ACCEL_CAL_FAILED);
        }
    }
}

accel_cal_status_t accel_cal_get_status(const accel_calibrator_t *cal)
{
    if (cal == NULL) {
        return ACCEL_CAL_NOT_STARTED;
    }
    return cal->status;
}

uint8_t accel_cal_get_samples_collected(const accel_calibrator_t *cal)
{
    if (cal == NULL) {
        return 0;
    }
    return cal->samples_collected;
}

float accel_cal_get_fitness(const accel_calibrator_t *cal)
{
    if (cal == NULL) {
        return 1.0e10f;
    }
    return cal->fitness;
}

void accel_cal_get_param(const accel_calibrator_t *cal,
                         vector3f_t *offset,
                         vector3f_t *scale,
                         vector3f_t *cross)
{
    if (cal == NULL) {
        return;
    }
    if (offset != NULL) {
        /* 返回负的offset，因为模型是 corrected = M * (raw + offset)
         * 我们需要 corrected = M * raw + bias
         * 所以 bias = M * offset，用户通常期望 bias = -offset
         */
        offset->x = -cal->param.offset.x;
        offset->y = -cal->param.offset.y;
        offset->z = -cal->param.offset.z;
    }
    if (scale != NULL) {
        *scale = cal->param.scale;
    }
    if (cross != NULL) {
        *cross = cal->param.cross;
    }
}

accel_cal_position_t accel_cal_get_current_position(const accel_calibrator_t *cal)
{
    if (cal == NULL) {
        return ACCEL_CAL_POS_FAILED;
    }

    switch (cal->status) {
    case ACCEL_CAL_SUCCESS:
        return ACCEL_CAL_POS_SUCCESS;
    case ACCEL_CAL_FAILED:
        return ACCEL_CAL_POS_FAILED;
    default:
        return (accel_cal_position_t)cal->samples_collected;
    }
}

const char *accel_cal_position_name(accel_cal_position_t pos)
{
    switch (pos) {
    case ACCEL_CAL_POS_LEVEL:
        return "Level (right-side up)";
    case ACCEL_CAL_POS_LEFT:
        return "Left side down";
    case ACCEL_CAL_POS_RIGHT:
        return "Right side down";
    case ACCEL_CAL_POS_NOSEDOWN:
        return "Nose down";
    case ACCEL_CAL_POS_NOSEUP:
        return "Nose up";
    case ACCEL_CAL_POS_BACK:
        return "Back side down";
    case ACCEL_CAL_POS_SUCCESS:
        return "Success!";
    case ACCEL_CAL_POS_FAILED:
        return "Failed";
    default:
        return "Unknown";
    }
}

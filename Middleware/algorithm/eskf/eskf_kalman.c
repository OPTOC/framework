/**
 * @file eskf_kalman.c
 * @brief ESKF 固定维度 Kalman 公式实现
 */
#include "eskf_kalman.h"

#include <math.h>
#include <string.h>

void eskf_kalman_reset_covariance(eskf_t *eskf)
{
    const float p_acc_bias = 100.0f * eskf->cfg.accel_bias_rw_mps2;
    const float p_gyro_bias = 100.0f * eskf->cfg.gyro_bias_rw_rad_s;

    memset(eskf->p, 0, sizeof(eskf->p));

    for (uint8_t i = 0; i < 3U; i++) {
        eskf->p[ESKF_ERR_POS + i][ESKF_ERR_POS + i] = ESKF_CFG_P_POS_INIT;
        eskf->p[ESKF_ERR_VEL + i][ESKF_ERR_VEL + i] = ESKF_CFG_P_VEL_INIT;
        eskf->p[ESKF_ERR_THETA + i][ESKF_ERR_THETA + i] = ESKF_CFG_P_THETA_INIT;
        eskf->p[ESKF_ERR_ACC_BIAS + i][ESKF_ERR_ACC_BIAS + i] = p_acc_bias;
        eskf->p[ESKF_ERR_GYRO_BIAS + i][ESKF_ERR_GYRO_BIAS + i] = p_gyro_bias;
    }
}

void eskf_kalman_predict_covariance(eskf_t *eskf, float dt_s)
{
    const float q_vel = eskf->cfg.accel_noise_mps2 * eskf->cfg.accel_noise_mps2 * dt_s;
    const float q_theta = eskf->cfg.gyro_noise_rad_s * eskf->cfg.gyro_noise_rad_s * dt_s;
    const float q_acc_bias = eskf->cfg.accel_bias_rw_mps2 * eskf->cfg.accel_bias_rw_mps2 * dt_s;
    const float q_gyro_bias = eskf->cfg.gyro_bias_rw_rad_s * eskf->cfg.gyro_bias_rw_rad_s * dt_s;

    /* P(k+1) = F * P(k) * F' + Q。固定 15x15 数组避免动态矩阵分配。 */
    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            float sum = 0.0f;
            for (uint8_t k = 0; k < ESKF_ERR_STATE_SIZE; k++) {
                sum += eskf->f[i][k] * eskf->p[k][j];
            }
            eskf->fp[i][j] = sum;
        }
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            float sum = 0.0f;
            for (uint8_t k = 0; k < ESKF_ERR_STATE_SIZE; k++) {
                sum += eskf->fp[i][k] * eskf->f[j][k];
            }
            eskf->p_new[i][j] = sum;
        }
    }

    for (uint8_t i = 0; i < 3U; i++) {
        eskf->p_new[ESKF_ERR_VEL + i][ESKF_ERR_VEL + i] += q_vel;
        eskf->p_new[ESKF_ERR_THETA + i][ESKF_ERR_THETA + i] += q_theta;
        eskf->p_new[ESKF_ERR_ACC_BIAS + i][ESKF_ERR_ACC_BIAS + i] += q_acc_bias;
        eskf->p_new[ESKF_ERR_GYRO_BIAS + i][ESKF_ERR_GYRO_BIAS + i] += q_gyro_bias;
    }

    /* 强制对称，抑制浮点舍入导致的 P 矩阵非对称。 */
    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            eskf->p[i][j] = 0.5f * (eskf->p_new[i][j] + eskf->p_new[j][i]);
        }
    }
}

bool eskf_kalman_calc_scalar_gain(const float p[ESKF_ERR_STATE_SIZE][ESKF_ERR_STATE_SIZE],
                                  const float h[ESKF_ERR_STATE_SIZE],
                                  float r,
                                  float k_gain[ESKF_ERR_STATE_SIZE],
                                  float *s_inv)
{
    float pht[ESKF_ERR_STATE_SIZE];
    float s = r;

    if (s_inv == NULL || k_gain == NULL) {
        return false;
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        float sum = 0.0f;
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            sum += p[i][j] * h[j];
        }
        pht[i] = sum;
        s += h[i] * sum;
    }

    if (s <= 1.0e-9f || !isfinite(s)) {
        return false;
    }

    *s_inv = 1.0f / s;
    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        k_gain[i] = pht[i] * (*s_inv);
    }

    return true;
}

void eskf_kalman_update_covariance_seq(float p[ESKF_ERR_STATE_SIZE][ESKF_ERR_STATE_SIZE],
                                       const float h[ESKF_ERR_STATE_SIZE],
                                       const float k_gain[ESKF_ERR_STATE_SIZE],
                                       float r)
{
    float pht[ESKF_ERR_STATE_SIZE];

    /* Joseph 等价的序贯更新，适合单轴观测逐个融合。 */
    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        float sum = 0.0f;
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            sum += p[i][j] * h[j];
        }
        pht[i] = sum;
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            p[i][j] = p[i][j] - k_gain[i] * pht[j];
        }
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        float sum = 0.0f;
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            sum += p[i][j] * h[j];
        }
        pht[i] = sum;
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        for (uint8_t j = 0; j <= i; j++) {
            p[i][j] = p[i][j] - pht[i] * k_gain[j] + k_gain[i] * r * k_gain[j];
            p[j][i] = p[i][j];
        }
    }
}

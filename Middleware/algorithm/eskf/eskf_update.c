/**
 * @file eskf_update.c
 * @brief ESKF 观测更新和误差状态反馈
 */
#include "eskf_update.h"
#include "eskf_kalman.h"
#include "math/math_utils.h"
#include "math/matrix3.h"

#include <math.h>

static float eskf_vec_axis(vector3f_t v, uint8_t axis)
{
    if (axis == 0U) {
        return v.x;
    }
    if (axis == 1U) {
        return v.y;
    }
    return v.z;
}

static void eskf_apply_inhibited_gain(eskf_t *eskf, float k_gain[ESKF_ERR_STATE_SIZE])
{
    for (uint8_t i = 0; i < 3U; i++) {
        if (eskf->acc_bias_inhibit[i]) {
            k_gain[ESKF_ERR_ACC_BIAS + i] = 0.0f;
        }
        if (eskf->gyro_bias_inhibit[i]) {
            k_gain[ESKF_ERR_GYRO_BIAS + i] = 0.0f;
        }
    }
}

static void eskf_feedback_state(eskf_t *eskf,
                                const float dx[ESKF_ERR_STATE_SIZE],
                                const float dcm[3][3])
{
    vector3f_t pos_err = VEC3F(dx[ESKF_ERR_POS + 0], dx[ESKF_ERR_POS + 1], dx[ESKF_ERR_POS + 2]);
    vector3f_t vel_err = VEC3F(dx[ESKF_ERR_VEL + 0], dx[ESKF_ERR_VEL + 1], dx[ESKF_ERR_VEL + 2]);
    vector3f_t theta_nav = VEC3F(dx[ESKF_ERR_THETA + 0], dx[ESKF_ERR_THETA + 1], dx[ESKF_ERR_THETA + 2]);
    vector3f_t theta_body = mat3_transpose_mul_vec(dcm, theta_nav);

    /* 小角度误差反馈到名义状态，然后误差状态等价清零。 */
    eskf->state.pos_ned_m = vec3_add(eskf->state.pos_ned_m, pos_err);
    eskf->state.vel_ned_mps = vec3_add(eskf->state.vel_ned_mps, vel_err);
    quatf_apply_delta(&eskf->state.quat_bn, theta_body);

    for (uint8_t i = 0; i < 3U; i++) {
        float *acc_bias_axis = (&eskf->state.accel_bias_mps2.x) + i;
        float *gyro_bias_axis = (&eskf->state.gyro_bias_rad_s.x) + i;

        *acc_bias_axis += dx[ESKF_ERR_ACC_BIAS + i];
        *gyro_bias_axis += dx[ESKF_ERR_GYRO_BIAS + i];

        *acc_bias_axis = mw_math_constrain_float(*acc_bias_axis,
                                                 -ESKF_CFG_ACC_BIAS_LIMIT_MPS2,
                                                 ESKF_CFG_ACC_BIAS_LIMIT_MPS2);
        *gyro_bias_axis = mw_math_constrain_float(*gyro_bias_axis,
                                                  -ESKF_CFG_GYRO_BIAS_LIMIT_RAD_S,
                                                  ESKF_CFG_GYRO_BIAS_LIMIT_RAD_S);
    }
}

static void eskf_gravity_update_axis(eskf_t *eskf,
                                     const float dcm[3][3],
                                     vector3f_t gravity_sample,
                                     vector3f_t gravity_body,
                                     uint8_t axis)
{
    float h[ESKF_ERR_STATE_SIZE] = {0.0f};
    float k_gain[ESKF_ERR_STATE_SIZE];
    float dx[ESKF_ERR_STATE_SIZE];
    float s_inv;
    float innov;

    /* 重力观测只约束 roll/pitch 对应的小角度误差，yaw 仍需要磁力计/GNSS 航向等观测源。 */
    h[ESKF_ERR_THETA + 0] = -dcm[1][axis] * ESKF_GRAVITY_MSS;
    h[ESKF_ERR_THETA + 1] =  dcm[0][axis] * ESKF_GRAVITY_MSS;
    innov = eskf_vec_axis(gravity_sample, axis) - eskf_vec_axis(gravity_body, axis);

    if (!eskf_kalman_calc_scalar_gain(eskf->p, h, eskf->cfg.gravity_noise_mps2, k_gain, &s_inv)) {
        return;
    }

    /* 单轴卡方门限，动态加速度或异常样本会被拒绝融合。 */
    if ((innov * innov * s_inv) >= eskf->cfg.gravity_chi_square) {
        return;
    }

    eskf_apply_inhibited_gain(eskf, k_gain);
    eskf_kalman_update_covariance_seq(eskf->p, h, k_gain, eskf->cfg.gravity_noise_mps2);

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        dx[i] = k_gain[i] * innov;
    }
    eskf_feedback_state(eskf, dx, dcm);
}

void eskf_update_gravity_if_ready(eskf_t *eskf,
                                  vector3f_t accel_body,
                                  const float dcm[3][3],
                                  float dt_s)
{
    const float accel_norm = vec3_norm(&accel_body);
    float dcm_work[3][3];
    vector3f_t gravity_sample;
    vector3f_t gravity_nav = VEC3F(0.0f, 0.0f, -ESKF_GRAVITY_MSS);
    vector3f_t gravity_body;

    if (eskf == NULL || !eskf->cfg.enable_gravity_update) {
        return;
    }

    eskf->gravity_update_accum_s += dt_s;
    if (eskf->gravity_update_accum_s < eskf->cfg.gravity_update_period_s) {
        return;
    }
    eskf->gravity_update_accum_s = 0.0f;

    /* 只有加速度模长接近 1g 时，才认为当前样本主要由重力构成。 */
    if (accel_norm <= 1.0e-6f ||
        fabsf(accel_norm - ESKF_GRAVITY_MSS) > eskf->cfg.gravity_gate_mps2) {
        return;
    }

    mat3_copy(dcm_work, dcm);
    gravity_sample = vec3_scaled(accel_body, ESKF_GRAVITY_MSS / accel_norm);
    gravity_body = mat3_transpose_mul_vec(dcm_work, gravity_nav);

    for (uint8_t axis = 0; axis < 3U; axis++) {
        eskf_gravity_update_axis(eskf, dcm_work, gravity_sample, gravity_body, axis);

        /* 每个单轴序贯更新后重新计算姿态矩阵，保持后续轴残差与最新名义状态一致。 */
        quatf_to_dcm(&eskf->state.quat_bn, dcm_work);
        gravity_body = mat3_transpose_mul_vec(dcm_work, gravity_nav);
    }
}

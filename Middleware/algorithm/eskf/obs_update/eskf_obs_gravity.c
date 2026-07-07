/**
 * @file eskf_obs_gravity.c
 * @brief ESKF 重力观测残差、门限和 Kalman 融合
 */
#include "eskf_obs_gravity.h"

#include "eskf_kalman.h"
#include "eskf_obs_common.h"
#include "math/matrix3.h"

#include <math.h>

static float eskf_obs_vec_axis(vector3f_t v, uint8_t axis)
{
    if (axis == 0U) {
        return v.x;
    }
    if (axis == 1U) {
        return v.y;
    }
    return v.z;
}

static bool eskf_obs_gravity_update_axis(eskf_t *eskf,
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

    /*
     * 重力观测只约束 roll/pitch 对应的小角度误差，yaw 仍需要磁力计、
     * GNSS 航向或其他水平航向观测源。
     */
    h[ESKF_ERR_THETA + 0] = -dcm[1][axis] * ESKF_GRAVITY_MSS;
    h[ESKF_ERR_THETA + 1] =  dcm[0][axis] * ESKF_GRAVITY_MSS;
    innov = eskf_obs_vec_axis(gravity_sample, axis) - eskf_obs_vec_axis(gravity_body, axis);

    if (!eskf_kalman_calc_scalar_gain(eskf->p, h, eskf->cfg.gravity_noise_mps2, k_gain, &s_inv)) {
        return false;
    }

    /*
     * 单轴卡方门限。机体存在明显线加速度、震动或样本异常时，
     * 残差会被拒绝，避免把非重力加速度错误融合进姿态。
     */
    if ((innov * innov * s_inv) >= eskf->cfg.gravity_chi_square) {
        return false;
    }
    /*
    * 计算单轴卡尔曼K 以及计算协方差更新，计算误差状态 dx 并注入名义状态
    */
    eskf_obs_apply_inhibited_gain(eskf, k_gain);
    eskf_kalman_update_covariance_seq(eskf->p, h, k_gain, eskf->cfg.gravity_noise_mps2);

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        dx[i] = k_gain[i] * innov;
    }
    /*误差状态注入名义状态*/
    eskf_obs_feedback_state(eskf, dx, dcm);
    return true;
}

bool eskf_obs_gravity_update(eskf_t *eskf,
                             vector3f_t accel_body,
                             const float dcm[3][3])
{
    const float accel_norm = vec3_norm(&accel_body);
    float dcm_work[3][3];
    vector3f_t gravity_sample;
    vector3f_t gravity_nav = VEC3F(0.0f, 0.0f, -ESKF_GRAVITY_MSS);
    vector3f_t gravity_body;
    bool fused = false;

    if (eskf == NULL || dcm == NULL) {
        return false;
    }

    /*
     * 只有加速度模长接近 1g 时，才认为当前样本主要由重力构成。
     * 这一层门限属于重力观测模型自身，因此放在重力观测文件中。
     */
    if (accel_norm <= 1.0e-6f ||
        fabsf(accel_norm - ESKF_GRAVITY_MSS) > eskf->cfg.gravity_gate_mps2) {
        return false;
    }

    mat3_copy(dcm_work, dcm);
    gravity_sample = vec3_scaled(accel_body, ESKF_GRAVITY_MSS / accel_norm);
    gravity_body = mat3_transpose_mul_vec(dcm_work, gravity_nav);
    /* 贯序更新 */
    for (uint8_t axis = 0; axis < 3U; axis++) {
        fused = eskf_obs_gravity_update_axis(eskf,
                                             dcm_work,
                                             gravity_sample,
                                             gravity_body,
                                             axis) || fused;

        /*
         * 每个单轴序贯更新后重新计算姿态矩阵，保持后续轴残差与最新名义状态一致。
         * 当第一个名义状态注入后，需要重新更新重力分量
         */
        quatf_to_dcm(&eskf->state.quat_bn, dcm_work);
        gravity_body = mat3_transpose_mul_vec(dcm_work, gravity_nav);
    }

    return fused;
}

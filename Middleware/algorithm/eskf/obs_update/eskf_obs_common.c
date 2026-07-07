/**
 * @file eskf_obs_common.c
 * @brief ESKF 观测更新公共误差注入实现
 */
#include "eskf_obs_common.h"

#include "math/math_utils.h"
#include "math/matrix3.h"

void eskf_obs_apply_inhibited_gain(eskf_t *eskf,
                                   float k_gain[ESKF_ERR_STATE_SIZE])
{
    if (eskf == NULL || k_gain == NULL) {
        return;
    }

    for (uint8_t i = 0; i < 3U; i++) {
        if (eskf->acc_bias_inhibit[i]) {
            k_gain[ESKF_ERR_ACC_BIAS + i] = 0.0f;
        }
        if (eskf->gyro_bias_inhibit[i]) {
            k_gain[ESKF_ERR_GYRO_BIAS + i] = 0.0f;
        }
    }
}

void eskf_obs_feedback_state(eskf_t *eskf,
                             const float dx[ESKF_ERR_STATE_SIZE],
                             const float dcm[3][3])
{
    vector3f_t pos_err;
    vector3f_t vel_err;
    vector3f_t theta_nav;
    vector3f_t theta_body;

    if (eskf == NULL || dx == NULL || dcm == NULL) {
        return;
    }

    pos_err = VEC3F(dx[ESKF_ERR_POS + 0], dx[ESKF_ERR_POS + 1], dx[ESKF_ERR_POS + 2]);
    vel_err = VEC3F(dx[ESKF_ERR_VEL + 0], dx[ESKF_ERR_VEL + 1], dx[ESKF_ERR_VEL + 2]);
    theta_nav = VEC3F(dx[ESKF_ERR_THETA + 0], dx[ESKF_ERR_THETA + 1], dx[ESKF_ERR_THETA + 2]);
    theta_body = mat3_transpose_mul_vec(dcm, theta_nav);

    /*
     * 小角度误差反馈到名义状态，随后误差状态等价清零。
     * 姿态误差在导航系计算，注入四元数前转回机体系。
     */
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

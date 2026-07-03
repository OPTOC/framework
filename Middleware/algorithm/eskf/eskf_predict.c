/**
 * @file eskf_predict.c
 * @brief ESKF 名义状态预测和协方差预测
 */
#include "eskf_data.h"
#include "eskf_kalman.h"
#include "eskf_update.h"
#include "math/matrix3.h"

#include <string.h>

static void eskf_build_transition(eskf_t *eskf,
                                  const float dcm[3][3],
                                  vector3f_t accel_body,
                                  vector3f_t gyro_body,
                                  float dt_s)
{
    float skew_acc[3][3];
    float skew_gyro[3][3];

    /* 15 维误差状态转移矩阵：
     * pos <- vel
     * vel <- attitude error + accel bias
     * attitude <- gyro bias + gyro cross coupling
     * bias 当前按随机游走处理，状态转移保持单位阵。
     */
    memset(eskf->f, 0, sizeof(eskf->f));
    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        eskf->f[i][i] = 1.0f;
    }

    mat3_skew_from_vec(skew_acc, accel_body);
    mat3_skew_from_vec(skew_gyro, gyro_body);

    for (uint8_t i = 0; i < 3U; i++) {
        eskf->f[ESKF_ERR_POS + i][ESKF_ERR_VEL + i] = dt_s;
        eskf->f[ESKF_ERR_THETA + i][ESKF_ERR_GYRO_BIAS + i] = -dt_s;

        for (uint8_t j = 0; j < 3U; j++) {
            float r_skew_acc = 0.0f;
            for (uint8_t k = 0; k < 3U; k++) {
                r_skew_acc += dcm[i][k] * skew_acc[k][j];
            }

            eskf->f[ESKF_ERR_VEL + i][ESKF_ERR_THETA + j] = -r_skew_acc * dt_s;
            eskf->f[ESKF_ERR_VEL + i][ESKF_ERR_ACC_BIAS + j] = -dcm[i][j] * dt_s;
            eskf->f[ESKF_ERR_THETA + i][ESKF_ERR_THETA + j] -= skew_gyro[i][j] * dt_s;
        }
    }
}

void eskf_predict(eskf_t *eskf, const eskf_imu_sample_t *sample)
{
    float dcm[3][3];
    float dcm_after[3][3];
    eskf_processed_imu_t imu;
    vector3f_t delta_angle_corrected;
    vector3f_t delta_vel_ned;
    vector3f_t old_vel;

    if (eskf == NULL || sample == NULL || !eskf->state.initialized) {
        return;
    }

    quatf_to_dcm(&eskf->state.quat_bn, dcm);
    if (!eskf_data_prepare_imu(eskf, sample, dcm, &imu)) {
        return;
    }

    /* 姿态预测：先用圆锥补偿修正角增量，再右乘更新四元数。 */
    delta_angle_corrected = vec3_add(imu.delta_angle_rad, imu.coning_comp_rad);
    quatf_apply_delta(&eskf->state.quat_bn, delta_angle_corrected);

    /* 速度预测：机体系速度增量投影到 NED，并补偿 NED 下正方向为 Down 的重力项。 */
    delta_vel_ned = mat3_mul_vec(dcm, imu.delta_vel_body_mps);
    delta_vel_ned.z += ESKF_GRAVITY_MSS * imu.dt_s;

    old_vel = eskf->state.vel_ned_mps;
    eskf->state.vel_ned_mps = vec3_add(eskf->state.vel_ned_mps, delta_vel_ned);
    eskf->state.pos_ned_m = vec3_add(eskf->state.pos_ned_m,
                                     vec3_add(vec3_scaled(old_vel, imu.dt_s),
                                              vec3_scaled(delta_vel_ned, 0.5f * imu.dt_s)));

    eskf->state.accel_ned_mps2 = vec3_scaled(delta_vel_ned, 1.0f / imu.dt_s);
    eskf->state.accel_body_mps2 = imu.accel_body_mps2;
    eskf->state.gyro_body_rad_s = imu.gyro_body_rad_s;
    eskf->state.predict_count++;

    eskf_build_transition(eskf, dcm, imu.accel_body_mps2, imu.gyro_body_rad_s, imu.dt_s);
    eskf_kalman_predict_covariance(eskf, imu.dt_s);

#if ESKF_CFG_OBS_GRAVITY_ENABLE
    if (eskf->cfg.enable_gravity_update) {
        quatf_to_dcm(&eskf->state.quat_bn, dcm_after);
        eskf_update_gravity_if_ready(eskf, imu.accel_body_mps2, dcm_after, imu.dt_s);
    }
#endif
}

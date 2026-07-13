/**
 * @file eskf_data.c
 * @brief ESKF IMU 数据预处理
 */
#include "eskf_data.h"
#include "math/math_utils.h"

#include <math.h>

static void eskf_update_bias_inhibit(eskf_t *eskf,
                                     vector3f_t gyro_body,
                                     vector3f_t accel_body,
                                     const float dcm[3][3],
                                     float dt_s)
{
    float alpha = dt_s * 2.0f;
    float beta;
    bool manoeuvre_high;

    alpha = mw_math_constrain_float(alpha, 0.0f, 1.0f);
    beta = 1.0f - alpha;

    /* 大机动时抑制加速度零偏学习，避免把真实运动误认为传感器零偏。 */
    eskf->ang_rate_mag_filt = beta * eskf->ang_rate_mag_filt + alpha * vec3_norm(&gyro_body);
    eskf->accel_mag_filt = beta * eskf->accel_mag_filt + alpha * vec3_norm(&accel_body);
    manoeuvre_high = (eskf->ang_rate_mag_filt > ESKF_CFG_ACC_BIAS_LEARN_GYR_LIM) ||
                     (eskf->accel_mag_filt > ESKF_CFG_ACC_BIAS_LEARN_ACC_LIM);

    for (uint8_t i = 0; i < 3U; i++) {
        bool acc_bias_observable = true;
        if (eskf->cfg.enable_gravity_update) {
            acc_bias_observable = fabsf(dcm[2][i]) > 0.966f; /* cos(15deg) */
        }
        eskf->acc_bias_inhibit[i] = (!acc_bias_observable) || manoeuvre_high;
        eskf->gyro_bias_inhibit[i] = false;
    }
}

bool eskf_data_prepare_imu(eskf_t *eskf,
                           const eskf_imu_sample_t *sample,
                           const float dcm[3][3],
                           eskf_processed_imu_t *out)
{
    vector3f_t scull_1;
    vector3f_t scull_2;
    vector3f_t scull_3;

    if (eskf == NULL || sample == NULL || out == NULL) {
        return false;
    }

    out->dt_s = (sample->dt_s > 0.0f) ? sample->dt_s : ESKF_DEFAULT_DT_S;
    out->gyro_body_rad_s = vec3_sub(sample->gyro_rad_s, eskf->state.gyro_bias_rad_s);

    /* Mahony 输入表示加速度计测得的重力方向；ESKF 预测内部使用惯导比力约定，因此这里按配置取反。 */
    if (eskf->cfg.accel_input_is_gravity) {
        out->accel_body_mps2 = vec3_scaled(sample->accel_g, -ESKF_GRAVITY_MSS);
    } else {
        out->accel_body_mps2 = vec3_scaled(sample->accel_g, ESKF_GRAVITY_MSS);
    }
    out->accel_body_mps2 = vec3_sub(out->accel_body_mps2, eskf->state.accel_bias_mps2);

    eskf_update_bias_inhibit(eskf, out->gyro_body_rad_s, out->accel_body_mps2, dcm, out->dt_s);

    /* 先把本拍 IMU 转为角增量/速度增量，后续同步和延迟补偿也会在这一层扩展。 */
    out->delta_angle_rad = vec3_scaled(out->gyro_body_rad_s, out->dt_s);
    out->delta_vel_mps = vec3_scaled(out->accel_body_mps2, out->dt_s);

    if (eskf->has_prev_imu) {
        out->coning_comp_rad = vec3_scaled(vec3_cross(&eskf->prev_delta_angle, &out->delta_angle_rad), 1.0f / 12.0f);
        scull_2 = vec3_scaled(vec3_cross(&eskf->prev_delta_angle, &out->delta_vel_mps), 1.0f / 12.0f);
        scull_3 = vec3_scaled(vec3_cross(&eskf->prev_delta_vel, &out->delta_angle_rad), 1.0f / 12.0f);
    } else {
        out->coning_comp_rad = VEC3F(0.0f, 0.0f, 0.0f);
        scull_2 = VEC3F(0.0f, 0.0f, 0.0f);
        scull_3 = VEC3F(0.0f, 0.0f, 0.0f);
        eskf->has_prev_imu = true;
    }

    /* 双子样旋转效应与划桨效应补偿。 */
    scull_1 = vec3_scaled(vec3_cross(&out->delta_angle_rad, &out->delta_vel_mps), 0.5f);
    out->sculling_comp_mps = vec3_add(scull_1, vec3_add(scull_2, scull_3));
    out->delta_vel_body_mps = vec3_add(out->delta_vel_mps, out->sculling_comp_mps);

    eskf->prev_delta_angle = out->delta_angle_rad;
    eskf->prev_delta_vel = out->delta_vel_mps;
    return true;
}

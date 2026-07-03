/**
 * @file eskf.c
 * @brief ESKF 生命周期和状态访问接口
 */
#include "eskf_internal.h"
#include "eskf_kalman.h"
#include "math/math_utils.h"

#include <string.h>

void eskf_set_default_config(eskf_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }

    /* 默认配置统一从 ESKF_CFG_* 读取；ESKF_CFG_* 又可由板级 BSP_ESKF_* 覆盖。 */
    cfg->accel_noise_mps2 = ESKF_CFG_ACCEL_NOISE_MPS2;
    cfg->gyro_noise_rad_s = ESKF_CFG_GYRO_NOISE_RAD_S;
    cfg->accel_bias_rw_mps2 = ESKF_CFG_ACCEL_BIAS_RW_MPS2;
    cfg->gyro_bias_rw_rad_s = ESKF_CFG_GYRO_BIAS_RW_RAD_S;
    cfg->gravity_noise_mps2 = ESKF_CFG_GRAVITY_NOISE_MPS2;
    cfg->gravity_gate_mps2 = ESKF_CFG_GRAVITY_GATE_MPS2;
    cfg->gravity_update_period_s = ESKF_CFG_GRAVITY_UPDATE_PERIOD_S;
    cfg->gravity_chi_square = ESKF_CFG_GRAVITY_CHI_SQUARE;
    cfg->accel_input_is_gravity = (ESKF_CFG_ACCEL_INPUT_IS_GRAVITY != 0);
    cfg->enable_gravity_update = (ESKF_CFG_OBS_GRAVITY_ENABLE != 0);
}

void eskf_init(eskf_t *eskf, const eskf_config_t *cfg)
{
    if (eskf == NULL) {
        return;
    }

    memset(eskf, 0, sizeof(*eskf));
    eskf_set_default_config(&eskf->cfg);
    if (cfg != NULL) {
        eskf->cfg = *cfg;
    }

    quatf_set_identity(&eskf->state.quat_bn);
    eskf->state.initialized = true;
    eskf_kalman_reset_covariance(eskf);
}

void eskf_reset(eskf_t *eskf)
{
    eskf_config_t cfg;

    if (eskf == NULL) {
        return;
    }

    /* reset 只清状态和协方差，不改变调用方已经调好的噪声/观测配置。 */
    cfg = eskf->cfg;
    eskf_init(eskf, &cfg);
}

void eskf_set_quat(eskf_t *eskf, float w, float x, float y, float z)
{
    if (eskf == NULL) {
        return;
    }

    eskf->state.quat_bn.w = w;
    eskf->state.quat_bn.x = x;
    eskf->state.quat_bn.y = y;
    eskf->state.quat_bn.z = z;
    quatf_normalize(&eskf->state.quat_bn);
}

void eskf_get_state(const eskf_t *eskf, eskf_nominal_state_t *state)
{
    if (eskf == NULL || state == NULL) {
        return;
    }

    *state = eskf->state;
}

void eskf_get_euler_rad(const eskf_t *eskf, float *roll, float *pitch, float *yaw)
{
    if (eskf == NULL) {
        return;
    }

    quatf_to_euler_rad(&eskf->state.quat_bn, roll, pitch, yaw);
}

void eskf_get_euler_deg(const eskf_t *eskf, float *roll, float *pitch, float *yaw)
{
    float r = 0.0f;
    float p = 0.0f;
    float y = 0.0f;

    eskf_get_euler_rad(eskf, &r, &p, &y);
    if (roll != NULL) {
        *roll = r * MW_MATH_RAD2DEG;
    }
    if (pitch != NULL) {
        *pitch = p * MW_MATH_RAD2DEG;
    }
    if (yaw != NULL) {
        *yaw = y * MW_MATH_RAD2DEG;
    }
}

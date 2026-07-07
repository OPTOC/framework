/**
 * @file eskf_obs_gps.c
 * @brief ESKF GPS/GNSS 观测更新预留实现
 */
#include "eskf_obs_gps.h"

bool eskf_obs_gps_update_position(eskf_t *eskf,
                                  const vector3f_t *pos_ned_m,
                                  float noise_m)
{
    /*
     * 当前工程尚未接入 GNSS。
     * 后续实现时在这里完成位置残差、位置观测 H 矩阵和序贯 Kalman 更新。
     */
    (void)eskf;
    (void)pos_ned_m;
    (void)noise_m;
    return false;
}

bool eskf_obs_gps_update_velocity(eskf_t *eskf,
                                  const vector3f_t *vel_ned_mps,
                                  float noise_mps)
{
    /*
     * 当前工程尚未接入 GNSS。
     * 后续实现时在这里完成速度残差、速度观测 H 矩阵和序贯 Kalman 更新。
     */
    (void)eskf;
    (void)vel_ned_mps;
    (void)noise_mps;
    return false;
}

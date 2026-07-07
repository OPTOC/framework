/**
 * @file eskf_update.c
 * @brief ESKF 观测更新调度
 */
#include "eskf_update.h"

#include "eskf_obs_gravity.h"

void eskf_update_gravity_if_ready(eskf_t *eskf,
                                  vector3f_t accel_body,
                                  const float dcm[3][3],
                                  float dt_s)
{
    if (eskf == NULL || dcm == NULL || !eskf->cfg.enable_gravity_update) {
        return;
    }

    /*
     * update 层只负责“数据是否到时间、是否启用、把数据传给哪个观测源”。
     * 具体残差、观测矩阵、门限、Kalman 增益和误差注入由 obs_update（观测更新）下的文件负责。
     */
    eskf->gravity_update_accum_s += dt_s;
    if (eskf->gravity_update_accum_s < eskf->cfg.gravity_update_period_s) {
        return;
    }
    eskf->gravity_update_accum_s = 0.0f;

    (void)eskf_obs_gravity_update(eskf, accel_body, dcm);
}

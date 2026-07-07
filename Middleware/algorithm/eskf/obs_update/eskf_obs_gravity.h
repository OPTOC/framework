/**
 * @file eskf_obs_gravity.h
 * @brief ESKF 重力观测更新
 */
#ifndef MW_ESKF_OBS_GRAVITY_H
#define MW_ESKF_OBS_GRAVITY_H

#include "eskf.h"

#include <stdbool.h>

/*
 * 使用机体系加速度方向作为重力观测，约束 roll/pitch 小角度误差。
 * 返回 true 表示至少完成了一次轴向融合；返回 false 表示数据被门限拒绝或不可用。
 */
bool eskf_obs_gravity_update(eskf_t *eskf,
                             vector3f_t accel_body,
                             const float dcm[3][3]);

#endif /* MW_ESKF_OBS_GRAVITY_H */

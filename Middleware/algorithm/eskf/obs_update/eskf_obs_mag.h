/**
 * @file eskf_obs_mag.h
 * @brief ESKF 磁力计观测更新预留接口
 */
#ifndef MW_ESKF_OBS_MAG_H
#define MW_ESKF_OBS_MAG_H

#include "eskf.h"

#include <stdbool.h>

/*
 * 磁力计主要用于航向/yaw 约束。
 * 当前只保留接口，等磁力计标定、软硬铁补偿和导航系磁场参考接入后再实现融合。
 */
bool eskf_obs_mag_update_yaw(eskf_t *eskf,
                             const vector3f_t *mag_body_ut,
                             float noise_rad);

#endif /* MW_ESKF_OBS_MAG_H */

/**
 * @file eskf_obs_gps.h
 * @brief ESKF GPS/GNSS 观测更新预留接口
 */
#ifndef MW_ESKF_OBS_GPS_H
#define MW_ESKF_OBS_GPS_H

#include "eskf.h"

#include <stdbool.h>

/*
 * 位置/速度观测接口先保留在观测更新层。
 * 后续接入 GNSS 后，eskf_update.c 只负责等待和传入已同步观测数据，
 * 残差、H 矩阵、门限和误差注入都应在本文件对应的 .c 中实现。
 */
bool eskf_obs_gps_update_position(eskf_t *eskf,
                                  const vector3f_t *pos_ned_m,
                                  float noise_m);
bool eskf_obs_gps_update_velocity(eskf_t *eskf,
                                  const vector3f_t *vel_ned_mps,
                                  float noise_mps);

#endif /* MW_ESKF_OBS_GPS_H */

/**
 * @file eskf_update.h
 * @brief ESKF 观测更新
 */
#ifndef MW_ESKF_UPDATE_H
#define MW_ESKF_UPDATE_H

#include "eskf.h"

void eskf_update_gravity_if_ready(eskf_t *eskf,
                                  vector3f_t accel_body,
                                  const float dcm[3][3],
                                  float dt_s);

#endif /* MW_ESKF_UPDATE_H */

/**
 * @file eskf_kalman.h
 * @brief ESKF 固定维度 Kalman 公式
 */
#ifndef MW_ESKF_KALMAN_H
#define MW_ESKF_KALMAN_H

#include "eskf.h"

/* 初始化 15 维误差协方差矩阵。 */
void eskf_kalman_reset_covariance(eskf_t *eskf);

/* 使用预测模块生成的 F 矩阵推进协方差：P = FPF' + Q。 */
void eskf_kalman_predict_covariance(eskf_t *eskf, float dt_s);

/* 标量观测的 Kalman 增益计算，供各观测源按轴序贯融合复用。 */
bool eskf_kalman_calc_scalar_gain(const float p[ESKF_ERR_STATE_SIZE][ESKF_ERR_STATE_SIZE],
                                  const float h[ESKF_ERR_STATE_SIZE],
                                  float r,
                                  float k_gain[ESKF_ERR_STATE_SIZE],
                                  float *s_inv);

/* 标量观测的协方差更新，内部保持矩阵对称。 */
void eskf_kalman_update_covariance_seq(float p[ESKF_ERR_STATE_SIZE][ESKF_ERR_STATE_SIZE],
                                       const float h[ESKF_ERR_STATE_SIZE],
                                       const float k_gain[ESKF_ERR_STATE_SIZE],
                                       float r);

#endif /* MW_ESKF_KALMAN_H */

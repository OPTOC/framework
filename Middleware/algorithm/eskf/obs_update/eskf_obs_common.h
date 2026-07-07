/**
 * @file eskf_obs_common.h
 * @brief ESKF 观测更新公共工具函数
 */
#ifndef MW_ESKF_OBS_COMMON_H
#define MW_ESKF_OBS_COMMON_H

#include "eskf.h"

/*
 * 对 Kalman 增益应用零偏学习抑制。
 * 当机动过大或数据条件不满足时，数据处理模块会设置 inhibit 标志，
 * 各观测源在误差注入前统一调用该函数，避免错误学习 IMU 零偏。
 */
void eskf_obs_apply_inhibited_gain(eskf_t *eskf,
                                   float k_gain[ESKF_ERR_STATE_SIZE]);

/*
 * 将 15 维误差状态反馈到名义状态。
 * 观测文件只负责计算 dx，真正的位置、速度、姿态、零偏注入集中放在这里，
 * 方便后续 GNSS/MAG/气压计等观测复用同一套误差注入约定。
 */
void eskf_obs_feedback_state(eskf_t *eskf,
                             const float dx[ESKF_ERR_STATE_SIZE],
                             const float dcm[3][3]);

#endif /* MW_ESKF_OBS_COMMON_H */

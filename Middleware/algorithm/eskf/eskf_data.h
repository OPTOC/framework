/**
 * @file eskf_data.h
 * @brief ESKF IMU 数据处理
 */
#ifndef MW_ESKF_DATA_H
#define MW_ESKF_DATA_H

#include "eskf.h"

typedef struct {
    float dt_s;                    /* 实际用于本次预测的时间步长 */
    vector3f_t gyro_body_rad_s;    /* 已扣除陀螺零偏的机体系角速度 */
    vector3f_t accel_body_mps2;    /* 已转换量纲并扣除加计零偏的机体系比力 */
    vector3f_t delta_angle_rad;    /* 单拍角增量 */
    vector3f_t delta_vel_mps;      /* 单拍速度增量 */
    vector3f_t coning_comp_rad;    /* 双子样圆锥补偿项 */
    vector3f_t sculling_comp_mps;  /* 双子样划桨补偿项 */
    vector3f_t delta_vel_body_mps; /* 补偿后的机体系速度增量 */
} eskf_processed_imu_t;

bool eskf_data_prepare_imu(eskf_t *eskf,
                           const eskf_imu_sample_t *sample,
                           const float dcm[3][3],
                           eskf_processed_imu_t *out);

#endif /* MW_ESKF_DATA_H */

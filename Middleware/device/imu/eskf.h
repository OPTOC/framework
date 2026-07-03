/**
 * @file eskf.h
 * @brief IMU-only 误差状态卡尔曼滤波器
 * @details
 *  - 参考组合导航 ESKF 的名义状态传播结构，当前启用 IMU 预测 + 重力观测更新。
 *  - 名义状态使用 NED 导航系：位置/速度为 North-East-Down。
 *  - 输入数据要求已经完成 IMU 校准和安装方向旋转。
 *  - 目前不接入 GNSS/磁力计/气压计，因此 yaw、位置、速度没有绝对观测约束。
 */
#ifndef MW_ESKF_H
#define MW_ESKF_H

#include "app.h"
#include "math/vector3.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ESKF_ERR_STATE_SIZE        15U
#define ESKF_GRAVITY_MSS          9.80665f
#define ESKF_DEFAULT_DT_S         0.004f

typedef enum {
    ESKF_ERR_POS = 0,        /* 位置误差：N/E/D */
    ESKF_ERR_VEL = 3,        /* 速度误差：N/E/D */
    ESKF_ERR_THETA = 6,      /* 姿态小角度误差 */
    ESKF_ERR_ACC_BIAS = 9,   /* 机体系加速度零偏误差 */
    ESKF_ERR_GYRO_BIAS = 12, /* 机体系陀螺零偏误差 */
} eskf_err_index_t;

typedef struct {
    float w;
    float x;
    float y;
    float z;
} eskf_quat_t;

typedef struct {
    vector3f_t gyro_rad_s;   /* 机体系角速度，单位 rad/s */
    vector3f_t accel_g;      /* 机体系加速度，单位 g，来自校准和旋转后的 IMU 数据 */
    float dt_s;              /* 本次预测步长，单位 s */
} eskf_imu_sample_t;

typedef struct {
    float accel_noise_mps2;      /* 加速度白噪声，单位 m/s^2/sqrt(Hz) */
    float gyro_noise_rad_s;      /* 陀螺白噪声，单位 rad/s/sqrt(Hz) */
    float accel_bias_rw_mps2;    /* 加速度零偏随机游走，单位 m/s^2/sqrt(Hz) */
    float gyro_bias_rw_rad_s;    /* 陀螺零偏随机游走，单位 rad/s/sqrt(Hz) */
    float gravity_noise_mps2;    /* 重力观测噪声，单位 m/s^2 */
    float gravity_gate_mps2;     /* 重力模长门限，单位 m/s^2 */
    float gravity_update_period_s; /* 重力观测更新周期，单位 s */
    float gravity_chi_square;    /* 重力观测卡方门限 */
    bool accel_input_is_gravity; /* true：输入加速度按当前工程 Mahony 约定表示重力方向 */
} eskf_config_t;

typedef struct {
    vector3f_t pos_ned_m;          /* 名义位置，NED，单位 m */
    vector3f_t vel_ned_mps;        /* 名义速度，NED，单位 m/s */
    eskf_quat_t quat_bn;           /* 机体系到 NED 导航系的四元数 */
    vector3f_t accel_bias_mps2;    /* 机体系加速度零偏估计，单位 m/s^2 */
    vector3f_t gyro_bias_rad_s;    /* 机体系陀螺零偏估计，单位 rad/s */
    vector3f_t accel_ned_mps2;     /* 最近一次预测得到的 NED 加速度 */
    vector3f_t accel_body_mps2;    /* 最近一次零偏补偿后的机体系加速度 */
    vector3f_t gyro_body_rad_s;    /* 最近一次零偏补偿后的机体系角速度 */
    uint32_t predict_count;        /* 成功预测次数 */
    bool initialized;              /* 初始化完成标志 */
} eskf_nominal_state_t;

typedef struct {
    eskf_nominal_state_t state;
    eskf_config_t cfg;
    vector3f_t prev_delta_angle; /* 上一拍角增量，用于双子样圆锥补偿 */
    vector3f_t prev_delta_vel;   /* 上一拍速度增量，用于双子样划桨补偿 */
    float gravity_update_accum_s;/* 重力观测更新计时器 */
    float ang_rate_mag_filt;     /* 角速度模长低通值，用于大机动判断 */
    float accel_mag_filt;        /* 加速度模长低通值，用于大机动判断 */
    bool acc_bias_inhibit[3];    /* 大机动或不可观测方向下抑制加计零偏更新 */
    bool gyro_bias_inhibit[3];   /* 预留：抑制陀螺零偏更新 */
    bool has_prev_imu;           /* 是否已有上一拍 IMU 增量 */

    /* 固定 15 维矩阵放在对象里，避免 IMU 线程栈上分配大数组。 */
    float p[ESKF_ERR_STATE_SIZE][ESKF_ERR_STATE_SIZE];
    float f[ESKF_ERR_STATE_SIZE][ESKF_ERR_STATE_SIZE];
    float fp[ESKF_ERR_STATE_SIZE][ESKF_ERR_STATE_SIZE];
    float p_new[ESKF_ERR_STATE_SIZE][ESKF_ERR_STATE_SIZE];
} eskf_t;

void eskf_init(eskf_t *eskf, const eskf_config_t *cfg);
void eskf_reset(eskf_t *eskf);
void eskf_set_quat(eskf_t *eskf, float w, float x, float y, float z);
void eskf_predict(eskf_t *eskf, const eskf_imu_sample_t *sample);
void eskf_get_state(const eskf_t *eskf, eskf_nominal_state_t *state);
void eskf_get_euler_rad(const eskf_t *eskf, float *roll, float *pitch, float *yaw);
void eskf_get_euler_deg(const eskf_t *eskf, float *roll, float *pitch, float *yaw);

#ifdef __cplusplus
}
#endif

#endif /* MW_ESKF_H */

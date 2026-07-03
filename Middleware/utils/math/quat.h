/**
 * @file quat.h
 * @brief 四元数工具
 */
#ifndef MW_QUAT_H
#define MW_QUAT_H

#include "vector3.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float w; /* 标量部 */
    float x; /* X 轴虚部 */
    float y; /* Y 轴虚部 */
    float z; /* Z 轴虚部 */
} quatf_t;

/* 设置为单位姿态，作为姿态积分和异常恢复的安全初值。 */
void quatf_set_identity(quatf_t *q);

/* 归一化四元数，输入非法时回退到单位姿态。 */
void quatf_normalize(quatf_t *q);

/* 右乘小角度增量四元数，约定与当前 Mahony 姿态积分方向一致。 */
void quatf_apply_delta(quatf_t *q, vector3f_t delta_angle_rad);

/* 四元数转换为机体系到 NED 导航系的方向余弦矩阵。 */
void quatf_to_dcm(const quatf_t *q, float dcm[3][3]);

/* 输出 roll/pitch/yaw，单位 rad。 */
void quatf_to_euler_rad(const quatf_t *q, float *roll, float *pitch, float *yaw);

#ifdef __cplusplus
}
#endif

#endif /* MW_QUAT_H */

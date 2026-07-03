/**
 * @file quat.c
 * @brief 四元数工具实现
 */
#include "quat.h"

#include <math.h>

void quatf_set_identity(quatf_t *q)
{
    if (q == NULL) {
        return;
    }

    q->w = 1.0f;
    q->x = 0.0f;
    q->y = 0.0f;
    q->z = 0.0f;
}

void quatf_normalize(quatf_t *q)
{
    float n2;
    float inv_n;

    if (q == NULL) {
        return;
    }

    n2 = q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z;
    if (n2 <= 0.0f || !isfinite(n2)) {
        quatf_set_identity(q);
        return;
    }

    inv_n = 1.0f / sqrtf(n2);
    q->w *= inv_n;
    q->x *= inv_n;
    q->y *= inv_n;
    q->z *= inv_n;
}

void quatf_apply_delta(quatf_t *q, vector3f_t delta_angle_rad)
{
    quatf_t dq;
    quatf_t out;
    const float angle = vec3_norm(&delta_angle_rad);
    float scale;

    if (q == NULL) {
        return;
    }

    if (angle > 1.0e-6f) {
        const float half_angle = 0.5f * angle;
        scale = sinf(half_angle) / angle;
        dq.w = cosf(half_angle);
        dq.x = delta_angle_rad.x * scale;
        dq.y = delta_angle_rad.y * scale;
        dq.z = delta_angle_rad.z * scale;
    } else {
        dq.w = 1.0f;
        dq.x = 0.5f * delta_angle_rad.x;
        dq.y = 0.5f * delta_angle_rad.y;
        dq.z = 0.5f * delta_angle_rad.z;
    }

    /* 右乘增量四元数：q(k+1) = q(k) * dq。 */
    out.w = q->w * dq.w - q->x * dq.x - q->y * dq.y - q->z * dq.z;
    out.x = q->w * dq.x + q->x * dq.w + q->y * dq.z - q->z * dq.y;
    out.y = q->w * dq.y - q->x * dq.z + q->y * dq.w + q->z * dq.x;
    out.z = q->w * dq.z + q->x * dq.y - q->y * dq.x + q->z * dq.w;

    *q = out;
    quatf_normalize(q);
}

void quatf_to_dcm(const quatf_t *q, float dcm[3][3])
{
    const float q0 = q->w;
    const float q1 = q->x;
    const float q2 = q->y;
    const float q3 = q->z;

    /* 机体系 -> NED 导航系。 */
    dcm[0][0] = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    dcm[0][1] = 2.0f * (q1 * q2 - q0 * q3);
    dcm[0][2] = 2.0f * (q1 * q3 + q0 * q2);

    dcm[1][0] = 2.0f * (q1 * q2 + q0 * q3);
    dcm[1][1] = 1.0f - 2.0f * (q1 * q1 + q3 * q3);
    dcm[1][2] = 2.0f * (q2 * q3 - q0 * q1);

    dcm[2][0] = 2.0f * (q1 * q3 - q0 * q2);
    dcm[2][1] = 2.0f * (q2 * q3 + q0 * q1);
    dcm[2][2] = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
}

void quatf_to_euler_rad(const quatf_t *q, float *roll, float *pitch, float *yaw)
{
    float sinp;

    if (q == NULL) {
        return;
    }

    if (roll != NULL) {
        *roll = atan2f(2.0f * (q->w * q->x + q->y * q->z),
                       1.0f - 2.0f * (q->x * q->x + q->y * q->y));
    }

    if (pitch != NULL) {
        sinp = 2.0f * (q->w * q->y - q->z * q->x);
        if (sinp > 1.0f) {
            sinp = 1.0f;
        } else if (sinp < -1.0f) {
            sinp = -1.0f;
        }
        *pitch = asinf(sinp);
    }

    if (yaw != NULL) {
        *yaw = atan2f(2.0f * (q->w * q->z + q->x * q->y),
                      1.0f - 2.0f * (q->y * q->y + q->z * q->z));
    }
}

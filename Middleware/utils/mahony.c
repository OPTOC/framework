/**
 * @file mahony.c
 * @brief Mahony 互补滤波姿态解算实现
 * @details 见 mahony.h。算法不依赖任何硬件/系统调用。
 */
#include "mahony.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* ============================================================
 * 内部工具
 * ============================================================ */

static inline float inv_sqrt_safe(float x)
{
    /* 牛顿迭代法快速 invsqrt，x <= 0 时返回 0（防 NaN） */
    if (x <= 0.0f) {
        return 0.0f;
    }
    /* Q16 初始估计（与 Quaternions 论文一致） */
    float xhalf = 0.5f * x;
    union {
        float    f;
        int32_t  i;
    } u;
    u.f = x;
    u.i = 0x5F3759DF - (u.i >> 1);
    float y = u.f;
    y = y * (1.5f - xhalf * y * y);
    y = y * (1.5f - xhalf * y * y);  /* 二次迭代提升精度 */
    return y;
}

static inline void normalize_quat(mahony_t *m)
{
    float recip_norm = inv_sqrt_safe(m->q0 * m->q0 + m->q1 * m->q1
                                   + m->q2 * m->q2 + m->q3 * m->q3);
    if (recip_norm == 0.0f) {
        /* 退化：回到单位四元数 */
        m->q0 = 1.0f; m->q1 = 0.0f; m->q2 = 0.0f; m->q3 = 0.0f;
        return;
    }
    m->q0 *= recip_norm;
    m->q1 *= recip_norm;
    m->q2 *= recip_norm;
    m->q3 *= recip_norm;
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

void mahony_init(mahony_t *m, float kp, float ki)
{
    if (m == NULL) return;
    m->q0 = 1.0f; m->q1 = 0.0f; m->q2 = 0.0f; m->q3 = 0.0f;
    m->e_int_x = 0.0f; m->e_int_y = 0.0f; m->e_int_z = 0.0f;
    m->kp = (kp < 0.0f) ? MAHONY_DEFAULT_KP : kp;
    m->ki = (ki < 0.0f) ? MAHONY_DEFAULT_KI : ki;
    m->initialized = true;
}

void mahony_reset(mahony_t *m)
{
    if (m == NULL) return;
    m->q0 = 1.0f; m->q1 = 0.0f; m->q2 = 0.0f; m->q3 = 0.0f;
    m->e_int_x = 0.0f; m->e_int_y = 0.0f; m->e_int_z = 0.0f;
}

void mahony_update_6(mahony_t *m,
                    float gx, float gy, float gz,
                    float ax, float ay, float az,
                    float dt)
{
    if (m == NULL || dt <= 0.0f) return;

    float recip_norm;
    float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;

    /* ---- 1. 加速度归一化（失重/自由落体时跳过修正） ---- */
    recip_norm = inv_sqrt_safe(ax * ax + ay * ay + az * az);
    if (recip_norm > 0.0f) {
        ax *= recip_norm;
        ay *= recip_norm;
        az *= recip_norm;

        /* ---- 2. 估计的重力方向（机体坐标系下） ----
         * 由四元数推导（机体→地球的转置作用于 [0,0,g]） 因为我们的参考的是APM的  所以重力分量应该为[0,0,-g] 
         * 公式推导是 g_body = R^T * [0,0,-1]g   R是机体坐标转换到导航坐标 那R^T就是导航坐标转换到机体坐标
         * */
        float vx = -2.0f * (q1 * q3 - q0 * q2);
        float vy = -2.0f * (q0 * q1 + q2 * q3);
        float vz = -(q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);

        /* ---- 3. 误差：测量 × 估计（叉乘等价于 sin(θ) 比例项） ---- */
        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;

        /* ---- 4. 积分反馈 + 比例反馈（仅一次） ---- */
        if (m->ki > 0.0f) {
            m->e_int_x += m->ki * ex * dt;
            m->e_int_y += m->ki * ey * dt;
            m->e_int_z += m->ki * ez * dt;
        }
        gx += m->kp * ex + m->e_int_x;
        gy += m->kp * ey + m->e_int_y;
        gz += m->kp * ez + m->e_int_z;
    }

    /* ---- 6. 四元数一阶积分：q_dot = 0.5 * q ⊗ (0, gx, gy, gz) ---- */
    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;

    /* ---- 7. 回写 + 归一化 ---- */
    m->q0 = q0; m->q1 = q1; m->q2 = q2; m->q3 = q3;
    normalize_quat(m);
}

void mahony_update_9(mahony_t *m,
                    float gx, float gy, float gz,
                    float ax, float ay, float az,
                    float mx, float my, float mz,
                    float dt)
{
    if (m == NULL || dt <= 0.0f) return;

    float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;
    float recip_norm;
    float hx, hy, bx, bz;
    float wx, wy, wz;
    float ex = 0.0f, ey = 0.0f, ez = 0.0f;

    /* ---- 加速度修正 ---- */
    recip_norm = inv_sqrt_safe(ax * ax + ay * ay + az * az);
    if (recip_norm > 0.0f) {
        ax *= recip_norm; ay *= recip_norm; az *= recip_norm;

        /*
         * 与 mahony_update_6() 保持同一重力约定：静止平放时加速度方向为 [0,0,-1]。
         * 9 轴只是在此基础上额外叠加磁力计 yaw 修正，不能改变 roll/pitch 的误差方向。
         */
        float vx = -2.0f * (q1 * q3 - q0 * q2);
        float vy = -2.0f * (q0 * q1 + q2 * q3);
        float vz = -(q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);
        ex = ay * vz - az * vy;
        ey = az * vx - ax * vz;
        ez = ax * vy - ay * vx;
    }

    /* ---- 磁力计修正（参考 Madgwick / Mahony 9DOF 推导） ---- */
    recip_norm = inv_sqrt_safe(mx * mx + my * my + mz * mz);
    if (recip_norm > 0.0f) {
        mx *= recip_norm; my *= recip_norm; mz *= recip_norm;

        /* 将磁力计从机体坐标旋转到地球坐标 */
        hx = 2.0f * (mx * (0.5f - q2 * q2 - q3 * q3) + my * (q1 * q2 - q0 * q3) + mz * (q1 * q3 + q0 * q2));
        hy = 2.0f * (mx * (q1 * q2 + q0 * q3) + my * (0.5f - q1 * q1 - q3 * q3) + mz * (q2 * q3 - q0 * q1));

        /* 地球水平面磁场方向 bx, bz（只取 X-Z 平面） */
        bx = sqrtf(hx * hx + hy * hy);
        bz = 2.0f * (mx * (q1 * q3 - q0 * q2) + my * (q2 * q3 + q0 * q1) + mz * (0.5f - q1 * q1 - q2 * q2));

        /* 估计的地球水平磁场在机体坐标系下的投影 */
        wx = 2.0f * (bx * (0.5f - q2 * q2 - q3 * q3) + bz * (q1 * q3 - q0 * q2));
        wy = 2.0f * (bx * (q1 * q2 - q0 * q3) + bz * (q0 * q1 + q2 * q3));
        wz = 2.0f * (bx * (q0 * q2 + q1 * q3) + bz * (0.5f - q1 * q1 - q2 * q2));

        ex += my * wz - mz * wy;
        ey += mz * wx - mx * wz;
        ez += mx * wy - my * wx;
    }

    /* ---- 积分 + 比例反馈 ---- */
    if (ex != 0.0f || ey != 0.0f || ez != 0.0f) {
        if (m->ki > 0.0f) {
            m->e_int_x += m->ki * ex * dt;
            m->e_int_y += m->ki * ey * dt;
            m->e_int_z += m->ki * ez * dt;
        }
        gx += m->kp * ex + m->e_int_x;
        gy += m->kp * ey + m->e_int_y;
        gz += m->kp * ez + m->e_int_z;
    }

    /* ---- 四元数积分 ---- */
    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;

    m->q0 = q0; m->q1 = q1; m->q2 = q2; m->q3 = q3;
    normalize_quat(m);
}

void mahony_get_quat(const mahony_t *m, float *q0, float *q1, float *q2, float *q3)
{
    if (m == NULL) return;
    if (q0) *q0 = m->q0;
    if (q1) *q1 = m->q1;
    if (q2) *q2 = m->q2;
    if (q3) *q3 = m->q3;
}

void mahony_get_euler(const mahony_t *m, float *roll, float *pitch, float *yaw)
{
    if (m == NULL) return;

    /* ZYX 内旋（机体→地球），常见 PX4/AP 约定 */
    float sinr_cosp = 2.0f * (m->q0 * m->q1 + m->q2 * m->q3);
    float cosr_cosp = 1.0f - 2.0f * (m->q1 * m->q1 + m->q2 * m->q2);
    float r = atan2f(sinr_cosp, cosr_cosp);

    float sinp = 2.0f * (m->q0 * m->q2 - m->q3 * m->q1);
    /* 钳位防止 |sinp| > 1（数值漂移时） */
    if (sinp >  1.0f) sinp =  1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    float p = asinf(sinp);

    float siny_cosp = 2.0f * (m->q0 * m->q3 + m->q1 * m->q2);
    float cosy_cosp = 1.0f - 2.0f * (m->q2 * m->q2 + m->q3 * m->q3);
    float y = atan2f(siny_cosp, cosy_cosp);

    if (roll)  *roll  = r;
    if (pitch) *pitch = p;
    if (yaw)   *yaw   = y;
}

/**
 * @file vector3.c
 * @brief vector3f_t + 24 种 rotate 实现
 * @details
 *  - vector3_rotate() 完全照搬 ArduPilot
 *    `libraries/AP_Math/vector3.cpp::Vector3<T>::rotate`，case 序列、
 *    浮点操作数与原版保持一致。
 *  - 平台无关：仅依赖 <math.h>。
 */
#include "vector3.h"

#include <math.h>

/* HALF_SQRT_2 = sqrt(2) / 2 = cos(45°) = sin(45°) */
#define HALF_SQRT_2  0.70710678118654752440f

/* ============================================================
 * 旋转（核心）
 * ============================================================ */

void vector3_rotate(vector3f_t *v, mw_rotation_t r)
{
    if (v == NULL) {
        return;
    }

    float tmp;
    switch (r) {
    case ROTATION_NONE:
        return;

    case ROTATION_YAW_45: {
        tmp = HALF_SQRT_2 * (v->x - v->y);
        v->y = HALF_SQRT_2 * (v->x + v->y);
        v->x = tmp;
        return;
    }
    case ROTATION_YAW_90: {
        tmp = v->x; v->x = -v->y; v->y = tmp;
        return;
    }
    case ROTATION_YAW_135: {
        tmp = -HALF_SQRT_2 * (v->x + v->y);
        v->y =  HALF_SQRT_2 * (v->x - v->y);
        v->x = tmp;
        return;
    }
    case ROTATION_YAW_180:
        v->x = -v->x; v->y = -v->y;
        return;

    case ROTATION_YAW_225: {
        tmp = HALF_SQRT_2 * (v->y - v->x);
        v->y = -HALF_SQRT_2 * (v->x + v->y);
        v->x = tmp;
        return;
    }
    case ROTATION_YAW_270: {
        tmp = v->x; v->x = v->y; v->y = -tmp;
        return;
    }
    case ROTATION_YAW_315: {
        tmp = HALF_SQRT_2 * (v->x + v->y);
        v->y = HALF_SQRT_2 * (v->y - v->x);
        v->x = tmp;
        return;
    }

    case ROTATION_ROLL_180: {
        v->y = -v->y; v->z = -v->z;
        return;
    }
    case ROTATION_ROLL_180_YAW_45: {
        tmp = HALF_SQRT_2 * (v->x + v->y);
        v->y = HALF_SQRT_2 * (v->x - v->y);
        v->x = tmp; v->z = -v->z;
        return;
    }
    case ROTATION_ROLL_180_YAW_90: {
        tmp = v->x; v->x = v->y; v->y = tmp; v->z = -v->z;
        return;
    }
    case ROTATION_ROLL_180_YAW_135: {
        tmp = HALF_SQRT_2 * (v->y - v->x);
        v->y = HALF_SQRT_2 * (v->y + v->x);
        v->x = tmp; v->z = -v->z;
        return;
    }
    case ROTATION_PITCH_180: {
        v->x = -v->x; v->z = -v->z;
        return;
    }
    case ROTATION_ROLL_180_YAW_225: {
        tmp = -HALF_SQRT_2 * (v->x + v->y);
        v->y =  HALF_SQRT_2 * (v->y - v->x);
        v->x = tmp; v->z = -v->z;
        return;
    }
    case ROTATION_ROLL_180_YAW_270: {
        tmp = v->x; v->x = -v->y; v->y = -tmp; v->z = -v->z;
        return;
    }
    case ROTATION_ROLL_180_YAW_315: {
        tmp =  HALF_SQRT_2 * (v->x - v->y);
        v->y = -HALF_SQRT_2 * (v->x + v->y);
        v->x = tmp; v->z = -v->z;
        return;
    }

    case ROTATION_ROLL_90: {
        tmp = v->z; v->z = v->y; v->y = -tmp;
        return;
    }
    case ROTATION_ROLL_90_YAW_45: {
        tmp = v->z; v->z = v->y; v->y = -tmp;
        tmp = HALF_SQRT_2 * (v->x - v->y);
        v->y = HALF_SQRT_2 * (v->x + v->y);
        v->x = tmp;
        return;
    }
    case ROTATION_ROLL_90_YAW_90: {
        tmp = v->z; v->z = v->y; v->y = -tmp;
        tmp = v->x; v->x = -v->y; v->y = tmp;
        return;
    }
    case ROTATION_ROLL_90_YAW_135: {
        tmp = v->z; v->z = v->y; v->y = -tmp;
        tmp = -HALF_SQRT_2 * (v->x + v->y);
        v->y =  HALF_SQRT_2 * (v->x - v->y);
        v->x = tmp;
        return;
    }
    case ROTATION_ROLL_270: {
        tmp = v->z; v->z = -v->y; v->y = tmp;
        return;
    }
    case ROTATION_ROLL_270_YAW_45: {
        tmp = v->z; v->z = -v->y; v->y = tmp;
        tmp = HALF_SQRT_2 * (v->x - v->y);
        v->y = HALF_SQRT_2 * (v->x + v->y);
        v->x = tmp;
        return;
    }
    case ROTATION_ROLL_270_YAW_90: {
        tmp = v->z; v->z = -v->y; v->y = tmp;
        tmp = v->x; v->x = -v->y; v->y = tmp;
        return;
    }
    case ROTATION_ROLL_270_YAW_135: {
        tmp = v->z; v->z = -v->y; v->y = tmp;
        tmp = -HALF_SQRT_2 * (v->x + v->y);
        v->y =  HALF_SQRT_2 * (v->x - v->y);
        v->x = tmp;
        return;
    }

    case ROTATION_PITCH_90: {
        tmp = v->z; v->z = -v->x; v->x = tmp;
        return;
    }
    case ROTATION_PITCH_270: {
        tmp = v->z; v->z = v->x; v->x = -tmp;
        return;
    }

    default:
        /* 越界 / 24 种之外的 composite rotation 暂不实现
         * (ArduPilot 完整 36 种里包含 PITCH_315/ROLL_45 等，矩阵旋转由 Matrix3 处理)。
         * 越界枚举落到这里，保持原值不破坏调用方数据。 */
        return;
    }
}

void vector3_rotate_inverse(vector3f_t *v, mw_rotation_t r)
{
    if (v == NULL) {
        return;
    }
    /* 思路：对三个单位基向量分别 rotate(r)，组成 R；R^T * v = inverse */
    vector3f_t ex = VEC3F(1.0f, 0.0f, 0.0f);
    vector3f_t ey = VEC3F(0.0f, 1.0f, 0.0f);
    vector3f_t ez = VEC3F(0.0f, 0.0f, 1.0f);
    vector3_rotate(&ex, r);
    vector3_rotate(&ey, r);
    vector3_rotate(&ez, r);

    const float x = v->x, y = v->y, z = v->z;
    v->x = ex.x * x + ey.x * y + ez.x * z;
    v->y = ex.y * x + ey.y * y + ez.y * z;
    v->z = ex.z * x + ey.z * y + ez.z * z;
}

/* ============================================================
 * 基础运算
 * ============================================================ */

vector3f_t vec3_cross(const vector3f_t *a, const vector3f_t *b)
{
    vector3f_t r;
    r.x = a->y * b->z - a->z * b->y;
    r.y = a->z * b->x - a->x * b->z;
    r.z = a->x * b->y - a->y * b->x;
    return r;
}

float vec3_dot(const vector3f_t *a, const vector3f_t *b)
{
    return a->x * b->x + a->y * b->y + a->z * b->z;
}

vector3f_t vec3_add(vector3f_t a, vector3f_t b)
{
    return VEC3F(a.x + b.x, a.y + b.y, a.z + b.z);
}

vector3f_t vec3_sub(vector3f_t a, vector3f_t b)
{
    return VEC3F(a.x - b.x, a.y - b.y, a.z - b.z);
}

vector3f_t vec3_scaled(vector3f_t v, float k)
{
    return VEC3F(v.x * k, v.y * k, v.z * k);
}

float vec3_norm(const vector3f_t *v)
{
    return sqrtf(v->x * v->x + v->y * v->y + v->z * v->z);
}

void vec3_negate(vector3f_t *v)
{
    v->x = -v->x;
    v->y = -v->y;
    v->z = -v->z;
}

void vec3_add_scalar(vector3f_t *v, float k)
{
    v->x += k;
    v->y += k;
    v->z += k;
}

void vec3_scale(vector3f_t *v, float k)
{
    v->x *= k;
    v->y *= k;
    v->z *= k;
}

bool vec3_is_nan(const vector3f_t *v)
{
    return isnan(v->x) || isnan(v->y) || isnan(v->z);
}

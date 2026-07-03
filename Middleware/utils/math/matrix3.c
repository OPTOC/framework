/**
 * @file matrix3.c
 * @brief 3x3 矩阵工具实现
 */
#include "matrix3.h"

#include <string.h>

void mat3_copy(float dst[3][3], const float src[3][3])
{
    memcpy(dst, src, sizeof(float) * 9U);
}

void mat3_skew_from_vec(float skew[3][3], vector3f_t v)
{
    skew[0][0] = 0.0f;  skew[0][1] = -v.z;  skew[0][2] = v.y;
    skew[1][0] = v.z;   skew[1][1] = 0.0f;  skew[1][2] = -v.x;
    skew[2][0] = -v.y;  skew[2][1] = v.x;   skew[2][2] = 0.0f;
}

vector3f_t mat3_mul_vec(const float m[3][3], vector3f_t v)
{
    return VEC3F(m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
                 m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                 m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z);
}

vector3f_t mat3_transpose_mul_vec(const float m[3][3], vector3f_t v)
{
    return VEC3F(m[0][0] * v.x + m[1][0] * v.y + m[2][0] * v.z,
                 m[0][1] * v.x + m[1][1] * v.y + m[2][1] * v.z,
                 m[0][2] * v.x + m[1][2] * v.y + m[2][2] * v.z);
}

/**
 * @file matrix3.h
 * @brief 3x3 矩阵工具
 */
#ifndef MW_MATRIX3_H
#define MW_MATRIX3_H

#include "vector3.h"

#ifdef __cplusplus
extern "C" {
#endif

void mat3_copy(float dst[3][3], const float src[3][3]);             /* 复制 3x3 矩阵 */
void mat3_skew_from_vec(float skew[3][3], vector3f_t v);            /* 向量转反对称矩阵 */
vector3f_t mat3_mul_vec(const float m[3][3], vector3f_t v);         /* 矩阵乘向量 */
vector3f_t mat3_transpose_mul_vec(const float m[3][3], vector3f_t v); /* 矩阵转置乘向量 */

#ifdef __cplusplus
}
#endif

#endif /* MW_MATRIX3_H */

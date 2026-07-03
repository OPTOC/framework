/**
 * @file math_utils.h
 * @brief 通用数学辅助函数
 */
#ifndef MW_MATH_UTILS_H
#define MW_MATH_UTILS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MW_MATH_DEG2RAD  0.01745329251994329577f  /* deg -> rad */
#define MW_MATH_RAD2DEG  57.29577951308232087680f /* rad -> deg */

float mw_math_constrain_float(float v, float min_v, float max_v); /* 限幅到 [min_v, max_v] */
bool mw_math_isfinite(float v);                                   /* float 有限性检查 */

#ifdef __cplusplus
}
#endif

#endif /* MW_MATH_UTILS_H */

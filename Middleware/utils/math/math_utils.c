/**
 * @file math_utils.c
 * @brief 通用数学辅助函数实现
 */
#include "math_utils.h"

#include <math.h>

float mw_math_constrain_float(float v, float min_v, float max_v)
{
    if (v < min_v) {
        return min_v;
    }
    if (v > max_v) {
        return max_v;
    }
    return v;
}

bool mw_math_isfinite(float v)
{
    return isfinite(v);
}

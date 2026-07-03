/**
 * @file vector3.h
 * @brief Middleware 数学库 - 3D 向量（float）
 * @details
 *  - 移植自 ArduPilot `libraries/AP_Math/vector3.{h,cpp}`，改写为 C 风格：
 *      * 类型：`vector3f_t` = `{float x, y, z}`（C 风格 POD，零依赖）
 *      * 核心：vector3_rotate() 24 种 case 与 ArduPilot 一一对应（最少浮点操作）
 *  - 平台无关，零外部依赖（仅 <math.h> 用于 sqrt / sinf / cosf）。
 *  - 位置：middleware/utils/math/（utils 模块不得依赖 BSP/OS，符合
 *    requirements.md §四）。
 *
 * @see reference/ardupilot/libraries/AP_Math/vector3.cpp::Vector3<T>::rotate
 */
#ifndef MW_VECTOR3_H
#define MW_VECTOR3_H

#include <math.h>
#include <stdbool.h>
#include "rotation.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 类型
 * ============================================================ */

/**
 * @brief 3 维 float 向量
 * @note  与 ArduPilot Vector3f 布局一致（x,y,z 三个 float）。
 *        直接用 `{a, b, c}` 字面量初始化即可。
 */
typedef struct {
    float x;
    float y;
    float z;
} vector3f_t;

typedef vector3f_t vec3f;   /* 短别名，方便栈上使用 */

/* ============================================================
 * 旋转（核心 API）
 * ============================================================ */

/**
 * @brief 就地旋转向量
 * @details 把 IMU 物理坐标系下的 v 旋转为机体坐标系下的 v'。
 *          内部对每种 rotation 用最少浮点操作完成。
 * @param v [in,out] 待旋转向量
 * @param r 旋转类型
 */
void vector3_rotate(vector3f_t *v, mw_rotation_t r);

/**
 * @brief 就地反向旋转
 * @details 把机体坐标系下的 v 旋转回 IMU 物理坐标系。
 *          实现：用单位基向量 (1,0,0)/(0,1,0)/(0,0,1) 各做一次
 *          vector3_rotate 拼出旋转矩阵的转置，再乘以 v。
 *          与 ArduPilot Vector3::rotate_inverse 一致。
 * @param v [in,out] 待反向旋转向量
 * @param r 旋转类型
 */
void vector3_rotate_inverse(vector3f_t *v, mw_rotation_t r);

/* ============================================================
 * 基础运算（API 风格：值返回或传指针）
 * ============================================================ */

/** @brief a × b（叉积） */
vector3f_t vec3_cross(const vector3f_t *a, const vector3f_t *b);

/** @brief a · b（点积） */
float vec3_dot(const vector3f_t *a, const vector3f_t *b);

/** @brief a + b */
vector3f_t vec3_add(vector3f_t a, vector3f_t b);

/** @brief a - b */
vector3f_t vec3_sub(vector3f_t a, vector3f_t b);

/** @brief v * k */
vector3f_t vec3_scaled(vector3f_t v, float k);

/** @brief ||v||₂（L2 范数） */
float vec3_norm(const vector3f_t *v);

/** @brief -v（取负，原地） */
void vec3_negate(vector3f_t *v);

/** @brief v += k（标量加，原地） */
void vec3_add_scalar(vector3f_t *v, float k);

/** @brief v *= k（标量乘，原地） */
void vec3_scale(vector3f_t *v, float k);

/** @brief 任意分量是 NaN 返回 true */
bool vec3_is_nan(const vector3f_t *v);

/* ============================================================
 * 内联便捷宏
 * ============================================================ */

/** @brief 构造字面量 */
#define VEC3F(x_, y_, z_)  ((vector3f_t){(x_), (y_), (z_)})

#ifdef __cplusplus
}
#endif

#endif /* MW_VECTOR3_H */

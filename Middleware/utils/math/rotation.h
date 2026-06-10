/**
 * @file rotation.h
 * @brief Middleware 数学库 - 旋转枚举（24 种标准方向 + 哨兵）
 * @details
 *  - 完全对齐 ArduPilot `libraries/AP_Math/rotation.h` 的 24 种 Rotation
 *    枚举（24 种 = 6 面 × 4 yaw + pitch 90/270/180）。
 *  - 语义：把"IMU 物理坐标系"下的向量 v 旋转为"机体坐标系"下的 v'。
 *    例如 `ROTATION_YAW_90` 表示 IMU 板相对机体绕 Z 顺时针 90° 安装。
 *  - 平台无关，零依赖。
 *  - 位置：middleware/utils/math/（utils 模块不得依赖 BSP/OS，符合
 *    requirements.md §四）。
 *
 * @see reference/ardupilot/libraries/AP_Math/vector3.cpp::Vector3<T>::rotate
 */
#ifndef MW_ROTATION_H
#define MW_ROTATION_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 旋转枚举
 * ============================================================ */

/**
 * @brief 24 种标准机体方向旋转
 * @details 命名规则：`ROTATION_<轴>_<角度>[_YAW_<角度>]`
 *          - ROLL：绕 X 轴
 *          - PITCH：绕 Y 轴
 *          - YAW：绕 Z 轴
 *          - 多重变换按"先 ROLL/PITCH，后 YAW"理解
 * @note  与 ArduPilot/PX4/INAV 的 `SENS_BOARD_ROT` 参数语义一致。
 */
typedef enum {
    ROTATION_NONE              = 0,    /* 不旋转（IMU 坐标系 == 机体坐标系） */
    ROTATION_YAW_45            = 1,    /* 绕 Z  +45° */
    ROTATION_YAW_90            = 2,    /* 绕 Z  +90° */
    ROTATION_YAW_135           = 3,    /* 绕 Z +135° */
    ROTATION_YAW_180           = 4,    /* 绕 Z +180° */
    ROTATION_YAW_225           = 5,    /* 绕 Z +225° */
    ROTATION_YAW_270           = 6,    /* 绕 Z +270°（即 -90°） */
    ROTATION_YAW_315           = 7,    /* 绕 Z +315°（即 -45°） */
    ROTATION_ROLL_180          = 8,    /* 绕 X +180° */
    ROTATION_ROLL_180_YAW_45   = 9,
    ROTATION_ROLL_180_YAW_90   = 10,
    ROTATION_ROLL_180_YAW_135  = 11,
    ROTATION_PITCH_180         = 12,   /* 绕 Y +180°（特殊：axis 翻转） */
    ROTATION_ROLL_180_YAW_225  = 13,
    ROTATION_ROLL_180_YAW_270  = 14,
    ROTATION_ROLL_180_YAW_315  = 15,
    ROTATION_ROLL_90           = 16,   /* 绕 X +90° */
    ROTATION_ROLL_90_YAW_45    = 17,
    ROTATION_ROLL_90_YAW_90    = 18,
    ROTATION_ROLL_90_YAW_135   = 19,
    ROTATION_ROLL_270          = 20,   /* 绕 X +270°（即 -90°） */
    ROTATION_ROLL_270_YAW_45   = 21,
    ROTATION_ROLL_270_YAW_90   = 22,
    ROTATION_ROLL_270_YAW_135  = 23,
    ROTATION_PITCH_90          = 24,   /* 绕 Y +90° */
    ROTATION_PITCH_270         = 25,   /* 绕 Y +270°（即 -90°） */
    ROTATION_MAX               = 26,   /* 哨兵：用于范围检查 */
} mw_rotation_t;

/* ============================================================
 * 公共 API
 * ============================================================ */

/**
 * @brief 获取旋转枚举的字符串名称
 * @param r 旋转枚举值
 * @return 静态字符串（如 "YAW_90"）；r 越界时返回 "INVALID"
 */
const char *mw_rotation_name(mw_rotation_t r);

/**
 * @brief 范围检查辅助宏
 */
#define MW_ROTATION_IS_VALID(r)  ((r) >= ROTATION_NONE && (r) < ROTATION_MAX)

#ifdef __cplusplus
}
#endif

#endif /* MW_ROTATION_H */

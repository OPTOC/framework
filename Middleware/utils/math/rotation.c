/**
 * @file rotation.c
 * @brief 旋转枚举的名称表（调试 / 日志用）
 * @details 平台无关，零外部依赖。
 */
#include "rotation.h"

/* ============================================================
 * 名称表
 * ============================================================ */

static const char *const s_rotation_names[ROTATION_MAX] = {
    [ROTATION_NONE]              = "NONE",
    [ROTATION_YAW_45]            = "YAW_45",
    [ROTATION_YAW_90]            = "YAW_90",
    [ROTATION_YAW_135]           = "YAW_135",
    [ROTATION_YAW_180]           = "YAW_180",
    [ROTATION_YAW_225]           = "YAW_225",
    [ROTATION_YAW_270]           = "YAW_270",
    [ROTATION_YAW_315]           = "YAW_315",
    [ROTATION_ROLL_180]          = "ROLL_180",
    [ROTATION_ROLL_180_YAW_45]   = "ROLL_180_YAW_45",
    [ROTATION_ROLL_180_YAW_90]   = "ROLL_180_YAW_90",
    [ROTATION_ROLL_180_YAW_135]  = "ROLL_180_YAW_135",
    [ROTATION_PITCH_180]         = "PITCH_180",
    [ROTATION_ROLL_180_YAW_225]  = "ROLL_180_YAW_225",
    [ROTATION_ROLL_180_YAW_270]  = "ROLL_180_YAW_270",
    [ROTATION_ROLL_180_YAW_315]  = "ROLL_180_YAW_315",
    [ROTATION_ROLL_90]           = "ROLL_90",
    [ROTATION_ROLL_90_YAW_45]    = "ROLL_90_YAW_45",
    [ROTATION_ROLL_90_YAW_90]    = "ROLL_90_YAW_90",
    [ROTATION_ROLL_90_YAW_135]   = "ROLL_90_YAW_135",
    [ROTATION_ROLL_270]          = "ROLL_270",
    [ROTATION_ROLL_270_YAW_45]   = "ROLL_270_YAW_45",
    [ROTATION_ROLL_270_YAW_90]   = "ROLL_270_YAW_90",
    [ROTATION_ROLL_270_YAW_135]  = "ROLL_270_YAW_135",
    [ROTATION_PITCH_90]          = "PITCH_90",
    [ROTATION_PITCH_270]         = "PITCH_270",
};

const char *mw_rotation_name(mw_rotation_t r)
{
    if (!MW_ROTATION_IS_VALID(r)) {
        return "INVALID";
    }
    return s_rotation_names[r];
}

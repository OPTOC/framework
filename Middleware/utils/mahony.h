/**
 * @file mahony.h
 * @brief Mahony 互补滤波姿态解算（纯算法，无 BSP/OS 依赖）
 * @details
 *  - 算法来源：Mahony et al. "Nonlinear Complementary Filters on the Special
 *    Orthogonal Group" (IEEE Trans. Automatic Control, 2008)。
 *  - 支持 6 轴（陀螺仪 + 加速度计）和 9 轴（额外叠加磁力计 yaw 修正）。
 *  - 输出单位：四元数（机体→地球），欧拉角 roll/pitch/yaw（rad，可选 °）。
 *  - 100% 平台无关：仅依赖 <math.h> 与 <stdint.h>，可单元测试。
 *  - 位置：middleware/utils/（utils 模块不得依赖 BSP/OS，符合 requirements.md §四）。
 *
 * @par 约定
 *  - 坐标系：NED（北-东-地）或 ENU 由调用方选择；本模块输出"地球→机体"四元数
 *    的转置（机体→地球）。姿态融合后通过 attitude 层映射到具体坐标。
 *  - 角度单位：陀螺输入必须是 **rad/s**；调用方负责 °/s → rad/s。
 *  - 数值范围：四元数 q0 是 w 分量（标量），q1/q2/q3 是 i/j/k（向量）。
 */
#ifndef MW_MAHONY_H
#define MW_MAHONY_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 默认参数
 * ============================================================ */

/**
 * @brief 默认比例增益 Kp
 * @details 越大越信任加速度计（响应快，但易受振动干扰）；越小越信任陀螺（平滑但漂移大）。
 *          室内/室外通用经验值：0.5 ~ 2.0。
 */
#define MAHONY_DEFAULT_KP    0.5f

/**
 * @brief 默认积分增益 Ki
 * @details 陀螺零偏估计收敛速度。Ki=0 → 纯比例（无偏修正）。
 *          经验值：0.01 ~ 0.1。
 */
#define MAHONY_DEFAULT_KI    0.0f

/* ============================================================
 * 上下文
 * ============================================================ */

/**
 * @brief Mahony 滤波器上下文
 * @note  静态分配，零初始化即可启动。
 */
typedef struct {
    /* 四元数 (q0=w, q1=x, q2=y, q3=z) */
    float q0;
    float q1;
    float q2;
    float q3;

    /* 积分误差累计（陀螺零偏估计） */
    float e_int_x;
    float e_int_y;
    float e_int_z;

    /* 增益 */
    float kp;
    float ki;

    /* 状态 */
    bool   initialized;
} mahony_t;

/* ============================================================
 * 公共 API
 * ============================================================ */

/**
 * @brief 初始化 Mahony 滤波器（四元数归一化为单位四元数）
 * @param m       上下文
 * @param kp      比例增益（< 0 → 用 MAHONY_DEFAULT_KP）
 * @param ki      积分增益（< 0 → 用 MAHONY_DEFAULT_KI）
 */
void mahony_init(mahony_t *m, float kp, float ki);

/**
 * @brief 复位四元数为单位四元数（保持积分项与增益）
 * @details 用于静止启动时让姿态从"假设水平"开始。
 */
void mahony_reset(mahony_t *m);

/**
 * @brief 单步更新（6 轴：陀螺 + 加速度）
 * @param m   上下文
 * @param gx  陀螺 X 轴角速度（**rad/s**）
 * @param gy  陀螺 Y 轴角速度（**rad/s**）
 * @param gz  陀螺 Z 轴角速度（**rad/s**）
 * @param ax  加速度 X（任意单位，仅方向被使用）
 * @param ay  加速度 Y
 * @param az  加速度 Z
 * @param dt  积分步长（**秒**）
 *
 * @note 加速度幅值过小（自由落体/失重）时自动跳过加速度修正，保留陀螺积分。
 */
void mahony_update_6(mahony_t *m,
                    float gx, float gy, float gz,
                    float ax, float ay, float az,
                    float dt);

/**
 * @brief 单步更新（9 轴：陀螺 + 加速度 + 磁力计）
 * @param m   上下文
 * @param gx  陀螺 X（rad/s）
 * @param gy  陀螺 Y（rad/s）
 * @param gz  陀螺 Z（rad/s）
 * @param ax  加速度 X
 * @param ay  加速度 Y
 * @param az  加速度 Z
 * @param mx  磁力计 X
 * @param my  磁力计 Y
 * @param mz  磁力计 Z
 * @param dt  积分步长（秒）
 */
void mahony_update_9(mahony_t *m,
                    float gx, float gy, float gz,
                    float ax, float ay, float az,
                    float mx, float my, float mz,
                    float dt);

/**
 * @brief 获取四元数（机体→地球）
 * @param m   上下文
 * @param q0  [out] w 分量（可为 NULL）
 * @param q1  [out] x 分量（可为 NULL）
 * @param q2  [out] y 分量（可为 NULL）
 * @param q3  [out] z 分量（可为 NULL）
 */
void mahony_get_quat(const mahony_t *m, float *q0, float *q1, float *q2, float *q3);

/**
 * @brief 获取欧拉角（ZYX 顺序，**弧度**）
 * @param m     上下文
 * @param roll  [out] 横滚（绕 X）弧度
 * @param pitch [out] 俯仰（绕 Y）弧度
 * @param yaw   [out] 偏航（绕 Z）弧度
 *
 * @note roll ∈ [-π, π]，pitch ∈ [-π/2, π/2]，yaw ∈ [-π, π]
 */
void mahony_get_euler(const mahony_t *m, float *roll, float *pitch, float *yaw);

#ifdef __cplusplus
}
#endif

#endif /* MW_MAHONY_H */

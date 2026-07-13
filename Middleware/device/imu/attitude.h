/**
 * @file attitude.h
 * @brief Middleware/device/imu/attitude.h
 *        姿态解算服务（封装 Mahony，对 APP 提供 mw_attitude_* 接口）
 * @details
 *  - 这是 middleware 层"姿态"服务的对外门面。Mahony 算法本身在
 *    middleware/utils/mahony.c，本服务把：
 *      * 量程 → rad/s/g 转换
 *      * 滤波参数（Kp/Ki）默认值
 *      * 最新姿态缓存
 *      * 物理单位（°）换算
 *    全部收敛到 APP 不必关心的细节。
 *  - 平台无关：不调用 BSP，不调用 OS（线程安全由调用方保证）。
 *  - 调用方约定：单生产者（IMU 线程）写，多消费者（控制/遥测）读。
 *    短临界区用 __LDREXB/__STREXB 不可重入实现 → 简单禁用中断 1~2us。
 *    对 32-bit 读写，ARM Cortex-M4 单条 ldr/str 已经是原子，所以无需关中断。
 */
#ifndef MW_ATTITUDE_H
#define MW_ATTITUDE_H

#include <stdint.h>
#include <stdbool.h>

/* 引入旋转枚举，方便外部配置 */
#include "math/rotation.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 物理常量
 * ============================================================ */

#define MW_DEG2RAD    0.01745329251994329577f
#define MW_RAD2DEG   57.29577951308232087680f

/**
 * @brief 姿态线程安全快照
 * @details 用于跨线程一次性读取 Mahony 缓存，保证欧拉角和四元数来自同一次更新。
 */
typedef struct {
    float roll;         /* rad */
    float pitch;        /* rad */
    float yaw;          /* rad */
    float q0;           /* w */
    float q1;           /* x */
    float q2;           /* y */
    float q3;           /* z */
    bool initialized;   /* 至少完成过一次 update */
} mw_attitude_snapshot_t;

/* ============================================================
 * API
 * ============================================================ */

/**
 * @brief 初始化姿态服务（设置默认 Kp/Ki，重置四元数为单位元）
 * @return APP_OK
 */
int mw_attitude_init(void);

/**
 * @brief 复位四元数（保持增益）
 */
void mw_attitude_reset(void);

/**
 * @brief 喂入一帧 IMU 原始数据并完成一步姿态解算
 * @param gx_raw  陀螺 X 原始 LSB（16-bit 有符号）
 * @param gy_raw  陀螺 Y
 * @param gz_raw  陀螺 Z
 * @param ax_raw  加速度 X 原始 LSB
 * @param ay_raw  加速度 Y
 * @param az_raw  加速度 Z
 * @param fs_gyro 陀螺满量程（°/s），如 2000
 * @param fs_accel 加速度满量程（g），如 16
 * @param dt_s    积分步长（秒），如 0.004f（250Hz）
 */
void mw_attitude_update_raw(int16_t gx_raw, int16_t gy_raw, int16_t gz_raw,
                            int16_t ax_raw, int16_t ay_raw, int16_t az_raw,
                            uint16_t fs_gyro, uint16_t fs_accel,
                            float dt_s);

/**
 * @brief 喂入已转换为物理量的数据（角速度 rad/s + 加速度 g）
 */
void mw_attitude_update(float gx_rad, float gy_rad, float gz_rad,
                        float ax_g,   float ay_g,   float az_g,
                        float dt_s);

/**
 * @brief 喂入物理量并执行 9 轴姿态解算（陀螺 rad/s + 加速度 g + 机体系磁场）
 * @details 磁场应由 APP 先完成磁力计校准和 BSP_MAG_ROTATION 旋转。
 *          本接口不读取 I2C，也不访问磁力计参数，只做纯姿态融合和快照发布。
 */
void mw_attitude_update9(float gx_rad, float gy_rad, float gz_rad,
                         float ax_g,   float ay_g,   float az_g,
                         float mx_ut,  float my_ut,  float mz_ut,
                         float dt_s);

/**
 * @brief 获取最新欧拉角（**弧度**）
 * @param roll  [out] 横滚（绕 X）可为 NULL
 * @param pitch [out] 俯仰（绕 Y）可为 NULL
 * @param yaw   [out] 偏航（绕 Z）可为 NULL
 */
/* 内部通过 mw_attitude_get_snapshot() 读取，保证 roll/pitch/yaw 属于同一次更新。 */
void mw_attitude_get_euler(float *roll, float *pitch, float *yaw);

/**
 * @brief 获取最新欧拉角（**度**）
 */
/* 角度制包装接口；如果调用方还需要四元数，应直接读取 snapshot 避免重复取样时刻不同。 */
void mw_attitude_get_euler_deg(float *roll_deg, float *pitch_deg, float *yaw_deg);

/**
 * @brief 获取最新四元数 (q0=w, q1=x, q2=y, q3=z)
 */
/* 内部通过快照读取，保证四个四元数字段来自同一次 Mahony 姿态更新。 */
void mw_attitude_get_quat(float *q0, float *q1, float *q2, float *q3);

/**
 * @brief 读取当前姿态的一致性快照
 * @param out [out] 姿态快照
 * @return true 表示姿态已经初始化，false 表示还没有完成过 update
 */
/* 推荐给跨线程、多字段调用点使用，例如磁力计倾斜补偿和日志打印。 */
bool mw_attitude_get_snapshot(mw_attitude_snapshot_t *out);

/**
 * @brief 是否已经过至少一次 update
 */
bool mw_attitude_is_initialized(void);

/* ============================================================
 * IMU 安装方向旋转
 * ============================================================ */

/**
 * @brief 设置 IMU → 机体的坐标轴旋转
 * @details 24 种标准方向（与 ArduPilot/PX4 SENS_BOARD_ROT 一致）。
 *          后续所有 mw_attitude_update_raw 调用都会先把 6 个 raw
 *          分量按此方向做 axis remap，再做 LSB→物理量转换。
 *
 * @param r 旋转类型（越界值被忽略）
 *
 * @par 线程安全
 *  单生产者（IMU 线程）调用 set，其他线程只读 get。简单赋值在
 *  ARM Cortex-M4 上对 32-bit 枚举是原子的，无需关中断。
 */
void mw_attitude_set_rotation(mw_rotation_t r);

/**
 * @brief 获取当前旋转配置
 * @return 当前 rotation
 */
mw_rotation_t mw_attitude_get_rotation(void);

#ifdef __cplusplus
}
#endif

#endif /* MW_ATTITUDE_H */

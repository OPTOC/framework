/**
 * @file app_imu_param.h
 * @brief APP - IMU 标定校准参数（陀螺仪 + 加速度计，各 9 个，共 18 个）
 *
 * @par 参数定义（每个传感器 9 个 float，单位见下）
 *
 *  陀螺仪 (gyro)
 *  ─────────────
 *    gyro_offset[3]  零偏（°/s）            标称 0
 *    gyro_scale[3]   灵敏度修正（无量纲）     标称 1.0
 *    gyro_cross[3]   非对角项 / 交叉耦合      标称 0
 *
 *  加速度计 (accel)
 *  ─────────────
 *    accel_offset[3] 零偏（g）              标称 0
 *    accel_scale[3]  灵敏度修正（无量纲）     标称 1.0
 *    accel_cross[3]  非对角项 / 交叉耦合      标称 0
 *
 *  共计 18 个 float = 72 字节。
 *
 * @par 校准模型
 *  设传感器原始物理量为 raw (3×1)，则校准后为
 *  @verbatim
 *      out = S × (raw + offset)
 *      其中 S = | scale_x  cross_z  cross_y |
 *              | cross_z  scale_y  cross_x |
 *              | cross_y  cross_x  scale_z |
 *  @endverbatim
 *  cross 三元素表示 3 个非对角项（绕 X/Y/Z 的小偏角对应的耦合），实际工程中
 *  常省略。上电默认 offset=0, scale=1, cross=0 时即"原始数据直通"。
 *
 * @par 与 Flash 的关系
 *  本模块通过 app_imu_param_register() 把结构注册到参数管理器
 *  （mw_param_register），加载/保存由 app_param_init_and_load() /
 *  app_param_save() 统一触发。
 *
 * @par 添加新参数的示例
 *  参考本文件 + app_imu_param.c：定义结构、写默认值回调、调
 *  app_imu_param_init() 注册即可。
 */
#ifndef APP_IMU_PARAM_H
#define APP_IMU_PARAM_H

#include "app.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 校准参数结构（持久化布局，调整后请同步把 version +1）
 * ============================================================ */

/**
 * @brief IMU 校准参数（陀螺 + 加速度计），完整 18 个 float
 */
typedef struct {
    /* 陀螺仪 9 个参数 */
    float gyro_offset[3];   /**< °/s,    standoff 0 */
    float gyro_scale[3];    /**< 无量纲, standoff 1.0 */
    float gyro_cross[3];    /**< 无量纲, standoff 0 */
    /* 加速度计 9 个参数 */
    float accel_offset[3];  /**< g */
    float accel_scale[3];
    float accel_cross[3];
} app_imu_calib_t;

/**
 * @brief IMU 校准参数结构版本（结构布局调整时 +1）
 *
 * @note Flash 中保存的 version 不匹配时该 group 会自动回退默认值（避免脏数据）。
 */
#define APP_IMU_CALIB_VERSION   1

/* ============================================================
 * API
 * ============================================================ */

/**
 * @brief 注册 IMU 校准参数 group
 * @return 0=OK, 负数=失败（见 mw_param_ret_t）
 * @note   必须在 mw_param_load_all() 之前调用（通常由 app_param_init_and_load() 统一调用）。
 */
int app_imu_param_register(void);

/**
 * @brief 获取当前 IMU 校准（只读指针；不要修改后跳过 save）
 */
const app_imu_calib_t *app_imu_param_get(void);

/**
 * @brief 获取可写 IMU 校准（业务校准完成后写入，然后调 mw_param_save_all）
 */
app_imu_calib_t *app_imu_param_get_mut(void);

/**
 * @brief 把 IMU 校准恢复为出厂默认（仅 RAM；如需持久化请再调 save）
 */
void app_imu_param_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_IMU_PARAM_H */

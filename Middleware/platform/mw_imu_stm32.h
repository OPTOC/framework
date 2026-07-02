/**
 * @file mw_imu_stm32.h
 * @brief Middleware 层 IMU 设备 STM32 平台实现
 * @details 实例化 ICM-42688 设备并提供 mw_get_imu 等接口给 APP。
 */
#ifndef MW_IMU_STM32_H
#define MW_IMU_STM32_H

#include "mw.h"

/**
 * @brief 内部接口：返回 IMU 设备句柄（被 mw_stm32.c 转发）
 */
mw_imu_dev_t mw_imu_get_dev_internal(void);

/**
 * @brief IMU 平台层初始化（创建 ICM-42688 设备并 init）
 */
void mw_imu_stm32_init(void);

#endif /* MW_IMU_STM32_H */

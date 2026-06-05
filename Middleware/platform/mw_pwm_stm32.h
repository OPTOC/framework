/**
 * @file mw_pwm_stm32.h
 * @brief Middleware 层 PWM 设备 STM32 平台声明
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 */
#ifndef MW_PWM_STM32_H
#define MW_PWM_STM32_H

#include "mw.h"

/* ============================================================
 * 设备获取接口
 * ============================================================ */

/**
 * @brief 获取电机 PWM 设备
 * @return PWM 设备句柄
 */
mw_pwm_dev_t mw_pwm_get_motor(void);

/**
 * @brief 获取舵机 PWM 设备
 * @return PWM 设备句柄
 */
mw_pwm_dev_t mw_pwm_get_servo(void);

/* ============================================================
 * 初始化
 * ============================================================ */

/**
 * @brief PWM 设备初始化
 */
void mw_pwm_stm32_init(void);

#endif /* MW_PWM_STM32_H */
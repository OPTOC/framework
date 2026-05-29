/**
 * @file mw_gpio_stm32.h
 * @brief Middleware 层 GPIO 设备 STM32 平台声明
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 */
#ifndef MW_GPIO_STM32_H
#define MW_GPIO_STM32_H

#include "mw.h"

/* ============================================================
 * 设备获取接口
 * ============================================================ */

/**
 * @brief 获取 LED 状态设备
 * @return LED 设备句柄
 */
mw_dev_t mw_gpio_get_led_status(void);

/**
 * @brief 获取错误 LED 设备
 * @return LED 设备句柄
 */
mw_dev_t mw_gpio_get_led_error(void);

/**
 * @brief 获取用户按键设备
 * @return 按键设备句柄
 */
mw_dev_t mw_gpio_get_btn_user(void);

/* ============================================================
 * 初始化
 * ============================================================ */

/**
 * @brief GPIO 设备初始化
 */
void mw_gpio_stm32_init(void);

#endif /* MW_GPIO_STM32_H */
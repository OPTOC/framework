/**
 * @file bsp_gpio_board.h
 * @brief BSP 板级 GPIO 设备声明
 * @details 板级 GPIO 设备声明
 */
#ifndef BSP_GPIO_BOARD_H
#define BSP_GPIO_BOARD_H

#include "bsp_gpio.h"

/* ============================================================
 * 板级设备声明
 * ============================================================ */

/* LED 设备 */
extern bsp_gpio_dev led_status_dev;
extern bsp_gpio_dev led_error_dev;

/* 按键设备 */
extern bsp_gpio_dev btn_user_dev;

/* ============================================================
 * 设备获取接口
 * ============================================================ */

/**
 * @brief 获取状态 LED 设备
 * @return GPIO 设备句柄
 */
bsp_gpio_dev bsp_board_get_led_status(void);

/**
 * @brief 获取错误 LED 设备
 * @return GPIO 设备句柄
 */
bsp_gpio_dev bsp_board_get_led_error(void);

/**
 * @brief 获取用户按键设备
 * @return GPIO 设备句柄
 */
bsp_gpio_dev bsp_board_get_btn_user(void);

/**
 * @brief 板级 GPIO 初始化
 * @return 成功返回 BSP_OK
 */
bsp_ret_t bsp_gpio_board_init(void);

#endif /* BSP_GPIO_BOARD_H */
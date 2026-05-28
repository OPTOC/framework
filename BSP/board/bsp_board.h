/**
 * @file bsp_board.h
 * @brief BSP 板级初始化接口
 * @details 板级初始化入口和设备声明
 */
#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include "bsp_gpio.h"
#include "bsp_uart.h"
#include "bsp_ret.h"

/* ============================================================
 * 板级设备声明
 * ============================================================ */

/* LED 设备 */
extern bsp_gpio_dev led_status_dev;
extern bsp_gpio_dev led_error_dev;

/* 按键设备 */
extern bsp_gpio_dev btn_user_dev;

/* 调试串口设备 */
extern bsp_uart_dev uart_debug_dev;

/* UART2 设备 */
extern bsp_uart_dev uart2_dev;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 板级初始化入口
 * @details 按正确顺序初始化所有 BSP 外设
 */
bsp_ret_t bsp_board_init(void);

/**
 * @brief 获取调试串口设备
 * @return UART 设备句柄
 */
bsp_uart_dev bsp_board_get_debug_uart(void);

/**
 * @brief 获取 UART2 设备
 * @return UART 设备句柄
 */
bsp_uart_dev bsp_board_get_uart2(void);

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

#endif /* BSP_BOARD_H */

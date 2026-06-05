/**
 * @file bsp_board.h
 * @brief BSP 板级初始化入口
 * @details 板级初始化入口声明
 */
#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include "bsp_ret.h"
#include "bsp_gpio_board.h"
#include "bsp_uart_board.h"
#include "bsp_pwm_board.h"
#include "bsp_adc_board.h"
#include "bsp_i2c_board.h"
#include "bsp_spi_board.h"

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 板级初始化入口
 * @details 按正确顺序初始化所有 BSP 外设
 */
bsp_ret_t bsp_board_init(void);

#endif /* BSP_BOARD_H */
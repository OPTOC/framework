/**
 * @file bsp_uart_board.h
 * @brief BSP 板级 UART 设备声明
 * @details 板级 UART 设备声明
 */
#ifndef BSP_UART_BOARD_H
#define BSP_UART_BOARD_H

#include "bsp_uart.h"
#include "serial_manager.h"

/* ============================================================
 * 板级设备声明
 * ============================================================ */

/* 调试串口设备 */
extern bsp_uart_dev uart_debug_dev;

/* UART2 设备 */
extern bsp_uart_dev uart2_dev;

/* ============================================================
 * 设备获取接口
 * ============================================================ */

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
 * @brief 按 SerialManager id 获取板级串口。
 */
bsp_uart_dev bsp_board_get_serial_by_id(uint8_t id);

/**
 * @brief 按协议和实例号查找板级串口。
 */
bsp_uart_dev bsp_board_find_serial(serial_protocol_t protocol, uint8_t instance);

/**
 * @brief 板级 UART 初始化
 * @return 成功返回 BSP_OK
 */
bsp_ret_t bsp_uart_board_init(void);

#endif /* BSP_UART_BOARD_H */

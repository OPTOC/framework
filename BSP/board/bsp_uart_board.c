/**
 * @file bsp_uart_board.c
 * @brief BSP 板级 UART 设备实现
 * @details 板级 UART 设备初始化和获取
 */
#include "bsp_uart_board.h"
#include "bsp_board_conf.h"

/* ============================================================
 * 板级设备定义
 * ============================================================ */

/* 调试串口设备 */
bsp_uart_dev uart_debug_dev = NULL;

/* UART2 设备 */
bsp_uart_dev uart2_dev = NULL;

/* ============================================================
 * 板级 UART 初始化实现
 * ============================================================ */

bsp_ret_t bsp_uart_board_init(void)
{
    /* 配置调试串口 UART1 */
    bsp_uart_config_t uart_config = {
        .instance       = BSP_UART_DEBUG,
        .baudrate      = 115200,
        .word_length   = BSP_UART_WORDLENGTH_8B,
        .stop_bits     = BSP_UART_STOPBITS_1,
        .parity        = BSP_UART_PARITY_NONE,
        .tx_mode       = BSP_UART_MODE_BLOCKING,
        .rx_mode       = BSP_UART_MODE_BLOCKING,
        .tx_dma_stream = NULL,
        .tx_dma_channel = 0,
        .rx_dma_stream = NULL,
        .rx_dma_channel = 0,
    };
    uart_debug_dev = bsp_uart_init(&uart_config);
    if (uart_debug_dev == NULL) {
        return BSP_ERR;
    }

    /* 配置 UART2 */
    uart_config.instance = BSP_UART2;
    uart2_dev = bsp_uart_init(&uart_config);
    if (uart2_dev == NULL) {
        return BSP_ERR;
    }

    return BSP_OK;
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

bsp_uart_dev bsp_board_get_debug_uart(void)
{
    return uart_debug_dev;
}

bsp_uart_dev bsp_board_get_uart2(void)
{
    return uart2_dev;
}
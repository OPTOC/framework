/**
 * @file bsp_uart_board.c
 * @brief 板级 UART 设备初始化
 */
#include "bsp_uart_board.h"
#include "bsp_board_conf.h"
#include "serial_manager.h"

bsp_uart_dev uart_debug_dev = NULL;
bsp_uart_dev uart2_dev = NULL;

bsp_ret_t bsp_uart_board_init(void)
{
    serial_manager_init();
    uart_debug_dev = NULL;
    uart2_dev = NULL;

/* BSP_SERIAL_PORT_TABLE 来自 bsp_board_conf.h。
 * 每个表项同时完成 UART 物理初始化和 SerialManager 协议注册。
 * 后续新增串口时优先改板级表，不需要在业务 APP 中硬编码 USARTx。
 */
#define BSP_UART_INIT_ENTRY(id_, instance_, protocol_, baudrate_, options_) do { \
        serial_port_config_t serial_cfg = { \
            .id = (uint8_t)(id_), \
            .instance = (instance_), \
            .protocol = (protocol_), \
            .baudrate = (baudrate_), \
            .word_length = BSP_UART_WORDLENGTH_8B, \
            .stop_bits = BSP_UART_STOPBITS_1, \
            .parity = BSP_UART_PARITY_NONE, \
            .tx_mode = BSP_UART_MODE_BLOCKING, \
            .rx_mode = BSP_UART_MODE_BLOCKING, \
            .options = (options_), \
        }; \
        bsp_uart_config_t uart_config = { \
            .instance = serial_cfg.instance, \
            .baudrate = serial_cfg.baudrate, \
            .word_length = serial_cfg.word_length, \
            .stop_bits = serial_cfg.stop_bits, \
            .parity = serial_cfg.parity, \
            .tx_mode = serial_cfg.tx_mode, \
            .rx_mode = serial_cfg.rx_mode, \
            .tx_dma_stream = NULL, \
            .tx_dma_channel = 0, \
            .rx_dma_stream = NULL, \
            .rx_dma_channel = 0, \
        }; \
        bsp_uart_dev uart = bsp_uart_init(&uart_config); \
        if (uart == NULL || serial_manager_register_port(&serial_cfg, uart) != APP_OK) { \
            return BSP_ERR; \
        } \
        if ((id_) == 0U) { \
            uart_debug_dev = uart; \
        } else if ((id_) == 1U) { \
            uart2_dev = uart; \
        } \
    } while (0);

    BSP_SERIAL_PORT_TABLE(BSP_UART_INIT_ENTRY)

#undef BSP_UART_INIT_ENTRY

    return BSP_OK;
}

bsp_uart_dev bsp_board_get_debug_uart(void)
{
    return uart_debug_dev;
}

bsp_uart_dev bsp_board_get_uart2(void)
{
    return uart2_dev;
}

bsp_uart_dev bsp_board_get_serial_by_id(uint8_t id)
{
    return serial_manager_get_uart_by_id(id);
}

bsp_uart_dev bsp_board_find_serial(serial_protocol_t protocol, uint8_t instance)
{
    return serial_manager_find_uart(protocol, instance);
}

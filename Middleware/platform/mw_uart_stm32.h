/**
 * @file mw_uart_stm32.h
 * @brief STM32 UART Middleware 适配层
 */
#ifndef MW_UART_STM32_H
#define MW_UART_STM32_H

#include "mw.h"

#define MW_PRINTF_UART1  1
#define MW_PRINTF_UART2  2
#define MW_PRINTF_NONE   0

/* 默认把日志/printf 放在 UART1 调试口，避免和 UART2 上的 ELRS/CRSF 接收机冲突。 */
#ifndef MW_PRINTF_UART
#define MW_PRINTF_UART  MW_PRINTF_UART1
#endif

/**
 * @brief 向 printf 使用的 UART 整块阻塞发送原始字节。
 */
app_ret_t mw_uart_send_printf_raw(const uint8_t *data, size_t len);

app_ret_t mw_uart_receive(mw_dev_t dev, uint8_t *data, size_t len, uint32_t timeout_ms);
mw_dev_t mw_uart_find_serial(serial_protocol_t protocol, uint8_t instance);

/**
 * @brief 获取 UART1 调试串口设备。
 */
mw_dev_t mw_uart_get_debug(void);

/**
 * @brief 获取 UART2 设备。
 */
mw_dev_t mw_uart_get_uart2(void);

/**
 * @brief 初始化 STM32 UART 适配层。
 */
void mw_uart_stm32_init(uint8_t printf_uart_index);

#endif /* MW_UART_STM32_H */

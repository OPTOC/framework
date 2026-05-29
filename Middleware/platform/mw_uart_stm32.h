/**
 * @file mw_uart_stm32.h
 * @brief Middleware 层 UART 设备 STM32 平台声明
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 */
#ifndef MW_UART_STM32_H
#define MW_UART_STM32_H

#include "mw.h"

/* ============================================================
 * printf 配置
 * ============================================================ */

/**
 * @brief printf 输出设备选择
 *
 * 可选值:
 *   MW_PRINTF_UART1 - 使用 UART1 (PA9/PA10)
 *   MW_PRINTF_UART2 - 使用 UART2 (PA2/PA3)
 *   MW_PRINTF_NONE  - 禁用 printf 重定向
 */
#ifndef MW_PRINTF_UART
#define MW_PRINTF_UART  MW_PRINTF_UART2  /* 默认使用 UART2 */
#endif

#define MW_PRINTF_UART1  1
#define MW_PRINTF_UART2  2
#define MW_PRINTF_NONE   0

/* ============================================================
 * 设备获取接口
 * ============================================================ */

/**
 * @brief 获取调试串口设备
 * @return UART 设备句柄
 */
mw_dev_t mw_uart_get_debug(void);

/**
 * @brief 获取 UART2 设备
 * @return UART 设备句柄
 */
mw_dev_t mw_uart_get_uart2(void);

/* ============================================================
 * 初始化
 * ============================================================ */

/**
 * @brief UART 设备初始化
 * @param printf_uart_index printf 使用的 UART 编号 (1=UART1, 2=UART2)
 */
void mw_uart_stm32_init(uint8_t printf_uart_index);

#endif /* MW_UART_STM32_H */
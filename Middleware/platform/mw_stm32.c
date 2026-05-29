/**
 * @file mw_stm32.c
 * @brief Middleware 层 STM32 平台入口
 * @details 承上启下：按正确顺序调用各驱动平台初始化函数
 */
#include "mw.h"
#include "mw_gpio_stm32.h"
#include "mw_uart_stm32.h"
#include "mw_time_stm32.h"

/* ============================================================
 * Middleware 初始化入口
 * ============================================================ */

void mw_init(void)
{
    mw_gpio_stm32_init();
    mw_uart_stm32_init(MW_PRINTF_UART == MW_PRINTF_UART1 ? 1 : 2);
    mw_time_stm32_init();
}

/* ============================================================
 * 设备获取接口转发
 * ============================================================ */

mw_dev_t mw_get_led_status(void)
{
    return mw_gpio_get_led_status();
}

mw_dev_t mw_get_led_error(void)
{
    return mw_gpio_get_led_error();
}

mw_dev_t mw_get_btn_user(void)
{
    return mw_gpio_get_btn_user();
}

mw_dev_t mw_get_uart_debug(void)
{
    return mw_uart_get_debug();
}

mw_dev_t mw_get_uart2(void)
{
    return mw_uart_get_uart2();
}
/**
 * @file app_uart.c
 * @brief APP 层 UART 应用实现
 * @details 1Hz 发送 Hello World!。完全平台无关，仅依赖 Middleware 接口。
 */
#include "app_uart.h"
#include <string.h>
#include <stdarg.h>

/* ============================================================
 * 默认配置
 * ============================================================ */

#define APP_UART_DEFAULT_PERIOD_MS  1000  /* 1Hz = 1秒周期 */

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 获取 UART2 设备
 */
static mw_dev_t app_uart_get_device(void)
{
    return mw_get_uart2();
}

/**
 * @brief 获取 ERROR LED 设备
 */
static mw_dev_t app_uart_get_error_led(void)
{
    return mw_get_led_error();
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

void app_uart_init(app_uart_t *uart, const char *message)
{
    if (uart == NULL) {
        return;
    }

    /* 通过 Middleware 获取设备（平台无关） */
    uart->uart = app_uart_get_device();
    uart->last_send = mw_time_get_ms();
    uart->period_ms = APP_UART_DEFAULT_PERIOD_MS;

    /* 初始化 ERROR LED 为熄灭状态 */
    mw_dev_t error_led = app_uart_get_error_led();
    if (error_led != NULL) {
        mw_gpio_write(error_led, MW_GPIO_HIGH);  /* 熄灭 */
    }

    /* 设置消息 */
    if (message != NULL) {
        uart->message = message;
        uart->msg_len = strlen(message);
    } else {
        uart->message = "Hello World!\r\n";
        uart->msg_len = 14;
    }
}

void app_uart_update(app_uart_t *uart)
{
    if (uart == NULL || uart->uart == NULL) {
        return;
    }

    app_time_t now = mw_time_get_ms();

    /* 到达发送周期 */
    if ((now - uart->last_send) >= uart->period_ms) {
        app_uart_send_now(uart);
        uart->last_send = now;
    }
}

void app_uart_send_now(app_uart_t *uart)
{
    if (uart == NULL || uart->uart == NULL || uart->message == NULL) {
        return;
    }

    /* 翻转 ERROR LED 表示发送 */
    mw_dev_t error_led = app_uart_get_error_led();
    if (error_led != NULL) {
        mw_gpio_toggle(error_led);
    }

    /* 发送消息 */
    mw_uart_send_string(uart->uart, uart->message, uart->msg_len);
}

/* ============================================================
 * printf 接口实现
 * ============================================================ */

/**
 * @brief printf 字符输出
 */
static void app_putchar(char ch)
{
    mw_dev_t uart = mw_get_uart2();
    if (uart != NULL) {
        mw_uart_send_char(uart, ch);
    }
}

/**
 * @brief printf 实现
 */
int app_printf(const char *fmt, ...)
{
    char buffer[256];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    for (int i = 0; i < len && buffer[i] != '\0'; i++) {
        app_putchar(buffer[i]);
    }
    return len;
}

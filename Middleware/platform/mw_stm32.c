/**
 * @file mw_stm32.c
 * @brief Middleware 层 STM32 平台实现
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 *         平台相关代码仅限此文件
 */
#include "mw.h"
#include "bsp_board.h"
#include "bsp_gpio.h"
#include "bsp_uart.h"
#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <string.h>

/* ============================================================
 * 平台设备映射
 * ============================================================ */

/* GPIO 设备映射表 */
typedef struct {
    bsp_gpio_dev gpio;   /* 底层 BSP GPIO 设备 */
} gpio_device_t;

static gpio_device_t gpio_devices[8];
static uint8_t gpio_device_count = 0;

/* UART 设备映射表 */
typedef struct {
    bsp_uart_dev uart;   /* 底层 BSP UART 设备 */
} uart_device_t;

static uart_device_t uart_devices[4];
static uint8_t uart_device_count = 0;

/* printf 使用的 UART 设备 */
static bsp_uart_dev printf_uart = NULL;

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 分配一个 Middleware GPIO 设备
 */
static mw_dev_t alloc_gpio_device(bsp_gpio_dev gpio)
{
    if (gpio_device_count >= 8) {
        return NULL;
    }
    gpio_devices[gpio_device_count].gpio = gpio;
    return (mw_dev_t)&gpio_devices[gpio_device_count++];
}

/**
 * @brief 分配一个 Middleware UART 设备
 */
static mw_dev_t alloc_uart_device(bsp_uart_dev uart)
{
    if (uart_device_count >= 4) {
        return NULL;
    }
    uart_devices[uart_device_count].uart = uart;
    return (mw_dev_t)&uart_devices[uart_device_count++];
}

/* ============================================================
 * GPIO 操作实现
 * ============================================================ */

mw_gpio_state_t mw_gpio_read(mw_dev_t dev)
{
    if (dev == NULL) {
        return MW_GPIO_LOW;
    }
    gpio_device_t *gpio_dev = (gpio_device_t *)dev;
    return (mw_gpio_state_t)bsp_gpio_read(gpio_dev->gpio);
}

void mw_gpio_write(mw_dev_t dev, mw_gpio_state_t state)
{
    if (dev == NULL) {
        return;
    }
    gpio_device_t *gpio_dev = (gpio_device_t *)dev;
    bsp_gpio_write(gpio_dev->gpio, (bsp_gpio_state_t)state);
}

void mw_gpio_toggle(mw_dev_t dev)
{
    if (dev == NULL) {
        return;
    }
    gpio_device_t *gpio_dev = (gpio_device_t *)dev;
    bsp_gpio_toggle(gpio_dev->gpio);
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

/* 静态存储已分配的设备 */
static mw_dev_t mw_led_status_dev = NULL;
static mw_dev_t mw_led_error_dev = NULL;
static mw_dev_t mw_btn_user_dev = NULL;
static mw_dev_t mw_uart_debug_dev = NULL;
static mw_dev_t mw_uart2_dev = NULL;

mw_dev_t mw_get_led_status(void)
{
    return mw_led_status_dev;
}

mw_dev_t mw_get_led_error(void)
{
    return mw_led_error_dev;
}

mw_dev_t mw_get_btn_user(void)
{
    return mw_btn_user_dev;
}

mw_dev_t mw_get_uart_debug(void)
{
    return mw_uart_debug_dev;
}

mw_dev_t mw_get_uart2(void)
{
    return mw_uart2_dev;
}

/* ============================================================
 * UART 操作实现
 * ============================================================ */

app_ret_t mw_uart_send_string(mw_dev_t dev, const char *str, size_t len)
{
    if (dev == NULL || str == NULL) {
        return APP_ERR;
    }
    uart_device_t *uart_dev = (uart_device_t *)dev;
    bsp_uart_send(uart_dev->uart, (const uint8_t *)str, len, 100);
    return APP_OK;
}

void mw_uart_send_char(mw_dev_t dev, char ch)
{
    if (dev == NULL) {
        return;
    }
    uart_device_t *uart_dev = (uart_device_t *)dev;
    uint8_t byte = (uint8_t)ch;
    bsp_uart_send(uart_dev->uart, &byte, 1, 100);
}

/* ============================================================
 * printf 实现
 * ============================================================ */

/**
 * @brief printf 字符输出
 */
static void mw_putchar(char ch)
{
    if (printf_uart != NULL) {
        uint8_t byte = (uint8_t)ch;
        bsp_uart_send(printf_uart, &byte, 1, 100);
    }
}

/**
 * @brief 简单版 printf 实现
 */
int mw_printf(const char *fmt, ...)
{
    char buffer[256];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    for (int i = 0; i < len && buffer[i] != '\0'; i++) {
        mw_putchar(buffer[i]);
    }
    return len;
}

/* ============================================================
 * 时间接口实现
 * ============================================================ */

app_time_t mw_time_get_ms(void)
{
    return HAL_GetTick();
}

uint64_t mw_time_get_us(void)
{
    return (uint64_t)HAL_GetTick() * 1000;
}

/* ============================================================
 * Middleware 初始化
 * ============================================================ */

void mw_init(void)
{
    gpio_device_count = 0;
    uart_device_count = 0;

    /* 获取 BSP 层设备并映射到 Middleware */
    bsp_gpio_dev bsp_led_status = bsp_board_get_led_status();
    bsp_gpio_dev bsp_led_error = bsp_board_get_led_error();
    bsp_gpio_dev bsp_btn_user = bsp_board_get_btn_user();
    bsp_uart_dev bsp_uart_debug = bsp_board_get_debug_uart();
    bsp_uart_dev bsp_uart2 = bsp_board_get_uart2();

    if (bsp_led_status != NULL) {
        mw_led_status_dev = alloc_gpio_device(bsp_led_status);
    }
    if (bsp_led_error != NULL) {
        mw_led_error_dev = alloc_gpio_device(bsp_led_error);
    }
    if (bsp_btn_user != NULL) {
        mw_btn_user_dev = alloc_gpio_device(bsp_btn_user);
    }
    if (bsp_uart_debug != NULL) {
        mw_uart_debug_dev = alloc_uart_device(bsp_uart_debug);
    }
    if (bsp_uart2 != NULL) {
        mw_uart2_dev = alloc_uart_device(bsp_uart2);
    }

    /* 配置 printf 使用的 UART */
#if MW_PRINTF_UART == MW_PRINTF_UART1
    printf_uart = bsp_uart_debug;
#elif MW_PRINTF_UART == MW_PRINTF_UART2
    printf_uart = bsp_uart2;
#else
    printf_uart = NULL;
#endif
}

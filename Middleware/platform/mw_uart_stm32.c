/**
 * @file mw_uart_stm32.c
 * @brief Middleware 层 UART 设备 STM32 平台实现
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 *         平台相关代码仅限此文件
 */
#include "mw_uart_stm32.h"
#include "bsp_uart.h"
#include "bsp_uart_board.h"
#include <stdio.h>
#include <string.h>

#define MW_UART_POOL_SIZE 8

/* ============================================================
 * 设备池
 * ============================================================ */

typedef struct {
    bsp_uart_dev uart;
} mw_uart_pool_item_t;

static mw_uart_pool_item_t uart_pool[MW_UART_POOL_SIZE];
static uint8_t uart_pool_count = 0;

/* printf 使用的 UART 设备 */
static bsp_uart_dev printf_uart = NULL;

/* 静态存储已分配的设备 */
static mw_dev_t dev_uart_debug = NULL;
static mw_dev_t dev_uart2 = NULL;

/* ============================================================
 * 内部函数
 * ============================================================ */

static mw_dev_t mw_uart_alloc(bsp_uart_dev uart)
{
    if (uart == NULL || uart_pool_count >= MW_UART_POOL_SIZE) {
        return NULL;
    }
    uart_pool[uart_pool_count].uart = uart;
    return (mw_dev_t)&uart_pool[uart_pool_count++];
}

static mw_dev_t mw_uart_wrap(bsp_uart_dev uart)
{
    if (uart == NULL) {
        return NULL;
    }

    for (uint8_t i = 0; i < uart_pool_count; i++) {
        if (uart_pool[i].uart == uart) {
            return (mw_dev_t)&uart_pool[i];
        }
    }

    return mw_uart_alloc(uart);
}

/* ============================================================
 * UART 操作实现
 * ============================================================ */

app_ret_t mw_uart_send_string(mw_dev_t dev, const char *str, size_t len)
{
    if (dev == NULL || str == NULL) {
        return APP_ERR;
    }
    mw_uart_pool_item_t *item = (mw_uart_pool_item_t *)dev;
    bsp_uart_send(item->uart, (const uint8_t *)str, len, 100);
    return APP_OK;
}

void mw_uart_send_char(mw_dev_t dev, char ch)
{
    if (dev == NULL) {
        return;
    }
    mw_uart_pool_item_t *item = (mw_uart_pool_item_t *)dev;
    uint8_t byte = (uint8_t)ch;
    bsp_uart_send(item->uart, &byte, 1, 100);
}

app_ret_t mw_uart_receive(mw_dev_t dev, uint8_t *data, size_t len, uint32_t timeout_ms)
{
    if (dev == NULL || data == NULL || len == 0U) {
        return APP_ERR;
    }

    mw_uart_pool_item_t *item = (mw_uart_pool_item_t *)dev;
    bsp_ret_t ret = bsp_uart_receive(item->uart, data, len, timeout_ms);

    if (ret == BSP_OK) {
        return APP_OK;
    }
    if (ret == BSP_TIMEOUT) {
        return APP_NO_DATA;
    }
    return APP_ERR;
}

mw_dev_t mw_uart_find_serial(serial_protocol_t protocol, uint8_t instance)
{
    return mw_uart_wrap(serial_manager_find_uart(protocol, instance));
}

/* ============================================================
 * printf 实现
 * ============================================================ */

static void mw_uart_putchar(char ch)
{
    if (printf_uart != NULL) {
        uint8_t byte = (uint8_t)ch;
        bsp_uart_send(printf_uart, &byte, 1, 100);
    }
}

int mw_printf(const char *fmt, ...)
{
    char buffer[256];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    for (int i = 0; i < len && buffer[i] != '\0'; i++) {
        mw_uart_putchar(buffer[i]);
    }
    return len;
}

app_ret_t mw_uart_send_printf_raw(const uint8_t *data, size_t len)
{
    if (printf_uart == NULL || data == NULL || len == 0) {
        return APP_ERR;
    }
    /* 整块一次性阻塞发送（供日志任务/早期回退使用），避免逐字节调用开销 */
    return (bsp_uart_send(printf_uart, data, len, 100) == BSP_OK) ? APP_OK : APP_ERR;
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

mw_dev_t mw_uart_get_debug(void)
{
    return dev_uart_debug;
}

mw_dev_t mw_uart_get_uart2(void)
{
    return dev_uart2;
}

/* ============================================================
 * 初始化
 * ============================================================ */

void mw_uart_stm32_init(uint8_t printf_uart_index)
{
    uart_pool_count = 0;

    /* 分配 UART 设备 */
    bsp_uart_dev bsp_debug = bsp_board_get_debug_uart();
    bsp_uart_dev bsp_uart2 = bsp_board_get_uart2();

    if (bsp_debug != NULL) {
        dev_uart_debug = mw_uart_alloc(bsp_debug);
    }
    if (bsp_uart2 != NULL) {
        dev_uart2 = mw_uart_alloc(bsp_uart2);
    }

    /* 配置 printf 使用的 UART */
    if (printf_uart_index == MW_PRINTF_UART1) {
        printf_uart = bsp_board_get_debug_uart();
    } else if (printf_uart_index == MW_PRINTF_UART2) {
        printf_uart = bsp_board_get_uart2();
    } else {
        printf_uart = NULL;
    }
}

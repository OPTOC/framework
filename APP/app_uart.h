/**
 * @file app_uart.h
 * @brief APP 层 UART 应用
 * @details 1Hz 发送 Hello World!。完全平台无关，仅依赖 Middleware 接口。
 */
#ifndef APP_UART_H
#define APP_UART_H

#include "app.h"
#include "mw.h"

/* ============================================================
 * 类型定义
 * ============================================================ */

/**
 * @brief UART 发送器控制器
 */
typedef struct {
    mw_dev_t         uart;         /* UART 设备（通过 Middleware 获取） */
    app_time_t       last_send;    /* 上次发送时间 */
    uint32_t         period_ms;    /* 发送周期（毫秒） */
    const char      *message;      /* 要发送的消息 */
    size_t           msg_len;      /* 消息长度 */
} app_uart_t;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 初始化 UART 发送器
 * @param uart     UART 发送器指针
 * @param message  要发送的消息
 */
void app_uart_init(app_uart_t *uart, const char *message);

/**
 * @brief 更新 UART 发送器（应周期性调用）
 * @param uart UART 发送器指针
 */
void app_uart_update(app_uart_t *uart);

/**
 * @brief 立即发送消息
 * @param uart UART 发送器指针
 */
void app_uart_send_now(app_uart_t *uart);

/* ============================================================
 * printf 接口
 * ============================================================ */

/**
 * @brief printf 重定向到配置的 UART
 * @param fmt 格式化字符串
 * @return 输出的字符数
 */
int app_printf(const char *fmt, ...);

#endif /* APP_UART_H */

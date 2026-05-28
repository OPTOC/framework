/**
 * @file mw.h
 * @brief Middleware 层 - 设备抽象接口
 * @details 承上启下：上层 APP 通过 Middleware 访问下层 BSP。
 *         Middleware 层本身是平台无关的，调用 BSP 在 platform/ 中实现。
 */
#ifndef MW_H
#define MW_H

#include "app.h"
#include <stdarg.h>

/* ============================================================
 * 抽象设备类型
 * ============================================================ */

/**
 * @brief 设备类型枚举
 */
typedef enum {
    MW_DEV_NONE = 0,
    MW_DEV_GPIO,       ///< GPIO 设备
    MW_DEV_UART,       ///< UART 设备
} mw_dev_type_t;

/**
 * @brief GPIO 电平状态
 */
typedef enum {
    MW_GPIO_LOW  = 0,
    MW_GPIO_HIGH = 1,
} mw_gpio_state_t;

/**
 * @brief 抽象设备句柄（不透明类型）
 * @details 上层 APP 只能通过句柄操作设备，不可见内部结构
 */
typedef struct mw_dev_s *mw_dev_t;

/* ============================================================
 * GPIO 设备操作
 * ============================================================ */

/**
 * @brief 读取 GPIO 电平
 * @param dev 设备句柄
 * @return 电平状态
 */
mw_gpio_state_t mw_gpio_read(mw_dev_t dev);

/**
 * @brief 写入 GPIO 电平
 * @param dev   设备句柄
 * @param state 电平状态
 */
void mw_gpio_write(mw_dev_t dev, mw_gpio_state_t state);

/**
 * @brief 翻转 GPIO 电平
 * @param dev 设备句柄
 */
void mw_gpio_toggle(mw_dev_t dev);

/* ============================================================
 * 设备获取接口（由 BSP 平台实现填充）
 * ============================================================ */

/**
 * @brief 获取 LED 状态设备
 * @return LED 设备句柄
 */
mw_dev_t mw_get_led_status(void);

/**
 * @brief 获取错误 LED 设备
 * @return LED 设备句柄
 */
mw_dev_t mw_get_led_error(void);

/**
 * @brief 获取用户按键设备
 * @return 按键设备句柄
 */
mw_dev_t mw_get_btn_user(void);

/* ============================================================
 * UART 设备操作
 * ============================================================ */

/**
 * @brief 获取调试串口设备
 * @return UART 设备句柄
 */
mw_dev_t mw_get_uart_debug(void);

/**
 * @brief 获取 UART2 设备
 * @return UART 设备句柄
 */
mw_dev_t mw_get_uart2(void);

/**
 * @brief UART 发送字符串（阻塞）
 * @param dev   UART 设备句柄
 * @param str   字符串
 * @param len   字符串长度（不含终止符）
 * @return 成功返回 APP_OK
 */
app_ret_t mw_uart_send_string(mw_dev_t dev, const char *str, size_t len);

/**
 * @brief UART 发送字节
 * @param dev UART 设备句柄
 * @param ch  字节
 */
void mw_uart_send_char(mw_dev_t dev, char ch);

/* ============================================================
 * 时间接口
 * ============================================================ */

/**
 * @brief 获取系统运行时间（毫秒）
 * @return 运行时间
 */
app_time_t mw_time_get_ms(void);

/**
 * @brief 获取系统运行时间（微秒）
 * @return 运行时间
 */
uint64_t mw_time_get_us(void);

/* ============================================================
 * Middleware 层初始化
 * ============================================================ */

/**
 * @brief Middleware 层初始化
 * @details 由 BSP 层在 bsp_board_init() 后调用，填充设备映射
 */
void mw_init(void);

/* ============================================================
 * printf 重定向配置
 * ============================================================ */

/**
 * @brief printf 输出设备选择
 * @details 在 platform 头文件中定义 MW_PRINTF_UART 选择 printf 使用的 UART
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

/**
 * @brief printf 风格函数
 * @param fmt 格式化字符串
 * @return 输出的字符数
 */
int mw_printf(const char *fmt, ...);

#endif /* MW_H */

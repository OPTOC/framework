/**
 * @file bsp_gpio.h
 * @brief BSP GPIO 层接口
 * @details 提供 GPIO 初始化、读写、中断配置功能
 */
#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include "bsp_ret.h"
#include "stm32f4xx_hal.h"

/* ============================================================
 * 类型定义
 * ============================================================ */

/**
 * @brief GPIO 工作模式
 */
typedef enum {
    BSP_GPIO_MODE_IN_FLOATING  = 0,  ///< 浮空输入
    BSP_GPIO_MODE_IN_PULLUP,          ///< 上拉输入
    BSP_GPIO_MODE_IN_PULLDOWN,       ///< 下拉输入
    BSP_GPIO_MODE_OUT_PP,            ///< 推挽输出
    BSP_GPIO_MODE_OUT_OD,            ///< 开漏输出
    BSP_GPIO_MODE_AF_PP,             ///< 复用推挽输出
    BSP_GPIO_MODE_AF_OD,             ///< 复用开漏输出
    BSP_GPIO_MODE_ANALOG,            ///< 模拟输入
} bsp_gpio_mode_t;

/**
 * @brief GPIO 输出速度
 */
typedef enum {
    BSP_GPIO_SPEED_LOW    = 0,  ///< 低速
    BSP_GPIO_SPEED_MEDIUM,       ///< 中速
    BSP_GPIO_SPEED_FAST,        ///< 快速
    BSP_GPIO_SPEED_HIGH,        ///< 高速
} bsp_gpio_speed_t;

/**
 * @brief GPIO 引脚电平
 */
typedef enum {
    BSP_GPIO_LOW  = 0,
    BSP_GPIO_HIGH = 1,
} bsp_gpio_state_t;

/**
 * @brief GPIO 中断触发类型
 */
typedef enum {
    BSP_GPIO_IT_RISING  = 0,  ///< 上升沿触发
    BSP_GPIO_IT_FALLING,      ///< 下降沿触发
    BSP_GPIO_IT_BOTH,         ///< 双边沿触发
} bsp_gpio_it_type_t;

/**
 * @brief GPIO 配置参数
 */
typedef struct {
    GPIO_TypeDef     *port;          ///< GPIO 端口
    uint16_t          pin;            ///< GPIO 引脚
    bsp_gpio_mode_t   mode;           ///< 工作模式
    bsp_gpio_speed_t  speed;         ///< 输出速度
} bsp_gpio_config_t;

/**
 * @brief GPIO 中断回调函数类型
 */
typedef void (*bsp_gpio_callback_t)(uint16_t pin, bsp_gpio_state_t state, void *arg);

/**
 * @brief GPIO 设备句柄（不透明类型）
 */
typedef struct bsp_gpio_dev_s *bsp_gpio_dev;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 初始化 GPIO 设备
 * @param config GPIO 配置参数
 * @return 成功返回设备句柄，失败返回 NULL
 */
bsp_gpio_dev bsp_gpio_init(const bsp_gpio_config_t *config);

/**
 * @brief 读取 GPIO 引脚状态
 * @param dev GPIO 设备句柄
 * @return 引脚电平状态
 */
bsp_gpio_state_t bsp_gpio_read(bsp_gpio_dev dev);

/**
 * @brief 写入 GPIO 引脚状态
 * @param dev  GPIO 设备句柄
 * @param state 要设置的电平状态
 * @return 操作结果
 */
bsp_ret_t bsp_gpio_write(bsp_gpio_dev dev, bsp_gpio_state_t state);

/**
 * @brief 翻转 GPIO 引脚状态
 * @param dev GPIO 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_gpio_toggle(bsp_gpio_dev dev);

/**
 * @brief 配置 GPIO 中断
 * @param dev  GPIO 设备句柄
 * @param type 触发类型
 * @param callback 回调函数
 * @param arg 回调参数
 * @return 操作结果
 */
bsp_ret_t bsp_gpio_interrupt(bsp_gpio_dev dev, bsp_gpio_it_type_t type,
                             bsp_gpio_callback_t callback, void *arg);

/**
 * @brief 使能 GPIO 中断
 * @param dev GPIO 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_gpio_interrupt_enable(bsp_gpio_dev dev);

/**
 * @brief 禁用 GPIO 中断
 * @param dev GPIO 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_gpio_interrupt_disable(bsp_gpio_dev dev);

/**
 * @brief 去初始化 GPIO 设备
 * @param dev GPIO 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_gpio_deinit(bsp_gpio_dev dev);

/* ============================================================
 * 便捷宏
 * ============================================================ */

/**
 * @brief 快速初始化输出引脚
 */
#define BSP_GPIO_INIT_OUT_PP(port, pin) \
    { .port = (port), .pin = (pin), .mode = BSP_GPIO_MODE_OUT_PP, .speed = BSP_GPIO_SPEED_MEDIUM }

/**
 * @brief 快速初始化输入引脚
 */
#define BSP_GPIO_INIT_IN_PULLUP(port, pin) \
    { .port = (port), .pin = (pin), .mode = BSP_GPIO_MODE_IN_PULLUP, .speed = BSP_GPIO_SPEED_LOW }

/**
 * @brief LED 点亮
 */
#define BSP_LED_ON(dev)    bsp_gpio_write((dev), BSP_GPIO_LOW)

/**
 * @brief LED 熄灭
 */
#define BSP_LED_OFF(dev)   bsp_gpio_write((dev), BSP_GPIO_HIGH)

/**
 * @brief LED 翻转
 */
#define BSP_LED_TOGGLE(dev) bsp_gpio_toggle(dev)

#endif /* BSP_GPIO_H */

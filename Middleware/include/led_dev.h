/**
 * @file led_dev.h
 * @brief LED 设备抽象接口（C OOP 风格）
 * @note  通过函数指针表模拟多态，上层应用通过 LedDevice* 操作 LED
 */

#ifndef __LED_DEV_H__
#define __LED_DEV_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stddef.h>
#include "bsp_led.h"
/* Exported types ------------------------------------------------------------*/

/**
 * @brief LED 操作函数指针
 */
typedef struct {
    void (*init)(void *priv);
    void (*toggle)(void *priv);
    void (*on)(void *priv);
    void (*off)(void *priv);
    void (*set_duty)(void *priv, uint32_t duty);   /* PWM 占空比 0~100，自动启动 */
} LedOps;

/**
 * @brief LED 设备抽象
 * @note  包含操作函数表 + 私有数据，上层只通过此结构体操作 LED
 */
typedef struct {
    const LedOps *ops;   /* 操作函数表 */
    void *priv;          /* 私有数据（具体实现时存放硬件信息） */
} LedDevice;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  创建 LED 设备实例
 * @note  由具体实现层（如 led_stm32.c）提供
 * @retval LedDevice* 成功，NULL 失败
 */
LedDevice *led_create(BspLedNum led_num);

/**
 * @brief  销毁 LED 设备实例
 * @param  dev: LED 设备指针
 * @retval None
 */
void led_destroy(LedDevice *dev);

/**
 * @brief  通过设备指针 toggle LED
 * @param  dev: LED 设备指针
 * @retval None
 */
static inline void led_toggle(LedDevice *dev)
{
    if (dev != NULL && dev->ops != NULL && dev->ops->toggle != NULL) {
        dev->ops->toggle(dev->priv);
    }
}

/**
 * @brief  通过设备指针点亮 LED
 * @param  dev: LED 设备指针
 * @retval None
 */
static inline void led_on(LedDevice *dev)
{
    if (dev != NULL && dev->ops != NULL && dev->ops->on != NULL) {
        dev->ops->on(dev->priv);
    }
}

/**
 * @brief  通过设备指针熄灭 LED
 * @param  dev: LED 设备指针
 * @retval None
 */
static inline void led_off(LedDevice *dev)
{
    if (dev != NULL && dev->ops != NULL && dev->ops->off != NULL) {
        dev->ops->off(dev->priv);
    }
}

/**
 * @brief  通过设备指针初始化 LED
 * @param  dev: LED 设备指针
 * @retval None
 */
static inline void led_init(LedDevice *dev)
{
    if (dev != NULL && dev->ops != NULL && dev->ops->init != NULL) {
        dev->ops->init(dev->priv);
    }
}

/**
 * @brief  通过设备指针设置 PWM 占空比
 * @param  dev:  LED 设备指针
 * @param  duty: 占空比 0~100
 * @retval None
 */
static inline void led_set_duty(LedDevice *dev, uint32_t duty)
{
    if (dev != NULL && dev->ops != NULL && dev->ops->set_duty != NULL) {
        dev->ops->set_duty(dev->priv, duty);
    }
}

#ifdef __cplusplus
}
#endif

#endif /* __LED_DEV_H__ */
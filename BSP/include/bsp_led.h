/**
 * @file bsp_led.h
 * @brief BSP LED 硬件抽象接口
 * @note  平台无关接口：只定义设备句柄和操作函数表，不引用任何 HAL
 *        移植时：修改 / 新建 platform 文件，此文件不动
 */

#ifndef __BSP_LED_H__
#define __BSP_LED_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stddef.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief LED 编号枚举
 * @note  平台实现层自行映射到具体 GPIO
 */
typedef enum {
    BSP_LED_1 = 0,   /* PA13 */
    BSP_LED_2 = 1,   /* PA14 */
    BSP_LED_3 = 2,   /* PA15 — PWM */
    BSP_LED_MAX
} BspLedNum;

/**
 * @brief LED 硬件操作函数表
 * @note  由平台实现层提供（bsp_led_xxx.c）
 */
typedef struct {
    void (*init)(BspLedNum led);
    void (*toggle)(BspLedNum led);
    void (*on)(BspLedNum led);
    void (*off)(BspLedNum led);
    void (*set_duty)(BspLedNum led, uint32_t duty);   /* PWM 占空比 0~100，自动启动 PWM */
} BspLedHwOps;

/**
 * @brief LED 设备句柄
 * @note  对外层完全透明，平台实现层自行填充私有数据
 */
typedef struct {
    const BspLedHwOps *hw_ops;
    void *priv;   /* 平台实现层存放硬件相关信息 */
} BspLedDevice;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  平台实现层调用此函数注册 LED 设备
 * @note  内部使用，平台实现文件调用
 * @param  led:     LED 编号
 * @param  hw_ops:  硬件操作函数表
 * @param  priv:    私有数据
 * @retval None
 */
void bsp_led_register(BspLedNum led, const BspLedHwOps *hw_ops, void *priv);

/**
 * @brief  获取指定 LED 设备
 * @param  led: LED 编号
 * @retval BspLedDevice* 成功，NULL 失败
 */
BspLedDevice *bsp_led_get_device(BspLedNum led);

/**
 * @brief  获取当前平台的 LED 硬件操作函数表
 * @retval const BspLedHwOps* 成功，NULL 失败
 */
const BspLedHwOps *bsp_led_get_hw_ops(void);

/* Platform-specific init (implement in platform file) ------------------------*/

/**
 * @brief  STM32 平台 LED 初始化入口
 * @note  移植时：替换为 bsp_led_xxx_init()
 */
void bsp_led_stm32_init(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_LED_H__ */

/**
 * @file bsp_led.c
 * @brief BSP LED 通用实现
 * @note  平台无关：管理设备实例注册，不引用任何 HAL
 *        移植时：此文件不动，只修改平台实现文件
 */

#include "bsp_led.h"

/* Private variables --------------------------------------------------------*/

/**
 * @brief LED 设备实例数组
 * @note  由平台实现层在 bsp_led_register() 中填充
 */
static BspLedDevice s_led_devices[BSP_LED_MAX] = {0};

/**
 * @brief 平台操作函数表（由平台实现层注册）
 */
static const BspLedHwOps *s_hw_ops = NULL;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  平台实现层调用此函数注册 LED 设备
 * @note  内部使用，平台实现文件调用
 * @param  led:      LED 编号
 * @param  hw_ops:   硬件操作函数表
 * @param  priv:     私有数据
 * @retval None
 */
void bsp_led_register(BspLedNum led, const BspLedHwOps *hw_ops, void *priv)
{
    if (led >= BSP_LED_MAX) return;
    s_hw_ops = hw_ops;
    s_led_devices[led].hw_ops = hw_ops;
    s_led_devices[led].priv = priv;
}

const BspLedHwOps *bsp_led_get_hw_ops(void)
{
    return s_hw_ops;
}

BspLedDevice *bsp_led_get_device(BspLedNum led)
{
    if (led >= BSP_LED_MAX) return NULL;
    return &s_led_devices[led];
}

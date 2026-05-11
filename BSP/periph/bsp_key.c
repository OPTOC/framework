/**
 * @file bsp_key.c
 * @brief BSP 按键通用实现
 * @note  平台无关：管理设备实例注册，不引用任何 HAL
 *        移植时：此文件不动，只修改平台实现文件
 */

#include "bsp_key.h"

/* Private variables --------------------------------------------------------*/

/**
 * @brief 按键设备实例数组
 */
static BspKeyDevice s_key_devices[BSP_KEY_MAX] = {0};

/**
 * @brief 平台操作函数表（由平台实现层注册）
 */
static const BspKeyHwOps *s_hw_ops = NULL;

/* Exported functions --------------------------------------------------------*/

void bsp_key_register(BspKeyNum key, const BspKeyHwOps *hw_ops, void *priv)
{
    if (key >= BSP_KEY_MAX) return;
    s_hw_ops = hw_ops;
    s_key_devices[key].hw_ops = hw_ops;
    s_key_devices[key].priv = priv;
}

const BspKeyHwOps *bsp_key_get_hw_ops(void)
{
    return s_hw_ops;
}

BspKeyDevice *bsp_key_get_device(BspKeyNum key)
{
    if (key >= BSP_KEY_MAX) return NULL;
    return &s_key_devices[key];
}

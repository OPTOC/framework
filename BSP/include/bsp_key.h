/**
 * @file bsp_key.h
 * @brief BSP 按键硬件抽象接口
 * @note  平台无关接口：只定义设备句柄和操作函数表，不引用任何 HAL
 *        移植时：修改 / 新建 platform 文件，此文件不动
 */

#ifndef __BSP_KEY_H__
#define __BSP_KEY_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stddef.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 按键编号枚举
 * @note  平台实现层自行映射到具体 GPIO
 */
typedef enum {
    BSP_KEY_1 = 0,   /* PB14 */
    BSP_KEY_MAX
} BspKeyNum;

/**
 * @brief 按键状态
 */
typedef enum {
    BSP_KEY_RELEASE = 0,
    BSP_KEY_PRESS  = 1,
} BspKeyState;

/**
 * @brief 按键硬件操作函数表
 * @note  由平台实现层提供（bsp_key_xxx.c）
 */
typedef struct {
    BspKeyState (*read)(BspKeyNum key);   /* 读取按键状态 */
} BspKeyHwOps;

/**
 * @brief 按键设备句柄
 * @note  对外层完全透明，平台实现层自行填充私有数据
 */
typedef struct {
    const BspKeyHwOps *hw_ops;
    void *priv;   /* 平台实现层存放硬件相关信息 */
} BspKeyDevice;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  平台实现层调用此函数注册按键设备
 * @note  内部使用，平台实现文件调用
 * @param  key:     按键编号
 * @param  hw_ops:   硬件操作函数表
 * @param  priv:     私有数据
 * @retval None
 */
void bsp_key_register(BspKeyNum key, const BspKeyHwOps *hw_ops, void *priv);

/**
 * @brief  获取指定按键设备
 * @param  key: 按键编号
 * @retval BspKeyDevice* 成功，NULL 失败
 */
BspKeyDevice *bsp_key_get_device(BspKeyNum key);

/**
 * @brief  获取当前平台的按键硬件操作函数表
 * @retval const BspKeyHwOps* 成功，NULL 失败
 */
const BspKeyHwOps *bsp_key_get_hw_ops(void);

/* Platform-specific init (implement in platform file) ------------------------*/

/**
 * @brief  STM32 平台按键初始化入口
 * @note  移植时：替换为 bsp_key_xxx_init()
 */
void bsp_key_stm32_init(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_KEY_H__ */

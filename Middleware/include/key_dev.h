/**
 * @file key_dev.h
 * @brief 按键设备抽象接口（C OOP 风格）
 * @note  通过函数指针表模拟多态，上层应用通过 KeyDevice* 操作按键
 */

#ifndef __KEY_DEV_H__
#define __KEY_DEV_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stddef.h>
#include "bsp_key.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 按键操作函数指针
 */
typedef struct {
    BspKeyState (*read)(void *priv);
} KeyOps;

/**
 * @brief 按键设备抽象
 * @note  包含操作函数表 + 私有数据，上层只通过此结构体操作按键
 */
typedef struct {
    const KeyOps *ops;
    void *priv;
} KeyDevice;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  创建按键设备实例
 * @param  key_num: 按键编号
 * @retval KeyDevice* 成功，NULL 失败
 */
KeyDevice *key_create(BspKeyNum key_num);

/**
 * @brief  通过设备指针读取按键状态
 * @param  dev: 按键设备指针
 * @retval BspKeyState 按键状态
 */
static inline BspKeyState key_read(KeyDevice *dev)
{
    if (dev != NULL && dev->ops != NULL && dev->ops->read != NULL) {
        return dev->ops->read(dev->priv);
    }
    return BSP_KEY_RELEASE;
}

#ifdef __cplusplus
}
#endif

#endif /* __KEY_DEV_H__ */

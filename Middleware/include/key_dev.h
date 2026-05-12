/**
 * @file key_dev.h
 * @brief 按键设备抽象接口（C OOP 风格）
 * @note  app 层通过 key_create() 获取 KeyDevice，key_sys 通过 key_set_event_callback() 注册回调
 *        key_dev 本身不持有 ops（硬件操作由 key_sys 通过 gpio_read 函数指针直接管理）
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
 * @brief 按键设备抽象
 * @note  包含私有数据，上层只通过此结构体操作按键
 */
typedef struct {
    void *priv;
} KeyDevice;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  创建按键设备实例
 * @param  key_num: 按键编号
 * @retval KeyDevice* 成功，NULL 失败
 */
KeyDevice *key_create(BspKeyNum key_num);

#ifdef __cplusplus
}
#endif

#endif /* __KEY_DEV_H__ */

/**
 * @file key_dev.c
 * @brief 按键设备抽象层
 * @note  透传 key_sys 事件回调，不做硬件轮询
 *        app 层通过 key_create() 获取设备，设备持有的 priv 即 key_instance_t*
 */

#include "key_dev.h"
#include "key_sys.h"

/* Private types ------------------------------------------------------------*/

/**
 * @brief 按键私有数据（持有 key_instance_t 指针）
 */
typedef struct {
    key_instance_t *key_instance;
} KeyPriv;

/* Private variables --------------------------------------------------------*/

/**
 * @brief 按键设备实例
 */
static KeyDevice s_key_dev[BSP_KEY_MAX] = {0};

/**
 * @brief 按键私有数据实例
 */
static KeyPriv s_key_priv[BSP_KEY_MAX] = {0};

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  按键设备创建（由 key_sys 外部提供 key_instance_t）
 * @param  key_num: 按键编号
 * @retval KeyDevice* 成功，NULL 失败
 */
KeyDevice *key_create(BspKeyNum key_num)
{
    if (key_num >= BSP_KEY_MAX) {
        return NULL;
    }

    s_key_priv[key_num].key_instance = NULL;

    s_key_dev[key_num].priv = &s_key_priv[key_num];

    return &s_key_dev[key_num];
}

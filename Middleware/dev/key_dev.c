/**
 * @file key_dev.c
 * @brief 按键设备通用实现
 * @note  平台无关：组合 BSP 层，不引用任何 HAL
 *        移植时：此文件不动
 */

#include "key_dev.h"

/* Private types ------------------------------------------------------------*/

/**
 * @brief 按键私有数据（通用）
 */
typedef struct {
    BspKeyNum key_num;
} KeyPriv;

/* Private function prototypes -----------------------------------------------*/

static BspKeyState key_hw_read(void *priv);

/* Private variables --------------------------------------------------------*/

/**
 * @brief 硬件操作函数表
 */
static const KeyOps s_key_ops = {
    .read = key_hw_read,
};

/**
 * @brief 按键设备实例
 */
static KeyDevice s_key_dev[BSP_KEY_MAX] = {0};

/**
 * @brief 按键私有数据实例
 */
static KeyPriv s_key_priv[BSP_KEY_MAX] = {0};

/* Exported functions --------------------------------------------------------*/

KeyDevice *key_create(BspKeyNum key_num)
{
    if (key_num >= BSP_KEY_MAX) {
        return NULL;
    }

    s_key_priv[key_num].key_num = key_num;

    s_key_dev[key_num].ops  = &s_key_ops;
    s_key_dev[key_num].priv = &s_key_priv[key_num];

    return &s_key_dev[key_num];
}

/* Private functions --------------------------------------------------------*/

static BspKeyState key_hw_read(void *priv)
{
    if (priv == NULL) return BSP_KEY_RELEASE;
    KeyPriv *p = (KeyPriv *)priv;
    const BspKeyHwOps *hw_ops = bsp_key_get_hw_ops();
    if (hw_ops != NULL && hw_ops->read != NULL) {
        return hw_ops->read(p->key_num);
    }
    return BSP_KEY_RELEASE;
}

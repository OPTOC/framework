/**
 * @file bsp_key_stm32.c
 * @brief STM32 平台按键实现
 * @note  唯一引用 HAL 的文件
 *        移植时：复制此文件，改名为 bsp_key_xxx.c，替换 HAL 相关代码
 */

#include "bsp_key.h"
#include "main.h"

/* Private types ------------------------------------------------------------*/

/**
 * @brief STM32 按键私有数据
 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t active_level;   /* 按下时的电平（0=低电平按下，1=高电平按下） */
} Stm32KeyPriv;

/* Private variables --------------------------------------------------------*/

/**
 * @brief STM32 按键 GPIO 配置表
 * @note  按键默认上拉，按下为低电平 -> active_level = 0
 */
static const Stm32KeyPriv s_key_priv[BSP_KEY_MAX] = {
    [BSP_KEY_1] = { .port = GPIOB, .pin = GPIO_PIN_14, .active_level = 0 },
};

/**
 * @brief STM32 按键私有实例
 */
static Stm32KeyPriv s_priv_instances[BSP_KEY_MAX] = {0};

/* Private function prototypes -----------------------------------------------*/

static BspKeyState stm32_key_read(BspKeyNum key);

/**
 * @brief STM32 按键硬件操作函数表
 */
static const BspKeyHwOps s_stm32_hw_ops = {
    .read = stm32_key_read,
};

/* Exported functions (供外部调用) -------------------------------------------*/

/**
 * @brief  STM32 按键初始化入口
 * @note  由 BSP 板级初始化（bsp_init.c）调用
 * @retval None
 */
void bsp_key_stm32_init(void)
{
    for (BspKeyNum key = BSP_KEY_1; key < BSP_KEY_MAX; key++) {
        s_priv_instances[key].port = s_key_priv[key].port;
        s_priv_instances[key].pin   = s_key_priv[key].pin;
        s_priv_instances[key].active_level = s_key_priv[key].active_level;

        /* 注册到 BSP 通用层 */
        bsp_key_register(key, &s_stm32_hw_ops, &s_priv_instances[key]);
    }
}

/* Private functions --------------------------------------------------------*/

static BspKeyState stm32_key_read(BspKeyNum key)
{
    BspKeyDevice *dev = bsp_key_get_device(key);
    if (dev == NULL || dev->priv == NULL) return BSP_KEY_RELEASE;
    Stm32KeyPriv *p = (Stm32KeyPriv *)dev->priv;

    GPIO_PinState state = HAL_GPIO_ReadPin(p->port, p->pin);
    BspKeyState pressed = (state == GPIO_PIN_SET) ? 1 : 0;

    /* 根据 active_level 判断按键是否按下 */
    return (pressed == p->active_level) ? BSP_KEY_PRESS : BSP_KEY_RELEASE;
}

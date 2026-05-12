/**
 * @file bsp_key_stm32.c
 * @brief STM32 平台按键实现
 * @note  唯一引用 HAL 的文件
 *        移植时：复制此文件，改名为 bsp_key_xxx.c，替换 HAL 相关代码
 */

#include "bsp_key.h"
#include "key_sys.h"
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

/**
 * @brief 按键实例（对接 key_sys）
 */
static key_instance_t s_key_instance[BSP_KEY_MAX] = {0};

/* Private function prototypes -----------------------------------------------*/

static int stm32_key_gpio_read(void *priv);
static int stm32_key_gpio_init(void *priv);
static void stm32_key_gpio_deinit(void *priv);

/* Exported functions (供外部调用) -------------------------------------------*/

/**
 * @brief  STM32 按键初始化入口
 * @note  由 BSP 板级初始化（bsp_init.c）调用
 * @retval None
 */
void bsp_key_stm32_init(void)
{
    /* 填充私有数据 */
    for (BspKeyNum key = BSP_KEY_1; key < BSP_KEY_MAX; key++) {
        s_priv_instances[key].port = s_key_priv[key].port;
        s_priv_instances[key].pin   = s_key_priv[key].pin;
        s_priv_instances[key].active_level = s_key_priv[key].active_level;
    }

    /* 初始化 key_sys（使用默认配置） */
    key_system_init(NULL);

    /* 注册按键到 key_sys */
    for (BspKeyNum key = BSP_KEY_1; key < BSP_KEY_MAX; key++) {
        key_instance_declare(&s_key_instance[key],
                             (uint8_t)key,
                             stm32_key_gpio_read,
                             stm32_key_gpio_init,
                             stm32_key_gpio_deinit,
                             &s_priv_instances[key]);

        key_register(&s_key_instance[key]);
    }

    /* 启动按键系统 */
    key_system_start();

    /* 注册到 BSP 通用层（兼容旧接口，app 层主要通过 key_sys 使用） */
    for (BspKeyNum key = BSP_KEY_1; key < BSP_KEY_MAX; key++) {
        bsp_key_register(key, NULL, &s_key_instance[key]);
    }
}

/* Private functions --------------------------------------------------------*/

/**
 * @brief  GPIO 读取函数（供 key_sys 调用）
 * @note  移植时替换 HAL_GPIO_ReadPin 部分即可
 */
static int stm32_key_gpio_read(void *priv)
{
    if (priv == NULL) return 0;
    Stm32KeyPriv *p = (Stm32KeyPriv *)priv;

    GPIO_PinState state = HAL_GPIO_ReadPin(p->port, p->pin);
    int pressed = (state == GPIO_PIN_SET) ? 1 : 0;

    /* 根据 active_level 判断按键是否按下 */
    return (pressed == p->active_level) ? 1 : 0;
}

static int stm32_key_gpio_init(void *priv)
{
    (void)priv;
    /* GPIO 已在 MX_GPIO_Init() 中配置，此处无需操作 */
    return 0;
}

static void stm32_key_gpio_deinit(void *priv)
{
    (void)priv;
    /* 无需去初始化 */
}
/**
 * @file bsp_led_stm32.c
 * @brief STM32 平台 LED 实现
 * @note  唯一引用 HAL 的文件
 *        移植时：复制此文件，改名为 bsp_led_xxx.c，替换 HAL 相关代码
 */

#include "bsp_led.h"
#include "main.h"

/* Private types ------------------------------------------------------------*/

/**
 * @brief STM32 LED 私有数据
 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} Stm32LedPriv;

/* Private variables --------------------------------------------------------*/

/**
 * @brief STM32 LED GPIO 配置表
 */
static const Stm32LedPriv s_led_priv[BSP_LED_MAX] = {
    [BSP_LED_1] = { .port = GPIOA, .pin = GPIO_PIN_13 },
    [BSP_LED_2] = { .port = GPIOA, .pin = GPIO_PIN_14 },
};

/**
 * @brief STM32 LED 私有实例
 */
static Stm32LedPriv s_priv_instances[BSP_LED_MAX] = {0};

/* Private function prototypes -----------------------------------------------*/

static void stm32_led_init(BspLedNum led);
static void stm32_led_toggle(BspLedNum led);
static void stm32_led_on(BspLedNum led);
static void stm32_led_off(BspLedNum led);

/**
 * @brief STM32 LED 硬件操作函数表
 */
static const BspLedHwOps s_stm32_hw_ops = {
    .init    = stm32_led_init,
    .toggle  = stm32_led_toggle,
    .on      = stm32_led_on,
    .off     = stm32_led_off,
};

/* Exported functions (供外部调用) -------------------------------------------*/

/**
 * @brief  STM32 LED 初始化入口
 * @note  由 BSP 板级初始化（bsp_init.c）调用
 * @retval None
 */
void bsp_led_stm32_init(void)
{
    for (BspLedNum led = BSP_LED_1; led < BSP_LED_MAX; led++) {
        /* 复制 GPIO 配置到私有实例 */
        s_priv_instances[led].port = s_led_priv[led].port;
        s_priv_instances[led].pin  = s_led_priv[led].pin;
        /* 注册到 BSP 通用层 */
        bsp_led_register(led, &s_stm32_hw_ops, &s_priv_instances[led]);
    }
}

/* Private functions --------------------------------------------------------*/

static void stm32_led_init(BspLedNum led)
{
    (void)led;
    /* GPIO 时钟和引脚模式已在 MX_GPIO_Init() 中配置 */
}

static void stm32_led_toggle(BspLedNum led)
{
    BspLedDevice *dev = bsp_led_get_device(led);
    if (dev == NULL || dev->priv == NULL) return;
    Stm32LedPriv *p = (Stm32LedPriv *)dev->priv;
    HAL_GPIO_TogglePin(p->port, p->pin);
}

static void stm32_led_on(BspLedNum led)
{
    BspLedDevice *dev = bsp_led_get_device(led);
    if (dev == NULL || dev->priv == NULL) return;
    Stm32LedPriv *p = (Stm32LedPriv *)dev->priv;
    HAL_GPIO_WritePin(p->port, p->pin, GPIO_PIN_SET);
}

static void stm32_led_off(BspLedNum led)
{
    BspLedDevice *dev = bsp_led_get_device(led);
    if (dev == NULL || dev->priv == NULL) return;
    Stm32LedPriv *p = (Stm32LedPriv *)dev->priv;
    HAL_GPIO_WritePin(p->port, p->pin, GPIO_PIN_RESET);
}

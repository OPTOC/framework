/**
 * @file bsp_led_stm32.c
 * @brief STM32 平台 LED 实现
 * @note  唯一引用 HAL 的文件
 *        移植时：复制此文件，改名为 bsp_led_xxx.c，替换 HAL 相关代码
 */

#include "bsp_led.h"
#include "main.h"
#include "tim.h"

/* Private types ------------------------------------------------------------*/

/**
 * @brief STM32 GPIO LED 私有数据
 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} GpioLedPriv;

/**
 * @brief STM32 PWM LED 私有数据
 */
typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t channel;    /* TIM_CHANNEL_1 / TIM_CHANNEL_2 ... */
    uint32_t period;     /* PWM 周期（与 ARR 一致） */
    uint32_t duty;       /* 当前占空比 0~100 */
} PwmLedPriv;

/**
 * @brief 联合私有数据（根据 LED 类型使用不同成员）
 */
typedef struct {
    union {
        GpioLedPriv gpio;
        PwmLedPriv pwm;
    } data;
    uint8_t is_pwm : 1;    /* 1=PWM LED, 0=GPIO LED */
    uint8_t pwm_started;   /* PWM 是否已启动（避免重复启动） */
} Stm32LedPriv;

/* Private variables --------------------------------------------------------*/

/**
 * @brief STM32 LED GPIO 配置表
 */
static const GpioLedPriv s_gpio_priv[BSP_LED_MAX] = {
    [BSP_LED_1] = { .port = GPIOA, .pin = GPIO_PIN_13 },
    [BSP_LED_2] = { .port = GPIOA, .pin = GPIO_PIN_14 },
};

/**
 * @brief STM32 LED PWM 配置表（仅 PWM LED）
 */
static const PwmLedPriv s_pwm_priv[BSP_LED_MAX] = {
    [BSP_LED_3] = { .htim = &htim2, .channel = TIM_CHANNEL_1, .period = 2000 - 1, .duty = 100 },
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
static void stm32_led_set_duty(BspLedNum led, uint32_t duty);

/**
 * @brief STM32 LED 硬件操作函数表
 */
static const BspLedHwOps s_stm32_hw_ops = {
    .init     = stm32_led_init,
    .toggle   = stm32_led_toggle,
    .on       = stm32_led_on,
    .off      = stm32_led_off,
    .set_duty = stm32_led_set_duty,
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
        s_priv_instances[led].is_pwm = 0;

        /* 根据 LED 类型填充私有数据 */
        switch (led) {
        case BSP_LED_1:
        case BSP_LED_2:
            /* GPIO LED */
            s_priv_instances[led].is_pwm = 0;
            s_priv_instances[led].data.gpio.port = s_gpio_priv[led].port;
            s_priv_instances[led].data.gpio.pin  = s_gpio_priv[led].pin;
            break;

        case BSP_LED_3:
            /* PWM LED */
            s_priv_instances[led].is_pwm = 1;
            s_priv_instances[led].pwm_started = 1;
            s_priv_instances[led].data.pwm.htim    = (TIM_HandleTypeDef *)s_pwm_priv[led].htim;
            s_priv_instances[led].data.pwm.channel  = s_pwm_priv[led].channel;
            s_priv_instances[led].data.pwm.period   = s_pwm_priv[led].period;
            s_priv_instances[led].data.pwm.duty       = s_pwm_priv[led].duty;
            /* 启动 PWM 通道，默认占空比 0（熄灭） */
            HAL_TIM_PWM_Start(s_priv_instances[led].data.pwm.htim, s_priv_instances[led].data.pwm.channel);
            __HAL_TIM_SET_COMPARE(s_priv_instances[led].data.pwm.htim, s_priv_instances[led].data.pwm.channel, 0);
            break;

        default:
            break;
        }

        /* 注册到 BSP 通用层 */
        bsp_led_register(led, &s_stm32_hw_ops, &s_priv_instances[led]);
    }
}

/* Private functions --------------------------------------------------------*/

static void stm32_led_init(BspLedNum led)
{
    (void)led;
    /* GPIO 和 PWM 已在 MX_GPIO_Init() / MX_TIM2_Init() 中配置 */
}

static void stm32_led_toggle(BspLedNum led)
{
    BspLedDevice *dev = bsp_led_get_device(led);
    if (dev == NULL || dev->priv == NULL) return;
    Stm32LedPriv *p = (Stm32LedPriv *)dev->priv;

    if (p->is_pwm) {
        /* PWM LED: 取反当前占空比（0 <-> 已存储的 duty） */
        uint32_t curr = __HAL_TIM_GET_COMPARE(p->data.pwm.htim, p->data.pwm.channel);
        uint32_t next = (curr == 0) ? (p->data.pwm.period * p->data.pwm.duty) / 100 : 0;
        __HAL_TIM_SET_COMPARE(p->data.pwm.htim, p->data.pwm.channel, next);
    } else {
        HAL_GPIO_TogglePin(p->data.gpio.port, p->data.gpio.pin);
    }
}

static void stm32_led_on(BspLedNum led)
{
    BspLedDevice *dev = bsp_led_get_device(led);
    if (dev == NULL || dev->priv == NULL) return;
    Stm32LedPriv *p = (Stm32LedPriv *)dev->priv;

    if (p->is_pwm) {
        /* 使用已存储的占空比 */
        uint32_t compare = (p->data.pwm.period * p->data.pwm.duty) / 100;
        __HAL_TIM_SET_COMPARE(p->data.pwm.htim, p->data.pwm.channel, compare);
    } else {
        HAL_GPIO_WritePin(p->data.gpio.port, p->data.gpio.pin, GPIO_PIN_SET);
    }
}

static void stm32_led_off(BspLedNum led)
{
    BspLedDevice *dev = bsp_led_get_device(led);
    if (dev == NULL || dev->priv == NULL) return;
    Stm32LedPriv *p = (Stm32LedPriv *)dev->priv;

    if (p->is_pwm) {
        __HAL_TIM_SET_COMPARE(p->data.pwm.htim, p->data.pwm.channel, 0);
    } else {
        HAL_GPIO_WritePin(p->data.gpio.port, p->data.gpio.pin, GPIO_PIN_RESET);
    }
}

static void stm32_led_set_duty(BspLedNum led, uint32_t duty)
{
    BspLedDevice *dev = bsp_led_get_device(led);
    if (dev == NULL || dev->priv == NULL) return;
    Stm32LedPriv *p = (Stm32LedPriv *)dev->priv;

    if (!p->is_pwm) return;

    if (duty > 100) duty = 100;
    /* 保存占空比 */
    p->data.pwm.duty = duty;
    uint32_t compare = (p->data.pwm.period * duty) / 100;
    __HAL_TIM_SET_COMPARE(p->data.pwm.htim, p->data.pwm.channel, compare);
}

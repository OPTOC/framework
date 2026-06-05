/**
 * @file bsp_pwm.c
 * @brief BSP PWM 层实现
 * @details 直接操作寄存器，零业务逻辑
 */
#include "bsp_pwm.h"
#include "bsp_board_conf.h"
#include <string.h>

/* ============================================================
 * 内部类型定义
 * ============================================================ */

/**
 * @brief PWM 内部状态
 */
struct bsp_pwm_dev_s {
    TIM_TypeDef            *instance;      ///< 定时器外设基地址
    TIM_HandleTypeDef      handle;       ///< HAL 定时器句柄
    bsp_pwm_channel_t      channel;      ///< 通道号
    bsp_pwm_polarity_t     polarity;     ///< 极性
    uint32_t               resolution;   ///< 计数器分辨率
    uint32_t               frequency;    ///< 频率
    uint32_t               current_duty; ///< 当前占空比
    bsp_pwm_capture_callback_t capture_callback;  ///< 输入捕获回调
    void                  *capture_arg;   ///< 回调参数
};

/* ============================================================
 * 静态配置区域
 * ============================================================ */

#define BSP_PWM_MAX_DEVICES  8

static struct bsp_pwm_dev_s pwm_devices[BSP_PWM_MAX_DEVICES];
static uint8_t pwm_device_count = 0;

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 查找 PWM 设备
 */
static struct bsp_pwm_dev_s *bsp_pwm_find_by_instance(TIM_TypeDef *instance)
{
    for (uint8_t i = 0; i < pwm_device_count; i++) {
        if (pwm_devices[i].instance == instance) {
            return &pwm_devices[i];
        }
    }
    return NULL;
}

/**
 * @brief 获取通道对应的 TIM Channel
 */
static uint32_t bsp_pwm_channel_to_TIM(bsp_pwm_channel_t channel)
{
    switch (channel) {
        case BSP_PWM_CH1: return TIM_CHANNEL_1;
        case BSP_PWM_CH2: return TIM_CHANNEL_2;
        case BSP_PWM_CH3: return TIM_CHANNEL_3;
        case BSP_PWM_CH4: return TIM_CHANNEL_4;
        default:          return TIM_CHANNEL_1;
    }
}

/**
 * @brief 获取定时器时钟频率（Hz）
 * @details STM32F4 定时器时钟 = APB 时钟 × 2（当 APB 预分频器 != 1）
 *          - APB1: 42MHz × 2 = 84MHz → TIM2-7, TIM12-14
 *          - APB2: 84MHz × 2 = 168MHz → TIM1, TIM8-11
 */
static uint32_t bsp_pwm_get_timer_clock(TIM_TypeDef *instance)
{
    if (instance == TIM1 || instance == TIM8 ||
        instance == TIM9 || instance == TIM10 || instance == TIM11) {
        return 168000000UL;  /* APB2 定时器 */
    }
    return 84000000UL;       /* APB1 定时器 (TIM2-7, TIM12-14) */
}

/**
 * @brief 配置 GPIO 为 PWM 复用功能
 */
static void bsp_pwm_config_gpio(TIM_TypeDef *instance, bsp_pwm_channel_t channel)
{
    GPIO_InitTypeDef gpio_init = {0};
    uint16_t pin = 0;
    GPIO_TypeDef *port = NULL;
    uint8_t af = 0;

    /* 根据定时器和通道确定引脚 */
    if (instance == TIM3) {
        switch (channel) {
            case BSP_PWM_CH1:
                port = BSP_PWM_TIM3_CH1_PORT;
                pin  = BSP_PWM_TIM3_CH1_PIN;
                break;
            case BSP_PWM_CH2:
                port = BSP_PWM_TIM3_CH2_PORT;
                pin  = BSP_PWM_TIM3_CH2_PIN;
                break;
            default:
                return;
        }
        af = GPIO_AF2_TIM3;
    } else if (instance == TIM4) {
        switch (channel) {
            case BSP_PWM_CH1:
                port = BSP_PWM_TIM4_CH1_PORT;
                pin  = BSP_PWM_TIM4_CH1_PIN;
                break;
            case BSP_PWM_CH2:
                port = BSP_PWM_TIM4_CH2_PORT;
                pin  = BSP_PWM_TIM4_CH2_PIN;
                break;
            default:
                return;
        }
        af = GPIO_AF2_TIM4;
    } else {
        return;
    }

    BSP_GPIO_CLK_ENABLE(port);

    gpio_init.Pin       = pin;
    gpio_init.Mode      = GPIO_MODE_AF_PP;
    gpio_init.Pull      = GPIO_NOPULL;
    gpio_init.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio_init.Alternate = af;
    HAL_GPIO_Init(port, &gpio_init);
}

/* ============================================================
 * HAL 回调处理
 * ============================================================ */

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    /* PWM 脉冲完成回调（用于 DMA 模式） */
    (void)htim;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    struct bsp_pwm_dev_s *dev = bsp_pwm_find_by_instance(htim->Instance);
    if (dev == NULL || dev->capture_callback == NULL) {
        return;
    }

    bsp_pwm_channel_t ch;
    uint32_t period = 0;
    uint32_t duty = 0;

    /* 确定哪个通道触发 */
    if (htim->Channel == TIM_CHANNEL_1) {
        ch = BSP_PWM_CH1;
    } else if (htim->Channel == TIM_CHANNEL_2) {
        ch = BSP_PWM_CH2;
    } else if (htim->Channel == TIM_CHANNEL_3) {
        ch = BSP_PWM_CH3;
    } else {
        ch = BSP_PWM_CH4;
    }

    /* 读取捕获值 */
    if (ch == BSP_PWM_CH1) {
        period = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
        duty   = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
    } else if (ch == BSP_PWM_CH2) {
        period = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
        duty   = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_4);
    } else if (ch == BSP_PWM_CH3) {
        period = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
        duty   = 0;
    } else {
        period = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_4);
        duty   = 0;
    }

    dev->capture_callback(ch, period, duty, dev->capture_arg);
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

bsp_pwm_dev bsp_pwm_init(const bsp_pwm_config_t *config)
{
    if (config == NULL || config->instance == NULL) {
        return NULL;
    }

    if (pwm_device_count >= BSP_PWM_MAX_DEVICES) {
        return NULL;
    }

    /* 分配设备 */
    struct bsp_pwm_dev_s *dev = &pwm_devices[pwm_device_count++];
    memset(dev, 0, sizeof(*dev));

    dev->instance      = config->instance;
    dev->channel       = config->channel;
    dev->polarity      = config->polarity;
    dev->resolution    = config->resolution;
    dev->frequency     = config->frequency;
    dev->current_duty  = 0;

    /* 使能定时器时钟 */
    BSP_TIM_CLK_ENABLE(config->instance);

    /* 配置 GPIO 复用功能 */
    bsp_pwm_config_gpio(config->instance, config->channel);

    /* 配置定时器 */
    uint32_t tim_clock = bsp_pwm_get_timer_clock(config->instance);
    uint32_t prescaler = (tim_clock / (config->resolution * config->frequency)) - 1;
    uint32_t arr = config->resolution - 1;

    dev->handle.Instance           = config->instance;
    dev->handle.Init.Prescaler     = (uint16_t)prescaler;
    dev->handle.Init.CounterMode   = TIM_COUNTERMODE_UP;
    dev->handle.Init.Period        = (uint16_t)arr;
    dev->handle.Init.ClockDivision  = TIM_CLOCKDIVISION_DIV1;
    dev->handle.Init.RepetitionCounter = 0;

    if (HAL_TIM_PWM_Init(&dev->handle) != HAL_OK) {
        pwm_device_count--;
        return NULL;
    }

    /* 配置 PWM 输出 */
    TIM_OC_InitTypeDef oc_config = {0};
    oc_config.OCMode       = TIM_OCMODE_PWM1;
    oc_config.Pulse        = 0;  /* 初始占空比 0 */
    oc_config.OCPolarity   = (config->polarity == BSP_PWM_POLARITY_INVERTED)
                             ? TIM_OCPOLARITY_LOW : TIM_OCPOLARITY_HIGH;
    oc_config.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    oc_config.OCFastMode   = TIM_OCFAST_DISABLE;
    oc_config.OCIdleState  = TIM_OCIDLESTATE_RESET;
    oc_config.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    uint32_t tim_ch = bsp_pwm_channel_to_TIM(config->channel);
    if (HAL_TIM_PWM_ConfigChannel(&dev->handle, &oc_config, tim_ch) != HAL_OK) {
        pwm_device_count--;
        return NULL;
    }

    /* 启动 PWM 输出 */
    HAL_TIM_PWM_Start(&dev->handle, tim_ch);

    return dev;
}

bsp_ret_t bsp_pwm_deinit(bsp_pwm_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    uint32_t tim_ch = bsp_pwm_channel_to_TIM(dev->channel);
    HAL_TIM_PWM_Stop(&dev->handle, tim_ch);
    HAL_TIM_PWM_DeInit(&dev->handle);

    return BSP_OK;
}

bsp_ret_t bsp_pwm_set_duty(bsp_pwm_dev dev, uint32_t duty)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    /* 限制占空比范围 */
    if (duty > dev->resolution) {
        duty = dev->resolution;
    }

    /* 同步更新同一 TIM 上的所有通道的占空比
     * 解决: 同 TIM 多通道共享 sweep 时, 只更新当前通道会导致其他通道保持 0% */
    for (uint8_t i = 0; i < pwm_device_count; i++) {
        if (pwm_devices[i].instance == dev->instance) {
            uint32_t tim_ch = bsp_pwm_channel_to_TIM(pwm_devices[i].channel);
            __HAL_TIM_SET_COMPARE(&pwm_devices[i].handle, tim_ch, (uint16_t)duty);
            pwm_devices[i].current_duty = duty;
        }
    }

    return BSP_OK;
}

uint32_t bsp_pwm_get_duty(bsp_pwm_dev dev)
{
    if (dev == NULL) {
        return 0;
    }

    uint32_t tim_ch = bsp_pwm_channel_to_TIM(dev->channel);
    return __HAL_TIM_GET_COMPARE(&dev->handle, tim_ch);
}

bsp_ret_t bsp_pwm_set_frequency(bsp_pwm_dev dev, uint32_t frequency)
{
    if (dev == NULL || frequency == 0) {
        return BSP_ERR;
    }

    uint32_t arr = dev->resolution - 1;
    uint32_t prescaler = (168000000UL / (dev->resolution * frequency)) - 1;

    __HAL_TIM_SET_AUTORELOAD(&dev->handle, (uint16_t)arr);
    __HAL_TIM_SET_PRESCALER(&dev->handle, (uint16_t)prescaler);
    dev->frequency = frequency;

    return BSP_OK;
}

uint32_t bsp_pwm_get_frequency(bsp_pwm_dev dev)
{
    if (dev == NULL) {
        return 0;
    }
    return dev->frequency;
}

bsp_ret_t bsp_pwm_start(bsp_pwm_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    uint32_t tim_ch = bsp_pwm_channel_to_TIM(dev->channel);
    HAL_TIM_PWM_Start(&dev->handle, tim_ch);

    return BSP_OK;
}

/**
 * @brief 在已初始化的定时器上添加一个通道
 * @details 复用 existing_dev 的 handle，避免重复调用 HAL_TIM_PWM_Init
 *          新通道的 dev 共享相同的 handle.Instance（TIM），但 channel 不同
 */
bsp_pwm_dev bsp_pwm_add_channel(bsp_pwm_dev existing_dev,
                                bsp_pwm_channel_t channel,
                                bsp_pwm_polarity_t polarity)
{
    if (existing_dev == NULL) {
        return NULL;
    }
    if (pwm_device_count >= BSP_PWM_MAX_DEVICES) {
        return NULL;
    }

    /* 分配新设备（共享 existing_dev 的 TIM 配置） */
    struct bsp_pwm_dev_s *dev = &pwm_devices[pwm_device_count++];
    memset(dev, 0, sizeof(*dev));

    dev->instance      = existing_dev->instance;
    dev->channel       = channel;
    dev->polarity      = polarity;
    dev->resolution    = existing_dev->resolution;
    dev->frequency     = existing_dev->frequency;
    dev->current_duty  = 0;

    /* 复用 existing_dev 的 handle（关键的修复点！） */
    /* 这样新通道的 HAL_TIM_PWM_ConfigChannel 和 HAL_TIM_PWM_Start
       会作用在同一个 TIM 句柄上，state 跟踪一致 */
    memcpy(&dev->handle, &existing_dev->handle, sizeof(dev->handle));
    /* ChannelState 数组对同一 handle 是共享的，所以新通道能看到 READY 状态 */

    /* 配置新通道的 GPIO */
    bsp_pwm_config_gpio(dev->instance, channel);

    /* 配置新通道的 OC 参数 */
    TIM_OC_InitTypeDef oc_config = {0};
    oc_config.OCMode       = TIM_OCMODE_PWM1;
    oc_config.Pulse        = 0;
    oc_config.OCPolarity   = (polarity == BSP_PWM_POLARITY_INVERTED)
                             ? TIM_OCPOLARITY_LOW : TIM_OCPOLARITY_HIGH;
    oc_config.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    oc_config.OCFastMode   = TIM_OCFAST_DISABLE;
    oc_config.OCIdleState  = TIM_OCIDLESTATE_RESET;
    oc_config.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    uint32_t tim_ch = bsp_pwm_channel_to_TIM(channel);
    if (HAL_TIM_PWM_ConfigChannel(&dev->handle, &oc_config, tim_ch) != HAL_OK) {
        pwm_device_count--;
        return NULL;
    }

    /* 启动新通道输出 */
    HAL_TIM_PWM_Start(&dev->handle, tim_ch);

    return dev;
}

bsp_ret_t bsp_pwm_stop(bsp_pwm_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    uint32_t tim_ch = bsp_pwm_channel_to_TIM(dev->channel);
    HAL_TIM_PWM_Stop(&dev->handle, tim_ch);

    return BSP_OK;
}

bsp_ret_t bsp_pwm_register_capture_callback(bsp_pwm_dev dev,
                                            bsp_pwm_capture_callback_t callback,
                                            void *arg)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    dev->capture_callback = callback;
    dev->capture_arg = arg;

    /* 配置输入捕获 */
    TIM_IC_InitTypeDef ic_config = {0};
    ic_config.ICPolarity  = TIM_ICPOLARITY_RISING;
    ic_config.ICSelection = TIM_ICSELECTION_DIRECTTI;
    ic_config.ICPrescaler = TIM_ICPSC_DIV1;
    ic_config.ICFilter    = 0;

    uint32_t tim_ch = bsp_pwm_channel_to_TIM(dev->channel);
    if (HAL_TIM_IC_ConfigChannel(&dev->handle, &ic_config, tim_ch) != HAL_OK) {
        return BSP_ERR;
    }

    /* 启动输入捕获 */
    HAL_TIM_IC_Start(&dev->handle, tim_ch);

    return BSP_OK;
}

TIM_HandleTypeDef *bsp_pwm_get_timer_handle(bsp_pwm_dev dev)
{
    if (dev == NULL) {
        return NULL;
    }
    return &dev->handle;
}

TIM_TypeDef *bsp_pwm_get_instance(bsp_pwm_dev dev)
{
    if (dev == NULL) {
        return NULL;
    }
    return dev->instance;
}
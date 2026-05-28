/**
 * @file bsp_gpio.c
 * @brief BSP GPIO 层实现
 * @details 直接操作寄存器，零业务逻辑
 */
#include "bsp_gpio.h"
#include "bsp_board_conf.h"
#include <string.h>

/* ============================================================
 * 内部类型定义
 * ============================================================ */

/**
 * @brief GPIO 内部状态
 */
struct bsp_gpio_dev_s {
    GPIO_TypeDef     *port;          ///< GPIO 端口
    uint16_t          pin;           ///< GPIO 引脚
    bsp_gpio_mode_t   mode;           ///< 工作模式
    bsp_gpio_speed_t  speed;         ///< 输出速度
    IRQn_Type         irq;           ///< 中断号
    bsp_gpio_callback_t callback;    ///< 中断回调
    void             *callback_arg; ///< 回调参数
    uint8_t           exti_line;     ///< EXTI 线
};

/* ============================================================
 * 静态配置区域 - 可根据需求扩展设备数量
 * ============================================================ */

#define BSP_GPIO_MAX_DEVICES  16

static struct bsp_gpio_dev_s gpio_devices[BSP_GPIO_MAX_DEVICES];
static uint8_t gpio_device_count = 0;

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 获取 GPIO 端口对应的时钟
 */
static void bsp_gpio_enable_clock(GPIO_TypeDef *port)
{
    BSP_GPIO_CLK_ENABLE(port);
}

/**
 * @brief 转换 GPIO 模式
 */
static uint32_t bsp_gpio_convert_mode(bsp_gpio_mode_t mode)
{
    switch (mode) {
        case BSP_GPIO_MODE_IN_FLOATING:
            return GPIO_MODE_INPUT;
        case BSP_GPIO_MODE_IN_PULLUP:
            return GPIO_MODE_INPUT;
        case BSP_GPIO_MODE_IN_PULLDOWN:
            return GPIO_MODE_INPUT;
        case BSP_GPIO_MODE_OUT_PP:
            return GPIO_MODE_OUTPUT_PP;
        case BSP_GPIO_MODE_OUT_OD:
            return GPIO_MODE_OUTPUT_OD;
        case BSP_GPIO_MODE_AF_PP:
            return GPIO_MODE_AF_PP;
        case BSP_GPIO_MODE_AF_OD:
            return GPIO_MODE_AF_OD;
        case BSP_GPIO_MODE_ANALOG:
            return GPIO_MODE_ANALOG;
        default:
            return GPIO_MODE_INPUT;
    }
}

/**
 * @brief 转换 GPIO 速度
 */
static uint32_t bsp_gpio_convert_speed(bsp_gpio_speed_t speed)
{
    switch (speed) {
        case BSP_GPIO_SPEED_LOW:
            return GPIO_SPEED_FREQ_LOW;
        case BSP_GPIO_SPEED_MEDIUM:
            return GPIO_SPEED_FREQ_MEDIUM;
        case BSP_GPIO_SPEED_FAST:
            return GPIO_SPEED_FREQ_HIGH;
        case BSP_GPIO_SPEED_HIGH:
            return GPIO_SPEED_FREQ_HIGH;
        default:
            return GPIO_SPEED_FREQ_MEDIUM;
    }
}

/**
 * @brief 获取 GPIO 引脚对应的 EXTI 线
 */
static uint8_t bsp_gpio_get_exti_line(uint16_t pin)
{
    /* 根据引脚号计算 EXTI 线 */
    switch (pin) {
        case GPIO_PIN_0:  return EXTI0_IRQn;
        case GPIO_PIN_1:  return EXTI1_IRQn;
        case GPIO_PIN_2:  return EXTI2_IRQn;
        case GPIO_PIN_3:  return EXTI3_IRQn;
        case GPIO_PIN_4:  return EXTI4_IRQn;
        case GPIO_PIN_5:
        case GPIO_PIN_6:
        case GPIO_PIN_7:
        case GPIO_PIN_8:
        case GPIO_PIN_9:  return EXTI9_5_IRQn;
        case GPIO_PIN_10:
        case GPIO_PIN_11:
        case GPIO_PIN_12:
        case GPIO_PIN_13:
        case GPIO_PIN_14:
        case GPIO_PIN_15: return EXTI15_10_IRQn;
        default:          return EXTI0_IRQn;
    }
}

/**
 * @brief 查找引脚对应的 GPIO 设备
 */
static struct bsp_gpio_dev_s *bsp_gpio_find_by_pin(uint16_t pin)
{
    for (uint8_t i = 0; i < gpio_device_count; i++) {
        if (gpio_devices[i].pin == pin) {
            return &gpio_devices[i];
        }
    }
    return NULL;
}

/* ============================================================
 * EXTI 中断处理
 * ============================================================ */

/**
 * @brief 通用 EXTI 中断处理函数
 */
void bsp_gpio_exti_handler(uint16_t pin)
{
    struct bsp_gpio_dev_s *dev = bsp_gpio_find_by_pin(pin);
    if (dev == NULL || dev->callback == NULL) {
        return;
    }

    /* 读取当前引脚状态 */
    bsp_gpio_state_t state = (HAL_GPIO_ReadPin(dev->port, pin) == GPIO_PIN_SET)
                             ? BSP_GPIO_HIGH : BSP_GPIO_LOW;

    /* 调用回调 */
    dev->callback(pin, state, dev->callback_arg);
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

bsp_gpio_dev bsp_gpio_init(const bsp_gpio_config_t *config)
{
    if (config == NULL || config->port == NULL || config->pin == 0) {
        return NULL;
    }

    if (gpio_device_count >= BSP_GPIO_MAX_DEVICES) {
        return NULL;
    }

    /* 使能 GPIO 时钟 */
    bsp_gpio_enable_clock(config->port);

    /* 初始化 GPIO */
    GPIO_InitTypeDef gpio_init = {0};
    gpio_init.Pin   = config->pin;
    gpio_init.Mode  = bsp_gpio_convert_mode(config->mode);
    gpio_init.Speed = bsp_gpio_convert_speed(config->speed);

    /* 配置上下拉 */
    if (config->mode == BSP_GPIO_MODE_IN_PULLUP) {
        gpio_init.Pull = GPIO_PULLUP;
    } else if (config->mode == BSP_GPIO_MODE_IN_PULLDOWN) {
        gpio_init.Pull = GPIO_PULLDOWN;
    } else {
        gpio_init.Pull = GPIO_NOPULL;
    }

    HAL_GPIO_Init(config->port, &gpio_init);

    /* 分配设备 */
    struct bsp_gpio_dev_s *dev = &gpio_devices[gpio_device_count++];
    dev->port      = config->port;
    dev->pin       = config->pin;
    dev->mode      = config->mode;
    dev->speed     = config->speed;
    dev->callback  = NULL;
    dev->callback_arg = NULL;
    dev->irq       = bsp_gpio_get_exti_line(config->pin);

    /* 计算 EXTI 线号 */
    uint32_t pin_pos;
    for (pin_pos = 0; pin_pos < 16; pin_pos++) {
        if (config->pin & (1 << pin_pos)) {
            break;
        }
    }
    dev->exti_line = (uint8_t)pin_pos;

    return dev;
}

bsp_gpio_state_t bsp_gpio_read(bsp_gpio_dev dev)
{
    if (dev == NULL) {
        return BSP_GPIO_LOW;
    }

    GPIO_PinState state = HAL_GPIO_ReadPin(dev->port, dev->pin);
    return (state == GPIO_PIN_SET) ? BSP_GPIO_HIGH : BSP_GPIO_LOW;
}

bsp_ret_t bsp_gpio_write(bsp_gpio_dev dev, bsp_gpio_state_t state)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    GPIO_PinState pin_state = (state == BSP_GPIO_HIGH) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(dev->port, dev->pin, pin_state);
    return BSP_OK;
}

bsp_ret_t bsp_gpio_toggle(bsp_gpio_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    HAL_GPIO_TogglePin(dev->port, dev->pin);
    return BSP_OK;
}

bsp_ret_t bsp_gpio_interrupt(bsp_gpio_dev dev, bsp_gpio_it_type_t type,
                             bsp_gpio_callback_t callback, void *arg)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    /* 保存回调 */
    dev->callback = callback;
    dev->callback_arg = arg;

    /* 配置 EXTI */
    uint32_t mode;
    switch (type) {
        case BSP_GPIO_IT_RISING:
            mode = GPIO_MODE_IT_RISING;
            break;
        case BSP_GPIO_IT_FALLING:
            mode = GPIO_MODE_IT_FALLING;
            break;
        case BSP_GPIO_IT_BOTH:
            mode = GPIO_MODE_IT_RISING_FALLING;
            break;
        default:
            return BSP_ERR;
    }

    /* 配置为中断模式 */
    GPIO_InitTypeDef gpio_init = {0};
    gpio_init.Pin   = dev->pin;
    gpio_init.Mode  = mode;
    gpio_init.Pull  = GPIO_NOPULL;
    HAL_GPIO_Init(dev->port, &gpio_init);

    return BSP_OK;
}

bsp_ret_t bsp_gpio_interrupt_enable(bsp_gpio_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    /* 使能 EXTI 中断 */
    switch (dev->exti_line) {
        case 0:  HAL_NVIC_EnableIRQ(EXTI0_IRQn); break;
        case 1:  HAL_NVIC_EnableIRQ(EXTI1_IRQn); break;
        case 2:  HAL_NVIC_EnableIRQ(EXTI2_IRQn); break;
        case 3:  HAL_NVIC_EnableIRQ(EXTI3_IRQn); break;
        case 4:  HAL_NVIC_EnableIRQ(EXTI4_IRQn); break;
        case 5: case 6: case 7: case 8: case 9:
            HAL_NVIC_EnableIRQ(EXTI9_5_IRQn); break;
        default:
            HAL_NVIC_EnableIRQ(EXTI15_10_IRQn); break;
    }

    /* 设置优先级 */
    uint32_t irq = (dev->exti_line <= 4) ? (EXTI0_IRQn + dev->exti_line)
                                         : EXTI9_5_IRQn;
    HAL_NVIC_SetPriority(irq, BSP_NVIC_PRIORITY_GPIO_EXTI, 0);

    return BSP_OK;
}

bsp_ret_t bsp_gpio_interrupt_disable(bsp_gpio_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    /* 禁用 EXTI 中断 */
    switch (dev->exti_line) {
        case 0:  HAL_NVIC_DisableIRQ(EXTI0_IRQn); break;
        case 1:  HAL_NVIC_DisableIRQ(EXTI1_IRQn); break;
        case 2:  HAL_NVIC_DisableIRQ(EXTI2_IRQn); break;
        case 3:  HAL_NVIC_DisableIRQ(EXTI3_IRQn); break;
        case 4:  HAL_NVIC_DisableIRQ(EXTI4_IRQn); break;
        case 5: case 6: case 7: case 8: case 9:
            HAL_NVIC_DisableIRQ(EXTI9_5_IRQn); break;
        default:
            HAL_NVIC_DisableIRQ(EXTI15_10_IRQn); break;
    }

    return BSP_OK;
}

bsp_ret_t bsp_gpio_deinit(bsp_gpio_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    /* 禁用中断 */
    bsp_gpio_interrupt_disable(dev);

    /* 复位 GPIO */
    HAL_GPIO_DeInit(dev->port, dev->pin);

    /* 清除回调 */
    dev->callback = NULL;
    dev->callback_arg = NULL;

    return BSP_OK;
}

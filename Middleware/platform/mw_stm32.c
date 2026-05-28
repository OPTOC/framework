/**
 * @file mw_stm32.c
 * @brief Middleware 层 STM32 平台实现
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 *         平台相关代码仅限此文件
 */
#include "mw.h"
#include "bsp_board.h"
#include "bsp_gpio.h"
#include "stm32f4xx_hal.h"

/* ============================================================
 * 平台设备映射
 * ============================================================ */

/* GPIO 设备映射表 */
typedef struct {
    bsp_gpio_dev gpio;   /* 底层 BSP GPIO 设备 */
} gpio_device_t;

static gpio_device_t gpio_devices[8];
static uint8_t gpio_device_count = 0;

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 分配一个 Middleware GPIO 设备
 */
static mw_dev_t alloc_gpio_device(bsp_gpio_dev gpio)
{
    if (gpio_device_count >= 8) {
        return NULL;
    }
    gpio_devices[gpio_device_count].gpio = gpio;
    return (mw_dev_t)&gpio_devices[gpio_device_count++];
}

/* ============================================================
 * GPIO 操作实现
 * ============================================================ */

mw_gpio_state_t mw_gpio_read(mw_dev_t dev)
{
    if (dev == NULL) {
        return MW_GPIO_LOW;
    }
    gpio_device_t *gpio_dev = (gpio_device_t *)dev;
    return (mw_gpio_state_t)bsp_gpio_read(gpio_dev->gpio);
}

void mw_gpio_write(mw_dev_t dev, mw_gpio_state_t state)
{
    if (dev == NULL) {
        return;
    }
    gpio_device_t *gpio_dev = (gpio_device_t *)dev;
    bsp_gpio_write(gpio_dev->gpio, (bsp_gpio_state_t)state);
}

void mw_gpio_toggle(mw_dev_t dev)
{
    if (dev == NULL) {
        return;
    }
    gpio_device_t *gpio_dev = (gpio_device_t *)dev;
    bsp_gpio_toggle(gpio_dev->gpio);
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

/* 静态存储已分配的设备 */
static mw_dev_t mw_led_status_dev = NULL;
static mw_dev_t mw_led_error_dev = NULL;
static mw_dev_t mw_btn_user_dev = NULL;

mw_dev_t mw_get_led_status(void)
{
    return mw_led_status_dev;
}

mw_dev_t mw_get_led_error(void)
{
    return mw_led_error_dev;
}

mw_dev_t mw_get_btn_user(void)
{
    return mw_btn_user_dev;
}

/* ============================================================
 * 时间接口实现
 * ============================================================ */

app_time_t mw_time_get_ms(void)
{
    return HAL_GetTick();
}

uint64_t mw_time_get_us(void)
{
    return (uint64_t)HAL_GetTick() * 1000;
}

/* ============================================================
 * Middleware 初始化
 * ============================================================ */

void mw_init(void)
{
    gpio_device_count = 0;

    /* 获取 BSP 层设备并映射到 Middleware */
    bsp_gpio_dev bsp_led_status = bsp_board_get_led_status();
    bsp_gpio_dev bsp_led_error = bsp_board_get_led_error();
    bsp_gpio_dev bsp_btn_user = bsp_board_get_btn_user();

    if (bsp_led_status != NULL) {
        mw_led_status_dev = alloc_gpio_device(bsp_led_status);
    }
    if (bsp_led_error != NULL) {
        mw_led_error_dev = alloc_gpio_device(bsp_led_error);
    }
    if (bsp_btn_user != NULL) {
        mw_btn_user_dev = alloc_gpio_device(bsp_btn_user);
    }
}

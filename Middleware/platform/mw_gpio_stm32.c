/**
 * @file mw_gpio_stm32.c
 * @brief Middleware 层 GPIO 设备 STM32 平台实现
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 *         平台相关代码仅限此文件
 */
#include "mw_gpio_stm32.h"
#include "bsp_gpio.h"
#include "bsp_gpio_board.h"
#include <string.h>

#define MW_GPIO_POOL_SIZE 8

/* ============================================================
 * 设备池
 * ============================================================ */

typedef struct {
    bsp_gpio_dev gpio;
} mw_gpio_pool_item_t;

static mw_gpio_pool_item_t gpio_pool[MW_GPIO_POOL_SIZE];
static uint8_t gpio_pool_count = 0;

/* 静态存储已分配的设备 */
static mw_dev_t dev_led_status = NULL;
static mw_dev_t dev_led_error = NULL;
static mw_dev_t dev_btn_user = NULL;

/* ============================================================
 * 内部函数
 * ============================================================ */

static mw_dev_t mw_gpio_alloc(bsp_gpio_dev gpio)
{
    if (gpio == NULL || gpio_pool_count >= MW_GPIO_POOL_SIZE) {
        return NULL;
    }
    gpio_pool[gpio_pool_count].gpio = gpio;
    return (mw_dev_t)&gpio_pool[gpio_pool_count++];
}

/* ============================================================
 * GPIO 操作实现
 * ============================================================ */

mw_gpio_state_t mw_gpio_read(mw_dev_t dev)
{
    if (dev == NULL) {
        return MW_GPIO_LOW;
    }
    mw_gpio_pool_item_t *item = (mw_gpio_pool_item_t *)dev;
    return (mw_gpio_state_t)bsp_gpio_read(item->gpio);
}

void mw_gpio_write(mw_dev_t dev, mw_gpio_state_t state)
{
    if (dev == NULL) {
        return;
    }
    mw_gpio_pool_item_t *item = (mw_gpio_pool_item_t *)dev;
    bsp_gpio_write(item->gpio, (bsp_gpio_state_t)state);
}

void mw_gpio_toggle(mw_dev_t dev)
{
    if (dev == NULL) {
        return;
    }
    mw_gpio_pool_item_t *item = (mw_gpio_pool_item_t *)dev;
    bsp_gpio_toggle(item->gpio);
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

mw_dev_t mw_gpio_get_led_status(void)
{
    return dev_led_status;
}

mw_dev_t mw_gpio_get_led_error(void)
{
    return dev_led_error;
}

mw_dev_t mw_gpio_get_btn_user(void)
{
    return dev_btn_user;
}

/* ============================================================
 * 初始化
 * ============================================================ */

void mw_gpio_stm32_init(void)
{
    gpio_pool_count = 0;
    dev_led_status = mw_gpio_alloc(bsp_board_get_led_status());
    dev_led_error = mw_gpio_alloc(bsp_board_get_led_error());
    dev_btn_user = mw_gpio_alloc(bsp_board_get_btn_user());
}
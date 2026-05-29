/**
 * @file bsp_gpio_board.c
 * @brief BSP 板级 GPIO 设备实现
 * @details 板级 GPIO 设备初始化和获取
 */
#include "bsp_gpio_board.h"
#include "bsp_board_conf.h"

/* ============================================================
 * 板级设备定义
 * ============================================================ */

/* LED 设备 */
bsp_gpio_dev led_status_dev = NULL;
bsp_gpio_dev led_error_dev = NULL;

/* 按键设备 */
bsp_gpio_dev btn_user_dev = NULL;

/* ============================================================
 * 板级 GPIO 初始化实现
 * ============================================================ */

bsp_ret_t bsp_gpio_board_init(void)
{
    /* 初始化 LED */
    bsp_gpio_config_t led_config = {
        .port   = BSP_LED_STATUS_PORT,
        .pin    = BSP_LED_STATUS_PIN,
        .mode   = BSP_GPIO_MODE_OUT_PP,
        .speed  = BSP_GPIO_SPEED_MEDIUM,
    };
    led_status_dev = bsp_gpio_init(&led_config);
    if (led_status_dev == NULL) {
        return BSP_ERR;
    }

    led_config.port = BSP_LED_ERROR_PORT;
    led_config.pin  = BSP_LED_ERROR_PIN;
    led_error_dev = bsp_gpio_init(&led_config);
    if (led_error_dev == NULL) {
        return BSP_ERR;
    }

    /* 初始化按键 */
    bsp_gpio_config_t btn_config = {
        .port   = BSP_BTN_USER_PORT,
        .pin    = BSP_BTN_USER_PIN,
        .mode   = BSP_GPIO_MODE_IN_PULLUP,
        .speed  = BSP_GPIO_SPEED_LOW,
    };
    btn_user_dev = bsp_gpio_init(&btn_config);
    if (btn_user_dev == NULL) {
        return BSP_ERR;
    }

    return BSP_OK;
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

bsp_gpio_dev bsp_board_get_led_status(void)
{
    return led_status_dev;
}

bsp_gpio_dev bsp_board_get_led_error(void)
{
    return led_error_dev;
}

bsp_gpio_dev bsp_board_get_btn_user(void)
{
    return btn_user_dev;
}
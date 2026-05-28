/**
 * @file app_led.c
 * @brief APP 层 LED 应用实现
 * @details 1Hz LED 翻转业务逻辑。完全平台无关，仅依赖 Middleware 接口。
 */
#include "app_led.h"

/* ============================================================
 * 默认配置
 * ============================================================ */

#define APP_LED_DEFAULT_PERIOD_MS  500  /* 1Hz 翻转 = 500ms 半周期 */

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 获取 GPIO 设备
 */
static mw_dev_t app_led_get_device(void)
{
    return mw_get_led_status();
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

void app_led_init(app_led_t *led)
{
    if (led == NULL) {
        return;
    }

    /* 通过 Middleware 获取设备（平台无关） */
    led->gpio = app_led_get_device();
    led->state = APP_LED_OFF;
    led->last_toggle = mw_time_get_ms();
    led->period_ms = APP_LED_DEFAULT_PERIOD_MS;

    /* 初始状态：点亮 */
    if (led->gpio != NULL) {
        mw_gpio_write(led->gpio, MW_GPIO_HIGH);
        led->state = APP_LED_ON;
    }
}

void app_led_update(app_led_t *led)
{
    if (led == NULL || led->gpio == NULL) {
        return;
    }

    app_time_t now = mw_time_get_ms();

    /* 到达翻转周期 */
    if ((now - led->last_toggle) >= led->period_ms) {
        app_led_toggle(led);
        led->last_toggle = now;
    }
}

void app_led_set(app_led_t *led, bool on)
{
    if (led == NULL || led->gpio == NULL) {
        return;
    }

    mw_gpio_write(led->gpio, on ? MW_GPIO_HIGH : MW_GPIO_LOW);
    led->state = on ? APP_LED_ON : APP_LED_OFF;
}

void app_led_toggle(app_led_t *led)
{
    if (led == NULL || led->gpio == NULL) {
        return;
    }

    mw_gpio_toggle(led->gpio);
    led->state = (led->state == APP_LED_ON) ? APP_LED_OFF : APP_LED_ON;
}

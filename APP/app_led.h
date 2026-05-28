/**
 * @file app_led.h
 * @brief APP 层 LED 应用
 * @details 1Hz LED 翻转业务逻辑。完全平台无关，仅依赖 Middleware 接口。
 */
#ifndef APP_LED_H
#define APP_LED_H

#include "app.h"
#include "mw.h"

/* ============================================================
 * 类型定义
 * ============================================================ */

/**
 * @brief LED 状态
 */
typedef enum {
    APP_LED_OFF = 0,
    APP_LED_ON  = 1,
} app_led_state_t;

/**
 * @brief LED 控制器
 */
typedef struct {
    mw_dev_t         gpio;        /* GPIO 设备（通过 Middleware 获取） */
    app_led_state_t  state;       /* 当前状态 */
    app_time_t       last_toggle; /* 上次翻转时间 */
    uint32_t         period_ms;   /* 翻转周期（毫秒） */
} app_led_t;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 初始化 LED 应用
 * @param led       LED 控制器指针
 * @param dev_type  设备类型（使用哪个 LED）
 */
void app_led_init(app_led_t *led);

/**
 * @brief 更新 LED 状态（应周期性调用）
 * @param led LED 控制器指针
 */
void app_led_update(app_led_t *led);

/**
 * @brief 设置 LED 状态
 * @param led  LED 控制器指针
 * @param on   true=点亮, false=熄灭
 */
void app_led_set(app_led_t *led, bool on);

/**
 * @brief 强制翻转 LED
 * @param led LED 控制器指针
 */
void app_led_toggle(app_led_t *led);

#endif /* APP_LED_H */

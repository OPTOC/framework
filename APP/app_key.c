/**
 * @file app_key.c
 * @brief APP 层按键应用 - 单按键封装实现
 * @details 默认注册 MW_LOG_I(TAG, ...) 调试回调，方便直接验证；
 *          业务可通过 app_key_register_callback() 替换为自定义处理。
 */
#include "app_key.h"
#include "mw.h"
#include "debug.h"

#define TAG "KEY"
/* ============================================================
 * 内部：默认事件回调
 * ============================================================ */

static const char *app_key_event_name(button_event_t evt)
{
    switch (evt) {
    case BTN_EVT_PRESS_DOWN:         return "PRESS_DOWN";
    case BTN_EVT_PRESS_UP:           return "PRESS_UP";
    case BTN_EVT_SINGLE_CLICK:       return "SINGLE_CLICK";
    case BTN_EVT_DOUBLE_CLICK:       return "DOUBLE_CLICK";
    case BTN_EVT_LONG_PRESS_START:   return "LONG_PRESS_START";
    case BTN_EVT_LONG_PRESS_REPEAT:  return "LONG_PRESS_REPEAT";
    case BTN_EVT_LONG_PRESS_RELEASE: return "LONG_PRESS_RELEASE";
    default:                         return "UNKNOWN";
    }
}

static void app_key_default_cb(button_event_t evt, void *user_arg)
{
    (void)user_arg;
    MW_LOG_I(TAG, "%s", app_key_event_name(evt));
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

void app_key_init(app_key_t *k)
{
    if (k == NULL) {
        return;
    }

    mw_dev_t dev = mw_get_btn_user();
    if (dev == NULL) {
        MW_LOG_E(TAG, "init: btn device not ready (mw_get_btn_user()==NULL)");
        /* 仍 init 一个空 button，避免 update 时空指针；
         * update 内部会判 gpio==NULL 早退。 */
        button_init(&k->core, NULL, true);
        return;
    }

    /* 按键硬件为低电平有效（上拉输入） */
    if (button_init(&k->core, dev, true) != APP_OK) {
        MW_LOG_E(TAG, "init FAIL");
        return;
    }

    /* 默认注册调试打印回调 */
    button_register_callback(&k->core, app_key_default_cb, NULL);

    /* 打印一次初始电平（按下=0，释放=1） */
    mw_gpio_state_t level = mw_gpio_read(dev);
    MW_LOG_I(TAG, "init ok, level=%d (1=released, 0=pressed)",
             (int)(level == MW_GPIO_HIGH ? 1 : 0));
}

void app_key_update(app_key_t *k)
{
    if (k == NULL) {
        return;
    }
    button_tick(&k->core);
}

void app_key_register_callback(app_key_t *k, button_event_cb_t cb, void *arg)
{
    if (k == NULL) {
        return;
    }
    if (cb == NULL) {
        /* 传 NULL 表示恢复默认 */
        button_register_callback(&k->core, app_key_default_cb, NULL);
    } else {
        button_register_callback(&k->core, cb, arg);
    }
}

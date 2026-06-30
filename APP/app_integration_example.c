/**
 * @file app_integration_example.c
 * @brief IMU + 按键集成示例实现
 */
#include "app_integration_example.h"
#include "mw.h"
#include "debug.h"

#define TAG "INTEG"

/* ============================================================
 * 内部数据
 * ============================================================ */

/* 为了方便，这里用一个静态变量存 IMU 指针
 * 实际项目中可以根据架构调整
 */
static app_imu_t *s_imu_ptr = NULL;

/* ============================================================
 * 按键回调
 * ============================================================ */

static void integration_key_cb(button_event_t evt, void *user_arg)
{
    (void)user_arg;
    uint32_t now = mw_time_get_ms();

    /* 根据按键事件，转发给 IMU 校准 */
    switch (evt) {
    case BTN_EVT_PRESS_DOWN:
        MW_LOG_D(TAG, "BTN DOWN -> IMU cal");
        if (s_imu_ptr != NULL) {
            app_imu_on_button_down(s_imu_ptr, now);
        }
        break;

    case BTN_EVT_PRESS_UP:
        MW_LOG_D(TAG, "BTN UP -> IMU cal");
        if (s_imu_ptr != NULL) {
            app_imu_on_button_up(s_imu_ptr, now);
        }
        break;

    case BTN_EVT_SINGLE_CLICK:
        MW_LOG_I(TAG, "BTN CLICK");
        break;

    case BTN_EVT_LONG_PRESS_START:
        MW_LOG_I(TAG, "BTN LONG PRESS START");
        break;

    default:
        break;
    }
}

/* ============================================================
 * 公共 API
 * ============================================================ */

void app_integration_init(app_integration_t *integ, app_imu_t *imu_ptr)
{
    if (integ == NULL) {
        return;
    }

    /* 保存 IMU 指针 */
    s_imu_ptr = imu_ptr;
    integ->imu_ptr = imu_ptr;

    /* 初始化按键 */
    app_key_init(&integ->key);

    /* 注册我们的回调 */
    app_key_register_callback(&integ->key, integration_key_cb, integ);

    integ->initialized = true;
    MW_LOG_I(TAG, "init OK, imu_ptr=%p", (void*)imu_ptr);
}

void app_integration_update(app_integration_t *integ)
{
    if (integ == NULL || !integ->initialized) {
        return;
    }

    /* 更新按键状态机 */
    app_key_update(&integ->key);
}

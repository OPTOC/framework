/**
 * @file app_key.c
 * @brief APP 层按键应用 - 单按键封装实现
 * @details
 *  - 按键事件回调：
 *    * 单击：作为 IMU 六面校准的位置确认（"已放好，采样"）
 *    * 按住 3 秒：触发 IMU 校准流程（先 gyro 静置，再 accel 六面）
 *    * 单击后长按：触发磁力计校准流程
 *  - cal 只提供初始化 + 调用接口；app_key 负责按键状态机和事件分发。
 */
#include "app_key.h"
#include "app_imu.h"
#include "app_mag_cal.h"
#include "mw.h"
#include "debug.h"

#define TAG "KEY"

/* ============================================================
 * 内部：默认事件回调
 *   - 把按键事件转发到 IMU 校准管理器
 *   - 单击：确认 IMU 六面校准的当前姿态
 *   - 按住 3 秒：在本回调内根据按下/释放时间直接启动校准
 * ============================================================ */

static void app_key_default_cb(button_event_t evt, void *user_arg)
{
    (void)user_arg;
    uint32_t now = mw_time_get_ms();
    static bool press_active = false;
    static uint32_t press_down_ms = 0;

    /* 取 IMU / 磁力计校准上下文（按键任务和 IMU 任务分属不同线程，
     * 此处只发业务命令，不让校准状态机读取按键状态） */
    app_imu_t *imu = app_imu_get_context();
    app_mag_cal_t *mag_cal = app_mag_cal_get_context();

    switch (evt) {
    case BTN_EVT_PRESS_DOWN:
        MW_LOG_I(TAG, "PRESS_DOWN");
        press_active = true;
        press_down_ms = now;
        break;

    case BTN_EVT_PRESS_UP:
        MW_LOG_I(TAG, "PRESS_UP");
        break;

    case BTN_EVT_SINGLE_CLICK:
        MW_LOG_I(TAG, "SINGLE_CLICK (confirm accel face)");
        if (imu != NULL) {
            app_imu_on_button_up(imu, now);
        }
        press_active = false;
        break;

    case BTN_EVT_DOUBLE_CLICK:
        MW_LOG_I(TAG, "DOUBLE_CLICK");
        break;

    case BTN_EVT_LONG_PRESS_START:
        MW_LOG_I(TAG, "LONG_PRESS_START (start imu cal)");
        if (imu != NULL) {
            uint32_t duration = press_active ? (now - press_down_ms) : 0;
            if (duration >= IMU_CAL_LONG_PRESS_MS) {
                app_imu_start_calibration(imu, now);
            }
        }
        press_active = false;
        break;

    case BTN_EVT_SINGLE_LONG_PRESS:
        MW_LOG_I(TAG, "SINGLE_LONG_PRESS (start mag cal)");
        if (mag_cal != NULL) {
            app_mag_cal_start(mag_cal, now);
        }
        press_active = false;
        break;

    default:
        MW_LOG_I(TAG, "event=%d", (int)evt);
        break;
    }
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

    /* 按键硬件为低电平有效（上拉输入）*/
    if (button_init(&k->core, dev, true) != APP_OK) {
        MW_LOG_E(TAG, "init FAIL");
        return;
    }

    /* 默认注册校准事件回调：
     * - 单击：确认 IMU 六面校准当前面
     * - 普通长按：启动 IMU 校准
     * - 单击后长按：启动磁力计校准 */
    button_register_callback(&k->core, app_key_default_cb, NULL);

    /* 打印一次初始电平（按下=0，释放=1）*/
    mw_gpio_state_t level = mw_gpio_read(dev);
    MW_LOG_I(TAG, "init ok, level=%d (1=released, 0=pressed)",
             (int)(level == MW_GPIO_HIGH ? 1 : 0));
    MW_LOG_I(TAG, "events: short=confirm imu face, long(3s)=imu cal, click+long=mag cal");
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

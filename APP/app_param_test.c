/**
 * @file app_param_test.c
 * @brief APP - Flash 参数缓存存储测试模块实现
 * @details
 *  - 打印格式力求"一眼看清"：每个轴单独一行，offset/scale/cross 三列对齐；
 *  - 写入两组测试参数后立即 save_all + 重新打印，确认 Flash 已落盘。
 *  - 按键事件回调中调 save 是 OK 的：按键 update 在 defaultTask（普通优先级）
 *    里，erase 阻塞 1~4s 不会阻塞 IMU 高优先级线程。
 *
 * @par 两组参数的设计意图
 *  - Set1: 模拟"地面标定" — 微小 offset / scale 微调，PID 偏保守；
 *  - Set2: 模拟"竞速模式" — 反向 offset / 更激进 PID。
 *  两组数值有明显差异，便于在串口里一眼看出哪一组被加载。
 */
#include "app_param_test.h"
#include "app_param.h"
#include "app_imu_param.h"
#include "app_pid_param.h"
#include "mw.h"
#include "debug.h"
#include <string.h>

#define TAG "PARAM.TEST"

/* ============================================================
 * 打印
 * ============================================================ */

static void print_imu_calib(const app_imu_calib_t *c)
{
    MW_LOG_I(TAG, "--- IMU calib (gyro 9 + accel 9 = 18 floats) ---");
    MW_LOG_I(TAG, "  gyro  X: off=%+8.4f  scale=%+8.4f  cross=%+8.4f",
             c->gyro_offset[0], c->gyro_scale[0], c->gyro_cross[0]);
    MW_LOG_I(TAG, "  gyro  Y: off=%+8.4f  scale=%+8.4f  cross=%+8.4f",
             c->gyro_offset[1], c->gyro_scale[1], c->gyro_cross[1]);
    MW_LOG_I(TAG, "  gyro  Z: off=%+8.4f  scale=%+8.4f  cross=%+8.4f",
             c->gyro_offset[2], c->gyro_scale[2], c->gyro_cross[2]);
    MW_LOG_I(TAG, "  accel X: off=%+8.4f  scale=%+8.4f  cross=%+8.4f",
             c->accel_offset[0], c->accel_scale[0], c->accel_cross[0]);
    MW_LOG_I(TAG, "  accel Y: off=%+8.4f  scale=%+8.4f  cross=%+8.4f",
             c->accel_offset[1], c->accel_scale[1], c->accel_cross[1]);
    MW_LOG_I(TAG, "  accel Z: off=%+8.4f  scale=%+8.4f  cross=%+8.4f",
             c->accel_offset[2], c->accel_scale[2], c->accel_cross[2]);
}

static void print_pid_gains(const app_pid_gains_t *g)
{
    MW_LOG_I(TAG, "--- PID gains (9 floats) ---");
    MW_LOG_I(TAG, "  roll : Kp=%+8.4f  Ki=%+8.4f  Kd=%+8.4f",
             g->roll_kp,  g->roll_ki,  g->roll_kd);
    MW_LOG_I(TAG, "  pitch: Kp=%+8.4f  Ki=%+8.4f  Kd=%+8.4f",
             g->pitch_kp, g->pitch_ki, g->pitch_kd);
    MW_LOG_I(TAG, "  yaw  : Kp=%+8.4f  Ki=%+8.4f  Kd=%+8.4f",
             g->yaw_kp,   g->yaw_ki,   g->yaw_kd);
}

void app_param_test_print_all(void)
{
    int slot = mw_param_get_active_slot();
    MW_LOG_I(TAG, "============================================");
    MW_LOG_I(TAG, "param snapshot: active_slot=%s seq=%lu",
             (slot == 0) ? "A" : (slot == 1) ? "B" : "(none/defaults)",
             (unsigned long)mw_param_get_seq());
    print_imu_calib(app_imu_param_get());
    print_pid_gains(app_pid_param_get());
    MW_LOG_I(TAG, "============================================");
}

/* ============================================================
 * Set1 / Set2 两组测试参数
 *
 *   - Set1: 模拟"地面标定" — 小幅修正
 *   - Set2: 模拟"竞速模式" — 较大修正 + 激进 PID
 * ============================================================ */

static void apply_set1(void)
{
    /* IMU 校准 — 地面标定模拟值 */
    app_imu_calib_t *c = app_imu_param_get_mut();
    c->gyro_offset[0] = +0.1000f;  c->gyro_offset[1] = -0.2000f;  c->gyro_offset[2] = +0.3000f;
    c->gyro_scale[0]  = +1.0010f;  c->gyro_scale[1]  = +0.9990f;  c->gyro_scale[2]  = +1.0000f;
    c->gyro_cross[0]  = +0.0010f;  c->gyro_cross[1]  = +0.0020f;  c->gyro_cross[2]  = +0.0030f;
    c->accel_offset[0]= +0.0100f;  c->accel_offset[1]= -0.0200f;  c->accel_offset[2]= +0.0300f;
    c->accel_scale[0] = +1.0100f;  c->accel_scale[1] = +0.9900f;  c->accel_scale[2] = +1.0000f;
    c->accel_cross[0] = +0.0010f;  c->accel_cross[1] = +0.0020f;  c->accel_cross[2] = +0.0030f;

    /* PID — 保守增益 */
    app_pid_gains_t *g = app_pid_param_get_mut();
    g->roll_kp  = 1.5000f;  g->roll_ki  = 0.1000f;  g->roll_kd  = 0.0400f;
    g->pitch_kp = 1.5000f;  g->pitch_ki = 0.1000f;  g->pitch_kd = 0.0400f;
    g->yaw_kp   = 2.5000f;  g->yaw_ki   = 0.1500f;  g->yaw_kd   = 0.0100f;
}

static void apply_set2(void)
{
    /* IMU 校准 — 反向 offset，强调对比度 */
    app_imu_calib_t *c = app_imu_param_get_mut();
    c->gyro_offset[0] = -0.5000f;  c->gyro_offset[1] = +0.6000f;  c->gyro_offset[2] = -0.7000f;
    c->gyro_scale[0]  = +1.0100f;  c->gyro_scale[1]  = +0.9900f;  c->gyro_scale[2]  = +1.0050f;
    c->gyro_cross[0]  = -0.0010f;  c->gyro_cross[1]  = -0.0020f;  c->gyro_cross[2]  = -0.0030f;
    c->accel_offset[0]= -0.0500f;  c->accel_offset[1]= +0.0600f;  c->accel_offset[2]= -0.0700f;
    c->accel_scale[0] = +1.0500f;  c->accel_scale[1] = +0.9500f;  c->accel_scale[2] = +1.0000f;
    c->accel_cross[0] = -0.0010f;  c->accel_cross[1] = -0.0020f;  c->accel_cross[2] = -0.0030f;

    /* PID — 激进增益 */
    app_pid_gains_t *g = app_pid_param_get_mut();
    g->roll_kp  = 3.0000f;  g->roll_ki  = 0.2000f;  g->roll_kd  = 0.0800f;
    g->pitch_kp = 3.0000f;  g->pitch_ki = 0.2000f;  g->pitch_kd = 0.0800f;
    g->yaw_kp   = 5.0000f;  g->yaw_ki   = 0.3000f;  g->yaw_kd   = 0.0200f;
}

void app_param_test_apply_set1(void)
{
    MW_LOG_I(TAG, ">>> apply SET 1 (calib / conservative PID), writing flash...");
    apply_set1();
    int rc = app_param_save();
    if (rc == 0) {
        MW_LOG_I(TAG, "<<< SET 1 saved OK");
    } else {
        MW_LOG_E(TAG, "<<< SET 1 save FAIL (rc=%d), RAM updated only", rc);
    }
    app_param_test_print_all();
}

void app_param_test_apply_set2(void)
{
    MW_LOG_I(TAG, ">>> apply SET 2 (race-mode / aggressive PID), writing flash...");
    apply_set2();
    int rc = app_param_save();
    if (rc == 0) {
        MW_LOG_I(TAG, "<<< SET 2 saved OK");
    } else {
        MW_LOG_E(TAG, "<<< SET 2 save FAIL (rc=%d), RAM updated only", rc);
    }
    app_param_test_print_all();
}

/* ============================================================
 * 按键回调
 *   单击  → Set 1
 *   长按  → Set 2 （监听 LONG_PRESS_START，按满阈值并释放后触发一次）
 *   其它事件忽略
 * ============================================================ */

static void on_key_event(button_event_t evt, void *arg)
{
    (void)arg;
    switch (evt) {
    case BTN_EVT_SINGLE_CLICK:
        // app_param_test_apply_set1();
        break;
    case BTN_EVT_LONG_PRESS_START:
        // app_param_test_apply_set2();
        break;
    default:
        /* 不打扰：保持安静（默认 app_key 回调里的事件日志已经覆盖） */
        break;
    }
}

void app_param_test_install_key_cb(app_key_t *k)
{
    if (k == NULL) {
        MW_LOG_E(TAG, "install_key_cb: NULL key");
        return;
    }
    app_key_register_callback(k, on_key_event, NULL);
    MW_LOG_I(TAG, "key handler installed: SINGLE_CLICK=Set1, LONG_PRESS=Set2");
}

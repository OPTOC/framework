/**
 * @file app_imu.c
 * @brief APP 层 IMU 应用 - 250Hz 独立线程 + Mahony 姿态解算
 * @details
 *  - 线程入口 app_imu_thread_entry 由 freertos.c 创建。
 *  - 4ms 绝对节拍读 IMU + 解算姿态。
 *  - 姿态融合在中间层 mw_attitude_update_raw 完成。
 *  - APP 完全平台无关：仅调用 mw_* 接口，不直接调 FreeRTOS。
 */
#include "app_imu.h"
#include "mw.h"
#include "debug.h"
#include "os_task.h"   /* mw_os_delay_ms / mw_os_delay_until_ms 声明 */
#include <stdio.h>

#define TAG "IMU"
/* ============================================================
 * 内部辅助
 * ============================================================ */

static mw_imu_dev_t app_imu_get_device(void)
{
    return mw_get_imu();
}

/* ============================================================
 * 公共 API
 * ============================================================ */

void app_imu_init(app_imu_t *app)
{
    if (app == NULL) {
        return;
    }
    app->imu           = app_imu_get_device();
    app->ok            = (app->imu != NULL);
    app->tick_count    = 0;
    app->last_print_ms = 0;
    app->read_ok       = 0;
    app->read_err      = 0;

    if (app->ok) {
        const char *name = mw_imu_get_type_name(app->imu);
        MW_LOG_I(TAG, "init ok, type=%s, period=%dms (%dHz)",
                 name ? name : "unknown",
                 APP_IMU_PERIOD_MS, 1000 / APP_IMU_PERIOD_MS);
    } else {
        MW_LOG_E(TAG, "init FAIL: device not ready");
    }
}

void app_imu_update(app_imu_t *app)
{
    /* 旧接口保留：线程接管后这里不再做事。
     * 监控打印已在线程内 10Hz 节流完成。 */
    (void)app;
}

void app_imu_print_once(app_imu_t *app)
{
    if (app == NULL || !app->ok) {
        return;
    }
    /* imu_data_t 与 imu_dev.h 中布局一致 */
    imu_data_t raw;
    if (mw_imu_read(app->imu, &raw) != APP_OK) {
        MW_LOG_W(TAG, "read err (FIFO empty?)");
        return;
    }

    float gx = (float)raw.gyro_x * APP_IMU_GYRO_FS_DPS / 32768.0f;
    float gy = (float)raw.gyro_y * APP_IMU_GYRO_FS_DPS / 32768.0f;
    float gz = (float)raw.gyro_z * APP_IMU_GYRO_FS_DPS / 32768.0f;
    float ax = (float)raw.accel_x * APP_IMU_ACCEL_FS_G / 32768.0f;
    float ay = (float)raw.accel_y * APP_IMU_ACCEL_FS_G / 32768.0f;
    float az = (float)raw.accel_z * APP_IMU_ACCEL_FS_G / 32768.0f;
    float t  = (float)(int8_t)raw.temp / 1.596f + 25.0f;

    /* 姿态（度） */
    float roll_d = 0, pitch_d = 0, yaw_d = 0;
    mw_attitude_get_euler_deg(&roll_d, &pitch_d, &yaw_d);

    MW_LOG_I(TAG,
             "t=%lu G(%6.1f,%6.1f,%6.1f)dps"
             " A(%5.2f,%5.2f,%5.2f)g T=%5.1fC"
             " | R=%6.1f P=%6.1f Y=%6.1f deg",
             (unsigned long)raw.timestamp_ms,
             gx, gy, gz, ax, ay, az, t,
             roll_d, pitch_d, yaw_d);
}

/* ============================================================
 * 250Hz 线程入口
 * ============================================================ */

void app_imu_thread_entry(void *arg)
{
    (void)arg;

    static app_imu_t s_app;  /* 线程私有上下文（仅本线程访问） */
    app_imu_init(&s_app);
    if (!s_app.ok) {
        MW_LOG_E(TAG, "IMU not ready, task exiting.");
        for (;;) {
            mw_os_delay_ms(1000);
        }
    }

    /* 局部"上次成功读"时间戳用于打印与统计。
     * dt 直接用固定 4ms：因为我们用绝对节拍，调度漂移 << 1ms。 */
    uint32_t last_wake_ms = 0;
    const float dt_s = (float)APP_IMU_PERIOD_MS / 1000.0f;

    for (;;) {
        imu_data_t raw;
        if (mw_imu_read(s_app.imu, &raw) == APP_OK) {
            s_app.read_ok++;
            /* 4ms 步长喂 Mahony 互补滤波 */
            mw_attitude_update_raw(raw.gyro_x, raw.gyro_y, raw.gyro_z,
                                   raw.accel_x, raw.accel_y, raw.accel_z,
                                   APP_IMU_GYRO_FS_DPS, APP_IMU_ACCEL_FS_G,
                                   dt_s);
        } else {
            s_app.read_err++;
        }

        s_app.tick_count++;

        /* 10Hz 监控打印（约每 25 个 tick 一次） */
        uint32_t now = mw_time_get_ms();
        if ((now - s_app.last_print_ms) >= APP_IMU_PRINT_PERIOD_MS) {
            float roll_d = 0, pitch_d = 0, yaw_d = 0;
            mw_attitude_get_euler_deg(&roll_d, &pitch_d, &yaw_d);

            float gx = (float)raw.gyro_x * APP_IMU_GYRO_FS_DPS / 32768.0f;
            float gy = (float)raw.gyro_y * APP_IMU_GYRO_FS_DPS / 32768.0f;
            float gz = (float)raw.gyro_z * APP_IMU_GYRO_FS_DPS / 32768.0f;
            float ax = (float)raw.accel_x * APP_IMU_ACCEL_FS_G / 32768.0f;
            float ay = (float)raw.accel_y * APP_IMU_ACCEL_FS_G / 32768.0f;
            float az = (float)raw.accel_z * APP_IMU_ACCEL_FS_G / 32768.0f;
            float t  = (float)(int8_t)raw.temp / 1.596f + 25.0f;

            MW_LOG_I(TAG,
                     "t=%lu G(%6.1f,%6.1f,%6.1f)dps"
                     " A(%5.2f,%5.2f,%5.2f)g T=%5.1fC"
                     " | R=%6.1f P=%6.1f Y=%6.1f deg"
                     " | ok=%lu err=%lu",
                     (unsigned long)raw.timestamp_ms,
                     gx, gy, gz, ax, ay, az, t,
                     roll_d, pitch_d, yaw_d,
                     (unsigned long)s_app.read_ok,
                     (unsigned long)s_app.read_err);
            s_app.last_print_ms = now;
        }

        /* 4ms 绝对节拍 */
        mw_os_delay_until_ms(&last_wake_ms, APP_IMU_PERIOD_MS);
    }
}

/**
 * @file app_imu.c
 * @brief APP 层 IMU 应用实现
 * @details 10Hz 读取 + 打印。完全平台无关，仅依赖 Middleware 接口。
 */
#include "app_imu.h"
#include <stdio.h>

/* ============================================================
 * 默认配置
 * ============================================================ */

#define APP_IMU_DEFAULT_PERIOD_MS  100   /* 10Hz */

/* ============================================================
 * 内部函数
 * ============================================================ */

static mw_imu_dev_t app_imu_get_device(void)
{
    return mw_get_imu();
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

void app_imu_init(app_imu_t *app)
{
    if (app == NULL) {
        return;
    }
    app->imu        = app_imu_get_device();
    app->last_print = 0;
    app->period_ms  = APP_IMU_DEFAULT_PERIOD_MS;
    app->ok         = (app->imu != NULL);

    /* 打印一次设备信息 */
    if (app->ok) {
        const char *name = mw_imu_get_type_name(app->imu);
        mw_printf("[IMU] init ok, type=%s\r\n", name ? name : "unknown");
    } else {
        mw_printf("[IMU] init FAIL: device not ready\r\n");
    }
}

void app_imu_set_period(app_imu_t *app, uint16_t period_ms)
{
    if (app == NULL) {
        return;
    }
    app->period_ms = period_ms;
}

void app_imu_print_once(app_imu_t *app)
{
    if (app == NULL || !app->ok) {
        return;
    }
    /* imu_data_t 与设备层 imu_data_t 布局相同（见 mw.h） */
    struct {
        int16_t gyro_x, gyro_y, gyro_z;
        int16_t accel_x, accel_y, accel_z;
        int16_t temp;
        uint32_t timestamp_ms;
    } raw;

    if (mw_imu_read(app->imu, &raw) != APP_OK) {
        mw_printf("[IMU] read err (FIFO empty?)\r\n");
        return;
    }

    /* 物理量换算（ICM-42688-P 默认 ±2000dps/±16g） */
    float gx = (float)raw.gyro_x * 2000.0f / 32768.0f;  // 2000dps 对应 ADC为16位 = +-(2^15) = 32768 LSB，转换为 °/s
    float gy = (float)raw.gyro_y * 2000.0f / 32768.0f;
    float gz = (float)raw.gyro_z * 2000.0f / 32768.0f;
    float ax = (float)raw.accel_x * 16.0f  / 32768.0f;  // 16g 对应 ADC为16位 = +-(2^15) = 32768 LSB，转换为 g
    float ay = (float)raw.accel_y * 16.0f  / 32768.0f;
    float az = (float)raw.accel_z * 16.0f  / 32768.0f;
    /* ICM-42688-P FIFO 温度是 8-bit int8_t（包字节 13），公式 T(°C) = (int8_t)raw / 1.596 + 25 */
    float t  = (float)(int8_t)raw.temp / 1.596f + 25.0f;

    mw_printf("[IMU] t=%lu ms  G(%6.1f,%6.1f,%6.1f) dps"
              "  A(%5.2f,%5.2f,%5.2f) g  T=%5.1f C\r\n",
              (unsigned long)raw.timestamp_ms,
              gx, gy, gz, ax, ay, az, t);
}

void app_imu_update(app_imu_t *app)
{
    if (app == NULL || !app->ok) {
        return;
    }
    app_time_t now = mw_time_get_ms();
    if ((now - app->last_print) >= app->period_ms) {
        app_imu_print_once(app);
        app->last_print = now;
    }
}

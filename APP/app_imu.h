/**
 * @file app_imu.h
 * @brief APP 层 IMU 应用接口
 * @details 完全平台无关：仅依赖 mw.h 暴露的 mw_imu_* 接口。
 *          默认实现：10Hz 读取 IMU 原始数据 + 物理量（°/s、g、℃），
 *          通过 mw_printf (UART2) 周期打印。
 */
#ifndef APP_IMU_H
#define APP_IMU_H

#include "app.h"
#include "mw.h"
#include <stdbool.h>

/* ============================================================
 * 应用配置
 * ============================================================ */

#define APP_IMU_DEFAULT_PERIOD_MS  100   /* 10Hz */

/* ============================================================
 * 应用上下文
 * ============================================================ */

typedef struct {
    mw_imu_dev_t   imu;          /* IMU 设备句柄 */
    app_time_t     last_print;   /* 上次打印时间戳 */
    uint16_t       period_ms;    /* 打印周期 */
    bool           ok;           /* IMU 是否就绪 */
} app_imu_t;

/* ============================================================
 * 公共 API
 * ============================================================ */

/**
 * @brief 初始化 IMU 应用
 */
void app_imu_init(app_imu_t *app);

/**
 * @brief 设置打印周期
 */
void app_imu_set_period(app_imu_t *app, uint16_t period_ms);

/**
 * @brief 周期调用：到时打印一次 IMU 数据
 */
void app_imu_update(app_imu_t *app);

/**
 * @brief 立即打印一次 IMU 数据
 */
void app_imu_print_once(app_imu_t *app);

#endif /* APP_IMU_H */

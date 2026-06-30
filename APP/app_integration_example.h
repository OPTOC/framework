/**
 * @file app_integration_example.h
 * @brief IMU + 按键集成示例
 *
 * @details 这个文件展示如何把按键事件和 IMU 校准连接起来
 *
 * 使用方法：
 *  1. 在 freertos.c 中 include 这个文件
 *  2. 调用 app_integration_init() 初始化
 *  3. 在 defaultTask 中调用 app_integration_update()
 */
#ifndef APP_INTEGRATION_EXAMPLE_H
#define APP_INTEGRATION_EXAMPLE_H

#include "app.h"
#include "app_key.h"
#include "app_imu.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 集成上下文
 * ============================================================ */

typedef struct {
    app_key_t key;
    app_imu_t *imu_ptr;  /* 指向 IMU 实例 */
    bool initialized;
} app_integration_t;

/* ============================================================
 * 公共 API
 * ============================================================ */

/**
 * @brief 初始化集成
 * @param integ 集成上下文
 * @param imu_ptr IMU 实例指针（由 IMU 线程创建）
 */
void app_integration_init(app_integration_t *integ, app_imu_t *imu_ptr);

/**
 * @brief 周期更新（在 defaultTask 中调用，10ms）
 * @param integ 集成上下文
 */
void app_integration_update(app_integration_t *integ);

#ifdef __cplusplus
}
#endif

#endif /* APP_INTEGRATION_EXAMPLE_H */

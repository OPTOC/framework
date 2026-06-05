/**
 * @file app_pwm.h
 * @brief APP 层 PWM 应用
 * @details 占空比 Sweep 业务逻辑。完全平台无关，仅依赖 Middleware 接口。
 */
#ifndef APP_PWM_H
#define APP_PWM_H

#include "app.h"
#include "mw.h"

/* ============================================================
 * 类型定义
 * ============================================================ */

/**
 * @brief PWM Sweep 状态
 */
typedef enum {
    APP_PWM_SWEEP_UP   = 0,  ///< 占空比递增
    APP_PWM_SWEEP_DOWN = 1,  ///< 占空比递减
} app_pwm_sweep_dir_t;

/**
 * @brief PWM Sweep 控制器
 */
typedef struct {
    mw_pwm_dev_t       pwm;         /* PWM 设备 */
    uint8_t            duty;        /* 当前占空比（0~100） */
    uint8_t            step;       /* 步进值 */
    uint8_t            min_duty;   /* 最小占空比 */
    uint8_t            max_duty;   /* 最大占空比 */
    uint8_t            dir;         /* Sweep 方向 */
    app_time_t         last_update; /* 上次更新时间 */
    uint32_t           interval_ms; /* 更新间隔（毫秒） */
} app_pwm_sweep_t;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 初始化 PWM Sweep（0→100→0% 循环）
 * @param sweep  Sweep 控制器指针
 * @param step  步进值（默认 2）
 * @param interval_ms 更新间隔（毫秒，默认 50）
 */
void app_pwm_sweep_init(app_pwm_sweep_t *sweep, uint8_t step, uint32_t interval_ms);

/**
 * @brief 更新 PWM Sweep（应周期性调用）
 * @param sweep Sweep 控制器指针
 */
void app_pwm_sweep_update(app_pwm_sweep_t *sweep);

/**
 * @brief 获取当前占空比
 * @param sweep Sweep 控制器指针
 * @return 当前占空比（0~100）
 */
uint8_t app_pwm_sweep_get_duty(app_pwm_sweep_t *sweep);

/**
 * @brief 停止 Sweep（输出 0%）
 * @param sweep Sweep 控制器指针
 */
void app_pwm_sweep_stop(app_pwm_sweep_t *sweep);

#endif /* APP_PWM_H */
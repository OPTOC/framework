/**
 * @file app_pwm.c
 * @brief APP 层 PWM 应用实现
 * @details 占空比 Sweep 业务逻辑：0→100→0% 循环，步进 2%，间隔 50ms。
 *         完全平台无关，仅依赖 Middleware 接口。
 */
#include "app_pwm.h"

/* ============================================================
 * 默认配置
 * ============================================================ */

#define APP_PWM_DEFAULT_STEP        2    /* 步进 2% */
#define APP_PWM_DEFAULT_INTERVAL   50   /* 50ms 更新间隔 */
#define APP_PWM_DEFAULT_MIN_DUTY  0    /* 最小 0% */
#define APP_PWM_DEFAULT_MAX_DUTY  100   /* 最大 100% */

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 获取 PWM 设备
 */
static mw_pwm_dev_t app_pwm_get_device(void)
{
    return mw_get_pwm_motor();
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

void app_pwm_sweep_init(app_pwm_sweep_t *sweep, uint8_t step, uint32_t interval_ms)
{
    if (sweep == NULL) {
        return;
    }

    sweep->pwm = app_pwm_get_device();
    sweep->duty = APP_PWM_DEFAULT_MIN_DUTY;
    sweep->step = (step > 0) ? step : APP_PWM_DEFAULT_STEP;
    sweep->min_duty = APP_PWM_DEFAULT_MIN_DUTY;
    sweep->max_duty = APP_PWM_DEFAULT_MAX_DUTY;
    sweep->dir = APP_PWM_SWEEP_UP;
    sweep->last_update = mw_time_get_ms();
    sweep->interval_ms = (interval_ms > 0) ? interval_ms : APP_PWM_DEFAULT_INTERVAL;

    /* 初始输出 0% */
    if (sweep->pwm != NULL) {
        mw_pwm_set_duty(sweep->pwm, 0);
    }
}

void app_pwm_sweep_update(app_pwm_sweep_t *sweep)
{
    if (sweep == NULL || sweep->pwm == NULL) {
        return;
    }

    app_time_t now = mw_time_get_ms();

    /* 到达更新间隔 */
    if ((now - sweep->last_update) >= sweep->interval_ms) {
        sweep->last_update = now;

        /* Sweep 逻辑 */
        if (sweep->dir == APP_PWM_SWEEP_UP) {
            sweep->duty += sweep->step;
            if (sweep->duty >= sweep->max_duty) {
                sweep->duty = sweep->max_duty;
                sweep->dir = APP_PWM_SWEEP_DOWN;
            }
        } else {
            if (sweep->duty >= sweep->step) {
                sweep->duty -= sweep->step;
            } else {
                sweep->duty = 0;
            }
            if (sweep->duty <= sweep->min_duty) {
                sweep->duty = sweep->min_duty;
                sweep->dir = APP_PWM_SWEEP_UP;
            }
        }

        /* 输出到硬件 */
        mw_pwm_set_duty(sweep->pwm, sweep->duty);
    }
}

uint8_t app_pwm_sweep_get_duty(app_pwm_sweep_t *sweep)
{
    if (sweep == NULL) {
        return 0;
    }
    return sweep->duty;
}

void app_pwm_sweep_stop(app_pwm_sweep_t *sweep)
{
    if (sweep == NULL || sweep->pwm == NULL) {
        return;
    }
    sweep->duty = 0;
    mw_pwm_set_duty(sweep->pwm, 0);
}
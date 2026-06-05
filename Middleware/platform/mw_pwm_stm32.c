/**
 * @file mw_pwm_stm32.c
 * @brief Middleware 层 PWM 设备 STM32 平台实现
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 *         平台相关代码仅限此文件
 */
#include "mw_pwm_stm32.h"
#include "bsp_pwm.h"
#include "bsp_pwm_board.h"
#include <string.h>

#define MW_PWM_POOL_SIZE 8

/* ============================================================
 * 设备池
 * ============================================================ */

typedef struct {
    bsp_pwm_dev pwm;
} mw_pwm_pool_item_t;

static mw_pwm_pool_item_t pwm_pool[MW_PWM_POOL_SIZE];
static uint8_t pwm_pool_count = 0;

/* 静态存储已分配的设备 */
static mw_pwm_dev_t dev_pwm_motor = NULL;
static mw_pwm_dev_t dev_pwm_servo = NULL;

/* 固定设备映射（索引） */
#define PWM_IDX_MOTOR  0
#define PWM_IDX_SERVO  1

/* ============================================================
 * 内部函数
 * ============================================================ */

static mw_pwm_dev_t mw_pwm_alloc(bsp_pwm_dev pwm)
{
    if (pwm == NULL || pwm_pool_count >= MW_PWM_POOL_SIZE) {
        return NULL;
    }
    pwm_pool[pwm_pool_count].pwm = pwm;
    return (mw_pwm_dev_t)&pwm_pool[pwm_pool_count++];
}

/* ============================================================
 * PWM 操作实现
 * ============================================================ */

/**
 * @brief 将 0~100 百分比转换为 BSP 占空比值
 * BSP 分辨率为 BSP_PWM_RESOLUTION (10000)
 */
static uint32_t mw_pwm_percent_to_duty(uint8_t duty_percent)
{
    if (duty_percent > 100) {
        duty_percent = 100;
    }
    return (uint32_t)duty_percent * 100;  /* 0~100 → 0~10000 */
}

app_ret_t mw_pwm_set_duty(mw_pwm_dev_t dev, uint8_t duty)
{
    if (dev == NULL) {
        return APP_ERR;
    }
    mw_pwm_pool_item_t *item = (mw_pwm_pool_item_t *)dev;
    uint32_t bsp_duty = mw_pwm_percent_to_duty(duty);
    bsp_pwm_set_duty(item->pwm, bsp_duty);
    return APP_OK;
}

uint8_t mw_pwm_get_duty(mw_pwm_dev_t dev)
{
    if (dev == NULL) {
        return 0;
    }
    mw_pwm_pool_item_t *item = (mw_pwm_pool_item_t *)dev;
    uint32_t bsp_duty = bsp_pwm_get_duty(item->pwm);
    return (uint8_t)(bsp_duty / 100);  /* 0~10000 → 0~100 */
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

mw_pwm_dev_t mw_pwm_get_motor(void)
{
    return dev_pwm_motor;
}

mw_pwm_dev_t mw_pwm_get_servo(void)
{
    return dev_pwm_servo;
}

/* ============================================================
 * 初始化
 * ============================================================ */

void mw_pwm_stm32_init(void)
{
    pwm_pool_count = 0;

    bsp_pwm_dev bsp_motor = bsp_board_get_pwm_motor();
    bsp_pwm_dev bsp_servo = bsp_board_get_pwm_servo();

    if (bsp_motor != NULL) {
        dev_pwm_motor = mw_pwm_alloc(bsp_motor);
    }
    if (bsp_servo != NULL) {
        dev_pwm_servo = mw_pwm_alloc(bsp_servo);
    }

    /* 初始占空比设为 0 */
    if (dev_pwm_motor != NULL) {
        mw_pwm_set_duty(dev_pwm_motor, 0);
    }
}
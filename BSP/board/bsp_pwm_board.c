/**
 * @file bsp_pwm_board.c
 * @brief BSP 板级 PWM 设备实现
 * @details 板级 PWM 设备初始化和获取
 */
#include "bsp_pwm_board.h"
#include "bsp_board_conf.h"

/* ============================================================
 * 板级设备定义
 * ============================================================ */

bsp_pwm_dev pwm_motor_dev = NULL;
bsp_pwm_dev pwm_servo_dev = NULL;

/* ============================================================
 * 板级 PWM 初始化实现
 * ============================================================ */

bsp_ret_t bsp_pwm_board_init(void)
{
    /* 配置 TIM4 CH1 (PB6) - 电机 1
     * 第一次调用 bsp_pwm_init 会完整初始化 TIM4 */
    bsp_pwm_config_t motor_config = {
        .instance   = BSP_PWM_TIM4,
        .frequency  = BSP_PWM_FREQ_HZ,
        .resolution = BSP_PWM_RESOLUTION,
        .channel    = BSP_PWM_CH1,
        .polarity   = BSP_PWM_POLARITY_NORMAL,
    };
    pwm_motor_dev = bsp_pwm_init(&motor_config);
    if (pwm_motor_dev == NULL) {
        return BSP_ERR;
    }

    /* 在已初始化的 TIM4 上添加 CH2 (PB7) - 电机 2
     * 使用 bsp_pwm_add_channel 复用 TIM4 的 handle，
     * 避免重复调用 HAL_TIM_PWM_Init 破坏通道状态 */
    pwm_servo_dev = bsp_pwm_add_channel(pwm_motor_dev, BSP_PWM_CH2, BSP_PWM_POLARITY_NORMAL);
    if (pwm_servo_dev == NULL) {
        return BSP_ERR;
    }

    return BSP_OK;
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

bsp_pwm_dev bsp_board_get_pwm_motor(void)
{
    return pwm_motor_dev;
}

bsp_pwm_dev bsp_board_get_pwm_servo(void)
{
    return pwm_servo_dev;
}
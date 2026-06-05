/**
 * @file bsp_pwm_board.h
 * @brief BSP 板级 PWM 设备声明
 * @details 板级 PWM 设备声明
 */
#ifndef BSP_PWM_BOARD_H
#define BSP_PWM_BOARD_H

#include "bsp_pwm.h"

/* ============================================================
 * 板级设备声明
 * ============================================================ */

extern bsp_pwm_dev pwm_motor_dev;
extern bsp_pwm_dev pwm_servo_dev;

/* ============================================================
 * 设备获取接口
 * ============================================================ */

/**
 * @brief 获取电机 PWM 设备
 * @return PWM 设备句柄
 */
bsp_pwm_dev bsp_board_get_pwm_motor(void);

/**
 * @brief 获取舵机 PWM 设备
 * @return PWM 设备句柄
 */
bsp_pwm_dev bsp_board_get_pwm_servo(void);

/**
 * @brief 板级 PWM 初始化
 * @return 成功返回 BSP_OK
 */
bsp_ret_t bsp_pwm_board_init(void);

#endif /* BSP_PWM_BOARD_H */
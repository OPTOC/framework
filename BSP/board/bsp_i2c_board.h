/**
 * @file bsp_i2c_board.h
 * @brief BSP 板级 I2C 设备声明
 * @details 板级 I2C 设备声明
 */
#ifndef BSP_I2C_BOARD_H
#define BSP_I2C_BOARD_H

#include "bsp_i2c.h"

/* ============================================================
 * 板级设备声明
 * ============================================================ */

/* 传感器 I2C1 总线 */
extern bsp_i2c_dev i2c_sensor_dev;

/* 备用 I2C2 总线 */
extern bsp_i2c_dev i2c_aux_dev;

/* ============================================================
 * 设备获取接口
 * ============================================================ */

/**
 * @brief 获取传感器 I2C 总线设备
 * @return I2C 设备句柄
 */
bsp_i2c_dev bsp_board_get_i2c_sensor(void);

/**
 * @brief 获取备用 I2C 总线设备
 * @return I2C 设备句柄
 */
bsp_i2c_dev bsp_board_get_i2c_aux(void);

/**
 * @brief 板级 I2C 初始化
 * @return 成功返回 BSP_OK
 */
bsp_ret_t bsp_i2c_board_init(void);

#endif /* BSP_I2C_BOARD_H */

/**
 * @file bsp_adc_board.h
 * @brief BSP 板级 ADC 设备声明
 * @details 板级 ADC 设备声明
 */
#ifndef BSP_ADC_BOARD_H
#define BSP_ADC_BOARD_H

#include "bsp_adc.h"

/* ============================================================
 * 板级设备声明
 * ============================================================ */

extern bsp_adc_dev adc_battery_dev;

/* ============================================================
 * 设备获取接口
 * ============================================================ */

/**
 * @brief 获取电池 ADC 设备
 * @return ADC 设备句柄
 */
bsp_adc_dev bsp_board_get_adc_battery(void);

/**
 * @brief 板级 ADC 初始化
 * @return 成功返回 BSP_OK
 */
bsp_ret_t bsp_adc_board_init(void);

#endif /* BSP_ADC_BOARD_H */
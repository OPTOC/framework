/**
 * @file mw_adc_stm32.h
 * @brief Middleware 层 ADC 设备 STM32 平台声明
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 */
#ifndef MW_ADC_STM32_H
#define MW_ADC_STM32_H

#include "mw.h"

/* ============================================================
 * 设备获取接口
 * ============================================================ */

/**
 * @brief 获取电池 ADC 设备
 * @return ADC 设备句柄
 */
mw_adc_dev_t mw_adc_get_battery(void);

/* ============================================================
 * 初始化
 * ============================================================ */

/**
 * @brief ADC 设备初始化
 */
void mw_adc_stm32_init(void);

#endif /* MW_ADC_STM32_H */
/**
 * @file mw_time_stm32.h
 * @brief Middleware 层时间接口 STM32 平台声明
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 */
#ifndef MW_TIME_STM32_H
#define MW_TIME_STM32_H

#include "mw.h"

/* ============================================================
 * 初始化
 * ============================================================ */

/**
 * @brief 时间模块初始化
 */
void mw_time_stm32_init(void);

/**
 * @brief 毫秒延时（基于 HAL_Delay）
 * @param ms 延时毫秒数
 */
void mw_time_delay_ms(uint32_t ms);

#endif /* MW_TIME_STM32_H */
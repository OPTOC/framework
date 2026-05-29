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

#endif /* MW_TIME_STM32_H */
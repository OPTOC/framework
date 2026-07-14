/**
 * @file mw_baro_stm32.h
 * @brief Middleware 层气压计 STM32 平台声明
 */
#ifndef MW_BARO_STM32_H
#define MW_BARO_STM32_H

#include "mw.h"

/*
 * STM32 气压计平台层负责两件事：
 * 1. 根据 board 宏选择具体后端驱动，例如当前的 SPL06。
 * 2. 对上只暴露 mw_baro_dev_t，避免 APP 直接依赖具体芯片。
 */
mw_baro_dev_t mw_baro_get_dev_internal(void);
void mw_baro_stm32_init(void);

#endif /* MW_BARO_STM32_H */

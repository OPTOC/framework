/**
 * @file mw_mag_stm32.h
 * @brief Middleware 层磁力计 STM32 平台声明
 */
#ifndef MW_MAG_STM32_H
#define MW_MAG_STM32_H

#include "mw.h"

/*
 * STM32 磁力计平台层负责两件事：
 * 1. 根据 board 宏选择具体后端驱动，例如当前的 QMC5883。
 * 2. 对上只暴露 mw_mag_dev_t，避免 APP 直接依赖具体芯片。
 */
mw_mag_dev_t mw_mag_get_dev_internal(void);
void mw_mag_stm32_init(void);

#endif /* MW_MAG_STM32_H */

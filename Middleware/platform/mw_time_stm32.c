/**
 * @file mw_time_stm32.c
 * @brief Middleware 层时间接口 STM32 平台实现
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 *         平台相关代码仅限此文件
 */
#include "mw_time_stm32.h"
#include "stm32f4xx_hal.h"

/* ============================================================
 * 时间接口实现
 * ============================================================ */

app_time_t mw_time_get_ms(void)
{
    return HAL_GetTick();
}

uint64_t mw_time_get_us(void)
{
    return (uint64_t)HAL_GetTick() * 1000;
}

/* ============================================================
 * 初始化
 * ============================================================ */

void mw_time_stm32_init(void)
{
    /* 时间接口无需初始化，HAL_GetTick() 在 HAL_Init() 时已配置 */
}

void mw_time_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}
/**
 * @file mw_adc_stm32.c
 * @brief Middleware 层 ADC 设备 STM32 平台实现
 * @details 承上启下：实现 Middleware 抽象接口，调用底层 BSP
 *         平台相关代码仅限此文件
 */
#include "mw_adc_stm32.h"
#include "bsp_adc.h"
#include "bsp_adc_board.h"
#include <string.h>

#define MW_ADC_POOL_SIZE 8

/* ============================================================
 * 设备池
 * ============================================================ */

typedef struct {
    bsp_adc_dev adc;
} mw_adc_pool_item_t;

static mw_adc_pool_item_t adc_pool[MW_ADC_POOL_SIZE];
static uint8_t adc_pool_count = 0;

/* 静态存储已分配的设备 */
static mw_adc_dev_t dev_adc_battery = NULL;

/* ============================================================
 * 内部函数
 * ============================================================ */

static mw_adc_dev_t mw_adc_alloc(bsp_adc_dev adc)
{
    if (adc == NULL || adc_pool_count >= MW_ADC_POOL_SIZE) {
        return NULL;
    }
    adc_pool[adc_pool_count].adc = adc;
    return (mw_adc_dev_t)&adc_pool[adc_pool_count++];
}

/* ============================================================
 * ADC 操作实现
 * ============================================================ */

/**
 * @brief 将 ADC 原始值转换为电压（mV）
 * 12-bit ADC，3.3V 参考
 */
uint16_t mw_adc_to_voltage(uint16_t adc_val)
{
    return (uint16_t)((uint32_t)adc_val * 3300 / 4095);
}

uint16_t mw_adc_read_channel(mw_adc_dev_t dev, uint8_t channel)
{
    if (dev == NULL) {
        return 0;
    }
    mw_adc_pool_item_t *item = (mw_adc_pool_item_t *)dev;
    return bsp_adc_read_channel(item->adc, (bsp_adc_channel_t)channel);
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

mw_adc_dev_t mw_adc_get_battery(void)
{
    return dev_adc_battery;
}

/* ============================================================
 * 初始化
 * ============================================================ */

void mw_adc_stm32_init(void)
{
    adc_pool_count = 0;

    bsp_adc_dev bsp_adc = bsp_board_get_adc_battery();
    if (bsp_adc != NULL) {
        dev_adc_battery = mw_adc_alloc(bsp_adc);
    }
}
/**
 * @file bsp_adc_board.c
 * @brief BSP 板级 ADC 设备实现
 * @details 板级 ADC 设备初始化和获取
 */
#include "bsp_adc_board.h"
#include "bsp_board_conf.h"

/* ============================================================
 * 板级设备定义
 * ============================================================ */

bsp_adc_dev adc_battery_dev = NULL;

/* ADC 通道列表：当前使用 2 个通道（PB0 / PB1） */
static const bsp_adc_channel_t adc_channels[] = {
    BSP_ADC_CHANNEL_0,   /* 逻辑 CH0 → 物理 CH8 → PB0 */
    BSP_ADC_CHANNEL_1,   /* 逻辑 CH1 → 物理 CH9 → PB1 */
};
#define ADC_NUM_CHANNELS  (sizeof(adc_channels) / sizeof(adc_channels[0]))

/* ============================================================
 * 板级 ADC 初始化实现
 * ============================================================ */

bsp_ret_t bsp_adc_board_init(void)
{
    /* 配置 ADC1 2 通道：PB0/CH8 和 PB1/CH9 */
    bsp_adc_config_t adc_config = {
        .instance      = BSP_ADC1,
        .mode          = BSP_ADC_MODE_POLL,
        .num_channels  = ADC_NUM_CHANNELS,
        .channels      = adc_channels,
    };
    adc_battery_dev = bsp_adc_init(&adc_config);
    if (adc_battery_dev == NULL) {
        return BSP_ERR;
    }

    return BSP_OK;
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

bsp_adc_dev bsp_board_get_adc_battery(void)
{
    return adc_battery_dev;
}
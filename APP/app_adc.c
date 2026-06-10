/**
 * @file app_adc.c
 * @brief APP 层 ADC 应用实现
 * @details 10Hz ADC 打印 3 通道数据（PA0/PA1/PA2）。完全平台无关，仅依赖 Middleware 接口。
 */
#include "app_adc.h"
#include "debug.h"
#include <stdio.h>

/* ============================================================
 * 默认配置
 * ============================================================ */

#define APP_ADC_DEFAULT_INTERVAL  APP_ADC_INTERVAL_10HZ  /* 100ms = 10Hz */
#define APP_ADC_REF_MV           3300   /* 3.3V 参考电压（mV） */
#define APP_ADC_RESOLUTION       4096   /* 12-bit ADC */

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 获取 ADC 设备
 */
static mw_adc_dev_t app_adc_get_device(void)
{
    return mw_get_adc_battery();
}

/**
 * @brief 将 ADC 原始值转换为电压（mV）
 */
static uint16_t app_adc_raw_to_voltage(uint16_t raw)
{
    return (uint16_t)(((uint32_t)raw * APP_ADC_REF_MV) / (APP_ADC_RESOLUTION - 1));
}

/**
 * @brief 打印 ADC 数据
 */
static void app_adc_print(app_adc_t *adc)
{
    char buf[128];
    int len = 0;

    /* 打印格式化数据（模块前缀由 MW_LOG_I 自动加） */
    for (uint8_t i = 0; i < adc->num_channels && i < APP_ADC_NUM_CHANNELS; i++) {
        len += sprintf(buf + len, "CH%d:%04umV ", i, adc->channels[i].voltage);
    }
    if (len < (int)sizeof(buf)) {
        buf[len] = '\0';
    } else {
        buf[sizeof(buf) - 1] = '\0';
    }

    /* 通过日志系统发送（自动加时间戳/颜色） */
    MW_LOG_I("ADC", "%s", buf);
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

void app_adc_init(app_adc_t *adc, uint32_t interval_ms)
{
    if (adc == NULL) {
        return;
    }

    adc->adc = app_adc_get_device();
    adc->num_channels = APP_ADC_NUM_CHANNELS;
    adc->last_sample = mw_time_get_ms();
    adc->interval_ms = (interval_ms > 0) ? interval_ms : APP_ADC_DEFAULT_INTERVAL;

    /* 初始化通道信息 */
    for (uint8_t i = 0; i < APP_ADC_NUM_CHANNELS; i++) {
        adc->channels[i].channel = i;
        adc->channels[i].raw = 0;
        adc->channels[i].voltage = 0;
    }
}

void app_adc_update(app_adc_t *adc)
{
    if (adc == NULL || adc->adc == NULL) {
        return;
    }

    app_time_t now = mw_time_get_ms();

    /* 到达采样间隔 */
    if ((now - adc->last_sample) >= adc->interval_ms) {
        adc->last_sample = now;

        /* 采样所有通道 */
        for (uint8_t i = 0; i < adc->num_channels && i < APP_ADC_NUM_CHANNELS; i++) {
            adc->channels[i].raw = mw_adc_read_channel(adc->adc, i);
            adc->channels[i].voltage = app_adc_raw_to_voltage(adc->channels[i].raw);
        }

        /* 打印数据 */
        app_adc_print(adc);
    }
}

uint16_t app_adc_get_raw(app_adc_t *adc, uint8_t channel)
{
    if (adc == NULL || channel >= APP_ADC_NUM_CHANNELS) {
        return 0;
    }
    return adc->channels[channel].raw;
}

uint16_t app_adc_get_voltage(app_adc_t *adc, uint8_t channel)
{
    if (adc == NULL || channel >= APP_ADC_NUM_CHANNELS) {
        return 0;
    }
    return adc->channels[channel].voltage;
}
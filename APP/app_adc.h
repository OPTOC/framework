/**
 * @file app_adc.h
 * @brief APP 层 ADC 应用
 * @details 10Hz ADC 打印业务逻辑。完全平台无关，仅依赖 Middleware 接口。
 */
#ifndef APP_ADC_H
#define APP_ADC_H

#include "app.h"
#include "mw.h"

/* ============================================================
 * 类型定义
 * ============================================================ */

/**
 * @brief ADC 通道信息
 */
typedef struct {
    uint8_t  channel;  /* 通道号（0~2） */
    uint16_t raw;      /* 原始 ADC 值 */
    uint16_t voltage; /* 电压值（mV） */
} app_adc_channel_t;

/**
 * @brief ADC 采样器控制器
 */
typedef struct {
    mw_adc_dev_t     adc;         /* ADC 设备 */
    app_adc_channel_t channels[3]; /* 3 个通道 */
    uint8_t          num_channels; /* 通道数量 */
    app_time_t       last_sample; /* 上次采样时间 */
    uint32_t         interval_ms; /* 采样间隔（毫秒，默认 100 = 10Hz） */
} app_adc_t;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 初始化 ADC 采样器
 * @param adc  ADC 采样器指针
 * @param interval_ms 采样间隔（毫秒，默认 100 = 10Hz）
 */
void app_adc_init(app_adc_t *adc, uint32_t interval_ms);

/**
 * @brief 更新 ADC 采样（应周期性调用）
 * @param adc ADC 采样器指针
 */
void app_adc_update(app_adc_t *adc);

/**
 * @brief 获取指定通道原始值
 * @param adc     ADC 采样器指针
 * @param channel 通道号（0~2）
 * @return 12 位 ADC 值（0~4095）
 */
uint16_t app_adc_get_raw(app_adc_t *adc, uint8_t channel);

/**
 * @brief 获取指定通道电压值
 * @param adc     ADC 采样器指针
 * @param channel 通道号（0~2）
 * @return 电压值（mV）
 */
uint16_t app_adc_get_voltage(app_adc_t *adc, uint8_t channel);

/* ============================================================
 * 便捷宏
 * ============================================================ */

/**
 * @brief ADC 通道数量
 */
#define APP_ADC_NUM_CHANNELS  2

/**
 * @brief 10Hz 采样间隔
 */
#define APP_ADC_INTERVAL_10HZ  100

#endif /* APP_ADC_H */
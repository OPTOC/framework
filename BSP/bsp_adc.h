/**
 * @file bsp_adc.h
 * @brief BSP ADC 层接口
 * @details 提供 ADC 采样功能（轮询/DMA）
 */
#ifndef BSP_ADC_H
#define BSP_ADC_H

#include "bsp_ret.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_adc.h"
#include "stm32f4xx_hal_dma.h"
#include <stddef.h>
#include <stdint.h>

/* ============================================================
 * 类型定义
 * ============================================================ */

/**
 * @brief ADC 通道号
 */
typedef enum {
    BSP_ADC_CHANNEL_0  = 0,  ///< ADC Channel 0 (PA0)
    BSP_ADC_CHANNEL_1  = 1,  ///< ADC Channel 1 (PA1)
    BSP_ADC_CHANNEL_2  = 2,  ///< ADC Channel 2 (PA2)
    BSP_ADC_CHANNEL_3  = 3,  ///< ADC Channel 3 (PA3)
    BSP_ADC_CHANNEL_4  = 4,  ///< ADC Channel 4 (PA4)
    BSP_ADC_CHANNEL_5  = 5,  ///< ADC Channel 5 (PA5)
    BSP_ADC_CHANNEL_6  = 6,  ///< ADC Channel 6 (PA6)
    BSP_ADC_CHANNEL_7  = 7,  ///< ADC Channel 7 (PA7)
    BSP_ADC_CHANNEL_8  = 8,  ///< ADC Channel 8 (PB0)
    BSP_ADC_CHANNEL_9  = 9,  ///< ADC Channel 9 (PB1)
    BSP_ADC_CHANNEL_10 = 10, ///< ADC Channel 10 (PC0)
    BSP_ADC_CHANNEL_11 = 11, ///< ADC Channel 11 (PC1)
    BSP_ADC_CHANNEL_12 = 12, ///< ADC Channel 12 (PC2)
    BSP_ADC_CHANNEL_13 = 13, ///< ADC Channel 13 (PC3)
    BSP_ADC_CHANNEL_14 = 14, ///< ADC Channel 14 (PC4)
    BSP_ADC_CHANNEL_15 = 15, ///< ADC Channel 15 (PC5)
} bsp_adc_channel_t;

/**
 * @brief ADC 转换模式
 */
typedef enum {
    BSP_ADC_MODE_POLL   = 0,  ///< 轮询模式
    BSP_ADC_MODE_IT,           ///< 中断模式
    BSP_ADC_MODE_DMA,          ///< DMA 模式
} bsp_adc_mode_t;

/**
 * @brief ADC 配置参数
 */
typedef struct {
    ADC_TypeDef        *instance;      ///< ADC 外设基地址
    bsp_adc_mode_t      mode;          ///< 转换模式
    uint8_t             num_channels;   ///< 通道数量
    const bsp_adc_channel_t *channels; ///< 通道列表
} bsp_adc_config_t;

/**
 * @brief ADC DMA 传输完成回调函数类型
 * @param data   采样数据缓冲区
 * @param count  采样数量
 * @param arg    用户参数
 */
typedef void (*bsp_adc_dma_callback_t)(uint16_t *data, size_t count, void *arg);

/**
 * @brief ADC 设备句柄（不透明类型）
 */
typedef struct bsp_adc_dev_s *bsp_adc_dev;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 初始化 ADC 设备
 * @param config ADC 配置参数
 * @return 成功返回设备句柄，失败返回 NULL
 */
bsp_adc_dev bsp_adc_init(const bsp_adc_config_t *config);

/**
 * @brief 去初始化 ADC 设备
 * @param dev ADC 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_adc_deinit(bsp_adc_dev dev);

/**
 * @brief 启动轮询采样（阻塞）
 * @param dev ADC 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_adc_start_poll(bsp_adc_dev dev);

/**
 * @brief 启动 DMA 采样（非阻塞）
 * @param dev ADC 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_adc_start_dma(bsp_adc_dev dev);

/**
 * @brief 停止 DMA 采样
 * @param dev ADC 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_adc_stop_dma(bsp_adc_dev dev);

/**
 * @brief 读取单个通道值（轮询模式下使用）
 * @param dev     ADC 设备句柄
 * @param channel ADC 通道号
 * @return 12 位 ADC 值（0~4095）
 */
uint16_t bsp_adc_read_channel(bsp_adc_dev dev, bsp_adc_channel_t channel);

/**
 * @brief 获取最新采样数据（DMA 模式）
 * @param dev   ADC 设备句柄
 * @param data  目标缓冲区
 * @param count 通道数量
 * @return 操作结果
 */
bsp_ret_t bsp_adc_get_data(bsp_adc_dev dev, uint16_t *data, size_t count);

/**
 * @brief 注册 DMA 传输完成回调
 * @param dev      ADC 设备句柄
 * @param callback 回调函数
 * @param arg      用户参数
 * @return 操作结果
 */
bsp_ret_t bsp_adc_register_callback(bsp_adc_dev dev,
                                    bsp_adc_dma_callback_t callback,
                                    void *arg);

/**
 * @brief 获取 ADC HAL 句柄（用于外部配置）
 * @param dev ADC 设备句柄
 * @return ADC_HandleTypeDef 指针
 */
ADC_HandleTypeDef *bsp_adc_get_handle(bsp_adc_dev dev);

/* ============================================================
 * 便捷宏
 * ============================================================ */

/**
 * @brief 将 ADC 值转换为电压（mV），假设 3.3V 参考
 * @param adc_val 12 位 ADC 值
 * @return 电压值（mV）
 */
#define BSP_ADC_TO_VOLTAGE_MV(adc_val)  (((adc_val) * 3300) / 4095)

/**
 * @brief 将 ADC 值转换为电压（V），假设 3.3V 参考
 * @param adc_val 12 位 ADC 值
 * @return 电压值（V，乘以 1000）
 */
#define BSP_ADC_TO_VOLTAGE_V(adc_val)  (((adc_val) * 3300) / 4095)

#endif /* BSP_ADC_H */
/**
 * @file bsp_adc.c
 * @brief BSP ADC 层实现
 * @details 直接操作寄存器，零业务逻辑
 */
#include "bsp_adc.h"
#include "bsp_board_conf.h"
#include <string.h>

/* ============================================================
 * 内部类型定义
 * ============================================================ */

/**
 * @brief ADC 内部状态
 */
struct bsp_adc_dev_s {
    ADC_TypeDef           *instance;       ///< ADC 外设基地址
    ADC_HandleTypeDef     handle;         ///< HAL ADC 句柄
    bsp_adc_mode_t        mode;           ///< 转换模式
    uint8_t               num_channels;   ///< 通道数量
    bsp_adc_channel_t     channels[16];   ///< 通道列表
    uint16_t              adc_data[16];   ///< ADC 数据缓冲区
    volatile size_t        dma_count;     ///< DMA 已传输计数
    bsp_adc_dma_callback_t dma_callback; ///< DMA 回调
    void                  *dma_arg;       ///< 回调参数
};

/* ============================================================
 * 静态配置区域
 * ============================================================ */

#define BSP_ADC_MAX_DEVICES  4

static struct bsp_adc_dev_s adc_devices[BSP_ADC_MAX_DEVICES];
static uint8_t adc_device_count = 0;

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 查找 ADC 设备
 */
static struct bsp_adc_dev_s *bsp_adc_find_by_instance(ADC_TypeDef *instance)
{
    for (uint8_t i = 0; i < adc_device_count; i++) {
        if (adc_devices[i].instance == instance) {
            return &adc_devices[i];
        }
    }
    return NULL;
}

/**
 * @brief 将通道号转换为 ADC 通道
 */
static uint32_t bsp_adc_channel_to_pin(bsp_adc_channel_t channel)
{
    switch (channel) {
        case BSP_ADC_CHANNEL_0:  return ADC_CHANNEL_0;
        case BSP_ADC_CHANNEL_1:  return ADC_CHANNEL_1;
        case BSP_ADC_CHANNEL_2:  return ADC_CHANNEL_2;
        case BSP_ADC_CHANNEL_3:  return ADC_CHANNEL_3;
        case BSP_ADC_CHANNEL_4:  return ADC_CHANNEL_4;
        case BSP_ADC_CHANNEL_5:  return ADC_CHANNEL_5;
        case BSP_ADC_CHANNEL_6:  return ADC_CHANNEL_6;
        case BSP_ADC_CHANNEL_7:  return ADC_CHANNEL_7;
        case BSP_ADC_CHANNEL_8:  return ADC_CHANNEL_8;
        case BSP_ADC_CHANNEL_9:  return ADC_CHANNEL_9;
        case BSP_ADC_CHANNEL_10: return ADC_CHANNEL_10;
        case BSP_ADC_CHANNEL_11: return ADC_CHANNEL_11;
        case BSP_ADC_CHANNEL_12: return ADC_CHANNEL_12;
        case BSP_ADC_CHANNEL_13: return ADC_CHANNEL_13;
        case BSP_ADC_CHANNEL_14: return ADC_CHANNEL_14;
        case BSP_ADC_CHANNEL_15: return ADC_CHANNEL_15;
        default:                 return ADC_CHANNEL_0;
    }
}

/**
 * @brief 通道重映射：将逻辑通道号映射到物理通道
 * @details 当前引脚分配：
 *          逻辑 CH0 → 物理 CH8 (PB0, ADC1_IN8)
 *          逻辑 CH1 → 物理 CH9 (PB1, ADC1_IN9)
 */
static bsp_adc_channel_t bsp_adc_remap_channel(bsp_adc_channel_t channel)
{
    switch (channel) {
        case BSP_ADC_CHANNEL_0:  return BSP_ADC_CHANNEL_8;  /* PB0 */
        case BSP_ADC_CHANNEL_1:  return BSP_ADC_CHANNEL_9;  /* PB1 */
        default:                 return channel;
    }
}

/**
 * @brief 配置 GPIO 为模拟输入
 */
static void bsp_adc_config_gpio(bsp_adc_channel_t channel)
{
    GPIO_TypeDef *port = NULL;
    uint16_t pin = 0;

    /* 应用通道重映射 */
    bsp_adc_channel_t hw_channel = bsp_adc_remap_channel(channel);

    switch (hw_channel) {
        case BSP_ADC_CHANNEL_8:
            port = BSP_ADC1_CH0_PORT;   /* CH0 → PB0 */
            pin  = BSP_ADC1_CH0_PIN;
            break;
        case BSP_ADC_CHANNEL_9:
            port = BSP_ADC1_CH1_PORT;   /* CH1 → PB1 */
            pin  = BSP_ADC1_CH1_PIN;
            break;
        default:
            return;
    }

    BSP_GPIO_CLK_ENABLE(port);

    GPIO_InitTypeDef gpio_init = {0};
    gpio_init.Pin   = pin;
    gpio_init.Mode  = GPIO_MODE_ANALOG;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &gpio_init);
}

/* ============================================================
 * HAL 回调处理
 * ============================================================ */

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    struct bsp_adc_dev_s *dev = bsp_adc_find_by_instance(hadc->Instance);
    if (dev == NULL) {
        return;
    }

    dev->dma_count = dev->num_channels;

    if (dev->dma_callback) {
        dev->dma_callback(dev->adc_data, dev->num_channels, dev->dma_arg);
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    (void)hadc;
    /* ADC 错误处理 */
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

bsp_adc_dev bsp_adc_init(const bsp_adc_config_t *config)
{
    if (config == NULL || config->instance == NULL) {
        return NULL;
    }

    if (adc_device_count >= BSP_ADC_MAX_DEVICES) {
        return NULL;
    }

    /* 分配设备 */
    struct bsp_adc_dev_s *dev = &adc_devices[adc_device_count++];
    memset(dev, 0, sizeof(*dev));

    dev->instance      = config->instance;
    dev->mode         = config->mode;
    dev->num_channels = config->num_channels;

    /* 复制通道列表 */
    for (uint8_t i = 0; i < config->num_channels && i < 16; i++) {
        dev->channels[i] = config->channels[i];
        bsp_adc_config_gpio(config->channels[i]);
    }

    /* 使能 ADC 时钟 */
    BSP_ADC_CLK_ENABLE(config->instance);

    /* 配置 ADC */
    dev->handle.Instance = config->instance;

    ADC_ChannelConfTypeDef ch_conf = {0};
    ch_conf.SamplingTime = ADC_SAMPLETIME_3CYCLES;
    ch_conf.Rank         = 1;  /* 规则组排名 1 */

    if (config->mode == BSP_ADC_MODE_DMA) {
        /* DMA 模式：配置连续转换 */
        dev->handle.Init.ClockPrescaler      = ADC_CLOCK_SYNC_PCLK_DIV4;
        dev->handle.Init.Resolution          = ADC_RESOLUTION_12B;
        dev->handle.Init.ScanConvMode         = (config->num_channels > 1)
                                                ? ENABLE : DISABLE;
        dev->handle.Init.ContinuousConvMode  = ENABLE;
        dev->handle.Init.DiscontinuousConvMode = DISABLE;
        dev->handle.Init.ExternalTrigConv     = 0;
        dev->handle.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
        dev->handle.Init.DataAlign           = ADC_DATAALIGN_RIGHT;
        dev->handle.Init.NbrOfConversion     = config->num_channels;
        dev->handle.Init.DMAContinuousRequests = ENABLE;

        if (HAL_ADC_Init(&dev->handle) != HAL_OK) {
            adc_device_count--;
            return NULL;
        }

        /* 配置每个通道（应用重映射） */
        for (uint8_t i = 0; i < config->num_channels; i++) {
            bsp_adc_channel_t hw_channel = bsp_adc_remap_channel(dev->channels[i]);
            ch_conf.Channel = bsp_adc_channel_to_pin(hw_channel);
            ch_conf.Rank     = (uint32_t)(i + 1);
            HAL_ADC_ConfigChannel(&dev->handle, &ch_conf);
        }

    } else {
        /* 轮询模式：配置单次转换 */
        dev->handle.Init.ClockPrescaler      = ADC_CLOCK_SYNC_PCLK_DIV4;
        dev->handle.Init.Resolution          = ADC_RESOLUTION_12B;
        dev->handle.Init.ScanConvMode         = DISABLE;
        dev->handle.Init.ContinuousConvMode  = DISABLE;
        dev->handle.Init.ExternalTrigConv     = 0;
        dev->handle.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
        dev->handle.Init.DataAlign           = ADC_DATAALIGN_RIGHT;
        dev->handle.Init.NbrOfConversion     = 1;
        dev->handle.Init.DMAContinuousRequests = DISABLE;

        if (HAL_ADC_Init(&dev->handle) != HAL_OK) {
            adc_device_count--;
            return NULL;
        }
    }

    return dev;
}

bsp_ret_t bsp_adc_deinit(bsp_adc_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    HAL_ADC_Stop_DMA(&dev->handle);
    HAL_ADC_DeInit(&dev->handle);

    return BSP_OK;
}

bsp_ret_t bsp_adc_start_poll(bsp_adc_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    /* 启动 ADC 转换并等待完成 */
    if (HAL_ADC_Start(&dev->handle) != HAL_OK) {
        return BSP_ERR;
    }

    if (HAL_ADC_PollForConversion(&dev->handle, 100) != HAL_OK) {
        return BSP_TIMEOUT;
    }

    return BSP_OK;
}

bsp_ret_t bsp_adc_start_dma(bsp_adc_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    /* 使能 DMA 时钟 */
    BSP_DMA_CLK_ENABLE(BSP_ADC1_DMA);

    if (HAL_ADC_Start_DMA(&dev->handle, (uint32_t *)dev->adc_data,
                          dev->num_channels) != HAL_OK) {
        return BSP_ERR;
    }

    return BSP_OK;
}

bsp_ret_t bsp_adc_stop_dma(bsp_adc_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    HAL_ADC_Stop_DMA(&dev->handle);

    return BSP_OK;
}

uint16_t bsp_adc_read_channel(bsp_adc_dev dev, bsp_adc_channel_t channel)
{
    if (dev == NULL) {
        return 0;
    }

    (void)dev;

    /* 应用通道重映射（CH2 → CH4 避开 PA2 冲突） */
    bsp_adc_channel_t hw_channel = bsp_adc_remap_channel(channel);

    /* 配置指定通道 */
    ADC_ChannelConfTypeDef ch_conf = {0};
    ch_conf.Channel     = bsp_adc_channel_to_pin(hw_channel);
    ch_conf.SamplingTime = ADC_SAMPLETIME_3CYCLES;
    ch_conf.Rank         = 1;  /* 规则组排名 1 */
    HAL_ADC_ConfigChannel(&dev->handle, &ch_conf);

    /* 启动转换并等待 */
    HAL_ADC_Start(&dev->handle);
    HAL_ADC_PollForConversion(&dev->handle, 100);

    return (uint16_t)HAL_ADC_GetValue(&dev->handle);
}

bsp_ret_t bsp_adc_get_data(bsp_adc_dev dev, uint16_t *data, size_t count)
{
    if (dev == NULL || data == NULL) {
        return BSP_ERR;
    }

    size_t n = (count < dev->num_channels) ? count : dev->num_channels;
    for (size_t i = 0; i < n; i++) {
        data[i] = dev->adc_data[i];
    }

    return BSP_OK;
}

bsp_ret_t bsp_adc_register_callback(bsp_adc_dev dev,
                                     bsp_adc_dma_callback_t callback,
                                     void *arg)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    dev->dma_callback = callback;
    dev->dma_arg = arg;

    return BSP_OK;
}

ADC_HandleTypeDef *bsp_adc_get_handle(bsp_adc_dev dev)
{
    if (dev == NULL) {
        return NULL;
    }
    return &dev->handle;
}
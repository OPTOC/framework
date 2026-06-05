/**
 * @file bsp_spi.h
 * @brief BSP SPI 层接口
 * @details 提供 SPI 总线初始化、收发（阻塞/IT/DMA）、软件片选控制
 */
#ifndef BSP_SPI_H
#define BSP_SPI_H

#include "bsp_ret.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_dma.h"
#include <stddef.h>
#include <stdint.h>

/* ============================================================
 * 类型定义
 * ============================================================ */

/**
 * @brief SPI 时钟极性与相位（CPOL/CPHA）
 */
typedef enum {
    BSP_SPI_MODE_0 = 0,  /* CPOL=0, CPHA=0 - 时钟空闲低，上升沿采样 */
    BSP_SPI_MODE_1,      /* CPOL=0, CPHA=1 - 时钟空闲低，下降沿采样 */
    BSP_SPI_MODE_2,      /* CPOL=1, CPHA=0 - 时钟空闲高，下降沿采样 */
    BSP_SPI_MODE_3,      /* CPOL=1, CPHA=1 - 时钟空闲高，上升沿采样 */
} bsp_spi_mode_t;

/**
 * @brief SPI 数据位宽
 */
typedef enum {
    BSP_SPI_DATASIZE_8  = 0,  ///< 8 位数据
    BSP_SPI_DATASIZE_16,      ///< 16 位数据
} bsp_spi_datasize_t;

/**
 * @brief SPI 首位传输方向
 */
typedef enum {
    BSP_SPI_FIRSTBIT_MSB = 0,  ///< 高位在前
    BSP_SPI_FIRSTBIT_LSB,      ///< 低位在前
} bsp_spi_firstbit_t;

/**
 * @brief SPI NSS 片选管理方式
 */
typedef enum {
    BSP_SPI_NSS_SOFT         = 0,  ///< 软件管理（bsp_spi_cs_low/high 手动控制）
    BSP_SPI_NSS_HARD_INPUT,        ///< 硬件 NSS 输入
    BSP_SPI_NSS_HARD_OUTPUT,       ///< 硬件 NSS 输出
} bsp_spi_nss_t;

/**
 * @brief SPI 传输模式
 */
typedef enum {
    BSP_SPI_MODE_BLOCKING = 0,  ///< 阻塞传输
    BSP_SPI_MODE_IT,            ///< 中断传输
    BSP_SPI_MODE_DMA,           ///< DMA 传输
} bsp_spi_xfer_mode_t;

/**
 * @brief SPI 配置参数
 */
typedef struct {
    SPI_TypeDef        *instance;            ///< SPI 外设基地址
    bsp_spi_mode_t      mode;                ///< CPOL/CPHA
    bsp_spi_datasize_t  datasize;            ///< 数据位宽
    bsp_spi_firstbit_t  firstbit;            ///< 首位方向
    bsp_spi_nss_t       nss;                 ///< NSS 管理方式
    uint32_t            baudrate_prescaler;  ///< 波特率分频（SPI_BAUDRATEPRESCALER_x）
    /* 软件 NSS 时使用的 CS 引脚 */
    GPIO_TypeDef       *cs_port;             ///< CS GPIO 端口（NULL = 不使用）
    uint16_t            cs_pin;              ///< CS GPIO 引脚
    /* DMA */
    DMA_Stream_TypeDef *tx_dma_stream;       ///< TX DMA 流
    uint32_t            tx_dma_channel;      ///< TX DMA 通道
    DMA_Stream_TypeDef *rx_dma_stream;       ///< RX DMA 流
    uint32_t            rx_dma_channel;      ///< RX DMA 通道
} bsp_spi_config_t;

/**
 * @brief SPI 事件类型
 */
typedef enum {
    BSP_SPI_EVENT_TX_COMPLETE     = 0,  ///< 发送完成
    BSP_SPI_EVENT_RX_COMPLETE,          ///< 接收完成
    BSP_SPI_EVENT_TX_RX_COMPLETE,       ///< 收发完成
    BSP_SPI_EVENT_ERROR,                ///< 错误
} bsp_spi_event_t;

/**
 * @brief SPI 事件回调函数类型
 * @param event  事件类型
 * @param arg    用户参数
 */
typedef void (*bsp_spi_callback_t)(bsp_spi_event_t event, void *arg);

/**
 * @brief SPI 设备句柄（不透明类型）
 */
typedef struct bsp_spi_dev_s *bsp_spi_dev;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 初始化 SPI 设备
 * @param config SPI 配置参数
 * @return 成功返回设备句柄，失败返回 NULL
 */
bsp_spi_dev bsp_spi_init(const bsp_spi_config_t *config);

/**
 * @brief 去初始化 SPI 设备
 * @param dev SPI 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_spi_deinit(bsp_spi_dev dev);

/**
 * @brief 发送数据（阻塞模式）
 * @param dev     SPI 设备句柄
 * @param data    发送数据缓冲区
 * @param len     数据长度
 * @param timeout 超时时间（ms）
 * @return 操作结果
 */
bsp_ret_t bsp_spi_transmit(bsp_spi_dev dev, const uint8_t *data, size_t len,
                           uint32_t timeout);

/**
 * @brief 接收数据（阻塞模式）
 * @param dev     SPI 设备句柄
 * @param data    接收数据缓冲区
 * @param len     要接收的长度
 * @param timeout 超时时间（ms）
 * @return 操作结果
 */
bsp_ret_t bsp_spi_receive(bsp_spi_dev dev, uint8_t *data, size_t len,
                          uint32_t timeout);

/**
 * @brief 全双工收发（阻塞模式）
 * @param dev     SPI 设备句柄
 * @param tx_data 发送数据缓冲区（可为 NULL，此时发送 0xFF）
 * @param rx_data 接收数据缓冲区（可为 NULL，此时丢弃接收）
 * @param len     数据长度
 * @param timeout 超时时间（ms）
 * @return 操作结果
 */
bsp_ret_t bsp_spi_transmit_receive(bsp_spi_dev dev,
                                   const uint8_t *tx_data,
                                   uint8_t *rx_data, size_t len,
                                   uint32_t timeout);

/* ----- 非阻塞（IT）接口 ----- */

bsp_ret_t bsp_spi_transmit_it(bsp_spi_dev dev, const uint8_t *data, size_t len);
bsp_ret_t bsp_spi_receive_it(bsp_spi_dev dev, uint8_t *data, size_t len);
bsp_ret_t bsp_spi_transmit_receive_it(bsp_spi_dev dev,
                                      const uint8_t *tx_data,
                                      uint8_t *rx_data, size_t len);

/* ----- 非阻塞（DMA）接口 ----- */

bsp_ret_t bsp_spi_transmit_dma(bsp_spi_dev dev, const uint8_t *data, size_t len);
bsp_ret_t bsp_spi_receive_dma(bsp_spi_dev dev, uint8_t *data, size_t len);
bsp_ret_t bsp_spi_transmit_receive_dma(bsp_spi_dev dev,
                                       const uint8_t *tx_data,
                                       uint8_t *rx_data, size_t len);

/**
 * @brief 片选拉低（仅软件 NSS 模式）
 * @param dev SPI 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_spi_cs_low(bsp_spi_dev dev);

/**
 * @brief 片选拉高（仅软件 NSS 模式）
 * @param dev SPI 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_spi_cs_high(bsp_spi_dev dev);

/**
 * @brief 注册 SPI 事件回调
 * @param dev      SPI 设备句柄
 * @param callback 回调函数
 * @param arg      回调参数
 * @return 操作结果
 */
bsp_ret_t bsp_spi_register_callback(bsp_spi_dev dev,
                                    bsp_spi_callback_t callback, void *arg);

/**
 * @brief 轮询处理（用于 IT/DMA 模式下的事件处理）
 * @param dev SPI 设备句柄
 */
void bsp_spi_poll(bsp_spi_dev dev);

/**
 * @brief 获取 SPI 外设基地址
 * @param dev SPI 设备句柄
 * @return SPI 外设基地址
 */
SPI_TypeDef *bsp_spi_get_instance(bsp_spi_dev dev);

#endif /* BSP_SPI_H */

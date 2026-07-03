/**
 * @file bsp_uart.h
 * @brief BSP UART 层接口
 * @details 提供 UART 初始化、发送、接收功能（阻塞/中断/DMA）
 */
#ifndef BSP_UART_H
#define BSP_UART_H

#include "bsp_ret.h"
#include "stm32f4xx_hal.h"
#include <stddef.h>
#include <stdint.h>

/* ============================================================
 * 类型定义
 * ============================================================ */

/**
 * @brief UART 传输模式
 */
typedef enum {
    BSP_UART_MODE_BLOCKING = 0,  ///< 阻塞传输
    BSP_UART_MODE_IT,             ///< 中断传输
    BSP_UART_MODE_DMA,            ///< DMA 传输
} bsp_uart_mode_t;

/**
 * @brief UART 数据位
 */
typedef enum {
    BSP_UART_WORDLENGTH_8B = 0,  ///< 8 位数据位
    BSP_UART_WORDLENGTH_9B,       ///< 9 位数据位
} bsp_uart_word_length_t;

/**
 * @brief UART 停止位
 */
typedef enum {
    BSP_UART_STOPBITS_1 = 0,  ///< 1 位停止位
    BSP_UART_STOPBITS_2,       ///< 2 位停止位
} bsp_uart_stopbits_t;

/**
 * @brief UART 校验位
 */
typedef enum {
    BSP_UART_PARITY_NONE = 0,  ///< 无校验
    BSP_UART_PARITY_EVEN,       ///< 偶校验
    BSP_UART_PARITY_ODD,        ///< 奇校验
} bsp_uart_parity_t;

/**
 * @brief UART 配置参数
 */
typedef struct {
    USART_TypeDef        *instance;      ///< UART 外设基地址
    uint32_t             baudrate;       ///< 波特率
    bsp_uart_word_length_t word_length;   ///< 数据位长度
    bsp_uart_stopbits_t  stop_bits;      ///< 停止位
    bsp_uart_parity_t    parity;         ///< 校验位
    bsp_uart_mode_t      tx_mode;        ///< TX 传输模式
    bsp_uart_mode_t      rx_mode;        ///< RX 传输模式
    DMA_Stream_TypeDef  *tx_dma_stream; ///< TX DMA 流
    uint32_t             tx_dma_channel;///< TX DMA 通道
    DMA_Stream_TypeDef  *rx_dma_stream; ///< RX DMA 流
    uint32_t             rx_dma_channel;///< RX DMA 通道
} bsp_uart_config_t;

/**
 * @brief UART 事件类型
 */
typedef enum {
    BSP_UART_EVENT_TX_COMPLETE = 0,  ///< 发送完成
    BSP_UART_EVENT_RX_COMPLETE,       ///< 接收完成
    BSP_UART_EVENT_ERROR,              ///< 错误
} bsp_uart_event_t;

/**
 * @brief UART 事件回调函数类型
 * @param event  事件类型
 * @param data   接收数据（仅 RX_COMPLETE 有效）
 * @param len    数据长度
 * @param arg    用户参数
 */
typedef void (*bsp_uart_callback_t)(bsp_uart_event_t event, uint8_t *data, size_t len, void *arg);

/**
 * @brief UART 设备句柄（不透明类型）
 */
typedef struct bsp_uart_dev_s *bsp_uart_dev;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 初始化 UART 设备
 * @param config UART 配置参数
 * @return 成功返回设备句柄，失败返回 NULL
 */
bsp_uart_dev bsp_uart_init(const bsp_uart_config_t *config);

/**
 * @brief 去初始化 UART 设备
 * @param dev UART 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_uart_deinit(bsp_uart_dev dev);

/**
 * @brief 发送数据（阻塞模式）
 * @param dev   UART 设备句柄
 * @param data  发送数据缓冲区
 * @param len   数据长度
 * @param timeout 超时时间（ms）
 * @return 操作结果
 */
bsp_ret_t bsp_uart_send(bsp_uart_dev dev, const uint8_t *data, size_t len, uint32_t timeout);

/**
 * @brief 接收数据（阻塞模式）
 * @param dev    UART 设备句柄
 * @param data   接收数据缓冲区
 * @param len    要接收的数据长度
 * @param timeout 超时时间（ms）
 * @return 操作结果
 */
bsp_ret_t bsp_uart_receive(bsp_uart_dev dev, uint8_t *data, size_t len, uint32_t timeout);

/**
 * @brief 发送数据（中断模式，非阻塞）
 * @param dev  UART 设备句柄
 * @param data 发送数据缓冲区
 * @param len  数据长度
 * @return 操作结果
 */
bsp_ret_t bsp_uart_send_it(bsp_uart_dev dev, const uint8_t *data, size_t len);

/**
 * @brief 接收数据（中断模式，非阻塞）
 * @param dev  UART 设备句柄
 * @param data 接收数据缓冲区
 * @param len  要接收的数据长度
 * @return 操作结果
 */
bsp_ret_t bsp_uart_receive_it(bsp_uart_dev dev, uint8_t *data, size_t len);

/**
 * @brief 发送数据（DMA 模式，非阻塞）
 * @param dev  UART 设备句柄
 * @param data 发送数据缓冲区
 * @param len  数据长度
 * @return 操作结果
 */
bsp_ret_t bsp_uart_send_dma(bsp_uart_dev dev, const uint8_t *data, size_t len);

/**
 * @brief 接收数据（DMA 模式，非阻塞）
 * @param dev  UART 设备句柄
 * @param data 接收数据缓冲区
 * @param len  要接收的数据长度
 * @return 操作结果
 */
bsp_ret_t bsp_uart_receive_dma(bsp_uart_dev dev, uint8_t *data, size_t len);

/**
 * @brief 注册 UART 事件回调
 * @param dev      UART 设备句柄
 * @param callback 回调函数
 * @param arg      用户参数
 * @return 操作结果
 */
bsp_ret_t bsp_uart_register_callback(bsp_uart_dev dev, bsp_uart_callback_t callback, void *arg);

/**
 * @brief 轮询处理（用于 IT/DMA 模式下的事件处理）
 * @param dev UART 设备句柄
 */
void bsp_uart_poll(bsp_uart_dev dev);

/**
 * @brief UART 中断入口
 * @note  各 USARTx_IRQHandler 调用该函数，把 RXNE 收到的字节放入 BSP 内部 FIFO。
 * @param instance UART 外设基地址
 */
void bsp_uart_irq_handler(USART_TypeDef *instance);

/**
 * @brief 获取 UART 外设基地址
 * @param dev UART 设备句柄
 * @return USART 外设基地址
 */
USART_TypeDef *bsp_uart_get_instance(bsp_uart_dev dev);

#endif /* BSP_UART_H */

/**
 * @file bsp_i2c.h
 * @brief BSP I2C 层接口
 * @details 提供 I2C 总线初始化、主设备收发（阻塞/IT/DMA）、内存读写
 */
#ifndef BSP_I2C_H
#define BSP_I2C_H

#include "bsp_ret.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_dma.h"
#include <stddef.h>
#include <stdint.h>

/* ============================================================
 * 类型定义
 * ============================================================ */

/**
 * @brief I2C 总线速率
 */
typedef enum {
    BSP_I2C_SPEED_STANDARD  = 0,  ///< 标准模式 100kHz
    BSP_I2C_SPEED_FAST      = 1,  ///< 快速模式 400kHz
    BSP_I2C_SPEED_FAST_PLUS = 2,  ///< 快速+ 模式 1MHz
} bsp_i2c_speed_t;

/**
 * @brief I2C 传输模式
 */
typedef enum {
    BSP_I2C_MODE_BLOCKING = 0,  ///< 阻塞传输
    BSP_I2C_MODE_IT,            ///< 中断传输
    BSP_I2C_MODE_DMA,           ///< DMA 传输
} bsp_i2c_mode_t;

/**
 * @brief I2C 从设备地址长度
 */
typedef enum {
    BSP_I2C_ADDR_7BIT  = 0,  ///< 7 位地址
    BSP_I2C_ADDR_10BIT = 1,  ///< 10 位地址
} bsp_i2c_addr_mode_t;

/**
 * @brief I2C 配置参数
 */
typedef struct {
    I2C_TypeDef        *instance;        ///< I2C 外设基地址
    bsp_i2c_speed_t     speed;           ///< 总线速率
    bsp_i2c_addr_mode_t addr_mode;       ///< 从设备地址模式
    uint16_t            own_address;     ///< 自身地址（0 = 关闭从模式）
    DMA_Stream_TypeDef *tx_dma_stream;   ///< TX DMA 流（NULL = 不使用 DMA）
    uint32_t            tx_dma_channel;  ///< TX DMA 通道
    DMA_Stream_TypeDef *rx_dma_stream;   ///< RX DMA 流
    uint32_t            rx_dma_channel;  ///< RX DMA 通道
} bsp_i2c_config_t;

/**
 * @brief I2C 事件类型
 */
typedef enum {
    BSP_I2C_EVENT_TX_COMPLETE = 0,  ///< 发送完成
    BSP_I2C_EVENT_RX_COMPLETE,      ///< 接收完成
    BSP_I2C_EVENT_ERROR,            ///< 错误
} bsp_i2c_event_t;

/**
 * @brief I2C 事件回调函数类型
 * @param event  事件类型
 * @param arg    用户参数
 */
typedef void (*bsp_i2c_callback_t)(bsp_i2c_event_t event, void *arg);

/**
 * @brief I2C 设备句柄（不透明类型）
 */
typedef struct bsp_i2c_dev_s *bsp_i2c_dev;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 初始化 I2C 设备
 * @param config I2C 配置参数
 * @return 成功返回设备句柄，失败返回 NULL
 */
bsp_i2c_dev bsp_i2c_init(const bsp_i2c_config_t *config);

/**
 * @brief 去初始化 I2C 设备
 * @param dev I2C 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_i2c_deinit(bsp_i2c_dev dev);

/**
 * @brief 主设备发送数据（阻塞模式）
 * @param dev     I2C 设备句柄
 * @param addr    从设备地址（7 位或 10 位）
 * @param data    发送数据缓冲区
 * @param len     数据长度
 * @param timeout 超时时间（ms）
 * @return 操作结果
 */
bsp_ret_t bsp_i2c_master_transmit(bsp_i2c_dev dev, uint16_t addr,
                                  const uint8_t *data, size_t len,
                                  uint32_t timeout);

/**
 * @brief 主设备接收数据（阻塞模式）
 * @param dev     I2C 设备句柄
 * @param addr    从设备地址（7 位或 10 位）
 * @param data    接收数据缓冲区
 * @param len     要接收的长度
 * @param timeout 超时时间（ms）
 * @return 操作结果
 */
bsp_ret_t bsp_i2c_master_receive(bsp_i2c_dev dev, uint16_t addr,
                                 uint8_t *data, size_t len,
                                 uint32_t timeout);

/**
 * @brief 向从设备寄存器写数据（阻塞模式）
 * @param dev      I2C 设备句柄
 * @param addr     从设备地址
 * @param reg      寄存器地址
 * @param reg_size 寄存器地址长度（1 或 2 字节）
 * @param data     写入数据
 * @param len      数据长度
 * @param timeout  超时时间（ms）
 * @return 操作结果
 */
bsp_ret_t bsp_i2c_mem_write(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                            uint8_t reg_size, const uint8_t *data, size_t len,
                            uint32_t timeout);

/**
 * @brief 从从设备寄存器读数据（阻塞模式）
 * @param dev      I2C 设备句柄
 * @param addr     从设备地址
 * @param reg      寄存器地址
 * @param reg_size 寄存器地址长度（1 或 2 字节）
 * @param data     读出数据缓冲区
 * @param len      数据长度
 * @param timeout  超时时间（ms）
 * @return 操作结果
 */
bsp_ret_t bsp_i2c_mem_read(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                           uint8_t reg_size, uint8_t *data, size_t len,
                           uint32_t timeout);

/**
 * @brief 检测从设备是否就绪（应答检测）
 * @param dev          I2C 设备句柄
 * @param addr         从设备地址
 * @param trials       尝试次数
 * @param timeout      每次尝试超时时间（ms）
 * @return 就绪返回 BSP_OK，超时/无应答返回 BSP_TIMEOUT，其他错误 BSP_ERR
 */
bsp_ret_t bsp_i2c_is_device_ready(bsp_i2c_dev dev, uint16_t addr,
                                  uint32_t trials, uint32_t timeout);

/* ----- 非阻塞（IT）接口 ----- */

bsp_ret_t bsp_i2c_master_transmit_it(bsp_i2c_dev dev, uint16_t addr,
                                     const uint8_t *data, size_t len);
bsp_ret_t bsp_i2c_master_receive_it(bsp_i2c_dev dev, uint16_t addr,
                                    uint8_t *data, size_t len);
bsp_ret_t bsp_i2c_mem_write_it(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                               uint8_t reg_size, const uint8_t *data, size_t len);
bsp_ret_t bsp_i2c_mem_read_it(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                              uint8_t reg_size, uint8_t *data, size_t len);

/* ----- 非阻塞（DMA）接口 ----- */

bsp_ret_t bsp_i2c_master_transmit_dma(bsp_i2c_dev dev, uint16_t addr,
                                      const uint8_t *data, size_t len);
bsp_ret_t bsp_i2c_master_receive_dma(bsp_i2c_dev dev, uint16_t addr,
                                     uint8_t *data, size_t len);
bsp_ret_t bsp_i2c_mem_write_dma(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                                uint8_t reg_size, const uint8_t *data, size_t len);
bsp_ret_t bsp_i2c_mem_read_dma(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                               uint8_t reg_size, uint8_t *data, size_t len);

/**
 * @brief 注册 I2C 事件回调
 * @param dev      I2C 设备句柄
 * @param callback 回调函数
 * @param arg      回调参数
 * @return 操作结果
 */
bsp_ret_t bsp_i2c_register_callback(bsp_i2c_dev dev,
                                    bsp_i2c_callback_t callback, void *arg);

/**
 * @brief 轮询处理（用于 IT/DMA 模式下的事件处理）
 * @param dev I2C 设备句柄
 */
void bsp_i2c_poll(bsp_i2c_dev dev);

/**
 * @brief 获取 I2C 外设基地址
 * @param dev I2C 设备句柄
 * @return I2C 外设基地址
 */
I2C_TypeDef *bsp_i2c_get_instance(bsp_i2c_dev dev);

#endif /* BSP_I2C_H */

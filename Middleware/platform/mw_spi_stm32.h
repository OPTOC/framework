/**
 * @file mw_spi_stm32.h
 * @brief Middleware 层 SPI 设备 STM32 平台抽象接口
 * @details 为 device/imu/icm42688.c 等设备驱动提供不依赖具体 BSP API 的接口。
 *          平台相关代码仅限 mw_spi_stm32.c，device 层通过本接口访问 SPI 总线。
 */
#ifndef MW_SPI_STM32_H
#define MW_SPI_STM32_H

#include "app.h"
#include <stdint.h>
#include <stddef.h>

/* ============================================================
 * 类型
 * ============================================================ */

/**
 * @brief SPI 设备抽象句柄（不透明）
 * @details 内部封装 bsp_spi_dev，device 层不直接接触 BSP
 */
typedef struct mw_spi_dev_s *mw_spi_dev_t;

/* ============================================================
 * 设备获取
 * ============================================================ */

/**
 * @brief 获取主传感器 SPI 总线（SPI1，连接 IMU 等）
 * @return SPI 设备句柄，未初始化返回 NULL
 */
mw_spi_dev_t mw_spi_get_sensor(void);

/**
 * @brief 获取备用 SPI 总线
 */
mw_spi_dev_t mw_spi_get_aux(void);

/* ============================================================
 * 基本收发
 * ============================================================ */

/**
 * @brief 全双工收发（阻塞模式）
 * @param dev   SPI 设备
 * @param tx    发送缓冲区（可为 NULL）
 * @param rx    接收缓冲区（可为 NULL）
 * @param len   长度
 * @return APP_OK / APP_ERR
 */
app_ret_t mw_spi_transmit_receive(mw_spi_dev_t dev,
                                  const uint8_t *tx, uint8_t *rx, size_t len);

/**
 * @brief 单寄存器读
 * @param dev  SPI 设备
 * @param reg  寄存器地址（驱动内部会按 SPI 协议加 read flag）
 * @param val  输出值
 */
app_ret_t mw_spi_read_reg(mw_spi_dev_t dev, uint8_t reg, uint8_t *val);

/**
 * @brief 多字节寄存器读（连续读）
 */
app_ret_t mw_spi_read_regs(mw_spi_dev_t dev, uint8_t reg, uint8_t *buf, size_t len);

/**
 * @brief 单寄存器写
 */
app_ret_t mw_spi_write_reg(mw_spi_dev_t dev, uint8_t reg, uint8_t val);

/* ============================================================
 * 片选控制
 * ============================================================ */

app_ret_t mw_spi_cs_low(mw_spi_dev_t dev);
app_ret_t mw_spi_cs_high(mw_spi_dev_t dev);

/* ============================================================
 * 毫秒延时（设备层使用）
 * ============================================================ */
void mw_spi_delay_ms(uint32_t ms);

/* ============================================================
 * 初始化
 * ============================================================ */

/**
 * @brief SPI 平台层初始化（在 mw_init 中调用）
 */
void mw_spi_stm32_init(void);

#endif /* MW_SPI_STM32_H */

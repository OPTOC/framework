/**
 * @file bsp_spi_board.h
 * @brief BSP 板级 SPI 设备声明
 * @details 板级 SPI 设备声明
 */
#ifndef BSP_SPI_BOARD_H
#define BSP_SPI_BOARD_H

#include "bsp_spi.h"

/* ============================================================
 * 板级设备声明
 * ============================================================ */

/* SPI1 - 主传感器总线 */
extern bsp_spi_dev spi_sensor_dev;

/* SPI2 - 备用总线 */
extern bsp_spi_dev spi_aux_dev;

/* ============================================================
 * 设备获取接口
 * ============================================================ */

/**
 * @brief 获取主传感器 SPI 设备
 * @return SPI 设备句柄
 */
bsp_spi_dev bsp_board_get_spi_sensor(void);

/**
 * @brief 获取备用 SPI 设备
 * @return SPI 设备句柄
 */
bsp_spi_dev bsp_board_get_spi_aux(void);

/**
 * @brief 板级 SPI 初始化
 * @return 成功返回 BSP_OK
 */
bsp_ret_t bsp_spi_board_init(void);

#endif /* BSP_SPI_BOARD_H */

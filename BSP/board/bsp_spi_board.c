/**
 * @file bsp_spi_board.c
 * @brief BSP 板级 SPI 设备实现
 * @details 板级 SPI 设备初始化和获取
 */
#include "bsp_spi_board.h"
#include "bsp_board_conf.h"

/* ============================================================
 * 板级设备定义
 * ============================================================ */

bsp_spi_dev spi_sensor_dev = NULL;
bsp_spi_dev spi_aux_dev    = NULL;

/* ============================================================
 * 板级 SPI 初始化实现
 * ============================================================ */

bsp_ret_t bsp_spi_board_init(void)
{
    /* 配置 SPI1 - 主传感器总线
     * 模式 0、8 位、MSB 在前、软件 NSS、APB2=84MHz 下 21MHz(预分频 4) -
     * 满足 ICM-42688-P 24MHz 上限，保守更稳 */
    bsp_spi_config_t sensor_config = {
        .instance            = BSP_SPI1,
        .mode                = BSP_SPI_MODE_0,
        .datasize            = BSP_SPI_DATASIZE_8,
        .firstbit            = BSP_SPI_FIRSTBIT_MSB,
        .nss                 = BSP_SPI_NSS_SOFT,
        .baudrate_prescaler  = SPI_BAUDRATEPRESCALER_4,
        .cs_port             = BSP_SPI1_CS_PORT,
        .cs_pin              = BSP_SPI1_CS_PIN,
        .tx_dma_stream       = BSP_SPI1_DMA_STREAM_TX,
        .tx_dma_channel      = BSP_SPI1_DMA_CHANNEL,
        .rx_dma_stream       = BSP_SPI1_DMA_STREAM_RX,
        .rx_dma_channel      = BSP_SPI1_DMA_CHANNEL,
    };
    spi_sensor_dev = bsp_spi_init(&sensor_config);
    if (spi_sensor_dev == NULL) {
        return BSP_ERR;
    }

    /* 配置 SPI2 - 备用总线
     * 模式 0、8 位、MSB 在前、软件 NSS、无 DMA（暂用 IT） */
    bsp_spi_config_t aux_config = {
        .instance            = BSP_SPI2,
        .mode                = BSP_SPI_MODE_0,
        .datasize            = BSP_SPI_DATASIZE_8,
        .firstbit            = BSP_SPI_FIRSTBIT_MSB,
        .nss                 = BSP_SPI_NSS_SOFT,
        .baudrate_prescaler  = SPI_BAUDRATEPRESCALER_4,
        .cs_port             = NULL,            /* 不配置 CS，使用时由调用方控制 */
        .cs_pin              = 0,
        .tx_dma_stream       = NULL,
        .tx_dma_channel      = 0,
        .rx_dma_stream       = NULL,
        .rx_dma_channel      = 0,
    };
    spi_aux_dev = bsp_spi_init(&aux_config);
    if (spi_aux_dev == NULL) {
        return BSP_ERR;
    }

    return BSP_OK;
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

bsp_spi_dev bsp_board_get_spi_sensor(void)
{
    return spi_sensor_dev;
}

bsp_spi_dev bsp_board_get_spi_aux(void)
{
    return spi_aux_dev;
}

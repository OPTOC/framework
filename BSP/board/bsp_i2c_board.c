/**
 * @file bsp_i2c_board.c
 * @brief BSP 板级 I2C 设备实现
 * @details 板级 I2C 设备初始化和获取
 */
#include "bsp_i2c_board.h"
#include "bsp_board_conf.h"

/* ============================================================
 * 板级设备定义
 * ============================================================ */

bsp_i2c_dev i2c_sensor_dev = NULL;
bsp_i2c_dev i2c_aux_dev    = NULL;

/* ============================================================
 * 板级 I2C 初始化实现
 * ============================================================ */

bsp_ret_t bsp_i2c_board_init(void)
{
    /* 配置 I2C1 - 传感器总线（快速 400kHz + DMA） */
    bsp_i2c_config_t sensor_config = {
        .instance       = BSP_I2C1,
        .speed          = BSP_I2C_SPEED_FAST,
        .addr_mode      = BSP_I2C_ADDR_7BIT,
        .own_address    = 0,                 /* 关闭从模式 */
        .tx_dma_stream  = BSP_I2C1_DMA_STREAM_TX,
        .tx_dma_channel = BSP_I2C1_DMA_CHANNEL,
        .rx_dma_stream  = BSP_I2C1_DMA_STREAM_RX,
        .rx_dma_channel = BSP_I2C1_DMA_CHANNEL,
    };
    i2c_sensor_dev = bsp_i2c_init(&sensor_config);
    if (i2c_sensor_dev == NULL) {
        return BSP_ERR;
    }

    /* 配置 I2C2 - 备用总线（标准 100kHz，无 DMA） */
    bsp_i2c_config_t aux_config = {
        .instance       = BSP_I2C2,
        .speed          = BSP_I2C_SPEED_STANDARD,
        .addr_mode      = BSP_I2C_ADDR_7BIT,
        .own_address    = 0,
        .tx_dma_stream  = NULL,
        .tx_dma_channel = 0,
        .rx_dma_stream  = NULL,
        .rx_dma_channel = 0,
    };
    i2c_aux_dev = bsp_i2c_init(&aux_config);
    if (i2c_aux_dev == NULL) {
        return BSP_ERR;
    }

    return BSP_OK;
}

/* ============================================================
 * 设备获取实现
 * ============================================================ */

bsp_i2c_dev bsp_board_get_i2c_sensor(void)
{
    return i2c_sensor_dev;
}

bsp_i2c_dev bsp_board_get_i2c_aux(void)
{
    return i2c_aux_dev;
}

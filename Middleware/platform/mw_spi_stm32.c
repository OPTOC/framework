/**
 * @file mw_spi_stm32.c
 * @brief Middleware 层 SPI 平台实现
 * @details 将 BSP SPI 接口封装为 device 层可用的 mw_spi_* 接口。
 *          平台相关代码仅限此文件。
 */
#include "mw_spi_stm32.h"
#include "bsp_spi.h"
#include "bsp_spi_board.h"
#include "bsp_ret.h"
#include "mw_time_stm32.h"   /* mw_time_delay_ms */
#include <string.h>

/* ============================================================
 * 设备池
 * ============================================================ */

#define MW_SPI_POOL_SIZE  4

typedef struct {
    bsp_spi_dev bsp;
} mw_spi_pool_item_t;

static mw_spi_pool_item_t spi_pool[MW_SPI_POOL_SIZE];
static uint8_t            spi_pool_count = 0;

static mw_spi_dev_t dev_sensor = NULL;
static mw_spi_dev_t dev_aux    = NULL;

/* ============================================================
 * 内部函数
 * ============================================================ */

static mw_spi_dev_t mw_spi_alloc(bsp_spi_dev bsp)
{
    if (bsp == NULL || spi_pool_count >= MW_SPI_POOL_SIZE) {
        return NULL;
    }
    spi_pool[spi_pool_count].bsp = bsp;
    return (mw_spi_dev_t)&spi_pool[spi_pool_count++];
}

static app_ret_t mw_spi_convert(bsp_ret_t r)
{
    return (r == BSP_OK) ? APP_OK : APP_ERR;
}

/* ============================================================
 * 公共 API
 * ============================================================ */

mw_spi_dev_t mw_spi_get_sensor(void)
{
    return dev_sensor;
}

mw_spi_dev_t mw_spi_get_aux(void)
{
    return dev_aux;
}

app_ret_t mw_spi_transmit_receive(mw_spi_dev_t dev,
                                  const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (dev == NULL || len == 0) {
        return APP_ERR;
    }
    if (tx == NULL) {
        return APP_ERR;
    }
    mw_spi_pool_item_t *item = (mw_spi_pool_item_t *)dev;

    /* 关键：HAL 库 STM32F4 v1.27+ 在 HAL_SPI_TransmitReceive 入口会检查
     * pRxData == NULL 并返回 HAL_ERROR。device 驱动经常传 NULL 表示
     * "我不关心接收数据"，但 HAL 不接受。
     * 这里在调用方传 NULL 时给一个 dummy rx 缓冲区。
     * 缓冲大小 144 = 1 cmd + 8 个 ICM-42688-P FIFO 样本 (16B/sample) */
    uint8_t dummy[144];
    uint8_t *actual_rx = (rx != NULL) ? rx : dummy;
    if (len > sizeof(dummy)) {
        return APP_ERR;  /* 超过栈缓冲上限 */
    }

    /* 软件 NSS 模式下：HAL_SPI_TransmitReceive 不会自动控制 CS，
     * 必须在 transfer 前后手动拉低/拉高 NSS 引脚 */
    bsp_ret_t rc;
    rc = bsp_spi_cs_low(item->bsp);
    if (rc != BSP_OK) {
        /* 没有软件 CS（GPIO 输出），bsp_spi 会直接调 HAL 内部 CS 控制 */
    }
    rc = bsp_spi_transmit_receive(item->bsp, tx, actual_rx, len, 100);
    bsp_spi_cs_high(item->bsp);
    return mw_spi_convert(rc);
}

app_ret_t mw_spi_read_reg(mw_spi_dev_t dev, uint8_t reg, uint8_t *val)
{
    return mw_spi_read_regs(dev, reg, val, 1);
}

app_ret_t mw_spi_read_regs(mw_spi_dev_t dev, uint8_t reg, uint8_t *buf, size_t len)
{
    if (dev == NULL || buf == NULL || len == 0) {
        return APP_ERR;
    }
    mw_spi_pool_item_t *item = (mw_spi_pool_item_t *)dev;
    return mw_spi_convert(bsp_spi_receive(item->bsp, buf, len, 100));
    /* 注意：reg 字段（带 read flag）需由调用方提前通过 CS 控制时序写入到 MOSI 上。
     * 当前 bsp_spi_receive 不带 cmd 前缀，因此设备驱动应使用
     * mw_spi_transmit_receive 自行构造 [cmd_byte | dummy_bytes] 帧。
     * 本接口保留以便将来支持硬件 CMD 模式。 */
}

app_ret_t mw_spi_write_reg(mw_spi_dev_t dev, uint8_t reg, uint8_t val)
{
    if (dev == NULL) {
        return APP_ERR;
    }
    mw_spi_pool_item_t *item = (mw_spi_pool_item_t *)dev;
    uint8_t tx[2] = { (uint8_t)(reg & 0x7F), val };
    return mw_spi_convert(bsp_spi_transmit(item->bsp, tx, 2, 100));
}

app_ret_t mw_spi_cs_low(mw_spi_dev_t dev)
{
    if (dev == NULL) {
        return APP_ERR;
    }
    mw_spi_pool_item_t *item = (mw_spi_pool_item_t *)dev;
    return mw_spi_convert(bsp_spi_cs_low(item->bsp));
}

app_ret_t mw_spi_cs_high(mw_spi_dev_t dev)
{
    if (dev == NULL) {
        return APP_ERR;
    }
    mw_spi_pool_item_t *item = (mw_spi_pool_item_t *)dev;
    return mw_spi_convert(bsp_spi_cs_high(item->bsp));
}

void mw_spi_delay_ms(uint32_t ms)
{
    mw_time_delay_ms(ms);
}

/* ============================================================
 * 初始化
 * ============================================================ */

void mw_spi_stm32_init(void)
{
    spi_pool_count = 0;

    bsp_spi_dev bsp_sensor = bsp_board_get_spi_sensor();
    bsp_spi_dev bsp_aux    = bsp_board_get_spi_aux();

    if (bsp_sensor != NULL) {
        dev_sensor = mw_spi_alloc(bsp_sensor);
    }
    if (bsp_aux != NULL) {
        dev_aux = mw_spi_alloc(bsp_aux);
    }
}

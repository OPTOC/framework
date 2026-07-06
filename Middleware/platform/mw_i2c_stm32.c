/**
 * @file mw_i2c_stm32.c
 * @brief Middleware 层 I2C 平台实现
 */
#include "mw_i2c_stm32.h"

#include "bsp_i2c.h"
#include "bsp_i2c_board.h"
#include "bsp_ret.h"
#include "mw_time_stm32.h"

#define MW_I2C_POOL_SIZE  3U

typedef struct {
    bsp_i2c_dev bsp;  /* BSP I2C 句柄，只在平台层保存。 */
} mw_i2c_pool_item_t;

/*
 * 使用静态池保存 Middleware I2C 句柄：
 * 1. 避免在嵌入式运行期动态分配内存。
 * 2. 让 device 层拿到的是不透明句柄，而不是 BSP/HAL 具体类型。
 * 3. 后续新增 I2C3 或软件 I2C 时，只需要扩大池和映射函数。
 */
static mw_i2c_pool_item_t i2c_pool[MW_I2C_POOL_SIZE];
static uint8_t i2c_pool_count = 0U;

static mw_i2c_dev_t dev_sensor = NULL;
static mw_i2c_dev_t dev_aux = NULL;

static mw_i2c_dev_t mw_i2c_alloc(bsp_i2c_dev bsp)
{
    if (bsp == NULL || i2c_pool_count >= MW_I2C_POOL_SIZE) {
        return NULL;
    }

    i2c_pool[i2c_pool_count].bsp = bsp;
    return (mw_i2c_dev_t)&i2c_pool[i2c_pool_count++];
}

static app_ret_t mw_i2c_convert(bsp_ret_t ret)
{
    /*
     * BSP_BUSY/BSP_TIMEOUT 在传感器轮询场景里通常代表“暂时没完成”，
     * 映射为 APP_NO_DATA，便于上层和真实参数错误/硬件错误区分。
     */
    if (ret == BSP_OK) {
        return APP_OK;
    }
    if (ret == BSP_TIMEOUT || ret == BSP_BUSY) {
        return APP_NO_DATA;
    }
    return APP_ERR;
}

static uint16_t mw_i2c_hal_addr(uint8_t addr_7bit)
{
    /* STM32 HAL 需要传入左移后的 8-bit 地址，device 层统一使用数据手册 7-bit 地址。 */
    return (uint16_t)addr_7bit << 1;
}

mw_i2c_dev_t mw_i2c_get_sensor(void)
{
    return dev_sensor;
}

mw_i2c_dev_t mw_i2c_get_aux(void)
{
    return dev_aux;
}

app_ret_t mw_i2c_is_ready(mw_i2c_dev_t dev, uint8_t addr_7bit,
                          uint32_t trials, uint32_t timeout_ms)
{
    if (dev == NULL) {
        return APP_ERR;
    }

    mw_i2c_pool_item_t *item = (mw_i2c_pool_item_t *)dev;
    return mw_i2c_convert(bsp_i2c_is_device_ready(item->bsp,
                                                  mw_i2c_hal_addr(addr_7bit),
                                                  trials,
                                                  timeout_ms));
}

app_ret_t mw_i2c_mem_write(mw_i2c_dev_t dev, uint8_t addr_7bit,
                           uint16_t reg, uint8_t reg_size,
                           const uint8_t *data, size_t len,
                           uint32_t timeout_ms)
{
    if (dev == NULL || data == NULL || len == 0U) {
        return APP_ERR;
    }

    mw_i2c_pool_item_t *item = (mw_i2c_pool_item_t *)dev;
    return mw_i2c_convert(bsp_i2c_mem_write(item->bsp,
                                            mw_i2c_hal_addr(addr_7bit),
                                            reg,
                                            reg_size,
                                            data,
                                            len,
                                            timeout_ms));
}

app_ret_t mw_i2c_mem_read(mw_i2c_dev_t dev, uint8_t addr_7bit,
                          uint16_t reg, uint8_t reg_size,
                          uint8_t *data, size_t len,
                          uint32_t timeout_ms)
{
    if (dev == NULL || data == NULL || len == 0U) {
        return APP_ERR;
    }

    mw_i2c_pool_item_t *item = (mw_i2c_pool_item_t *)dev;
    return mw_i2c_convert(bsp_i2c_mem_read(item->bsp,
                                           mw_i2c_hal_addr(addr_7bit),
                                           reg,
                                           reg_size,
                                           data,
                                           len,
                                           timeout_ms));
}

void mw_i2c_delay_ms(uint32_t ms)
{
    mw_time_delay_ms(ms);
}

void mw_i2c_stm32_init(void)
{
    i2c_pool_count = 0U;

    /*
     * BSP board 层负责 GPIO、时钟、DMA、I2C 外设初始化；
     * Middleware 这里只登记可供传感器驱动使用的逻辑总线。
     */
    dev_sensor = mw_i2c_alloc(bsp_board_get_i2c_sensor());
    dev_aux = mw_i2c_alloc(bsp_board_get_i2c_aux());
}

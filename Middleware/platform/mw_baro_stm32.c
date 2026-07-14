/**
 * @file mw_baro_stm32.c
 * @brief Middleware 层气压计 STM32 平台实现
 * @details 当前默认实例化 SPL06；后续新增芯片时只替换这里的后端创建逻辑。
 */
#include "mw_baro_stm32.h"

#include "baro_dev.h"
#include "bsp_board_conf.h"
#include "debug.h"
#include "mw_i2c_stm32.h"
#include "spl06.h"

#include <string.h>

#define TAG "BARO"

#ifndef BSP_BARO_ENABLE
#define BSP_BARO_ENABLE 1
#endif

#ifndef BSP_BARO_DRIVER_SPL06
#define BSP_BARO_DRIVER_SPL06 1
#endif

#ifndef BSP_BARO_SPL06_ADDR_7BIT
#define BSP_BARO_SPL06_ADDR_7BIT SPL06_DEFAULT_ADDR_7BIT
#endif

#ifndef BSP_BARO_SPL06_PRES_OSR
#define BSP_BARO_SPL06_PRES_OSR SPL06_OSR_8X
#endif

#ifndef BSP_BARO_SPL06_TEMP_OSR
#define BSP_BARO_SPL06_TEMP_OSR SPL06_OSR_8X
#endif

/*
 * 当前工程只实例化一个主气压计。
 * 设备对象和后端私有数据都放在静态区，避免生命周期和动态内存问题。
 */
static baro_dev_t baro_dev_obj;
static spl06_priv_t spl06_priv_obj;
static uint8_t baro_inited_ok = 0U;

mw_baro_dev_t mw_baro_get_dev_internal(void)
{
    if (baro_inited_ok == 0U) {
        return NULL;
    }
    return (mw_baro_dev_t)&baro_dev_obj;
}

app_ret_t mw_baro_read(mw_baro_dev_t dev, void *data)
{
    int rc;

    if (dev == NULL || data == NULL) {
        return APP_ERR;
    }

    rc = baro_read((baro_dev_t *)dev, (baro_data_t *)data);
    /*
     * 把 device 层的气压计三态返回值转换成工程统一 app_ret_t，
     * APP 只关心 OK/NO_DATA/ERR，不需要包含具体后端头文件。
     */
    switch (rc) {
    case BARO_READ_OK:     return APP_OK;
    case BARO_READ_NODATA: return APP_NO_DATA;
    default:               return APP_ERR;
    }
}

const char *mw_baro_get_type_name(mw_baro_dev_t dev)
{
    if (dev == NULL) {
        return NULL;
    }
    return ((baro_dev_t *)dev)->name;
}

void mw_baro_stm32_init(void)
{
#if BSP_BARO_ENABLE
    /*
     * board 配置宏是传感器选型和默认参数的唯一入口。
     * 换芯片或调整过采样时，优先修改 BSP 配置，而不是改 APP。
     */
    spl06_config_t cfg = {
        .addr_7bit = BSP_BARO_SPL06_ADDR_7BIT,
        .pres_osr = BSP_BARO_SPL06_PRES_OSR,
        .temp_osr = BSP_BARO_SPL06_TEMP_OSR,
    };

    baro_inited_ok = 0U;
    memset(&baro_dev_obj, 0, sizeof(baro_dev_obj));
    memset(&spl06_priv_obj, 0, sizeof(spl06_priv_obj));

    if (mw_i2c_get_sensor() == NULL) {
        MW_LOG_E(TAG, "no I2C bus");
        return;
    }

#if BSP_BARO_DRIVER_SPL06
    /* 根据宏选择 SPL06 后端；后续新增芯片时可在这里增加 elif 分支。 */
    if (spl06_create(&baro_dev_obj, &spl06_priv_obj, &cfg) != 0) {
        return;
    }
#else
    MW_LOG_E(TAG, "no baro driver enabled");
    return;
#endif

    if (baro_init(&baro_dev_obj) != 0) {
        /* 初始化失败时清空对象，避免 APP 拿到半初始化设备。 */
        memset(&baro_dev_obj, 0, sizeof(baro_dev_obj));
        memset(&spl06_priv_obj, 0, sizeof(spl06_priv_obj));
        return;
    }

    baro_inited_ok = 1U;
    MW_LOG_I(TAG, "init OK: %s", baro_dev_obj.name);
#else
    baro_inited_ok = 0U;
#endif
}

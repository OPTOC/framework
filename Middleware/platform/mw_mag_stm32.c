/**
 * @file mw_mag_stm32.c
 * @brief Middleware 层磁力计 STM32 平台实现
 * @details 当前默认实例化 QMC5883；后续新增芯片时只替换这里的后端创建逻辑。
 */
#include "mw_mag_stm32.h"

#include "bsp_board_conf.h"
#include "debug.h"
#include "mag_dev.h"
#include "math/rotation.h"
#include "mw_i2c_stm32.h"
#include "qmc5883.h"

#include <string.h>

#define TAG "MAG"

#ifndef BSP_MAG_ENABLE
#define BSP_MAG_ENABLE 1
#endif

#ifndef BSP_MAG_DRIVER_QMC5883
#define BSP_MAG_DRIVER_QMC5883 1
#endif

#ifndef BSP_MAG_QMC5883_ADDR_7BIT
#define BSP_MAG_QMC5883_ADDR_7BIT QMC5883_DEFAULT_ADDR_7BIT
#endif

#ifndef BSP_MAG_QMC5883_ODR
#define BSP_MAG_QMC5883_ODR QMC5883_ODR_100HZ
#endif

#ifndef BSP_MAG_QMC5883_RANGE
#define BSP_MAG_QMC5883_RANGE QMC5883_RANGE_2G
#endif

#ifndef BSP_MAG_QMC5883_OSR
#define BSP_MAG_QMC5883_OSR QMC5883_OSR_512
#endif

#ifndef BSP_MAG_ROTATION
#define BSP_MAG_ROTATION ROTATION_NONE
#endif

/*
 * 当前工程只实例化一个主磁力计。
 * 设备对象和后端私有数据都放在静态区，避免生命周期和动态内存问题。
 */
static mag_dev_t mag_dev_obj;
static qmc5883_priv_t qmc5883_priv_obj;
static uint8_t mag_inited_ok = 0U;
static mw_rotation_t mag_rotation = (mw_rotation_t)BSP_MAG_ROTATION;

mw_mag_dev_t mw_mag_get_dev_internal(void)
{
    if (mag_inited_ok == 0U) {
        return NULL;
    }
    return (mw_mag_dev_t)&mag_dev_obj;
}

app_ret_t mw_mag_read(mw_mag_dev_t dev, void *data)
{
    int rc;

    if (dev == NULL || data == NULL) {
        return APP_ERR;
    }

    rc = mag_read((mag_dev_t *)dev, (mag_data_t *)data);
    /*
     * 这里把 device 层的磁力计三态返回值转换成工程统一 app_ret_t。
     * APP 只关心 OK/NO_DATA/ERR，不需要包含具体后端头文件。
     */
    switch (rc) {
    case MAG_READ_OK:     return APP_OK;
    case MAG_READ_NODATA: return APP_NO_DATA;
    default:              return APP_ERR;
    }
}

const char *mw_mag_get_type_name(mw_mag_dev_t dev)
{
    if (dev == NULL) {
        return NULL;
    }
    return ((mag_dev_t *)dev)->name;
}

void mw_mag_set_rotation(mw_rotation_t r)
{
    if (MW_ROTATION_IS_VALID(r)) {
        mag_rotation = r;
    }
}

mw_rotation_t mw_mag_get_rotation(void)
{
    return mag_rotation;
}

void mw_mag_stm32_init(void)
{
#if BSP_MAG_ENABLE
    /*
     * board 配置宏是传感器选型和默认参数的唯一入口。
     * 换芯片或调整量程/输出率时，优先修改 BSP 配置，而不是改 APP。
     */
    qmc5883_config_t cfg = {
        .addr_7bit = BSP_MAG_QMC5883_ADDR_7BIT,
        .odr = BSP_MAG_QMC5883_ODR,
        .range = BSP_MAG_QMC5883_RANGE,
        .osr = BSP_MAG_QMC5883_OSR,
    };

    mag_inited_ok = 0U;
    mag_rotation = (mw_rotation_t)BSP_MAG_ROTATION;
    memset(&mag_dev_obj, 0, sizeof(mag_dev_obj));
    memset(&qmc5883_priv_obj, 0, sizeof(qmc5883_priv_obj));

    if (mw_i2c_get_sensor() == NULL) {
        MW_LOG_E(TAG, "no I2C bus");
        return;
    }

#if BSP_MAG_DRIVER_QMC5883
    /* 根据宏选择 QMC5883 后端；后续新增芯片时可在这里增加 elif 分支。 */
    if (qmc5883_create(&mag_dev_obj, &qmc5883_priv_obj, &cfg) != 0) {
        return;
    }
#else
    MW_LOG_E(TAG, "no mag driver enabled");
    return;
#endif

    if (mag_init(&mag_dev_obj) != 0) {
        /* 初始化失败时清空对象，避免 APP 拿到半初始化设备。 */
        memset(&mag_dev_obj, 0, sizeof(mag_dev_obj));
        memset(&qmc5883_priv_obj, 0, sizeof(qmc5883_priv_obj));
        return;
    }

    mag_inited_ok = 1U;
    MW_LOG_I(TAG, "init OK: %s rotation=%s",
             mag_dev_obj.name,
             mw_rotation_name(mag_rotation));
#else
    mag_inited_ok = 0U;
    mag_rotation = (mw_rotation_t)BSP_MAG_ROTATION;
#endif
}

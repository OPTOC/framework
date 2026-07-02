/**
 * @file mw_imu_stm32.c
 * @brief Middleware 层 IMU 设备 STM32 平台实现
 * @details 实例化 ICM-42688 驱动并实现 mw_get_imu / mw_imu_read 等 APP 接口。
 *          平台相关代码仅限此文件。
 */
#include "mw_imu_stm32.h"
#include "imu_dev.h"
#include "icm42688.h"
#include "icm42688_regs.h"
#include "mw_spi_stm32.h"
#include "debug.h"
#include <string.h>

#define TAG "IMU"
/* ============================================================
 * 静态设备实例
 * ============================================================ */

static imu_dev_t        imu_dev_obj;
static icm42688_priv_t  imu_priv_obj;
static int              imu_inited_ok = 0;

/* ============================================================
 * 内部接口（被 mw_stm32.c 转发）
 * ============================================================ */

mw_imu_dev_t mw_imu_get_dev_internal(void)
{
    if (!imu_inited_ok) {
        return NULL;
    }
    return (mw_imu_dev_t)&imu_dev_obj;
}

/* ============================================================
 * 设备操作实现
 * ============================================================ */

app_ret_t mw_imu_read(mw_imu_dev_t dev, void *data)
{
    if (dev == NULL || data == NULL) {
        return APP_ERR;
    }
    imu_dev_t *idev = (imu_dev_t *)dev;
    /* 设备层三态返回：OK / NODATA(暂无新样本) / ERR(真实错误)
     * 中间件如实映射给 APP 层，便于 APP 区分"正常空读"与"通信错误"。 */
    int rc = imu_read(idev, (imu_data_t *)data);
    switch (rc) {
    case IMU_READ_OK:     return APP_OK;
    case IMU_READ_NODATA: return APP_NO_DATA;
    default:              return APP_ERR;
    }
}

const char *mw_imu_get_type_name(mw_imu_dev_t dev)
{
    if (dev == NULL) return NULL;
    return icm42688_get_type_name((const imu_dev_t *)dev);
}

/* ============================================================
 * 初始化
 * ============================================================ */

void mw_imu_stm32_init(void)
{
    /* 1. SPI 总线必须先初始化 */
    if (mw_spi_get_sensor() == NULL) {
        MW_LOG_E(TAG, "no SPI bus");
        return;
    }

    /* 2. 默认配置：±2000dps / ±16g / 1kHz */
    icm42688_config_t cfg = {
        .gyro_fs  = ICM_GYRO_FS_2000DPS,
        .accel_fs = ICM_ACCEL_FS_16G,
        .odr      = ICM_ODR_1KHZ,
    };

    if (icm42688_create(&imu_dev_obj, &imu_priv_obj, &cfg) != 0) {
        return;
    }

    /* 3. 设备初始化（含 WHOAMI 检测），过程中 print 详细信息 */
    if (imu_init(&imu_dev_obj) != 0) {
        memset(&imu_dev_obj, 0, sizeof(imu_dev_obj));
        memset(&imu_priv_obj, 0, sizeof(imu_priv_obj));
        return;
    }

    imu_inited_ok = 1;
}

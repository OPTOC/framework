/**
 * @file icm42688.h
 * @brief ICM-42688-P / ICM-42688-V SPI 驱动（6 轴 IMU）
 * @details Middleware/device/imu/icm42688.h
 *          适配 SPI 模式（用户板：SPI1 + 独立 CS 引脚）。
 *          仅通过 Middleware 接口（mw_get_spi_sensor / mw_spi_*）访问硬件。
 *          与 mpu6xxx 的区别：
 *            1) 寄存器地址完全不同（Bank 0/1/2）
 *            2) 软复位走 DEVICE_CONFIG[0]
 *            3) 量程/ODR 编码嵌入 GYRO_CONFIG0/ACCEL_CONFIG0
 *            4) 数据寄存器小端序（低地址=低字节）
 *            5) WHOAMI 0x47（P）/ 0xDB（V）
 *            6) 14 字节 burst 起始 0x1D（TEMP+ACCEL+GYRO）
 */
#ifndef ICM42688_H
#define ICM42688_H

#include "imu_dev.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================================================
 * 设备类型
 * ============================================================ */

typedef enum {
    ICM_TYPE_UNKNOWN = 0,
    ICM_TYPE_ICM42688_P,   /* WHOAMI = 0x47 */
    ICM_TYPE_ICM42688_V,   /* WHOAMI = 0xDB (variant) */
} icm_type_t;

/* ============================================================
 * 配置参数
 * ============================================================ */

typedef enum {
    ICM_GYRO_FS_2000DPS = 0,
    ICM_GYRO_FS_1000DPS,
    ICM_GYRO_FS_500DPS,
    ICM_GYRO_FS_250DPS,
    ICM_GYRO_FS_125DPS,
    ICM_GYRO_FS_62DPS,
    ICM_GYRO_FS_31DPS,
    ICM_GYRO_FS_15DPS,
} icm_gyro_fs_t;

typedef enum {
    ICM_ACCEL_FS_16G = 0,
    ICM_ACCEL_FS_8G,
    ICM_ACCEL_FS_4G,
    ICM_ACCEL_FS_2G,
} icm_accel_fs_t;

typedef enum {
    ICM_ODR_8KHZ    = 0,
    ICM_ODR_4KHZ    = 1,
    ICM_ODR_2KHZ    = 2,
    ICM_ODR_1KHZ    = 3,
    ICM_ODR_200HZ   = 4,
    ICM_ODR_100HZ   = 5,
    ICM_ODR_50HZ    = 6,
    ICM_ODR_25HZ    = 7,
    ICM_ODR_12_5HZ  = 8,
} icm_odr_t;

typedef struct {
    icm_gyro_fs_t  gyro_fs;     /* 陀螺量程 */
    icm_accel_fs_t accel_fs;    /* 加速度量程 */
    icm_odr_t      odr;         /* 数据输出速率 */
} icm42688_config_t;

/* ============================================================
 * 驱动私有数据
 * ============================================================ */

typedef struct {
    icm_type_t          type;          /* 设备型号 */
    const char         *type_name;     /* 型号字符串 */
    icm42688_config_t   cfg;           /* 当前配置 */
    uint16_t            gyro_fs_dps;   /* 当前陀螺量程（°/s） */
    uint16_t            accel_fs_g;    /* 当前加速度量程（g） */
    uint16_t            odr_hz;        /* 当前 ODR（Hz） */
    bool                initialized;   /* 是否已初始化 */
    /* FIFO 状态 */
    uint8_t             fifo_last_count;   /* 最近一次 read() drain 出的样本数（诊断用） */
    uint16_t            fifo_last_tmst;    /* 最近一个 sample 的硬件时间戳 */
} icm42688_priv_t;

/* ============================================================
 * 公共 API
 * ============================================================ */

/**
 * @brief 创建 ICM-42688 设备实例
 * @param dev   静态分配的 imu_dev_t
 * @param priv  静态分配的 icm42688_priv_t
 * @param cfg   配置参数（NULL = 默认：±2000dps / ±16g / 1kHz）
 * @return 0=成功
 */
int icm42688_create(imu_dev_t *dev, icm42688_priv_t *priv, const icm42688_config_t *cfg);

/**
 * @brief 获取设备型号字符串
 */
const char *icm42688_get_type_name(const imu_dev_t *dev);

#endif /* ICM42688_H */

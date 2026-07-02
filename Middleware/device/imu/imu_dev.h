/**
 * @file imu_dev.h
 * @brief IMU 统一抽象接口（多态基类）
 * @details Middleware/device/imu/imu_dev.h
 *          参考 requirements.md §三「统一设备接口规则」：
 *          同类设备必须提供一致的抽象接口（ops 回调 + drv_instance）。
 *          任何 IMU 驱动（如 icm42688 / bmi270）都必须实现并注册这组 ops，
 *          APP 层只通过 imu_init / imu_read / imu_health 等宏访问设备。
 *
 *          Middleware 层本身不直接调用 BSP，本文件 100% 平台无关。
 *          平台相关代码（SPI/I2C 收发）由各驱动内部通过 mw_get_* 获取句柄。
 */
#ifndef IMU_DEV_H
#define IMU_DEV_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ============================================================
 * 读取返回码
 * ============================================================
 * read() 回调统一返回下列三态，调用方据此区分"暂无新数据"与"真实错误"：
 *   IMU_READ_OK     (0)  本拍读到新样本，data 已填充
 *   IMU_READ_NODATA (1)  FIFO 暂无新样本（正常现象，非错误，复用上一帧即可）
 *   IMU_READ_ERR   (-1)  SPI 通信失败 / FIFO 包头损坏等真实错误
 * 兼容性：旧调用方按 (rc != 0) 判失败时，NODATA 也会被当作"未读到"，安全。
 */
#define IMU_READ_OK         0
#define IMU_READ_NODATA     1
#define IMU_READ_ERR      (-1)

/* ============================================================
 * 数据结构
 * ============================================================ */

/**
 * @brief 陀螺仪量程
 */
typedef enum {
    IMU_GYRO_FS_250DPS  = 0,  ///< ±250 °/s
    IMU_GYRO_FS_500DPS  = 1,  ///< ±500 °/s
    IMU_GYRO_FS_1000DPS = 2,  ///< ±1000 °/s
    IMU_GYRO_FS_2000DPS = 3,  ///< ±2000 °/s
} imu_gyro_fs_t;

/**
 * @brief 加速度量程
 */
typedef enum {
    IMU_ACCEL_FS_2G  = 0,  ///< ±2 g
    IMU_ACCEL_FS_4G  = 1,  ///< ±4 g
    IMU_ACCEL_FS_8G  = 2,  ///< ±8 g
    IMU_ACCEL_FS_16G = 3,  ///< ±16 g
} imu_accel_fs_t;

/**
 * @brief IMU 原始数据（16-bit 有符号，原始寄存器值）
 * @details 由驱动填充；APP 层可使用 imu_*_to_physical() 转换为物理量
 */
typedef struct {
    /* 陀螺仪 (LSB) */
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    /* 加速度 (LSB) */
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    /* 温度 (LSB) */
    int16_t temp;
    /* 时间戳（ms），由驱动在读取瞬间打戳 */
    uint32_t timestamp_ms;
} imu_data_t;

/**
 * @brief 设备操作接口（虚函数表）
 */
typedef struct imu_dev_s {
    const char            *name;          ///< 设备名，如 "ICM-42688-P"
    int                  (*init)(struct imu_dev_s *dev);
    int                  (*read)(struct imu_dev_s *dev, imu_data_t *data);
    int                  (*self_test)(struct imu_dev_s *dev);
    int                  (*get_gyro_fs_dps)(struct imu_dev_s *dev, uint16_t *fs);
    int                  (*get_accel_fs_g)(struct imu_dev_s *dev, uint16_t *fs);
    void                 *priv;           ///< 驱动私有数据（具体驱动结构体）
} imu_dev_t;

/* ============================================================
 * 通用 ops 调用宏（参考 requirements.md 示例）
 * ============================================================ */

#define imu_init(dev)          ((dev)->init          ? (dev)->init(dev)                       : -1)
#define imu_read(dev, d)       ((dev)->read          ? (dev)->read(dev, d)                    : -1)
#define imu_self_test(dev)     ((dev)->self_test     ? (dev)->self_test(dev)                  : -1)
#define imu_get_gyro_fs_dps(dev, fs)  ((dev)->get_gyro_fs_dps  ? (dev)->get_gyro_fs_dps(dev, fs)  : -1)
#define imu_get_accel_fs_g(dev, fs)   ((dev)->get_accel_fs_g   ? (dev)->get_accel_fs_g(dev, fs)   : -1)

/* ============================================================
 * 物理量转换辅助（与具体驱动解耦，APP 层可直接使用）
 * ============================================================ */

/**
 * @brief 陀螺仪原始值转 °/s
 * @param raw  原始 LSB
 * @param fs   满量程（°/s），如 2000
 * @return     角速度（°/s）
 */
static inline __attribute__((always_inline)) float imu_gyro_raw_to_dps(int16_t raw, uint16_t fs)
{
    /* 量程与灵敏度对应关系：灵敏度 = 32768 / fs，故转换 = raw * fs / 32768 */
    return (float)raw * (float)fs / 32768.0f;
}

/**
 * @brief 加速度原始值转 g
 */
static inline __attribute__((always_inline)) float imu_accel_raw_to_g(int16_t raw, uint16_t fs)
{
    /* 灵敏度 = 32768 / fs (fs 单位为 g) */
    return (float)raw * (float)fs / 32768.0f;
}

/**
 * @brief 温度原始值转 ℃（MPU6xxx 公式）
 * @details MPU6xxx 公式：T(°C) = raw/340 + 36.53
 */
static inline __attribute__((always_inline)) float imu_temp_raw_to_c(int16_t raw)
{
    return (float)raw / 340.0f + 36.53f;
}

/**
 * @brief ICM-42688-P FIFO 温度原始值转 ℃（宏版本，避免跨 TU 链接问题）
 * @details 当前驱动把 FIFO 包中的 8-bit 温度放入 imu_data_t.temp；
 *          FIFO 8-bit 公式：T(°C) = raw/2.07 + 25。
 */
#define imu_temp_raw_to_c_icm(raw)  ((float)(int8_t)(raw) / 2.07f + 25.0f)

#endif /* IMU_DEV_H */

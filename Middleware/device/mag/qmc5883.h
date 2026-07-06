/**
 * @file qmc5883.h
 * @brief QMC5883 三轴磁力计后端驱动
 */
#ifndef QMC5883_H
#define QMC5883_H

#include "mag_dev.h"

#include <stdint.h>

#define QMC5883_DEFAULT_ADDR_7BIT  0x0DU

typedef enum {
    /* 输出数据率，写入 CONTROL1 的 ODR[3:2] 字段。 */
    QMC5883_ODR_10HZ = 0,
    QMC5883_ODR_50HZ,
    QMC5883_ODR_100HZ,
    QMC5883_ODR_200HZ,
} qmc5883_odr_t;

typedef enum {
    /* 磁场量程：2G 灵敏度更高，8G 抗饱和能力更强。 */
    QMC5883_RANGE_2G = 0,
    QMC5883_RANGE_8G,
} qmc5883_range_t;

typedef enum {
    /* 过采样率：数值越大输出越平滑，但响应速度和功耗会受影响。 */
    QMC5883_OSR_512 = 0,
    QMC5883_OSR_256,
    QMC5883_OSR_128,
    QMC5883_OSR_64,
} qmc5883_osr_t;

typedef struct {
    uint8_t addr_7bit;          /* I2C 7-bit 地址 */
    qmc5883_odr_t odr;          /* 输出速率 */
    qmc5883_range_t range;      /* 量程 */
    qmc5883_osr_t osr;          /* 过采样率 */
} qmc5883_config_t;

typedef struct {
    qmc5883_config_t cfg;       /* 当前配置 */
    float scale_ut_per_lsb;     /* 原始值到 uT 的比例 */
    uint32_t read_ok;           /* 诊断计数 */
    uint32_t read_nodata;
    uint32_t read_err;
    bool initialized;
} qmc5883_priv_t;

int qmc5883_create(mag_dev_t *dev, qmc5883_priv_t *priv, const qmc5883_config_t *cfg);
const char *qmc5883_get_type_name(const mag_dev_t *dev);

#endif /* QMC5883_H */

/**
 * @file spl06.h
 * @brief Goertek SPL06-001 / SPA06-003 气压计后端驱动
 * @details I2C 接口，默认 7-bit 地址 0x76（SDO 拉高为 0x77）。参考 ArduPilot AP_Baro_SPL06。
 *          同一驱动按芯片 ID 自动识别 SPL06(0x10) 与 SPA06(0x11)：SPA06 多两个校准
 *          系数 c31/c40，气压补偿公式多一阶。
 */
#ifndef SPL06_H
#define SPL06_H

#include "baro_dev.h"

#include <stdint.h>

#define SPL06_DEFAULT_ADDR_7BIT  0x76U

/*
 * 后台连续测量的采样率（Hz），气压/温度同此速率。对应 ArduPilot
 * AP_Baro_SPL06 的 SPL06_BACKGROUND_SAMPLE_RATE。上层轮询节拍应据此设置：
 * 以高于该速率的频率轮询只会频繁读到"无新样本"(NODATA)，并不会提高数据新鲜度。
 */
#define SPL06_BACKGROUND_SAMPLE_RATE_HZ  32U

/**
 * @brief 芯片型号（按 ID 寄存器自动识别）
 */
typedef enum {
    SPL06_TYPE_SPL06 = 0,   /* 芯片 ID 0x10 */
    SPL06_TYPE_SPA06,       /* 芯片 ID 0x11，多 c31/c40 系数与一阶补偿项 */
} spl06_type_t;

/**
 * @brief 过采样率（同时决定寄存器配置值与原始值缩放系数）
 * @note  枚举值即写入 PRS_CFG/TMP_CFG 低 4 位的采样配置值（ffs(n)-1）。
 *        采样率高于 8x 时驱动会自动置位 CFG_REG 的结果移位标志。
 */
typedef enum {
    SPL06_OSR_1X = 0,
    SPL06_OSR_2X,
    SPL06_OSR_4X,
    SPL06_OSR_8X,     /* 默认：AP 建议不超过 8x，否则单次测量时间过长 */
    SPL06_OSR_16X,
    SPL06_OSR_32X,
    SPL06_OSR_64X,
    SPL06_OSR_128X,
} spl06_osr_t;

typedef struct {
    uint8_t addr_7bit;       /* I2C 7-bit 地址 */
    spl06_osr_t pres_osr;    /* 气压过采样率 */
    spl06_osr_t temp_osr;    /* 温度过采样率 */
} spl06_config_t;

typedef struct {
    spl06_config_t cfg;      /* 当前配置 */
    spl06_type_t type;       /* 识别到的芯片型号 */

    /* 出厂校准系数（不同位宽，读自寄存器 0x10 起，需按位段拼接并做符号扩展） */
    int32_t c00;             /* 20 bit */
    int32_t c10;             /* 20 bit */
    int16_t c0;              /* 12 bit */
    int16_t c1;              /* 12 bit */
    int16_t c01;             /* 16 bit */
    int16_t c11;             /* 16 bit */
    int16_t c20;             /* 16 bit */
    int16_t c21;             /* 16 bit */
    int16_t c30;             /* 16 bit */
    int16_t c31;             /* 12 bit，仅 SPA06 */
    int16_t c40;             /* 12 bit，仅 SPA06 */

    float kp;                /* 气压原始值缩放系数（由 pres_osr 决定） */
    float kt;                /* 温度原始值缩放系数（由 temp_osr 决定） */

    uint32_t read_ok;        /* 诊断计数 */
    uint32_t read_nodata;
    uint32_t read_err;
    bool initialized;
} spl06_priv_t;

int spl06_create(baro_dev_t *dev, spl06_priv_t *priv, const spl06_config_t *cfg);
const char *spl06_get_type_name(const baro_dev_t *dev);

#endif /* SPL06_H */

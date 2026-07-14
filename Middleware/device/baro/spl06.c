/**
 * @file spl06.c
 * @brief SPL06-001 气压计后端驱动实现
 * @details 仅通过 mw_i2c_* 接口访问硬件，便于后续替换其它气压计芯片。
 *          补偿公式与校准系数解析参考 ArduPilot AP_Baro_SPL06 与 SPL06 数据手册。
 */
#include "spl06.h"

#include "debug.h"
#include "mw_i2c_stm32.h"
#include "mw.h"

#include <math.h>
#include <string.h>

#define TAG "BARO"

/*
 * SPL06 寄存器布局：
 * 0x00~0x02：气压原始值（24 位有符号，高字节在前）。
 * 0x03~0x05：温度原始值（24 位有符号，高字节在前）。
 * 0x06：PRS_CFG，气压测量率与过采样。
 * 0x07：TMP_CFG，温度测量率、过采样与温度源选择。
 * 0x08：MEAS_CFG，工作模式与就绪状态位。
 * 0x09：CFG_REG，中断/FIFO/结果移位配置。
 * 0x0C：RESET，软复位。
 * 0x0D：芯片 ID（SPL06 为 0x10）。
 * 0x10~0x21：出厂校准系数。
 */
#define SPL06_REG_PSR_START        0x00U
#define SPL06_REG_TMP_START        0x03U
#define SPL06_REG_PRS_CFG          0x06U
#define SPL06_REG_TMP_CFG          0x07U
#define SPL06_REG_MEAS_CFG         0x08U
#define SPL06_REG_CFG_REG          0x09U
#define SPL06_REG_RESET            0x0CU
#define SPL06_REG_CHIP_ID          0x0DU
#define SPL06_REG_COEF_START       0x10U
#define SPL06_COEF_LEN             18U     /* SPL06：0x10~0x21 */
#define SPA06_COEF_LEN             21U     /* SPA06：0x10~0x24，多 c31/c40 */

#define SPL06_CHIP_ID_VALUE        0x10U
#define SPA06_CHIP_ID_VALUE        0x11U

/* MEAS_CFG（0x08）状态位 */
#define SPL06_MEAS_COEF_RDY        0x80U   /* 校准系数已就绪 */
#define SPL06_MEAS_SENSOR_RDY      0x40U   /* 传感器上电初始化完成 */
#define SPL06_MEAS_TMP_RDY         0x20U   /* 有新温度采样 */
#define SPL06_MEAS_PRS_RDY         0x10U   /* 有新气压采样 */
#define SPL06_MEAS_CTRL_CONT_PT    0x07U   /* 后台连续测量气压 + 温度 */

/* PRS_CFG / TMP_CFG，测量率字段 RATE[6:4]。0x05 档 = 32Hz，对应 SPL06_BACKGROUND_SAMPLE_RATE_HZ。 */
#define SPL06_RATE_32HZ            (0x05U << 4)
#define SPL06_TMP_EXT_SENSOR       0x80U         /* SPL06 建议使用外部（MEMS）温度传感器 */

/* CFG_REG（0x09）结果移位：过采样 > 8x 时必须置位 */
#define SPL06_CFG_T_SHIFT          0x08U
#define SPL06_CFG_P_SHIFT          0x04U

#define SPL06_TIMEOUT_MS           20U
#define SPL06_RESET_DELAY_MS       50U

/*
 * 数据手册给出的原始值缩放系数 kP/kT，按过采样率查表（索引与 spl06_osr_t 一致）。
 * 补偿前先把原始整数除以该系数得到归一化值。
 */
static const float spl06_scale_factor[8] = {
    524288.0f,  1572864.0f, 3670016.0f, 7864320.0f,
    253952.0f,  516096.0f,  1040384.0f, 2088960.0f,
};

static int spl06_write_reg(const spl06_priv_t *priv, uint8_t reg, uint8_t val)
{
    mw_i2c_dev_t bus = mw_i2c_get_sensor();

    if (priv == NULL || bus == NULL) {
        return -1;
    }

    /* 后端驱动只使用 Middleware I2C 接口，地址保持 7-bit，平台层负责适配 HAL。 */
    return (mw_i2c_mem_write(bus,
                             priv->cfg.addr_7bit,
                             reg,
                             1U,
                             &val,
                             1U,
                             SPL06_TIMEOUT_MS) == APP_OK) ? 0 : -1;
}

static int spl06_read_regs(const spl06_priv_t *priv, uint8_t reg,
                           uint8_t *buf, size_t len)
{
    mw_i2c_dev_t bus = mw_i2c_get_sensor();

    if (priv == NULL || bus == NULL || buf == NULL || len == 0U) {
        return -1;
    }

    /* 连续寄存器读取用于一次取完气压+温度，保证同一帧的两路样本一致。 */
    return (mw_i2c_mem_read(bus,
                            priv->cfg.addr_7bit,
                            reg,
                            1U,
                            buf,
                            len,
                            SPL06_TIMEOUT_MS) == APP_OK) ? 0 : -1;
}

/* 把 bits 位无符号量按二进制补码符号扩展成有符号整数。 */
static int32_t spl06_twos_complement(uint32_t value, uint8_t bits)
{
    if ((value & (1UL << (bits - 1U))) != 0U) {
        value -= (1UL << bits);
    }
    return (int32_t)value;
}

/* 组装 24 位有符号原始值（高字节在前），并做符号扩展。 */
static int32_t spl06_raw24(const uint8_t *p)
{
    uint32_t v = ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | (uint32_t)p[2];
    if ((v & 0x800000UL) != 0U) {
        v |= 0xFF000000UL;
    }
    return (int32_t)v;
}

/*
 * 解析校准系数。各系数位宽不同且跨字节拼接，位段划分严格对应数据手册
 * （与 AP_Baro_SPL06 一致）。SPL06 用 0x10~0x21 共 18 字节；
 * SPA06 额外解析 0x22~0x24 的 c31/c40。
 */
static void spl06_parse_coeffs(spl06_priv_t *priv, const uint8_t *b)
{
    priv->c0  = (int16_t)spl06_twos_complement(((uint32_t)b[0] << 4) | (((uint32_t)b[1] >> 4) & 0x0FU), 12U);
    priv->c1  = (int16_t)spl06_twos_complement((((uint32_t)b[1] & 0x0FU) << 8) | (uint32_t)b[2], 12U);
    priv->c00 = spl06_twos_complement(((uint32_t)b[3] << 12) | ((uint32_t)b[4] << 4) | (((uint32_t)b[5] >> 4) & 0x0FU), 20U);
    priv->c10 = spl06_twos_complement((((uint32_t)b[5] & 0x0FU) << 16) | ((uint32_t)b[6] << 8) | (uint32_t)b[7], 20U);
    priv->c01 = (int16_t)spl06_twos_complement(((uint32_t)b[8] << 8) | (uint32_t)b[9], 16U);
    priv->c11 = (int16_t)spl06_twos_complement(((uint32_t)b[10] << 8) | (uint32_t)b[11], 16U);
    priv->c20 = (int16_t)spl06_twos_complement(((uint32_t)b[12] << 8) | (uint32_t)b[13], 16U);
    priv->c21 = (int16_t)spl06_twos_complement(((uint32_t)b[14] << 8) | (uint32_t)b[15], 16U);
    priv->c30 = (int16_t)spl06_twos_complement(((uint32_t)b[16] << 8) | (uint32_t)b[17], 16U);

    if (priv->type == SPL06_TYPE_SPA06) {
        /* 0x22 c31[11:4] + 0x23 c31[3:0]；0x23 c40[11:8] + 0x24 c40[7:0]，均为 12 bit。 */
        priv->c31 = (int16_t)spl06_twos_complement(((uint32_t)b[18] << 4) | (((uint32_t)b[19] >> 4) & 0x0FU), 12U);
        priv->c40 = (int16_t)spl06_twos_complement((((uint32_t)b[19] & 0x0FU) << 8) | (uint32_t)b[20], 12U);
    }
}

/* 轮询等待 MEAS_CFG 中 SENSOR_RDY + COEF_RDY 就绪。 */
static bool spl06_wait_ready(const spl06_priv_t *priv)
{
    for (uint8_t i = 0U; i < 10U; i++) {
        uint8_t status = 0U;
        if (spl06_read_regs(priv, SPL06_REG_MEAS_CFG, &status, 1U) == 0) {
            if ((status & SPL06_MEAS_SENSOR_RDY) != 0U &&
                (status & SPL06_MEAS_COEF_RDY) != 0U) {
                return true;
            }
        }
        mw_i2c_delay_ms(10U);
    }
    return false;
}

static int spl06_init(baro_dev_t *dev)
{
    uint8_t chip_id = 0U;
    uint8_t coef[SPA06_COEF_LEN];   /* 取较大者，兼容 SPL06(18)/SPA06(21) */
    uint8_t coef_len;
    uint8_t cfg_reg = 0U;
    spl06_priv_t *priv;

    if (dev == NULL || dev->priv == NULL) {
        return -1;
    }

    priv = (spl06_priv_t *)dev->priv;

    if (mw_i2c_get_sensor() == NULL) {
        MW_LOG_E(TAG, "no I2C sensor bus");
        return -1;
    }

    /* ACK 探测：快速区分“接线/地址错误”与后续寄存器配置失败。 */
    if (mw_i2c_is_ready(mw_i2c_get_sensor(), priv->cfg.addr_7bit, 3U, SPL06_TIMEOUT_MS) != APP_OK) {
        MW_LOG_E(TAG, "not ready addr=0x%02X", priv->cfg.addr_7bit);
        return -1;
    }

    /* 软复位后等待芯片重新上电、装载校准系数。 */
    (void)spl06_write_reg(priv, SPL06_REG_RESET, 0x09U);
    mw_i2c_delay_ms(SPL06_RESET_DELAY_MS);

    if (spl06_read_regs(priv, SPL06_REG_CHIP_ID, &chip_id, 1U) != 0) {
        MW_LOG_E(TAG, "read id failed");
        return -1;
    }
    /* 同一驱动兼容 SPL06(0x10) 与 SPA06(0x11)，按 ID 选择系数长度与补偿公式。 */
    if (chip_id == SPL06_CHIP_ID_VALUE) {
        priv->type = SPL06_TYPE_SPL06;
        coef_len = SPL06_COEF_LEN;
        dev->name = "SPL06";
    } else if (chip_id == SPA06_CHIP_ID_VALUE) {
        priv->type = SPL06_TYPE_SPA06;
        coef_len = SPA06_COEF_LEN;
        dev->name = "SPA06";
    } else {
        MW_LOG_E(TAG, "bad chip_id=0x%02X (expect 0x10/0x11)", chip_id);
        return -1;
    }

    if (!spl06_wait_ready(priv)) {
        MW_LOG_E(TAG, "sensor/coeffs not ready");
        return -1;
    }

    if (spl06_read_regs(priv, SPL06_REG_COEF_START, coef, coef_len) != 0) {
        MW_LOG_E(TAG, "read coeffs failed");
        return -1;
    }
    spl06_parse_coeffs(priv, coef);

    /* 缩放系数随过采样率变化，提前缓存以免每次读都查表。 */
    priv->kp = spl06_scale_factor[(uint8_t)priv->cfg.pres_osr & 0x07U];
    priv->kt = spl06_scale_factor[(uint8_t)priv->cfg.temp_osr & 0x07U];

    /* 配置测量率 32Hz + 过采样；温度使用芯片内建的外部 MEMS 温度源。 */
    if (spl06_write_reg(priv, SPL06_REG_PRS_CFG,
                        SPL06_RATE_32HZ | ((uint8_t)priv->cfg.pres_osr & 0x0FU)) != 0) {
        return -1;
    }
    if (spl06_write_reg(priv, SPL06_REG_TMP_CFG,
                        SPL06_TMP_EXT_SENSOR | SPL06_RATE_32HZ | ((uint8_t)priv->cfg.temp_osr & 0x0FU)) != 0) {
        return -1;
    }

    /* 过采样 > 8x（枚举 > SPL06_OSR_8X）时必须置位结果移位标志。 */
    if (priv->cfg.temp_osr > SPL06_OSR_8X) {
        cfg_reg |= SPL06_CFG_T_SHIFT;
    }
    if (priv->cfg.pres_osr > SPL06_OSR_8X) {
        cfg_reg |= SPL06_CFG_P_SHIFT;
    }
    if (spl06_write_reg(priv, SPL06_REG_CFG_REG, cfg_reg) != 0) {
        return -1;
    }

    /* 进入后台连续测量模式：芯片按 ODR 持续产生气压/温度样本，APP 轮询读最近帧。 */
    if (spl06_write_reg(priv, SPL06_REG_MEAS_CFG, SPL06_MEAS_CTRL_CONT_PT) != 0) {
        return -1;
    }

    priv->initialized = true;
    MW_LOG_I(TAG, "init OK: %s addr=0x%02X pres_osr=%u temp_osr=%u",
             dev->name,
             priv->cfg.addr_7bit,
             (unsigned)priv->cfg.pres_osr,
             (unsigned)priv->cfg.temp_osr);
    return 0;
}

static int spl06_read(baro_dev_t *dev, baro_data_t *data)
{
    uint8_t status = 0U;
    uint8_t raw[6];
    spl06_priv_t *priv;
    float traw_sc;
    float praw_sc;

    if (dev == NULL || dev->priv == NULL || data == NULL) {
        return BARO_READ_ERR;
    }

    priv = (spl06_priv_t *)dev->priv;
    if (!priv->initialized) {
        priv->read_err++;
        return BARO_READ_ERR;
    }

    if (spl06_read_regs(priv, SPL06_REG_MEAS_CFG, &status, 1U) != 0) {
        priv->read_err++;
        return BARO_READ_ERR;
    }

    /*
     * 后台连续模式下 PRS_RDY 未置位说明本轮还没有新气压样本，属高频轮询时的正常情况，
     * 返回 NODATA 交给 APP 处理，不污染错误计数。
     */
    if ((status & SPL06_MEAS_PRS_RDY) == 0U) {
        priv->read_nodata++;
        return BARO_READ_NODATA;
    }

    /* 一次读完气压(0x00~0x02) + 温度(0x03~0x05) 共 6 字节。 */
    if (spl06_read_regs(priv, SPL06_REG_PSR_START, raw, sizeof(raw)) != 0) {
        priv->read_err++;
        return BARO_READ_ERR;
    }

    memset(data, 0, sizeof(*data));
    data->raw_pressure = spl06_raw24(&raw[0]);
    data->raw_temp = spl06_raw24(&raw[3]);

    /*
     * 补偿公式（数据手册）：
     *   Traw_sc = Traw / kT，  Praw_sc = Praw / kP
     *   T = c0*0.5 + Traw_sc*c1
     *   SPL06：
     *     P = c00 + P*(c10 + P*(c20 + P*c30)) + T*(c01 + P*(c11 + P*c21))
     *   SPA06（多 c40/c31 一阶项）：
     *     P = c00 + P*(c10 + P*(c20 + P*(c30 + P*c40)))
     *           + T*(c01 + P*(c11 + P*(c21 + P*c31)))
     */
    traw_sc = (float)data->raw_temp / priv->kt;
    praw_sc = (float)data->raw_pressure / priv->kp;

    data->temperature_c = (float)priv->c0 * 0.5f + traw_sc * (float)priv->c1;

    if (priv->type == SPL06_TYPE_SPA06) {
        data->pressure_pa =
            (float)priv->c00
            + praw_sc * ((float)priv->c10 + praw_sc * ((float)priv->c20 + praw_sc * ((float)priv->c30 + praw_sc * (float)priv->c40)))
            + traw_sc * ((float)priv->c01 + praw_sc * ((float)priv->c11 + praw_sc * ((float)priv->c21 + praw_sc * (float)priv->c31)));
    } else {
        data->pressure_pa =
            (float)priv->c00
            + praw_sc * ((float)priv->c10 + praw_sc * ((float)priv->c20 + praw_sc * (float)priv->c30))
            + traw_sc * ((float)priv->c01 + praw_sc * ((float)priv->c11 + praw_sc * (float)priv->c21));
    }

    /*
     * 由气压反推海拔（国际标准大气模型，海平面 101325Pa）。
     * 未做地面基准校准，用于验证与相对高度变化观察。
     */
    if (data->pressure_pa > 0.0f) {
        data->altitude_m = 44330.0f * (1.0f - powf(data->pressure_pa / 101325.0f, 0.1902949f));
    }

    data->status = status;
    data->timestamp_ms = (uint32_t)mw_time_get_ms();

    priv->read_ok++;
    return BARO_READ_OK;
}

static int spl06_self_test(baro_dev_t *dev)
{
    spl06_priv_t *priv;
    uint8_t status = 0U;

    if (dev == NULL || dev->priv == NULL) {
        return -1;
    }
    priv = (spl06_priv_t *)dev->priv;

    return (spl06_read_regs(priv, SPL06_REG_MEAS_CFG, &status, 1U) == 0) ? 0 : -1;
}

int spl06_create(baro_dev_t *dev, spl06_priv_t *priv, const spl06_config_t *cfg)
{
    spl06_config_t default_cfg = {
        .addr_7bit = SPL06_DEFAULT_ADDR_7BIT,
        .pres_osr = SPL06_OSR_8X,
        .temp_osr = SPL06_OSR_8X,
    };

    if (dev == NULL || priv == NULL) {
        return -1;
    }

    memset(dev, 0, sizeof(*dev));
    memset(priv, 0, sizeof(*priv));

    priv->cfg = (cfg != NULL) ? *cfg : default_cfg;
    if (priv->cfg.addr_7bit == 0U) {
        priv->cfg.addr_7bit = SPL06_DEFAULT_ADDR_7BIT;
    }

    dev->name = "SPL06";
    dev->init = spl06_init;
    dev->read = spl06_read;
    dev->self_test = spl06_self_test;
    dev->priv = priv;

    /*
     * create 只完成对象绑定，不访问硬件；平台层先按 board 宏选择后端，
     * 再统一调用 baro_init() 做硬件初始化。
     */
    return 0;
}

const char *spl06_get_type_name(const baro_dev_t *dev)
{
    if (dev == NULL || dev->name == NULL) {
        return "SPL06";
    }
    return dev->name;
}

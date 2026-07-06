/**
 * @file qmc5883.c
 * @brief QMC5883 三轴磁力计后端驱动实现
 * @details 仅通过 mw_i2c_* 接口访问硬件，便于后续替换其它磁力计芯片。
 */
#include "qmc5883.h"

#include "debug.h"
#include "mw_i2c_stm32.h"
#include "mw.h"

#include <string.h>

#define TAG "QMC"

/*
 * QMC5883 常用寄存器布局：
 * 0x00~0x05：X/Y/Z 三轴原始数据，低字节在前。
 * 0x06：状态寄存器，DRDY 表示有新数据，OVL 表示磁场溢出。
 * 0x07~0x08：温度原始值，不同模块精度和零点可能存在差异。
 * 0x09：CONTROL1，配置 OSR/RANGE/ODR/MODE。
 * 0x0A：CONTROL2，包含软复位位。
 * 0x0B：Set/Reset 周期寄存器，连续测量前需要配置。
 */
#define QMC5883_REG_DATA_X_LSB     0x00U
#define QMC5883_REG_STATUS         0x06U
#define QMC5883_REG_TEMP_LSB       0x07U
#define QMC5883_REG_CONTROL1       0x09U
#define QMC5883_REG_CONTROL2       0x0AU
#define QMC5883_REG_SET_RESET      0x0BU
#define QMC5883_REG_CHIP_ID        0x0DU

#define QMC5883_STATUS_DRDY        0x01U
#define QMC5883_STATUS_OVL         0x02U

#define QMC5883_MODE_CONTINUOUS    0x01U
#define QMC5883_SOFT_RESET         0x80U
#define QMC5883_SET_RESET_VALUE    0x01U
#define QMC5883_TIMEOUT_MS         20U
#define QMC5883_RESET_DELAY_MS     10U
#define QMC5883_STARTUP_DELAY_MS   10U

static int qmc5883_write_reg(const qmc5883_priv_t *priv, uint8_t reg, uint8_t val)
{
    mw_i2c_dev_t bus = mw_i2c_get_sensor();

    if (priv == NULL || bus == NULL) {
        return -1;
    }

    /*
     * 后端驱动只使用 Middleware I2C 接口，不直接包含 HAL/BSP 细节。
     * 地址在 device 层保持 7-bit，平台层会转换成 STM32 HAL 需要的格式。
     */
    return (mw_i2c_mem_write(bus,
                             priv->cfg.addr_7bit,
                             reg,
                             1U,
                             &val,
                             1U,
                             QMC5883_TIMEOUT_MS) == APP_OK) ? 0 : -1;
}

static int qmc5883_read_regs(const qmc5883_priv_t *priv, uint8_t reg,
                             uint8_t *buf, size_t len)
{
    mw_i2c_dev_t bus = mw_i2c_get_sensor();

    if (priv == NULL || bus == NULL || buf == NULL || len == 0U) {
        return -1;
    }

    /* 连续寄存器读取用于一次性取三轴数据，避免三轴样本跨周期不一致。 */
    return (mw_i2c_mem_read(bus,
                            priv->cfg.addr_7bit,
                            reg,
                            1U,
                            buf,
                            len,
                            QMC5883_TIMEOUT_MS) == APP_OK) ? 0 : -1;
}

static uint8_t qmc5883_build_control1(const qmc5883_config_t *cfg)
{
    uint8_t odr = (uint8_t)cfg->odr & 0x03U;
    uint8_t range = (uint8_t)cfg->range & 0x01U;
    uint8_t osr = (uint8_t)cfg->osr & 0x03U;

    /* CONTROL1: OSR[7:6] | RNG[5:4] | ODR[3:2] | MODE[1:0] */
    return (uint8_t)((osr << 6) | (range << 4) | (odr << 2) | QMC5883_MODE_CONTINUOUS);
}

static float qmc5883_scale_for_range(qmc5883_range_t range)
{
    /* QMC5883 常见灵敏度：2G=12000 LSB/Gauss，8G=3000 LSB/Gauss；1 Gauss = 100 uT。 */
    return (range == QMC5883_RANGE_8G) ? (100.0f / 3000.0f) : (100.0f / 12000.0f);
}

static int qmc5883_init(mag_dev_t *dev)
{
    uint8_t chip_id = 0U;
    qmc5883_priv_t *priv;
    mw_i2c_dev_t bus;

    if (dev == NULL || dev->priv == NULL) {
        return -1;
    }

    priv = (qmc5883_priv_t *)dev->priv;
    bus = mw_i2c_get_sensor();
    if (bus == NULL) {
        MW_LOG_E(TAG, "no I2C sensor bus");
        return -1;
    }

    /*
     * 先做 ACK 探测，能快速区分“板级 I2C 未初始化/接线错误/地址错误”和
     * 后续寄存器配置失败。这里不读取数据，避免设备还未完成启动。
     */
    if (mw_i2c_is_ready(bus, priv->cfg.addr_7bit, 3U, QMC5883_TIMEOUT_MS) != APP_OK) {
        MW_LOG_E(TAG, "not ready addr=0x%02X", priv->cfg.addr_7bit);
        return -1;
    }

    /* 软复位后重新配置 Set/Reset 周期和连续测量模式。 */
    (void)qmc5883_write_reg(priv, QMC5883_REG_CONTROL2, QMC5883_SOFT_RESET);
    mw_i2c_delay_ms(QMC5883_RESET_DELAY_MS);

    if (qmc5883_write_reg(priv, QMC5883_REG_SET_RESET, QMC5883_SET_RESET_VALUE) != 0) {
        return -1;
    }

    /*
     * 默认配置为连续测量模式。APP 侧按 1Hz 打印并不代表芯片只 1Hz 采样，
     * 芯片仍按 ODR 产生新样本，轮询时读到的是最近一帧有效数据。
     */
    if (qmc5883_write_reg(priv, QMC5883_REG_CONTROL1, qmc5883_build_control1(&priv->cfg)) != 0) {
        return -1;
    }

    /* QMC5883 的 ID 寄存器在不同模块上可能为 0xFF/0x00/0x01，不作为硬失败条件，仅打印诊断。 */
    if (qmc5883_read_regs(priv, QMC5883_REG_CHIP_ID, &chip_id, 1U) == 0) {
        MW_LOG_I(TAG, "chip_id=0x%02X addr=0x%02X", chip_id, priv->cfg.addr_7bit);
    }

    mw_i2c_delay_ms(QMC5883_STARTUP_DELAY_MS);
    priv->scale_ut_per_lsb = qmc5883_scale_for_range(priv->cfg.range);
    priv->initialized = true;
    return 0;
}

static int qmc5883_read(mag_dev_t *dev, mag_data_t *data)
{
    uint8_t status = 0U;
    uint8_t raw[9];
    qmc5883_priv_t *priv;

    if (dev == NULL || dev->priv == NULL || data == NULL) {
        return MAG_READ_ERR;
    }

    priv = (qmc5883_priv_t *)dev->priv;
    if (!priv->initialized) {
        priv->read_err++;
        return MAG_READ_ERR;
    }

    if (qmc5883_read_regs(priv, QMC5883_REG_STATUS, &status, 1U) != 0) {
        priv->read_err++;
        return MAG_READ_ERR;
    }

    /*
     * DRDY 未置位说明本轮还没有新数据，这在高频轮询时是正常情况。
     * 返回 NODATA 后由 APP 决定是否忽略或统计，不会污染错误计数。
     */
    if ((status & QMC5883_STATUS_DRDY) == 0U) {
        priv->read_nodata++;
        return MAG_READ_NODATA;
    }
    if ((status & QMC5883_STATUS_OVL) != 0U) {
        /* 磁场溢出时本帧数据不可信，保留为真实错误便于 APP 诊断。 */
        priv->read_err++;
        return MAG_READ_ERR;
    }

    if (qmc5883_read_regs(priv, QMC5883_REG_DATA_X_LSB, raw, sizeof(raw)) != 0) {
        priv->read_err++;
        return MAG_READ_ERR;
    }

    /*
     * QMC5883 原始数据为小端有符号 16 位：
     * X_L/X_H, Y_L/Y_H, Z_L/Z_H, STATUS, TEMP_L, TEMP_H。
     * 这里同时填充 raw 与 uT，便于调试原始寄存器和上层直接使用物理量。
     */
    memset(data, 0, sizeof(*data));
    data->raw_x = (int16_t)((uint16_t)raw[0] | ((uint16_t)raw[1] << 8));
    data->raw_y = (int16_t)((uint16_t)raw[2] | ((uint16_t)raw[3] << 8));
    data->raw_z = (int16_t)((uint16_t)raw[4] | ((uint16_t)raw[5] << 8));
    data->x_ut = (float)data->raw_x * priv->scale_ut_per_lsb;
    data->y_ut = (float)data->raw_y * priv->scale_ut_per_lsb;
    data->z_ut = (float)data->raw_z * priv->scale_ut_per_lsb;
    data->status = status;
    data->temp_raw = (int16_t)((uint16_t)raw[7] | ((uint16_t)raw[8] << 8));
    data->temp_c = (float)data->temp_raw / 100.0f;
    data->temp_valid = true;
    data->timestamp_ms = (uint32_t)mw_time_get_ms();

    priv->read_ok++;
    return MAG_READ_OK;
}

static int qmc5883_self_test(mag_dev_t *dev)
{
    qmc5883_priv_t *priv;
    uint8_t status = 0U;

    if (dev == NULL || dev->priv == NULL) {
        return -1;
    }
    priv = (qmc5883_priv_t *)dev->priv;

    return (qmc5883_read_regs(priv, QMC5883_REG_STATUS, &status, 1U) == 0) ? 0 : -1;
}

int qmc5883_create(mag_dev_t *dev, qmc5883_priv_t *priv, const qmc5883_config_t *cfg)
{
    qmc5883_config_t default_cfg = {
        .addr_7bit = QMC5883_DEFAULT_ADDR_7BIT,
        .odr = QMC5883_ODR_100HZ,
        .range = QMC5883_RANGE_2G,
        .osr = QMC5883_OSR_512,
    };

    if (dev == NULL || priv == NULL) {
        return -1;
    }

    memset(dev, 0, sizeof(*dev));
    memset(priv, 0, sizeof(*priv));

    priv->cfg = (cfg != NULL) ? *cfg : default_cfg;
    if (priv->cfg.addr_7bit == 0U) {
        priv->cfg.addr_7bit = QMC5883_DEFAULT_ADDR_7BIT;
    }
    priv->scale_ut_per_lsb = qmc5883_scale_for_range(priv->cfg.range);

    dev->name = "QMC5883";
    dev->init = qmc5883_init;
    dev->read = qmc5883_read;
    dev->self_test = qmc5883_self_test;
    dev->priv = priv;

    /*
     * create 只完成对象绑定，不访问硬件。
     * 这样平台层可以先根据 board 宏选择后端，再统一调用 mag_init() 做硬件初始化。
     */
    return 0;
}

const char *qmc5883_get_type_name(const mag_dev_t *dev)
{
    if (dev == NULL || dev->name == NULL) {
        return "QMC5883";
    }
    return dev->name;
}

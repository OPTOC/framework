/**
 * @file icm42688.c
 * @brief ICM-42688-P / ICM-42688-V SPI 驱动实现
 * @details 严格 Middleware/device 层：仅通过 mw_spi_* 接口访问硬件。
 *          流程参考 ardupilot AP_InertialSensor_Invensensev3.cpp：
 *            1) 软复位 → 等待 1ms
 *            2) WHOAMI 检测 (0x47 / 0xDB)
 *            3) PWR_MGMT0 = 0x00 (关闭)
 *            4) GYRO_CONFIG0 / ACCEL_CONFIG0 写 (FS_SEL<<5 | ODR)
 *            5) INTF_CONFIG1 |= 0x40 (AFSR 修复)
 *            6) PWR_MGMT0 = 0x0F (LNM)
 *            7) 等待 1ms
 *            8) 14 字节 burst 读取 (0x1D: TEMP+ACCEL+GYRO)
 *          高级 AAF / FIFO 暂不启用（保持代码简洁）。
 */
#include "icm42688.h"
#include "icm42688_regs.h"
#include "mw_spi_stm32.h"
#include "mw_time_stm32.h"
#include <string.h>

/* ============================================================
 * 默认配置
 * ============================================================ */

#define ICM42688_DEFAULT_GYRO_FS    ICM_GYRO_FS_2000DPS
#define ICM42688_DEFAULT_ACCEL_FS   ICM_ACCEL_FS_16G
#define ICM42688_DEFAULT_ODR        ICM_ODR_1KHZ

#define ICM42688_SOFT_RESET_MS      1
#define ICM42688_WAKEUP_MS          1
#define ICM42688_WHOAMI_RETRY       5

/* 14 字节 burst 读: TEMP(2) + ACCEL(6) + GYRO(6) */
#define ICM42688_BURST_LEN          14

/* ============================================================
 * 量程 / ODR 编码表
 * ============================================================ */

static const uint16_t gyro_fs_table[8]  = { 2000, 1000, 500, 250, 125, 62, 31, 15 };
static const uint16_t accel_fs_table[4] = { 16, 8, 4, 2 };
static const uint16_t odr_table[9]      = { 8000, 4000, 2000, 1000, 200, 100, 50, 25, 12 };

/* ODR 编码（与 icm_odr_t 索引对应） */
static const uint8_t odr_enc[9] = {
    GYRO_ODR_8KHZ, GYRO_ODR_4KHZ, GYRO_ODR_2KHZ, GYRO_ODR_1KHZ,
    GYRO_ODR_200HZ, GYRO_ODR_100HZ, GYRO_ODR_50HZ, GYRO_ODR_25HZ, GYRO_ODR_12_5HZ
};

/* ============================================================
 * 底层 SPI 寄存器读写
 * ============================================================ */

static int icm_write_reg(imu_dev_t *dev, uint8_t reg, uint8_t val)
{
    (void)dev;
    mw_spi_dev_t bus = mw_spi_get_sensor();
    if (bus == NULL) return -1;
    uint8_t tx[2] = { (uint8_t)(reg & 0x7F), val };
    return (mw_spi_transmit_receive(bus, tx, NULL, 2) == APP_OK) ? 0 : -1;
}

static int icm_read_reg(imu_dev_t *dev, uint8_t reg, uint8_t *val)
{
    (void)dev;
    mw_spi_dev_t bus = mw_spi_get_sensor();
    if (bus == NULL || val == NULL) return -1;
    uint8_t tx[2] = { (uint8_t)(reg | ICM_SPI_READ_FLAG), 0x00 };
    uint8_t rx[2] = { 0, 0 };
    if (mw_spi_transmit_receive(bus, tx, rx, 2) != APP_OK) return -1;
    *val = rx[1];
    return 0;
}

static int icm_read_regs(imu_dev_t *dev, uint8_t reg, uint8_t *buf, size_t len)
{
    (void)dev;
    mw_spi_dev_t bus = mw_spi_get_sensor();
    if (bus == NULL || buf == NULL || len == 0) return -1;
    if (len + 1 > 32) return -1;  /* 栈缓冲上限 */
    uint8_t tx[32] = { 0 };
    uint8_t rx[32] = { 0 };
    tx[0] = reg | ICM_SPI_READ_FLAG;
    if (mw_spi_transmit_receive(bus, tx, rx, len + 1) != APP_OK) return -1;
    memcpy(buf, &rx[1], len);
    return 0;
}

/* ============================================================
 * 设备识别
 * ============================================================ */

static int icm_identify(icm42688_priv_t *priv)
{
    uint8_t whoami = 0;
    if (icm_read_reg(NULL, ICMREG_WHOAMI, &whoami) != 0) {
        return -1;
    }
    switch (whoami) {
        case ICM_WHOAMI_ICM42688_P:
            priv->type = ICM_TYPE_ICM42688_P;
            priv->type_name = "ICM-42688-P";
            break;
        case ICM_WHOAMI_ICM42688_V:
            priv->type = ICM_TYPE_ICM42688_V;
            priv->type_name = "ICM-42688-V";
            break;
        default:
            priv->type = ICM_TYPE_UNKNOWN;
            priv->type_name = "UNKNOWN";
            return -1;
    }
    return 0;
}

/* ============================================================
 * 复位 / 唤醒
 * ============================================================ */

static int icm_soft_reset(imu_dev_t *dev)
{
    if (icm_write_reg(dev, ICMREG_DEVICE_CONFIG, BIT_DEVICE_CONFIG_SOFT_RESET) != 0) {
        return -1;
    }
    mw_spi_delay_ms(ICM42688_SOFT_RESET_MS);
    return 0;
}

/* ============================================================
 * AFSR 修复（修复 "stuck gyro" 问题）
 * ============================================================ */

static int icm_apply_afsr_fix(imu_dev_t *dev)
{
    uint8_t val = 0;
    if (icm_read_reg(dev, ICMREG_INTF_CONFIG1, &val) != 0) return -1;
    val |= BIT_INTF_CONFIG1_AFSR_DIS;
    return icm_write_reg(dev, ICMREG_INTF_CONFIG1, val);
}

/* ============================================================
 * 量程 / ODR 配置
 * ============================================================ */

static int icm_config_gyro(imu_dev_t *dev, icm_gyro_fs_t fs, uint8_t odr_code)
{
    uint8_t val = (uint8_t)((fs << GYRO_FS_SEL_POS) & GYRO_FS_SEL_MASK) |
                  (odr_code & GYRO_ODR_MASK);
    return icm_write_reg(dev, ICMREG_GYRO_CONFIG0, val);
}

static int icm_config_accel(imu_dev_t *dev, icm_accel_fs_t fs, uint8_t odr_code)
{
    uint8_t val = (uint8_t)((fs << ACCEL_FS_SEL_POS) & ACCEL_FS_SEL_MASK) |
                  (odr_code & ACCEL_ODR_MASK);
    return icm_write_reg(dev, ICMREG_ACCEL_CONFIG0, val);
}

/* ============================================================
 * 公共 ops
 * ============================================================ */

static int icm_op_init(imu_dev_t *dev)
{
    if (dev == NULL) return -1;
    icm42688_priv_t *priv = (icm42688_priv_t *)dev->priv;
    if (priv == NULL) return -1;

    /* 1. WHOAMI 检测（重试），每次失败 print 实际读到的值用于诊断 */
    int rc = -1;
    for (int i = 0; i < ICM42688_WHOAMI_RETRY; i++) {
        uint8_t who = 0;
        if (icm_read_reg(dev, ICMREG_WHOAMI, &who) == 0) {
            mw_printf("[ICM] WHOAMI=0x%02X (try %d)\r\n", who, i);
            if (who == ICM_WHOAMI_ICM42688_P) {
                priv->type = ICM_TYPE_ICM42688_P;
                priv->type_name = "ICM-42688-P";
                rc = 0;
                break;
            }
            if (who == ICM_WHOAMI_ICM42688_V) {
                priv->type = ICM_TYPE_ICM42688_V;
                priv->type_name = "ICM-42688-V";
                rc = 0;
                break;
            }
            /* 读到 0x00/0xFF 多半是 SPI 没通信上 */
            if (who == 0x00 || who == 0xFF) {
                mw_printf("[ICM] SPI comm fail (got 0x%02X)\r\n", who);
            }
        } else {
            mw_printf("[ICM] read_reg err (try %d)\r\n", i);
        }
        mw_spi_delay_ms(20);
    }
    if (rc != 0) {
        mw_printf("[ICM] WHOAMI all fail\r\n");
        return -1;
    }

    /* 2. 软复位（写 1，10ms 等待，比 spec 多给点时间） */
    if (icm_write_reg(dev, ICMREG_DEVICE_CONFIG, BIT_DEVICE_CONFIG_SOFT_RESET) != 0) return -1;
    mw_spi_delay_ms(10);
    /* 复位后 WHOAMI 应该回 0x47/0xDB，再读一次确认 */
    uint8_t who_after = 0;
    icm_read_reg(dev, ICMREG_WHOAMI, &who_after);
    mw_printf("[ICM] after reset WHOAMI=0x%02X\r\n", who_after);

    /* 3. 关闭所有（GYRO_MODE=off, ACCEL_MODE=off），等待稳定 */
    if (icm_write_reg(dev, ICMREG_PWR_MGMT0, PWR_MGMT0_ALL_OFF) != 0) return -1;
    mw_spi_delay_ms(2);

    /* 4. 配置量程 + ODR */
    uint8_t odr_code = odr_enc[priv->cfg.odr & 0x07];
    if (icm_config_gyro(dev, priv->cfg.gyro_fs, odr_code) != 0)   return -1;
    if (icm_config_accel(dev, priv->cfg.accel_fs, odr_code) != 0) return -1;
    mw_printf("[ICM] cfg GYRO=0x%02X ACCEL=0x%02X\r\n",
              (uint8_t)((priv->cfg.gyro_fs << 5) | odr_code),
              (uint8_t)((priv->cfg.accel_fs << 5) | odr_code));

    /* 5. AFSR 修复（必须） */
    if (icm_apply_afsr_fix(dev) != 0) return -1;

    /* 6. 启用 LNM 模式（GYRO+ACCEL=11b） */
    if (icm_write_reg(dev, ICMREG_PWR_MGMT0, PWR_MGMT0_ALL_LNM) != 0) return -1;
    mw_spi_delay_ms(2);
    /* 验证 PWR_MGMT0 */
    uint8_t pwr = 0;
    icm_read_reg(dev, ICMREG_PWR_MGMT0, &pwr);
    mw_printf("[ICM] PWR_MGMT0=0x%02X (expect 0x0F)\r\n", pwr);

    /* 7. 关闭 FIFO / 中断（最小化） */
    if (icm_write_reg(dev, ICMREG_FIFO_CONFIG, 0x00) != 0)   return -1;
    if (icm_write_reg(dev, ICMREG_INT_SOURCE0, 0x00) != 0)   return -1;
    if (icm_write_reg(dev, ICMREG_INT_SOURCE1, 0x00) != 0)   return -1;

    /* 缓存量程/ODR（用于物理量换算） */
    priv->gyro_fs_dps = gyro_fs_table[priv->cfg.gyro_fs & 0x07];
    priv->accel_fs_g  = accel_fs_table[priv->cfg.accel_fs & 0x03];
    priv->odr_hz      = odr_table[priv->cfg.odr & 0x07];
    priv->initialized = true;
    mw_printf("[ICM] init OK: G=%ddps A=%dg ODR=%dHz\r\n",
              priv->gyro_fs_dps, priv->accel_fs_g, priv->odr_hz);
    return 0;
}

static int icm_op_read(imu_dev_t *dev, imu_data_t *data)
{
    if (dev == NULL || data == NULL) return -1;
    icm42688_priv_t *priv = (icm42688_priv_t *)dev->priv;
    if (priv == NULL || !priv->initialized) return -1;

    /* 14 字节 burst: TEMP(2) + ACCEL(6) + GYRO(6) 起始 0x1D */
    uint8_t buf[ICM42688_BURST_LEN];
    if (icm_read_regs(dev, ICMREG_TEMP_DATA0, buf, ICM42688_BURST_LEN) != 0) {
        return -1;
    }

    /* ICM-42688-P 数据寄存器：
     * - 温度是 16-bit 有符号，存放在 TEMP_DATA0 (0x1D) 寄存器的 bit[7:0]，
     *   公式 T(°C) = (int8_t)raw / 132.48 + 25
     * - 加速度/陀螺仪是 16-bit 有符号 (20-bit ADC 高 16 位),
     *   小端序 (默认 INTF_CONFIG0[4]=1)
     */
    data->temp    = (int16_t)((uint16_t)buf[1]   | buf[0] << 8);   /* TEMP*/
    data->accel_x = (int16_t)((uint16_t)buf[3]   | buf[2] << 8);   /* AX */
    data->accel_y = (int16_t)((uint16_t)buf[5]   | buf[4] << 8);   /* AY */
    data->accel_z = (int16_t)((uint16_t)buf[7]   | buf[6] << 8);   /* AZ */
    data->gyro_x  = (int16_t)((uint16_t)buf[9]   | buf[8] << 8);   /* GX */
    data->gyro_y  = (int16_t)((uint16_t)buf[11]  | buf[10] << 8);  /* GY */
    data->gyro_z  = (int16_t)((uint16_t)buf[13]  | buf[12] << 8);  /* GZ */
    data->timestamp_ms = mw_time_get_ms();

    /* 诊断：每 20 帧打印一次 14 字节原始 hex（用于排查字节序/位数） */
    static uint32_t dbg_cnt = 0;
    if ((dbg_cnt++ % 20) == 0) {
        mw_printf("[ICM] raw: T=%02X%02X AX=%02X%02X AY=%02X%02X AZ=%02X%02X "
                  "GX=%02X%02X GY=%02X%02X GZ=%02X%02X\r\n",
                  buf[1], buf[0], buf[3], buf[2], buf[5], buf[4], buf[7], buf[6],
                  buf[9], buf[8], buf[11], buf[10], buf[13], buf[12]);
    }
    return 0;
}

static int icm_op_self_test(imu_dev_t *dev)
{
    (void)dev;
    return 0;
}

static int icm_op_get_gyro_fs(imu_dev_t *dev, uint16_t *fs)
{
    if (dev == NULL || fs == NULL) return -1;
    icm42688_priv_t *priv = (icm42688_priv_t *)dev->priv;
    if (priv == NULL) return -1;
    *fs = priv->gyro_fs_dps;
    return 0;
}

static int icm_op_get_accel_fs(imu_dev_t *dev, uint16_t *fs)
{
    if (dev == NULL || fs == NULL) return -1;
    icm42688_priv_t *priv = (icm42688_priv_t *)dev->priv;
    if (priv == NULL) return -1;
    *fs = priv->accel_fs_g;
    return 0;
}

/* ============================================================
 * 公共 API
 * ============================================================ */

int icm42688_create(imu_dev_t *dev, icm42688_priv_t *priv, const icm42688_config_t *cfg)
{
    if (dev == NULL || priv == NULL) return -1;
    memset(dev, 0, sizeof(*dev));
    memset(priv, 0, sizeof(*priv));

    if (cfg != NULL) {
        priv->cfg = *cfg;
    } else {
        priv->cfg.gyro_fs  = ICM42688_DEFAULT_GYRO_FS;
        priv->cfg.accel_fs = ICM42688_DEFAULT_ACCEL_FS;
        priv->cfg.odr      = ICM42688_DEFAULT_ODR;
    }

    dev->name             = "icm42688";
    dev->init             = icm_op_init;
    dev->read             = icm_op_read;
    dev->self_test        = icm_op_self_test;
    dev->get_gyro_fs_dps  = icm_op_get_gyro_fs;
    dev->get_accel_fs_g   = icm_op_get_accel_fs;
    dev->priv             = priv;
    return 0;
}

const char *icm42688_get_type_name(const imu_dev_t *dev)
{
    if (dev == NULL) return NULL;
    const icm42688_priv_t *priv = (const icm42688_priv_t *)dev->priv;
    if (priv == NULL) return NULL;
    return priv->type_name;
}

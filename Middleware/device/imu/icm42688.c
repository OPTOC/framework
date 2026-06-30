/**
 * @file icm42688.c
 * @brief ICM-42688-P / ICM-42688-V SPI 驱动实现（FIFO 模式）
 * @details 严格 Middleware/device 层：仅通过 mw_spi_* 接口访问硬件。
 *          FIFO 模式参考 ardupilot AP_InertialSensor_Invensensev3.cpp：
 *            1) 软复位 → 等待 1ms
 *            2) WHOAMI 检测 (0x47 / 0xDB)
 *            3) PWR_MGMT0 = 0x00 (关闭)
 *            4) GYRO_CONFIG0 / ACCEL_CONFIG0 写 (FS_SEL<<5 | ODR)
 *            5) Bank1/2 配置 AAF（抗混叠滤波器，gyro 1/4 ODR / accel ~213Hz）
 *            6) INTF_CONFIG1 |= 0x40 (AFSR 修复)
 *            7) INTF_CONFIG0 = 0xC0 (FIFO count-in-records + Little Endian)
 *            8) FIFO_CONFIG1 = 0x07 (accel+gyro+temp enable)
 *            9) FIFO_CONFIG  = 0x80 (stop-on-full)
 *           10) PWR_MGMT0 = 0x0F (LNM)
 *           11) 等待 1ms
 *           12) read() 读 FIFO_COUNTH:L → burst 读 (count*16) 字节 → 解析 16B 包
 *
 *          每个 16 字节 FIFO 包：1B header + 6B accel + 6B gyro + 1B temp + 2B tmst
 *          header 期望 0x68 (MSG|ACCEL|GYRO|TMST_FIELD_EN)
 */
#include "icm42688.h"
#include "icm42688_regs.h"
#include "mw_spi_stm32.h"
#include "mw_time_stm32.h"
#include "debug.h"
#include <string.h>
#include <stdio.h>

#define TAG "ICM"
/* ============================================================
 * 默认配置
 * ============================================================ */

#define ICM42688_DEFAULT_GYRO_FS    ICM_GYRO_FS_2000DPS
#define ICM42688_DEFAULT_ACCEL_FS   ICM_ACCEL_FS_16G
#define ICM42688_DEFAULT_ODR        ICM_ODR_1KHZ

#define ICM42688_SOFT_RESET_MS      1
#define ICM42688_WAKEUP_MS          1
#define ICM42688_WHOAMI_RETRY       5

/* 14 字节 burst 读: TEMP(2) + ACCEL(6) + GYRO(6) (兼容旧 direct 模式, 当前未使用) */
#define ICM42688_BURST_LEN          14

/* FIFO 一次最多处理的样本数（与 AP_INV3_FIFO_BUFFER_LEN=8 一致） */
#define ICM42688_FIFO_CHUNK         8
/* 一次 SPI full-duplex 的总长度 = 1 cmd + chunk*16 = 129 字节 */
#define ICM42688_FIFO_XFER_LEN      (1 + ICM42688_FIFO_CHUNK * ICM_FIFO_PACKET_SIZE)

/* 温度换算（APM ICM-42688 FIFO 8-bit 温度）: T(°C) = (int8_t)raw / 2.07 + 25 */
#define ICM_TEMP_SENSITIVITY        (1.0f / 2.07f)
#define ICM_TEMP_ZERO_C             25.0f

/* AAF 参数（参考 AP_InertialSensor_Invensensev3 set_filter_and_scaling 1KHz 默认） */
#define ICM_AAF_GYRO_DELT           6
#define ICM_AAF_GYRO_DELTSQR        36
#define ICM_AAF_GYRO_BITSHIFT       10
#define ICM_AAF_ACCEL_DELT          5
#define ICM_AAF_ACCEL_DELTSQR       25
#define ICM_AAF_ACCEL_BITSHIFT      10

/* 调试用：编译时禁用 AAF 排除 Bank1/2 写入对 sensor 的影响 */
#ifndef ICM_AAF_ENABLE
#define ICM_AAF_ENABLE              1
#endif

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

/* ============================================================
 * 设备识别 (内联在 init 中)
 * ============================================================ */

/* ============================================================
 * Bank 切换 / AAF 配置
 * ============================================================ */

static int icm_set_bank(imu_dev_t *dev, uint8_t bank)
{
    return icm_write_reg(dev, ICMREG_REG_BANK_SEL, bank);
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
 * 抗混叠滤波器 (AAF) - Bank 1 (gyro) / Bank 2 (accel)
 * 参考 AP_InertialSensor_Invensensev3 set_filter_and_scaling:
 *   1KHz ODR 时 AAF gyro @ 258Hz, accel @ 213Hz
 * ============================================================ */
static int icm_config_aaf(imu_dev_t *dev)
{
    int rc;
    /* 读取并保留 Bank1 GYRO_CONFIG_STATIC2 低 2 位（NOTCH 启用位） */
    if (icm_set_bank(dev, ICM_BANK_SEL_1) != 0) return -1;
    uint8_t s2 = 0;
    if (icm_read_reg(dev, ICMREG_BANK1_GYRO_CONFIG_STATIC2, &s2) != 0) return -1;
    /* 保留低 2 位 (NOTCH_EN bits)，清除 AAF disable 位（高 2 位） */
    rc = icm_write_reg(dev, ICMREG_BANK1_GYRO_CONFIG_STATIC2, s2 & ~0x03);
    if (rc != 0) return -1;
    rc = icm_write_reg(dev, ICMREG_BANK1_GYRO_CONFIG_STATIC3, ICM_AAF_GYRO_DELT);          /* GYRO_AAF_DELT */
    if (rc != 0) return -1;
    rc = icm_write_reg(dev, ICMREG_BANK1_GYRO_CONFIG_STATIC4, ICM_AAF_GYRO_DELTSQR & 0xFF); /* GYRO_AAF_DELTSQR LSB */
    if (rc != 0) return -1;
    rc = icm_write_reg(dev, ICMREG_BANK1_GYRO_CONFIG_STATIC5,
                       ((ICM_AAF_GYRO_BITSHIFT << 4) & 0xF0) |
                       ((ICM_AAF_GYRO_DELTSQR >> 8) & 0x0F));  /* BITSHIFT | DELTSQR MSB */
    if (rc != 0) return -1;

    /* Accel AAF（@ 213Hz） */
    if (icm_set_bank(dev, ICM_BANK_SEL_2) != 0) return -1;
    /* ACCEL_AAF_DELT[6:1] | AAF_EN[0]=1, 写入 (delt<<1) | 1 */
    rc = icm_write_reg(dev, ICMREG_BANK2_ACCEL_CONFIG_STATIC2, (ICM_AAF_ACCEL_DELT << 1) | 0x01);
    if (rc != 0) return -1;
    rc = icm_write_reg(dev, ICMREG_BANK2_ACCEL_CONFIG_STATIC3, ICM_AAF_ACCEL_DELTSQR & 0xFF);
    if (rc != 0) return -1;
    rc = icm_write_reg(dev, ICMREG_BANK2_ACCEL_CONFIG_STATIC4,
                       ((ICM_AAF_ACCEL_BITSHIFT << 4) & 0xF0) |
                       ((ICM_AAF_ACCEL_DELTSQR >> 8) & 0x0F));
    if (rc != 0) return -1;

    /* 切回 Bank 0 */
    return icm_set_bank(dev, ICM_BANK_SEL_0);
}

/* ============================================================
 * FIFO 控制
 * ============================================================ */

/* 软复位后或异常时调用，清空 FIFO */
static int icm_fifo_flush(imu_dev_t *dev)
{
    return icm_write_reg(dev, ICMREG_SIGNAL_PATH_RESET, BIT_SIGNAL_PATH_RESET_FIFO_FLUSH);
}

/* FIFO 配置：accel+gyro+temp, stop-on-full, LE, count-in-records */
static int icm_fifo_setup(imu_dev_t *dev)
{
    int rc;
    /* 1) FIFO 计数模式 + Little Endian（必须在 FIFO_CONFIG 之前！） */
    rc = icm_write_reg(dev, ICMREG_INTF_CONFIG0, INTF_CONFIG0_FIFO_LITTLE_ENDIAN);
    if (rc != 0) return -1;

    /* 2) 启用 accel/gyro/temp 三路进 FIFO */
    rc = icm_write_reg(dev, ICMREG_FIFO_CONFIG1, FIFO_CONFIG1_AG_T);
    if (rc != 0) return -1;

    /* 3) 模式：stop-on-full（推荐） */
    rc = icm_write_reg(dev, ICMREG_FIFO_CONFIG, BIT_FIFO_CONFIG_MODE_STOP_ON_FULL);
    if (rc != 0) return -1;

    /* 4) 关闭 FIFO 相关中断源（轮询模式） */
    rc = icm_write_reg(dev, ICMREG_INT_SOURCE0, 0x00);
    if (rc != 0) return -1;
    rc = icm_write_reg(dev, ICMREG_INT_SOURCE1, 0x00);
    if (rc != 0) return -1;

    return 0;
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
            MW_LOG_W(TAG, "WHOAMI=0x%02X (try %d)", who, i);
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
                MW_LOG_E(TAG, "SPI comm fail (got 0x%02X)", who);
            }
        } else {
            MW_LOG_W(TAG, "read_reg err (try %d)", i);
        }
        mw_spi_delay_ms(20);
    }
    if (rc != 0) {
        MW_LOG_E(TAG, "WHOAMI all fail");
        return -1;
    }

    /* 2. 软复位（写 1，10ms 等待，比 spec 多给点时间） */
    if (icm_write_reg(dev, ICMREG_DEVICE_CONFIG, BIT_DEVICE_CONFIG_SOFT_RESET) != 0) return -1;
    mw_spi_delay_ms(10);
    /* 复位后 WHOAMI 应该回 0x47/0xDB，再读一次确认 */
    uint8_t who_after = 0;
    icm_read_reg(dev, ICMREG_WHOAMI, &who_after);
    MW_LOG_I(TAG, "after reset WHOAMI=0x%02X", who_after);

    /* 3. 关闭所有（GYRO_MODE=off, ACCEL_MODE=off），等待稳定 */
    if (icm_write_reg(dev, ICMREG_PWR_MGMT0, PWR_MGMT0_ALL_OFF) != 0) return -1;
    mw_spi_delay_ms(2);

    /* 4. 配置量程 + ODR */
    uint8_t odr_code = odr_enc[priv->cfg.odr & 0x07];
    if (icm_config_gyro(dev, priv->cfg.gyro_fs, odr_code) != 0)   return -1;
    if (icm_config_accel(dev, priv->cfg.accel_fs, odr_code) != 0) return -1;
    MW_LOG_I(TAG, "cfg GYRO=0x%02X ACCEL=0x%02X",
             (uint8_t)((priv->cfg.gyro_fs << 5) | odr_code),
             (uint8_t)((priv->cfg.accel_fs << 5) | odr_code));

    /* 5. 配置 AAF 抗混叠滤波器（Bank 1 gyro / Bank 2 accel）
     *    如果数据异常，可临时设 ICM_AAF_ENABLE=0 排除 AAF 写入影响 */
    if (ICM_AAF_ENABLE) {
        if (icm_config_aaf(dev) != 0) {
            MW_LOG_W(TAG, "AAF config FAIL (non-fatal)");
        }
    } else {
        MW_LOG_D(TAG, "AAF disabled (debug build)");
    }

    /* 6. FIFO 配置（LE + count-in-records + A+G+T + stop-on-full） */
    if (icm_fifo_setup(dev) != 0) {
        MW_LOG_E(TAG, "FIFO setup FAIL");
        return -1;
    }

    /* 7. AFSR 修复（必须） */
    if (icm_apply_afsr_fix(dev) != 0) return -1;

    /* 8. 启用 LNM 模式（GYRO+ACCEL=11b） */
    if (icm_write_reg(dev, ICMREG_PWR_MGMT0, PWR_MGMT0_ALL_LNM) != 0) return -1;
    mw_spi_delay_ms(2);
    /* 验证 PWR_MGMT0 */
    uint8_t pwr = 0;
    icm_read_reg(dev, ICMREG_PWR_MGMT0, &pwr);
    MW_LOG_I(TAG, "PWR_MGMT0=0x%02X (expect 0x0F)", pwr);

    /* 9. 首次启动后 flush 一次 FIFO（清空 PWR 切换时的脏数据） */
    if (icm_fifo_flush(dev) != 0) return -1;
    mw_spi_delay_ms(1);

    /* 10. 验证 FIFO_CONFIG / FIFO_CONFIG1 / INTF_CONFIG0 */
    uint8_t fc = 0, fc1 = 0, intf0 = 0;
    icm_read_reg(dev, ICMREG_FIFO_CONFIG, &fc);
    icm_read_reg(dev, ICMREG_FIFO_CONFIG1, &fc1);
    icm_read_reg(dev, ICMREG_INTF_CONFIG0, &intf0);
    MW_LOG_I(TAG, "FIFO_CFG=0x%02X FIFO_CFG1=0x%02X INTF_CFG0=0x%02X", fc, fc1, intf0);

    /* 缓存量程/ODR（用于物理量换算） */
    priv->gyro_fs_dps = gyro_fs_table[priv->cfg.gyro_fs & 0x07];
    priv->accel_fs_g  = accel_fs_table[priv->cfg.accel_fs & 0x03];
    priv->odr_hz      = odr_table[priv->cfg.odr & 0x07];
    priv->fifo_last_count = 0;
    priv->fifo_last_tmst  = 0;
    priv->initialized = true;
    MW_LOG_I(TAG, "init OK (FIFO): G=%ddps A=%dg ODR=%dHz",
             priv->gyro_fs_dps, priv->accel_fs_g, priv->odr_hz);
    return 0;
}

/* ============================================================
 * FIFO 读 burst（一次最多 ICM42688_FIFO_CHUNK 个样本）
 * @param dev   设备
 * @param buf   输出缓冲（接收 ICM_FIFO_PACKET_SIZE * count 字节）
 * @param count 本次要读的样本数（≤ ICM42688_FIFO_CHUNK）
 * @return      0=成功, -1=失败
 * ============================================================ */
static int icm_fifo_burst_read(imu_dev_t *dev, uint8_t *buf, uint8_t count)
{
    if (count == 0 || count > ICM42688_FIFO_CHUNK) return -1;
    mw_spi_dev_t bus = mw_spi_get_sensor();
    if (bus == NULL) return -1;
    /* 全双工：tx[0] = FIFO_DATA | READ_FLAG; tx[1..N] = dummy (0x00) */
    size_t total = 1 + (size_t)count * ICM_FIFO_PACKET_SIZE;
    if (total > ICM42688_FIFO_XFER_LEN) return -1;
    uint8_t tx[ICM42688_FIFO_XFER_LEN];
    uint8_t rx[ICM42688_FIFO_XFER_LEN];
    tx[0] = ICMREG_FIFO_DATA | ICM_SPI_READ_FLAG;
    memset(&tx[1], 0, total - 1);
    if (mw_spi_transmit_receive(bus, tx, rx, total) != APP_OK) return -1;
    memcpy(buf, &rx[1], total - 1);
    return 0;
}

static int icm_op_read(imu_dev_t *dev, imu_data_t *data)
{
    if (dev == NULL || data == NULL) return IMU_READ_ERR;
    icm42688_priv_t *priv = (icm42688_priv_t *)dev->priv;
    if (priv == NULL || !priv->initialized) return IMU_READ_ERR;

    mw_spi_dev_t bus = mw_spi_get_sensor();
    if (bus == NULL) return IMU_READ_ERR;

    /* 1) 读 FIFO 计数（2 字节，big-endian 编码；已配置 INTF_CONFIG0=0xC0 LE） */
    uint8_t cnt_buf[3] = { 0, 0, 0 };
    if (mw_spi_transmit_receive(bus,
                                (uint8_t[]){ ICMREG_FIFO_COUNTH | ICM_SPI_READ_FLAG, 0, 0 },
                                cnt_buf, 3) != APP_OK) {
        return IMU_READ_ERR;
    }
    /* INT_CONFIG0=0xC0 已使能 LE，所以高低字节顺序与写入一致 */
    uint16_t fifo_count_le = (uint16_t)cnt_buf[1] | ((uint16_t)cnt_buf[2] << 8);
    fifo_count_le &= 0x0FFF;
    /* BE 解释（如果 INTF_CONFIG0=0xC0 未生效，芯片还是默认 BE 模式） */
    uint16_t fifo_count_be = ((uint16_t)cnt_buf[1] << 4) | ((uint16_t)cnt_buf[2] >> 4);
    fifo_count_be &= 0x0FFF;

    /* 默认按 LE 取，如果 LE=0 但 BE 非 0，回退到 BE（容错） */
    uint16_t fifo_count = (fifo_count_le > 0) ? fifo_count_le : fifo_count_be;

    /* 诊断：前 10 次 read + 每 100 次打印 LE/BE 两种解释 + 关键寄存器 */
    static uint32_t dbg_call = 0;
    bool dbg_print = (dbg_call < 10) || ((dbg_call % 100) == 0);
    if (dbg_print) {
        uint8_t pwr = 0, fc1 = 0, fc = 0, intf = 0;
        icm_read_reg(dev, ICMREG_PWR_MGMT0, &pwr);
        icm_read_reg(dev, ICMREG_FIFO_CONFIG, &fc);
        icm_read_reg(dev, ICMREG_FIFO_CONFIG1, &fc1);
        icm_read_reg(dev, ICMREG_INTF_CONFIG0, &intf);
        MW_LOG_D(TAG, "cnt=[%02X %02X] LE=%u BE=%u use=%u  PWR=0x%02X FC=0x%02X FC1=0x%02X I0=0x%02X",
                 cnt_buf[1], cnt_buf[2], fifo_count_le, fifo_count_be, fifo_count,
                 pwr, fc, fc1, intf);
    }
    dbg_call++;
    priv->fifo_last_count = (uint8_t)(fifo_count > 255 ? 255 : fifo_count);

    if (fifo_count == 0) {
        /* FIFO 暂无新样本：正常现象（非错误），调用方复用上一帧即可 */
        return IMU_READ_NODATA;
    }

    /* 2) 分块读 FIFO 数据，每块最多 ICM42688_FIFO_CHUNK 个样本
     *    关键：pkt_buf 容量只有 8 个包，所以分块时 last_valid 必须是块内偏移，
     *    不能是累计全局偏移（否则会读到 pkt_buf 之外的栈内存） */
    int total_parsed = 0;
    int last_valid_in_chunk = -1;        /* 最近一次 chunk 中的有效包索引 */
    bool any_valid = false;
    uint16_t last_tmst = 0;              /* 最近一次有效包的 tmst */
    int16_t last_ax = 0, last_ay = 0, last_az = 0;
    int16_t last_gx = 0, last_gy = 0, last_gz = 0;
    int8_t  last_temp = 0;
    uint8_t last_hdr = 0;
    uint8_t pkt_buf[ICM42688_FIFO_CHUNK * ICM_FIFO_PACKET_SIZE];

    while (fifo_count > 0) {
        uint8_t n = (fifo_count > ICM42688_FIFO_CHUNK) ? ICM42688_FIFO_CHUNK : (uint8_t)fifo_count;
        if (icm_fifo_burst_read(dev, pkt_buf, n) != 0) {
            return IMU_READ_ERR;
        }

        /* 3) 解析每个 16 字节包，header 校验 */
        bool chunk_has_valid = false;
        for (uint8_t i = 0; i < n; i++) {
            const icm_fifo_packet_t *p =
                (const icm_fifo_packet_t *)&pkt_buf[i * ICM_FIFO_PACKET_SIZE];
            if ((p->header & ICM_FIFO_HEADER_MASK) != ICM_FIFO_HEADER_EXP) {
                MW_LOG_W(TAG, "FIFO header bad: 0x%02X (idx=%d/%d) -> reset",
                         p->header, total_parsed + i, fifo_count);
                icm_fifo_flush(dev);
                return IMU_READ_ERR;
            }
            /* 记录这一包的数据（被下一包覆盖也没关系，我们要最新一包） */
            last_valid_in_chunk = i;
            chunk_has_valid = true;
            any_valid = true;
            last_hdr = p->header;
            last_tmst = p->timestamp;
            last_ax = p->accel[0];
            last_ay = p->accel[1];
            last_az = p->accel[2];
            last_gx = p->gyro[0];
            last_gy = p->gyro[1];
            last_gz = p->gyro[2];
            last_temp = p->temperature;
        }
        (void)chunk_has_valid;
        total_parsed += n;
        fifo_count -= n;
    }

    if (!any_valid) {
        return IMU_READ_NODATA;
    }

    /* 4) 填回 data（直接用记录的最近一包字段值，不再读 pkt_buf）
     *    重要：实测 INTF_CONFIG0=0xC0 写入只生效 bit 6（record count），
     *    bit 4 (SENSOR_DATA_ENDIAN) 仍是 1 (BE)。所以 16-bit 字段需要按
     *    BE 字节序解读，即高字节在前：
     *      raw LSB 在低地址 → cast 出 LE = (LSB | MSB<<8) 是错的
     *      真实值 = (MSB<<8) | LSB
     *    物理量换算：Ax=-84/16g → -0.04g, Az=2051/16g → 1.00g (静止时重力)
     *    tmst 我们也用同样的 BE 解读（与数据字段一致） */
    data->accel_x = (int16_t)__builtin_bswap16((uint16_t)last_ax);
    data->accel_y = (int16_t)__builtin_bswap16((uint16_t)last_ay);
    data->accel_z = (int16_t)__builtin_bswap16((uint16_t)last_az);
    data->gyro_x  = (int16_t)__builtin_bswap16((uint16_t)last_gx);
    data->gyro_y  = (int16_t)__builtin_bswap16((uint16_t)last_gy);
    data->gyro_z  = (int16_t)__builtin_bswap16((uint16_t)last_gz);
    /* 温度：FIFO 内 8-bit int8_t。直接放低 8 位，APP 端用 imu_temp_raw_to_c_icm 转换 */
    data->temp    = (int16_t)last_temp;
    data->timestamp_ms = mw_time_get_ms();
    priv->fifo_last_tmst = (uint16_t)__builtin_bswap16(last_tmst);

    /* 诊断：每 32 帧打印一次（用最近一帧 header + tmst + 原始 16 字节） */
    static uint32_t dbg_cnt = 0;
    if ((dbg_cnt++ & 0x1F) == 0) {
        MW_LOG_D(TAG, "dr=%d tmst=%u hdr=0x%02X T=%d G=(%d,%d,%d) A=(%d,%d,%d)",
                 priv->fifo_last_count, last_tmst, last_hdr, (int)last_temp,
                 (int)last_gx, (int)last_gy, (int)last_gz,
                 (int)last_ax, (int)last_ay, (int)last_az);
        /* dump 最近一包（last_valid_in_chunk 是块内偏移）的原始 16 字节，
         * 拼成单条日志一次性输出（避免多次 MW_LOG_D 调用产生多行） */
        const uint8_t *raw = &pkt_buf[last_valid_in_chunk * ICM_FIFO_PACKET_SIZE];
        char hex[ICM_FIFO_PACKET_SIZE * 3 + 1];
        int n = 0;
        for (int i = 0; i < ICM_FIFO_PACKET_SIZE; i++) {
            n += snprintf(hex + n, sizeof(hex) - (size_t)n, "%02X ", raw[i]);
        }
        MW_LOG_D(TAG, "raw %s", hex);
    }
    return IMU_READ_OK;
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

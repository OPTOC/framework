/**
 * @file icm42688_regs.h
 * @brief ICM-42688-P / ICM-42688-V 寄存器定义
 * @details 寄存器布局参考 ICM-42688-P 数据手册 DS-000347
 *          数据寄存器均为 16-bit 小端序（低地址 = 低字节）
 *          SPI 读：reg | 0x80；写：reg & 0x7F
 *
 *          Bank 0 寄存器（本驱动仅用 Bank 0 实现基础读数；AAF 等高级功能
 *          需要 Bank 1/2 切换，本驱动未启用以保持代码简洁）。
 */
#ifndef ICM42688_REGS_H
#define ICM42688_REGS_H

/* ============================================================
 * Bank 0 寄存器地址
 * ============================================================ */

/* 配置 / 控制 */
#define ICMREG_DEVICE_CONFIG         0x11   /* SOFT_RESET bit 0 */
#define ICMREG_DRIVE_CONFIG          0x13
#define ICMREG_INT_CONFIG            0x14
#define ICMREG_FIFO_CONFIG           0x16
#define ICMREG_TEMP_DATA0            0x1D   /* 温度低字节 */
#define ICMREG_TEMP_DATA1            0x1E   /* 温度高字节 */
#define ICMREG_ACCEL_DATA_X0         0x1F
#define ICMREG_ACCEL_DATA_X1         0x20
#define ICMREG_ACCEL_DATA_Y0         0x21
#define ICMREG_ACCEL_DATA_Y1         0x22
#define ICMREG_ACCEL_DATA_Z0         0x23
#define ICMREG_ACCEL_DATA_Z1         0x24
#define ICMREG_GYRO_DATA_X0          0x25
#define ICMREG_GYRO_DATA_X1          0x26
#define ICMREG_GYRO_DATA_Y0          0x27
#define ICMREG_GYRO_DATA_Y1          0x28
#define ICMREG_GYRO_DATA_Z0          0x29
#define ICMREG_GYRO_DATA_Z1          0x2A
#define ICMREG_INT_STATUS            0x2D
#define ICMREG_FIFO_COUNTH           0x2E
#define ICMREG_FIFO_COUNTL           0x2F
#define ICMREG_FIFO_DATA             0x30
#define ICMREG_APEX_DATA0            0x31
#define ICMREG_APEX_DATA1            0x32
#define ICMREG_APEX_DATA2            0x33
#define ICMREG_APEX_DATA3            0x34
#define ICMREG_APEX_DATA4            0x35
#define ICMREG_APEX_DATA5            0x36
#define ICMREG_INT_STATUS2           0x37
#define ICMREG_INT_STATUS3           0x38
#define ICMREG_SIGNAL_PATH_RESET     0x4B
#define ICMREG_INTF_CONFIG0          0x4C   /* 数据字节序、FIFO 计数模式 */
#define ICMREG_INTF_CONFIG1          0x4D   /* AFSR 修复用 */
#define ICMREG_PWR_MGMT0             0x4E   /* 陀螺/加速度模式 */
#define ICMREG_GYRO_CONFIG0          0x4F   /* FS_SEL[7:5] + ODR[3:0] */
#define ICMREG_ACCEL_CONFIG0         0x50   /* FS_SEL[7:5] + ODR[3:0] */
#define ICMREG_GYRO_CONFIG1          0x51   /* DLPF 配置 */
#define ICMREG_GYRO_ACCEL_CONFIG0    0x52
#define ICMREG_ACCEL_CONFIG1         0x53   /* DLPF 配置 */
#define ICMREG_FIFO_CONFIG1          0x5F
#define ICMREG_FIFO_CONFIG2          0x60
#define ICMREG_FIFO_CONFIG3          0x61
#define ICMREG_FSYNC_CONFIG          0x62
#define ICMREG_INT_CONFIG0           0x63
#define ICMREG_INT_CONFIG1           0x64
#define ICMREG_INT_SOURCE0           0x65   /* 关闭 */
#define ICMREG_INT_SOURCE1           0x66   /* FIFO */
#define ICMREG_INT_SOURCE3           0x68
#define ICMREG_INT_SOURCE4           0x69
#define ICMREG_FIFO_LOST_PKT0        0x6C
#define ICMREG_FIFO_LOST_PKT1        0x6D
#define ICMREG_SELF_TEST_CONFIG      0x70
#define ICMREG_WHOAMI                0x75
#define ICMREG_REG_BANK_SEL          0x76

/* Bank 1 寄存器（GYRO_CONFIG_STATIC*） */
#define ICMREG_BANK1_GYRO_CONFIG_STATIC2  0x0B
#define ICMREG_BANK1_GYRO_CONFIG_STATIC3  0x0C
#define ICMREG_BANK1_GYRO_CONFIG_STATIC4  0x0D
#define ICMREG_BANK1_GYRO_CONFIG_STATIC5  0x0E

/* Bank 2 寄存器（ACCEL_CONFIG_STATIC*） */
#define ICMREG_BANK2_ACCEL_CONFIG_STATIC2  0x03
#define ICMREG_BANK2_ACCEL_CONFIG_STATIC3  0x04
#define ICMREG_BANK2_ACCEL_CONFIG_STATIC4  0x05

/* ============================================================
 * Bank 选择
 * ============================================================ */

#define ICM_BANK_SEL_0  0x00
#define ICM_BANK_SEL_1  0x01
#define ICM_BANK_SEL_2  0x02
#define ICM_BANK_SEL_3  0x03
#define ICM_BANK_SEL_4  0x04

/* ============================================================
 * 关键位定义
 * ============================================================ */

/* DEVICE_CONFIG (0x11) */
#define BIT_DEVICE_CONFIG_SOFT_RESET  0x01

/* SIGNAL_PATH_RESET (0x4B) */
#define BIT_SIGNAL_PATH_RESET_TEMP    0x20

/* PWR_MGMT0 (0x4E)
 * bit[1:0] GYRO_MODE
 * bit[3:2] ACCEL_MODE
 *   00b = off
 *   01b = standby
 *   10b = reserved (RPL)
 *   11b = low-noise (LNM)
 * 0x0F = 全部 LNM */
#define PWR_MGMT0_GYRO_OFF         (0x0 << 0)
#define PWR_MGMT0_GYRO_STANDBY     (0x1 << 0)
#define PWR_MGMT0_GYRO_LNM         (0x3 << 0)
#define PWR_MGMT0_ACCEL_OFF        (0x0 << 2)
#define PWR_MGMT0_ACCEL_STANDBY    (0x1 << 2)
#define PWR_MGMT0_ACCEL_LNM        (0x3 << 2)
#define PWR_MGMT0_ALL_OFF          0x00
#define PWR_MGMT0_ALL_LNM          0x0F
#define PWR_MGMT0_IDLE             0x40

/* INTF_CONFIG0 (0x4C) - 字节序 + FIFO 计数模式 */
#define BIT_INTF_CONFIG0_BIG_ENDIAN       0x00   /* 默认（复位值 bit4=1） */
#define BIT_INTF_CONFIG0_LITTLE_ENDIAN    0x10   /* FIFO 模式推荐：0xC0 = LE + count-in-records */
#define BIT_INTF_CONFIG0_FIFO_COUNT_REC   0x40
#define INTF_CONFIG0_FIFO_LITTLE_ENDIAN   (BIT_INTF_CONFIG0_FIFO_COUNT_REC | BIT_INTF_CONFIG0_LITTLE_ENDIAN) /* 0xC0 */

/* FIFO_CONFIG (0x16) - 模式选择 */
#define BIT_FIFO_CONFIG_MODE_BYPASS       0x00
#define BIT_FIFO_CONFIG_MODE_STREAM       0x40
#define BIT_FIFO_CONFIG_MODE_STOP_ON_FULL 0x80   /* 推荐：FIFO 满自动停止 */

/* FIFO_CONFIG1 (0x5F) - 各传感器是否进入 FIFO */
#define BIT_FIFO_CONFIG1_TEMP_EN   0x01
#define BIT_FIFO_CONFIG1_GYRO_EN   0x02
#define BIT_FIFO_CONFIG1_ACCEL_EN  0x04
#define BIT_FIFO_CONFIG1_HIRES_EN  0x10   /* 高分辨率 20-bit 模式（ICM-42688-P 支持 19-bit accel） */
#define FIFO_CONFIG1_AG_T          (BIT_FIFO_CONFIG1_ACCEL_EN | BIT_FIFO_CONFIG1_GYRO_EN | BIT_FIFO_CONFIG1_TEMP_EN) /* 0x07 */

/* SIGNAL_PATH_RESET (0x4B) - bit1 FIFO_FLUSH */
#define BIT_SIGNAL_PATH_RESET_FIFO_FLUSH  0x02

/* FIFO packet header (byte 0)
 *   bit7   = HEADER_MSG
 *   bit6   = HEADER_ACCEL (ACCEL data present)
 *   bit5   = HEADER_GYRO  (GYRO data present)
 *   bit3-2 = HEADER_TIMESTAMP_FSYNC: 10b 表示有 16-bit 时间戳
 *   bit1-0 = HEADER_ODR_HM
 * 期望值 0x68 = 0b01101000 = HEADER_MSG | ACCEL_EN | GYRO_EN | TMST_FIELD_EN(10b<<2)
 */
#define ICM_FIFO_HEADER_AG_T_TMST   0x68
#define ICM_FIFO_HEADER_MASK        0xFC   /* 关心 bit7-2 */
#define ICM_FIFO_HEADER_AG_MASK     0xFC   /* APM 用 0xFC & 0x68 */

/* INTF_CONFIG1 (0x4D) - AFSR 修复
 * 设置 bit 6 修复 "stuck gyro" 问题 */
#define BIT_INTF_CONFIG1_AFSR_DIS    0x40

/* GYRO_CONFIG0 (0x4F) */
#define GYRO_ODR_MASK               0x0F
#define GYRO_FS_SEL_MASK            0xE0
#define GYRO_FS_SEL_POS             5
/* ODR 编码 [3:0] */
#define GYRO_ODR_8KHZ               0x03
#define GYRO_ODR_4KHZ               0x04
#define GYRO_ODR_2KHZ               0x05
#define GYRO_ODR_1KHZ               0x06
#define GYRO_ODR_200HZ              0x07
#define GYRO_ODR_100HZ              0x08
#define GYRO_ODR_50HZ               0x09
#define GYRO_ODR_25HZ               0x0A
#define GYRO_ODR_12_5HZ             0x0B

/* ACCEL_CONFIG0 (0x50) */
#define ACCEL_ODR_MASK              0x0F
#define ACCEL_FS_SEL_MASK           0xE0
#define ACCEL_FS_SEL_POS            5
#define ACCEL_ODR_8KHZ              0x03
#define ACCEL_ODR_4KHZ              0x04
#define ACCEL_ODR_2KHZ              0x05
#define ACCEL_ODR_1KHZ              0x06
#define ACCEL_ODR_200HZ             0x07
#define ACCEL_ODR_100HZ             0x08
#define ACCEL_ODR_50HZ              0x09
#define ACCEL_ODR_25HZ              0x0A
#define ACCEL_ODR_12_5HZ            0x0B

/* GYRO_CONFIG1 (0x51) - DLPF (datasheet section 5.7) */
#define GYRO_DLPF_CFG_MASK          0x07
#define GYRO_DLPF_BW_ODR_DIV_2      0x00
#define GYRO_DLPF_BW_ODR_DIV_4      0x01
#define GYRO_DLPF_BW_ODR_DIV_5      0x02
#define GYRO_DLPF_BW_ODR_DIV_8      0x03
#define GYRO_DLPF_BW_ODR_DIV_10     0x04
#define GYRO_DLPF_BW_ODR_DIV_16     0x05
#define GYRO_DLPF_BW_ODR_DIV_20     0x06
#define GYRO_DLPF_BW_ODR_DIV_40     0x07

/* ACCEL_CONFIG1 (0x53) - DLPF */
#define ACCEL_DLPF_CFG_MASK         0x07

/* ============================================================
 * WHOAMI 设备 ID
 * ============================================================ */

#define ICM_WHOAMI_ICM42688_P       0x47
#define ICM_WHOAMI_ICM42688_V       0xDB

/* ============================================================
 * SPI 协议
 * ============================================================ */

#define ICM_SPI_READ_FLAG           0x80
#define ICM_SPI_WRITE_FLAG          0x00

/* ============================================================
 * 满量程表（与 FS_SEL 一一对应）
 * ============================================================ */

/* 陀螺仪 FS_SEL: 0~7 */
#define GYRO_FS_TABLE               { 2000, 1000, 500, 250, 125, 62, 31, 15 }
/* 加速度 FS_SEL: 0~3 */
#define ACCEL_FS_TABLE              { 16, 8, 4, 2 }

/* ============================================================
 * FIFO 数据包结构（16 字节，参考 AP_InertialSensor_Invensensev3.cpp）
 *   header    1B  (bit7-2 必须 == 0x68)
 *   accel     6B  (AX/AY/AZ 三个 int16_t, 小端)
 *   gyro      6B  (GX/GY/GZ 三个 int16_t, 小端)
 *   temp      1B  (int8_t, 8-bit 公式 T = raw/2.07 + 25)
 *   tmst      2B  (uint16_t, 硬件时间戳, 小端)
 *   合计 16 字节
 * 启用高分辨率 (FIFO_HIRES_EN) 时改用 20 字节（暂不启用）
 * ============================================================ */
typedef struct __attribute__((packed)) {
    uint8_t  header;       /* 字节 0 */
    int16_t  accel[3];     /* 1~6 */
    int16_t  gyro[3];      /* 7~12 */
    int8_t   temperature;  /* 13 */
    uint16_t timestamp;    /* 14~15 */
} icm_fifo_packet_t;

#define ICM_FIFO_PACKET_SIZE    16
#define ICM_FIFO_HEADER_EXP     ICM_FIFO_HEADER_AG_T_TMST   /* 0x68 */

#endif /* ICM42688_REGS_H */

/**
 * @file bsp_board_conf.h
 * @brief 板级配置文件 - 引脚映射表和板级配置宏
 * @details 跨芯片迁移仅需修改此文件
 */
#ifndef BSP_BOARD_CONF_H
#define BSP_BOARD_CONF_H

#include "stm32f4xx_hal.h"
#include "serial_manager.h"

/* ============================================================
 * GPIO 引脚定义
 * ============================================================ */

/* LED 引脚 */
#define BSP_LED_STATUS_PORT    GPIOA
#define BSP_LED_STATUS_PIN     GPIO_PIN_13
#define BSP_LED_ERROR_PORT     GPIOA
#define BSP_LED_ERROR_PIN      GPIO_PIN_14

/* 按键引脚 (低电平有效，外部上拉) */
#define BSP_BTN_USER_PORT      GPIOB
#define BSP_BTN_USER_PIN       GPIO_PIN_10

/* ============================================================
 * UART 外设定义
 * ============================================================ */

/* UART1 - 调试串口 (PA9=TX, PA10=RX) */
#define BSP_UART_DEBUG         USART1
#define BSP_UART_DEBUG_TX_PORT GPIOA
#define BSP_UART_DEBUG_TX_PIN  GPIO_PIN_9
#define BSP_UART_DEBUG_RX_PORT GPIOA
#define BSP_UART_DEBUG_RX_PIN  GPIO_PIN_10

/* UART2 - 串口2 (PA2=TX, PA3=RX) */
#define BSP_UART2              USART2
#define BSP_UART2_TX_PORT      GPIOA
#define BSP_UART2_TX_PIN       GPIO_PIN_2
#define BSP_UART2_RX_PORT      GPIOA
#define BSP_UART2_RX_PIN       GPIO_PIN_3

/* UART5 - GPS 接收口 (PC12=TX, PD2=RX) */
#define BSP_UART5              UART5
#define BSP_UART5_TX_PORT      GPIOC
#define BSP_UART5_TX_PIN       GPIO_PIN_12
#define BSP_UART5_RX_PORT      GPIOD
#define BSP_UART5_RX_PIN       GPIO_PIN_2

/* UART6 - CRSF/ELRS 接收机验证口 (PC6=TX, PC7=RX) */
#define BSP_UART6              USART6
#define BSP_UART6_TX_PORT      GPIOC
#define BSP_UART6_TX_PIN       GPIO_PIN_6
#define BSP_UART6_RX_PORT      GPIOC
#define BSP_UART6_RX_PIN       GPIO_PIN_7

/* SerialManager 板级默认配置。
 * 修改这些宏即可切换串口承载的协议，例如 Console、ELRS/CRSF、GPS 等。
 */
#ifndef BSP_SERIAL0_PROTOCOL
#define BSP_SERIAL0_PROTOCOL   SERIAL_PROTOCOL_CONSOLE
#endif
#ifndef BSP_SERIAL0_BAUD
#define BSP_SERIAL0_BAUD       115200U
#endif
#ifndef BSP_SERIAL0_OPTIONS
#define BSP_SERIAL0_OPTIONS    SERIAL_OPTION_NONE
#endif

#ifndef BSP_SERIAL1_PROTOCOL
#define BSP_SERIAL1_PROTOCOL   SERIAL_PROTOCOL_NONE
#endif
#ifndef BSP_SERIAL1_BAUD
#define BSP_SERIAL1_BAUD       115200U
#endif
#ifndef BSP_SERIAL1_OPTIONS
#define BSP_SERIAL1_OPTIONS    SERIAL_OPTION_NONE
#endif

#ifndef BSP_SERIAL2_PROTOCOL
#define BSP_SERIAL2_PROTOCOL   SERIAL_PROTOCOL_MAVLINK
#endif
#ifndef BSP_SERIAL2_BAUD
#define BSP_SERIAL2_BAUD       460800U
#endif
#ifndef BSP_SERIAL2_OPTIONS
#define BSP_SERIAL2_OPTIONS    SERIAL_OPTION_NONE
#endif

#ifndef BSP_SERIAL3_PROTOCOL
#define BSP_SERIAL3_PROTOCOL   SERIAL_PROTOCOL_GPS
#endif
#ifndef BSP_SERIAL3_BAUD
#define BSP_SERIAL3_BAUD       115200U
#endif
#ifndef BSP_SERIAL3_OPTIONS
#define BSP_SERIAL3_OPTIONS    SERIAL_OPTION_NONE
#endif

/*
 * GPS 协议解析后端选择：
 *   GPS_PROTOCOL_AUTO  - 自动识别 NMEA/UBLOX；
 *   GPS_PROTOCOL_NMEA  - 固定 NMEA；
 *   GPS_PROTOCOL_UBLOX - 固定 UBLOX。
 * 该宏只影响 GPS APP/驱动解析策略，物理串口仍由 BSP_SERIAL3_* 决定。
 */
#ifndef BSP_GPS_PROTOCOL
#define BSP_GPS_PROTOCOL       GPS_PROTOCOL_AUTO
#endif

/* 串口表项格式：ENTRY(id, UART外设, 协议, 波特率, 选项)
 * id 与 SERIALn 概念一致，业务层通过 SerialManager 按协议或 id 查找串口，
 * 不直接依赖 USARTx：
 *   Serial0 = USART1 调试/Console；
 *   Serial1 = USART2 预留；
 *   Serial2 = USART6 MAVLink/遥控接收验证口；
 *   Serial3 = UART5  GPS 接收口。
 */
#define BSP_SERIAL_PORT_TABLE(ENTRY) \
    ENTRY(0, BSP_UART_DEBUG, BSP_SERIAL0_PROTOCOL, BSP_SERIAL0_BAUD, BSP_SERIAL0_OPTIONS) \
    ENTRY(1, BSP_UART2,      BSP_SERIAL1_PROTOCOL, BSP_SERIAL1_BAUD, BSP_SERIAL1_OPTIONS) \
    ENTRY(2, BSP_UART6,      BSP_SERIAL2_PROTOCOL, BSP_SERIAL2_BAUD, BSP_SERIAL2_OPTIONS) \
    ENTRY(3, BSP_UART5,      BSP_SERIAL3_PROTOCOL, BSP_SERIAL3_BAUD, BSP_SERIAL3_OPTIONS)

/* ============================================================
 * PWM/Timer 外设定义
 * ============================================================ */

/* TIM4 - 电机 PWM 输出 (PB6=CH1, PB7=CH2)
 * 注意：选择 TIM4 是因为 PB6/PB7 是 TIM4 的 CH1/CH2 复用引脚 */
#define BSP_PWM_TIM4              TIM4
#define BSP_PWM_TIM4_CH1_PORT     GPIOB
#define BSP_PWM_TIM4_CH1_PIN      GPIO_PIN_6
#define BSP_PWM_TIM4_CH2_PORT     GPIOB
#define BSP_PWM_TIM4_CH2_PIN      GPIO_PIN_7
#define BSP_PWM_FREQ_HZ           400       /* 400Hz (2.5ms 周期，飞控标准) */
#define BSP_PWM_RESOLUTION        10000     /* 0.01% 分辨率 */

/* TIM3 宏保留以备将来使用（如需 PA6/PA7 输出） */
#define BSP_PWM_TIM3              TIM3
#define BSP_PWM_TIM3_CH1_PORT     GPIOA
#define BSP_PWM_TIM3_CH1_PIN      GPIO_PIN_6
#define BSP_PWM_TIM3_CH2_PORT     GPIOA
#define BSP_PWM_TIM3_CH2_PIN      GPIO_PIN_7

/* ============================================================
 * ADC 外设定义
 * ============================================================ */

/* ADC1 - 电池检测等模拟输入
 * 当前使用 2 个通道：PB0 (ADC1_IN8) 和 PB1 (ADC1_IN9) */
#define BSP_ADC1                  ADC1
#define BSP_ADC1_CH0_PORT         GPIOB
#define BSP_ADC1_CH0_PIN           GPIO_PIN_0
#define BSP_ADC1_CH1_PORT          GPIOB
#define BSP_ADC1_CH1_PIN           GPIO_PIN_1
/* CH2 已不再使用（仅 2 通道） */

/* ADC DMA 配置 - ADC1 使用 DMA2 Stream 0 Channel 0 */
#define BSP_ADC1_DMA              DMA2
#define BSP_ADC1_DMA_STREAM       DMA_STREAM_0
#define BSP_ADC1_DMA_CHANNEL      0U

/* ============================================================
 * I2C 外设定义
 * ============================================================ */

/* I2C1 - 传感器总线 (PB8=SCL, PB9=SDA) */
#define BSP_I2C1                 I2C1
#define BSP_I2C1_SCL_PORT        GPIOB
#define BSP_I2C1_SCL_PIN         GPIO_PIN_8
#define BSP_I2C1_SDA_PORT        GPIOB
#define BSP_I2C1_SDA_PIN         GPIO_PIN_9

/* I2C1 DMA (DMA1 Stream 6 Ch1 = TX, Stream 0 Ch1 = RX) */
#define BSP_I2C1_DMA             DMA1
#define BSP_I2C1_DMA_STREAM_TX   DMA1_Stream6
#define BSP_I2C1_DMA_STREAM_RX   DMA1_Stream0
#define BSP_I2C1_DMA_CHANNEL     DMA_CHANNEL_1

/* I2C2 - 备用 (PB10=SCL, PB11=SDA)
 * 注意：PB10 与 BSP_BTN_USER_PIN 复用。若 I2C2 与按键同时启用将冲突，
 * 使用前请确认板级只启用其中之一。当前默认仅启用按键。 */
#define BSP_I2C2                 I2C2
#define BSP_I2C2_SCL_PORT        GPIOB
#define BSP_I2C2_SCL_PIN         GPIO_PIN_10
#define BSP_I2C2_SDA_PORT        GPIOB
#define BSP_I2C2_SDA_PIN         GPIO_PIN_11

#define BSP_I2C2_DMA             DMA1
#define BSP_I2C2_DMA_STREAM_TX   DMA1_Stream7
#define BSP_I2C2_DMA_STREAM_RX   DMA1_Stream3
#define BSP_I2C2_DMA_CHANNEL     DMA_CHANNEL_7

/* ============================================================
 * 磁力计配置
 * ============================================================
 * 当前默认 QMC5883 连接到 I2C1 传感器总线：PB8=SCL，PB9=SDA。
 * 后续新增磁力计芯片时，可在平台层按这些宏选择不同后端驱动。
 */
#ifndef BSP_MAG_ENABLE
#define BSP_MAG_ENABLE              1
#endif
#ifndef BSP_MAG_DRIVER_QMC5883
#define BSP_MAG_DRIVER_QMC5883      1
#endif
#ifndef BSP_MAG_QMC5883_ADDR_7BIT
#define BSP_MAG_QMC5883_ADDR_7BIT   0x0DU
#endif
#ifndef BSP_MAG_QMC5883_ODR
#define BSP_MAG_QMC5883_ODR         QMC5883_ODR_100HZ
#endif
#ifndef BSP_MAG_QMC5883_RANGE
#define BSP_MAG_QMC5883_RANGE       QMC5883_RANGE_2G
#endif
#ifndef BSP_MAG_QMC5883_OSR
#define BSP_MAG_QMC5883_OSR         QMC5883_OSR_512
#endif

/* ============================================================
 * 磁力计安装方向（磁力计物理坐标系 → 机体坐标系）
 * ============================================================
 * 磁力计和 IMU 一样存在芯片坐标系。校准 offset/scale 在磁力计物理坐标系
 * 中生效，应用校准后再按此宏旋转到机体系，供后续航向/融合使用。
 *
 * 若 QMC5883 与机体系同向，保持 ROTATION_NONE。
 * 若磁力计芯片与 IMU 在同一块板且方向一致，可配置为 BSP_IMU_ROTATION。
 */
#ifndef BSP_MAG_ROTATION
#define BSP_MAG_ROTATION            ROTATION_ROLL_180_YAW_90
#endif

/* ============================================================
 * 气压计配置
 * ============================================================
 * 当前默认 SPL06 连接到 I2C1 传感器总线（与磁力计同一条总线）：PB8=SCL，PB9=SDA。
 * SPL06 默认 7-bit 地址 0x76（SDO 拉高则为 0x77）。
 * 后续新增气压计芯片时，可在平台层按这些宏选择不同后端驱动。
 */
#ifndef BSP_BARO_ENABLE
#define BSP_BARO_ENABLE             1
#endif
#ifndef BSP_BARO_DRIVER_SPL06
#define BSP_BARO_DRIVER_SPL06       1
#endif
#ifndef BSP_BARO_SPL06_ADDR_7BIT
#define BSP_BARO_SPL06_ADDR_7BIT    0x76U
#endif
#ifndef BSP_BARO_SPL06_PRES_OSR
#define BSP_BARO_SPL06_PRES_OSR     SPL06_OSR_8X
#endif
#ifndef BSP_BARO_SPL06_TEMP_OSR
#define BSP_BARO_SPL06_TEMP_OSR     SPL06_OSR_8X
#endif

/* ============================================================
 * SPI 外设定义
 * ============================================================ */

/* SPI1 - 主传感器 (PA5=SCK, PA6=MISO, PA7=MOSI, MPU_CS=PA4) */
#define BSP_SPI1                 SPI1
#define BSP_SPI1_SCK_PORT        GPIOA
#define BSP_SPI1_SCK_PIN         GPIO_PIN_5
#define BSP_SPI1_MISO_PORT       GPIOA
#define BSP_SPI1_MISO_PIN        GPIO_PIN_6
#define BSP_SPI1_MOSI_PORT       GPIOA
#define BSP_SPI1_MOSI_PIN        GPIO_PIN_7
#define BSP_SPI1_CS_PORT         GPIOA       /* MPU 片选 PA4 */
#define BSP_SPI1_CS_PIN          GPIO_PIN_4

/* SPI1 DMA (DMA2 Stream 3 Ch3 = TX, Stream 0 Ch3 = RX) */
#define BSP_SPI1_DMA             DMA2
#define BSP_SPI1_DMA_STREAM_TX   DMA2_Stream3
#define BSP_SPI1_DMA_STREAM_RX   DMA2_Stream0
#define BSP_SPI1_DMA_CHANNEL     DMA_CHANNEL_3

/* SPI2 - 备用 (PB13=SCK, PB14=MISO, PB15=MOSI) */
#define BSP_SPI2                 SPI2
#define BSP_SPI2_SCK_PORT        GPIOB
#define BSP_SPI2_SCK_PIN         GPIO_PIN_13
#define BSP_SPI2_MISO_PORT       GPIOB
#define BSP_SPI2_MISO_PIN        GPIO_PIN_14
#define BSP_SPI2_MOSI_PORT       GPIOB
#define BSP_SPI2_MOSI_PIN        GPIO_PIN_15

#define BSP_SPI2_DMA             DMA1
#define BSP_SPI2_DMA_STREAM_TX   DMA1_Stream4
#define BSP_SPI2_DMA_STREAM_RX   DMA1_Stream3
#define BSP_SPI2_DMA_CHANNEL     DMA_CHANNEL_0

/* ============================================================
 * DMA 通道定义
 * ============================================================ */

/* UART1 DMA */
#define BSP_UART1_DMA          DMA2
#define BSP_UART1_DMA_STREAM_TX DMA_STREAM_7
#define BSP_UART1_DMA_STREAM_RX DMA_STREAM_2

/* ============================================================
 * 中断优先级定义
 * ============================================================ */

#define BSP_NVIC_PRIORITY_UART_TX   6
#define BSP_NVIC_PRIORITY_UART_RX   6
#define BSP_NVIC_PRIORITY_GPIO_EXTI 7
#define BSP_NVIC_PRIORITY_TIM       5
#define BSP_NVIC_PRIORITY_ADC       5
#define BSP_NVIC_PRIORITY_SPI       5
#define BSP_NVIC_PRIORITY_I2C_EV    5
#define BSP_NVIC_PRIORITY_I2C_ER    5

/* ============================================================
 * 系统时钟配置
 * ============================================================ */

#define BSP_HSE_VALUE           8000000U   /* 8MHz 外部晶振 */
#define BSP_SYSCLK_FREQ         168000000U /* 168MHz 系统时钟 */

/* ============================================================
 * 参数存储 Flash 扇区映射
 * ============================================================
 * 使用 STM32F405 最后两个 128KB 扇区作为参数存储区（双扇区乒乓）。
 *   Sector 10  0x080C0000 ~ 0x080DFFFF   → SLOT_A
 *   Sector 11  0x080E0000 ~ 0x080FFFFF   → SLOT_B
 *
 * 链接脚本 stm32f405rgtx_flash.ld 的 FLASH LENGTH 必须 ≤ 768KB
 * （0x08000000 ~ 0x080BFFFF），即只允许 sector 0~9 用作 .text/.rodata。
 *
 * 跨芯片移植：修改这两个宏即可（保持 SLOT_A_ADDR < SLOT_B_ADDR；
 * 两个扇区大小可以不一样，但建议相同以简化）。
 */
#define BSP_FLASH_PARAM_SLOT_A_SECTOR   FLASH_SECTOR_10
#define BSP_FLASH_PARAM_SLOT_B_SECTOR   FLASH_SECTOR_11
#define BSP_FLASH_PARAM_SLOT_A_ADDR     0x080C0000UL
#define BSP_FLASH_PARAM_SLOT_B_ADDR     0x080E0000UL
#define BSP_FLASH_PARAM_SLOT_SIZE       (128UL * 1024UL)

/* ============================================================
 * IMU 安装方向（IMU 物理坐标系 → 机体坐标系）
 * ============================================================
 * 取值范围 0~25，对应 Middleware/utils/math/rotation.h 的 mw_rotation_t。
 * 常用值：
 *   0 = ROTATION_NONE           （IMU 坐标系 == 机体坐标系，默认）
 *   2 = ROTATION_YAW_90         （IMU 相对机体绕 Z 顺时针 90°）
 *   4 = ROTATION_YAW_180
 *   6 = ROTATION_YAW_270
 *   8 = ROTATION_ROLL_180       （IMU 板子上下颠倒安装）
 *  10 = ROTATION_ROLL_180_YAW_90（最常见的"机头朝后"装法）
 * 完整 24 种枚举见 Middleware/utils/math/rotation.h。
 * 运行时可通过 mw_attitude_set_rotation() 覆盖此默认值。
 */
#define BSP_IMU_ROTATION        ROTATION_ROLL_180_YAW_270

/* ============================================================
 * ESKF 配置
 * ============================================================
 * 这些宏会被 Middleware/algorithm/eskf/eskf_config.h 读取。
 * 默认只启用 IMU 预测 + 重力观测更新，其它观测源先关闭，后续接入传感器时再打开。
 */
#ifndef BSP_ESKF_OBS_GRAVITY_ENABLE
#define BSP_ESKF_OBS_GRAVITY_ENABLE      1
#endif
#ifndef BSP_ESKF_OBS_GNSS_POS_ENABLE
#define BSP_ESKF_OBS_GNSS_POS_ENABLE     0
#endif
#ifndef BSP_ESKF_OBS_GNSS_VEL_ENABLE
#define BSP_ESKF_OBS_GNSS_VEL_ENABLE     0
#endif
#ifndef BSP_ESKF_OBS_GNSS_HEIGHT_ENABLE
#define BSP_ESKF_OBS_GNSS_HEIGHT_ENABLE  0
#endif
#ifndef BSP_ESKF_OBS_GNSS_HEAD_ENABLE
#define BSP_ESKF_OBS_GNSS_HEAD_ENABLE    0
#endif
#ifndef BSP_ESKF_OBS_MAG_ENABLE
#define BSP_ESKF_OBS_MAG_ENABLE          0
#endif
#ifndef BSP_ESKF_OBS_BARO_ENABLE
#define BSP_ESKF_OBS_BARO_ENABLE         0
#endif
#ifndef BSP_ESKF_OBS_FLOW_ENABLE
#define BSP_ESKF_OBS_FLOW_ENABLE         0
#endif
#ifndef BSP_ESKF_OBS_TOF_ENABLE
#define BSP_ESKF_OBS_TOF_ENABLE          0
#endif
#ifndef BSP_ESKF_OBS_UWB_ENABLE
#define BSP_ESKF_OBS_UWB_ENABLE          0
#endif
#ifndef BSP_ESKF_OBS_ODOM_NHC_ENABLE
#define BSP_ESKF_OBS_ODOM_NHC_ENABLE     0
#endif

/* 噪声参数沿用参考 ESKF 工程的默认量级，可按具体 IMU 数据手册和实测 Allan 方差调整。 */
#ifndef BSP_ESKF_ACCEL_NOISE_MPS2
#define BSP_ESKF_ACCEL_NOISE_MPS2        (0.75e-3f * 9.80665f)
#endif
#ifndef BSP_ESKF_GYRO_NOISE_RAD_S
#define BSP_ESKF_GYRO_NOISE_RAD_S        (0.285f * 0.01745329251994329577f)
#endif
#ifndef BSP_ESKF_ACCEL_BIAS_RW_MPS2
#define BSP_ESKF_ACCEL_BIAS_RW_MPS2      (0.75e-6f * 9.80665f)
#endif
#ifndef BSP_ESKF_GYRO_BIAS_RW_RAD_S
#define BSP_ESKF_GYRO_BIAS_RW_RAD_S      (0.285e-3f * 0.01745329251994329577f)
#endif
#ifndef BSP_ESKF_GRAVITY_NOISE_MPS2
#define BSP_ESKF_GRAVITY_NOISE_MPS2      1.0f
#endif
#ifndef BSP_ESKF_GRAVITY_GATE_MPS2
#define BSP_ESKF_GRAVITY_GATE_MPS2       (0.1f * 9.80665f)
#endif
#ifndef BSP_ESKF_GRAVITY_UPDATE_PERIOD_S
#define BSP_ESKF_GRAVITY_UPDATE_PERIOD_S 0.05f
#endif
#ifndef BSP_ESKF_GRAVITY_CHI_SQUARE
#define BSP_ESKF_GRAVITY_CHI_SQUARE      6.635f
#endif
#ifndef BSP_ESKF_ACCEL_INPUT_IS_GRAVITY
#define BSP_ESKF_ACCEL_INPUT_IS_GRAVITY  0
#endif

/* ============================================================
 * 外设时钟使能辅助宏
 * ============================================================ */

/* GPIO 时钟 */
#define BSP_GPIO_CLK_ENABLE(port) do { \
    if ((port) == GPIOA) __HAL_RCC_GPIOA_CLK_ENABLE(); \
    else if ((port) == GPIOB) __HAL_RCC_GPIOB_CLK_ENABLE(); \
    else if ((port) == GPIOC) __HAL_RCC_GPIOC_CLK_ENABLE(); \
    else if ((port) == GPIOD) __HAL_RCC_GPIOD_CLK_ENABLE(); \
    else if ((port) == GPIOE) __HAL_RCC_GPIOE_CLK_ENABLE(); \
    else if ((port) == GPIOF) __HAL_RCC_GPIOF_CLK_ENABLE(); \
    else if ((port) == GPIOG) __HAL_RCC_GPIOG_CLK_ENABLE(); \
    else if ((port) == GPIOH) __HAL_RCC_GPIOH_CLK_ENABLE(); \
} while (0)

/* UART 时钟 */
#define BSP_UART_CLK_ENABLE(instance) do { \
    if ((instance) == USART1) __HAL_RCC_USART1_CLK_ENABLE(); \
    else if ((instance) == USART2) __HAL_RCC_USART2_CLK_ENABLE(); \
    else if ((instance) == USART3) __HAL_RCC_USART3_CLK_ENABLE(); \
    else if ((instance) == UART4) __HAL_RCC_UART4_CLK_ENABLE(); \
    else if ((instance) == UART5) __HAL_RCC_UART5_CLK_ENABLE(); \
    else if ((instance) == USART6) __HAL_RCC_USART6_CLK_ENABLE(); \
} while (0)

/* DMA 时钟 */
#define BSP_DMA_CLK_ENABLE(dma) do { \
    if ((dma) == DMA1) __HAL_RCC_DMA1_CLK_ENABLE(); \
    else if ((dma) == DMA2) __HAL_RCC_DMA2_CLK_ENABLE(); \
} while (0)

/* TIM 时钟 */
#define BSP_TIM_CLK_ENABLE(instance) do { \
    if ((instance) == TIM1) __HAL_RCC_TIM1_CLK_ENABLE(); \
    else if ((instance) == TIM2) __HAL_RCC_TIM2_CLK_ENABLE(); \
    else if ((instance) == TIM3) __HAL_RCC_TIM3_CLK_ENABLE(); \
    else if ((instance) == TIM4) __HAL_RCC_TIM4_CLK_ENABLE(); \
    else if ((instance) == TIM5) __HAL_RCC_TIM5_CLK_ENABLE(); \
    else if ((instance) == TIM8) __HAL_RCC_TIM8_CLK_ENABLE(); \
    else if ((instance) == TIM9) __HAL_RCC_TIM9_CLK_ENABLE(); \
    else if ((instance) == TIM10) __HAL_RCC_TIM10_CLK_ENABLE(); \
    else if ((instance) == TIM11) __HAL_RCC_TIM11_CLK_ENABLE(); \
    else if ((instance) == TIM12) __HAL_RCC_TIM12_CLK_ENABLE(); \
    else if ((instance) == TIM13) __HAL_RCC_TIM13_CLK_ENABLE(); \
    else if ((instance) == TIM14) __HAL_RCC_TIM14_CLK_ENABLE(); \
} while (0)

/* ADC 时钟 */
#define BSP_ADC_CLK_ENABLE(instance) do { \
    if ((instance) == ADC1) __HAL_RCC_ADC1_CLK_ENABLE(); \
    else if ((instance) == ADC2) __HAL_RCC_ADC2_CLK_ENABLE(); \
    else if ((instance) == ADC3) __HAL_RCC_ADC3_CLK_ENABLE(); \
} while (0)

/* SPI 时钟 */
#define BSP_SPI_CLK_ENABLE(instance) do { \
    if ((instance) == SPI1) __HAL_RCC_SPI1_CLK_ENABLE(); \
    else if ((instance) == SPI2) __HAL_RCC_SPI2_CLK_ENABLE(); \
    else if ((instance) == SPI3) __HAL_RCC_SPI3_CLK_ENABLE(); \
} while (0)

/* I2C 时钟 */
#define BSP_I2C_CLK_ENABLE(instance) do { \
    if ((instance) == I2C1) __HAL_RCC_I2C1_CLK_ENABLE(); \
    else if ((instance) == I2C2) __HAL_RCC_I2C2_CLK_ENABLE(); \
    else if ((instance) == I2C3) __HAL_RCC_I2C3_CLK_ENABLE(); \
} while (0)

#endif /* BSP_BOARD_CONF_H */

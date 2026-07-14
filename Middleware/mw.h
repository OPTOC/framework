/**
 * @file mw.h
 * @brief Middleware 层 - 设备抽象接口
 * @details 承上启下：上层 APP 通过 Middleware 访问下层 BSP。
 *         Middleware 层本身是平台无关的，调用 BSP 在 platform/ 中实现。
 */
#ifndef MW_H
#define MW_H

#include "app.h"
#include "serial_manager.h"
#include "math/rotation.h"
#include <stdarg.h>

/* ============================================================
 * 抽象设备类型
 * ============================================================ */

/**
 * @brief 设备类型枚举
 */
typedef enum {
    MW_DEV_NONE = 0,
    MW_DEV_GPIO,       ///< GPIO 设备
    MW_DEV_UART,       ///< UART 设备
} mw_dev_type_t;

/**
 * @brief GPIO 电平状态
 */
typedef enum {
    MW_GPIO_LOW  = 0,
    MW_GPIO_HIGH = 1,
} mw_gpio_state_t;

/**
 * @brief 抽象设备句柄（不透明类型）
 * @details 上层 APP 只能通过句柄操作设备，不可见内部结构
 */
typedef struct mw_dev_s *mw_dev_t;

/**
 * @brief PWM 设备句柄（不透明类型）
 */
typedef struct mw_pwm_dev_s *mw_pwm_dev_t;

/**
 * @brief ADC 设备句柄（不透明类型）
 */
typedef struct mw_adc_dev_s *mw_adc_dev_t;

/* ============================================================
 * GPIO 设备操作
 * ============================================================ */

/**
 * @brief 读取 GPIO 电平
 * @param dev 设备句柄
 * @return 电平状态
 */
mw_gpio_state_t mw_gpio_read(mw_dev_t dev);

/**
 * @brief 写入 GPIO 电平
 * @param dev   设备句柄
 * @param state 电平状态
 */
void mw_gpio_write(mw_dev_t dev, mw_gpio_state_t state);

/**
 * @brief 翻转 GPIO 电平
 * @param dev 设备句柄
 */
void mw_gpio_toggle(mw_dev_t dev);

/* ============================================================
 * 设备获取接口（由平台实现）
 * ============================================================ */

/**
 * @brief 获取 LED 状态设备
 * @return LED 设备句柄
 */
mw_dev_t mw_get_led_status(void);

/**
 * @brief 获取错误 LED 设备
 * @return LED 设备句柄
 */
mw_dev_t mw_get_led_error(void);

/**
 * @brief 获取用户按键设备
 * @return 按键设备句柄
 */
mw_dev_t mw_get_btn_user(void);

/* ============================================================
 * UART 设备操作
 * ============================================================ */

/**
 * @brief 获取调试串口设备
 * @return UART 设备句柄
 */
mw_dev_t mw_get_uart_debug(void);

/**
 * @brief 获取 UART2 设备
 * @return UART 设备句柄
 */
mw_dev_t mw_get_uart2(void);

/**
 * @brief UART 发送字符串（阻塞）
 * @param dev   UART 设备句柄
 * @param str   字符串
 * @param len   字符串长度（不含终止符）
 * @return 成功返回 APP_OK
 */
app_ret_t mw_uart_send_string(mw_dev_t dev, const char *str, size_t len);

/**
 * @brief UART 发送字节
 * @param dev UART 设备句柄
 * @param ch  字节
 */
void mw_uart_send_char(mw_dev_t dev, char ch);

/**
 * @brief UART 阻塞/短超时接收原始字节
 * @param dev        UART 设备句柄
 * @param data       接收缓冲区
 * @param len        期望接收长度
 * @param timeout_ms 超时时间；传 0 可用于轮询式读取
 * @return APP_OK 表示收到数据；APP_NO_DATA 表示超时无数据；APP_ERR 表示错误
 */
app_ret_t mw_uart_receive(mw_dev_t dev, uint8_t *data, size_t len, uint32_t timeout_ms);

/**
 * @brief 按 SerialManager 协议配置查找 UART
 * @param protocol 协议类型，如 SERIAL_PROTOCOL_CRSF
 * @param instance 第几个匹配项，0 表示第一个
 * @return UART 设备句柄，未找到返回 NULL
 */
mw_dev_t mw_uart_find_serial(serial_protocol_t protocol, uint8_t instance);

/* ============================================================
 * 时间接口
 * ============================================================ */

/**
 * @brief 获取系统运行时间（毫秒）
 * @return 运行时间
 */
app_time_t mw_time_get_ms(void);

/**
 * @brief 获取系统运行时间（微秒）
 * @return 运行时间
 */
uint64_t mw_time_get_us(void);

/* ============================================================
 * PWM 设备操作
 * ============================================================ */

/**
 * @brief 获取电机 PWM 设备
 * @return PWM 设备句柄
 */
mw_pwm_dev_t mw_get_pwm_motor(void);

/**
 * @brief 获取舵机 PWM 设备
 * @return PWM 设备句柄
 */
mw_pwm_dev_t mw_get_pwm_servo(void);

/**
 * @brief 设置 PWM 占空比
 * @param dev   PWM 设备句柄
 * @param duty  占空比百分比（0~100）
 * @return 成功返回 APP_OK
 */
app_ret_t mw_pwm_set_duty(mw_pwm_dev_t dev, uint8_t duty);

/**
 * @brief 获取当前占空比
 * @param dev PWM 设备句柄
 * @return 占空比百分比（0~100）
 */
uint8_t mw_pwm_get_duty(mw_pwm_dev_t dev);

/* ============================================================
 * ADC 设备操作
 * ============================================================ */

/**
 * @brief 获取电池 ADC 设备
 * @return ADC 设备句柄
 */
mw_adc_dev_t mw_get_adc_battery(void);

/**
 * @brief 读取 ADC 单通道值
 * @param dev     ADC 设备句柄
 * @param channel 通道号（0~2）
 * @return 12 位 ADC 值（0~4095）
 */
uint16_t mw_adc_read_channel(mw_adc_dev_t dev, uint8_t channel);

/* ============================================================
 * IMU 设备操作
 * ============================================================ */

/**
 * @brief IMU 设备句柄（不透明）
 */
typedef struct imu_dev_s *mw_imu_dev_t;

/**
 * @brief 获取主 IMU 设备（当前为 ICM-42688）
 * @return IMU 设备句柄，未初始化返回 NULL
 */
mw_imu_dev_t mw_get_imu(void);

/**
 * @brief 读取 IMU 原始数据
 * @param dev  IMU 设备句柄
 * @param data 输出数据
 * @return APP_OK / APP_NO_DATA / APP_ERR
 */
app_ret_t mw_imu_read(mw_imu_dev_t dev, void *data);

/**
 * @brief 获取 IMU 设备类型字符串（如 "ICM-42688-P"）
 */
const char *mw_imu_get_type_name(mw_imu_dev_t dev);

/* ============================================================
 * 磁力计设备操作
 * ============================================================ */

/**
 * @brief 磁力计设备句柄（不透明）
 */
typedef struct mag_dev_s *mw_mag_dev_t;

/**
 * @brief 获取主磁力计设备（当前默认 QMC5883）
 * @return 磁力计设备句柄，未初始化返回 NULL
 */
mw_mag_dev_t mw_get_mag(void);

/**
 * @brief 读取磁力计数据
 * @param dev  磁力计设备句柄
 * @param data 输出数据，实际类型为 mag_data_t
 * @return APP_OK / APP_NO_DATA / APP_ERR
 */
app_ret_t mw_mag_read(mw_mag_dev_t dev, void *data);

/**
 * @brief 获取磁力计设备类型字符串
 */
const char *mw_mag_get_type_name(mw_mag_dev_t dev);

/**
 * @brief 设置磁力计物理坐标系到机体系的安装旋转
 * @param r 旋转枚举，越界值会被忽略
 */
void mw_mag_set_rotation(mw_rotation_t r);

/**
 * @brief 获取当前磁力计安装旋转
 */
mw_rotation_t mw_mag_get_rotation(void);

/* ============================================================
 * 气压计设备操作
 * ============================================================ */

/**
 * @brief 气压计设备句柄（不透明）
 */
typedef struct baro_dev_s *mw_baro_dev_t;

/**
 * @brief 获取主气压计设备（当前默认 SPL06）
 * @return 气压计设备句柄，未初始化返回 NULL
 */
mw_baro_dev_t mw_get_baro(void);

/**
 * @brief 读取气压计数据
 * @param dev  气压计设备句柄
 * @param data 输出数据，实际类型为 baro_data_t（气压 Pa / 温度 ℃ / 海拔 m）
 * @return APP_OK / APP_NO_DATA / APP_ERR
 */
app_ret_t mw_baro_read(mw_baro_dev_t dev, void *data);

/**
 * @brief 获取气压计设备类型字符串
 */
const char *mw_baro_get_type_name(mw_baro_dev_t dev);

/* ============================================================
 * 姿态解算服务（基于 Mahony 互补滤波，支持 6 轴 IMU / 9 轴 IMU+MAG）
 * ============================================================ */

#include "attitude.h"   /* 引入 mw_attitude_* 声明，方便 APP 一处 include */

/* ============================================================
 * Flash 参数缓存存储
 * ============================================================ */

#include "param.h"      /* 引入 mw_param_* 声明，APP 一处 include 即可 */

/* ============================================================
 * printf 重定向配置
 * ============================================================ */

/**
 * @brief printf 输出设备选择
 *
 * 可选值:
 *   MW_PRINTF_UART1 - 使用 UART1 (PA9/PA10)
 *   MW_PRINTF_UART2 - 使用 UART2 (PA2/PA3)
 *   MW_PRINTF_NONE  - 禁用 printf 重定向
 */
#ifndef MW_PRINTF_UART
#define MW_PRINTF_UART  MW_PRINTF_UART2  /* 默认使用 UART2 */
#endif

#define MW_PRINTF_UART1  1
#define MW_PRINTF_UART2  2
#define MW_PRINTF_NONE   0

/**
 * @brief printf 风格函数
 * @param fmt 格式化字符串
 * @return 输出的字符数
 */
int mw_printf(const char *fmt, ...);

/* ============================================================
 * Middleware 层初始化
 * ============================================================ */

/**
 * @brief Middleware 层初始化
 * @details 由 BSP 层在 bsp_board_init() 后调用，填充设备映射
 */
void mw_init(void);

#endif /* MW_H */

/**
 * @file mw_stm32.c
 * @brief Middleware 层 STM32 平台入口
 * @details 承上启下：按正确顺序调用各驱动平台初始化函数
 */
#include "mw.h"
#include "mw_gpio_stm32.h"
#include "mw_uart_stm32.h"
#include "mw_time_stm32.h"
#include "mw_pwm_stm32.h"
#include "mw_adc_stm32.h"
#include "mw_spi_stm32.h"
#include "mw_i2c_stm32.h"
#include "mw_imu_stm32.h"
#include "mw_mag_stm32.h"
#include "mw_log_port.h"
#include "attitude.h"
#include "param.h"
#include "debug.h"

/* ============================================================
 * Middleware 初始化入口
 * ============================================================ */

void mw_init(void)
{
    mw_gpio_stm32_init();
    mw_uart_stm32_init(MW_PRINTF_UART == MW_PRINTF_UART1 ? 1 : 2);
    mw_pwm_stm32_init();
    mw_adc_stm32_init();
    mw_time_stm32_init();
    /* SPI 与 IMU 必须在 SPI 总线（BSP 层）就绪后才能 init */
    mw_spi_stm32_init();
    /* I2C 传感器总线用于磁力计等低速传感器。 */
    mw_i2c_stm32_init();
    mw_imu_stm32_init();
    mw_mag_stm32_init();
    /* 姿态服务纯算法，平台无关；放到 mw_init 里统一初始化 */
    mw_attitude_init();

    /* 参数管理器：纯算法，初始化注册表，业务后续 mw_param_register() */
    mw_param_init();

    /* 通用日志系统：注册非阻塞输出后端（环形缓冲 + drain 任务）
     * drain 任务由 freertos.c 以最低优先级创建。 */
    mw_log_port_init();
}

/* ============================================================
 * 设备获取接口转发
 * ============================================================ */

mw_dev_t mw_get_led_status(void)
{
    return mw_gpio_get_led_status();
}

mw_dev_t mw_get_led_error(void)
{
    return mw_gpio_get_led_error();
}

mw_dev_t mw_get_btn_user(void)
{
    return mw_gpio_get_btn_user();
}

mw_dev_t mw_get_uart_debug(void)
{
    return mw_uart_get_debug();
}

mw_dev_t mw_get_uart2(void)
{
    return mw_uart_get_uart2();
}

/* ============================================================
 * PWM 设备获取
 * ============================================================ */

mw_pwm_dev_t mw_get_pwm_motor(void)
{
    return mw_pwm_get_motor();
}

mw_pwm_dev_t mw_get_pwm_servo(void)
{
    return mw_pwm_get_servo();
}

/* ============================================================
 * ADC 设备获取
 * ============================================================ */

mw_adc_dev_t mw_get_adc_battery(void)
{
    return mw_adc_get_battery();
}

/* ============================================================
 * IMU 设备获取（转发到 mw_imu_stm32）
 * ============================================================ */

mw_imu_dev_t mw_get_imu(void)
{
    return mw_imu_get_dev_internal();
}

/* ============================================================
 * 磁力计设备获取（转发到 mw_mag_stm32）
 * ============================================================ */

mw_mag_dev_t mw_get_mag(void)
{
    return mw_mag_get_dev_internal();
}

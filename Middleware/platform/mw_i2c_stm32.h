/**
 * @file mw_i2c_stm32.h
 * @brief Middleware 层 I2C 平台抽象接口
 * @details 为 device 层传感器驱动提供不依赖 BSP API 的 I2C 访问口。
 */
#ifndef MW_I2C_STM32_H
#define MW_I2C_STM32_H

#include "app.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief I2C 总线抽象句柄
 * @details 内部封装 bsp_i2c_dev，device 层不直接接触 BSP。
 *          设备驱动统一传入数据手册上的 7-bit 地址，平台层负责适配 STM32 HAL。
 */
typedef struct mw_i2c_dev_s *mw_i2c_dev_t;

/**
 * @brief 获取主传感器 I2C 总线
 * @return I2C 设备句柄，未初始化返回 NULL
 */
mw_i2c_dev_t mw_i2c_get_sensor(void);

/**
 * @brief 获取备用 I2C 总线
 */
mw_i2c_dev_t mw_i2c_get_aux(void);

/**
 * @brief I2C 从设备应答检测
 * @param dev        I2C 总线句柄
 * @param addr_7bit  7-bit 从设备地址，例如 QMC5883 为 0x0D
 * @param trials     尝试次数
 * @param timeout_ms 单次超时
 * @return APP_OK 表示设备有 ACK；APP_NO_DATA 表示忙/超时；APP_ERR 表示参数或底层错误。
 */
app_ret_t mw_i2c_is_ready(mw_i2c_dev_t dev, uint8_t addr_7bit,
                          uint32_t trials, uint32_t timeout_ms);

/**
 * @brief 写 I2C 从设备寄存器
 * @param reg_size 寄存器地址长度，常见传感器为 1
 * @note 当前封装保持阻塞式访问，后续如需要 DMA/异步传输，可在平台层扩展而不影响后端驱动。
 */
app_ret_t mw_i2c_mem_write(mw_i2c_dev_t dev, uint8_t addr_7bit,
                           uint16_t reg, uint8_t reg_size,
                           const uint8_t *data, size_t len,
                           uint32_t timeout_ms);

/**
 * @brief 读 I2C 从设备寄存器
 * @note len 可以大于 1，用于一次读取连续寄存器，例如 QMC5883 的三轴数据。
 */
app_ret_t mw_i2c_mem_read(mw_i2c_dev_t dev, uint8_t addr_7bit,
                          uint16_t reg, uint8_t reg_size,
                          uint8_t *data, size_t len,
                          uint32_t timeout_ms);

/**
 * @brief 毫秒延时，供低速传感器初始化时使用
 */
void mw_i2c_delay_ms(uint32_t ms);

/**
 * @brief I2C 平台层初始化，在 mw_init() 中调用
 */
void mw_i2c_stm32_init(void);

#ifdef __cplusplus
}
#endif

#endif /* MW_I2C_STM32_H */

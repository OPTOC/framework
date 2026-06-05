/**
 * @file bsp_pwm.h
 * @brief BSP PWM 层接口
 * @details 提供 PWM 输出（定时器封装）、输入捕获功能
 */
#ifndef BSP_PWM_H
#define BSP_PWM_H

#include "bsp_ret.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_tim.h"
#include <stddef.h>
#include <stdint.h>

/* ============================================================
 * 类型定义
 * ============================================================ */

/**
 * @brief PWM 通道
 */
typedef enum {
    BSP_PWM_CH1 = 0,  ///< 通道 1
    BSP_PWM_CH2,       ///< 通道 2
    BSP_PWM_CH3,       ///< 通道 3
    BSP_PWM_CH4,       ///< 通道 4
} bsp_pwm_channel_t;

/**
 * @brief PWM 模式
 */
typedef enum {
    BSP_PWM_MODE_PWM1 = 0,  ///< PWM 模式 1
    BSP_PWM_MODE_PWM2,       ///< PWM 模式 2
} bsp_pwm_mode_t;

/**
 * @brief PWM 极性
 */
typedef enum {
    BSP_PWM_POLARITY_NORMAL   = 0,  ///< 正常极性
    BSP_PWM_POLARITY_INVERTED,       ///< 反极性
} bsp_pwm_polarity_t;

/**
 * @brief PWM 配置参数
 */
typedef struct {
    TIM_TypeDef         *instance;      ///< 定时器外设基地址
    uint32_t             frequency;     ///< PWM 频率（Hz）
    uint32_t             resolution;    ///< 计数器分辨率（决定占空比精度）
    bsp_pwm_channel_t    channel;       ///< 使用的通道
    bsp_pwm_polarity_t  polarity;       ///< 极性
} bsp_pwm_config_t;

/**
 * @brief PWM 输入捕获回调函数类型
 * @param channel  通道号
 * @param period   周期（计数）
 * @param duty     高电平宽度（计数）
 * @param arg      用户参数
 */
typedef void (*bsp_pwm_capture_callback_t)(bsp_pwm_channel_t channel,
                                          uint32_t period,
                                          uint32_t duty,
                                          void *arg);

/**
 * @brief PWM 设备句柄（不透明类型）
 */
typedef struct bsp_pwm_dev_s *bsp_pwm_dev;

/* ============================================================
 * 函数接口
 * ============================================================ */

/**
 * @brief 初始化 PWM 设备
 * @param config PWM 配置参数
 * @return 成功返回设备句柄，失败返回 NULL
 */
bsp_pwm_dev bsp_pwm_init(const bsp_pwm_config_t *config);

/**
 * @brief 去初始化 PWM 设备
 * @param dev PWM 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_pwm_deinit(bsp_pwm_dev dev);

/**
 * @brief 设置占空比
 * @param dev   PWM 设备句柄
 * @param duty  占空比（0 ~ resolution），0=0%，resolution=100%
 * @return 操作结果
 */
bsp_ret_t bsp_pwm_set_duty(bsp_pwm_dev dev, uint32_t duty);

/**
 * @brief 获取当前占空比
 * @param dev PWM 设备句柄
 * @return 当前占空比值（0 ~ resolution）
 */
uint32_t bsp_pwm_get_duty(bsp_pwm_dev dev);

/**
 * @brief 设置 PWM 频率（仅影响 ARR，不改变其他参数）
 * @param dev       PWM 设备句柄
 * @param frequency 频率（Hz）
 * @return 操作结果
 */
bsp_ret_t bsp_pwm_set_frequency(bsp_pwm_dev dev, uint32_t frequency);

/**
 * @brief 获取 PWM 频率
 * @param dev PWM 设备句柄
 * @return 频率（Hz）
 */
uint32_t bsp_pwm_get_frequency(bsp_pwm_dev dev);

/**
 * @brief 启动 PWM 输出
 * @param dev PWM 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_pwm_start(bsp_pwm_dev dev);

/**
 * @brief 停止 PWM 输出
 * @param dev PWM 设备句柄
 * @return 操作结果
 */
bsp_ret_t bsp_pwm_stop(bsp_pwm_dev dev);

/**
 * @brief 注册输入捕获回调
 * @param dev      PWM 设备句柄
 * @param callback 回调函数
 * @param arg      用户参数
 * @return 操作结果
 */
bsp_ret_t bsp_pwm_register_capture_callback(bsp_pwm_dev dev,
                                           bsp_pwm_capture_callback_t callback,
                                           void *arg);

/**
 * @brief 获取定时器 HAL 句柄（用于外部 DMA 配置）
 * @param dev PWM 设备句柄
 * @return TIM_HandleTypeDef 指针
 */
TIM_HandleTypeDef *bsp_pwm_get_timer_handle(bsp_pwm_dev dev);

/**
 * @brief 获取定时器外设基地址
/**
 * @brief 在已初始化的定时器上添加一个 PWM 通道
 * @details 用于在同一个 TIM 上配置多个通道，避免重复初始化 TIM
 *          （HAL 的 HAL_TIM_PWM_Init 不能对同一 TIM 多次调用）
 * @param existing_dev  已存在的 PWM 设备（必须与 new_dev 同 TIM）
 * @param channel       要添加的通道
 * @param polarity      通道极性
 * @return 新通道的设备句柄，失败返回 NULL
 */
bsp_pwm_dev bsp_pwm_add_channel(bsp_pwm_dev existing_dev,
                                bsp_pwm_channel_t channel,
                                bsp_pwm_polarity_t polarity);

/**
 * @brief 获取定时器外设基地址
 * @param dev PWM 设备句柄
 * @return TIM_TypeDef 指针
 */
TIM_TypeDef *bsp_pwm_get_instance(bsp_pwm_dev dev);

/* ============================================================
 * 便捷宏
 * ============================================================ */

/**
 * @brief 转换为占空比百分比（0.01% 精度）
 * @param duty    占空比值
 * @param res     分辨率
 * @return 百分比值（0~10000 对应 0.00%~100.00%）
 */
#define BSP_PWM_DUTY_TO_PERCENT(duty, res)  (((duty) * 10000) / (res))

/**
 * @brief 从百分比转换为占空比值
 * @param percent 百分比值（0~10000）
 * @param res     分辨率
 * @return 占空比值
 */
#define BSP_PWM_PERCENT_TO_DUTY(percent, res)  (((percent) * (res)) / 10000)

#endif /* BSP_PWM_H */
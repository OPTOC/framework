/**
 * @file bsp_board_conf.h
 * @brief 板级配置文件 - 引脚映射表和板级配置宏
 * @details 跨芯片迁移仅需修改此文件
 */
#ifndef BSP_BOARD_CONF_H
#define BSP_BOARD_CONF_H

#include "stm32f4xx_hal.h"

/* ============================================================
 * GPIO 引脚定义
 * ============================================================ */

/* LED 引脚 */
#define BSP_LED_STATUS_PORT    GPIOA
#define BSP_LED_STATUS_PIN     GPIO_PIN_13
#define BSP_LED_ERROR_PORT     GPIOA
#define BSP_LED_ERROR_PIN      GPIO_PIN_14

/* 按键引脚 */
#define BSP_BTN_USER_PORT      GPIOB
#define BSP_BTN_USER_PIN       GPIO_PIN_0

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
 * SPI 外设定义 (预留)
 * ============================================================ */

/* ============================================================
 * I2C 外设定义 (预留)
 * ============================================================ */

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

/* ============================================================
 * 系统时钟配置
 * ============================================================ */

#define BSP_HSE_VALUE           8000000U   /* 8MHz 外部晶振 */
#define BSP_SYSCLK_FREQ         168000000U /* 168MHz 系统时钟 */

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

#endif /* BSP_BOARD_CONF_H */

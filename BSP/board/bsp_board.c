/**
 * @file bsp_board.c
 * @brief BSP 板级初始化入口
 * @details 按正确顺序调用各驱动板级初始化函数
 */
#include "bsp_board.h"
#include "bsp_board_conf.h"
#include "bsp_gpio_board.h"
#include "bsp_uart_board.h"
#include <stdio.h>

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 系统时钟初始化
 */
static void bsp_clock_init(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* 配置 PLL - 使用 HSE */
    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState            = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM            = 4;      /* 8MHz / 4 = 2MHz */
    RCC_OscInitStruct.PLL.PLLN            = 168;    /* 2MHz * 168 = 336MHz */
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV2;  /* 336MHz / 2 = 168MHz */
    RCC_OscInitStruct.PLL.PLLQ            = 7;      /* USB 48MHz */

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        while (1) { __NOP(); }
    }

    /* 配置 AHB/APB 总线 */
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK  | RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource  = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;   /* 168MHz */
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;    /* 42MHz */
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;    /* 84MHz */

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        while (1) { __NOP(); }
    }
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

bsp_ret_t bsp_board_init(void)
{
    /* 1. 系统时钟 */
    bsp_clock_init();

    /* 2. GPIO 时钟由 bsp_gpio_init 自动使能 */

    /* 3. DMA 时钟 */
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* 4. GPIO 设备初始化 */
    if (bsp_gpio_board_init() != BSP_OK) {
        return BSP_ERR;
    }

    /* 5. UART 设备初始化 */
    if (bsp_uart_board_init() != BSP_OK) {
        return BSP_ERR;
    }

    return BSP_OK;
}
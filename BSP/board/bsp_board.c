/**
 * @file bsp_board.c
 * @brief BSP 板级初始化实现
 * @details 板级初始化入口和设备创建
 */
#include "bsp_board.h"
#include "bsp_board_conf.h"
#include <stdio.h>

/* ============================================================
 * 板级设备定义
 * ============================================================ */

/* LED 设备 */
bsp_gpio_dev led_status_dev = NULL;
bsp_gpio_dev led_error_dev = NULL;

/* 按键设备 */
bsp_gpio_dev btn_user_dev = NULL;

/* 调试串口设备 */
bsp_uart_dev uart_debug_dev = NULL;

/* UART2 设备 */
bsp_uart_dev uart2_dev = NULL;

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

/**
 * @brief GPIO 初始化
 */
static bsp_ret_t bsp_gpio_init_board(void)
{
    /* 初始化 LED */
    bsp_gpio_config_t led_config = {
        .port   = BSP_LED_STATUS_PORT,
        .pin    = BSP_LED_STATUS_PIN,
        .mode   = BSP_GPIO_MODE_OUT_PP,
        .speed  = BSP_GPIO_SPEED_MEDIUM,
    };
    led_status_dev = bsp_gpio_init(&led_config);
    if (led_status_dev == NULL) {
        return BSP_ERR;
    }

    led_config.port = BSP_LED_ERROR_PORT;
    led_config.pin  = BSP_LED_ERROR_PIN;
    led_error_dev = bsp_gpio_init(&led_config);
    if (led_error_dev == NULL) {
        return BSP_ERR;
    }

    /* 初始化按键 */
    bsp_gpio_config_t btn_config = {
        .port   = BSP_BTN_USER_PORT,
        .pin    = BSP_BTN_USER_PIN,
        .mode   = BSP_GPIO_MODE_IN_PULLUP,
        .speed  = BSP_GPIO_SPEED_LOW,
    };
    btn_user_dev = bsp_gpio_init(&btn_config);
    if (btn_user_dev == NULL) {
        return BSP_ERR;
    }

    return BSP_OK;
}

/**
 * @brief UART 初始化
 */
static bsp_ret_t bsp_uart_init_board(void)
{
    /* 配置调试串口 UART1 */
    bsp_uart_config_t uart_config = {
        .instance       = BSP_UART_DEBUG,
        .baudrate      = 115200,
        .word_length   = BSP_UART_WORDLENGTH_8B,
        .stop_bits     = BSP_UART_STOPBITS_1,
        .parity        = BSP_UART_PARITY_NONE,
        .tx_mode       = BSP_UART_MODE_BLOCKING,
        .rx_mode       = BSP_UART_MODE_BLOCKING,
        .tx_dma_stream = NULL,
        .tx_dma_channel = 0,
        .rx_dma_stream = NULL,
        .rx_dma_channel = 0,
    };
    uart_debug_dev = bsp_uart_init(&uart_config);
    if (uart_debug_dev == NULL) {
        return BSP_ERR;
    }

    /* 配置 UART2 */
    uart_config.instance = BSP_UART2;
    uart2_dev = bsp_uart_init(&uart_config);
    if (uart2_dev == NULL) {
        return BSP_ERR;
    }

    return BSP_OK;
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
    if (bsp_gpio_init_board() != BSP_OK) {
        return BSP_ERR;
    }

    /* 5. UART 设备初始化 */
    if (bsp_uart_init_board() != BSP_OK) {
        return BSP_ERR;
    }

    return BSP_OK;
}

bsp_uart_dev bsp_board_get_debug_uart(void)
{
    return uart_debug_dev;
}

bsp_uart_dev bsp_board_get_uart2(void)
{
    return uart2_dev;
}

bsp_gpio_dev bsp_board_get_led_status(void)
{
    return led_status_dev;
}

bsp_gpio_dev bsp_board_get_led_error(void)
{
    return led_error_dev;
}

bsp_gpio_dev bsp_board_get_btn_user(void)
{
    return btn_user_dev;
}

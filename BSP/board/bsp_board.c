/**
 * @file bsp_board.c
 * @brief BSP 板级初始化入口
 * @details 按正确顺序调用各驱动板级初始化函数
 */
#include "bsp_board.h"
#include "bsp_board_conf.h"
#include "bsp_gpio_board.h"
#include "bsp_uart_board.h"
#include "bsp_pwm_board.h"
#include "bsp_adc_board.h"

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

bsp_ret_t bsp_board_init(void)
{
    /* 注意：系统时钟已在 main.c 的 SystemClock_Config() 中配置，
     * 此处不再重复配置 PLL，避免时钟不稳定 */

    /* 1. DMA 时钟 */
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* 2. GPIO 设备初始化 */
    if (bsp_gpio_board_init() != BSP_OK) {
        return BSP_ERR;
    }

    /* 3. UART 设备初始化 */
    if (bsp_uart_board_init() != BSP_OK) {
        return BSP_ERR;
    }

    /* 4. PWM 设备初始化 */
    if (bsp_pwm_board_init() != BSP_OK) {
        return BSP_ERR;
    }

    /* 5. ADC 设备初始化 */
    if (bsp_adc_board_init() != BSP_OK) {
        return BSP_ERR;
    }

    return BSP_OK;
}
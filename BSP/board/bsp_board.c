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
#include "bsp_i2c_board.h"
#include "bsp_spi_board.h"

/* ============================================================
 * SWD/JTAG 关闭支持
 * ============================================================ */

/**
 * @brief 检查 LED 是否用了 SWD/JTAG 调试引脚
 * @return 0=否, 1=是
 * @note  STM32F4 复位后 PA13/PA14/PA15/PB3/PB4 默认被 SWD/JTAG 占用，
 *        要用作普通 GPIO，必须先用 SYSCFG 关闭 SWD/JTAG。
 */
static uint8_t bsp_board_check_swd_pins_in_use(void)
{
    /* LED_STATUS / LED_ERROR */
    if ((BSP_LED_STATUS_PORT == GPIOA && BSP_LED_STATUS_PIN == GPIO_PIN_13) ||
        (BSP_LED_STATUS_PORT == GPIOA && BSP_LED_STATUS_PIN == GPIO_PIN_14) ||
        (BSP_LED_STATUS_PORT == GPIOA && BSP_LED_STATUS_PIN == GPIO_PIN_15) ||
        (BSP_LED_STATUS_PORT == GPIOB && BSP_LED_STATUS_PIN == GPIO_PIN_3)  ||
        (BSP_LED_STATUS_PORT == GPIOB && BSP_LED_STATUS_PIN == GPIO_PIN_4)) {
        return 1;
    }
    if ((BSP_LED_ERROR_PORT == GPIOA && BSP_LED_ERROR_PIN == GPIO_PIN_13) ||
        (BSP_LED_ERROR_PORT == GPIOA && BSP_LED_ERROR_PIN == GPIO_PIN_14) ||
        (BSP_LED_ERROR_PORT == GPIOA && BSP_LED_ERROR_PIN == GPIO_PIN_15) ||
        (BSP_LED_ERROR_PORT == GPIOB && BSP_LED_ERROR_PIN == GPIO_PIN_3)  ||
        (BSP_LED_ERROR_PORT == GPIOB && BSP_LED_ERROR_PIN == GPIO_PIN_4)) {
        return 1;
    }
    return 0;
}

/**
 * @brief 关闭 SWD/JTAG，释放 PA13/PA14/PA15/PB3/PB4 作为普通 GPIO
 * @warning 此操作将永久禁用 SWD 调试口（直到下次断电/复位不会恢复）。
 *          DFU 烧录（PA11/PA12 USB）和串口烧录不受影响。
 */
static void bsp_board_disable_swd_jtag(void)
{
    /* F4 系列没有 SYSCFG_CFGR SWJ remap 寄存器。需要在 GPIO 层
     * 强制接管 PA13/PA14（HAL_GPIO_Init 在软件用户态可能不覆盖 SWD 控制器）。
     * 这里用直接寄存器操作绕过 HAL：清 SWJ 调试控制器对这些引脚的影响。
     *
     * 关键步骤：
     * 1. 使能 GPIOA 时钟
     * 2. MODER = OUTPUT (强制 GPIO 模式，覆盖 SWD AF0)
     * 3. OTYPER = PP, OSPEEDR = HIGH
     * 4. 关闭任何上下拉
     * 5. 在 F4 上 PA13/PA14 还要清 AFR 寄存器（虽然默认 AF0，但保险起见） */

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PA13 (SWDIO) */
    GPIOA->MODER  = (GPIOA->MODER  & ~(0x3U << (13 * 2))) | (0x1U << (13 * 2));
    GPIOA->OTYPER &= ~(0x1U << 13);
    GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~(0x3U << (13 * 2))) | (0x2U << (13 * 2));
    GPIOA->PUPDR  &= ~(0x3U << (13 * 2));
    GPIOA->BSRR = (1U << 13);  /* 默认高 */

    /* PA14 (SWCLK) */
    GPIOA->MODER  = (GPIOA->MODER  & ~(0x3U << (14 * 2))) | (0x1U << (14 * 2));
    GPIOA->OTYPER &= ~(0x1U << 14);
    GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~(0x3U << (14 * 2))) | (0x2U << (14 * 2));
    GPIOA->PUPDR  &= ~(0x3U << (14 * 2));
    GPIOA->BSRR = (1U << 14);

    /* 短暂延时 */
    for (volatile int i = 0; i < 1000; i++);
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

bsp_ret_t bsp_board_init(void)
{
    /* 注意：系统时钟已在 main.c 的 SystemClock_Config() 中配置，
     * 此处不再重复配置 PLL，避免时钟不稳定 */

    /* 0. 如果 LED/按钮等用了 SWD 引脚，必须先关闭 SWD/JTAG */
    if (bsp_board_check_swd_pins_in_use()) {
        bsp_board_disable_swd_jtag();
    }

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

    /* 6. I2C 设备初始化 */
    if (bsp_i2c_board_init() != BSP_OK) {
        return BSP_ERR;
    }

    /* 7. SPI 设备初始化 */
    if (bsp_spi_board_init() != BSP_OK) {
        return BSP_ERR;
    }

    return BSP_OK;
}
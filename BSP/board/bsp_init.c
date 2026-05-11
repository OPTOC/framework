/**
 * @file bsp_init.c
 * @brief 板级初始化实现
 * @note  统一初始化所有板级外设
 */

/* Includes ------------------------------------------------------------------*/
#include "bsp_init.h"
#include "bsp_led.h"
#include "bsp_key.h"

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  板级初始化总入口
 * @note  调用各外设初始化函数，初始化顺序按依赖关系排列
 * @retval None
 */
void bsp_board_init(void)
{
    /* LED 平台初始化（注册硬件操作） */
    bsp_led_stm32_init();

    /* 按键平台初始化（注册硬件操作） */
    bsp_key_stm32_init();
}

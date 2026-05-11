/**
 * @file bsp_init.h
 * @brief 板级初始化头文件
 * @note  统一入口，初始化所有 BSP 外设
 */

#ifndef __BSP_INIT_H__
#define __BSP_INIT_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  板级初始化总入口
 * @note  在 main() 的 HAL_Init() 之后、系统时钟配置之后调用
 *        初始化所有板级外设（GPIO、LED 等）
 * @retval None
 */
void bsp_board_init(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_INIT_H__ */
/**
 * @file app_key_task.h
 * @brief App 层按键任务头文件
 */

#ifndef __APP_KEY_TASK_H__
#define __APP_KEY_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "bsp_key.h"

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  启动按键任务
 * @note  注册 key_sys 事件回调，响应按键事件驱动 LED
 * @retval None
 */
void app_key_task_start(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_KEY_TASK_H__ */
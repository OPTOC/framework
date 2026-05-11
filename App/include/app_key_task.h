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

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  启动按键任务
 * @note  创建 FreeRTOS Task，轮询按键，按下时 toggle LED1
 * @retval None
 */
void app_key_task_start(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_KEY_TASK_H__ */

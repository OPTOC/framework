/**
 * @file app_led_task.h
 * @brief App 层 LED 任务头文件
 */

#ifndef __APP_LED_TASK_H__
#define __APP_LED_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  启动 LED 闪烁任务
 * @note  创建 FreeRTOS Task，每 500ms toggle LED1
 * @retval None
 */
void app_led_task_start(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_LED_TASK_H__ */
/**
 * @file app_led_task.c
 * @brief App 层 LED 闪烁任务
 * @note  FreeRTOS Task，通过 Middleware 层操作 LED
 */

#include "app_led_task.h"
#include "led_dev.h"
#include "cmsis_os.h"
#include <stdio.h>

/* Private variables --------------------------------------------------------*/

/**
 * @brief LED1 设备句柄
 * @note  由 Middleware 层创建
 */
static LedDevice *s_led1_dev = NULL;
static LedDevice *s_led2_dev = NULL;
static LedDevice *s_led3_dev = NULL;
/* Private function prototypes -----------------------------------------------*/

static void app_led_task_entry(void *argument);

/* Exported functions --------------------------------------------------------*/

void app_led_task_start(void)
{
    /* 通过 Middleware 层创建 LED 设备 */
    s_led1_dev = led_create(BSP_LED_1);
    s_led2_dev = led_create(BSP_LED_2);
    s_led3_dev = led_create(BSP_LED_3);
    if (s_led1_dev == NULL || s_led2_dev == NULL || s_led3_dev == NULL) {
        /* 创建失败，不创建任务 */
        return;
    }

    /* 初始化 LED */
    // led_init(s_led1_dev);
    led_init(s_led2_dev);
    led_init(s_led3_dev);

    /* 创建 FreeRTOS Task（静态内存方式） */
    static StackType_t led_task_stack[128];
    static StaticTask_t led_task_buffer;
    osThreadAttr_t attr = {
        .name = "LedTask",
        .stack_mem = led_task_stack,
        .stack_size = sizeof(led_task_stack),
        .cb_mem = &led_task_buffer,
        .cb_size = sizeof(StaticTask_t),
        .priority = osPriorityNormal,
    };
    osThreadNew(app_led_task_entry, NULL, &attr);
}

/* Private functions --------------------------------------------------------*/

static void app_led_task_entry(void *argument)
{
    (void)argument;
    led_set_duty(s_led3_dev, 50);  /* LED3 设置为 50% 占空比，自动启动 PWM */
    while (1) {
        /* 通过 Middleware 层 toggle LED */
        // led_toggle(s_led1_dev);
        // led_toggle(s_led2_dev);
        // led_toggle(s_led3_dev);
        printf("[LED Task] Tick=%lu\r\n", osKernelGetTickCount());
        osDelay(1000);  /* 1000ms */
    }
}

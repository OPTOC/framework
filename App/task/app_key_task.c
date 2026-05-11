/**
 * @file app_key_task.c
 * @brief App 层按键任务
 * @note  FreeRTOS Task，轮询读取按键，支持软件消抖，按下时 toggle LED1
 */

#include "app_key_task.h"
#include "key_dev.h"
#include "led_dev.h"
#include "cmsis_os.h"

/* Private defines -----------------------------------------------------------*/

#define KEY_DEBOUNCE_COUNT  3   /* 连续 N 次相同状态才认 */

#define APP_KEY_TASK_DELAY   10  /* 轮询间隔 ms */

/* Private variables --------------------------------------------------------*/

/**
 * @brief 按键设备句柄
 */
static KeyDevice *s_key_dev = NULL;

/**
 * @brief LED1 设备句柄
 */
static LedDevice *s_led1_dev = NULL;

/* Private function prototypes -----------------------------------------------*/

static void app_key_task_entry(void *argument);

/* Exported functions --------------------------------------------------------*/

void app_key_task_start(void)
{
    s_key_dev = key_create(BSP_KEY_1);
    s_led1_dev = led_create(BSP_LED_1);

    if (s_key_dev == NULL || s_led1_dev == NULL) {
        return;
    }

    /* 创建 FreeRTOS Task（静态内存方式） */
    static StackType_t key_task_stack[128];
    static StaticTask_t key_task_buffer;
    osThreadAttr_t attr = {
        .name = "KeyTask",
        .stack_mem = key_task_stack,
        .stack_size = sizeof(key_task_stack),
        .cb_mem = &key_task_buffer,
        .cb_size = sizeof(StaticTask_t),
        .priority = osPriorityNormal,
    };
    osThreadNew(app_key_task_entry, NULL, &attr);
}

/* Private functions --------------------------------------------------------*/

static void app_key_task_entry(void *argument)
{
    (void)argument;

    BspKeyState last_state = BSP_KEY_RELEASE;
    uint8_t debounce_count = 0;

    while (1) {
        BspKeyState raw_state = key_read(s_key_dev);

        if (raw_state == last_state) {
            debounce_count++;
            if (debounce_count >= KEY_DEBOUNCE_COUNT) {
                /* 消抖完成，状态稳定 */
                if (raw_state == BSP_KEY_PRESS) {
                    led_toggle(s_led1_dev);  /* 按下时 toggle LED1 */
                }
            }
        } else {
            /* 状态变化，重新计数 */
            last_state = raw_state;
            debounce_count = 1;
        }

        osDelay(APP_KEY_TASK_DELAY);
    }
}

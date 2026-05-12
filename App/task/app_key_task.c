/**
 * @file app_key_task.c
 * @brief App 层按键任务
 * @note  FreeRTOS Task，监听 key_sys 事件回调，按键事件驱动 LED
 */

#include "app_key_task.h"
#include "led_dev.h"
#include "key_dev.h"
#include "key_sys.h"
#include "cmsis_os.h"
#include <stdio.h>

/* Private variables --------------------------------------------------------*/

/**
 * @brief LED1 设备句柄
 */
static LedDevice *s_led1_dev = NULL;

static LedDevice *s_led3_dev = NULL;

/* Private function prototypes -----------------------------------------------*/

static void app_key_task_entry(void *argument);
static void app_key_event_handler(uint8_t key_id, key_event_t event, void *user_data);

/* Exported functions --------------------------------------------------------*/

void app_key_task_start(void)
{
    s_led1_dev = led_create(BSP_LED_1);
    s_led3_dev = led_create(BSP_LED_3);

    if (s_led1_dev == NULL || s_led3_dev == NULL) {
        return;
    }

    /* 注册 key_sys 全局回调（也可逐按键注册） */
    for (BspKeyNum key = BSP_KEY_1; key < BSP_KEY_MAX; key++) {
        key_set_event_callback((uint8_t)key, app_key_event_handler, NULL);
    }

    /* 创建 FreeRTOS Task（静态内存方式） */
    static StackType_t key_task_stack[256];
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

/**
 * @brief  按键任务入口（定期调用 key_system_scan）
 */
static void app_key_task_entry(void *argument)
{
    (void)argument;
    while (1) {
        key_system_scan();
        osDelay(10);  /* 10ms 扫描间隔，匹配 KEY_SCAN_INTERVAL_MS_DEFAULT */
    }
}

/* Private functions --------------------------------------------------------*/

/**
 * @brief  按键事件处理回调（由 key_sys 在扫描线程中调用）
 * @note  此函数在 key_sys 扫描上下文中执行，避免在回调中执行阻塞操作
 */
static void app_key_event_handler(uint8_t key_id, key_event_t event, void *user_data)
{
    (void)user_data;
    // printf("[KEY-APP] key=%u event=%s\r\n", key_id, key_event_to_string(event));

    switch (event) {
        case KEY_EVENT_SINGLE_CLICK:
            /* 单击 toggle LED1 */
            led_toggle(s_led1_dev);
            printf("[KEY-APP] KEY_EVENT_SINGLE_CLICK: Toggle LED1\r\n");
            break;

        case KEY_EVENT_DOUBLE_CLICK:
            /* 双击 toggle LED3 */
            led_toggle(s_led3_dev);
            printf("[KEY-APP] KEY_EVENT_DOUBLE_CLICK: Toggle LED3\r\n");
            break;

        case KEY_EVENT_LONG_PRESS_TRIGGER:
            /* 长按触发：LED1 亮 */
            led_on(s_led1_dev);
            printf("[KEY-APP] KEY_EVENT_LONG_PRESS_TRIGGER: LED1 ON\r\n");
            break;

        case KEY_EVENT_LONG_PRESS:
            /* 长按释放：LED1 灭 */
            led_off(s_led1_dev);
            printf("[KEY-APP] KEY_EVENT_LONG_PRESS: LED1 OFF\r\n");
            break;

        case KEY_EVENT_SINGLE_LONG_PRESS:
            /* 单击后长按释放：LED3 亮 */
            led_on(s_led3_dev);
            printf("[KEY-APP] KEY_EVENT_SINGLE_LONG_PRESS: LED3 ON\r\n");
            break;

        default:
            break;
    }
}
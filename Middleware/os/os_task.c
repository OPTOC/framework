/**
 * @file os_task.c
 * @brief FreeRTOS / CMSIS-RTOS V2 任务 API 封装
 * @details 依赖 cmsis_os.h（CubeMX 已包含），不依赖任何硬件。
 */
#include "os_task.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"

int mw_os_task_create(const char *name,
                      mw_task_fn fn,
                      void *arg,
                      uint32_t stack_words,
                      uint32_t priority,
                      mw_task_handle_t *out_handle)
{
    if (fn == NULL || stack_words == 0) {
        return -1;
    }

    /* 兼容两种"优先级"：
     *  1) CMSIS osPriority_t 枚举（如 osPriorityAboveNormal == 16）
     *  2) 用户传入"接近 FreeRTOS 数值"的小整数（0~55，configMAX_PRIORITIES=56）
     * FreeRTOS 数值小=低，CMSIS 数值大=低；按以下规则适配：
     *   - 小于 osPriorityIdle (1) → 视作 FreeRTOS 原生数值，原样传入
     *   - 否则视为 CMSIS 枚举，直接传入
     */
    osPriority_t prio;
    if ((int32_t)priority < osPriorityIdle) {
        /* 视作 FreeRTOS 数值（0..configMAX_PRIORITIES-1），转 CMSIS 偏移 */
        prio = (osPriority_t)((int32_t)osPriorityIdle + (int32_t)priority);
        if (prio > osPriorityISR) prio = osPriorityISR;
    } else {
        prio = (osPriority_t)priority;
    }

    const osThreadAttr_t attr = {
        .name       = name,
        .stack_size = (uint32_t)(stack_words * sizeof(StackType_t)),
        .priority   = prio,
    };

    osThreadId_t h = osThreadNew((osThreadFunc_t)fn, arg, &attr);
    if (h == NULL) {
        return -1;
    }
    if (out_handle) {
        *out_handle = (mw_task_handle_t)h;
    }
    return 0;
}

void mw_os_delay_ms(uint32_t ms)
{
    osDelay((uint32_t)ms);
}

void mw_os_delay_until_ms(uint32_t *last_wake_ms, uint32_t period_ms)
{
    if (last_wake_ms == NULL || period_ms == 0) {
        return;
    }

    /* osDelayUntil 期望绝对 tick。
     *  第一次调用：*last_wake_ms == 0 → 用当前 tick 初始化并立即返回；
     *  后续调用：累加一个 period。
     */
    uint32_t now_ms = osKernelGetTickCount();
    if (*last_wake_ms == 0) {
        *last_wake_ms = now_ms;
        return;
    }
    uint32_t target = *last_wake_ms + period_ms;
    /* 处理溢出（uint32_t 49.7 天 wrap）：用 (int32_t)delta 判方向 */
    int32_t delta = (int32_t)(target - now_ms);
    if (delta > 0) {
        osDelay((uint32_t)delta);
    }
    *last_wake_ms = target;
}

/**
 * @file os_task.h
 * @brief Middleware 层 - FreeRTOS 任务/延时 封装
 * @details
 *  - 位置：middleware/os/（参考 docs/middleware/requirements.md §二）
 *  - 目的：把 FreeRTOS / CMSIS-RTOS V2 API 收敛到统一前缀 mw_os_*，
 *    让 APP / 业务层不直接 include "FreeRTOS.h" / "cmsis_os.h"，
 *    保持 requirements.md §三"中间层封装 BSP/OS 细节" 的纪律。
 *  - 平台无关：APP 引用本头即可；具体实现放在 os/os_task.c 中。
 *
 * @par CubeMX 兼容性
 *  - 实现基于 cmsis_os2（CubeMX 生成的 osThreadNew / osDelay 路径），
 *    不与 MX_FREERTOS_Init() 产生冲突。
 *  - 任务入口函数签名 `void (*mw_task_fn)(void *arg)` 等价于
 *    `osThreadFunc_t`，可直接传给 osThreadNew。
 */
#ifndef MW_OS_TASK_H
#define MW_OS_TASK_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 任务优先级
 * ============================================================
 * 直接复用 CMSIS-RTOS V2 的 osPriority_t，避免在中间层重新定义造成
 * 优先级数值对不上。本头不强制 include cmsis_os.h，调用方按需 include。
 */
#ifndef MW_OS_PRIO_LOWEST
#define MW_OS_PRIO_LOWEST         0   /* 最低空闲优先级 */
#endif

/**
 * @brief APP 层约定优先级（数值越小越低；CMSIS-RTOS V2 也是数值大 = 高）
 * @note 250Hz 姿态线程建议 >= MW_OS_PRIO_IMU；默认 5。
 */
#define MW_OS_PRIO_IMU            5
#define MW_OS_PRIO_DEFAULT        3
#define MW_OS_PRIO_LOW            1
#define MW_OS_PRIO_IDLE           0

/* ============================================================
 * 类型
 * ============================================================ */

/**
 * @brief 任务入口函数签名
 * @param arg 调用 mw_os_task_create 时透传的参数
 */
typedef void (*mw_task_fn)(void *arg);

/**
 * @brief 不透明任务句柄
 */
typedef void *mw_task_handle_t;

/* ============================================================
 * API
 * ============================================================ */

/**
 * @brief 创建并启动一个 FreeRTOS 任务
 * @param name        任务名（用于调试，可为 NULL）
 * @param fn          任务入口函数
 * @param arg         透传给 fn 的参数
 * @param stack_words 栈大小（单位 = word，STM32 = 4 字节）
 *                    推荐：IMU 250Hz 任务 = 1024；普通控制 = 512；监控 = 256
 * @param priority    任务优先级（参考 MW_OS_PRIO_* 或 CMSIS osPriority_t）
 * @param out_handle  [out] 任务句柄（可为 NULL）
 * @return APP_OK / APP_ERR
 */
int mw_os_task_create(const char *name,
                      mw_task_fn fn,
                      void *arg,
                      uint32_t stack_words,
                      uint32_t priority,
                      mw_task_handle_t *out_handle);

/**
 * @brief 相对延时（ms）
 * @details 等价于 vTaskDelay(pdMS_TO_TICKS(ms))；非周期性任务可用。
 */
void mw_os_delay_ms(uint32_t ms);

/**
 * @brief 绝对周期延时（ms）
 * @details 等价于 vTaskDelayUntil()，用于周期性高确定性的任务（如 250Hz IMU）。
 *          第一次调用时 `*last_wake_ms` 会被初始化；之后调用方不需要再维护。
 *
 * @param last_wake_ms [in,out] 上次唤醒时间戳（ms）
 * @param period_ms    周期（ms），必须 > 0
 *
 * @par 用法（250Hz）
 * @code
 *   uint32_t last = 0;
 *   for (;;) {
 *       do_imu();
 *       mw_os_delay_until_ms(&last, 4);   // 严格 4ms 节拍
 *   }
 * @endcode
 */
void mw_os_delay_until_ms(uint32_t *last_wake_ms, uint32_t period_ms);

#ifdef __cplusplus
}
#endif

#endif /* MW_OS_TASK_H */

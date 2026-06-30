/**
 * @file mw_log_port.c
 * @brief 非阻塞日志输出后端实现（环形缓冲 + drain 任务）
 * @details 见 mw_log_port.h 头部说明。仅本文件依赖 FreeRTOS + BSP 串口。
 */
#include "mw_log_port.h"
#include "mw_uart_stm32.h"
#include "debug.h"

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

/* ============================================================
 * 环形缓冲（容量必须为 2 的幂）
 * ============================================================ */

#define LOG_RB_SIZE   2048u           /* 2KB：足够缓冲数十条日志 */
#define LOG_RB_MASK   (LOG_RB_SIZE - 1u)
#define LOG_CHUNK     128u            /* 单次串口发送块大小 */

static uint8_t          s_rb[LOG_RB_SIZE];
static volatile uint32_t s_head;       /* 写指针（自由递增，使用时 & MASK）*/
static volatile uint32_t s_tail;       /* 读指针（仅 drain 任务修改）*/
static volatile uint32_t s_dropped;    /* 因溢出丢弃的字节数 */

/* ============================================================
 * 内部辅助
 * ============================================================ */

/* 是否处于中断上下文（用 FreeRTOS 可移植接口，避免依赖 CMSIS 内核头）*/
static inline bool log_in_isr(void)
{
    return (xPortIsInsideInterrupt() != pdFALSE);
}

/* 调度器是否已运行 */
static inline bool log_sched_running(void)
{
    return (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
}

/* ============================================================
 * 公共 API
 * ============================================================ */

void mw_log_port_init(void)
{
    s_head    = 0;
    s_tail    = 0;
    s_dropped = 0;
    /* 注册为通用日志系统的输出回调（debug.c 保持平台无关）*/
    mw_log_init(mw_log_port_write);
}

void mw_log_port_write(const char *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }

    /* 调度器未运行（早期初始化）或中断上下文：直接整块阻塞发送，
     * 保证早期日志不丢、且不在这两种上下文里操作任务级临界区。 */
    if (!log_sched_running() || log_in_isr()) {
        mw_uart_send_printf_raw((const uint8_t *)buf, len);
        return;
    }

    /* 生产者临界区：序列化多线程对 head 的写入。
     * 整行要么完整入队，要么整体丢弃，避免串口上出现半行乱码。 */
    taskENTER_CRITICAL();
    uint32_t used = s_head - s_tail;
    uint32_t free_space = LOG_RB_SIZE - used;
    if (len <= free_space) {
        for (size_t i = 0; i < len; i++) {
            s_rb[(s_head + i) & LOG_RB_MASK] = (uint8_t)buf[i];
        }
        s_head += (uint32_t)len;
    } else {
        s_dropped += (uint32_t)len;
    }
    taskEXIT_CRITICAL();
}

void mw_log_port_task(void *arg)
{
    (void)arg;
    uint8_t chunk[LOG_CHUNK];

    for (;;) {
        uint32_t used = s_head - s_tail;   /* head 仅在临界区被改，读快照即可 */
        if (used == 0) {
            vTaskDelay(pdMS_TO_TICKS(2));  /* 空闲让出 CPU */
            continue;
        }

        /* 本次发送量：不超过 chunk、不超过已用、不跨越环形缓冲尾部 */
        uint32_t tail_off = s_tail & LOG_RB_MASK;
        uint32_t to_end   = LOG_RB_SIZE - tail_off;
        uint32_t n = used;
        if (n > LOG_CHUNK) n = LOG_CHUNK;
        if (n > to_end)    n = to_end;

        memcpy(chunk, &s_rb[tail_off], n);

        /* 整块阻塞发送：本任务优先级最低，发送期间被高优先级线程抢占无影响 */
        mw_uart_send_printf_raw(chunk, n);

        s_tail += n;   /* 仅本任务修改 tail，无需临界区 */
    }
}

uint32_t mw_log_port_dropped(void)
{
    return s_dropped;
}

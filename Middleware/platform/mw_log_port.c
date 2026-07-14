/**
 * @file mw_log_port.c
 * @brief 非阻塞日志输出后端实现（环形缓冲 + drain 任务）
 * @details 见 mw_log_port.h 头部说明。仅本文件依赖 FreeRTOS + BSP 串口。
 */
#include "mw_log_port.h"
#include "mw_uart_stm32.h"
#include "debug.h"

#include "usbd_cdc_if.h"   /* CDC_Transmit_FS / USBD_CDC_HandleTypeDef / USBD_BUSY */

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

/* USB 设备句柄：定义于 usb_device.c，此处仅引用其枚举状态与 CDC 传输状态。 */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* ============================================================
 * 环形缓冲（容量必须为 2 的幂）
 * ============================================================ */

#define LOG_RB_SIZE   2048u           /* 2KB：足够缓冲数十条日志 */
#define LOG_RB_MASK   (LOG_RB_SIZE - 1u)
#define LOG_CHUNK     128u            /* 单次发送块大小（UART / USB 通用）*/

/* 编译期默认物理出口（-DMW_LOG_SINK_DEFAULT=... 可覆盖）。默认 USB CDC。 */
#ifndef MW_LOG_SINK_DEFAULT
#define MW_LOG_SINK_DEFAULT   MW_LOG_SINK_USB
#endif

/* USB CDC 单块发送等待上一包完成的超时（ms）。drain 任务优先级最低，忙等可接受；
 * 超时说明主机迟迟不取走数据（VCP 未打开），丢弃本块避免 drain 无限阻塞。 */
#define LOG_USB_TX_TIMEOUT_MS 10u

static uint8_t          s_rb[LOG_RB_SIZE];
static volatile uint32_t s_head;       /* 写指针（自由递增，使用时 & MASK）*/
static volatile uint32_t s_tail;       /* 读指针（仅 drain 任务修改）*/
static volatile uint32_t s_dropped;    /* 因溢出丢弃的字节数 */

static volatile mw_log_sink_t s_sink = MW_LOG_SINK_DEFAULT;  /* 当前物理出口 */

/* USB 专用发送缓冲：CDC_Transmit_FS 仅登记指针并异步发送，源缓冲需在传输期间
 * 保持有效。drain 任务的栈 chunk 返回后会被复用，故必须先拷贝到此静态缓冲。 */
static uint8_t s_usb_tx[LOG_CHUNK];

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
 * 物理出口（sink）
 * ============================================================ */

/* UART 出口：整块阻塞发送到 printf UART。 */
static void log_sink_uart(const uint8_t *buf, uint32_t len)
{
    mw_uart_send_printf_raw(buf, len);
}

/* USB CDC 出口：仅供 drain 任务（调度器已运行、可 vTaskDelay）调用。
 * - 未枚举 / CDC 未就绪 → 直接丢弃，绝不阻塞；
 * - 已就绪 → 等上一包发送完成后，把本块拷入 s_usb_tx 再发起异步发送。
 *   先等完成再覆盖，避免踩踏仍在传输的缓冲。 */
static void log_sink_usb(const uint8_t *buf, uint32_t len)
{
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        return;  /* 主机未连接 / 未枚举 */
    }
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == NULL) {
        return;  /* CDC 类尚未挂载 */
    }

    /* 等上一包发送完成，s_usb_tx 空闲后再覆盖 */
    uint32_t waited = 0;
    while (hcdc->TxState != 0U) {
        if (++waited > LOG_USB_TX_TIMEOUT_MS) {
            return;  /* 主机未取走：丢弃本块，避免 drain 卡死 */
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    if (len > sizeof(s_usb_tx)) {
        len = sizeof(s_usb_tx);   /* drain 已保证 len<=LOG_CHUNK，此处仅兜底 */
    }
    memcpy(s_usb_tx, buf, len);
    (void)CDC_Transmit_FS(s_usb_tx, (uint16_t)len);  /* 已确保不忙，发起异步发送 */
}

/* 按当前 sink 选择把整块发往 UART / USB / 两者。仅 drain 任务调用。 */
static void log_sink_dispatch(const uint8_t *buf, uint32_t len)
{
    mw_log_sink_t sink = s_sink;
    if (sink == MW_LOG_SINK_UART || sink == MW_LOG_SINK_BOTH) {
        log_sink_uart(buf, len);
    }
    if (sink == MW_LOG_SINK_USB || sink == MW_LOG_SINK_BOTH) {
        log_sink_usb(buf, len);
    }
}

/* ============================================================
 * 公共 API
 * ============================================================ */

void mw_log_port_init(void)
{
    s_head    = 0;
    s_tail    = 0;
    s_dropped = 0;
    s_sink    = MW_LOG_SINK_DEFAULT;
    /* 注册为通用日志系统的输出回调（debug.c 保持平台无关）*/
    mw_log_init(mw_log_port_write);
}

void mw_log_port_set_sink(mw_log_sink_t sink)
{
    s_sink = sink;
}

mw_log_sink_t mw_log_port_get_sink(void)
{
    return s_sink;
}

void mw_log_port_write(const char *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }

    /* 调度器未运行（早期初始化）或中断上下文：直接整块阻塞发送，
     * 保证早期日志不丢、且不在这两种上下文里操作任务级临界区。
     * 恒走 UART，与 s_sink 选择无关：USB 需枚举完成且依赖 vTaskDelay，
     * 早期 / 中断上下文均不满足，UART 直发是唯一可靠通道。 */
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

        /* 整块发送到当前选定出口（UART / USB / 双发）：本任务优先级最低，
         * 发送期间被高优先级线程抢占无影响。 */
        log_sink_dispatch(chunk, n);

        s_tail += n;   /* 仅本任务修改 tail，无需临界区 */
    }
}

uint32_t mw_log_port_dropped(void)
{
    return s_dropped;
}

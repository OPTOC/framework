/**
 * @file mw_log_port.h
 * @brief 非阻塞日志输出后端（环形缓冲 + 独立 drain 任务）
 * @details
 *  问题背景：原日志输出走 mw_printf 逐字节阻塞发送，一条 ~130 字节的日志在
 *  115200 波特下会把调用线程卡住 ~10ms。高频线程（如 250Hz IMU）被卡后，
 *  vTaskDelayUntil 会"追赶式"连续空转读取，撞上刚被抽干的 FIFO 造成成簇空读。
 *
 *  解决方案（参考 ardupilot 的 IO 线程模型）：
 *   - 生产者（任意线程的日志调用）→ 仅把整行字节压入环形缓冲（微秒级，非阻塞）；
 *   - 消费者（最低优先级 drain 任务）→ 整块阻塞发送串口。
 *  drain 任务优先级最低，任何高优先级线程就绪时立刻抢占它，故采集/控制线程
 *  永不被日志阻塞。
 *
 *  分层：本模块属平台层（依赖 FreeRTOS + BSP 串口），上层通用 debug.c 仍保持
 *  平台无关，仅通过 mw_log_init() 注入 mw_log_port_write 作为输出回调。
 */
#ifndef MW_LOG_PORT_H
#define MW_LOG_PORT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 日志物理出口选择
 * @details drain 任务把环形缓冲的字节整块发往这里选定的通道。
 *          UART  → UART1 调试口（mw_uart_send_printf_raw）；
 *          USB   → USB OTG CDC 虚拟串口（CDC_Transmit_FS）；
 *          BOTH  → 两路同时输出。
 * @note  早期日志（调度器未运行 / 中断上下文）恒走 UART 直发，与本选择无关：
 *        USB 需枚举完成且 vTaskDelay 可用，早期均不满足，故只有 UART 可靠。
 */
typedef enum {
    MW_LOG_SINK_UART = 0,   /* 仅 UART1 调试口 */
    MW_LOG_SINK_USB  = 1,   /* 仅 USB OTG CDC 虚拟串口 */
    MW_LOG_SINK_BOTH = 2,   /* UART + USB 双发 */
} mw_log_sink_t;

/**
 * @brief 初始化日志后端并注册为 mw_log 的输出回调
 * @details 在 mw_init() 中调用，替代原先的 mw_log_init(mw_printf 适配器)。
 *          仅初始化环形缓冲、置默认出口(MW_LOG_SINK_DEFAULT)与注册回调，不创建任务。
 */
void mw_log_port_init(void);

/**
 * @brief 运行时切换 / 查询日志物理出口
 * @details 与 mw_log_set_level 同风格的运行期开关。切换即时生效（下一个 drain 块）。
 */
void          mw_log_port_set_sink(mw_log_sink_t sink);
mw_log_sink_t mw_log_port_get_sink(void);

/**
 * @brief 日志输出回调（生产者，非阻塞）
 * @param buf 已格式化的整行日志
 * @param len 字节数
 * @details 把整行压入环形缓冲后立即返回。缓冲不足时丢弃并计数（不阻塞）。
 *          若调度器尚未运行或处于中断上下文，回退为整块阻塞直发，保证早期
 *          日志不丢。签名与 mw_log_output_fn_t 一致，可直接传给 mw_log_init()。
 */
void mw_log_port_write(const char *buf, size_t len);

/**
 * @brief 日志 drain 任务入口（消费者）
 * @param arg 未使用
 * @details 由 freertos.c 以最低优先级创建。循环把环形缓冲中的字节整块阻塞
 *          发送到 printf 串口；缓冲为空时短暂让出 CPU。永不返回。
 */
void mw_log_port_task(void *arg);

/**
 * @brief 获取累计因缓冲溢出而丢弃的字节数（诊断用）
 */
uint32_t mw_log_port_dropped(void);

#ifdef __cplusplus
}
#endif

#endif /* MW_LOG_PORT_H */

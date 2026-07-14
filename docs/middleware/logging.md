# 非阻塞日志系统

> 前端：`Middleware/utils/debug.{c,h}`（分级日志框架，平台无关）
> 后端：`Middleware/platform/mw_log_port.{c,h}`（环形缓冲 + drain 任务，平台相关）

---

## 1. 为什么要非阻塞

阻塞式 `printf`：一条 ~130 字节日志在 115200 波特下需 ~10ms。若在 250Hz IMU 线程里直接打印，线程被串口拖住，`vTaskDelayUntil` 追赶式空转，导致 IMU **成簇空读**（参见 memory：log_and_imu_read_arch）。

方案（参考 ArduPilot IO 线程模型）：

```
生产者（任意线程）         消费者（最低优先级 logTask）
MW_LOG_x(...) ──┐                            ┌─▶ UART1 调试口
                ├─▶ 2KB 环形缓冲 ──▶ 整块(128B)发送 ─┤
mw_printf() ────┘     （微秒级入队）              └─▶ USB OTG CDC
                                          （被高优先级随时抢占）
```

采集/控制线程只付出微秒级入队代价；真正耗时的输出（UART 阻塞 / USB 异步）在最低优先级任务里完成。物理出口可在 UART / USB / 双发之间切换，详见 §3。

---

## 2. 日志前端（`debug.h`）

```c
typedef enum { MW_LOG_OFF, MW_LOG_ERR, MW_LOG_WRN, MW_LOG_INF, MW_LOG_DBG } mw_log_level_t;

#define MW_LOG_E(module, ...)   /* 错误 */
#define MW_LOG_W(module, ...)   /* 警告 */
#define MW_LOG_I(module, ...)   /* 信息 */
#define MW_LOG_D(module, ...)   /* 调试 */

void           mw_log_init(mw_log_output_fn_t output);          /* 注入输出回调 */
void           mw_log_set_level(mw_log_level_t level);          /* 全局等级 */
int            mw_log_set_module_level(const char *module, mw_log_level_t level);  /* 模块粒度 */
void           mw_log_set_color(bool enable);                  /* 颜色码 */
void           mw_log_set_file_info(bool enable);              /* file:line func */
```

输出格式：`[时间戳][级别][模块] 消息 (file:line func)`，例如
`[0001234][INF][ICM] init ok, type=ICM-42688-P (icm42688.c:334 icm_op_init)`。

模块粒度等级：可单独把高频模块（如 `"ICM"`）调成 `MW_LOG_OFF` 或更低，避免刷屏。

---

## 3. 日志后端（`mw_log_port.h`）

```c
void          mw_log_port_init(void);                   /* mw_init 内调用：初始化环形缓冲 + mw_log_init(mw_log_port_write) */
void          mw_log_port_write(const char *buf, size_t len);   /* 生产者：非阻塞入队（签名匹配 mw_log_output_fn_t） */
void          mw_log_port_task(void *arg);              /* 消费者：drain 任务入口（freertos.c 以最低优先级创建） */
uint32_t      mw_log_port_dropped(void);                /* 诊断：累计因溢出丢弃的字节数 */
void          mw_log_port_set_sink(mw_log_sink_t sink); /* 运行时切换物理出口 */
mw_log_sink_t mw_log_port_get_sink(void);               /* 查询当前出口 */
```

### 物理出口（sink）

drain 任务把整块字节发往选定通道，支持三种：

```c
typedef enum {
    MW_LOG_SINK_UART = 0,   /* 仅 UART1 调试口（mw_uart_send_printf_raw） */
    MW_LOG_SINK_USB  = 1,   /* 仅 USB OTG CDC 虚拟串口（CDC_Transmit_FS） */
    MW_LOG_SINK_BOTH = 2,   /* UART + USB 双发 */
} mw_log_sink_t;
```

- 编译期默认 `MW_LOG_SINK_DEFAULT`（默认 `MW_LOG_SINK_USB`，可用 `-DMW_LOG_SINK_DEFAULT=...` 覆盖）；运行期 `mw_log_port_set_sink()` 即时切换。
- **USB CDC 出口**：`hUsbDeviceFS` 未枚举 / CDC 未挂载 → 直接丢弃不阻塞；已就绪 → 等上一包 `TxState` 归零后，把块拷入私有 `s_usb_tx` 再 `CDC_Transmit_FS` 异步发送（先等完成再覆盖，避免踩踏在传输的缓冲）。等待超时 `LOG_USB_TX_TIMEOUT_MS`(10ms) 说明主机未打开 VCP，丢弃本块避免 drain 卡死。
- **早期 / 中断日志恒走 UART**：`mw_log_port_write` 里"调度器未运行 / ISR"回退路径直发 UART，与 sink 选择无关——USB 需枚举完成且依赖 `vTaskDelay`，早期均不满足。

> 时序：`MX_USB_DEVICE_Init()` 在 `StartDefaultTask` 内才调用（调度器启动后枚举 USB）。故 `mw_init` 阶段的设备驱动日志走 UART 直发，USB 枚举完成后 drain 的常规日志才进入 CDC。

环形缓冲：

```c
#define LOG_RB_SIZE  2048u   /* 2 的幂 */
#define LOG_CHUNK    128u    /* 单次串口发送块 */
static volatile uint32_t s_head, s_tail, s_dropped;
```

**生产者 `mw_log_port_write`**：
- 调度器未运行 / 中断上下文 → 直接整块阻塞发送（保证早期/异常日志不丢）；
- 否则 → 临界区内写环形缓冲，**整行原子入队**：放不下就整行丢弃（不写半行，避免乱码），`s_dropped` 累加。

**消费者 `mw_log_port_task`**（最低优先级，单独修改 `s_tail`，无需锁）：
```
循环：
  used = head - tail
  used==0 → vTaskDelay(2ms) 让出 CPU
  否则 → 取 min(used, CHUNK, 到缓冲尾) 字节 memcpy 到栈，
         log_sink_dispatch() 按当前出口整块发送，更新 tail
```

`log_sink_dispatch()` 按 `s_sink` 分发到 `log_sink_uart()` / `log_sink_usb()`（BOTH 则依次两路）。

---

## 4. 数据流

```
MW_LOG_I("IMU", "...")
   └─ mw_log_emit()（debug.c：等级过滤 + 格式化到行缓冲）
        └─ (*output)(buf,len) == mw_log_port_write
             └─ 入 2KB 环形缓冲（或早期直发 UART）
                  └─ logTask: log_sink_dispatch() ─┬─ UART: mw_uart_send_printf_raw()
                                                   └─ USB : CDC_Transmit_FS()
```

`mw_printf()`（`mw_uart_stm32`）是另一条**直接阻塞**路径，用于必须立即输出的场合；常规业务日志走 `MW_LOG_*` 非阻塞链路。

---

## 5. 选择物理出口

编译期默认 `MW_LOG_SINK_USB`（插 USB 即出日志，无需接 UART 转接板）。运行期随时切换：

```c
mw_log_port_set_sink(MW_LOG_SINK_BOTH);   /* UART + USB 双发，调试期最实用 */
mw_log_port_set_sink(MW_LOG_SINK_UART);   /* 仅 UART1 调试口 */
mw_log_port_get_sink();                   /* 查询当前出口 */
```

改编译期默认（如无 USB 的板子）：`-DMW_LOG_SINK_DEFAULT=MW_LOG_SINK_UART`。

**在上位机查看 USB CDC 日志**：设备枚举为 USB 虚拟串口（VCP）。Windows 见"设备管理器→端口(COM)"，Linux 见 `/dev/ttyACM0`。用任意串口终端打开即可——**波特率随意**（CDC 不经过真实 UART，波特率仅占位，不影响吞吐）。

| 场景 | 现象 | 说明 |
|------|------|------|
| USB 未插 / VCP 未打开 | USB 出口静默丢弃 | `dev_state != CONFIGURED`，drain 不阻塞；早期日志仍在 UART |
| VCP 打开后 | 正常收日志 | 枚举完成后 drain 的常规日志进入 CDC |
| 主机卡住不读 | 每块最多等 10ms 后丢弃 | `LOG_USB_TX_TIMEOUT_MS`，保证 drain 不被拖死 |

---

## 6. 使用建议

- 高频线程只用 `MW_LOG_*`，**不要**在其中调阻塞 `mw_printf`。
- 高频模块用 `mw_log_set_module_level("XXX", MW_LOG_WRN)` 抑制刷屏。
- 怀疑丢日志时查 `mw_log_port_dropped()`：非 0 说明产生速率 > drain 速率，应降低日志量、提高波特率（UART）或换 USB 出口。
- 需要早期启动日志（`mw_init` 阶段、USB 未枚举）时，用 `MW_LOG_SINK_BOTH` 或 `MW_LOG_SINK_UART`，早期日志只会出现在 UART。
- `logTask` 必须是**最低优先级**，确保永不抢占采集/控制线程。

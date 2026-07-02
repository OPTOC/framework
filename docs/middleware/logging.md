# 非阻塞日志系统

> 前端：`Middleware/utils/debug.{c,h}`（分级日志框架，平台无关）
> 后端：`Middleware/platform/mw_log_port.{c,h}`（环形缓冲 + drain 任务，平台相关）

---

## 1. 为什么要非阻塞

阻塞式 `printf`：一条 ~130 字节日志在 115200 波特下需 ~10ms。若在 250Hz IMU 线程里直接打印，线程被串口拖住，`vTaskDelayUntil` 追赶式空转，导致 IMU **成簇空读**（参见 memory：log_and_imu_read_arch）。

方案（参考 ArduPilot IO 线程模型）：

```
生产者（任意线程）         消费者（最低优先级 logTask）
MW_LOG_x(...) ──┐
                ├─▶ 2KB 环形缓冲 ──▶ 整块(128B)阻塞发送串口
mw_printf() ────┘     （微秒级入队）      （被高优先级随时抢占）
```

采集/控制线程只付出微秒级入队代价；真正耗时的串口输出在最低优先级任务里完成。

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
void     mw_log_port_init(void);                   /* mw_init 内调用：初始化环形缓冲 + mw_log_init(mw_log_port_write) */
void     mw_log_port_write(const char *buf, size_t len);   /* 生产者：非阻塞入队（签名匹配 mw_log_output_fn_t） */
void     mw_log_port_task(void *arg);              /* 消费者：drain 任务入口（freertos.c 以最低优先级创建） */
uint32_t mw_log_port_dropped(void);                /* 诊断：累计因溢出丢弃的字节数 */
```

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
         mw_uart_send_printf_raw() 整块阻塞发送，更新 tail
```

---

## 4. 数据流

```
MW_LOG_I("IMU", "...")
   └─ mw_log_emit()（debug.c：等级过滤 + 格式化到行缓冲）
        └─ (*output)(buf,len) == mw_log_port_write
             └─ 入 2KB 环形缓冲（或早期直发）
                  └─ logTask: mw_uart_send_printf_raw() → 串口
```

`mw_printf()`（`mw_uart_stm32`）是另一条**直接阻塞**路径，用于必须立即输出的场合；常规业务日志走 `MW_LOG_*` 非阻塞链路。

---

## 5. 使用建议

- 高频线程只用 `MW_LOG_*`，**不要**在其中调阻塞 `mw_printf`。
- 高频模块用 `mw_log_set_module_level("XXX", MW_LOG_WRN)` 抑制刷屏。
- 怀疑丢日志时查 `mw_log_port_dropped()`：非 0 说明产生速率 > drain 速率，应降低日志量或提高波特率。
- `logTask` 必须是**最低优先级**，确保永不抢占采集/控制线程。

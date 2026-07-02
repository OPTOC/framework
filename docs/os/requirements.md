# OS 封装规范（现状）

## 一、职责

把 FreeRTOS / CMSIS-RTOS v2 的细节收敛到统一前缀 `mw_os_*`，让 APP/业务层不直接 include `FreeRTOS.h` / `cmsis_os.h`，保持分层纪律。封装位于 `Middleware/os/`。

> 注：FreeRTOS 源码本身位于原厂目录 `Middlewares/Third_Party/FreeRTOS/`，由 CubeMX 管理；本层只做薄封装。

## 二、已实现接口（`Middleware/os/os_task.h`）

```c
typedef void (*mw_task_fn)(void *arg);
typedef void *mw_task_handle_t;

/* 创建并启动任务（基于 osThreadNew，与 MX_FREERTOS_Init 兼容） */
int  mw_os_task_create(const char *name, mw_task_fn fn, void *arg,
                       uint32_t stack_words, uint32_t priority, mw_task_handle_t *out_handle);

/* 相对延时（vTaskDelay） */
void mw_os_delay_ms(uint32_t ms);

/* 绝对周期节拍（vTaskDelayUntil）：高确定性周期任务（如 250Hz IMU） */
void mw_os_delay_until_ms(uint32_t *last_wake_ms, uint32_t period_ms);
```

优先级约定宏（数值越大越高，对齐 CMSIS-RTOS v2）：

```c
#define MW_OS_PRIO_IMU      5   /* 250Hz 姿态线程建议值 */
#define MW_OS_PRIO_DEFAULT  3
#define MW_OS_PRIO_LOW      1
#define MW_OS_PRIO_IDLE     0
```

## 三、栈大小建议（word，4 字节/word）

| 任务类型 | 栈 |
|----------|-----|
| IMU 250Hz（Mahony + vsnprintf） | 1024 |
| 普通控制 | 512 |
| 监控/日志 | 256 |

## 四、当前线程一览（`Core/Src/freertos.c`）

| 线程 | 优先级 | 栈 | 周期 | 创建方式 |
|------|--------|-----|------|---------|
| `imuThread` | AboveNormal | 4KB | 4ms | `osThreadNew(app_imu_thread_entry, ...)` |
| `defaultTask` | Normal | 2KB | 10ms | CubeMX 生成 |
| `logTask` | Low | 1KB | 按需 | `osThreadNew(mw_log_port_task, ...)` |

> 现状下线程在 `freertos.c` 中直接用 `osThreadNew` 创建（CubeMX 风格）；`mw_os_task_create()` 可供 APP 在运行时另建任务。

## 五、绝对节拍用法（250Hz）

```c
uint32_t last = 0;
for (;;) {
    do_imu_cycle();
    mw_os_delay_until_ms(&last, 4);   /* 严格 4ms，不累积漂移 */
}
```

## 六、禁止事项

- `os/` 封装不得包含业务逻辑，不得直接操作硬件。
- 封装必须可替换：换 RTOS 时仅改本目录。

## 七、路线图（尚未实现）

| 模块 | 接口 |
|------|------|
| `os_sem` | 信号量 create/take/give |
| `os_mutex` | 互斥锁 create/lock/unlock |
| `os_queue` | 消息队列 create/send/recv |
| `os_timer` | 软件定时器 create/start/stop |

当前线程间共享（如四元数）依赖 ARM M4 对 32 位读写的原子性 + 单生产者模型，尚未引入互斥原语。

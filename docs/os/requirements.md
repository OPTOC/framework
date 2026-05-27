# OS 层需求规范

## 一、职责

OS 层是 FreeRTOS 的**封装层**，为 Middleware 和 APP 提供统一的 RTOS 接口。对上暴露 `os_*` 封装函数，屏蔽 FreeRTOS 特定 API。

## 二、目录结构

```
OS/
├── FreeRTOS/               # FreeRTOS 源码（git submodule 或手动放置）
├── os_tasks.c/h            # 系统任务定义（传感器任务/控制任务/通信任务）
└── os_scheduler.c/h        # 任务优先级/栈大小/周期配置
```

## 三、任务定义模板

```c
// os_tasks.h
typedef enum {
    OS_TASK_ID_SENSOR = 0,    // 传感器采样（最高优先级）
    OS_TASK_ID_CONTROL,        // 控制环
    OS_TASK_ID_NAV,            // 导航
    OS_TASK_ID_TELEMETRY,      // 遥测
    OS_TASK_ID_CMD,            // 命令解析
    OS_TASK_ID_LOG,            // 日志记录
    OS_TASK_ID_MAX,
} os_task_id_t;

// 任务创建（封装 xTaskCreate）
bsp_ret_t os_task_create(os_task_id_t id);
```

## 四、默认任务配置

| 任务 | 优先级 | 栈深度 | 周期 |
|------|--------|--------|------|
| Sensor | 5（最高） | 512 | 1ms |
| Control | 4 | 512 | 2ms |
| Nav | 3 | 512 | 5ms |
| Telemetry | 2 | 256 | 10ms |
| CMD | 1 | 256 | 20ms |
| Log | 0（最低） | 256 | 100ms |

## 五、OS 封装接口（Middleware/os/）

| 模块 | 封装内容 |
|------|---------|
| `os_sem.c/h` | `os_sem_create()`, `os_sem_take()`, `os_sem_give()` |
| `os_mutex.c/h` | `os_mutex_create()`, `os_mutex_lock()`, `os_mutex_unlock()` |
| `os_queue.c/h` | `os_queue_create()`, `os_queue_send()`, `os_queue_recv()` |
| `os_task.c/h` | `os_task_create()`, `os_task_delay()` |
| `os_timer.c/h` | `os_timer_create()`, `os_timer_start()` |

## 六、禁止事项

- Middleware 的 `os/` 子目录中封装函数**不得**包含业务逻辑
- 不得在 OS 层封装中直接操作硬件
- 所有 OS 封装必须可替换（换 RTOS 时仅修改此目录）

# Middleware 层需求规范

## 一、职责

中间层调用 BSP 接口，封装硬件功能细节。对 APP 提供**统一、简洁**的设备/协议/工具接口。

## 二、目录结构

```
Middleware/
├── device/              # 设备驱动封装（调用 BSP）
│   ├── imu/
│   │   ├── imu_dev.h       # 统一 IMU 设备接口（抽象基类）
│   │   ├── mpu6xxx.c/h    # MPU6000/6500/9250 驱动
│   │   └── icm20689.c/h   # ICM20689 驱动
│   ├── baro/
│   │   ├── baro_dev.h      # 统一气压计接口
│   │   ├── bmp280.c/h     # BMP280
│   │   └── ms5611.c/h     # MS5611
│   ├── mag/
│   │   ├── mag_dev.h       # 统一罗盘接口
│   │   └── qmc5883l.c/h   # QMC5883L
│   ├── gps/
│   │   ├── gps_dev.h       # 统一 GPS 接口
│   │   ├── nmea.c/h       # NMEA 协议解析
│   │   └── ublox.c/h      # UBX 协议解析
│   ├── led/
│   │   ├── led.c/h         # LED 状态指示
│   │   └── led_pattern.h  # 闪烁模式定义
│   ├── button/
│   │   └── button.c/h     # 按键消抖（单击/双击/长按）
│   ├── buzzer/
│   │   └── buzzer.c/h     # 蜂鸣器音调控制
│   ├── display/
│   │   └── oled.c/h       # OLED SSD1306 驱动
│   └── esc/
│       └── esc.c/h        # ESC 控制（PWM/DShot）
├── protocol/             # 通信协议（调用 BSP UART）
│   ├── msp/
│   │   ├── msp.c/h       # MSP 主处理
│   │   ├── msp_protocol.h # 命令码定义
│   │   └── msp_vmsg.c/h  # 虚拟消息
│   ├── mavlink/
│   │   └── mavlink.c/h   # MAVLink 封装
│   └── can/
│       └── dronecan.c/h  # DroneCAN
├── utils/                # 公共工具（无 BSP 依赖，纯算法）
│   ├── ringbuffer.c/h    # 环形缓冲区
│   ├── filter.c/h        # 滤波器（低通/卡尔曼/滑动平均）
│   ├── math_aux.c/h      # 数学工具（三角查表/向量运算）
│   ├── time.c/h          # 时间工具（micros/millis，溢出安全）
│   ├── crc.c/h           # CRC 校验
│   ├── watchdog.c/h      # 看门狗封装
│   └── debug.c/h         # 条件编译调试打印
└── os/                   # OS 封装（调用 FreeRTOS）
    ├── os_sem.c/h        # 信号量
    ├── os_mutex.c/h      # 互斥锁
    ├── os_queue.c/h      # 消息队列
    ├── os_task.c/h       # 任务创建
    └── os_timer.c/h      # 软件定时器
```

## 三、统一设备接口规则

同类设备必须提供一致的抽象接口：

```c
// 示例：imu_dev.h
typedef struct {
    const char* name;        // "mpu6500" / "icm20689"
    int (*init)(void* inst);
    int (*read)(void* inst, imu_data_t* data);
} imu_dev_ops_t;

typedef struct {
    const char* name;
    const imu_dev_ops_t* ops;
    void* drv_instance;
    imu_data_t data;
} imu_dev_t;

#define imu_init(dev)   ((dev)->ops->init((dev)->drv_instance))
#define imu_read(dev, d) ((dev)->ops->read((dev)->drv_instance, d))
```

## 四、禁止事项

- 不得直接操作硬件寄存器（必须通过 BSP）
- 不得包含飞行控制/导航等业务逻辑（属于 APP 层）
- `utils/` 模块不得依赖 BSP 或 OS（纯算法）
- 不得使用动态内存分配

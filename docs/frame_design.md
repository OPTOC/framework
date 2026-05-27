# 嵌入式飞控框架设计文档

## 一、设计目标

| 目标 | 说明 |
|------|------|
| **强移植性** | 换芯片时只改动 BSP 层，APP 层零改动 |
| **分层清晰** | 严格遵循 BSP → Middleware → APP 的单向依赖 |
| **中间层抽象** | 中间层封装硬件细节，对 APP 提供统一、简洁的接口 |
| **参考成熟框架** | 吸收 Betaflight 的任务调度效率、ArduPilot 的模块化设计、INAV 的分层思路 |

---

## 二、整体架构

```
┌─────────────────────────────────────────────────────────────────────┐
│                            APP 层 (应用层)                             │
│  flight_control/  navigation/  telemetry/  commander/  estimator/   │
└────────────────────────────┬────────────────────────────────────────┘
                             │ 调用 Middleware 提供的统一接口
┌────────────────────────────▼────────────────────────────────────────┐
│                         Middleware 层 (中间层)                         │
│  device/ (传感器/执行器封装) │ protocol/ (MSP/MAVLink等) │ utils/ (公共工具) │
└────────────────────────────┬────────────────────────────────────────┘
                             │ 调用 BSP 提供的硬件操作接口
┌────────────────────────────▼────────────────────────────────────────┐
│                           BSP 层 (板级抽象层)                          │
│  board/ (板级初始化) │ bsp_*/ (SPI/I2C/UART/GPIO/TIMER/ADC/DMA/INT) │
└────────────────────────────┬────────────────────────────────────────┘
                             │ 基于 CMSIS + HAL
┌────────────────────────────▼────────────────────────────────────────┐
│                         芯片原厂库 / RTOS                              │
│            CMSIS-Core + STM32 HAL + FreeRTOS + USB                    │
└─────────────────────────────────────────────────────────────────────┘
```

---

## 三、目录结构

```
framework/
├── BSP/                          # 【BSP 层】板级抽象层
│   ├── board/
│   │   ├── bsp_board.c/h         # 板级初始化入口
│   │   └── bsp_board_conf.h      # 板级配置（引脚/外设映射表）
│   │
│   ├── bsp_gpio.c/h             # GPIO 封装（初始化/读写/中断）
│   ├── bsp_spi.c/h              # SPI 总线封装
│   ├── bsp_i2c.c/h              # I2C 总线封装（阻塞 + DMA）
│   ├── bsp_uart.c/h             # UART 封装（发送/接收/DMA）
│   ├── bsp_timer.c/h            # 定时器封装（PWM/输入捕获/周期中断）
│   ├── bsp_adc.c/h              # ADC 封装（单通道/多通道/DMA）
│   ├── bsp_dma.c/h              # DMA 封装（通道管理/传输完成回调）
│   ├── bsp_int.c/h              # 中断管理封装（注册/使能/优先级）
│   ├── bsp_pwm.c/h              # PWM 输出封装
│   ├── bsp_flash.c/h             # Flash 读写封装
│   ├── bsp_rcc.c/h               # 时钟配置封装
│   └── bsp_can.c/h               # CAN 总线封装
│
│   └── template/                 # 移植模板（BSP 层跨芯片参考）
│       ├── bsp_spi_template.c
│       ├── bsp_i2c_template.c
│       └── ...
│
├── Middleware/                    # 【中间层】硬件功能封装
│   │
│   ├── device/                   # 设备驱动封装
│   │   ├── imu/
│   │   │   ├── mpu6xxx.c/h       # MPU6000/MPU6500/MPU9250 驱动
│   │   │   ├── icm20689.c/h      # ICM20689 驱动
│   │   │   └── imu_dev.h         # 统一 IMU 设备接口
│   │   ├── baro/
│   │   │   ├── bmp280.c/h        # BMP280 气压计
│   │   │   ├── ms5611.c/h        # MS5611 气压计
│   │   │   └── baro_dev.h        # 统一气压计接口
│   │   ├── mag/
│   │   │   ├── qmc5883l.c/h      # QMC5883L 电子罗盘
│   │   │   └── mag_dev.h         # 统一罗盘接口
│   │   ├── gps/
│   │   │   ├── nmea.c/h          # NMEA 协议解析
│   │   │   ├── ublox.c/h         # UBX 协议解析
│   │   │   └── gps_dev.h         # 统一 GPS 接口
│   │   ├── led/
│   │   │   ├── led.c/h           # LED 状态指示（普通IO + WS2812）
│   │   │   └── led_pattern.h     # LED 闪烁模式定义
│   │   ├── button/
│   │   │   └── button.c/h        # 按键消抖 + 事件（单击/长按/双击）
│   │   ├── buzzer/
│   │   │   └── buzzer.c/h        # 蜂鸣器音调/旋律控制
│   │   ├── display/
│   │   │   └── oled.c/h          # OLED 显示驱动（SSD1306）
│   │   ├── encoder/
│   │   │   └── encoder.c/h       # 旋转编码器
│   │   ├── esc/
│   │   │   └── esc.c/h           # ESC 控制（PWM / DShot）
│   │   └── rangefinder/
│   │       └── vl53l0x.c/h       # 激光测距
│   │
│   ├── protocol/                 # 通信协议
│   │   ├── msp/
│   │   │   ├── msp.c/h           # MSP 协议主处理
│   │   │   ├── msp_protocol.h    # MSP 命令码定义
│   │   │   └── msp_vmsg.c/h     # 虚拟消息（类 MSP）
│   │   ├── mavlink/
│   │   │   ├── mavlink.c/h       # MAVLink 封装
│   │   │   └── mavlink_msg.h    # 常用消息定义
│   │   └── can/
│   │       └── dronecan.c/h      # DroneCAN 协议
│   │
│   ├── utils/                    # 公共工具
│   │   ├── ringbuffer.c/h        # 环形缓冲区
│   │   ├── filter.c/h            # 滤波器（低通/卡尔曼/滑动平均）
│   │   ├── math_aux.c/h          # 数学工具（sin/cos查表/atan2/向量运算）
│   │   ├── time.c/h              # 时间工具（micros/millis/溢出安全）
│   │   ├── crc.c/h               # CRC 校验
│   │   ├── watchdog.c/h          # 看门狗封装
│   │   └── debug.c/h             # 调试打印（条件编译）
│   │
│   └── os/                       # 操作系统适配
│       ├── os_sem.c/h            # 信号量封装
│       ├── os_mutex.c/h          # 互斥锁封装
│       ├── os_queue.c/h          # 消息队列封装
│       ├── os_task.c/h           # 任务创建封装
│       └── os_timer.c/h          # 软件定时器封装
│
├── APP/                           # 【APP 层】应用层（完全平台无关）
│   ├── app.h                      # APP 全局头文件，包含版本/配置宏
│   │
│   ├── flight_control/           # 飞行控制核心
│   │   ├── app_pid.c/h           # PID 控制器
│   │   ├── app_imu.c/h           # 姿态解算（互补滤波/EKF）
│   │   ├── app_mixer.c/h         # 电机混控（多旋翼/固定翼）
│   │   ├── app_attitude.c/h      # 姿态控制（角速率/角度）
│   │   └── app_failsafe.c/h      # 失控保护
│   │
│   ├── navigation/               # 导航系统
│   │   ├── app_pos_ctrl.c/h     # 位置控制
│   │   └── app_gps_rescue.c/h   # GPS 返航
│   │
│   ├── estimator/               # 状态估计
│   │   └── app_state_est.c/h    # 状态估计器（融合 IMU/GPS/气压计）
│   │
│   ├── commander/               # 命令解析
│   │   ├── app_rc.c/h           # 遥控信号解析
│   │   ├── app_mode.c/h         # 飞行模式管理
│   │   └── app_arm.c/h          # 解锁/加锁逻辑
│   │
│   └── telemetry/               # 遥测与地面站
│       ├── app_telemetry.c/h   # 遥测数据打包
│       └── app_blackbox.c/h    # 黑盒记录
│
├── Core/                         # 【系统层】STM32CubeMX 生成
│   ├── Inc/                     # HAL 头文件
│   └── Src/                     # HAL 源文件 + 中断处理
│
├── OS/                          # 【RTOS 层】FreeRTOS
│   ├── FreeRTOS/
│   ├── os_tasks.c/h             # 系统任务定义（传感器任务/控制任务/通信任务）
│   └── os_scheduler.c/h         # 任务调度配置
│
├── CMakeLists.txt               # CMake 构建配置
├── framework.ioc                 # STM32CubeMX 工程文件
├── linker/
│   └── STM32F405RGTx_FLASH.ld   # 链接脚本
└── docs/
    ├── frame_design.md          # 本文档
    ├── porting_guide.md         # 移植指南
    └── module_api.md            # 模块 API 参考
```

---

## 四、各层职责与依赖规则

### 4.1 BSP 层职责

BSP 层是**直接对应硬件**的最底层封装，其职责：

| 模块 | 职责 | 对上层暴露 |
|------|------|-----------|
| `bsp_gpio` | 初始化/读写/中断配置 | `bsp_gpio_init()`, `bsp_gpio_write()`, `bsp_gpio_irq_register()` |
| `bsp_spi` | SPI 总线读写（DMA/阻塞） | `bsp_spi_transfer()`, `bsp_spi_register_cb()` |
| `bsp_i2c` | I2C 总线读写（DMA/阻塞） | `bsp_i2c_write_reg()`, `bsp_i2c_read_reg()` |
| `bsp_uart` | 串口发送/接收（DMA/中断） | `bsp_uart_write()`, `bsp_uart_read()`, `bsp_uart_set_rx_cb()` |
| `bsp_timer` | 定时器 PWM/输入捕获/溢出中断 | `bsp_timer_pwm_start()`, `bsp_timer_capture()`, `bsp_timer_attach_int()` |
| `bsp_adc` | ADC 采样（轮询/DMA） | `bsp_adc_read()`, `bsp_adc_read_dma()` |
| `bsp_dma` | DMA 通道配置与传输管理 | `bsp_dma_start()`, `bsp_dma_set_cb()` |
| `bsp_int` | 中断优先级管理 | `bsp_int_enable()`, `bsp_int_priority()` |
| `bsp_flash` | 片上 Flash 读写 | `bsp_flash_write()`, `bsp_flash_erase()` |
| `bsp_rcc` | 系统时钟配置 | `bsp_clock_init()`, `bsp_clock_get_sysclk()` |
| `bsp_board` | 系统启动入口、引脚映射表 | `bsp_board_init()`, `BSP_IO_XXX` 宏定义 |

**BSP 层设计原则**：
- **零业务逻辑**：只做寄存器操作和参数传递
- **统一返回码**：`BSP_OK` / `BSP_ERR` / `BSP_TIMEOUT`
- **回调机制**：DMA 传输完成、串口接收中断等通过回调通知上层
- **引脚宏定义**：在 `bsp_board_conf.h` 中集中定义所有引脚映射，跨芯片时仅修改此处

### 4.2 Middleware 层职责

中间层是**连接 BSP 和 APP 的桥梁**，调用 BSP 接口实现具体功能：

| 模块 | 依赖 BSP | 为 APP 提供 |
|------|---------|-----------|
| `mpu6xxx.c` | `bsp_spi` | `mpu6xxx_read_accel()`, `mpu6xxx_read_gyro()`, `mpu6xxx_self_test()` |
| `bmp280.c` | `bsp_spi` 或 `bsp_i2c` | `bmp280_read_pressure()`, `bmp280_read_temp()` |
| `qmc5883l.c` | `bsp_i2c` | `qmc5883l_read_mag()` |
| `nmea.c` / `ublox.c` | `bsp_uart` | `gps_parse()`, `gps_get_data()` |
| `led.c` | `bsp_gpio` 或 `bsp_timer_pwm` | `led_set_pattern()`, `led_update()` |
| `button.c` | `bsp_gpio` + `bsp_timer` | `button_event_t` (单击/双击/长按回调) |
| `buzzer.c` | `bsp_timer_pwm` | `buzzer_play_note()`, `buzzer_play_melody()` |
| `oled.c` | `bsp_spi` | `oled_clear()`, `oled_print()`, `oled_draw()` |
| `esc.c` | `bsp_timer_pwm` | `esc_set_throttle()` |
| `msp.c` | `bsp_uart` | MSP 命令注册/响应 |
| `ringbuffer.c` | 无（纯算法） | `rb_init()`, `rb_push()`, `rb_pop()` |
| `filter.c` | 无 | `lpf_calc()`, `kalman_filter()`, `moving_avg()` |

**中间层设计原则**：
- **统一设备接口**：同类设备（如不同型号 IMU）提供一致的 `*_dev.h` 接口，APP 不感知具体型号
- **静态实例化**：设备对象在板级配置文件中静态创建，不使用动态内存分配
- **零 OS 依赖**（utils 模块）：`ringbuffer` / `filter` / `math_aux` 等工具库不依赖 RTOS，纯 C 实现

### 4.3 APP 层职责

APP 层是**完全平台无关**的业务逻辑层：

| 模块 | 依赖 Middleware | 核心功能 |
|------|----------------|---------|
| `app_pid` | 无 | 通用 PID 控制器 |
| `app_imu` | `mpu6xxx` + `qmc5883l` | 姿态解算（四元数/欧拉角） |
| `app_mixer` | `app_imu` | 电机混控表驱动 |
| `app_attitude` | `app_pid` | 角速率环 + 角度环控制 |
| `app_rc` | `button` | 遥控通道解析 |
| `app_mode` | `app_rc` | 飞行模式切换状态机 |
| `app_failsafe` | `app_rc` + `app_mixer` | 失控检测与保护 |
| `app_pos_ctrl` | `app_pid` | 位置环控制 |
| `app_gps_rescue` | `app_pos_ctrl` + `gps` | GPS 返航 |
| `app_telemetry` | `msp` | 遥测数据打包发送 |

**APP 层设计原则**：
- **无任何 BSP 调用**：不直接操作任何硬件寄存器
- **无任何芯片特定代码**：不使用 `stm32f4xx.h` 等芯片头文件
- **无 OS 特定 API**：通过 Middleware 的 `os_*` 封装间接使用 RTOS
- **纯数据流驱动**：传感器数据 → 滤波 → 估计 → 控制 → 混控 → 输出

---

## 五、接口设计规范

### 5.1 BSP 接口模板

```c
// bsp_xxx.h
#ifndef BSP_XXX_H
#define BSP_XXX_H

#include <stdint.h>
#include "bsp_ret.h"          // 统一返回码

// 统一返回码定义
typedef enum {
    BSP_OK = 0,
    BSP_ERR = -1,
    BSP_TIMEOUT = -2,
    BSP_BUSY = -3,
} bsp_ret_t;

// 设备句柄（不透明类型）
typedef struct bsp_xxx_handle_s* bsp_xxx_dev;

// 回调函数类型
typedef void (*bsp_xxx_callback_t)(void* user_data);

// 配置结构体
typedef struct {
    uint32_t param1;
    uint8_t  param2;
    bsp_xxx_callback_t callback;
    void* user_data;
} bsp_xxx_config_t;

// 接口函数
bsp_ret_t bsp_xxx_init(bsp_xxx_dev* dev, const bsp_xxx_config_t* cfg);
bsp_ret_t bsp_xxx_deinit(bsp_xxx_dev dev);
bsp_ret_t bsp_xxx_operation(bsp_xxx_dev dev, void* data, uint32_t len);

#endif
```

### 5.2 Middleware 设备接口模板（统一设备抽象）

```c
// imu_dev.h （以 IMU 为例）
#ifndef IMU_DEV_H
#define IMU_DEV_H

#include <stdint.h>

// IMU 数据结构（统一格式）
typedef struct {
    int16_t acc_raw[3];      // 原始加速度计数据
    int16_t gyro_raw[3];     // 原始陀螺仪数据
    float   acc_mps2[3];     // 换算后的加速度 (m/s²)
    float   gyro_dps[3];    // 换算后的角速度 (°/s)
    float   temperature;    // 温度 (°C)
    uint32_t timestamp;      // 时间戳
} imu_data_t;

// IMU 设备操作接口（抽象基类）
typedef struct imu_dev_ops_s {
    int (*init)(void* dev);
    int (*read)(void* dev, imu_data_t* data);
    int (*self_test)(void* dev);
    int (*calibrate)(void* dev, int type);  // type: 0=零点 1=6面
} imu_dev_ops_t;

// IMU 设备句柄（抽象）
typedef struct {
    const char* name;              // 设备名 "mpu6500" / "icm20689"
    const imu_dev_ops_t* ops;      // 操作函数指针
    void* drv_instance;            // 底层驱动实例
    imu_data_t data;               // 最新数据缓存
} imu_dev_t;

// 宏：统一调用接口
#define imu_init(dev)            ((dev)->ops->init((dev)->drv_instance))
#define imu_read(dev, data)     ((dev)->ops->read((dev)->drv_instance, data))
#define imu_self_test(dev)      ((dev)->ops->self_test((dev)->drv_instance))
#define imu_calibrate(dev, t)   ((dev)->ops->calibrate((dev)->drv_instance, t))

// 板级 IMU 设备声明（定义在 bsp_board.c 中）
extern imu_dev_t imu_dev1;   // 主 IMU
extern imu_dev_t imu_dev2;   // 备份 IMU

#endif
```

### 5.3 APP 与 Middleware 交互示例

```c
// APP 层: app_imu.c
#include "imu_dev.h"
#include "app_imu.h"

static imu_dev_t* imu_dev = &imu_dev1;   // 通过外部声明获取设备

void app_imu_init(void)
{
    imu_self_test(imu_dev);
    imu_calibrate(imu_dev, 0);  // 零点校准
}

void app_imu_update(void)
{
    imu_data_t data;
    if (imu_read(imu_dev, &data) == 0) {
        // 姿态解算...
    }
}
```

---

## 六、移植工作流

当需要将框架移植到新芯片时，只需操作 BSP 层：

```
Step 1: 创建新芯片 BSP 目录
  BSP/
  └── bsp_stm32f7/          # 或 bsp_gd32/ / bsp_esp32/
      ├── bsp_board.c/h
      ├── bsp_gpio.c/h
      ├── bsp_spi.c/h
      ├── bsp_i2c.c/h
      ├── bsp_uart.c/h
      ├── bsp_timer.c/h
      ├── bsp_adc.c/h
      ├── bsp_dma.c/h
      └── bsp_int.c/h

Step 2: 实现 BSP 接口（参考已有模板）
  - 按 bsp_xxx.h 中的接口声明一一实现
  - 引脚定义集中在 bsp_board_conf.h

Step 3: 修改构建配置
  - CMakeLists.txt: 添加新芯片 BSP 源文件
  - framework.ioc: 在 CubeMX 中重新生成 Core/

Step 4: 板级配置（仅此处涉及具体硬件）
  - BSP/board/bsp_board_conf.h: 引脚映射表
  - BSP/board/bsp_board.c: 系统时钟/外设初始化

Step 5: 验证 Middleware 兼容性
  - 确保 BSP 层接口通过编译即可
  - APP 层无需任何改动
```

---

## 七、命名规范

| 层级 | 前缀规则 | 示例 |
|------|---------|------|
| BSP 层 | `bsp_` | `bsp_gpio_init()`, `bsp_spi_transfer()` |
| Middleware 设备 | `设备名_` 或 `设备型号_` | `mpu6xxx_read_gyro()`, `bmp280_read_pressure()` |
| Middleware 工具 | 无前缀（文件名区分） | `ringbuffer.c`, `filter.c` |
| Middleware 协议 | `msp_`, `mavlink_` | `msp_process()`, `mavlink_send()` |
| APP 层 | `app_` | `app_pid_update()`, `app_imu_init()` |
| OS 封装 | `os_` | `os_mutex_create()`, `os_queue_send()` |
| 类型定义 | 小写下划线 `_t` 后缀 | `bsp_ret_t`, `imu_data_t` |
| 宏定义 | 全大写下划线 | `BSP_OK`, `IMU_MAX_SAMPLE_RATE` |
| 引脚宏 | `BSP_IO_` 前缀 | `BSP_IO_LED_STATUS`, `BSP_IO_MPU_CS` |

---

## 八、编译构建（CMake）

```cmake
# CMakeLists.txt 结构
add_subdirectory(Core)              # STM32 HAL 库
add_subdirectory(OS/FreeRTOS)      # FreeRTOS

# 1. BSP 层
add_library(bsp STATIC)
target_sources(bsp PRIVATE
    BSP/bsp_gpio.c
    BSP/bsp_spi.c
    BSP/bsp_i2c.c
    BSP/bsp_uart.c
    BSP/bsp_timer.c
    BSP/bsp_adc.c
    BSP/bsp_dma.c
    BSP/bsp_int.c
    BSP/bsp_board.c
)
target_include_directories(bsp PUBLIC BSP/)

# 2. Middleware 层
add_library(middleware STATIC)
target_sources(middleware PRIVATE
    Middleware/device/imu/mpu6xxx.c
    Middleware/device/baro/bmp280.c
    Middleware/device/led/led.c
    Middleware/device/button/button.c
    Middleware/protocol/msp/msp.c
    Middleware/utils/ringbuffer.c
    Middleware/utils/filter.c
    Middleware/utils/math_aux.c
    Middleware/os/os_mutex.c
)
target_include_directories(middleware PUBLIC Middleware/)
target_link_libraries(middleware PUBLIC bsp)

# 3. APP 层
add_library(app STATIC)
target_sources(app PRIVATE
    APP/flight_control/app_pid.c
    APP/flight_control/app_imu.c
    APP/flight_control/app_mixer.c
    APP/flight_control/app_attitude.c
    APP/flight_control/app_failsafe.c
    APP/commander/app_rc.c
    APP/commander/app_mode.c
    APP/navigation/app_pos_ctrl.c
    APP/telemetry/app_telemetry.c
)
target_include_directories(app PUBLIC APP/)
target_link_libraries(app PUBLIC middleware)

# 4. 固件
add_executable(${PROJECT_NAME}.elf
    Core/Src/main.c
    Core/Src/stm32f4xx_it.c
    Core/Src/stm32f4xx_hal_msp.c
    OS/os_tasks.c
    BSP/board/bsp_board.c
)
target_link_libraries(${PROJECT_NAME}.elf PUBLIC app middleware bsp)
```

---

## 九、参考框架对比总结

| 特性 | Betaflight | ArduPilot | 本框架 |
|------|-----------|-----------|--------|
| 分层架构 | 驱动层 + 飞控核心（扁平） | AP_HAL + 库 + 机型目录（深度分层） | BSP + Middleware + APP（清晰三层） |
| 硬件抽象 | CMSIS-HAL，平台代码混合 | AP_HAL 多后端，完全解耦 | BSP 层统一封装，中间层设备抽象 |
| 应用组织 | 单一固件 + 编译开关 | 机型独立目录 | APP 目录完全平台无关 |
| 调度模型 | 单线程 + 中断驱动 | 多线程（ChibiOS） | FreeRTOS 多任务 + BSP 中断 |
| 通信协议 | MSP | MAVLink | MSP（可扩展 MAVLink） |
| 传感器抽象 | drivers/ 驱动 + sensors/ 总线 | AP_* 类层次 | device/ 统一接口 + BSP 底层 |
| 参数系统 | CLI 静态结构 | AP_Param 动态系统 | 配置结构体 + Flash 持久化 |
| 扩展性 | 驱动插件化 | 120+ 库模块 | 模块化 Middleware + APP |
| 复杂度 | 中等 | 高 | 低-中等（聚焦核心，适度分层） |

**本框架定位**：介于 Betaflight（扁平紧凑）和 ArduPilot（过度工程化）之间。追求**足够的分层抽象**实现移植性，同时**避免过度分层**带来的复杂度。参考了 Betaflight 的实用主义、ArduPilot 的 HAL 抽象思想、INAV 的中间层设计。

---

## 十、下一步

- [ ] 根据此文档创建 BSP 层代码框架
- [ ] 实现 `bsp_board.c` 板级初始化入口
- [ ] 实现 `bsp_gpio` / `bsp_uart` / `bsp_spi` 三个核心 BSP 模块
- [ ] 验证 Middleware 层在 STM32F405 上的编译通过
- [ ] 编写 `porting_guide.md` 移植指南

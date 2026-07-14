# 嵌入式飞控框架设计文档

> 本文档描述**当前已实现**的框架现状（as-built）。文末「未来路线图」列出已规划但尚未落地的模块。
> 目标芯片：STM32F405RGT6（Cortex-M4F，168MHz，1MB Flash，192KB RAM）。

---

## 一、设计目标

| 目标 | 说明 |
|------|------|
| **强移植性** | 换芯片时只改动 BSP 层 + 平台适配层；Middleware 抽象接口与 APP 层零改动 |
| **分层清晰** | 严格遵循 `BSP → Middleware → APP` 的单向依赖；OS 细节由 Middleware 封装 |
| **中间层抽象** | 中间层用「不透明句柄 + 设备 getter」封装硬件细节，对 APP 提供统一接口 |
| **参考成熟框架** | 吸收 ArduPilot 的模块化与算法（校准/姿态/参数存储均参考 AP 实现） |
| **实时性优先** | 250Hz IMU 姿态/状态估计独立高优先级线程；日志非阻塞，永不拖慢采集/控制 |

---

## 二、整体架构

```
┌─────────────────────────────────────────────────────────────────────┐
│                            APP 层 (应用层，平台无关)                   │
│  app_imu(250Hz姿态/状态估计线程) · app_imu_cal(六面校准) · app_key(按键)│
│  app_param/app_imu_param/app_mag_param/app_pid_param · app_mag_cal/monitor│
└────────────────────────────┬────────────────────────────────────────┘
                             │ 仅调用 Middleware 接口（mw.h / attitude.h / param.h ...）
┌────────────────────────────▼────────────────────────────────────────┐
│                         Middleware 层 (中间层)                         │
│  接口声明: mw.h          平台实现: platform/mw_*_stm32.c               │
│  device/ (icm42688+imu_dev, qmc5883+mag_dev, button) · algorithm/eskf │
│  storage/ (param 双扇区乒乓) · utils/ (mahony, calib, math, crc, debug)│
│  os/     (mw_os_* 任务/延时封装)                                       │
└────────────────────────────┬────────────────────────────────────────┘
                             │ 调用 BSP 句柄式接口
┌────────────────────────────▼────────────────────────────────────────┐
│                           BSP 层 (板级抽象层)                          │
│  通用驱动: bsp_gpio/uart/pwm/adc/i2c/spi/flash                         │
│  板级实例: board/bsp_*_board.c + bsp_board_conf.h(引脚/外设映射)       │
└────────────────────────────┬────────────────────────────────────────┘
                             │ 基于 CMSIS + STM32 HAL
┌────────────────────────────▼────────────────────────────────────────┐
│                  芯片原厂库 / RTOS / USB                               │
│        CMSIS-Core + STM32F4 HAL + FreeRTOS(CMSIS-RTOS v2) + USB CDC    │
└─────────────────────────────────────────────────────────────────────┘
```

**关键分层纪律**：
- APP 层不出现任何 `bsp_*.h` / `stm32f4xx*.h` / `FreeRTOS.h` / `cmsis_os.h`，只 include `app.h` / `mw.h` 及 Middleware 头。
- Middleware 抽象接口（`mw.h`）平台无关；具体实现集中在 `Middleware/platform/mw_*_stm32.c`，换芯片时替换此目录。
- BSP 通用驱动（`bsp_gpio.c` 等）只依赖 HAL；引脚/外设差异集中在 `BSP/board/bsp_board_conf.h`。

---

## 三、目录结构（现状）

```
framework/
├── BSP/                              # 【BSP 层】板级抽象层
│   ├── bsp_ret.h                     # 统一返回码 BSP_OK/ERR/TIMEOUT/BUSY/NODEV
│   ├── bsp_gpio.c/h                  # GPIO（句柄式 init/读写/翻转/中断）
│   ├── bsp_uart.c/h                  # UART（阻塞/中断/DMA）
│   ├── bsp_pwm.c/h                   # PWM 输出 + 输入捕获（多通道复用）
│   ├── bsp_adc.c/h                   # ADC（轮询/中断/DMA）
│   ├── bsp_i2c.c/h                   # I2C 主机（阻塞/中断/DMA + 内存读写）
│   ├── bsp_spi.c/h                   # SPI（阻塞/中断/DMA + 软件 NSS）
│   ├── bsp_flash.c/h                 # 片内 Flash 读写擦除（扇区映射）
│   └── board/
│       ├── bsp_board.c/h             # 板级初始化入口（含 SWD/JTAG 释放）
│       ├── bsp_board_conf.h          # ★ 引脚/外设/DMA/时钟/Flash 扇区映射
│       └── bsp_{gpio,uart,pwm,adc,i2c,spi}_board.c/h   # 各外设板级实例化
│
├── Middleware/                       # 【中间层】
│   ├── mw.h                          # 中间层统一接口声明（设备 getter + 操作）
│   ├── platform/                     # 平台实现（STM32），换芯片替换此目录
│   │   ├── mw_stm32.c                # mw_init() 初始化总入口
│   │   ├── mw_gpio_stm32.c/h         # GPIO 适配（LED/按键句柄）
│   │   ├── mw_uart_stm32.c/h         # UART 适配 + mw_printf + 原始整块发送
│   │   ├── mw_pwm_stm32.c/h          # PWM 适配（0~100% → BSP 占空比）
│   │   ├── mw_adc_stm32.c/h          # ADC 适配（电池电压）
│   │   ├── mw_time_stm32.c/h         # 时间戳（ms/us）
│   │   ├── mw_spi_stm32.c/h          # SPI 总线适配（供 IMU 使用）
│   │   ├── mw_i2c_stm32.c/h          # I2C 总线适配（供磁力计等传感器）
│   │   ├── mw_imu_stm32.c/h          # IMU 设备封装 + 三态读取
│   │   ├── mw_mag_stm32.c/h          # 磁力计设备封装 + QMC5883 默认实例
│   │   ├── mw_baro_stm32.c/h         # 气压计设备封装 + SPL06/SPA06 默认实例
│   │   └── mw_log_port.c/h           # ★ 非阻塞日志后端（环形缓冲 + drain 任务）
│   ├── device/
│   │   ├── imu/
│   │   │   ├── imu_dev.h             # 统一 IMU 抽象接口（虚函数表 + 三态返回码）
│   │   │   ├── icm42688.c/h          # ICM-42688-P/V 驱动（FIFO + AAF）
│   │   │   ├── icm42688_regs.h       # 寄存器/位/FIFO 包定义
│   │   │   └── attitude.c/h          # 姿态解算服务（封装 Mahony + 轴向重映射）
│   │   ├── mag/
│   │   │   ├── mag_dev.h             # 统一磁力计抽象接口（三态返回码）
│   │   │   └── qmc5883.c/h           # QMC5883 I2C 磁力计后端驱动
│   │   ├── gps/
│   │   │   ├── gps_dev.c/h           # GPS/GNSS 统一前端 + 协议无关定位状态 gps_state_t
│   │   │   ├── gps_nmea.c/h          # NMEA 文本后端（GGA/RMC）
│   │   │   └── gps_ublox.c/h         # u-blox UBX 二进制后端（NAV-PVT/POSLLH/VELNED/SOL）
│   │   ├── baro/
│   │   │   ├── baro_dev.h            # 气压计统一前端 + baro_data_t（Pa/℃/m，三态 read）
│   │   │   └── spl06.c/h             # SPL06-001 / SPA06-003 I2C 后端（按 ID 自动识别）
│   │   ├── serial/
│   │   │   └── serial_manager.c/h    # 串口协议表（Serial0..3 → 外设/协议/波特率映射）
│   │   ├── rc/
│   │   │   └── elrs_receiver.c/h     # CRSF/ELRS 接收机帧解析
│   │   ├── mavlink/
│   │   │   └── mavlink_receiver.c/h  # MAVLink v1/v2 帧接收 + CRC 校验
│   │   └── button/
│   │       └── button.c/h            # 按键状态机（按下/释放/单击/双击/长按/单击后长按）
│   ├── algorithm/
│   │   └── eskf/
│   │       ├── eskf.c/h              # ESKF 生命周期、配置与名义状态访问
│   │       ├── eskf_config.h         # 编译期噪声/观测源配置
│   │       ├── eskf_data.c/h         # IMU 数据预处理，预留双子样/同步扩展点
│   │       ├── eskf_predict.c        # 名义状态预测 + 协方差预测
│   │       ├── eskf_update.c/h       # 观测更新调度（等待/开关/数据传入）
│   │       ├── eskf_kalman.c/h       # 固定维度 Kalman 公式
│   │       └── obs_update/           # 观测更新：gravity/GPS/MAG 等具体观测模型
│   ├── storage/
│   │   └── param.c/h                 # Flash 参数缓存（双扇区乒乓 + CRC32）
│   ├── utils/
│   │   ├── mahony.c/h                # Mahony 互补滤波（6 轴 / 9 轴）
│   │   ├── accel_calibrator.c/h      # 加速度计六面椭球拟合（高斯-牛顿）
│   │   ├── gyro_calibrator.c/h       # 陀螺仪静置零偏校准（多批次收敛）
│   │   ├── mag_calibrator.c/h        # 磁力计采样去重 + hard-iron/scale 校准
│   │   ├── crc.c/h                   # CRC32-IEEE 802.3（无表按位）
│   │   ├── debug.c/h                 # 分级日志框架（ERR/WRN/INF/DBG）
│   │   └── math/
│   │       ├── vector3.c/h           # 3D 向量 + 24 种坐标轴旋转
│   │       ├── rotation.c/h          # 旋转枚举与名称
│   │       ├── quat.c/h              # 四元数归一化/乘法/欧拉角转换
│   │       ├── matrix3.c/h           # 3x3 矩阵、反对称矩阵、矩阵向量乘法
│   │       └── math_utils.c/h        # clamp/平方/弧度角度常量等基础数学工具
│   └── os/
│       └── os_task.c/h               # mw_os_* 任务创建 + 相对/绝对周期延时
│
├── APP/                              # 【APP 层】平台无关
│   ├── app.h                         # 版本/返回码 app_ret_t/时间戳类型
│   ├── app_imu.c/h                   # 250Hz IMU 姿态解算 + ESKF 输入线程
│   ├── app_imu_cal.c/h               # IMU 校准状态机（陀螺 + 加速度六面）
│   ├── app_imu_param.c/h             # IMU 校准参数 group（18 floats）
│   ├── app_mag_cal.c/h               # QMC5883 磁力计校准编排（单击后长按触发）
│   ├── app_mag_param.c/h             # 磁力计校准参数 group
│   ├── app_mag_monitor.c/h           # QMC5883 磁力计 20ms 采样 + 1Hz 监控打印
│   ├── app_mag_fusion.c/h            # 磁力计机体系快照，供 Mahony 9 轴跨线程消费
│   ├── app_gps_monitor.c/h           # GPS 串口接收验证（Serial3/UART5，1Hz 打印，启用）
│   ├── app_baro_monitor.c/h          # 气压计接收验证（I2C1 SPL06/SPA06，1Hz 打印，启用）
│   ├── app_mavlink_monitor.c/h       # MAVLink 串口接收验证（Serial2/UART6，1Hz 打印，启用）
│   ├── app_crsf_monitor.c/h          # CRSF/ELRS 接收机验证（按需挂 Serial，代码在库）
│   ├── app_key.c/h                   # 按键应用（事件 → 触发校准）
│   ├── app_param.c/h                 # 参数集中注册 + load_all/save_all 包装
│   ├── app_pid_param.c/h             # PID 增益参数 group（示例）
│   ├── app_param_test.c/h            # 参数测试/演示（默认关闭）
│   ├── app_led.c/h                   # LED 心跳演示（1Hz，启用）
│   ├── app_uart.c/h                  # UART 发送演示（默认关闭）
│   ├── app_pwm.c/h                   # PWM 扫描演示（默认关闭）
│   ├── app_adc.c/h                   # ADC 采样演示（默认关闭）
│   └── app_integration_example.c/h  # 按键+IMU 集成参考示例
│
├── Core/                             # STM32CubeMX 生成（系统层）
│   ├── Inc/ Src/                     # HAL 配置、main.c、freertos.c、中断、USB 时钟
│   └── Src/main.c                    # 启动序列 + SystemClock_Config
├── Drivers/                          # CMSIS + STM32F4 HAL
├── Middlewares/                      # FreeRTOS + ST USB Device Library（原厂）
├── USB_DEVICE/                       # USB CDC（虚拟串口）
├── Makefile                          # ★ 主构建（arm-none-eabi-gcc）
├── framework.ioc                     # STM32CubeMX 工程
├── stm32f405rgtx_flash.ld            # 链接脚本（FLASH 截断至 768K 预留参数区）
├── startup_stm32f405xx.s             # 启动文件
└── docs/                             # 本文档目录
```

---

## 四、各层职责与依赖规则

### 4.1 BSP 层

直接对应硬件的最底层封装，**零业务逻辑**。设计要点：

- **不透明句柄**：`typedef struct bsp_xxx_dev_s *bsp_xxx_dev`，`bsp_xxx_init(&cfg)` 返回句柄，后续操作传句柄。
- **统一返回码**：`bsp_ret_t`（`BSP_OK/ERR/TIMEOUT/BUSY/NODEV`）。
- **三种传输模式**：UART/SPI/I2C/ADC 均提供阻塞 / 中断（IT）/ DMA 三套接口。
- **板级实例化分离**：通用驱动放 `BSP/*.c`；具体引脚/外设/DMA 流在 `board/bsp_*_board.c`，全部宏集中于 `bsp_board_conf.h`。
- **特殊处理**：`bsp_board_init()` 在启动时检测 LED 是否占用 SWD 引脚（PA13/14），若是则直接寄存器操作释放 SWD/JTAG。

详见 [`bsp/bsp_api.md`](bsp/bsp_api.md)。

### 4.2 Middleware 层

承上启下，分为**接口（平台无关）**与**实现（平台相关）**两部分：

| 子目录 | 角色 | 依赖 |
|--------|------|------|
| `mw.h` | 对 APP 暴露的统一接口声明 | — |
| `platform/mw_*_stm32.c` | `mw.h` 在 STM32 上的实现（调 BSP） | BSP |
| `device/imu` | ICM-42688 驱动 + `imu_dev` 抽象 + `attitude` 姿态服务 | `mw_spi` / utils |
| `device/mag` | `mag_dev` 前端抽象 + QMC5883 I2C 后端驱动 | `mw_i2c` |
| `device/baro` | `baro_dev` 前端抽象 + SPL06/SPA06 I2C 后端驱动（按 ID 自动识别） | `mw_i2c` |
| `device/button` | 按键状态机 | `mw_gpio`（句柄由 APP 传入） |
| `algorithm/eskf` | 中间层状态估计算法库，当前接入校准/旋转后的 IMU 数据做名义状态预测；具体观测模型放在 `obs_update/`（观测更新） | `utils/math` |
| `storage/param` | Flash 参数缓存（双扇区乒乓 + CRC） | `bsp_flash` |
| `utils/*` | 纯算法（Mahony / 校准 / 向量 / CRC / 日志），**不依赖 BSP/OS** | — |
| `os/os_task` | `mw_os_*` 封装 FreeRTOS/CMSIS-RTOS v2 | cmsis_os2 |

核心机制：
- **设备 getter**：APP 通过 `mw_get_led_status()` / `mw_get_imu()` 等取得句柄，不关心底层实例如何创建。
- **IMU 三态读取**：`mw_imu_read()` 返回 `APP_OK`（有新样本）/ `APP_NO_DATA`（FIFO 本拍为空，正常）/ `APP_ERR`（通信错误），区分跳帧与故障。
- **非阻塞日志**：`debug.c` 产生日志 → `mw_log_port` 压入 2KB 环形缓冲 → 最低优先级 `logTask` 整块 drain 到串口，采集/控制线程永不被串口阻塞。

详见 [`middleware/platform_layer.md`](middleware/platform_layer.md)、[`middleware/imu_attitude.md`](middleware/imu_attitude.md)、[`middleware/logging.md`](middleware/logging.md)、[`middleware/param_storage.md`](middleware/param_storage.md)。

### 4.3 APP 层

完全平台无关的业务逻辑层。当前实现聚焦在 **IMU 姿态解算 + ESKF 状态估计 + 磁力计验证 + 校准 + 参数持久化**，并保留若干外设演示应用：

| 模块 | 形态 | 状态 | 功能 |
|------|------|------|------|
| `app_imu` | 独立线程 250Hz | 启用 | 读 IMU → 应用校准/旋转 → 消费磁力计快照 → Mahony 9/6 轴解算 + ESKF 名义状态预测 |
| `app_imu_cal` | 状态机 | 启用 | 长按 3s 触发陀螺 + 加速度六面校准 |
| `app_mag_cal` | 10ms tick 内 20ms 采样 | 启用 | 单击后长按触发磁力计校准，成功后保存参数 |
| `app_imu_param` / `app_mag_param` / `app_pid_param` / `app_param` | 参数 group | 启用 | Flash 持久化注册/加载/保存 |
| `app_mag_monitor` | 10ms tick 内 20ms 采样 / 1Hz 打印 | 启用 | 读 QMC5883 → 发布 app_mag_fusion 快照 → 打印 raw/uT/cal/状态 |
| `app_gps_monitor` | 10ms tick / 1Hz 打印 | 启用 | 排空 GPS 串口 → NMEA/UBX 前端解析 → 打印 fix/经纬高/速度/原始快照 |
| `app_baro_monitor` | 10ms tick（读 ~30ms）/ 1Hz 打印 | 启用 | 读 SPL06/SPA06 → 补偿 → 打印气压/温度/海拔/原始值 |
| `app_mavlink_monitor` | 10ms tick / 1Hz 打印 | 启用 | 排空 MAVLink 串口 → v1/v2 帧解析 → 打印心跳/统计 |
| `app_crsf_monitor` | 10ms tick / 1Hz 打印 | 库中 | CRSF/ELRS 接收机验证，代码在库，当前 `freertos.c` 未实例化 |
| `app_key` | 10ms tick | 启用 | 按键事件 → 转发给 IMU / 磁力计校准 |
| `app_led` | 10ms tick | 启用 | 1Hz 状态灯心跳 |
| `app_uart` / `app_pwm` / `app_adc` | 10ms tick | 默认关闭 | 外设演示（在 `freertos.c` 中注释） |

详见 [`app/applications.md`](app/applications.md)。

---

## 五、运行时模型（FreeRTOS）

启动序列（`main.c`）：

```
early_heartbeat_init()      // HAL_Init 前手动点亮 PA0 心跳，验证程序运行
HAL_Init() → SystemClock_Config()   // 168MHz（HSE 8MHz ×PLL）
bsp_board_init()            // 板级外设初始化（GPIO/UART/PWM/ADC/I2C/SPI）
mw_init()                   // Middleware 初始化（设备映射/IMU/姿态/参数/日志后端）
app_param_init_and_load()   // 注册所有参数 group 并从 Flash 加载（RTOS 启动前）
osKernelInitialize() → MX_FREERTOS_Init() → osKernelStart()
```

三个 FreeRTOS 线程（`freertos.c`）：

| 线程 | 优先级 | 栈 | 周期 | 职责 |
|------|--------|-----|------|------|
| `imuThread` | AboveNormal | 4KB | 4ms（250Hz） | 读 IMU → 校准 → 读取磁力计快照 → Mahony 9/6 轴姿态解算 + ESKF 状态估计 → 1Hz 节流打印 |
| `defaultTask` | Normal | 2KB | 10ms | USB 初始化、LED/按键/磁力计/气压计监控、GPS/MAVLink 串口接收验证更新（演示应用按需启用） |
| `logTask` | Low（最低） | 1KB | 按需 | drain 日志环形缓冲到串口，被高优先级随时抢占 |

> 设计取舍：把高频确定性任务（IMU 250Hz）独立成高优先级线程并用绝对节拍 `mw_os_delay_until_ms()`；把不确定耗时的串口输出降到最低优先级，避免日志阻塞拖累姿态解算（曾导致成簇空读）。

---

## 六、命名规范

| 层级 | 前缀 | 示例 |
|------|------|------|
| BSP 层 | `bsp_` | `bsp_gpio_init()`, `bsp_spi_transmit_receive()` |
| Middleware 接口 | `mw_` | `mw_get_imu()`, `mw_pwm_set_duty()`, `mw_attitude_update_raw()` |
| Middleware 设备/型号 | 型号名 | `icm42688_create()`, `button_tick()`, `mahony_update_6()` |
| Middleware 参数 | `mw_param_` | `mw_param_register()`, `mw_param_save_all()` |
| Middleware OS 封装 | `mw_os_` | `mw_os_task_create()`, `mw_os_delay_until_ms()` |
| 日志 | `MW_LOG_*` / `mw_log_` | `MW_LOG_I("IMU", ...)` |
| APP 层 | `app_` | `app_imu_init()`, `app_key_update()` |
| 返回码 | `_t` 后缀 | `bsp_ret_t`, `app_ret_t`, `mw_param_ret_t` |
| 宏定义 | 全大写下划线 | `BSP_OK`, `APP_IMU_PERIOD_MS` |

---

## 七、与参考框架对比

| 特性 | Betaflight | ArduPilot | 本框架 |
|------|-----------|-----------|--------|
| 分层架构 | 驱动 + 飞控核心（扁平） | AP_HAL + 库 + 机型（深度分层） | BSP + Middleware + APP（三层 + 平台子层） |
| 硬件抽象 | CMSIS-HAL 混合 | AP_HAL 多后端 | BSP 句柄式封装 + `platform/` 子层 |
| 传感器抽象 | drivers/ + sensors/ | AP_* 类层次 | `imu_dev` / `mag_dev` 虚函数表 + 三态读取 |
| 调度模型 | 单线程 + 中断 | 多线程（ChibiOS） | FreeRTOS 多线程（IMU 独立高优先级） |
| 参数系统 | CLI 静态结构 | AP_Param 动态系统 | group 注册 + 双扇区乒乓 + CRC |
| 校准/姿态/状态估计算法 | 自研 | 自研 | 参考 ArduPilot 与 ESKF 参考工程，按当前分层重封装 |
| 复杂度 | 中 | 高 | 低-中（聚焦 IMU 链路，适度分层） |

**定位**：介于 Betaflight（紧凑）与 ArduPilot（完备）之间，当前以「打通 IMU → 校准 → 姿态/状态估计 → 参数持久化」全链路为里程碑，算法按中间层库方式逐步扩展。

---

## 八、未来路线图（尚未实现）

以下模块在早期设计中规划，**当前代码尚未实现**，按优先级列为路线图：

| 方向 | 规划模块 | 说明 |
|------|---------|------|
| 传感器扩展 | 更多气压计（BMP280/MS5611）、磁力计、GPS 后端 | 复用 `mag_dev` / `baro_dev` / `gps_dev` / `*_dev.h` 抽象模式（`device/gps` NMEA/UBX、`device/baro` SPL06/SPA06 已落地） |
| 飞控核心 | `app_pid`、`app_attitude`（角速率/角度环）、`app_mixer`（混控）、`app_failsafe` | 基于已有姿态输出搭建控制链路 |
| 指令/导航 | `app_rc`（遥控解析）、`app_mode`（飞行模式）、`app_arm`、`app_pos_ctrl`、`app_gps_rescue` | 已有 `device/rc`(CRSF/ELRS)、`device/gps` 接收侧，控制/导航消费待建 |
| 通信协议 | `protocol/msp`、`protocol/can(DroneCAN)` | 调用 `bsp_uart`/`bsp_spi`；MAVLink/CRSF 接收已落地于 `device/mavlink`、`device/rc` |
| 工具扩展 | `utils/filter`（低通）、`utils/ringbuffer`、更多 `algorithm/*` 状态估计算法 | — |
| OS 封装扩展 | `os_sem` / `os_mutex` / `os_queue` / `os_timer` | 当前仅实现 `os_task`（任务 + 延时） |
| BSP 扩展 | `bsp_can`、独立 `bsp_timer`/`bsp_dma`/`bsp_int` 模块 | 当前 DMA/中断在各驱动内部处理 |

> 路线图模块在文档中以表格形式标注，源码尚不存在。新增模块时请同步更新本节与对应层的 `requirements.md`。

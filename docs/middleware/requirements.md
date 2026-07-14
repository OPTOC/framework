# Middleware 层规范（现状）

## 一、职责

中间层承上启下：对 APP 提供**统一、平台无关**的接口（`mw.h` 及各设备/工具头），内部调用 BSP 实现具体功能。芯片相关实现集中在 `platform/`。

## 二、目录结构（已实现）

```
Middleware/
├── mw.h                       # 对 APP 暴露的统一接口声明（设备 getter + 操作）
├── platform/                  # 平台实现（STM32）——换芯片替换此目录
│   ├── mw_stm32.c             # mw_init() 总入口，按序初始化各子模块
│   ├── mw_gpio_stm32.c/h      # GPIO 适配（LED/按键句柄）
│   ├── mw_uart_stm32.c/h      # UART 适配 + mw_printf + 整块原始发送
│   ├── mw_pwm_stm32.c/h       # PWM 适配（0~100% ↔ BSP 占空比）
│   ├── mw_adc_stm32.c/h       # ADC 适配
│   ├── mw_time_stm32.c/h      # 时间戳 ms/us
│   ├── mw_spi_stm32.c/h       # SPI 总线适配（供 IMU），软件 NSS
│   ├── mw_i2c_stm32.c/h       # I2C 总线适配（供磁力计等低速传感器）
│   ├── mw_imu_stm32.c/h       # IMU 设备封装 + 三态读取
│   ├── mw_mag_stm32.c/h       # 磁力计设备封装 + QMC5883 默认实例
│   └── mw_log_port.c/h        # 非阻塞日志后端（环形缓冲 + drain 任务）
├── device/
│   ├── imu/                   # imu_dev.h 抽象 + icm42688 驱动 + attitude 姿态服务
│   ├── mag/                   # mag_dev.h 抽象 + qmc5883 后端驱动
│   ├── gps/                   # gps_dev.h 前端 + gps_nmea/gps_ublox 协议后端
│   ├── baro/                  # baro_dev.h 前端 + spl06 后端（SPL06/SPA06 自动识别）
│   ├── serial/                # serial_manager：串口协议表（Serial0..3 映射外设/协议/波特率）
│   ├── rc/                    # elrs_receiver：CRSF/ELRS 接收机帧解析
│   ├── mavlink/               # mavlink_receiver：MAVLink v1/v2 帧接收 + CRC
│   └── button/                # 按键状态机
├── algorithm/                 # 中间层软件算法库，不归属于具体设备驱动
│   └── eskf/                  # ESKF 状态估计，obs_update 内按 gravity/GPS/MAG 拆分观测更新
├── storage/
│   └── param.c/h              # Flash 参数缓存（双扇区乒乓 + CRC32）
├── utils/                     # 纯算法，不依赖 BSP/OS
│   ├── mahony.c/h             # Mahony 互补滤波
│   ├── accel_calibrator.c/h   # 加速度计六面椭球拟合
│   ├── gyro_calibrator.c/h    # 陀螺仪静置零偏
│   ├── mag_calibrator.c/h     # 磁力计 hard-iron + scale 校准
│   ├── crc.c/h                # CRC32-IEEE
│   ├── debug.c/h              # 分级日志框架
│   └── math/                  # vector3/rotation/quat/matrix3/math_utils
└── os/
    └── os_task.c/h            # mw_os_* 任务创建 + 相对/绝对周期延时
```

## 三、分层与抽象规则

1. **接口与实现分离**：`mw.h` 平台无关；具体实现在 `platform/mw_*_stm32.c`，换芯片替换此目录。
2. **设备 getter**：APP 通过 `mw_get_xxx()` 取不透明句柄，不感知底层创建过程。
3. **统一设备抽象**：同类设备用虚函数表（如 `imu_dev_t` 的 `ops`），便于扩展不同型号。
4. **algorithm 独立于设备**：`algorithm/` 存放 ESKF 等软件算法库，可依赖 `utils/math`，但不直接调用 BSP/HAL/RTOS，也不绑定具体 IMU 驱动。
5. **utils 零依赖**：`utils/`（数学/校准/CRC/日志格式化等基础工具）不调用 BSP/OS，可独立单元测试。
6. **OS 收敛**：FreeRTOS/CMSIS-RTOS v2 细节封装在 `os/mw_os_*`，APP 不直接 include RTOS 头。
7. **无动态分配**：句柄取自静态池；参数/校准缓冲均为静态。

## 四、关键机制

- **IMU 三态读取**：`mw_imu_read()` → `APP_OK` / `APP_NO_DATA`（FIFO 本拍空，正常）/ `APP_ERR`（通信错误）。见 [`imu_attitude.md`](imu_attitude.md)。
- **磁力计前后端与校准**：APP 通过 `mw_get_mag()` / `mw_mag_read()` 访问 `mag_dev` 前端，当前后端为 I2C1(PB8/PB9) 上的 QMC5883；`mag_calibrator` 负责采样去重、覆盖度检查、球拟合和参数输出。见 [`mag.md`](mag.md)。
- **GPS 前后端与协议识别**：`device/gps` 采用前端 `gps_dev` + NMEA/UBX 后端，输出协议无关的定点定位状态 `gps_state_t`；`GPS_PROTOCOL_AUTO` 下两个后端并行观察字节流，先出有效帧者被锁定。串口经 `device/serial` 的 SerialManager 按协议号 `SERIAL_PROTOCOL_GPS` 查找（当前 Serial3 = UART5，115200）。见 [`gps.md`](gps.md)。
- **气压计前后端与自动识别**：`device/baro` 采用前端 `baro_dev` + SPL06 后端，`mw_baro_read()` 三态返回 `baro_data_t`（Pa/℃/m）。后端按芯片 ID 自动识别 SPL06(0x10)/SPA06(0x11)，后台连续测量约 32Hz，APP 轮询节拍与之对齐。与磁力计共用 I2C1(PB8/PB9)，地址 0x76。见 [`baro.md`](baro.md)。
- **串口协议接收（RC/MAVLink/GPS）**：`device/serial` 维护 Serial0..3 到外设/协议/波特率的映射；`device/rc`(CRSF/ELRS)、`device/mavlink`、`device/gps` 为逐字节帧解析后端，APP 侧对应 `app_*_monitor` 验证应用。
- **ESKF 算法库**：`APP/app_imu` 把已校准、已旋转的 IMU 物理量送入 `Middleware/algorithm/eskf`；算法内部负责数据预处理、预测、观测更新调度、具体观测模型、Kalman 公式和误差注入。见 [`eskf.md`](eskf.md)。
- **非阻塞日志**：生产者微秒级入环形缓冲，最低优先级 `logTask` 整块 drain，采集线程不被串口阻塞。见 [`logging.md`](logging.md)。
- **掉电安全参数**：双扇区乒乓 + CRC32，写一半掉电旧数据完好。见 [`param_storage.md`](param_storage.md)。

## 五、相关文档

- [`platform_layer.md`](platform_layer.md) — 平台适配层细节
- [`imu_attitude.md`](imu_attitude.md) — IMU 驱动 + 姿态解算
- [`imu_calibration.md`](imu_calibration.md) — 校准算法与流程
- [`mag.md`](mag.md) — 磁力计抽象与 QMC5883 驱动
- [`gps.md`](gps.md) — GPS/GNSS 前后端与 NMEA/UBX 协议解析
- [`baro.md`](baro.md) — 气压计前后端与 SPL06/SPA06 驱动
- [`eskf.md`](eskf.md) — 中间层 ESKF 算法库
- [`logging.md`](logging.md) — 日志系统
- [`param_storage.md`](param_storage.md) — 参数存储

## 六、路线图（尚未实现）

| 方向 | 模块 |
|------|------|
| 传感器 | 更多气压计(BMP280/MS5611)、GPS/磁力计后端（`device/gps` NMEA/UBX、`device/baro` SPL06/SPA06 已落地） |
| 协议 | `protocol/msp`、`protocol/can`（MAVLink/CRSF 接收已落地于 `device/mavlink`、`device/rc`） |
| 工具/算法 | `utils/filter`(低通)、`utils/ringbuffer`、更多 `algorithm/*` 观测更新模块 |
| OS 封装 | `os_sem` / `os_mutex` / `os_queue` / `os_timer`（当前仅 `os_task`） |

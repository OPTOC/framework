# 框架需求总览（现状）

## 一、架构分层

```
APP Layer        ← 应用层（平台无关，只调用 Middleware）
Middleware Layer ← 中间层（抽象接口 mw.h + 平台实现 platform/ + 设备/算法/存储/工具/OS封装）
BSP Layer        ← 板级抽象层（句柄式驱动 + board/ 板级实例，直接操作 HAL）
芯片库 / RTOS    ← CMSIS + STM32F4 HAL + FreeRTOS + USB
```

## 二、依赖规则

- **单向依赖**：APP → Middleware → BSP → 芯片库/RTOS。
- **禁止反向依赖**：BSP 不 include Middleware/APP；Middleware 平台无关实现不 include BSP/HAL/RTOS，公共返回码与基础类型可复用 `APP/app.h`。
- **禁止跨层**：APP 不直接调用 BSP/HAL/RTOS；OS 细节由 `Middleware/os/mw_os_*` 封装。
- **平台隔离**：芯片相关实现集中在 `BSP/` 与 `Middleware/platform/`，换芯片只动这两处。

## 三、模块划分（已实现）

| 层 | 目录 | 已实现核心 |
|----|------|-----------|
| APP | `APP/` | IMU 250Hz 姿态/状态估计线程、磁力计 20ms 融合快照 + 1Hz 监控、IMU 六面校准、参数持久化、按键、LED/UART/PWM/ADC 演示 |
| Middleware | `Middleware/` | mw.h 接口 + platform 适配；ICM-42688 驱动 + imu_dev；QMC5883 驱动 + mag_dev；Mahony 6/9 轴姿态；algorithm/eskf；param 双扇区乒乓；校准/向量/CRC/日志；mw_os 任务封装 |
| BSP | `BSP/` | GPIO/UART/PWM/ADC/I2C/SPI/Flash 句柄式驱动 + 板级实例 |
| 芯片库/RTOS | `Core/` `Drivers/` `Middlewares/` | HAL、FreeRTOS(CMSIS-RTOS v2)、USB CDC |

## 四、文档索引

| 文档 | 描述 |
|------|------|
| [`README.md`](README.md) | 文档总索引与阅读路径 |
| [`frame_design.md`](frame_design.md) | 三层架构、目录结构、运行时模型、路线图 |
| [`module_api.md`](module_api.md) | 各层公共 API 速查 |
| [`build_requirements.md`](build_requirements.md) | Makefile 构建说明 |
| [`porting_guide.md`](porting_guide.md) | 跨芯片/换板移植指南 |
| [`bsp/requirements.md`](bsp/requirements.md) · [`bsp/bsp_api.md`](bsp/bsp_api.md) | BSP 层规范与完整 API |
| [`middleware/requirements.md`](middleware/requirements.md) | 中间层规范与目录 |
| [`middleware/platform_layer.md`](middleware/platform_layer.md) | 平台适配层（mw_*_stm32） |
| [`middleware/imu_attitude.md`](middleware/imu_attitude.md) | IMU 驱动 + 姿态解算 |
| [`middleware/imu_calibration.md`](middleware/imu_calibration.md) | IMU 校准（陀螺 + 加速度六面） |
| [`middleware/mag.md`](middleware/mag.md) | 磁力计抽象 + QMC5883 驱动 |
| [`middleware/eskf.md`](middleware/eskf.md) | 中间层 ESKF 算法库 |
| [`middleware/logging.md`](middleware/logging.md) | 非阻塞日志系统 |
| [`middleware/param_storage.md`](middleware/param_storage.md) | Flash 参数缓存存储 |
| [`app/requirements.md`](app/requirements.md) · [`app/applications.md`](app/applications.md) | APP 层规范与应用说明 |
| [`os/requirements.md`](os/requirements.md) | OS 封装规范 |

> 部分早期需求文档曾描述未实现模块，现已改写为「现状 + 路线图」；未实现部分统一见各文档的「路线图」小节与 [`frame_design.md`](frame_design.md) §八。

# 文档索引

STM32F405 飞控框架文档。本目录描述**当前已实现**的框架现状（as-built）；各文档末尾的「路线图」小节列出已规划但尚未落地的模块。

## 阅读路径

**初次了解** → [`frame_design.md`](frame_design.md)（架构/目录/运行时/路线图） → [`module_api.md`](module_api.md)（API 速查）。

**二次开发** → 按层查看下表对应文档。

**移植到新板/新芯片** → [`porting_guide.md`](porting_guide.md) + [`build_requirements.md`](build_requirements.md)。

## 文档地图

| 文档 | 内容 |
|------|------|
| [`requirements.md`](requirements.md) | 框架需求总览、分层依赖规则、文档索引 |
| [`frame_design.md`](frame_design.md) | 三层架构、目录结构、运行时模型、命名规范、路线图 |
| [`module_api.md`](module_api.md) | BSP / Middleware / APP 各层公共 API 速查 |
| [`build_requirements.md`](build_requirements.md) | Makefile 构建、编译选项、烧录 |
| [`porting_guide.md`](porting_guide.md) | 换板/换芯片移植步骤与验收 |
| **BSP 层** | |
| [`bsp/requirements.md`](bsp/requirements.md) | BSP 层规范、初始化顺序 |
| [`bsp/bsp_api.md`](bsp/bsp_api.md) | GPIO/UART/PWM/ADC/I2C/SPI/Flash 完整 API + 引脚表 |
| **Middleware 层** | |
| [`middleware/requirements.md`](middleware/requirements.md) | 中间层规范、目录、关键机制 |
| [`middleware/platform_layer.md`](middleware/platform_layer.md) | 平台适配层（mw_*_stm32）、mw_init、IMU 三态读取 |
| [`middleware/imu_attitude.md`](middleware/imu_attitude.md) | imu_dev 抽象 + ICM-42688 驱动 + Mahony 6/9 轴姿态 |
| [`middleware/imu_calibration.md`](middleware/imu_calibration.md) | 陀螺零偏 + 加速度六面校准算法与流程 |
| [`middleware/mag.md`](middleware/mag.md) | 磁力计前后端抽象 + QMC5883 I2C 驱动 + 磁力计校准 |
| [`middleware/gps.md`](middleware/gps.md) | GPS/GNSS 前后端 + NMEA/UBX 协议解析 + 串口接收验证 |
| [`middleware/baro.md`](middleware/baro.md) | 气压计前后端 + SPL06/SPA06 驱动 + 补偿/海拔/轮询节拍 |
| [`middleware/eskf.md`](middleware/eskf.md) | 中间层 ESKF 算法库、观测更新拆分、配置宏与 APP 对接 |
| [`middleware/logging.md`](middleware/logging.md) | 非阻塞日志系统（环形缓冲 + drain 任务） |
| [`middleware/param_storage.md`](middleware/param_storage.md) | Flash 参数缓存（双扇区乒乓 + CRC） |
| **APP 层** | |
| [`app/requirements.md`](app/requirements.md) | APP 层规范、应用模式、数据流 |
| [`app/applications.md`](app/applications.md) | 各应用功能、启用状态、启动序列 |
| **OS 层** | |
| [`os/requirements.md`](os/requirements.md) | mw_os_* 封装、线程一览、绝对节拍 |

## 框架速览

- **芯片**：STM32F405RGT6（Cortex-M4F，168MHz，1MB Flash）
- **构建**：Makefile + arm-none-eabi-gcc
- **RTOS**：FreeRTOS（CMSIS-RTOS v2），三线程（IMU 250Hz / default 10ms / log 最低优先级）
- **已打通链路**：ICM-42688 → 校准（陀螺+六面）→ Mahony 6/9 轴姿态 + ESKF 名义状态；QMC5883 → 20ms 融合快照 + 1Hz 磁力计监控打印 + 按键触发校准；SPL06/SPA06 气压计与 GPS(NMEA/UBX) 接收验证；Flash 参数持久化
- **分层**：`APP → Middleware（接口 mw.h + 平台 platform/）→ BSP（驱动 + board/）→ HAL/RTOS`

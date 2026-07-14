# HANDOFF

更新时间：2026-07-14

当前分支：`new_hal`

最近提交：`e6d20c9 优化 BSP 文档注释与 UART 异步处理`

## 1. 项目目标和当前进度

本项目是基于 STM32F405 的飞控/导航基础框架，目标是形成清晰的 `BSP -> Middleware -> APP` 分层架构，逐步接入 IMU、磁力计、气压计、GPS、串口协议、姿态解算和 ESKF 状态估计。

当前工程已经可以正常编译，最近一次构建产物为：

```text
text=134524 data=768 bss=49432
```

当前主要运行模型：

- `imuThread`：250Hz，高优先级，负责 IMU 读取、校准数据处理、Mahony 姿态、ESKF 预测与状态打印。
- `defaultTask`：10ms，负责 USB 初始化、LED、按键、磁力计、气压计、GPS、MAVLink 监控应用更新。
- `logTask`：最低优先级，负责非阻塞日志 drain，避免日志输出拖慢采样线程。

## 2. 已完成的修改

- 完成基础 BSP 外设封装：GPIO、UART、PWM、ADC、I2C、SPI、Flash。
- 完成板级配置集中化：`BSP/board/bsp_board_conf.h` 统一管理外设、引脚、协议、安装方向和传感器配置。
- 完成 IMU 接入：ICM-42688，支持原始读取、坐标旋转、校准参数、Mahony 姿态解算和 ESKF 输入。
- 完成 IMU 校准：陀螺静态校准、加速度六面校准，按键长按触发，参数保存到 Flash。
- 完成 ESKF 重构：放入 `Middleware/algorithm/eskf/`，拆分数据处理、预测、更新、Kalman 公式、观测更新等文件。
- 完成磁力计接入：QMC5883，I2C1 PB8/PB9，前后端分离，支持坐标旋转、校准、平放航向和倾斜补偿航向。
- 完成 Mahony 9 轴融合：通过 `app_mag_fusion` 做线程间快照同步，避免 IMU 线程直接访问磁力计任务数据。
- 完成串口管理器：参考 ArduPilot SerialManager 思路，通过 `Serial0..3` 映射串口外设、协议和波特率。
- 完成 MAVLink 接入：`Serial2 = USART6 PC6/PC7`，默认 460800，支持 1Hz 统计打印。
- 完成 GPS 接入：`Serial3 = UART5 PC12/PD2`，默认 115200，支持 NMEA / UBX / AUTO，前后端分离。
- 完成气压计接入：SPL06/SPA06，I2C1 PB8/PB9，前后端分离，支持气压、温度、标准大气海拔打印。
- 完成日志后端优化：支持 USB CDC / UART / 双发，默认 USB CDC，日志生产者不阻塞高频线程。
- 完成 MAVLink 官方库子模块引入：`Middlewares/Third_Party/MAVLink/c_library_v2`。
- 最近一次优化：补齐 BSP 文档和模块 API 文档，修复 UART IT/DMA 异步缓冲区复用问题，UART 设备池从 4 扩展到 8。

## 3. 重要决定及原因

- 驱动采用前后端分离：APP 只依赖统一前端接口，后续新增芯片时只加后端驱动，减少业务层修改。
- 串口协议通过 board 宏配置：协议切换集中在 `bsp_board_conf.h`，APP 按 `SERIAL_PROTOCOL_*` 查找串口，避免硬编码 USARTx。
- ESKF 放在 `Middleware/algorithm/eskf/`：ESKF 是通用算法能力，不属于 IMU 驱动或 APP，后续 GPS/MAG/Baro 观测可继续扩展。
- 数学工具放在 `Middleware/utils/math/`：向量、矩阵、四元数和旋转函数保持平台无关，便于复用和单元测试。
- 磁力计到 Mahony 使用快照同步：磁力计在 `defaultTask` 读取，IMU 在高频线程融合，使用快照能避免跨线程直接共享半更新数据。
- 日志采用非阻塞队列：串口/USB 输出耗时不可控，必须放到低优先级任务，避免破坏 250Hz IMU 节拍。
- GPS 状态采用整数定点：经纬度、海拔、速度、航向采用飞控常见定点格式，降低跨模块传递和日志输出的不确定性。
- 官方 MAVLink 库用 Git 子模块管理：迁移时可以自动拉取，避免把第三方大库混入业务提交。

## 4. 尚未解决的问题

- GPS 真实模块长时间测试仍需继续，包括 NMEA/UBX AUTO 锁定、定位质量、丢包和异常帧统计。
- 气压计当前按标准大气模型反推海拔，尚未加入地面基准气压校准。
- ESKF 当前主要接入 IMU/重力相关观测，GPS/MAG/Baro 观测融合仍需按实际传感器质量继续完善。
- CRSF/ELRS 接收代码仍保留，但当前板级默认 `Serial2` 配置为 MAVLink；如要恢复 ELRS，需要切换 `BSP_SERIAL2_PROTOCOL` 和波特率。
- UART IT/DMA 公共 API 已修复缓冲区复用和中断分流问题，但当前板级串口仍默认使用 blocking + RXNE FIFO，IT/DMA 多串口硬件场景还需实测。
- 参考工程子模块 `reference/ardupilot`、`reference/betaflight`、`reference/inav` 很大，迁移时可按需拉取，不是当前构建必需项。

## 5. 下一步操作

1. 在新电脑上安装交叉编译工具链，确认 `arm-none-eabi-gcc`、`make` 可用。
2. 克隆仓库并拉取必要子模块，至少需要 MAVLink 官方库。
3. 运行 `make -j8` 验证构建。
4. 烧录 `build/framework.hex` 或 `build/framework.bin` 到 STM32F405 板。
5. 打开 USB CDC 日志或 UART1 调试口，确认系统启动日志。
6. 按硬件逐项验证：IMU、磁力计、气压计、GPS、MAVLink。
7. 如果更换板子或安装方向，优先修改 `BSP/board/bsp_board_conf.h` 中的引脚、串口协议、`BSP_IMU_ROTATION`、`BSP_MAG_ROTATION`。
8. 后续优先完善 GPS/MAG/Baro 到 ESKF 的观测融合，并补充对应文档和参数配置说明。

## 6. 关键文件路径和运行命令

关键源码路径：

- `BSP/board/bsp_board_conf.h`：板级引脚、串口协议、传感器、安装方向配置。
- `BSP/bsp_uart.c`：UART BSP、RXNE FIFO、IT/DMA 异步接口。
- `BSP/board/bsp_uart_board.c`：按 `BSP_SERIAL_PORT_TABLE` 初始化 UART 并注册 SerialManager。
- `Middleware/device/serial/`：SerialManager。
- `Middleware/device/mavlink/`：MAVLink 接收解析。
- `Middleware/device/gps/`：GPS 前端、NMEA 后端、UBX 后端。
- `Middleware/device/baro/`：气压计前端、SPL06/SPA06 后端。
- `Middleware/device/mag/`：磁力计前端、QMC5883 后端。
- `Middleware/algorithm/eskf/`：ESKF 算法库。
- `Middleware/utils/math/`：向量、矩阵、四元数、旋转数学工具。
- `Middleware/platform/mw_log_port.c`：非阻塞日志后端。
- `APP/app_imu.c`：IMU 线程、姿态、ESKF 输入。
- `APP/app_mag_monitor.c`：磁力计读取、校准应用、航向打印、融合快照发布。
- `APP/app_gps_monitor.c`：GPS 串口接收验证。
- `APP/app_mavlink_monitor.c`：MAVLink 串口接收验证。
- `APP/app_baro_monitor.c`：气压计读取验证。
- `Core/Src/freertos.c`：任务创建和 APP 更新调度。
- `docs/README.md`：文档入口。
- `docs/frame_design.md`：整体架构。
- `docs/app/applications.md`：APP 启用状态与运行模型。
- `docs/bsp/bsp_api.md`：BSP API 和板级引脚表。
- `docs/middleware/`：中间层模块说明。

迁移和构建命令：

```powershell
git clone --recurse-submodules <repo-url> framework
cd framework
git checkout new_hal
git submodule update --init --recursive Middlewares/Third_Party/MAVLink/c_library_v2
make -j8
```

如果没有使用 `--recurse-submodules` 克隆，也可以在仓库内执行：

```powershell
git submodule update --init --recursive Middlewares/Third_Party/MAVLink/c_library_v2
```

如果需要查看参考工程源码，再按需拉取：

```powershell
git submodule update --init reference/ardupilot
git submodule update --init reference/betaflight
git submodule update --init reference/inav
```

常用检查命令：

```powershell
git status --short
git log --oneline -10
git diff --check -- . ':!build'
make clean
make -j8
arm-none-eabi-size build/framework.elf
```

可选烧录命令，取决于本机是否安装 STM32CubeProgrammer：

```powershell
STM32_Programmer_CLI -c port=SWD -w build/framework.hex -v -rst
```

串口/日志查看：

- 默认日志出口为 USB CDC，插 USB 后在系统设备管理器中查找虚拟串口。
- 早期启动日志或异常路径可能仍从 UART1 调试口输出，UART1 引脚为 PA9/PA10，默认 115200。
- MAVLink 默认接 UART6 PC6/PC7，460800。
- GPS 默认接 UART5 PC12/PD2，115200。
- I2C1 PB8/PB9 当前挂 QMC5883 和 SPL06/SPA06。

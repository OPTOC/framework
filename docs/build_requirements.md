# 构建说明（现状）

## 一、构建系统

当前以 **STM32CubeMX 生成的 Makefile** 为主构建系统，工具链为 `arm-none-eabi-gcc`（GNU Arm Embedded）。

> 仓库中存在 `cmake/` 目录与 CMake 相关残留，但**实际构建以根目录 `Makefile` 为准**。若后续切换到 CMake，请同步更新本文档。

## 二、编译目标

```
TARGET   = framework
BUILD_DIR = build/
产物：build/framework.elf  build/framework.hex  build/framework.bin
```

## 三、芯片与编译选项

| 项目 | 值 |
|------|-----|
| MCU | STM32F405RGT6（Cortex-M4F） |
| 编译 flags | `-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard` |
| 宏定义 | `-DUSE_HAL_DRIVER -DSTM32F405xx` |
| 优化 | `-Og`（DEBUG=1，含 `-g -gdwarf-2`） |
| 链接脚本 | `stm32f405rgtx_flash.ld`（FLASH 截断至 768K，预留 sector 10/11 给参数存储） |
| C 库 | `nano.specs`，`-lc -lm -lnosys`，`-u _printf_float`（支持浮点 printf） |

## 四、源码组成（`C_SOURCES`）

Makefile 显式列出参与编译的 `.c`，按层归类：

```
Core/Src/*           # main, freertos, 中断, HAL MSP, system
BSP/*.c              # 通用驱动 + board/ 板级实例
Middleware/platform/*.c   # mw_*_stm32 平台实现 + mw_log_port
Middleware/device/*.c     # icm42688, attitude, button, qmc5883, serial/rc/mavlink
Middleware/algorithm/*.c  # algorithm/eskf 状态估计算法库（含 obs_update 观测更新子目录）
Middleware/storage/*.c    # param
Middleware/utils/*.c      # mahony, debug, crc, accel/gyro/mag 校准, math/vector3, rotation, quat, matrix3
Middleware/os/*.c         # os_task
APP/*.c              # app_led/uart/pwm/adc/imu/key/mag_monitor + 各参数模块
USB_DEVICE/*, Drivers/STM32F4xx_HAL_Driver/Src/*, Middlewares/Third_Party/FreeRTOS/*
```

> **新增 `.c` 文件必须手动加入 `Makefile` 的 `C_SOURCES`**（CubeMX 生成的 Makefile 不会自动扫描目录）。新增头文件目录需加入 `C_INCLUDES`。

## 五、头文件搜索路径（`C_INCLUDES` 摘要）

```
Core/Inc · BSP · BSP/board
Middleware · Middleware/platform · Middleware/device · Middleware/device/imu
Middleware/device/button · Middleware/device/mag · Middleware/algorithm · Middleware/algorithm/eskf · Middleware/algorithm/eskf/obs_update
Middleware/storage · Middleware/utils · Middleware/utils/math · Middleware/os · APP
USB_DEVICE/* · Drivers/* · Middlewares/Third_Party/FreeRTOS/*
```

## 六、常用命令

```bash
make                      # 编译，输出 build/framework.{elf,hex,bin}
make clean                # 删除 build/
make -j8                  # 并行编译
make GCC_PATH=/path/bin   # 指定工具链路径（否则用 PATH 中的 arm-none-eabi-gcc）
```

## 七、烧录

- **DFU**：通过 USB（PA11/PA12）进入 DFU 烧录 `framework.bin`；
- **串口/SWD**：`bsp_board_init()` 在 LED 占用 SWD 引脚（PA13/14）时会**关闭 SWD/JTAG**，此后需用 DFU 或串口烧录，SWD 调试不可用（下次复位前）。

## 八、注意事项

- 不要在 `build/` 中手改文件；增量依赖由 `-MMD -MP` 生成的 `.d` 维护。
- 改动链接脚本 FLASH 长度时，需与 `bsp_board_conf.h` 中 `BSP_FLASH_PARAM_*` 扇区分配保持一致（见 [`middleware/param_storage.md`](middleware/param_storage.md) §3）。

# 移植指南

## 一、移植原则

换芯片时，**只改 BSP 层**，Middleware 和 APP 完全不动。

## 二、移植步骤

### Step 1 — 替换 BSP 实现

```
保留： BSP/bsp_gpio.h     BSP/bsp_spi.h     BSP/bsp_uart.h ...
修改： BSP/board/bsp_board.c
       BSP/board/bsp_board_conf.h
       BSP/bsp_gpio.c     BSP/bsp_spi.c     ...
```

在 `BSP/` 下创建新的芯片目录（如 `BSP/bsp_stm32f7/`），重新实现所有 `bsp_*.c` 文件。

### Step 2 — 修改引脚映射

仅在 `BSP/board/bsp_board_conf.h` 中修改引脚宏定义：

```c
// bsp_board_conf.h
#define BSP_IO_LED_STATUS  GPIO_PIN_5    // 改为新芯片对应引脚
#define BSP_IO_MPU_CS      GPIO_PIN_4    // 改为新芯片对应引脚
#define BSP_IO_UART1_TX    GPIO_PIN_9    // 改为新芯片对应引脚
// ...
```

### Step 3 — 重新生成 Core 层

使用新芯片的 STM32CubeMX 生成 `Core/` 目录，替换原有的 HAL 库文件。

### Step 4 — 修改构建配置

在 `CMakeLists.txt` 中指向新芯片的 BSP 源文件路径和链接脚本。

### Step 5 — 编译验证

确保 Middleware 和 APP 零改动通过编译。

## 三、验收标准

| 检查项 | 预期结果 |
|--------|---------|
| APP 层源码 | 无任何 `#include "bsp_*.h"` |
| Middleware/device 源码 | 仅 `#include "bsp_*.h"`，无 `#include "app_*.h"` |
| BSP 层源码 | 仅 `#include "stm32xxx_hal.h"` 等芯片头文件 |
| 换芯片后 Middleware/APP | 零文件修改，编译通过 |

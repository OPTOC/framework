# 移植指南（现状）

换芯片 / 换板时，改动集中在 **BSP 层**（驱动 + 板级配置）与 **Middleware 平台子层**（`platform/mw_*_stm32.c`）。Middleware 抽象接口（`mw.h`）、`algorithm/` 算法库与 APP 层**零改动**。

---

## 一、改动范围一览

| 范围 | 文件 | 何时改 |
|------|------|--------|
| **板级配置（首选）** | `BSP/board/bsp_board_conf.h` | 同芯片换板/换引脚：只改这里 |
| 板级实例化 | `BSP/board/bsp_*_board.c` | 增删外设实例（如多一路 UART） |
| BSP 通用驱动 | `BSP/bsp_*.c` | 换芯片系列（F4→F7/H7/G4）适配 HAL 差异 |
| 平台适配层 | `Middleware/platform/mw_*_stm32.c` | 换芯片/换 RTOS 时适配 |
| 链接脚本 | `stm32f405rgtx_flash.ld` | 换芯片 Flash 大小/参数区 |
| 构建 | `Makefile` | 改源文件清单/芯片宏/启动文件 |
| CubeMX | `framework.ioc` + `Core/` | 重新生成 HAL 初始化与时钟 |

---

## 二、同芯片换板（最常见）

只改 `BSP/board/bsp_board_conf.h` 中的映射宏，例如：

```c
/* GPIO */
#define BSP_LED_STATUS_PORT   GPIOA
#define BSP_LED_STATUS_PIN    GPIO_PIN_13
#define BSP_BTN_USER_PORT     GPIOB
#define BSP_BTN_USER_PIN      GPIO_PIN_10

/* UART：实例 + TX/RX 引脚 */
/* PWM：TIM 实例 + 通道 + 频率/分辨率（BSP_PWM_FREQ_HZ / BSP_PWM_RESOLUTION） */
/* I2C/SPI：实例 + SCL/SDA 或 SCK/MISO/MOSI/CS + DMA 流/通道 */
/* ADC：实例 + 通道 + DMA */

/* IMU 安装方向（24 种旋转之一） */
#define BSP_IMU_ROTATION      ROTATION_YAW_270
#define BSP_MAG_ROTATION      ROTATION_NONE

/* ESKF 噪声与观测源开关：按传感器数据手册或实测 Allan 方差调整 */
#define BSP_ESKF_OBS_GRAVITY_ENABLE 1

/* Flash 参数扇区 */
#define BSP_FLASH_PARAM_SLOT_A_SECTOR  FLASH_SECTOR_10
#define BSP_FLASH_PARAM_SLOT_B_SECTOR  FLASH_SECTOR_11
#define BSP_FLASH_PARAM_SLOT_A_ADDR    0x080C0000UL
#define BSP_FLASH_PARAM_SLOT_B_ADDR    0x080E0000UL
```

各 `bsp_*_board.c` 会读取这些宏构造 `bsp_xxx_config_t` 并调用 `bsp_xxx_init()`，无需改动驱动代码。

> 若 LED/按键用到 SWD 引脚（PA13/14/15、PB3/4），`bsp_board_init()` 会自动关闭 SWD/JTAG（见 `bsp_board.c`）。

---

## 三、换芯片系列（F4 → F7/H7/G4 等）

1. **CubeMX**：用新芯片重建 `framework.ioc`，生成 `Core/`、时钟配置、启动文件。
2. **HAL 适配**：`BSP/bsp_*.c` 中涉及 HAL 寄存器/句柄差异处适配（如 H7 的 DMA、Flash 扇区不同）。
3. **平台子层**：检查 `Middleware/platform/mw_*_stm32.c`（多数仅转发 BSP，改动少）。
4. **链接脚本 + 参数区**：按新芯片 Flash 大小调整 `LENGTH` 与 `BSP_FLASH_PARAM_*`（见 [`middleware/param_storage.md`](middleware/param_storage.md) §Q5）。
5. **Makefile**：换 `-mcpu`/`-mfpu`、`-DSTM32xxxx`、启动文件、HAL 源清单。

---

## 四、验收标准

| 检查项 | 预期 |
|--------|------|
| APP 层源码 | 无任何 `#include "bsp_*.h"` / `stm32*.h` / `FreeRTOS.h` / `cmsis_os.h` |
| Middleware 平台无关部分（device / algorithm / utils / 公共接口） | 不 include BSP/HAL/RTOS；`algorithm/` 不绑定具体设备，`utils/` 不依赖 BSP/OS |
| 平台子层（`platform/`） | 仅此目录 + BSP 与芯片强相关 |
| 换板（改 `bsp_board_conf.h`） | Middleware/APP 零改动，编译通过 |

---

## 五、移植检查清单

- [ ] `bsp_board_conf.h` 引脚/外设/DMA/时钟全部对应新硬件
- [ ] `BSP_IMU_ROTATION` 与 IMU 实际安装方向一致
- [ ] `BSP_MAG_ROTATION` 与磁力计实际安装方向一致
- [ ] `BSP_ESKF_*` 噪声和观测源开关符合当前硬件与传感器配置
- [ ] 链接脚本 FLASH 长度预留了参数扇区，且与 `BSP_FLASH_PARAM_*` 匹配
- [ ] `Makefile` 芯片宏/启动文件/源清单更新
- [ ] `make` 通过；上电后 PA0 心跳翻转、串口有 `MW_LOG_I` 输出
- [ ] `mw_get_imu()` 非 NULL（IMU WHOAMI 识别成功）

# 磁力计前后端与 QMC5883 驱动

> 路径：`Middleware/device/mag/` + `Middleware/platform/mw_mag_stm32.c`
> 当前硬件：QMC5883，I2C1，PB8=SCL，PB9=SDA，7-bit 地址 `0x0D`。

## 1. 定位

磁力计按前后端分离实现：

- `mag_dev.h` 是统一前端，定义 `mag_data_t`、`mag_dev_t` 和 `mag_read()` 三态返回。
- `qmc5883.c/h` 是 QMC5883 后端驱动，只负责芯片寄存器配置和数据转换。
- `mw_mag_stm32.c` 是 STM32 平台实例化层，当前默认创建 QMC5883，后续新增芯片时在这里按宏选择后端。
- APP 只调用 `mw_get_mag()` / `mw_mag_read()`，不关心具体芯片和 I2C 细节。

## 2. 数据流

```
QMC5883(PB8/PB9 I2C1)
    ↓ BSP/bsp_i2c
mw_i2c_stm32
    ↓
qmc5883 后端驱动
    ↓ mag_dev 前端
mw_mag_stm32
    ↓
app_mag_monitor 1Hz 打印 raw/uT/状态
```

## 3. 配置宏

板级配置位于 `BSP/board/bsp_board_conf.h`：

| 宏 | 默认值 | 说明 |
|----|--------|------|
| `BSP_MAG_ENABLE` | `1` | 是否启用磁力计 |
| `BSP_MAG_DRIVER_QMC5883` | `1` | 当前默认后端 |
| `BSP_MAG_QMC5883_ADDR_7BIT` | `0x0D` | QMC5883 7-bit I2C 地址 |
| `BSP_MAG_QMC5883_ODR` | `QMC5883_ODR_100HZ` | 输出速率 |
| `BSP_MAG_QMC5883_RANGE` | `QMC5883_RANGE_2G` | 量程 |
| `BSP_MAG_QMC5883_OSR` | `QMC5883_OSR_512` | 过采样率 |

`mw_i2c_stm32` 对外使用 7-bit 地址，内部统一转换成 STM32 HAL 所需的左移地址。

## 4. APP 验证

`app_mag_monitor` 挂在 `defaultTask` 10ms 循环里，内部 1000ms 节流读取一次：

```text
[MAG] ok=12 nd=0 err=0 raw=(123,-456,789) uT=(1.03,-3.80,6.58) T=25.0C st=0x01
```

字段含义：

- `ok`：成功读取次数。
- `nd`：状态寄存器未置 DRDY，暂无新数据。
- `err`：I2C 失败或磁场溢出。
- `raw`：芯片原始三轴值。
- `uT`：按当前量程换算后的微特斯拉值。
- `st`：QMC5883 状态寄存器快照。

## 5. 扩展新芯片

新增磁力计芯片时：

1. 在 `Middleware/device/mag/` 下新增后端驱动文件，实现 `mag_dev_t` 的 `init/read/self_test`。
2. 在 `mw_mag_stm32.c` 中按板级宏选择具体后端。
3. 在 `Makefile` 的 `C_SOURCES` 和 `C_INCLUDES` 中加入新文件或目录。
4. APP 不需要改动，仍通过 `mw_mag_read()` 获取 `mag_data_t`。

# Middleware 平台适配层（platform/）

> 路径：`Middleware/platform/mw_*_stm32.c/h`
> 角色：把 `mw.h` 的平台无关接口在 STM32 上**落地实现**（调用 BSP）。换芯片时替换此目录即可，APP 与 Middleware 抽象接口不动。

---

## 1. 总体结构

`mw.h` 声明接口，`platform/` 实现，二者通过设备 getter 衔接：

```
APP ──include mw.h──▶ mw_get_imu() / mw_pwm_set_duty() / ...
                          │ （声明）
                          ▼
        Middleware/platform/mw_stm32.c   ← mw_init() 总入口 + getter 转发
                          │
   ┌──────────┬───────────┼───────────┬───────────┬──────────┬──────────┐
 gpio       uart        pwm/adc      time/spi/i2c imu/mag    log_port
mw_*_stm32.c（各子模块：内部静态设备池 + alloc/getter + 调 BSP）
```

每个子模块持有一个**静态设备池**与若干 `static mw_dev_t dev_xxx`，把 `bsp_board_get_xxx()` 返回的 BSP 句柄装入池中，对上以不透明 `mw_dev_t` 暴露。

---

## 2. 初始化总入口（`mw_stm32.c`）

`mw_init()` 由 `main.c` 在 `bsp_board_init()` 之后调用，按依赖顺序初始化各子模块：

```c
void mw_init(void)
{
    mw_gpio_stm32_init();    /* LED / 按键句柄 */
    mw_uart_stm32_init();    /* 调试串口 / UART2 / printf */
    mw_pwm_stm32_init();     /* 电机 / 舵机 */
    mw_adc_stm32_init();     /* 电池 ADC */
    mw_time_stm32_init();    /* 时间戳（HAL 已就绪，可选） */
    mw_spi_stm32_init();     /* 传感器 SPI 总线 */
    mw_i2c_stm32_init();     /* 传感器 I2C 总线 */
    mw_imu_stm32_init();     /* IMU（依赖 SPI 就绪） */
    mw_mag_stm32_init();     /* 磁力计（依赖 I2C 就绪） */
    mw_attitude_init();      /* 姿态算法（纯算法） */
    mw_param_init();         /* 参数管理器（纯算法） */
    mw_log_port_init();      /* 非阻塞日志后端 */
}
```

`mw.h` 中的 getter（如 `mw_get_imu()`）在此层转发到对应子模块的内部 getter（如 `mw_imu_get_dev_internal()`）。

---

## 3. 各子模块要点

| 子模块 | 实现的 mw.h 接口 | 说明 |
|--------|-----------------|------|
| `mw_gpio_stm32` | `mw_gpio_read/write/toggle`、`mw_get_led_status/_led_error/_btn_user` | 包装 `bsp_gpio_*` |
| `mw_uart_stm32` | `mw_uart_send_string/_char`、`mw_printf`、`mw_get_uart_debug/_uart2` | 另提供 `mw_uart_send_printf_raw()`（整块阻塞发送），供日志 drain 使用 |
| `mw_pwm_stm32` | `mw_pwm_set_duty`(0~100%)、`mw_pwm_get_duty`、`mw_get_pwm_motor/_servo` | 百分比 ×100 → BSP 分辨率 10000 |
| `mw_adc_stm32` | `mw_adc_read_channel`、`mw_get_adc_battery` | 12-bit，附 mV 转换 |
| `mw_time_stm32` | `mw_time_get_ms/_us` | 基于 `HAL_GetTick()` |
| `mw_spi_stm32` | `mw_spi_get_sensor/_aux`、`mw_spi_transmit_receive`、`mw_spi_read_reg/write_reg`、`mw_spi_cs_low/high` | **软件 NSS**：收发前手动拉低 CS、收发后拉高；对 HAL `pRxData==NULL` 用 dummy 缓冲兜底 |
| `mw_i2c_stm32` | `mw_i2c_get_sensor/_aux`、`mw_i2c_mem_read/write`、`mw_i2c_is_ready` | 对 device 层使用 7-bit 地址，内部转换为 STM32 HAL 地址 |
| `mw_imu_stm32` | `mw_get_imu`、`mw_imu_read`、`mw_imu_get_type_name` | 实例化 ICM-42688 + 三态读取，见下 |
| `mw_mag_stm32` | `mw_get_mag`、`mw_mag_read`、`mw_mag_get_type_name` | 默认实例化 QMC5883，见 [`mag.md`](mag.md) |
| `mw_log_port` | 日志后端 | 环形缓冲 + drain 任务；出口可选 UART / USB CDC（`CDC_Transmit_FS`）/ 双发。见 [`logging.md`](logging.md) |

---

## 4. IMU 适配与三态读取（`mw_imu_stm32.c`）

初始化（默认 ±2000dps / ±16g / 1kHz）：

```c
void mw_imu_stm32_init(void)
{
    if (mw_spi_get_sensor() == NULL) { MW_LOG_E("IMU", "no SPI bus"); return; }
    icm42688_config_t cfg = { ICM_GYRO_FS_2000DPS, ICM_ACCEL_FS_16G, ICM_ODR_1KHZ };
    if (icm42688_create(&imu_dev_obj, &imu_priv_obj, &cfg) != 0) return;
    if (imu_init(&imu_dev_obj) != 0) { /* 清零，标记失败 */ return; }
    imu_inited_ok = 1;
}
```

读取把底层三态映射为 APP 层三态：

```c
app_ret_t mw_imu_read(mw_imu_dev_t dev, void *data)
{
    if (!dev || !data) return APP_ERR;
    switch (imu_read((imu_dev_t *)dev, (imu_data_t *)data)) {
    case IMU_READ_OK:     return APP_OK;       /* 有新样本 */
    case IMU_READ_NODATA: return APP_NO_DATA;  /* FIFO 本拍空，正常跳帧 */
    default:              return APP_ERR;      /* SPI 通信/FIFO 错误 */
    }
}
```

> **为何三态**：IMU 以 1kHz 出数，APP 以 250Hz 读 FIFO，本拍可能恰好无新样本（正常），需与真实硬件错误区分，避免把跳帧误报为故障（参见 memory：log_and_imu_read_arch）。

---

## 5. 移植该层

换芯片时：
1. 保持 `mw.h` 与各 `mw_*_stm32.h` 接口签名不变；
2. 仅改 `mw_*_stm32.c` 内对 BSP 的调用与设备池映射；
3. 若换 RTOS，关注 `mw_log_port` 的临界区/任务 API 与 `os/os_task` 实现。

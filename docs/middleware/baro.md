# 气压计前后端与 SPL06/SPA06 驱动

> 路径：`Middleware/device/baro/` + `Middleware/platform/mw_baro_stm32.c` + `APP/app_baro_monitor.c/h`
> 当前硬件：SPL06-001 / SPA06-003，I2C1（与磁力计同一条总线）PB8=SCL，PB9=SDA，7-bit 地址 `0x76`（SDO 拉高为 0x77）。
> 参考 ArduPilot `AP_Baro` / `AP_Baro_SPL06` 的前后端思路与补偿公式。

## 1. 定位

气压计按前后端分离实现，与磁力计（见 [`mag.md`](mag.md)）保持一致的风格：

- `baro_dev.h` 是统一前端，定义 `baro_data_t`、`baro_dev_t`（ops 虚表）和 `baro_read()` 三态返回；
- `spl06.c/h` 是 SPL06/SPA06 后端驱动，负责芯片识别、寄存器配置、校准系数解析与补偿；
- `mw_baro_stm32.c` 是 STM32 平台实例化层，默认创建 SPL06，后续新增芯片时在这里按宏选择后端；
- APP 只调用 `mw_get_baro()` / `mw_baro_read()`，不关心具体芯片和 I2C 细节；
- 一颗驱动按芯片 ID 自动识别 **SPL06(0x10)** 与 **SPA06(0x11)**，与 ArduPilot 同款驱动一致。

## 2. 数据流

```
SPL06/SPA06(PB8/PB9 I2C1, 0x76)
    ↓ BSP/bsp_i2c
mw_i2c_stm32
    ↓
spl06 后端驱动（后台连续测量，气压/温度补偿 → Pa/℃）
    ↓ baro_dev 前端（三态 read）
mw_baro_stm32（三态 → app_ret_t）
    ↓
app_baro_monitor（defaultTask，节拍对齐后台采样率）
    ↓
1Hz 打印 ok/nd/err、气压(Pa)、温度(℃)、海拔(m)、raw、状态寄存器
```

## 3. 统一数据 `baro_data_t`

物理量用浮点直接表达，量纲固定：

| 字段 | 单位 | 说明 |
|------|------|------|
| `pressure_pa` | Pa | 补偿后气压 |
| `temperature_c` | ℃ | 补偿后温度（芯片自热会略高于环境） |
| `altitude_m` | m | 由国际标准大气模型（海平面 101325Pa）反推，**未做地面基准校准**，供验证/相对变化观察 |
| `raw_pressure` / `raw_temp` | — | 24 位有符号原始值，调试用 |
| `status` | — | MODE_AND_STATUS(0x08) 寄存器快照 |
| `timestamp_ms` | ms | 读取时间戳 |

三态返回 `BARO_READ_OK / NODATA / ERR`，语义与 IMU/磁力计一致：`NODATA` 表示本轮还没有新采样（连续模式下 `PRS_RDY` 未置位），不是错误。

## 4. SPL06/SPA06 后端

### 4.1 识别与初始化

1. I2C ACK 探测（快速区分接线/地址错误）；
2. 软复位（写 `0x09` 到 RESET 0x0C）并等待重新上电；
3. 读芯片 ID（0x0D）：`0x10 → SPL06`、`0x11 → SPA06`，其余报 `bad chip_id`；
4. 轮询等待 `SENSOR_RDY | COEF_RDY` 就绪；
5. 读校准系数（SPL06 18 字节 0x10~0x21；SPA06 21 字节 0x10~0x24），按位段拼接 + 二进制补码符号扩展；
6. 配置测量率 32Hz + 过采样（默认 8×，温度用外部 MEMS 源），进入后台连续测量 `MEAS_CTRL_CONT_PT`。

### 4.2 校准系数

| 系数 | 位宽 | SPL06 | SPA06 |
|------|------|-------|-------|
| c0 / c1 | 12 | ✓ | ✓ |
| c00 / c10 | 20 | ✓ | ✓ |
| c01 / c11 / c20 / c21 / c30 | 16 | ✓ | ✓ |
| c31 / c40 | 12 | — | ✓（多一阶补偿项） |

### 4.3 补偿公式

```
Traw_sc = Traw / kT   Praw_sc = Praw / kP     (kP/kT 由过采样率查表，8× = 7864320)
T = c0*0.5 + Traw_sc*c1

SPL06:
  P = c00 + P*(c10 + P*(c20 + P*c30)) + T*(c01 + P*(c11 + P*c21))

SPA06（多 c40/c31 一阶项）:
  P = c00 + P*(c10 + P*(c20 + P*(c30 + P*c40)))
        + T*(c01 + P*(c11 + P*(c21 + P*c31)))
```

海拔：`alt = 44330 * (1 - (P/101325)^0.190295)`。

### 4.4 采样率与轮询节拍

后台连续模式约 **32Hz** 出数（`SPL06_BACKGROUND_SAMPLE_RATE_HZ`，对应 AP 的 `SPL06_BACKGROUND_SAMPLE_RATE`）。**上层轮询节拍应与之对齐**：以高于该速率的频率轮询只会频繁读到 `NODATA`，并不会提高数据新鲜度。

`app_baro_monitor` 默认读取周期 30ms（≈33Hz，贴近 32Hz）。注意 `defaultTask` 以 10ms tick 推进，实际周期按 10ms 量化；若要 `NODATA≈0`，可用 40ms（略慢于出数，每拍必有新帧，只丢弃少量样本，对监控无影响）。

## 5. 前端 API 与 APP

```c
/* 前端（baro_dev.h）：ops 虚表宏 */
int baro_init(dev);  int baro_read(dev, baro_data_t *data);  int baro_self_test(dev);

/* Middleware（mw.h） */
mw_baro_dev_t mw_get_baro(void);                       // 未初始化返回 NULL
app_ret_t     mw_baro_read(mw_baro_dev_t dev, void *data); // data 指向 baro_data_t
const char   *mw_baro_get_type_name(mw_baro_dev_t dev);    // "SPL06" / "SPA06"

/* APP 监控（app_baro_monitor.h） */
void app_baro_monitor_init(app_baro_monitor_t *mon);
void app_baro_monitor_update(app_baro_monitor_t *mon);
```

## 6. 配置

在 `BSP/board/bsp_board_conf.h`：

```c
/* 气压计 SPL06/SPA06（I2C1，与磁力计同总线） */
#define BSP_BARO_ENABLE          1
#define BSP_BARO_DRIVER_SPL06    1
#define BSP_BARO_SPL06_ADDR_7BIT 0x76U    /* SDO 拉高则 0x77 */
#define BSP_BARO_SPL06_PRES_OSR  SPL06_OSR_8X
#define BSP_BARO_SPL06_TEMP_OSR  SPL06_OSR_8X
```

> 换芯片或调整过采样时优先改 BSP 配置，而不是改 APP。SPL06/SPA06 无需区分宏，驱动按芯片 ID 自动识别。

## 7. 扩展新气压计芯片

1. 新增 `<chip>.c/h`，实现 `init/read/self_test` 三个 ops，写入公共 `baro_data_t`；
2. 在 `mw_baro_stm32.c` 按 board 宏选择后端（增加 `#elif` 分支）；
3. 把 `.c` 加入 `Makefile` 的 `C_SOURCES`，并确保 `-IMiddleware/device/baro` 在包含路径中。

## 8. 排障提示

驱动 init 的日志用 `BARO` 标签，开机即打印（日志后端已提前到 `mw_time` 之后初始化）：

| 日志 | 含义 |
|------|------|
| `init OK: SPL06/SPA06 ...` | 成功，随后 1Hz 打印气压 |
| `not ready addr=0x76` | I2C 未 ACK（检查接线/上拉，或地址实为 0x77） |
| `bad chip_id=0xXX` | 有应答但非 0x10/0x11 |
| `sensor/coeffs not ready` | ID 对但状态位未就绪（供电/复位时序） |
| `baro device not found`（来自 monitor） | 上面某步失败，`mw_get_baro()` 返回 NULL |

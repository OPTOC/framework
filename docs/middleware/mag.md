# 磁力计前后端与 QMC5883 驱动

> 路径：`Middleware/device/mag/` + `Middleware/platform/mw_mag_stm32.c`
> 当前硬件：QMC5883，I2C1，PB8=SCL，PB9=SDA，7-bit 地址 `0x0D`。

## 1. 定位

磁力计按前后端分离实现：

- `mag_dev.h` 是统一前端，定义 `mag_data_t`、`mag_dev_t` 和 `mag_read()` 三态返回。
- `qmc5883.c/h` 是 QMC5883 后端驱动，只负责芯片寄存器配置和数据转换。
- `mw_mag_stm32.c` 是 STM32 平台实例化层，当前默认创建 QMC5883，后续新增芯片时在这里按宏选择后端。
- APP 只调用 `mw_get_mag()` / `mw_mag_read()`，不关心具体芯片和 I2C 细节。
- 校准逻辑拆在 `Middleware/utils/mag_calibrator.c/h`，APP 层只负责编排读取、触发和保存。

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
app_mag_monitor 20ms 读取 + app_mag_fusion 发布机体系磁场快照
    ↓
app_mag_monitor 1Hz 打印 raw/uT/body/航向/状态
    ↓
imuThread 读取 app_mag_fusion 快照，未过期则 Mahony 9 轴，否则退回 6 轴

按键“单击后长按”
    ↓
app_mag_cal
    ↓ 20ms 读取并送入样本
mag_calibrator
    ↓ 成功后写入
app_mag_param → mw_param_save_all()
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
| `BSP_MAG_ROTATION` | `ROTATION_NONE` | 磁力计物理坐标系到机体系的安装旋转 |

`mw_i2c_stm32` 对外使用 7-bit 地址，内部统一转换成 STM32 HAL 所需的左移地址。

## 4. 校准模型

磁力计校准参考 ArduPilot `CompassCalibrator` 的核心思路：采样时不只堆数量，而是按空间距离接受样本，并检查姿态覆盖度。当前 STM32 版本先实现资源更轻的 hard-iron + diagonal scale。

校准参数属于**磁力计物理坐标系**，正常使用时顺序为“校准后旋转”：

```text
v = raw_uT - offset_ut
corrected_sensor = M * v
corrected_body   = rotate(corrected_sensor, BSP_MAG_ROTATION)

M = | scale_x  offdiag_z offdiag_y |
    | offdiag_z scale_y  offdiag_x |
    | offdiag_y offdiag_x scale_z  |
```

当前校准器输出 `offset_ut` 和 `scale`，`offdiag` 保留为 0，后续移植完整椭球软铁矩阵时可复用同一参数布局。不要在校准采样阶段先做坐标旋转，否则保存的 offset/scale 坐标系会和 raw 磁力计数据不一致。

校准流程：

1. `app_key` 收到 `BTN_EVT_SINGLE_LONG_PRESS` 后调用 `app_mag_cal_start()`。
2. `app_mag_cal_update()` 以 20ms 周期读取 QMC5883，送入 `mag_cal_new_sample()`。
3. `mag_calibrator` 按样本距离去重，并要求 +X/-X/+Y/-Y/+Z/-Z 六方向覆盖。
4. 覆盖和样本数足够后执行 4 参数球拟合，得到硬铁中心和地磁半径，再估计三轴比例尺。
5. 结果合理则写入 `APP/app_mag_param.c` 的 `MW_PARAM_GROUP_MAG=0x0003`，并保存到 Flash。

## 5. APP 验证

`app_mag_monitor` 挂在 `defaultTask` 10ms 循环里，内部拆成两个节拍：20ms 尝试读取一次 QMC5883 并发布 `app_mag_fusion` 快照，1000ms 节流打印一次：

```text
[MAG] ok=12 nd=0 err=0 raw=(123,-456,789) uT=(1.03,-3.80,6.58) head_raw=285.2deg body=(0.92,-3.71,6.42) head_body=283.9deg head_tilt=281.6deg att=1 rp=(2.1,-4.0)deg rot=NONE valid=1 T=25.0C st=0x01
```

字段含义：

- `ok`：成功读取次数。
- `nd`：状态寄存器未置 DRDY，暂无新数据。
- `err`：I2C 失败或磁场溢出。
- `raw`：芯片原始三轴值。
- `uT`：按当前量程换算后的微特斯拉值。
- `head_raw`：直接用传感器坐标系 X/Y 计算的平放航向，仅用于原始数据观察。
- `body`：应用磁力计校准参数并按 `BSP_MAG_ROTATION` 旋转到机体系后的微特斯拉值。
- `head_body`：用机体系 X/Y 计算的平放航向。
- `head_tilt`：使用 Mahony 当前 roll/pitch 对机体系磁场做倾斜补偿后的磁北航向；姿态通过 `mw_attitude_get_snapshot()` 一次性读取，未扣当地磁偏角。
- `att` / `rp`：Mahony 姿态是否有效，以及补偿时使用的 roll/pitch。
- `rot`：当前磁力计安装旋转。
- `valid`：磁力计校准参数是否来自一次成功校准；0 时默认直通。
- `st`：QMC5883 状态寄存器快照。

校准期间 `app_mag_cal` 独占读取磁力计，普通 `app_mag_monitor` 暂停，避免抢读同一帧数据。校准开始时 `app_mag_cal` 会调用 `app_mag_fusion_invalidate()`，使 IMU 线程停止使用旧磁场；校准结束后监控恢复读取并发布新快照。
`app_mag_fusion_get_snapshot()` 是非阻塞接口：因为发布者在低优先级 `defaultTask`，消费者在高优先级 `imuThread`，如果读取时遇到写入中会直接返回无效，本拍退回 6 轴 Mahony，避免高优先级线程自旋等待低优先级线程。

## 6. 扩展新芯片

新增磁力计芯片时：

1. 在 `Middleware/device/mag/` 下新增后端驱动文件，实现 `mag_dev_t` 的 `init/read/self_test`。
2. 在 `mw_mag_stm32.c` 中按板级宏选择具体后端。
3. 在 `Makefile` 的 `C_SOURCES` 和 `C_INCLUDES` 中加入新文件或目录。
4. APP 不需要改动，仍通过 `mw_mag_read()` 获取 `mag_data_t`。

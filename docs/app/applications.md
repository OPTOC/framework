# APP 应用说明

> 路径：`APP/`。各应用平台无关，统一 `init()` + `update()` 模式，上下文由 `freertos.c` 静态持有。
> 启用状态以 `Core/Src/freertos.c` 当前代码为准。

---

## 1. 启用状态总览

| 应用 | 文件 | 载体 | 频率 | 状态 |
|------|------|------|------|------|
| IMU 姿态/状态估计 | `app_imu` | `imuThread`（独立线程） | 250Hz / 4ms | ✅ 启用 |
| IMU 校准 | `app_imu_cal` | 随 IMU 线程 | 250Hz | ✅ 启用 |
| IMU 参数 | `app_imu_param` | — | — | ✅ 启用 |
| 按键 | `app_key` | `defaultTask` | 10ms | ✅ 启用 |
| 磁力计校准 | `app_mag_cal` | `defaultTask` | 20ms 采样 / 1Hz 进度 | ✅ 启用 |
| 磁力计参数 | `app_mag_param` | — | — | ✅ 启用 |
| 磁力计监控/融合快照 | `app_mag_monitor` + `app_mag_fusion` | `defaultTask` / `imuThread` | 20ms 采样 / 1Hz 打印 | ✅ 启用 |
| 气压计监控 | `app_baro_monitor` | `defaultTask` | ~30ms 读 / 1Hz 打印 | ✅ 启用 |
| GPS 串口接收验证 | `app_gps_monitor` | `defaultTask` | 10ms 轮询 / 1Hz 打印 | ✅ 启用 |
| MAVLink 串口接收验证 | `app_mavlink_monitor` | `defaultTask` | 10ms 轮询 / 1Hz 打印 | ✅ 启用 |
| CRSF/ELRS 接收机验证 | `app_crsf_monitor` | `defaultTask` | 10ms 轮询 / 1Hz 打印 | ⊘ 库中（未实例化） |
| LED 心跳 | `app_led` | `defaultTask` | 1Hz | ✅ 启用 |
| 参数集中管理 | `app_param` / `app_pid_param` | `main()` 加载 | — | ✅ 启用 |
| 非阻塞日志 drain | `mw_log_port_task` | `logTask` | 按需 | ✅ 启用 |
| UART 发送演示 | `app_uart` | `defaultTask` | 1Hz | ⊘ 注释关闭 |
| PWM 扫描演示 | `app_pwm` | `defaultTask` | 50ms | ⊘ 注释关闭 |
| ADC 采样演示 | `app_adc` | `defaultTask` | 10Hz | ⊘ 注释关闭 |
| 参数测试 | `app_param_test` | — | — | ⊘ 关闭（校准已接管按键） |
| 集成示例 | `app_integration_example` | — | — | ⊘ 参考用 |

---

## 2. IMU 姿态/状态估计线程（`app_imu`）

独立高优先级线程，250Hz 绝对节拍读 IMU → 应用校准/旋转 → 读取 `app_mag_fusion` 快照 → Mahony 9 轴/6 轴自适应解算 + ESKF 名义状态预测 → 1Hz 节流打印监控。

```c
void app_imu_init(app_imu_t *app);          /* 取 IMU 句柄、初始化校准管理器 */
void app_imu_thread_entry(void *arg);       /* 250Hz 线程入口（freertos.c 创建） */
void app_imu_print_once(app_imu_t *app);
app_imu_t *app_imu_get_context(void);       /* 跨线程访问 IMU 实例 */
void app_imu_on_button_down/up(app_imu_t *app, uint32_t now_ms);  /* 按键转发 */
```

上下文记录三态读取统计用于诊断：`read_ok` / `read_nodata` / `read_err`。

配置宏（`app_imu.h`）：`APP_IMU_PERIOD_MS=4`、`APP_IMU_PRINT_PERIOD_MS=1000`、`APP_IMU_GYRO_FS_DPS=2000`、`APP_IMU_ACCEL_FS_G=16`、`APP_IMU_CAL_ENABLED=1`。

线程主循环（简化）：
```c
uint32_t last = 0;
for (;;) {
    imu_data_t d;
    app_ret_t rc = mw_imu_read(imu, &d);
    if (rc == APP_OK) {
        app_imu_cal_update(&cal, &gyro_raw, &accel_raw, now, dt);  /* 校准状态机 */
        if (cal idle) {
            app_imu_apply_calibration(calib, &d, &gyro_cal, &accel_cal);
            vector3_rotate(&gyro_cal, mw_attitude_get_rotation());
            vector3_rotate(&accel_cal, mw_attitude_get_rotation());
            if (app_mag_fusion_get_snapshot(&mag) &&
                (now - mag.timestamp_ms) <= APP_IMU_MAG_MAX_AGE_MS) {
                mw_attitude_update9(gx, gy, gz, ax, ay, az,
                                    mag.body_ut.x, mag.body_ut.y, mag.body_ut.z,
                                    dt);                              /* Mahony 9轴 */
            } else {
                mw_attitude_update(gx, gy, gz, ax, ay, az, dt);       /* Mahony 6轴 */
            }
            eskf_predict(&eskf, &eskf_sample);                        /* ESKF */
        }
    } /* APP_NO_DATA 跳过；APP_ERR 计数 */
    mw_os_delay_until_ms(&last, APP_IMU_PERIOD_MS);
}
```

详见 [`../middleware/imu_attitude.md`](../middleware/imu_attitude.md)、[`../middleware/imu_calibration.md`](../middleware/imu_calibration.md)、[`../middleware/eskf.md`](../middleware/eskf.md)。

---

## 3. 按键（`app_key`）

单按键（PB10，低电平有效），内嵌 `button_t` 状态机，事件转发给 IMU / 磁力计校准。

```c
void app_key_init(app_key_t *k);                         /* 取 mw_get_btn_user() + 注册默认回调 */
void app_key_update(app_key_t *k);                       /* 10ms tick → button_tick() */
void app_key_register_callback(app_key_t *k, button_event_cb_t cb, void *arg);
```

**按键状态机**（`Middleware/device/button`）：消抖 20ms、通用长按阈值 3000ms、双击窗口 250ms。事件：
`BTN_EVT_PRESS_DOWN / PRESS_UP / SINGLE_CLICK / DOUBLE_CLICK / LONG_PRESS_START / SINGLE_LONG_PRESS`。

> `SINGLE_CLICK` 用于确认六面校准的当前面；`LONG_PRESS_START` 是普通长按释放事件，按满 3000ms 并松手后触发；`SINGLE_LONG_PRESS` 是短按一次后第二次按住并释放的组合事件。校准状态机不读取按键状态，只接收 `app_key_default_cb()` 分发的业务命令。

默认行为：单击 → 确认 IMU 六面校准当前面；按住 3s 后释放 → 启动 IMU 校准；单击后在双击窗口内再次按住 3s 并释放 → 启动磁力计校准。

---

## 4. 参数管理（`app_param` / `app_imu_param` / `app_pid_param`）

集中注册所有 Flash 持久化参数 group，`main()` 中加载一次；各应用线程只读取 RAM 中的参数缓存，不重复注册/加载。

```c
void app_param_init_and_load(void);   /* 先全部 register，再 mw_param_load_all() */
int  app_param_save(void);            /* 包装 mw_param_save_all（阻塞 1~4s） */

const app_imu_calib_t *app_imu_param_get(void);
app_imu_calib_t       *app_imu_param_get_mut(void);
const app_mag_calib_t *app_mag_param_get(void);
app_mag_calib_t       *app_mag_param_get_mut(void);
const app_pid_gains_t *app_pid_param_get(void);     /* PID 增益示例（9 floats） */
```

group id：`MW_PARAM_GROUP_IMU=0x0001`、`MW_PARAM_GROUP_PID=0x0002`、`MW_PARAM_GROUP_MAG=0x0003`。新增 group 步骤见 [`../middleware/param_storage.md`](../middleware/param_storage.md) §6。

---

## 5. LED 心跳（`app_led`）

```c
void app_led_init(app_led_t *led);    /* 取 mw_get_led_status()，初始点亮 */
void app_led_update(app_led_t *led);  /* 10ms tick；每 500ms 翻转 → 1Hz */
void app_led_set/toggle(...);
```

> 另有 `main.c` 用 PA0 做更底层的早期心跳（`early_heartbeat_*`），与本应用独立，用于验证程序在各启动阶段是否运行。

---

## 6. 磁力计监控与融合快照（`app_mag_monitor` / `app_mag_fusion`）

默认读取 I2C1(PB8/PB9) 上的 QMC5883。`app_mag_monitor` 在 `defaultTask` 中每 20ms 尝试读取一次新磁场，应用 `app_mag_param` 校准并按 `BSP_MAG_ROTATION` 转到机体系后发布到 `app_mag_fusion`；日志仍按 1Hz 打印原始值、传感器坐标系 uT、机体系 uT、平放航向、基于 Mahony roll/pitch 的倾斜补偿航向、温度和状态寄存器。

```c
void app_mag_monitor_init(app_mag_monitor_t *mon);
void app_mag_monitor_update(app_mag_monitor_t *mon);
```

磁力计校准由 `app_mag_cal` 编排：按键“单击后长按”启动，运行时每 20ms 读取一帧磁力计数据送入 `mag_calibrator`，1Hz 打印进度，成功后写入 `app_mag_param` 并保存到 Flash。校准参数在磁力计物理坐标系内生效，正常输出时再按 `BSP_MAG_ROTATION` 旋转到机体系。校准期间普通监控暂停，避免抢读同一颗 QMC5883。
校准开始时会主动让 `app_mag_fusion` 快照失效；`imuThread` 发现快照无效或超过 `APP_IMU_MAG_MAX_AGE_MS` 后自动退回 6 轴 Mahony，避免使用陈旧磁场修正 yaw。

详见 [`../middleware/mag.md`](../middleware/mag.md)。

---

## 7. 串口协议接收验证（`app_gps_monitor` / `app_mavlink_monitor` / `app_crsf_monitor`）

同一家族的验证应用，统一 `init()`+`update()`：`init` 通过 SerialManager 按协议号查找串口并初始化对应协议后端；`update` 在 `defaultTask` 每 10ms tick 排空一小段串口字节（连续流由底层 UART 中断 FIFO 兜底），逐字节喂给帧解析器，1Hz 打印统计与最近原始字节快照。找不到对应协议串口时打印告警并置为不活动，不影响其他应用。

| 应用 | 串口 | 协议 | 打印要点 |
|------|------|------|----------|
| `app_gps_monitor` | Serial3 / UART5（PC12/PD2，115200） | NMEA / UBX（`BSP_GPS_PROTOCOL`，默认 AUTO） | rx/ok/bad/unsup、fix 类型、卫星数、经纬度(1e7)、海拔(mm)、地速/航向、HDOP/PDOP、raw 快照 |
| `app_mavlink_monitor` | Serial2 / UART6（PC6/PC7，460800） | MAVLink v1/v2 | rx/ok、v1/v2 帧数、心跳、bad_crc/unsupported、sysid/compid/msgid、raw 快照 |
| `app_crsf_monitor` | 按需挂 Serial（当前 `freertos.c` 未实例化） | CRSF / ELRS | 通道/链路统计（代码在库） |

```c
void app_gps_monitor_init(app_gps_monitor_t *mon);
void app_gps_monitor_update(app_gps_monitor_t *mon);
```

GPS 前端按前后端分离，输出协议无关的定点定位状态；`GPS_PROTOCOL_AUTO` 下 NMEA/UBX 后端并行观察字节流，先出有效帧者被锁定。原始字节快照用于快速判断物理链路是否收到期望协议（NMEA 见 `24`(`$`)，UBX 见 `B5 62`）。详见 [`../middleware/gps.md`](../middleware/gps.md)。

---

## 8. 气压计监控（`app_baro_monitor`）

默认读取 I2C1(PB8/PB9) 上的 SPL06-001 / SPA06-003（地址 0x76，与磁力计共用总线，不同地址、同任务顺序访问）。`update` 在 `defaultTask` 中按 ~30ms 读一次（对齐芯片后台约 32Hz 采样，避免过快轮询产生大量 `NODATA`），1Hz 打印读取三态计数、气压(Pa)、温度(℃)、海拔(m)、原始值与状态寄存器。

```c
void app_baro_monitor_init(app_baro_monitor_t *mon);
void app_baro_monitor_update(app_baro_monitor_t *mon);
```

气压计按前后端分离，一颗驱动按芯片 ID 自动识别 SPL06(0x10)/SPA06(0x11)，输出补偿后的 `baro_data_t`；海拔按国际标准大气模型反推，未做地面基准校准。三态返回 `OK/NODATA/ERR` 与 IMU/磁力计一致。详见 [`../middleware/baro.md`](../middleware/baro.md)。

---

## 9. 演示应用（默认关闭）

在 `defaultTask` 中已 `init` 但 `update` 被注释，按需取消注释启用：

| 应用 | 接口 | 行为 |
|------|------|------|
| `app_uart` | `app_uart_init(&c, "Hello World!\r\n")` / `app_uart_update` | 1Hz 发字符串到 UART2，翻转 ERROR LED |
| `app_pwm` | `app_pwm_sweep_init(&c, 2, 50)` / `app_pwm_sweep_update` | 占空比 0→100→0% 扫描，步进 2%、间隔 50ms |
| `app_adc` | `app_adc_init(&c, 100)` / `app_adc_update` | 10Hz 采样电池 ADC，打印原始值 + 电压(mV) |

---

## 10. 启动与运行时

```
main(): early_heartbeat → HAL_Init → SystemClock(168MHz) → bsp_board_init()
        → mw_init() → app_param_init_and_load() → osKernelStart()

freertos.c 线程：
  imuThread (AboveNormal, 4KB, 4ms)  : app_imu_thread_entry
  defaultTask (Normal, 2KB, 10ms)    : USB init + app_led/app_key/app_mag_monitor update
                                       + app_mag_fusion publish + app_baro_monitor/app_gps_monitor/app_mavlink_monitor update
  logTask (Low, 1KB)                 : mw_log_port_task（日志 drain）
```

完整运行时模型见 [`../frame_design.md`](../frame_design.md) §五。

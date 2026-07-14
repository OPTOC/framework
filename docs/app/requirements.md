# APP 层规范（现状）

## 一、职责

APP 层是**完全平台无关**的业务逻辑层。只依赖 Middleware 接口（`mw.h` 及设备/参数/校准头），不直接调用任何 BSP/HAL/RTOS API。

## 二、目录结构（已实现）

```
APP/
├── app.h                       # 版本 / 返回码 app_ret_t / 时间戳类型
│
├── app_imu.c/h                 # 250Hz IMU 姿态解算 + ESKF 输入线程（启用）
├── app_imu_cal.c/h             # IMU 校准状态机：陀螺 + 加速度六面（启用）
├── app_imu_param.c/h           # IMU 校准参数 group（18 floats，启用）
├── app_mag_cal.c/h             # 磁力计校准状态机：单击后长按触发（启用）
├── app_mag_param.c/h           # 磁力计校准参数 group（启用）
├── app_mag_monitor.c/h         # 磁力计 20ms 采样 + 1Hz 监控打印（启用）
├── app_mag_fusion.c/h          # 磁力计机体系快照，供 Mahony 9 轴融合（启用）
│
├── app_baro_monitor.c/h        # 气压计监控：SPL06/SPA06 读取 + 1Hz 打印（启用）
├── app_gps_monitor.c/h         # GPS 串口接收验证：NMEA/UBX 解析 + 1Hz 打印（启用）
├── app_mavlink_monitor.c/h     # MAVLink 串口接收验证：v1/v2 帧 + 1Hz 打印（启用）
├── app_crsf_monitor.c/h        # CRSF/ELRS 接收机验证（库中，未实例化）
│
├── app_key.c/h                 # 按键应用：事件 → 触发 IMU 校准（启用）
│
├── app_param.c/h               # 参数集中注册 + load_all/save_all 包装（启用）
├── app_pid_param.c/h           # PID 增益参数 group（示例，启用）
├── app_param_test.c/h          # 参数测试/演示（默认关闭）
│
├── app_led.c/h                 # LED 心跳演示 1Hz（启用）
├── app_uart.c/h                # UART 发送演示（默认关闭）
├── app_pwm.c/h                 # PWM 扫描演示（默认关闭）
├── app_adc.c/h                 # ADC 采样演示（默认关闭）
│
└── app_integration_example.c/h # 按键 + IMU 集成参考示例
```

> 各应用功能、上下文结构与启用状态详见 [`applications.md`](applications.md)。

## 三、统一应用模式

```c
void app_xxx_init(app_xxx_t *ctx, ...);   /* 初始化（取设备句柄、注册参数、置初值） */
void app_xxx_update(app_xxx_t *ctx);      /* 周期推进（在线程主循环按节拍调用） */
```

- 上下文 `app_xxx_t` 由调用方（`freertos.c`）静态持有，不使用动态内存。
- 高频确定性任务（IMU）独立成线程并用 `mw_os_delay_until_ms()` 绝对节拍；其余演示应用挂在 `defaultTask` 10ms tick。

## 四、禁止事项

- **不得** include `<stm32f4xx.h>` / `bsp_*.h` 等芯片或 BSP 头。
- **不得**直接调用 `HAL_*` / `xTaskCreate` / `osMutexCreate` 等。
- **不得**使用动态内存分配。
- 所有硬件操作通过 Middleware 接口（`mw_*`）完成。

## 五、当前数据流（已实现链路）

```
ICM-42688 ──mw_imu_read()──▶ app_imu(250Hz)
                                │ 应用校准参数(app_imu_param)
                                │ 按 BSP_IMU_ROTATION 旋转到机体系
                                ▼
                         ├──▶ mw_attitude_update9()/update() ──▶ Roll/Pitch/Yaw
                         └──▶ eskf_predict() ──▶ ESKF 名义状态
QMC5883 ──mw_mag_read()──▶ app_mag_monitor(20ms)
                                │ 发布 app_mag_fusion 快照
                                └──▶ imuThread(Mahony 9轴，过期退回6轴)
                                │ 应用校准参数(app_mag_param)
                                │ 按 BSP_MAG_ROTATION 旋转到机体系
                                │ 读取 Mahony roll/pitch 做倾斜补偿
                                └──▶ raw/uT/body/航向/状态打印
按键 ──button_tick()──▶ app_key ──事件──▶ app_imu_cal / app_mag_cal(状态机)
                                                │ 六面校准完成
                                                ▼
                                   mw_param_save_all() ──▶ Flash
SPL06/SPA06 ──mw_baro_read()──▶ app_baro_monitor(~30ms) ──补偿──▶ 气压/温度/海拔 1Hz 打印
GPS(UART5) ─┐
MAVLink(UART6)─┼─SerialManager─▶ app_*_monitor(defaultTask) ──逐字节──▶ 协议后端解析 ──▶ 1Hz 打印
            ┘  (当前为接收验证链路，尚未接入控制/导航消费)
```

## 六、路线图（尚未实现）

| 方向 | 模块 |
|------|------|
| 飞行控制 | `app_pid`、`app_attitude`（角速率/角度环）、`app_mixer`、`app_failsafe` |
| 指令 | `app_rc`、`app_mode`、`app_arm` |
| 导航/估计 | `app_pos_ctrl`、`app_gps_rescue`、`app_state_est` |
| 遥测 | `app_telemetry`、`app_blackbox` |

当前里程碑：打通「IMU → 校准 → 姿态/状态估计 → 参数持久化」以及「QMC5883 → 监控 → 校准 → 参数持久化」链路，为上述控制/导航模块提供姿态、名义状态与传感器参数基础。

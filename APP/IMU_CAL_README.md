# IMU 校准功能使用说明

## 功能概述

已实现完整的 IMU 校准功能，包括：

1. **陀螺仪零偏校准** - 静置时自动计算陀螺仪零偏
2. **加速度计六面校准** - 使用椭球拟合算法，6个面采样计算 offset/scale/cross
3. **Flash 参数持久化** - 校准结果自动保存到 Flash，掉电不丢失
4. **按键触发** - 长按3秒进入校准流程

## 文件结构

```
APP/
├── app_imu_cal.h          # IMU 校准管理器头文件
├── app_imu_cal.c          # IMU 校准管理器实现
├── app_imu_param.h        # IMU 校准参数定义（已存在）
├── app_imu_param.c        # IMU 校准参数实现（已存在）
├── app_imu.h              # 已更新，集成校准
├── app_imu.c              # 已更新，集成校准
└── IMU_CAL_README.md      # 本文档

Middleware/utils/
├── accel_calibrator.h     # 加速度计校准器
├── accel_calibrator.c     # 加速度计校准器实现
├── gyro_calibrator.h      # 陀螺仪校准器
└── gyro_calibrator.c      # 陀螺仪校准器实现
```

## 校准流程

```
长按3秒
   ↓
[陀螺仪校准] - 保持静止
   ↓
[加速度计六面校准]
   ├─ 1. 水平放置（正面朝上） → 短按确认
   ├─ 2. 左侧朝下         → 短按确认
   ├─ 3. 右侧朝下         → 短按确认
   ├─ 4. 机头朝下         → 短按确认
   ├─ 5. 机头朝上         → 短按确认
   └─ 6. 背面朝上         → 短按确认
   ↓
[自动保存到 Flash]
   ↓
[完成，5秒后返回正常模式]
```

## 集成说明

### 1. 在 freertos.c 中集成按键事件

```c
#include "app_imu.h"

/* 在 defaultTask 中 */
static app_key_t g_key;
static app_imu_t *g_imu_ptr = NULL;  /* 用于回调 */

/* 按键回调，转发为 IMU 校准业务命令 */
static void key_event_cb(button_event_t evt, void *arg)
{
    uint32_t now = mw_time_get_ms();

    switch (evt) {
    case BTN_EVT_SINGLE_CLICK:
        if (g_imu_ptr) {
            app_imu_on_button_up(g_imu_ptr, now);
        }
        break;
    case BTN_EVT_LONG_PRESS_START:
        if (g_imu_ptr) {
            app_imu_start_calibration(g_imu_ptr, now);
        }
        break;
    default:
        break;
    }
}

void StartDefaultTask(void *argument)
{
    app_key_init(&g_key);
    app_key_register_callback(&g_key, key_event_cb, NULL);

    /* ... 其他初始化 ... */

    for (;;) {
        app_key_update(&g_key);
        osDelay(10);
    }
}

/* 在启动 IMU 线程时，保存指针 */
void MX_FREERTOS_Init(void)
{
    /* ... */
    osThreadNew(app_imu_thread_entry, NULL, &imu_thread_attr);
    /* 需要把 app_imu_t 的指针传递出来，或者用全局变量 */
}
```

### 2. 按键触发

`app_key` 的默认回调负责把按键事件转换成 IMU 校准命令：

- 单击：确认当前六面校准姿态；
- 按住 3 秒后释放：调用 `app_imu_start_calibration()` 启动完整校准。

`app_imu_cal_update()` 只推进校准状态机，不读取按键状态。

### 3. 访问校准后的数据

```c
/* 从参数系统获取校准参数 */
const app_imu_calib_t *calib = app_imu_param_get();

/* 对原始数据应用校准 */
imu_data_t raw;
vector3f_t gyro_cal, accel_cal;
app_imu_apply_calibration(calib, &raw, &gyro_cal, &accel_cal);

/* gyro_cal, accel_cal 就是校准后的数据 */
```

## API 参考

### app_imu_cal.h

```c
/* 初始化校准管理器 */
void app_imu_cal_init(app_imu_cal_t *cal, imu_dev_t *imu_dev);

/* 周期更新（在 IMU 线程中调用）*/
void app_imu_cal_update(app_imu_cal_t *cal,
                        const vector3f_t *gyro_raw,
                        const vector3f_t *accel_raw,
                        uint32_t now_ms,
                        float dt);

/* 通知按键按下/释放 */
void app_imu_cal_on_button_down(app_imu_cal_t *cal, uint32_t now_ms);
void app_imu_cal_on_button_up(app_imu_cal_t *cal, uint32_t now_ms);

/* 获取状态和提示信息 */
imu_cal_state_t app_imu_cal_get_state(const app_imu_cal_t *cal);
const char *app_imu_cal_get_message(const app_imu_cal_t *cal);
float app_imu_cal_get_progress(const app_imu_cal_t *cal);

/* 手动触发/取消校准 */
void app_imu_cal_start(app_imu_cal_t *cal, uint32_t now_ms);
void app_imu_cal_cancel(app_imu_cal_t *cal);

/* 应用校准参数 */
void app_imu_apply_calibration(const app_imu_calib_t *calib,
                               const imu_data_t *raw,
                               vector3f_t *gyro_cal,
                               vector3f_t *accel_cal);
```

## 校准模型

### 陀螺仪校准

```
gyro_calibrated = gyro_raw - gyro_offset
```

### 加速度计校准

使用椭球拟合模型：

```
[ ax_cal ]   [ sx  cx  cy ] [ ax_raw + ox ]
[ ay_cal ] = [ cx  sy  cz ] [ ay_raw + oy ]
[ az_cal ]   [ cy  cz  sz ] [ az_raw + oz ]

其中：
- (ox, oy, oz): accel_offset （注意：模型中是 +offset，但参数保存的是 -offset，使用时注意）
- (sx, sy, sz): accel_scale
- (cx, cy, cz): accel_cross
```

## 注意事项

1. **在校准模式下，姿态解算会暂停**，只进行校准采样
2. **确保每个面保持静止**，采样时不要晃动
3. **加速度计采样会验证样本距离**，如果新样本与旧样本太近会报错
4. **Flash 擦写需要几秒钟**，保存时请耐心等待
5. **如果校准失败**，会保留上次成功的校准参数

## 调试信息

校准过程中会输出详细的日志：

```
I/IMU_CAL: state: 0 -> 2
I/GYRO_CAL: start calibration... (keep still!)
I/GYRO_CAL: still detected, collecting samples...
D/GYRO_CAL: batch 0: (0.1234, -0.0567, 0.0890) dps
I/GYRO_CAL: CONVERGED! offset=(0.1234, -0.0567, 0.0890) dps
I/IMU_CAL: gyro cal OK: (0.1234, -0.0567, 0.0890)
I/IMU_CAL: state: 2 -> 3
I/ACCEL_CAL: start fit_type=0 samples=6 min_dist=0.333
...
(放置面 1，短按)
I/ACCEL_CAL: sample 0: (0.012, 0.023, 1.005) g len=1.005
(放置面 2，短按)
I/ACCEL_CAL: sample 1: (0.008, -1.003, 0.015) g len=1.003
...
(6个面完成后)
D/ACCEL_CAL: iter 0, fitness=0.001234
I/ACCEL_CAL: fit done: fitness=0.000567
I/ACCEL_CAL: offset=(0.0123, -0.0045, 0.0067) scale=(1.0023, 0.9987, 1.0015)
I/ACCEL_CAL: calibration SUCCESS
I/IMU_CAL: accel cal OK:
I/IMU_CAL:   offset=(0.0123, -0.0045, 0.0067)
I/IMU_CAL:   scale=(1.0023, 0.9987, 1.0015)
I/IMU_CAL: saving to flash...
I/PARAM: save OK -> slot 1 seq=5 (123 bytes payload)
I/IMU_CAL: state: 4 -> 6
```

## 参考资料

- ArduPilot AP_AccelCal: `reference/ardupilot/libraries/AP_AccelCal/`
- ArduPilot AP_InertialSensor 校准: `reference/ardupilot/libraries/AP_InertialSensor/AP_InertialSensor.cpp:1604-1760`

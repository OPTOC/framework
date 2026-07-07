# IMU 校准（陀螺零偏 + 加速度六面）

> 算法：`Middleware/utils/{gyro_calibrator,accel_calibrator}.{c,h}`
> 流程编排：`APP/app_imu_cal.{c,h}`；参数存储：`APP/app_imu_param.{c,h}` + [`param_storage.md`](param_storage.md)
> 参考：ArduPilot `AP_InertialSensor`（陀螺）、`AP_AccelCal/AccelCalibrator`（加速度）

---

## 1. 校准参数结构

保存到 Flash 的 `app_imu_calib_t`（18 floats = 72 B，group id `MW_PARAM_GROUP_IMU=0x0001`）：

```c
float gyro_offset[3];   /* °/s，标称 0 */
float gyro_scale[3];    /* 无量纲，标称 1.0 */
float gyro_cross[3];    /* 交叉耦合，标称 0 */
float accel_offset[3];  /* g */
float accel_scale[3];   /* 无量纲，标称 1.0 */
float accel_cross[3];   /* 交叉耦合，标称 0 */
```

应用方式（`app_imu_apply_calibration`）：
```
gyro_cal  = gyro_raw - gyro_offset
accel_cal = M * (accel_raw + accel_offset)        其中 M 为含 scale(对角)+cross(非对角) 的矩阵
```

---

## 2. 陀螺仪零偏校准（`gyro_calibrator`）

静置采样求平均，多批次收敛检测。

```c
bool gyro_cal_start(gyro_calibrator_t *cal);
void gyro_cal_new_sample(gyro_calibrator_t *cal, const vector3f_t *gyro, const vector3f_t *accel);
gyro_cal_status_t gyro_cal_get_status(const gyro_calibrator_t *cal);
float gyro_cal_get_progress(const gyro_calibrator_t *cal);     /* 0~1 */
bool  gyro_cal_get_offset(const gyro_calibrator_t *cal, vector3f_t *offset);
```

参数：每批 50 样本，最多 30 批（≈1500 样本）；收敛容忍 0.5°/s；静止判据：相邻加速度变化 < 0.2g。

**流程**：等待静止 → 每批累加求平均 → 与历史最优平均比较 → 偏差 < 0.5°/s 即收敛返回 `gyro_offset` → 超 30 批失败。

---

## 3. 加速度计六面校准（`accel_calibrator`）

椭球拟合（高斯-牛顿最小二乘），求 offset/scale/cross 使 `|M*(a+o)| ≈ 1g`。

```c
bool accel_cal_start(accel_calibrator_t *cal, accel_cal_fit_type_t fit, uint8_t num_samples, float sample_time);
void accel_cal_collect_sample(accel_calibrator_t *cal);                 /* 开始采集当前面 */
void accel_cal_new_sample(accel_calibrator_t *cal, const vector3f_t *accel, float dt, uint32_t now_ms);
void accel_cal_check_timeout(accel_calibrator_t *cal, uint32_t now_ms);
accel_cal_status_t   accel_cal_get_status(const accel_calibrator_t *cal);
accel_cal_position_t accel_cal_get_current_position(const accel_calibrator_t *cal);
void accel_cal_get_param(const accel_calibrator_t *cal, vector3f_t *offset, vector3f_t *scale, vector3f_t *cross);
```

- 拟合类型：`AXIS_ALIGNED_ELLIPSOID`（6 参数：3 offset + 3 scale）或 `ELLIPSOID`（9 参数，含 cross）。
- 六面顺序：水平 / 左侧 / 右侧 / 机头朝下 / 机头朝上 / 背面，每面采样默认 0.5s。
- 防呆：样本间最小距离校验（防同面重复采）、拟合优度 fitness < 0.1 合格、scale∈[0.8,1.2] 且 offset<1g 才接受。

椭球模型：
```
        [ sx  cx  cy ]
   M =  [ cx  sy  cz ]      目标 |M*(a+o)| ≈ 1g
        [ cy  cz  sz ]
```

---

## 4. 校准流程编排（`app_imu_cal`）

由 IMU 250Hz 线程每拍调用 `app_imu_cal_update()` 驱动校准状态机；按键层 `app_key_default_cb()` 负责把用户输入转换成“启动校准”或“确认当前面”等业务命令。

```c
typedef enum {
    IMU_CAL_STATE_IDLE, IMU_CAL_STATE_WAIT_TRIGGER,
    IMU_CAL_STATE_GYRO,
    IMU_CAL_STATE_ACCEL_WAIT_ORIENT, IMU_CAL_STATE_ACCEL_SAMPLING,
    IMU_CAL_STATE_SAVING, IMU_CAL_STATE_SUCCESS, IMU_CAL_STATE_FAILED
} imu_cal_state_t;

void app_imu_cal_init(app_imu_cal_t *cal, imu_dev_t *imu_dev);   /* 从参数缓存复制当前校准值 */
void app_imu_cal_update(app_imu_cal_t *cal, const vector3f_t *gyro_raw,
                        const vector3f_t *accel_raw, uint32_t now_ms, float dt);
void app_imu_cal_on_button_down/up(app_imu_cal_t *cal, uint32_t now_ms);
void app_imu_cal_start(app_imu_cal_t *cal, uint32_t now_ms);
imu_cal_state_t app_imu_cal_get_state(const app_imu_cal_t *cal);
const char     *app_imu_cal_get_message(const app_imu_cal_t *cal);
float           app_imu_cal_get_progress(const app_imu_cal_t *cal);
```

**完整流程**：

```
正常飞行（姿态解算运行）
   │ 按住 3 秒
   ▼
陀螺仪校准（保持静止）── 静止检测 → 多批平均 → 收敛
   │ 成功
   ▼
加速度六面校准 ── 每面：放置 → 短按确认 → 采样 0.5s → 提示下一面
   │ 6 面完成 → 椭球拟合
   ▼
保存到 Flash（mw_param_save_all，擦+写+回读，1~4s）
   │ 成功
   ▼
SUCCESS（显示 5s）→ 自动回到正常模式
```

校准期间**暂停姿态解算**；成功后正常模式自动应用新参数。

---

## 5. 按键交互（经 `app_key`）

| 操作 | 事件 | 动作 |
|------|------|------|
| 按住 3 秒 | `app_key_default_cb()` 统计 `PRESS_DOWN` 到释放事件的时长 | 调 `app_imu_start_calibration()` 启动校准 |
| 单击 | `BTN_EVT_SINGLE_CLICK` | 确认当前面，进入采样 |

`BTN_EVT_LONG_PRESS_START` 是 `button` 模块的普通长按释放事件，当前阈值为 3000ms；`app_key_default_cb()` 在该事件中直接调用 `app_imu_start_calibration()`。磁力计校准使用独立的 `BTN_EVT_SINGLE_LONG_PRESS`，因此不会抢占 IMU 校准的普通长按触发。`app_imu_cal_update()` 不读取按键状态，只推进校准流程。

按键状态机细节见 [`../app/applications.md`](../app/applications.md) §按键。

---

## 6. 调试输出示例

```
I/IMU_CAL: calibration started!
I/GYRO_CAL: still detected, collecting samples...
I/GYRO_CAL: CONVERGED! offset=(0.123, -0.045, 0.067)
I/ACCEL_CAL: start fit_type=0 samples=6
I/ACCEL_CAL: sample 0: (0.01, 0.02, 1.01) g len=1.01
I/ACCEL_CAL: fit done: fitness=0.0012  → SUCCESS
I/IMU_CAL: saving to flash...  I/PARAM: save OK -> slot 1
I/IMU_CAL: state -> SUCCESS
```

> 本文整合自根目录历史文件 `IMU_CALIBRATION_SUMMARY.md`，并与当前代码对齐。

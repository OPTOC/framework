# IMU 标定功能实现总结

## 已完成功能

### 1. 陀螺仪零偏校准 (Gyro Calibration)
- ✓ 静止检测（通过加速度变化判断）
- ✓ 多批次平均采样（每批次50个样本）
- ✓ 收敛检测（连续多批结果接近）
- ✓ 超时保护（最多30批，约15秒）
- ✓ 参考: `AP_InertialSensor.cpp:1720-1870`

**文件**: `Middleware/utils/gyro_calibrator.h/.c`

### 2. 加速度计六面校准 (Accel Calibration)
- ✓ 6个面位置提示
- ✓ 椭球拟合（轴对齐6参数）
- ✓ 高斯-牛顿迭代求解（最多50次）
- ✓ 样本距离验证（防止重复采样同一面）
- ✓ 拟合优度检查（fitness < 0.1 为合格）
- ✓ 参数合理性检查（scale 0.8-1.2，offset < 1g）
- ✓ 参考: `AP_AccelCal/AccelCalibrator.h/.cpp`

**文件**: `Middleware/utils/accel_calibrator.h/.c`

### 3. IMU 校准管理器 (Calibration Manager)
- ✓ 完整状态机（Idle → Gyro Cal → Accel Cal → Saving → Success/Fail）
- ✓ 按键触发（长按3秒进入校准）
- ✓ 每个面短按确认
- ✓ 自动保存到 Flash（双扇区乒乓）
- ✓ 校准过程暂停姿态解算
- ✓ 校准成功后5秒自动返回正常模式
- ✓ 实时显示进度和提示信息

**文件**: `APP/app_imu_cal.h/.c`

### 4. 参数系统集成
- ✓ 使用已有的 `app_imu_param.h/.c` 定义参数结构
- ✓ 通过 `mw_param.h/.c` 保存到 Flash
- ✓ 启动自动加载校准参数

### 5. 姿态解算集成
- ✓ 更新 `app_imu.h/.c` 集成校准功能
- ✓ 在校准模式下暂停姿态解算
- ✓ 正常模式下自动应用校准参数

### 6. 按键集成
- ✓ 按键事件回调机制
- ✓ 提供集成示例代码
- ✓ 文档说明如何连接到 freertos.c

### 7. 文档
- ✓ `IMU_CAL_README.md` - 详细使用说明
- ✓ `app_integration_example.h/.c` - 集成示例代码
- ✓ 本文档 - 功能总结

## 文件清单

### 新增文件
```
APP/
├── app_imu_cal.h                    (新建)
├── app_imu_cal.c                    (新建)
├── app_integration_example.h        (新建)
├── app_integration_example.c        (新建)
├── IMU_CAL_README.md                (新建)
└── IMU_CALIBRATION_SUMMARY.md       (新建)

Middleware/utils/
├── accel_calibrator.h               (新建)
├── accel_calibrator.c               (新建)
├── gyro_calibrator.h                (新建)
└── gyro_calibrator.c                (新建)
```

### 修改文件
```
APP/
├── app_imu.h                        (更新)
└── app_imu.c                        (更新)
```

## 校准流程

```
┌─────────────────────────────────────────────────────────┐
│                    正常飞行模式                          │
│             (姿态解算正常运行)                          │
└─────────────────────────┬───────────────────────────────┘
                          │ 长按3秒
                          ▼
┌─────────────────────────────────────────────────────────┐
│              陀螺仪校准（保持静止）                      │
│  - 检测静止                                             │
│  - 采样平均                                             │
│  - 收敛判断                                             │
└─────────────────────────┬───────────────────────────────┘
                          │ 成功
                          ▼
┌─────────────────────────────────────────────────────────┐
│           加速度计六面校准（按提示放6个面）              │
│                                                          │
│  ┌──────────────┐ 短按 ┌──────────────┐                │
│  │  1. 水平    │────▶│  2. 左侧    │                │
│  └──────────────┘      └──────────────┘                │
│         │ 短按               │ 短按                     │
│         ▼                   ▼                           │
│  ┌──────────────┐      ┌──────────────┐                │
│  │  3. 右侧    │      │  4. 机头朝下│                │
│  └──────────────┘      └──────────────┘                │
│         │ 短按               │ 短按                     │
│         ▼                   ▼                           │
│  ┌──────────────┐      ┌──────────────┐                │
│  │  5. 机头朝上│      │  6. 背面    │                │
│  └──────────────┘      └──────────────┘                │
└─────────────────────────┬───────────────────────────────┘
                          │ 第6面采样完成
                          ▼
┌─────────────────────────────────────────────────────────┐
│                  椭球拟合计算                           │
│  - 高斯-牛顿迭代                                        │
│  - 计算 offset/scale/cross                              │
└─────────────────────────┬───────────────────────────────┘
                          │ 计算完成
                          ▼
┌─────────────────────────────────────────────────────────┐
│                  保存到 Flash                           │
│  - 擦除备用扇区                                         │
│  - 写入参数                                             │
│  - 校验                                                 │
└─────────────────────────┬───────────────────────────────┘
                          │ 保存成功
                          ▼
┌─────────────────────────────────────────────────────────┐
│                    完成（显示5秒）                       │
│              自动返回正常飞行模式                        │
└─────────────────────────────────────────────────────────┘
```

## 校准参数

保存到 Flash 的参数结构 (app_imu_calib_t):

```c
/* 陀螺仪 */
float gyro_offset[3];   /* 零偏（°/s）*/
float gyro_scale[3];    /* 缩放（无量纲，标称1.0）*/
float gyro_cross[3];    /* 交叉耦合（无量纲，标称0）*/

/* 加速度计 */
float accel_offset[3];  /* 零偏（g）*/
float accel_scale[3];   /* 缩放（无量纲，标称1.0）*/
float accel_cross[3];   /* 交叉耦合（无量纲，标称0）*/
```

## 校准算法

### 陀螺仪校准
```
对于每个批次:
  1. 采样50个陀螺仪数据
  2. 检查是否在移动（通过加速度变化）
  3. 如果静止，计算平均值
  4. 与上一批比较
  5. 差异 < 0.5°/s 则收敛
  6. 返回平均值作为 gyro_offset
```

### 加速度计校准
使用椭球拟合算法：

```
目标: 找到参数使得 |M*(a + o)| ≈ 1g
其中:
  - a: 原始加速度
  - o: offset
  - M: 缩放和交叉耦合矩阵

     [ sx  cx  cy ]
M =  [ cx  sy  cz ]
     [ cy  cz  sz ]

求解方法: 高斯-牛顿迭代
  - 每次迭代计算雅可比矩阵
  - 求解线性方程组更新参数
  - 直到收敛或达到最大迭代次数
```

## 后续集成步骤（在 freertos.c 中）

### 1. 头文件包含
```c
#include "app_integration_example.h"
```

### 2. 定义集成上下文
```c
static app_integration_t g_integ;
/* 需要全局访问 app_imu_t，或者修改 app_imu.c 暴露指针 */
```

### 3. 在 defaultTask 中集成
```c
void StartDefaultTask(void *argument)
{
    app_integration_init(&g_integ, NULL);  /* 需要传入 IMU 指针 */

    for (;;) {
        app_integration_update(&g_integ);
        osDelay(10);
    }
}
```

### 4. 可选：使用全局变量传递 IMU 指针
由于 `app_imu_t` 在 IMU 线程内定义，最简单的方法是:
- 在 `app_imu.c` 中添加一个全局指针
- 或者在 freertos.c 中定义，传入给两边

## 调试输出

校准过程中会输出以下日志:

```
I/IMU_CAL: calibration started!
I/GYRO_CAL: start calibration... (keep still!)
I/GYRO_CAL: still detected, collecting samples...
I/GYRO_CAL: CONVERGED! offset=(0.123, -0.045, 0.067)
I/IMU_CAL: gyro cal OK
I/ACCEL_CAL: start fit_type=0 samples=6
(放置面 1，按提示)
I/ACCEL_CAL: sample 0: (0.01, 0.02, 1.01) g len=1.01
(放置面 2-6...)
I/ACCEL_CAL: fit done: fitness=0.0012
I/ACCEL_CAL: calibration SUCCESS
I/IMU_CAL: accel cal OK
I/IMU_CAL: saving to flash...
I/PARAM: save OK -> slot ...
I/IMU_CAL: state: ... -> SUCCESS
```

## 参考资料

### 代码参考
- `reference/ardupilot/libraries/AP_AccelCal/`
- `reference/ardupilot/libraries/AP_InertialSensor/AP_InertialSensor.cpp:1604-1760`

### 理论参考
- 椭球拟合（Ellipsoid Fitting）
- 高斯-牛顿迭代法（Gauss-Newton Method）
- 非线性最小二乘优化

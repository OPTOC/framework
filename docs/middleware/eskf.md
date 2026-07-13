# ESKF 状态估计算法库

> 路径：`Middleware/algorithm/eskf/`
> 依赖：`Middleware/utils/math/`。不直接依赖 BSP、HAL、RTOS 或具体 IMU 驱动。

## 1. 定位

ESKF 属于中间层软件算法库，不属于 `device/imu`。`device/imu` 只负责 IMU 抽象、芯片驱动和姿态服务；ESKF 通过公开接口接收上层整理好的传感器物理量，并输出名义状态。

当前版本只接入 IMU：

```
ICM-42688 → mw_imu_read()
          → app_imu 应用校准参数
          → 按 BSP_IMU_ROTATION 旋转到机体系
          ├→ mw_attitude_update9()/update() 生成 Mahony 姿态
          └→ eskf_predict() 生成 ESKF 名义状态
```

`app_imu` 负责数据来源、线程节拍和 1Hz 打印；ESKF 只负责算法状态，不读取按键、不访问 Flash、不直接读硬件。

## 2. 文件拆分

| 文件 | 职责 |
|------|------|
| `eskf.h` | 公共类型、配置结构、名义状态、生命周期与状态访问接口 |
| `eskf.c` | 默认配置、初始化、复位、四元数设定和状态读取 |
| `eskf_config.h` | 编译期宏配置，支持 `BSP_ESKF_*` 或 `ESKF_CFG_*` 覆盖 |
| `eskf_data.c/h` | IMU 数据预处理；后续双子样、时间同步、延迟补偿优先放这里 |
| `eskf_predict.c` | 名义状态预测、状态转移矩阵和协方差预测 |
| `eskf_update.c/h` | 观测更新调度，只负责开关判断、周期等待和数据传入 |
| `eskf_kalman.c/h` | 固定 15 维 Kalman 增益与协方差更新公式 |
| `obs_update/eskf_obs_common.c/h` | 观测更新公共函数：零偏抑制、误差状态反馈到名义状态 |
| `obs_update/eskf_obs_gravity.c/h` | 重力观测残差、观测矩阵、门限、序贯 Kalman 更新 |
| `obs_update/eskf_obs_gps.c/h` | GNSS 位置/速度观测更新预留入口 |
| `obs_update/eskf_obs_mag.c/h` | 磁力计航向观测更新预留入口 |
| `eskf_internal.h` | 算法内部共享声明，避免污染公共接口 |

数学基础能力放在 `Middleware/utils/math/`：
`vector3`、`rotation`、`quat`、`matrix3`、`math_utils`。

## 3. 状态与接口

名义状态 `eskf_nominal_state_t` 包含：

- `pos_ned_m`：NED 位置，单位 m。
- `vel_ned_mps`：NED 速度，单位 m/s。
- `quat_bn`：机体系到 NED 导航系四元数。
- `accel_bias_mps2` / `gyro_bias_rad_s`：IMU 零偏估计。
- `accel_ned_mps2`、`accel_body_mps2`、`gyro_body_rad_s`：最近一次预测中的中间量。

常用接口：

```c
void eskf_init(eskf_t *eskf, const eskf_config_t *cfg);
void eskf_reset(eskf_t *eskf);
void eskf_set_quat(eskf_t *eskf, float w, float x, float y, float z);
void eskf_predict(eskf_t *eskf, const eskf_imu_sample_t *sample);
void eskf_get_state(const eskf_t *eskf, eskf_nominal_state_t *state);
void eskf_get_euler_deg(const eskf_t *eskf, float *roll, float *pitch, float *yaw);
```

## 4. 配置宏

板级默认配置放在 `BSP/board/bsp_board_conf.h` 的 `BSP_ESKF_*` 区域；`eskf_config.h` 会读取这些宏并映射成算法内部的 `ESKF_CFG_*`。若工程编译命令直接定义 `ESKF_CFG_*`，优先使用编译命令值。

| 类别 | 主要宏 | 说明 |
|------|--------|------|
| 噪声 | `BSP_ESKF_ACCEL_NOISE_MPS2`、`BSP_ESKF_GYRO_NOISE_RAD_S` | IMU 白噪声 |
| 零偏随机游走 | `BSP_ESKF_ACCEL_BIAS_RW_MPS2`、`BSP_ESKF_GYRO_BIAS_RW_RAD_S` | 零偏过程噪声 |
| 重力观测 | `BSP_ESKF_GRAVITY_NOISE_MPS2`、`BSP_ESKF_GRAVITY_GATE_MPS2`、`BSP_ESKF_GRAVITY_UPDATE_PERIOD_S`、`BSP_ESKF_GRAVITY_CHI_SQUARE` | 静态/低动态下用加速度方向修正姿态 |
| 输入约定 | `BSP_ESKF_ACCEL_INPUT_IS_GRAVITY` | 当前工程加速度输入按 Mahony 的重力方向约定处理 |
| 观测源开关 | `BSP_ESKF_OBS_*_ENABLE` | 预留 GNSS、磁罗盘、气压计、光流、UWB、轮速等观测源 |

当前默认只开启 `BSP_ESKF_OBS_GRAVITY_ENABLE`，其他观测源宏保持关闭。

## 5. 扩展原则

新增观测源时按以下边界实现：

1. 在 `eskf.h` 中补充观测类型和输入结构，保持公共接口平台无关。
2. 在 `obs_update/`（观测更新）下新增对应观测文件，例如 `eskf_obs_baro.c/h`，实现残差、观测矩阵、门限和误差注入。
3. 在 `eskf_update.c` 中只做调度：等待数据、判断开关、把已同步观测传给对应 `eskf_obs_*` 函数。
4. 在 `eskf_kalman.c` 中复用固定维度增益/协方差更新函数。
5. 在 `BSP_ESKF_OBS_*_ENABLE` / `ESKF_CFG_OBS_*_ENABLE` 中增加编译期开关。
6. APP 只负责把时间戳对齐后的观测数据送入 ESKF，不直接操作内部矩阵。

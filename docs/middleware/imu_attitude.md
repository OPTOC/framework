# IMU 驱动与姿态解算

> 路径：`Middleware/device/imu/`（`imu_dev.h` / `icm42688.{c,h}` / `icm42688_regs.h` / `attitude.{c,h}`）
> + `Middleware/utils/mahony.{c,h}` + `Middleware/utils/math/{vector3,rotation}`

本文档覆盖三层：**统一 IMU 抽象（imu_dev）→ ICM-42688 驱动 → 姿态解算服务（attitude + Mahony）**。

---

## 1. 统一 IMU 抽象（`imu_dev.h`）

用虚函数表与具体芯片解耦，便于扩展其他 IMU。

```c
/* 读取返回码（三态） */
#define IMU_READ_OK      0    /* 新样本可用 */
#define IMU_READ_NODATA  1    /* FIFO 暂无新数据（正常，非错误） */
#define IMU_READ_ERR   (-1)   /* SPI 通信失败 / FIFO 损坏 */

typedef struct {
    int16_t  gyro_x, gyro_y, gyro_z;     /* 原始 LSB */
    int16_t  accel_x, accel_y, accel_z;  /* 原始 LSB */
    int16_t  temp;
    uint32_t timestamp_ms;
} imu_data_t;

typedef struct imu_dev_s {
    const char *name;
    int (*init)(struct imu_dev_s *dev);
    int (*read)(struct imu_dev_s *dev, imu_data_t *data);
    int (*self_test)(struct imu_dev_s *dev);
    int (*get_gyro_fs_dps)(struct imu_dev_s *dev, uint16_t *fs);
    int (*get_accel_fs_g)(struct imu_dev_s *dev, uint16_t *fs);
    void *priv;
} imu_dev_t;

/* 调用宏 */
#define imu_init(dev)         ((dev)->init(dev))
#define imu_read(dev, d)      ((dev)->read((dev), (d)))

/* 物理量转换 */
float imu_gyro_raw_to_dps(int16_t raw, uint16_t fs);   /* LSB → °/s */
float imu_accel_raw_to_g (int16_t raw, uint16_t fs);   /* LSB → g */
```

> 上层（`mw_imu_stm32`）把三态映射为 `APP_OK / APP_NO_DATA / APP_ERR`，见 [`platform_layer.md`](platform_layer.md) §4。

---

## 2. ICM-42688-P/V 驱动（`icm42688.c` + `icm42688_regs.h`）

6 轴 IMU，**FIFO 模式 + AAF 抗混叠滤波**。

```c
typedef struct { icm_gyro_fs_t gyro_fs; icm_accel_fs_t accel_fs; icm_odr_t odr; } icm42688_config_t;

int icm42688_create(imu_dev_t *dev, icm42688_priv_t *priv, const icm42688_config_t *cfg);
const char *icm42688_get_type_name(const imu_dev_t *dev);   /* "ICM-42688-P" / "-V" */
```

**初始化流程**（`icm_op_init`）：WHOAMI 识别（0x47=P / 0xDB=V，重试 5 次）→ 软复位 → 关闭 → 配置量程/ODR → AAF（Bank1/2）→ FIFO 配置（小端 + count-in-records + A+G+T + stop-on-full）→ AFSR 修复 → 启用低噪声模式 LNM → flush → 寄存器回读校验。

**读取流程**（`icm_op_read`）：读 FIFO 计数 → 分块 burst 读（每块 ≤8 包×16B）→ 校验包头 0x68 → 取最新包的 A/G/T/时间戳 → 填 `imu_data_t`。
- FIFO 计数为 0 → `IMU_READ_NODATA`；包头错 → flush + `IMU_READ_ERR`。

**FIFO 包（16B）**：`header(0x68) | accel[3] LE | gyro[3] LE | temp(8b) | timestamp(16b)`。温度：`T(℃)=raw/2.07+25`。

---

## 3. 姿态解算服务（`attitude.c/h`）

封装单个 Mahony 实例 + IMU 安装方向重映射，对 APP 提供「喂数据 / 取角度」的简单接口。

```c
int  mw_attitude_init(void);
void mw_attitude_reset(void);
void mw_attitude_set_rotation(mw_rotation_t r);   /* IMU→机体，24 种标准方向 */

/* 喂原始 LSB（内部做：轴向重映射 → LSB转物理量 → Mahony 更新） */
void mw_attitude_update_raw(int16_t gx,int16_t gy,int16_t gz,
                            int16_t ax,int16_t ay,int16_t az,
                            uint16_t fs_gyro, uint16_t fs_accel, float dt_s);
/* 喂物理量（rad/s + g） */
void mw_attitude_update(float gx,float gy,float gz, float ax,float ay,float az, float dt_s);
/* 喂物理量（rad/s + g + 机体系磁场），磁场已由 APP 完成校准和安装旋转 */
void mw_attitude_update9(float gx,float gy,float gz,
                         float ax,float ay,float az,
                         float mx,float my,float mz, float dt_s);

void mw_attitude_get_euler(float *roll,float *pitch,float *yaw);       /* 弧度 */
void mw_attitude_get_euler_deg(float *roll,float *pitch,float *yaw);   /* 度 */
void mw_attitude_get_quat(float *q0,float *q1,float *q2,float *q3);
bool mw_attitude_get_snapshot(mw_attitude_snapshot_t *out);            /* 跨线程一致性快照 */
bool mw_attitude_is_initialized(void);
```

**线程模型**：单生产者（IMU 250Hz 线程）写、多消费者读。单个 32 位 float 在 ARM M4 上读写原子，但 roll/pitch/yaw/quaternion 是多字段组合，跨线程读取应优先使用 `mw_attitude_get_snapshot()`；内部用 seqlock 序号校验，避免读到半新半旧的姿态。
9 轴磁力计数据不在 `imuThread` 内直接读 I2C，而是由 `defaultTask` 的 `app_mag_monitor` 完成读取、校准和安装旋转后发布到 `app_mag_fusion` 快照；`imuThread` 只消费未过期快照，快照无效或过期时自动退回 6 轴更新。
注意 `app_mag_fusion` 的发布者优先级低于消费者，因此快照读取是非阻塞的；这与姿态缓存“高优先级写、低优先级读”的 seqlock 自旋模型不同。

**安装方向**：`BSP_IMU_ROTATION`（`bsp_board_conf.h`）配置，更新时对 6 个原始分量调用 `vector3_rotate()` 重映射到机体系。24 种旋转定义在 `math/rotation.h`，由 `vector3.c` 实现。

---

## 4. Mahony 互补滤波（`mahony.c/h`）

```c
typedef struct {
    float q0,q1,q2,q3;            /* 四元数 */
    float e_int_x,e_int_y,e_int_z;/* 积分误差（零偏估计） */
    float kp, ki;                 /* 默认 KP=0.5, KI=0.0 */
    bool  initialized;
} mahony_t;

void mahony_init(mahony_t *m, float kp, float ki);   /* <0 用默认 */
void mahony_reset(mahony_t *m);
void mahony_update_6(mahony_t *m, float gx,float gy,float gz,
                                  float ax,float ay,float az, float dt);  /* gyro 为 rad/s, accel 为 g */
void mahony_update_9(mahony_t *m, ..., float mx,float my,float mz, float dt);
void mahony_get_quat(const mahony_t *m, float *q0,...);
void mahony_get_euler(const mahony_t *m, float *roll,float *pitch,float *yaw);
```

**6 轴算法**：加速度归一化（失重时跳过修正，仅陀螺积分）→ 由四元数推估重力方向 → 加速度与估计的叉积得误差 → 比例(Kp)+积分(Ki)修正陀螺 → 四元数一阶积分 → 归一化（Quake III 快速倒数平方根）。
**9 轴算法**：在 6 轴重力修正基础上叠加磁力计方向修正 yaw；当前工程的加速度约定是静止平放 `[0,0,-1]`，因此 `mahony_update_9()` 的重力误差方向与 `mahony_update_6()` 保持一致。

> 参考：Mahony et al., *Nonlinear Complementary Filters on SO(3)*, IEEE TAC 2008。

---

## 5. 典型调用（`app_imu` 250Hz 线程）

```c
imu_data_t d;
if (mw_imu_read(imu, &d) == APP_OK) {
    /* 应用校准（app_imu_apply_calibration） → gyro_cal/accel_cal */
    vector3_rotate(&gyro_cal, mw_attitude_get_rotation());
    vector3_rotate(&accel_cal, mw_attitude_get_rotation());
    if (app_mag_fusion_get_snapshot(&mag) &&
        (now - mag.timestamp_ms) <= APP_IMU_MAG_MAX_AGE_MS) {
        mw_attitude_update9(gyro_cal.x * MW_DEG2RAD,
                            gyro_cal.y * MW_DEG2RAD,
                            gyro_cal.z * MW_DEG2RAD,
                            accel_cal.x, accel_cal.y, accel_cal.z,
                            mag.body_ut.x, mag.body_ut.y, mag.body_ut.z,
                            0.004f);
    } else {
        mw_attitude_update(gyro_cal.x * MW_DEG2RAD,
                           gyro_cal.y * MW_DEG2RAD,
                           gyro_cal.z * MW_DEG2RAD,
                           accel_cal.x, accel_cal.y, accel_cal.z, 0.004f);
    }
    float r,p,y; mw_attitude_get_euler_deg(&r,&p,&y);
}
/* APP_NO_DATA：正常跳过；APP_ERR：累计错误计数用于诊断 */
```

`mw_attitude_update_raw()` 仍保留给未应用校准的原始 LSB 快速路径。校准如何产生 offset/scale/cross 见 [`imu_calibration.md`](imu_calibration.md)；参数如何持久化见 [`param_storage.md`](param_storage.md)。

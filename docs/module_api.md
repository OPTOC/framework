# 模块 API 参考（现状）

> 本文档列出**当前已实现**的公共 API。签名以源码为准；如与代码不符以代码为准。
> 未实现接口集中在文末「路线图接口」。

---

## 一、BSP 层 API

统一返回码（`BSP/bsp_ret.h`）：

```c
typedef enum {
    BSP_OK = 0, BSP_ERR = -1, BSP_TIMEOUT = -2, BSP_BUSY = -3, BSP_NODEV = -4,
} bsp_ret_t;
```

所有 BSP 模块采用**不透明句柄**：`bsp_xxx_init(&cfg)` 返回 `bsp_xxx_dev`（失败返回 `NULL`），后续操作传句柄。

### 1.1 GPIO（`bsp_gpio.h`）

```c
bsp_gpio_dev    bsp_gpio_init(const bsp_gpio_config_t *config);
bsp_gpio_state_t bsp_gpio_read(bsp_gpio_dev dev);
bsp_ret_t       bsp_gpio_write(bsp_gpio_dev dev, bsp_gpio_state_t state);
bsp_ret_t       bsp_gpio_toggle(bsp_gpio_dev dev);
bsp_ret_t       bsp_gpio_interrupt(bsp_gpio_dev dev, bsp_gpio_it_type_t type,
                                   bsp_gpio_callback_t cb, void *arg);
bsp_ret_t       bsp_gpio_interrupt_enable(bsp_gpio_dev dev);
bsp_ret_t       bsp_gpio_interrupt_disable(bsp_gpio_dev dev);
```

### 1.2 UART（`bsp_uart.h`）

```c
bsp_uart_dev bsp_uart_init(const bsp_uart_config_t *config);
bsp_ret_t    bsp_uart_send(bsp_uart_dev dev, const uint8_t *data, size_t len, uint32_t timeout);
bsp_ret_t    bsp_uart_receive(bsp_uart_dev dev, uint8_t *data, size_t len, uint32_t timeout);
bsp_ret_t    bsp_uart_send_it/_dma(...);      // 非阻塞发送
bsp_ret_t    bsp_uart_receive_it/_dma(...);   // 非阻塞接收
bsp_ret_t    bsp_uart_register_callback(bsp_uart_dev dev, bsp_uart_callback_t cb, void *arg);
void         bsp_uart_poll(bsp_uart_dev dev);
```

### 1.3 PWM（`bsp_pwm.h`）

```c
bsp_pwm_dev bsp_pwm_init(const bsp_pwm_config_t *config);
bsp_pwm_dev bsp_pwm_add_channel(bsp_pwm_dev existing, bsp_pwm_channel_t ch, bsp_pwm_polarity_t pol);
bsp_ret_t   bsp_pwm_set_duty(bsp_pwm_dev dev, uint32_t duty);   // 0~resolution
bsp_ret_t   bsp_pwm_set_frequency(bsp_pwm_dev dev, uint32_t hz);
bsp_ret_t   bsp_pwm_start(bsp_pwm_dev dev);
bsp_ret_t   bsp_pwm_stop(bsp_pwm_dev dev);
```

> `bsp_pwm_add_channel()` 用于同一定时器复用多通道（如 TIM4 CH1/CH2），避免重复 `HAL_TIM_PWM_Init` 破坏已配置通道。

### 1.4 ADC（`bsp_adc.h`）

```c
bsp_adc_dev bsp_adc_init(const bsp_adc_config_t *config);
bsp_ret_t   bsp_adc_start_poll(bsp_adc_dev dev);
bsp_ret_t   bsp_adc_start_dma(bsp_adc_dev dev);
uint16_t    bsp_adc_read_channel(bsp_adc_dev dev, bsp_adc_channel_t ch);   // 0~4095
bsp_ret_t   bsp_adc_get_data(bsp_adc_dev dev, uint16_t *data, size_t count);
```

### 1.5 I2C（`bsp_i2c.h`）

```c
bsp_i2c_dev bsp_i2c_init(const bsp_i2c_config_t *config);
bsp_ret_t   bsp_i2c_master_transmit(bsp_i2c_dev dev, uint16_t addr, const uint8_t *data, size_t len, uint32_t timeout);
bsp_ret_t   bsp_i2c_master_receive (bsp_i2c_dev dev, uint16_t addr, uint8_t *data, size_t len, uint32_t timeout);
bsp_ret_t   bsp_i2c_mem_write(bsp_i2c_dev dev, uint16_t addr, uint16_t reg, uint8_t reg_size, const uint8_t *data, size_t len, uint32_t timeout);
bsp_ret_t   bsp_i2c_mem_read (bsp_i2c_dev dev, uint16_t addr, uint16_t reg, uint8_t reg_size, uint8_t *data, size_t len, uint32_t timeout);
// 另有 *_it / *_dma 变体与 bsp_i2c_is_device_ready()
```

### 1.6 SPI（`bsp_spi.h`）

```c
bsp_spi_dev bsp_spi_init(const bsp_spi_config_t *config);
bsp_ret_t   bsp_spi_transmit(bsp_spi_dev dev, const uint8_t *data, size_t len, uint32_t timeout);
bsp_ret_t   bsp_spi_receive (bsp_spi_dev dev, uint8_t *data, size_t len, uint32_t timeout);
bsp_ret_t   bsp_spi_transmit_receive(bsp_spi_dev dev, const uint8_t *tx, uint8_t *rx, size_t len, uint32_t timeout);
bsp_ret_t   bsp_spi_cs_low(bsp_spi_dev dev);    // 软件 NSS
bsp_ret_t   bsp_spi_cs_high(bsp_spi_dev dev);
// 另有 *_it / *_dma 变体
```

### 1.7 Flash（`bsp_flash.h`）

```c
bsp_ret_t bsp_flash_unlock(void);
bsp_ret_t bsp_flash_lock(void);
bsp_ret_t bsp_flash_erase_sector(uint32_t sector);
bsp_ret_t bsp_flash_write(uint32_t addr, const void *data, size_t len);
bsp_ret_t bsp_flash_read (uint32_t addr, void *data, size_t len);
bool      bsp_flash_is_erased(uint32_t addr, size_t len);
uint32_t  bsp_flash_sector_addr(uint32_t sector);
uint32_t  bsp_flash_sector_size(uint32_t sector);
```

### 1.8 Board（`bsp_board.h`）

```c
bsp_ret_t bsp_board_init(void);   // 板级总初始化（被 main.c 调用）
// 各外设 getter：bsp_board_get_led_status() / _spi_sensor() / _i2c_sensor() ...
```

完整 API（含配置结构体、枚举、便捷宏、板级实例）见 [`bsp/bsp_api.md`](bsp/bsp_api.md)。

---

## 二、Middleware 层 API

### 2.1 设备 getter + 基础操作（`mw.h`）

```c
void mw_init(void);                       // 中间层总初始化（main.c 调用）

/* GPIO（LED / 按键） */
mw_dev_t mw_get_led_status(void);
mw_dev_t mw_get_led_error(void);
mw_dev_t mw_get_btn_user(void);
mw_gpio_state_t mw_gpio_read(mw_dev_t dev);
void     mw_gpio_write(mw_dev_t dev, mw_gpio_state_t state);   // MW_GPIO_LOW/HIGH
void     mw_gpio_toggle(mw_dev_t dev);

/* UART + printf */
mw_dev_t  mw_get_uart_debug(void);
mw_dev_t  mw_get_uart2(void);
app_ret_t mw_uart_send_string(mw_dev_t dev, const char *str, size_t len);
void      mw_uart_send_char(mw_dev_t dev, char ch);
int       mw_printf(const char *fmt, ...);    // 重定向到 MW_PRINTF_UART（默认 UART1 调试口）

/* PWM（占空比 0~100%） */
mw_pwm_dev_t mw_get_pwm_motor(void);
mw_pwm_dev_t mw_get_pwm_servo(void);
app_ret_t    mw_pwm_set_duty(mw_pwm_dev_t dev, uint8_t duty);
uint8_t      mw_pwm_get_duty(mw_pwm_dev_t dev);

/* ADC（12-bit，0~4095） */
mw_adc_dev_t mw_get_adc_battery(void);
uint16_t     mw_adc_read_channel(mw_adc_dev_t dev, uint8_t channel);

/* I2C 平台封装（mw_i2c_stm32.h，设备驱动使用，APP 通常不直接调用） */
mw_i2c_dev_t mw_i2c_get_sensor(void);
app_ret_t    mw_i2c_mem_read(mw_i2c_dev_t dev, uint8_t addr_7bit,
                             uint16_t reg, uint8_t reg_size,
                             uint8_t *data, size_t len, uint32_t timeout_ms);

/* 时间 */
app_time_t mw_time_get_ms(void);
uint64_t   mw_time_get_us(void);
```

### 2.2 IMU（`mw.h`）

```c
mw_imu_dev_t mw_get_imu(void);                         // 未初始化返回 NULL
app_ret_t    mw_imu_read(mw_imu_dev_t dev, void *data);// 返回 APP_OK/APP_NO_DATA/APP_ERR
const char  *mw_imu_get_type_name(mw_imu_dev_t dev);   // 如 "ICM-42688-P"
```

`data` 指向 `imu_data_t`（`imu_dev.h`）：原始陀螺/加速度/温度 LSB + 时间戳。返回码三态语义见 [`middleware/imu_attitude.md`](middleware/imu_attitude.md)。

### 2.3 姿态解算（`attitude.h`，经 `mw.h` 间接引入）

```c
int  mw_attitude_init(void);
void mw_attitude_reset(void);
void mw_attitude_set_rotation(mw_rotation_t r);   // IMU 安装方向（24 种）
void mw_attitude_update_raw(int16_t gx,int16_t gy,int16_t gz,
                            int16_t ax,int16_t ay,int16_t az,
                            uint16_t fs_gyro, uint16_t fs_accel, float dt_s);
void mw_attitude_update(float gx,float gy,float gz, float ax,float ay,float az, float dt_s);
void mw_attitude_update9(float gx,float gy,float gz,
                         float ax,float ay,float az,
                         float mx,float my,float mz, float dt_s);
void mw_attitude_get_euler(float *roll, float *pitch, float *yaw);          // 弧度
void mw_attitude_get_euler_deg(float *roll, float *pitch, float *yaw);      // 度
void mw_attitude_get_quat(float *q0, float *q1, float *q2, float *q3);
bool mw_attitude_get_snapshot(mw_attitude_snapshot_t *out);                 // 跨线程一致性快照
bool mw_attitude_is_initialized(void);
```

### 2.4 磁力计（`mag_dev.h` / `mw.h` / `mag_calibrator.h`）

```c
typedef struct mag_dev_s *mw_mag_dev_t;

mw_mag_dev_t mw_get_mag(void);                  // 当前默认 QMC5883
app_ret_t    mw_mag_read(mw_mag_dev_t dev, void *data); // data 指向 mag_data_t
const char  *mw_mag_get_type_name(mw_mag_dev_t dev);
void         mw_mag_set_rotation(mw_rotation_t r);
mw_rotation_t mw_mag_get_rotation(void);

/* 磁力计校准器：输入 uT 样本，输出 hard-iron + scale 参数 */
void mag_cal_init(mag_calibrator_t *cal);
void mag_cal_start(mag_calibrator_t *cal);
void mag_cal_new_sample(mag_calibrator_t *cal, vector3f_t sample_ut);
bool mag_cal_get_param(const mag_calibrator_t *cal, mag_cal_param_t *out);
```

`mag_data_t` 包含 raw 三轴、uT 三轴、温度、状态寄存器和时间戳。返回码同样使用 `APP_OK` / `APP_NO_DATA` / `APP_ERR` 三态。校准器不读硬件，只做样本去重、覆盖度检查和拟合。详见 [`middleware/mag.md`](middleware/mag.md)。

### 2.5 ESKF 状态估计（`eskf.h`）

```c
typedef struct {
    vector3f_t gyro_rad_s;   /* 机体系角速度，rad/s */
    vector3f_t accel_g;      /* 校准/旋转后的机体系加速度，g */
    float dt_s;              /* 预测步长，s */
} eskf_imu_sample_t;

void eskf_init(eskf_t *eskf, const eskf_config_t *cfg);
void eskf_reset(eskf_t *eskf);
void eskf_set_quat(eskf_t *eskf, float w, float x, float y, float z);
void eskf_predict(eskf_t *eskf, const eskf_imu_sample_t *sample);
void eskf_get_state(const eskf_t *eskf, eskf_nominal_state_t *state);
void eskf_get_euler_deg(const eskf_t *eskf, float *roll, float *pitch, float *yaw);
```

ESKF 位于 `Middleware/algorithm/eskf/`，当前由 `app_imu` 送入已校准、已旋转的 IMU 数据；具体观测模型拆到 `Middleware/algorithm/eskf/obs_update/`（观测更新）。详见 [`middleware/eskf.md`](middleware/eskf.md)。

### 2.6 参数存储（`param.h`，经 `mw.h` 间接引入）

```c
void           mw_param_init(void);
mw_param_ret_t mw_param_register(const mw_param_group_t *g);   // load 前注册
mw_param_ret_t mw_param_load_all(void);
mw_param_ret_t mw_param_save_all(void);                        // 阻塞 1~4s，勿在 ISR/高优先级调
mw_param_ret_t mw_param_reset_group(uint16_t group_id);
mw_param_ret_t mw_param_erase_all(void);
int            mw_param_get_active_slot(void);                 // 0=A,1=B,-1=无效
uint32_t       mw_param_get_seq(void);
```

详见 [`middleware/param_storage.md`](middleware/param_storage.md)。

### 2.7 日志（`debug.h`）

```c
#define MW_LOG_E(module, ...)   // 错误
#define MW_LOG_W(module, ...)   // 警告
#define MW_LOG_I(module, ...)   // 信息
#define MW_LOG_D(module, ...)   // 调试
void           mw_log_init(mw_log_output_fn_t output);
void           mw_log_set_level(mw_log_level_t level);
int            mw_log_set_module_level(const char *module, mw_log_level_t level);
void           mw_log_set_color(bool en);
void           mw_log_set_file_info(bool en);
```

非阻塞后端（`mw_log_port.h`）：`mw_log_port_init()` / `mw_log_port_task()` / `mw_log_port_dropped()`，物理出口经 `mw_log_port_set_sink()` / `mw_log_port_get_sink()` 在 UART / USB CDC / 双发间切换（默认 `MW_LOG_SINK_USB`）。详见 [`middleware/logging.md`](middleware/logging.md)。

### 2.8 OS 封装（`os_task.h`）

```c
int  mw_os_task_create(const char *name, mw_task_fn fn, void *arg,
                       uint32_t stack_words, uint32_t priority, mw_task_handle_t *out);
void mw_os_delay_ms(uint32_t ms);                              // 相对延时
void mw_os_delay_until_ms(uint32_t *last_wake_ms, uint32_t period_ms);  // 绝对周期节拍
```

### 2.9 IMU / 磁力计 / 按键 / 校准 / 数学（设备与工具）

```c
/* IMU 驱动（imu_dev.h / icm42688.h）：通常由 mw_imu_stm32 内部实例化 */
int   icm42688_create(imu_dev_t *dev, icm42688_priv_t *priv, const icm42688_config_t *cfg);
#define imu_init(dev)        /* 初始化 */
#define imu_read(dev, d)     /* 读取，返回 IMU_READ_OK/NODATA/ERR */
float imu_gyro_raw_to_dps(int16_t raw, uint16_t fs);
float imu_accel_raw_to_g(int16_t raw, uint16_t fs);

/* 按键（button.h） */
app_ret_t button_init(button_t *b, mw_dev_t gpio, bool active_low);
void      button_tick(button_t *b);                            // 周期 10ms 调用
void      button_register_callback(button_t *b, button_event_cb_t cb, void *arg);

/* 校准（gyro_calibrator.h / accel_calibrator.h / mag_calibrator.h） */
bool gyro_cal_start(gyro_calibrator_t *cal);
void gyro_cal_new_sample(gyro_calibrator_t *cal, const vector3f_t *gyro, const vector3f_t *accel);
bool accel_cal_start(accel_calibrator_t *cal, accel_cal_fit_type_t fit, uint8_t n, float t);
void accel_cal_new_sample(accel_calibrator_t *cal, const vector3f_t *accel, float dt, uint32_t now_ms);
void mag_cal_start(mag_calibrator_t *cal);
void mag_cal_new_sample(mag_calibrator_t *cal, vector3f_t sample_ut);

/* Mahony（mahony.h）/ 数学工具（vector3.h / quat.h / matrix3.h） */
void mahony_init(mahony_t *m, float kp, float ki);
void mahony_update_6(mahony_t *m, float gx,float gy,float gz, float ax,float ay,float az, float dt);
void vector3_rotate(vector3f_t *v, mw_rotation_t r);

/* CRC32（crc.h） */
uint32_t mw_crc32(const void *data, size_t len);
```

### 2.10 GPS 前端与串口协议接收（`gps_dev.h` / `serial_manager.h`）

```c
/* GPS/GNSS 前端（前后端分离：NMEA/UBX 后端 → 协议无关 gps_state_t） */
void               gps_dev_init(gps_dev_t *gps, gps_protocol_t protocol);   // AUTO/NMEA/UBLOX
gps_frame_result_t gps_dev_process_byte(gps_dev_t *gps, uint8_t byte, uint32_t now_ms);
const gps_state_t *gps_dev_get_state(const gps_dev_t *gps);
bool               gps_dev_has_link(const gps_dev_t *gps, uint32_t now_ms, uint32_t timeout_ms);
bool               gps_dev_has_fix (const gps_dev_t *gps, uint32_t now_ms, uint32_t timeout_ms);
const char        *gps_protocol_name(gps_protocol_t p);   const char *gps_fix_type_name(gps_fix_type_t t);

/* 串口协议表：按协议号查找已注册串口/波特率（Serial0..3 映射见 bsp_board_conf.h） */
mw_dev_t mw_uart_find_serial(serial_protocol_t protocol, uint8_t instance);
uint32_t serial_manager_find_baudrate(serial_protocol_t protocol, uint8_t instance);
```

`gps_state_t` 采用整数定点：经纬度 deg×1e7、海拔 mm、速度 cm/s、航向 centi-degree。MAVLink/CRSF 接收后端见 `mavlink_receiver.h` / `elrs_receiver.h`。详见 [`middleware/gps.md`](middleware/gps.md)。

### 2.11 气压计（`baro_dev.h` / `mw.h`）

```c
typedef struct baro_dev_s *mw_baro_dev_t;

mw_baro_dev_t mw_get_baro(void);                    // 当前默认 SPL06/SPA06，未初始化返回 NULL
app_ret_t     mw_baro_read(mw_baro_dev_t dev,
                           void *data);             // data 指向 baro_data_t，三态返回
const char   *mw_baro_get_type_name(mw_baro_dev_t dev); // "SPL06" / "SPA06"
```

`baro_data_t`（`baro_dev.h`）含 `pressure_pa`（Pa）、`temperature_c`（℃）、`altitude_m`（标准大气反推，未做地面校准）、24 位原始值与状态寄存器。后端 SPL06 按芯片 ID 自动识别 SPL06(0x10)/SPA06(0x11)，与磁力计共用 I2C1，地址 0x76。详见 [`middleware/baro.md`](middleware/baro.md)。

---

## 三、APP 层 API

各应用统一采用 `init(ctx, ...)` + `update(ctx)` 模式（上下文由调用方静态持有）。

```c
/* IMU 姿态线程 */
void app_imu_init(app_imu_t *app);
void app_imu_thread_entry(void *arg);                  // 250Hz 线程入口
void app_imu_print_once(app_imu_t *app);
app_imu_t *app_imu_get_context(void);

/* IMU 校准 */
void app_imu_cal_init(app_imu_cal_t *cal, imu_dev_t *imu_dev);
void app_imu_cal_update(app_imu_cal_t *cal, const vector3f_t *gyro_raw,
                        const vector3f_t *accel_raw, uint32_t now_ms, float dt);
imu_cal_state_t app_imu_cal_get_state(const app_imu_cal_t *cal);
const char     *app_imu_cal_get_message(const app_imu_cal_t *cal);

/* 参数 */
void app_param_init_and_load(void);                    // main.c 调用一次
int  app_param_save(void);
const app_imu_calib_t *app_imu_param_get(void);
app_imu_calib_t       *app_imu_param_get_mut(void);
const app_mag_calib_t *app_mag_param_get(void);
app_mag_calib_t       *app_mag_param_get_mut(void);
const app_pid_gains_t *app_pid_param_get(void);

/* 磁力计校准 / 监控 */
void app_mag_cal_init(app_mag_cal_t *cal);
void app_mag_cal_update(app_mag_cal_t *cal);
void app_mag_cal_start(app_mag_cal_t *cal, uint32_t now_ms);
void app_mag_monitor_init(app_mag_monitor_t *mon);
void app_mag_monitor_update(app_mag_monitor_t *mon);
void app_mag_fusion_init(void);
void app_mag_fusion_publish(const vector3f_t *body_ut, uint32_t timestamp_ms);
void app_mag_fusion_invalidate(uint32_t timestamp_ms);
bool app_mag_fusion_get_snapshot(app_mag_fusion_sample_t *out);

/* 串口协议接收验证（init + update；1Hz 打印统计与原始快照） */
void app_gps_monitor_init(app_gps_monitor_t *mon);
void app_gps_monitor_update(app_gps_monitor_t *mon);
void app_mavlink_monitor_init(app_mavlink_monitor_t *mon);
void app_mavlink_monitor_update(app_mavlink_monitor_t *mon);
void app_crsf_monitor_init(app_crsf_monitor_t *mon);
void app_crsf_monitor_update(app_crsf_monitor_t *mon);

/* 气压计监控（init + update；~30ms 读，1Hz 打印气压/温度/海拔） */
void app_baro_monitor_init(app_baro_monitor_t *mon);
void app_baro_monitor_update(app_baro_monitor_t *mon);

/* 按键 */
void app_key_init(app_key_t *k);
void app_key_update(app_key_t *k);                     // 10ms tick
void app_key_register_callback(app_key_t *k, button_event_cb_t cb, void *arg);

/* 演示应用（init + update） */
void app_led_init(app_led_t *led);   void app_led_update(app_led_t *led);
void app_uart_init(app_uart_t *u, const char *msg);   void app_uart_update(app_uart_t *u);
void app_pwm_sweep_init(app_pwm_sweep_t *s, uint8_t step, uint32_t interval_ms);
void app_pwm_sweep_update(app_pwm_sweep_t *s);
void app_adc_init(app_adc_t *a, uint32_t interval_ms); void app_adc_update(app_adc_t *a);
```

详见 [`app/applications.md`](app/applications.md)。

---

## 四、路线图接口（尚未实现）

下列接口在早期设计中规划，**当前代码不存在**，仅作占位参考：

```c
/* 飞控核心 */
void  app_pid_init(...);  float app_pid_update(...);
void  app_mixer_write(uint16_t *motors, float out[4]);
void  app_attitude_update(float thr, float roll, float pitch, float yaw);

/* 传感器扩展 */
// 气压计读取已由 mw_baro_read()/baro_dev 提供（见 §2.11），GPS 接收侧由 gps_dev_*（§2.10）；此处留作导航消费接口

/* 通信协议 */
bsp_ret_t msp_register_cmd(...);  void mavlink_send(...);   // MAVLink/CRSF 目前仅接收解析，发送侧待建

/* OS 封装扩展 */
os_sem_*, os_mutex_*, os_queue_*, os_timer_*   // 当前仅 mw_os_task / 延时
```

实现这些接口时，请同步把对应条目从「路线图」移入正文，并更新 [`frame_design.md`](frame_design.md) §八。

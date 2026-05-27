# 模块 API 参考

## 一、BSP 层核心 API

### 1.1 GPIO

```c
bsp_ret_t bsp_gpio_init(void);
bsp_ret_t bsp_gpio_write(uint16_t pin, uint8_t state);   // state: 0=低 1=高
uint8_t   bsp_gpio_read(uint16_t pin);
bsp_ret_t bsp_gpio_irq_register(uint16_t pin, uint8_t mode,
            void (*callback)(uint16_t pin), void* user_data);
```

### 1.2 SPI

```c
bsp_ret_t bsp_spi_init(bsp_spi_dev* dev, const bsp_spi_config_t* cfg);
bsp_ret_t bsp_spi_transfer(bsp_spi_dev dev, uint8_t* tx_buf,
            uint8_t* rx_buf, uint16_t len, uint32_t timeout_ms);
bsp_ret_t bsp_spi_set_cb(bsp_spi_dev dev, bsp_spi_callback_t cb, void* data);
```

### 1.3 I2C

```c
bsp_ret_t bsp_i2c_init(bsp_i2c_dev* dev, const bsp_i2c_config_t* cfg);
bsp_ret_t bsp_i2c_write_reg(bsp_i2c_dev dev, uint8_t addr,
            uint8_t reg, uint8_t data);
bsp_ret_t bsp_i2c_read_reg(bsp_i2c_dev dev, uint8_t addr,
            uint8_t reg, uint8_t* data);
bsp_ret_t bsp_i2c_read_regs(bsp_i2c_dev dev, uint8_t addr,
            uint8_t reg, uint8_t* buf, uint16_t len);
```

### 1.4 UART

```c
bsp_ret_t bsp_uart_init(bsp_uart_dev dev, const bsp_uart_config_t* cfg);
bsp_ret_t bsp_uart_write(bsp_uart_dev dev, const uint8_t* data, uint16_t len);
bsp_ret_t bsp_uart_set_rx_cb(bsp_uart_dev dev, bsp_uart_rx_cb_t cb, void* data);
```

### 1.5 Timer / PWM

```c
bsp_ret_t bsp_timer_init(bsp_timer_dev dev, const bsp_timer_config_t* cfg);
bsp_ret_t bsp_timer_pwm_start(uint8_t ch, uint32_t freq, float duty);
bsp_ret_t bsp_timer_capture_start(uint8_t ch, void (*callback)(uint32_t val));
bsp_ret_t bsp_timer_int_attach(uint8_t tim_id, uint32_t period_us,
            void (*callback)(void));
```

### 1.6 ADC

```c
bsp_ret_t bsp_adc_init(bsp_adc_dev dev, const bsp_adc_config_t* cfg);
uint32_t  bsp_adc_read(bsp_adc_dev dev, uint8_t ch);
bsp_ret_t bsp_adc_read_dma(bsp_adc_dev dev, uint32_t* buf, uint16_t len);
```

### 1.7 Board

```c
void bsp_board_init(void);           // 板级总初始化入口
#define BSP_IO_XXX                   // 所有引脚宏集中定义
```

---

## 二、Middleware 层核心 API

### 2.1 IMU 设备

```c
extern imu_dev_t imu_dev1;           // 板级声明
int  imu_init(imu_dev_t* dev);
int  imu_read(imu_dev_t* dev, imu_data_t* data);
int  imu_self_test(imu_dev_t* dev);
int  imu_calibrate(imu_dev_t* dev, int type);
```

### 2.2 按键

```c
bsp_ret_t button_init(void);
button_event_t button_get_event(uint8_t id);  // 返回 BUTTON_NONE/CLICK/DOUBLE/LONG
void button_attach_cb(uint8_t id, button_event_t ev, void (*cb)(void));
```

### 2.3 LED

```c
bsp_ret_t led_init(void);
bsp_ret_t led_set_pattern(uint8_t id, led_pattern_t pat); // PAT_OFF/ON/BLINK/SLOW/PULSE
void led_update(void);   // 在 10ms 周期任务中调用
```

### 2.4 MSP 协议

```c
bsp_ret_t msp_init(bsp_uart_dev uart);
bsp_ret_t msp_register_cmd(uint16_t cmd, msp_handler_t handler, void* data);
void      msp_update(void);  // 在串口任务中调用
```

### 2.5 环形缓冲区

```c
rb_handle_t rb_init(uint8_t* buf, uint16_t size);
int        rb_push(rb_handle_t h, uint8_t byte);
int        rb_pop(rb_handle_t h, uint8_t* byte);
uint16_t   rb_available(rb_handle_t h);
```

### 2.6 滤波器

```c
float lpf_calc(lpf_t* f, float input, float cutoff_hz, float dt);
float moving_avg(mavg_t* m, float input, uint8_t window);
```

---

## 三、OS 层核心 API

```c
bsp_ret_t os_task_create(os_task_id_t id);
void      os_task_delay(uint32_t ms);
bsp_ret_t os_mutex_create(os_mutex_t* m);
bsp_ret_t os_mutex_lock(os_mutex_t m, uint32_t timeout_ms);
bsp_ret_t os_mutex_unlock(os_mutex_t m);
bsp_ret_t os_queue_create(os_queue_t* q, uint16_t len, uint16_t item_size);
bsp_ret_t os_queue_send(os_queue_t q, const void* item, uint32_t timeout_ms);
bsp_ret_t os_queue_recv(os_queue_t q, void* item, uint32_t timeout_ms);
```

---

## 四、APP 层核心 API

```c
// PID
void app_pid_init(app_pid_t* p, float kp, float ki, float kd, float dt);
float app_pid_update(app_pid_t* p, float setpoint, float measurement);

// IMU
void app_imu_init(void);
void app_imu_update(void);
float app_imu_get_roll(void), app_imu_get_pitch(void), app_imu_get_yaw(void);

// 混控
void app_mixer_init(mixer_type_t type);  // MIXER_QUADX / MIXER_TRI / MIXER_WING
void app_mixer_write(uint16_t* motors, float out[4]);

// 姿态控制
void app_attitude_init(void);
void app_attitude_update(float rc_throttle, float rc_roll, float rc_pitch, float rc_yaw);

// 遥控
void app_rc_init(void);
void app_rc_update(void);
int16_t app_rc_get_channel(uint8_t ch);

// 飞行模式
flight_mode_t app_mode_get(void);
void app_mode_set(flight_mode_t mode);

// 解锁
bool app_arm_is_armed(void);
bsp_ret_t app_arm_toggle(bool armed);

// 失控保护
void app_failsafe_init(void);
void app_failsafe_update(void);
```

# BSP 层 API 参考

> 完整列出 BSP 各模块的公共 API、配置结构体、枚举、便捷宏与板级实例。返回码见 `bsp_ret.h`：
> `BSP_OK(0) / BSP_ERR(-1) / BSP_TIMEOUT(-2) / BSP_BUSY(-3) / BSP_NODEV(-4)`。

所有模块遵循**不透明句柄**模式：`bsp_xxx_init(&cfg)` 返回 `bsp_xxx_dev`（失败 `NULL`），后续操作传句柄。

---

## 1. GPIO（`bsp_gpio.h`）

**枚举**：`bsp_gpio_mode_t`（IN_FLOATING / IN_PULLUP / IN_PULLDOWN / OUT_PP / OUT_OD / AF_PP / AF_OD / ANALOG）、`bsp_gpio_speed_t`（LOW/MEDIUM/FAST/HIGH）、`bsp_gpio_state_t`（LOW/HIGH）、`bsp_gpio_it_type_t`（RISING/FALLING/BOTH）。

```c
typedef struct {
    GPIO_TypeDef    *port;
    uint16_t         pin;
    bsp_gpio_mode_t  mode;
    bsp_gpio_speed_t speed;
} bsp_gpio_config_t;

typedef void (*bsp_gpio_callback_t)(uint16_t pin, bsp_gpio_state_t state, void *arg);

bsp_gpio_dev     bsp_gpio_init(const bsp_gpio_config_t *config);
bsp_gpio_state_t bsp_gpio_read(bsp_gpio_dev dev);
bsp_ret_t        bsp_gpio_write(bsp_gpio_dev dev, bsp_gpio_state_t state);
bsp_ret_t        bsp_gpio_toggle(bsp_gpio_dev dev);
bsp_ret_t        bsp_gpio_interrupt(bsp_gpio_dev dev, bsp_gpio_it_type_t type,
                                    bsp_gpio_callback_t cb, void *arg);
bsp_ret_t        bsp_gpio_interrupt_enable/disable(bsp_gpio_dev dev);
bsp_ret_t        bsp_gpio_deinit(bsp_gpio_dev dev);
```

便捷宏：`BSP_GPIO_INIT_OUT_PP(port,pin)`、`BSP_GPIO_INIT_IN_PULLUP(port,pin)`、`BSP_LED_ON/OFF/TOGGLE(dev)`。

**板级实例**：`led_status_dev`(PA13)、`led_error_dev`(PA14)、`btn_user_dev`(PB10)；getter `bsp_board_get_led_status/_led_error/_btn_user()`。

---

## 2. UART（`bsp_uart.h`）

**枚举**：`bsp_uart_mode_t`（BLOCKING/IT/DMA）、字长/停止位/校验、`bsp_uart_event_t`（TX_COMPLETE/RX_COMPLETE/ERROR）。

```c
typedef struct {
    USART_TypeDef *instance; uint32_t baudrate;
    bsp_uart_word_length_t word_length; bsp_uart_stopbits_t stop_bits; bsp_uart_parity_t parity;
    bsp_uart_mode_t tx_mode, rx_mode;
    DMA_Stream_TypeDef *tx_dma_stream, *rx_dma_stream; uint32_t tx_dma_channel, rx_dma_channel;
} bsp_uart_config_t;

typedef void (*bsp_uart_callback_t)(bsp_uart_event_t event, uint8_t *data, size_t len, void *arg);

bsp_uart_dev bsp_uart_init(const bsp_uart_config_t *config);
bsp_ret_t    bsp_uart_send/receive(dev, data, len, timeout);     // 阻塞
bsp_ret_t    bsp_uart_send_it/receive_it(dev, data, len);        // 中断
bsp_ret_t    bsp_uart_send_dma/receive_dma(dev, data, len);      // DMA
bsp_ret_t    bsp_uart_register_callback(dev, cb, arg);
void         bsp_uart_poll(dev);
USART_TypeDef *bsp_uart_get_instance(dev);
```

**板级实例**：`uart_debug_dev`(USART1, PA9/PA10, 115200)、`uart2_dev`(USART2, PA2/PA3, 115200)；getter `bsp_board_get_debug_uart/_uart2()`。

---

## 3. PWM（`bsp_pwm.h`）

**枚举**：`bsp_pwm_channel_t`（CH1~CH4）、`bsp_pwm_polarity_t`（NORMAL/INVERTED）。

```c
typedef struct {
    TIM_TypeDef *instance; uint32_t frequency, resolution;
    bsp_pwm_channel_t channel; bsp_pwm_polarity_t polarity;
} bsp_pwm_config_t;

bsp_pwm_dev bsp_pwm_init(const bsp_pwm_config_t *config);
bsp_pwm_dev bsp_pwm_add_channel(bsp_pwm_dev existing, bsp_pwm_channel_t ch, bsp_pwm_polarity_t pol);
bsp_ret_t   bsp_pwm_set_duty(dev, uint32_t duty);          // 0~resolution
uint32_t    bsp_pwm_get_duty(dev);
bsp_ret_t   bsp_pwm_set_frequency(dev, uint32_t hz);
bsp_ret_t   bsp_pwm_start/stop(dev);
bsp_ret_t   bsp_pwm_register_capture_callback(dev, cb, arg);
```

> **多通道复用**：同一 TIM 的第二个通道用 `bsp_pwm_add_channel()` 添加，避免重复 `HAL_TIM_PWM_Init` 破坏已配通道。

**板级实例**：`pwm_motor_dev`(TIM4 CH1, PB6)、`pwm_servo_dev`(TIM4 CH2, PB7)；400Hz，分辨率 10000（0.01%）。getter `bsp_board_get_pwm_motor/_servo()`。

---

## 4. ADC（`bsp_adc.h`）

**枚举**：`bsp_adc_channel_t`（0~15）、`bsp_adc_mode_t`（POLL/IT/DMA）。

```c
typedef struct {
    ADC_TypeDef *instance; bsp_adc_mode_t mode;
    uint8_t num_channels; const bsp_adc_channel_t *channels;
} bsp_adc_config_t;

bsp_adc_dev bsp_adc_init(const bsp_adc_config_t *config);
bsp_ret_t   bsp_adc_start_poll/start_dma/stop_dma(dev);
uint16_t    bsp_adc_read_channel(dev, bsp_adc_channel_t ch);     // 0~4095
bsp_ret_t   bsp_adc_get_data(dev, uint16_t *data, size_t count);
bsp_ret_t   bsp_adc_register_callback(dev, cb, arg);
```

便捷宏：`BSP_ADC_TO_VOLTAGE_MV(v)` / `BSP_ADC_TO_VOLTAGE_V(v)`（3.3V 参考）。

**板级实例**：`adc_battery_dev`(ADC1, PB0/PB1)；getter `bsp_board_get_adc_battery()`。

---

## 5. I2C（`bsp_i2c.h`）

**枚举**：`bsp_i2c_speed_t`（STANDARD 100k/FAST 400k/FAST_PLUS 1M）、`bsp_i2c_mode_t`、`bsp_i2c_addr_mode_t`（7/10bit）、`bsp_i2c_event_t`。

```c
typedef struct {
    I2C_TypeDef *instance; bsp_i2c_speed_t speed; bsp_i2c_addr_mode_t addr_mode; uint16_t own_address;
    DMA_Stream_TypeDef *tx_dma_stream, *rx_dma_stream; uint32_t tx_dma_channel, rx_dma_channel;
} bsp_i2c_config_t;

bsp_i2c_dev bsp_i2c_init(const bsp_i2c_config_t *config);
bsp_ret_t   bsp_i2c_master_transmit/receive(dev, addr, data, len, timeout);
bsp_ret_t   bsp_i2c_master_transmit_it/receive_it / _dma(...);
bsp_ret_t   bsp_i2c_mem_write/mem_read(dev, addr, reg, reg_size, data, len, timeout);
bsp_ret_t   bsp_i2c_mem_write_it/read_it / _dma(...);
bsp_ret_t   bsp_i2c_is_device_ready(dev, addr, trials, timeout);
bsp_ret_t   bsp_i2c_register_callback(dev, cb, arg);
void        bsp_i2c_poll(dev);
```

**板级实例**：`i2c_sensor_dev`(I2C1, PB8/PB9, 400kHz, DMA)、`i2c_aux_dev`(I2C2, PB10/PB11, 100kHz)。

> ⚠ PB10 与 `BSP_BTN_USER_PIN`（按键）复用，同时启用 I2C2 与按键会冲突。

---

## 6. SPI（`bsp_spi.h`）

**枚举**：`bsp_spi_mode_t`（MODE_0~3，CPOL/CPHA）、`bsp_spi_datasize_t`（8/16）、`bsp_spi_firstbit_t`、`bsp_spi_nss_t`（SOFT/HARD_INPUT/HARD_OUTPUT）、`bsp_spi_xfer_mode_t`、`bsp_spi_event_t`。

```c
typedef struct {
    SPI_TypeDef *instance; bsp_spi_mode_t mode; bsp_spi_datasize_t datasize;
    bsp_spi_firstbit_t firstbit; bsp_spi_nss_t nss; uint32_t baudrate_prescaler;
    GPIO_TypeDef *cs_port; uint16_t cs_pin;
    DMA_Stream_TypeDef *tx_dma_stream, *rx_dma_stream; uint32_t tx_dma_channel, rx_dma_channel;
} bsp_spi_config_t;

bsp_spi_dev bsp_spi_init(const bsp_spi_config_t *config);
bsp_ret_t   bsp_spi_transmit/receive(dev, data, len, timeout);
bsp_ret_t   bsp_spi_transmit_receive(dev, tx, rx, len, timeout);   // 全双工
bsp_ret_t   bsp_spi_*_it / *_dma(...);
bsp_ret_t   bsp_spi_cs_low/cs_high(dev);                           // 软件 NSS
bsp_ret_t   bsp_spi_register_callback(dev, cb, arg);
void        bsp_spi_poll(dev);
```

**板级实例**：`spi_sensor_dev`(SPI1, PA5/PA6/PA7, CS=PA4, ~21MHz, DMA, 接 ICM-42688)、`spi_aux_dev`(SPI2, PB13/14/15)。

---

## 7. Flash（`bsp_flash.h`）

```c
typedef enum { BSP_FLASH_WORD_BYTE, BSP_FLASH_WORD_HALFWORD, BSP_FLASH_WORD_WORD } bsp_flash_word_t;

#define BSP_FLASH_BASE_ADDR   0x08000000UL
#define BSP_FLASH_TOTAL_SIZE  (1024UL*1024UL)

bsp_ret_t bsp_flash_unlock/lock(void);
bsp_ret_t bsp_flash_erase_sector(uint32_t sector);   // 整扇区，1~4s
bsp_ret_t bsp_flash_write(uint32_t addr, const void *data, size_t len);   // 内部 32-bit 拼装
bsp_ret_t bsp_flash_read (uint32_t addr, void *data, size_t len);
bool      bsp_flash_is_erased(uint32_t addr, size_t len);
uint32_t  bsp_flash_sector_addr/sector_size(uint32_t sector);
```

约束：写只能 1→0，0→1 须先擦整扇区；无并发保护（上层 storage 层负责）。

---

## 8. Board（`bsp_board.h` / `bsp_board_conf.h`）

```c
bsp_ret_t bsp_board_init(void);   // 板级总初始化（main.c 调用）
```

`bsp_board_conf.h` 是**跨板移植枢纽**，集中定义：GPIO/UART/PWM/ADC/I2C/SPI 引脚与实例、DMA 流/通道、中断优先级、系统时钟（HSE 8MHz → 168MHz）、Flash 参数扇区（sector 10/11）、IMU 安装方向 `BSP_IMU_ROTATION`、磁力计安装方向 `BSP_MAG_ROTATION`。

**默认引脚映射（STM32F405 板）**：

| 用途 | 端口/引脚 | 备注 |
|------|----------|------|
| LED_STATUS / LED_ERROR | PA13 / PA14 | 占用 SWD，启动时释放 |
| BTN_USER | PB10 | 与 I2C2 SCL 复用 |
| UART1(DEBUG) / UART2 | PA9·PA10 / PA2·PA3 | Serial0 Console 115200 / Serial1 预留 115200 |
| UART6(MAVLink) | PC6·PC7 | Serial2，默认 `SERIAL_PROTOCOL_MAVLINK`，460800 |
| UART5(GPS) | PC12·PD2 | Serial3，默认 `SERIAL_PROTOCOL_GPS`，115200，NMEA/UBX AUTO |
| PWM MOTOR / SERVO | PB6 / PB7（TIM4） | 400Hz |
| ADC 电池 | PB0 / PB1（ADC1） | — |
| I2C1 / I2C2 | PB8·PB9 / PB10·PB11 | I2C1 带 DMA；当前挂 QMC5883 与 SPL06/SPA06 |
| SPI1(IMU) / SPI2 | PA5·6·7 CS=PA4 / PB13·14·15 | SPI1 带 DMA |

串口协议通过 `BSP_SERIAL_PORT_TABLE` 统一注册到 SerialManager。APP 应按
`SERIAL_PROTOCOL_*` 查找串口，而不是硬编码 USART/UART 外设；切换 MAVLink、
GPS、CRSF/ELRS 等协议时优先修改 `BSP_SERIALn_PROTOCOL` / `BSP_SERIALn_BAUD`
这类板级宏。

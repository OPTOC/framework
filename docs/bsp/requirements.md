# BSP 层规范（现状）

## 一、职责

BSP（Board Support Package）是框架中**唯一直接操作硬件 HAL** 的层，只做寄存器/HAL 操作和参数传递，**零业务逻辑**。

## 二、目录结构（已实现）

```
BSP/
├── bsp_ret.h               # 统一返回码
├── bsp_gpio.c/h            # GPIO：句柄式 init/读写/翻转/中断
├── bsp_uart.c/h            # UART：阻塞 / 中断(IT) / DMA
├── bsp_pwm.c/h             # PWM 输出 + 输入捕获（多通道复用 add_channel）
├── bsp_adc.c/h             # ADC：轮询 / 中断 / DMA
├── bsp_i2c.c/h             # I2C 主机：阻塞/IT/DMA + 内存(寄存器)读写
├── bsp_spi.c/h             # SPI：阻塞/IT/DMA + 软件 NSS 片选
├── bsp_flash.c/h           # 片内 Flash 读写擦除（扇区映射）
└── board/
    ├── bsp_board.c/h       # 板级初始化入口（含 SWD/JTAG 释放）
    ├── bsp_board_conf.h    # ★ 引脚/外设/DMA/时钟/中断优先级/Flash 扇区
    └── bsp_{gpio,uart,pwm,adc,i2c,spi}_board.c/h   # 各外设板级实例化 + getter
```

> 完整 API（配置结构体、枚举、便捷宏、板级实例与引脚表）见 [`bsp_api.md`](bsp_api.md)。

## 三、统一返回码

```c
typedef enum {
    BSP_OK = 0, BSP_ERR = -1, BSP_TIMEOUT = -2, BSP_BUSY = -3, BSP_NODEV = -4,
} bsp_ret_t;
```

## 四、设计规则

1. **不透明句柄**：`typedef struct bsp_xxx_dev_s *bsp_xxx_dev`；`bsp_xxx_init(&cfg)` 返回句柄（失败 `NULL`）。
2. **配置结构体**：每类设备有 `bsp_xxx_config_t`，包含外设实例、引脚、DMA 流/通道、模式等。
3. **三种传输模式**：UART/SPI/I2C/ADC 均提供阻塞 / IT / DMA 三套接口；事件通过 `bsp_xxx_register_callback()` + `bsp_xxx_poll()` 通知上层。
4. **板级实例化分离**：通用驱动在 `BSP/*.c`；引脚/外设/DMA 差异集中在 `bsp_board_conf.h`，板级 `bsp_*_board.c` 据此构造句柄并提供 getter。
5. **零动态分配**：句柄取自模块内部静态池。
6. **不依赖上层**：BSP 不 include Middleware/APP 头。

## 五、初始化顺序（`bsp_board_init()`）

```
0. 检测 LED 是否占用 SWD 引脚 → 必要时关闭 SWD/JTAG
1. 使能 DMA1/DMA2 时钟
2. bsp_gpio_board_init()    # LED / 按键
3. bsp_uart_board_init()    # 调试串口 / UART2
4. bsp_pwm_board_init()     # 电机 / 舵机
5. bsp_adc_board_init()     # 电池检测
6. bsp_i2c_board_init()     # 传感器 / 备用总线
7. bsp_spi_board_init()     # 主传感器(IMU) / 备用总线
```

## 六、禁止事项

- 不得包含业务逻辑（PID/滤波/姿态解算/校准）。
- 不得 include Middleware/APP 头。
- 不得使用动态内存分配。

## 七、路线图（尚未实现）

| 模块 | 说明 |
|------|------|
| `bsp_can` | CAN 总线（DroneCAN 前置） |
| 独立 `bsp_timer` / `bsp_dma` / `bsp_int` | 当前 PWM 即 timer 封装；DMA/中断在各驱动内部按 `bsp_board_conf.h` 配置处理 |

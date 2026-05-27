# BSP 层需求规范

## 一、职责

BSP（Board Support Package）是框架中**唯一直接操作硬件**的层。只做寄存器操作和参数传递，零业务逻辑。

## 二、目录结构

```
BSP/
├── board/
│   ├── bsp_board.c        # 板级初始化入口（系统时钟/外设使能/设备注册）
│   └── bsp_board_conf.h   # 引脚映射表 + 板级配置宏
├── bsp_gpio.c/h           # GPIO 初始化/读写/中断
├── bsp_spi.c/h            # SPI 总线读写（阻塞/DMA）
├── bsp_i2c.c/h            # I2C 总线读写（阻塞/DMA）
├── bsp_uart.c/h           # UART 发送/接收（中断/DMA）
├── bsp_timer.c/h          # 定时器（PWM/输入捕获/溢出中断）
├── bsp_adc.c/h            # ADC 采样（轮询/DMA）
├── bsp_dma.c/h            # DMA 通道管理
├── bsp_int.c/h            # 中断优先级管理
├── bsp_pwm.c/h            # PWM 输出（封装自 timer）
├── bsp_flash.c/h          # 片内 Flash 读写
├── bsp_rcc.c/h            # 系统时钟配置
├── bsp_can.c/h            # CAN 总线
└── bsp_ret.h              # 统一返回码
```

## 三、统一返回码

```c
typedef enum {
    BSP_OK      =  0,
    BSP_ERR     = -1,
    BSP_TIMEOUT = -2,
    BSP_BUSY    = -3,
} bsp_ret_t;
```

## 四、接口规则

1. **不透明句柄**：`typedef struct xxx* bsp_xxx_dev`，上层不访问内部结构
2. **配置结构体**：每个设备有 `bsp_xxx_config_t` 初始化参数结构
3. **回调机制**：DMA 传输完成、串口接收等通过回调通知上层
4. **零动态分配**：所有设备句柄静态分配，板级文件中创建
5. **引脚集中定义**：所有引脚宏定义在 `bsp_board_conf.h`，跨芯片仅修改此处

## 五、BSP 初始化顺序

```
bsp_board_init()
  → bsp_rcc_init()       // 系统时钟
  → bsp_gpio_init()      // GPIO 时钟
  → bsp_dma_init()       // DMA 时钟
  → bsp_spi_init()       // 可选
  → bsp_i2c_init()       // 可选
  → bsp_uart_init()      // 可选
  → bsp_timer_init()     // 可选
  → bsp_adc_init()       // 可选
```

## 六、禁止事项

- 不得包含任何业务逻辑（PID/滤波/姿态解算等）
- 不得包含任何 APP 层代码
- 不得使用动态内存分配（malloc/free）
- 不得直接引用 Middleware 或 APP 的头文件

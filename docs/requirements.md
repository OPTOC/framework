# 框架需求总览

## 一、架构分层

```
APP Layer        ← 应用层（平台无关，完全不调用 BSP）
Middleware Layer ← 中间层（封装设备、协议、工具）
BSP Layer        ← 板级抽象层（直接操作硬件寄存器）
OS Layer         ← 操作系统层（FreeRTOS 任务封装）
```

## 二、依赖规则

- **APP** → Middleware → BSP → 芯片库 → RTOS
- **禁止反向依赖**：APP 不得调用 BSP，Middleware 不得调用 APP
- **禁止跨层调用**：APP 不得直接调用 BSP，BSP 不得调用 APP

## 三、模块划分

| 层 | 目录 | 核心职责 |
|----|------|---------|
| APP | `APP/` | PID/姿态/混控/导航/遥控解析/遥测 |
| Middleware | `Middleware/` | 传感器设备/通信协议/公共工具/OS封装 |
| BSP | `BSP/` | GPIO/SPI/I2C/UART/TIMER/ADC/DMA/INT/FLASH |
| OS | `OS/` | FreeRTOS 任务定义/调度配置 |

## 四、后续文档

| 文档 | 描述 |
|------|------|
| `bsp/requirements.md` | BSP 层结构与实现规则 |
| `middleware/requirements.md` | 中间层结构与实现规则 |
| `app/requirements.md` | APP 层结构与实现规则 |
| `os/requirements.md` | OS 层结构与任务定义规则 |
| `porting_guide.md` | 跨芯片移植指南 |

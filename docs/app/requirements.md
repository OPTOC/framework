# APP 层需求规范

## 一、职责

APP 层是**完全平台无关**的业务逻辑层。只依赖 Middleware 接口，不直接调用任何 BSP/OS API。

## 二、目录结构

```
APP/
├── app.h                    # 全局头文件（版本/宏/公共类型）
│
├── flight_control/          # 飞行控制核心
│   ├── app_pid.c/h          # 通用 PID 控制器
│   ├── app_imu.c/h          # 姿态解算（四元数/互补滤波）
│   ├── app_mixer.c/h        # 电机混控（四旋翼/多旋翼）
│   ├── app_attitude.c/h     # 角速率环 + 角度环控制
│   └── app_failsafe.c/h     # 失控保护（丢控检测/返航降落）
│
├── commander/               # 命令解析层
│   ├── app_rc.c/h           # 遥控通道解析（通道映射/中值处理）
│   ├── app_mode.c/h         # 飞行模式状态机
│   └── app_arm.c/h          # 解锁/加锁逻辑
│
├── navigation/             # 导航系统
│   ├── app_pos_ctrl.c/h    # 位置环 PID 控制
│   └── app_gps_rescue.c/h  # GPS 返航
│
├── estimator/               # 状态估计
│   └── app_state_est.c/h   # EKF 状态融合（IMU+GPS+气压计）
│
└── telemetry/              # 遥测与日志
    ├── app_telemetry.c/h   # 遥测数据打包（MSP）
    └── app_blackbox.c/h    # 黑盒 Flash 记录
```

## 三、禁止事项

- **不得**直接包含 `<stm32f4xx.h>` 或任何芯片头文件
- **不得**直接调用 `HAL_GPIO_WritePin()` / `HAL_SPI_Transmit()` 等 BSP 函数
- **不得**直接调用 `xTaskCreate()` / `osMutexCreate()` 等 OS 函数
- **不得**使用动态内存分配
- 所有硬件操作必须通过 Middleware 接口

## 四、APP 数据流

```
传感器 Middleware → APP 估计器 → APP 姿态控制 → APP 混控 → ESC Middleware
      ↑                      ↑              ↑           ↑
   app_state_est         app_attitude    app_pid    app_mixer
```

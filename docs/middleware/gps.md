# GPS/GNSS 串口接收与协议解析

> 路径：`Middleware/device/gps/` + `APP/app_gps_monitor.c/h`
> 当前硬件：GPS 模块接在 Serial3 = UART5（PC12=TX，PD2=RX），默认 115200 8N1。
> 协议后端参考 ArduPilot `AP_GPS` 的前后端思路：APP 只面对统一前端 `gps_dev_t`，
> 具体 NMEA / u-blox UBX 解析放在各自后端，便于后续继续添加协议。

## 1. 定位

GPS 按前后端分离实现，与磁力计（见 [`mag.md`](mag.md)）保持一致的风格：

- `gps_dev.h/.c` 是统一前端，定义协议无关的定位状态 `gps_state_t`，并把字节流分发给活动后端；
- `gps_nmea.c/h` 是 NMEA 文本协议后端（GGA/RMC）；
- `gps_ublox.c/h` 是 u-blox UBX 二进制协议后端（NAV-PVT/POSLLH/VELNED/SOL）；
- `app_gps_monitor.c/h` 是 APP 层接收验证应用，从 SerialManager 取 GPS 串口，逐字节喂给前端并 1Hz 打印解析状态。

所有解析器均为**逐字节状态机**、**静态分配**、**不使用动态内存**，可独立单元测试。

## 2. 数据流

```
GPS 模块(PC12/PD2 UART5)
    ↓ BSP/bsp_uart 中断 FIFO
mw_uart_stm32 / SerialManager（Serial3 = SERIAL_PROTOCOL_GPS）
    ↓ mw_uart_receive() 逐字节
app_gps_monitor（defaultTask，每拍最多排空 256 字节）
    ↓ gps_dev_process_byte()
┌────────────┴────────────┐
gps_nmea 后端         gps_ublox 后端      （AUTO 模式两者并行，先出有效帧者被锁定）
└────────────┬────────────┘
    ↓ 写入协议无关的 gps_state_t
app_gps_monitor 1Hz 打印 rx/ok/bad/fix/sats/lat/lon/alt/spd/... + 原始字节快照
```

## 3. 统一定位状态 `gps_state_t`

坐标/速度采用飞控常见的**整数定点格式**，避免在日志和跨模块传递时引入不必要的 `double`：

| 字段 | 单位 | 来源 |
|------|------|------|
| `lat_deg_e7` / `lon_deg_e7` | 度 × 1e7 | NMEA GGA/RMC、UBX NAV-PVT/POSLLH |
| `alt_mm` | 毫米（UBX 优先 hMSL） | NMEA GGA、UBX |
| `vel_n/e/d_cms` | cm/s | UBX NAV-PVT(mm/s÷10)/VELNED(cm/s) |
| `ground_speed_cms` | cm/s | NMEA RMC(knots×51.4444)、UBX |
| `ground_course_cd` | centi-degree（0.01°） | NMEA RMC、UBX(1e-5 deg÷1000) |
| `hdop_x100` / `pdop_x100` | ×100 | NMEA GGA / UBX NAV-PVT |
| `hacc_mm` / `vacc_mm` | 毫米 | UBX |
| `satellites` | 颗 | GGA / NAV-PVT / NAV-SOL |
| `fix_type` | `GPS_DEV_FIX_NO_FIX/2D/3D` | — |
| `location_valid` / `velocity_valid` | 0/1 | 是否来自有效定位 |

诊断计数：`bytes_rx`（累计字节）、`frames_ok`（校验通过帧）、`bad_checksum`（校验失败/长度非法）、`unsupported`（校验正确但当前未解析的消息）；`last_msg_ms` / `last_fix_ms` 用于在线/定位超时判断。

> `fix_type` 枚举使用 `GPS_DEV_` 前缀（`GPS_DEV_FIX_2D/3D`）以避免与 MAVLink 的同名枚举冲突。

## 4. 协议后端

### 4.1 NMEA（`gps_nmea.c`）

- 以 `$` 起始、CR/LF 结束收集一条语句，缓冲上限 `GPS_NMEA_MAX_SENTENCE_LEN`（超长置 overflow，整行结束再统一判 BAD）；
- 校验 `*` 后两位十六进制异或校验；
- 按 talker 无关方式识别语句（`GPGGA`/`GNGGA`/`BDGGA` 均按 `GGA` 处理）：
  - **GGA**：fix quality、卫星数、HDOP、经纬度、海拔；quality≤0 视为无 fix；卫星≥4 粗略记 3D，否则 2D；
  - **RMC**：状态位 `A`、经纬度、地速（knots→cm/s）、航向；
- GSA/GSV/VTG 等未参与定位更新的语句，只要校验通过仍返回 `OK`（用于 AUTO 协议识别），并计入 `unsupported`。

### 4.2 u-blox UBX（`gps_ublox.c`）

9 状态逐字节状态机（`SYNC1 0xB5 → SYNC2 0x62 → CLASS → ID → LEN×2 → PAYLOAD → CK_A → CK_B`），8-bit Fletcher 校验（从 class 累加到 payload 末尾）。payload 上限 `GPS_UBLOX_MAX_PAYLOAD_LEN=128`，超长直接丢弃并重新同步。当前解析 NAV 类下：

| 消息 | ID | 用途 | 最小长度 |
|------|----|------|----------|
| NAV-PVT | 0x07 | 整合定位（新款首选，含 fix/卫星/经纬高/速度/航向/pDOP） | 92 |
| NAV-POSLLH | 0x02 | 仅坐标（旧配置，fix 由 SOL/PVT 决定） | 28 |
| NAV-VELNED | 0x12 | NED 速度 + 地速航向（cm/s，无需缩放） | 36 |
| NAV-SOL | 0x06 | fix 状态 + 卫星数 | 52 |

`fixType`：0/1 无效，2=2D，3/4/5 视为 3D，且需 `flags` bit0（gnssFixOK）置位。

### 4.3 AUTO 自动识别

`GPS_PROTOCOL_AUTO`（默认）下，前端把每个字节**同时**喂给 NMEA 与 UBX 两个后端；先解析出一条有效帧（`GPS_FRAME_OK`）的协议被锁定为 `active_protocol`，之后只走该后端。固定 `GPS_PROTOCOL_NMEA`/`GPS_PROTOCOL_UBLOX` 时只喂对应后端，避免二进制流被文本状态机误判。

> AUTO 锁定前，两个后端共享同一 `gps_state_t`，被“错”后端喂到的字节可能少量抬高 `bad_checksum`，属预期现象，仅影响验证日志观感。

## 5. 前端 API（`gps_dev.h`）

```c
void               gps_dev_init(gps_dev_t *gps, gps_protocol_t protocol);
gps_frame_result_t gps_dev_process_byte(gps_dev_t *gps, uint8_t byte, uint32_t now_ms);
const gps_state_t *gps_dev_get_state(const gps_dev_t *gps);
bool               gps_dev_has_link(const gps_dev_t *gps, uint32_t now_ms, uint32_t timeout_ms);
bool               gps_dev_has_fix (const gps_dev_t *gps, uint32_t now_ms, uint32_t timeout_ms);
const char        *gps_protocol_name(gps_protocol_t protocol);
const char        *gps_fix_type_name(gps_fix_type_t fix_type);
```

在线/定位判断以 `GPS_DEFAULT_TIMEOUT_MS`（2000ms）为默认超时：`has_link` 看最近协议帧时间，`has_fix` 额外要求 `fix_type != NO_FIX` 且 `location_valid`。

## 6. APP 监控 `app_gps_monitor`

```c
void app_gps_monitor_init(app_gps_monitor_t *mon);    /* 取 GPS 串口 + gps_dev_init */
void app_gps_monitor_update(app_gps_monitor_t *mon);  /* defaultTask 每拍轮询 + 1Hz 打印 */
```

- `init`：`mw_uart_find_serial(SERIAL_PROTOCOL_GPS, 0)` 取串口，按 `BSP_GPS_PROTOCOL` 初始化前端；找不到串口打印 `GPS serial not found` 并置为不活动；
- `update`：每 10ms tick 最多排空 `APP_GPS_POLL_BUDGET=256` 字节（GPS 是连续流，底层中断 FIFO 兜底，避免长期占用 defaultTask），到 1s 打印一次统计 + 最近 `APP_GPS_RAW_SNAPSHOT_MAX=32` 字节原始十六进制快照（NMEA 可见 `24`(`$`) 开头 ASCII，UBX 可见 `B5 62` 帧头，用于快速判断串口层是否收到期望协议）。

与 `app_mavlink_monitor` / `app_crsf_monitor` 属同一「串口协议接收验证」家族，统一 `init()`+`update()`、1Hz 打印、原始字节快照，用于新设备接入时先确认物理链路与协议。

## 7. 串口与协议配置

在 `BSP/board/bsp_board_conf.h`：

```c
/* UART5 - GPS 接收口 (PC12=TX, PD2=RX) */
#define BSP_UART5              UART5
#define BSP_SERIAL3_PROTOCOL   SERIAL_PROTOCOL_GPS   /* Serial3 挂 GPS */
#define BSP_SERIAL3_BAUD       115200U
#define BSP_GPS_PROTOCOL       GPS_PROTOCOL_AUTO     /* AUTO / NMEA / UBLOX */
```

`BSP_GPS_PROTOCOL` 只影响 GPS 解析策略，物理串口（外设/波特率）仍由 `BSP_SERIAL3_*` 决定；串口经 `BSP_SERIAL_PORT_TABLE` 的 `ENTRY(3, BSP_UART5, ...)` 注册进 SerialManager，APP 通过协议号 `SERIAL_PROTOCOL_GPS` 查找。

## 8. 扩展新协议

1. 新增 `gps_<proto>.c/h`，实现 `..._init()` 与 `..._process_byte()`，写入公共 `gps_state_t`；
2. 在 `gps_dev.h` 的 `gps_protocol_t` 增加枚举、`gps_dev_t` 内嵌后端上下文（保持静态分配）；
3. 在 `gps_dev.c` 的固定/AUTO 分发处接入新后端，并在 `gps_protocol_name()` 补名称；
4. 把 `.c` 加入 `Makefile` 的 `C_SOURCES`。

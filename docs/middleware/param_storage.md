# Flash 参数缓存存储模块（Param Storage）

> 路径: `Middleware/storage/param.{c,h}` + `BSP/bsp_flash.{c,h}`
> 设计参考: ArduPilot `AP_FlashStorage` / `AP_HAL/Storage`
> 当前实现: 单芯片单板（STM32F405RG），可移植到 F411 / F7 / H7

---

## 1. 目标

让上层（APP / Middleware）把"需要持久化的运行时参数"放到片内 Flash，掉电后下次启动还能加载。在保证以下特性的同时把 API 做到**最简**：

| 特性 | 实现要点 |
|------|---------|
| 掉电安全 | 双扇区乒乓写入；写一半掉电，旧数据完整可用 |
| 数据校验 | CRC32-IEEE 802.3 覆盖 payload + magic + version + size |
| 可扩展 | 注册式 group；新增模块不动旧代码 |
| 版本兼容 | 结构体改了就版本+1，自动回退默认值（不会读到脏数据） |
| 跨芯片 | BSP 层封装 Flash；扇区编号 + 物理地址定义在 `bsp_board_conf.h` |
| 低复杂度 | 接口共 ~10 个；总实现 ~600 行 |

**不**做的事：单参数动态修改、参数名字符串查找、运行时 schema —— 这些是 AP_Param 的事，对内存和复杂度都不友好，本框架按 group 整体读写。

---

## 2. 整体架构

```
┌────────────────────────────────────────────────────────────────┐
│ APP 层                                                         │
│   ┌──────────────────────────┐  ┌─────────────────────────┐    │
│   │ app_imu_param.c          │  │ app_pid_param.c (示例)   │    │
│   │   ─ s_calib (18 floats)  │  │   ─ s_gains (9 floats)   │    │
│   │   ─ 默认值回调            │  │   ─ 默认值回调            │    │
│   └────────────┬─────────────┘  └────────────┬────────────┘    │
│                │                              │                 │
│   ┌────────────▼──────────────────────────────▼────────────┐   │
│   │ app_param.c  集中注册 + load_all + save_all 包装         │   │
│   └────────────────────────────┬────────────────────────────┘   │
└─────────────────────────────────┼──────────────────────────────┘
                                  │ mw_param_register / load / save
┌─────────────────────────────────▼──────────────────────────────┐
│ Middleware 层                                                  │
│   ┌────────────────────────────────────────────────────────┐   │
│   │ Middleware/storage/param.c                              │   │
│   │   group 注册表 (静态数组, ≤ MW_PARAM_MAX_GROUPS)         │   │
│   │   序列化 / 反序列化 / CRC32 校验 / 双扇区切换             │   │
│   │   s_payload_buf[2048] 临时缓冲                          │   │
│   └────────────────────────┬───────────────────────────────┘   │
│                            │ bsp_flash_erase / write / read     │
└────────────────────────────┼───────────────────────────────────┘
                             │
┌────────────────────────────▼───────────────────────────────────┐
│ BSP 层                                                         │
│   ┌────────────────────────────────────────────────────────┐   │
│   │ BSP/bsp_flash.c                                         │   │
│   │   HAL_FLASH_Unlock / Program / FLASHEx_Erase           │   │
│   │   扇区编号 ↔ 物理地址映射表                              │   │
│   └────────────────────────────────────────────────────────┘   │
└────────────────────────────────────────────────────────────────┘
```

**严格遵守分层依赖**：APP 不直接调 BSP；Middleware/storage 不感知具体扇区号，只用 `bsp_board_conf.h` 里的 `BSP_FLASH_PARAM_*` 宏。

---

## 3. Flash 布局

### 3.1 链接脚本预留

`stm32f405rgtx_flash.ld` 把 `FLASH` 区长度从 1024K 缩减到 **768K**：

```ld
FLASH (rx)  : ORIGIN = 0x8000000, LENGTH = 768K
```

这等价于"`.text` / `.rodata` 只允许放在 sector 0~9（前 768KB）"。**最后两个 128KB 扇区（sector 10/11）专门留给参数存储**，编译器永远不会把代码段放进去。

### 3.2 双扇区乒乓 (SLOT_A / SLOT_B)

```
+--------------------------------------------+ 0x080C0000  ← Sector 10 起始
| SLOT A (128 KB)                            |
|   slot_header_t (20 bytes)                  |
|     magic       = 0xA00DBABE               |
|     seq         = 单调递增计数               |
|     group_count = N                        |
|     reserved    = padding                  |
|     payload_len = M 字节                    |
|     payload_crc = CRC32(payload)           |
|   payload (≤ MW_PARAM_MAX_PAYLOAD = 2048)  |
|     [group_header_t #1] [data #1]          |
|     [group_header_t #2] [data #2]          |
|     ...                                    |
|   (剩余空间 0xFF, 不使用)                    |
+--------------------------------------------+ 0x080DFFFF
| SLOT B (128 KB)  与 A 结构完全相同            |
+--------------------------------------------+ 0x080FFFFF  ← 1MB Flash 末尾
```

定义在 `BSP/board/bsp_board_conf.h`：

```c
#define BSP_FLASH_PARAM_SLOT_A_SECTOR   FLASH_SECTOR_10
#define BSP_FLASH_PARAM_SLOT_B_SECTOR   FLASH_SECTOR_11
#define BSP_FLASH_PARAM_SLOT_A_ADDR     0x080C0000UL
#define BSP_FLASH_PARAM_SLOT_B_ADDR     0x080E0000UL
#define BSP_FLASH_PARAM_SLOT_SIZE       (128UL * 1024UL)
```

### 3.3 序列化字节布局

```
slot_header_t  (20 bytes, packed):
  uint32_t magic;        // 0xA00DBABE
  uint32_t seq;          // 单调 +1
  uint16_t group_count;
  uint16_t reserved;
  uint32_t payload_len;
  uint32_t payload_crc;

group_header_t (8 bytes, packed):
  uint16_t group_id;     // 唯一标识，见 mw_param_group_id_t
  uint16_t version;      // 结构体版本（业务自行管理）
  uint16_t data_size;    // 真正数据字节数（不含 padding）
  uint16_t reserved;     // 4 字节对齐

data[data_size]:
  业务结构体的逐字节副本。后面再补 0/3 字节 0xFF padding
  到 4 字节对齐。
```

`payload_crc` = `CRC32(group_header_t #1 || data #1 || group_header_t #2 || data #2 || ...)`，**不包含 slot_header_t 自身**。

---

## 4. 工作流程

### 4.1 加载 (`mw_param_load_all`)

```
┌─────────────────────────────────────────┐
│ 1. 读两个 slot 的 header                  │
│    bsp_flash_read(SLOT_A, &ha)           │
│    bsp_flash_read(SLOT_B, &hb)           │
└──────────────────┬──────────────────────┘
                   │
┌──────────────────▼──────────────────────┐
│ 2. magic / payload_len 合法性检查         │
│    + CRC32 校验 payload                  │
│  → 标记每个 slot 是 valid 还是 invalid    │
└──────────────────┬──────────────────────┘
                   │
       ┌───────────┴───────────┐
       │                       │
       ▼                       ▼
  ┌──────────┐         ┌──────────────┐
  │ 都无效    │         │ 至少 1 个有效  │
  │ → 全部     │         │ → 选 seq 大的  │
  │   默认值   │         │   解析 group   │
  │ return    │         │                │
  │ NO_VALID  │         └──────┬───────┘
  └──────────┘                │
                              ▼
                ┌─────────────────────────────┐
                │ 3. 遍历 group_header_t:      │
                │    a) 注册表里找 group_id    │
                │    b) version 匹配?         │
                │    c) data_size 匹配?       │
                │    d) memcpy 到 RAM         │
                │    任一条件不满足 → 默认值     │
                └──────────────┬──────────────┘
                               │
                ┌──────────────▼──────────────┐
                │ 4. 兜底：注册了但 slot 没出现 │
                │    的 group → 默认值           │
                └─────────────────────────────┘
```

**容错语义**：单个 group 出错只影响那一个 group；其他 group 照常加载。

### 4.2 保存 (`mw_param_save_all`)

```
┌─────────────────────────────────────────┐
│ 1. 选备用 slot：                          │
│      当前主用 == A → 备用 = B            │
│      当前主用 == B → 备用 = A            │
│      没有主用     → 备用 = A             │
└──────────────────┬──────────────────────┘
                   │
┌──────────────────▼──────────────────────┐
│ 2. RAM 中拼装 payload：                   │
│    for each group:                       │
│      写 group_header_t                   │
│      写 group->data (data_size 字节)     │
│      补 0xFF padding 到 4 字节对齐         │
└──────────────────┬──────────────────────┘
                   │
┌──────────────────▼──────────────────────┐
│ 3. 准备 slot_header_t (seq = 主用+1)      │
└──────────────────┬──────────────────────┘
                   │
┌──────────────────▼──────────────────────┐
│ 4. bsp_flash_erase_sector(备用)          │
│    （耗时 1~4s，CPU 不能从同扇区取指；      │
│     代码已在 sector 0~9，本扇区是 10/11） │
└──────────────────┬──────────────────────┘
                   │
┌──────────────────▼──────────────────────┐
│ 5. 写 payload 到 备用slot 偏移 20         │
│    写 slot_header 到 备用slot 偏移 0      │
│      （header 最后写：写完即提交）          │
└──────────────────┬──────────────────────┘
                   │
┌──────────────────▼──────────────────────┐
│ 6. 回读校验：再读 header 和 payload CRC   │
│    通过 → s_active_slot 切到备用，结束      │
│    失败 → 报错（旧 slot 仍然有效）           │
└─────────────────────────────────────────┘
```

**掉电安全分析**：
| 时刻 | 状态 | 下次启动 |
|------|------|---------|
| 步骤 1-3 失败 | 仅 RAM 操作，Flash 不变 | 用旧 slot |
| 步骤 4 中掉电 | 备用 slot 部分擦掉 | magic 错 → 备用无效；主用仍 valid，用主用 |
| 步骤 5a 写 payload 时掉电 | 备用 slot magic 仍是 0xFF | magic 错 → 备用无效；用主用 |
| 步骤 5b 写 header 时掉电 | header 部分写入 → magic / CRC 不一致 | 校验失败 → 用主用 |
| 步骤 6 之后 | 备用已是新主用，旧 slot 还在 | 下次 save 才覆盖旧 slot |

**结论**：任何时刻掉电都至少保留一份完整数据。

---

## 5. API 概览

### 5.1 顶层 (`Middleware/storage/param.h`)

```c
/* 初始化（mw_init 内部调，业务不必关心） */
void mw_param_init(void);

/* 注册一个 group：必须在 load_all 之前 */
mw_param_ret_t mw_param_register(const mw_param_group_t *g);

/* 加载所有已注册 group。失败时默认值已加载。 */
mw_param_ret_t mw_param_load_all(void);

/* 保存所有 group 到 Flash。erase 阻塞 1~4s，不要在 ISR 调。 */
mw_param_ret_t mw_param_save_all(void);

/* 单个 group 恢复默认（仅 RAM） */
mw_param_ret_t mw_param_reset_group(uint16_t group_id);

/* 擦除整个参数区（出厂复位） */
mw_param_ret_t mw_param_erase_all(void);

/* 调试接口 */
int      mw_param_get_active_slot(void);  /* 0=A, 1=B, -1=都无效 */
uint32_t mw_param_get_seq(void);
```

### 5.2 group 描述符

```c
typedef struct {
    uint16_t                 group_id;          /* 见 mw_param_group_id_t */
    uint16_t                 version;           /* 结构改了 +1 */
    void                    *data;              /* 静态 RAM 指针 */
    uint16_t                 data_size;         /* sizeof(struct) */
    mw_param_default_fn_t    on_load_default;   /* 默认值回调，可 NULL */
    const char              *name;              /* 调试用名字 */
} mw_param_group_t;
```

**约束**：
- `data` 指向**全局 static** 变量，不可指向栈；
- `data_size` 建议 4 字节对齐（不对齐时内部自动补 0xFF padding，但读时按真实 size 取，不影响逻辑）；
- 同一 `group_id` 不要重复注册（返回 `MW_PARAM_E_DUPLICATE`）。

### 5.3 group_id 集中分配

`Middleware/storage/param.h` 中：

```c
typedef enum {
    MW_PARAM_GROUP_IMU       = 0x0001,
    MW_PARAM_GROUP_PID       = 0x0002,
    MW_PARAM_GROUP_MAG       = 0x0003,
    /* 0x0004 ~ 0xFFFE 留给新增 */
    MW_PARAM_GROUP_RESERVED  = 0xFFFF,
} mw_param_group_id_t;
```

**规则**：
- 新增 group 时在此枚举里**追加** ID（永远不要复用已删除 group 的 ID）；
- 删除 group：只是不再 `mw_param_register()`，**ID 永远占住** —— 因为 Flash 中旧 slot 还可能存在该 group，遇到未知 ID 会被跳过（不报错）。

---

## 6. 添加一个新的参数 group — 完整步骤

以"添加电池监测阈值"为例。

### Step 1：分配 group_id

在 `Middleware/storage/param.h` 的 `mw_param_group_id_t` 枚举里加一行：

```c
typedef enum {
    MW_PARAM_GROUP_IMU       = 0x0001,
    MW_PARAM_GROUP_PID       = 0x0002,
    MW_PARAM_GROUP_BATTERY   = 0x0003,   /* ← 新增 */
    MW_PARAM_GROUP_RESERVED  = 0xFFFF,
} mw_param_group_id_t;
```

### Step 2：写参数结构 + 默认值 + 注册函数

`APP/app_battery_param.h`：

```c
#ifndef APP_BATTERY_PARAM_H
#define APP_BATTERY_PARAM_H

typedef struct {
    float low_voltage;      /* V, 低压报警 */
    float critical_voltage; /* V, 严重低压 */
    float divider_ratio;    /* 分压比 */
} app_battery_param_t;

#define APP_BATTERY_PARAM_VERSION  1

int app_battery_param_register(void);
const app_battery_param_t *app_battery_param_get(void);
app_battery_param_t       *app_battery_param_get_mut(void);

#endif
```

`APP/app_battery_param.c`：

```c
#include "app_battery_param.h"
#include "mw.h"
#include <string.h>

static app_battery_param_t s_bat;

static void bat_load_default(void *data) {
    app_battery_param_t *b = data;
    memset(b, 0, sizeof(*b));
    b->low_voltage      = 10.5f;
    b->critical_voltage =  9.6f;
    b->divider_ratio    = 11.0f;
}

static const mw_param_group_t s_bat_group = {
    .group_id        = MW_PARAM_GROUP_BATTERY,
    .version         = APP_BATTERY_PARAM_VERSION,
    .data            = &s_bat,
    .data_size       = sizeof(s_bat),
    .on_load_default = bat_load_default,
    .name            = "BATTERY",
};

int app_battery_param_register(void) {
    int r = mw_param_register(&s_bat_group);
    bat_load_default(&s_bat);  /* 防御默认值 */
    return r;
}

const app_battery_param_t *app_battery_param_get(void) { return &s_bat; }
app_battery_param_t *app_battery_param_get_mut(void)   { return &s_bat; }
```

### Step 3：在 `app_param.c` 里加一行 register

```c
void app_param_init_and_load(void) {
    app_imu_param_register();
    app_pid_param_register();
    app_battery_param_register();   /* ← 新增 */
    mw_param_load_all();
}
```

### Step 4：在 `Makefile` 里加新 .c 文件

```makefile
APP/app_battery_param.c \
```

完成。下次烧录后：
- 首次启动：Flash 中无 `0x0003` group → 调 `bat_load_default` 拿出厂值；
- 业务代码读 `app_battery_param_get()->low_voltage` 即可；
- 调参后：改 `app_battery_param_get_mut()->low_voltage = 11.0f`，然后调 `app_param_save()` 持久化。

---

## 7. 业务代码示例（IMU 校准）

### 7.1 启动流程（已经在框架里集成好）

`main.c`：

```c
bsp_board_init();        /* 板级初始化（含 SPI / GPIO / TIM / ADC / I2C） */
mw_init();               /* Middleware 初始化（含 mw_param_init） */
app_param_init_and_load();  /* ★ 注册并加载所有 group */
osKernelStart();         /* RTOS 启动 */
```

加载完成后，全局 `s_calib` 已经填好（要么来自 Flash，要么是默认值）。

### 7.2 业务读取

```c
#include "app_imu_param.h"

void some_imu_task(void) {
    const app_imu_calib_t *c = app_imu_param_get();
    float corrected_gx = (raw_gx - c->gyro_offset[0]) * c->gyro_scale[0];
    // ...
}
```

### 7.3 业务写入（标定流程结束后）

```c
#include "app_imu_param.h"
#include "app_param.h"

void on_calibration_done(float *new_offset, float *new_scale) {
    app_imu_calib_t *c = app_imu_param_get_mut();
    memcpy(c->gyro_offset, new_offset, sizeof(c->gyro_offset));
    memcpy(c->gyro_scale,  new_scale,  sizeof(c->gyro_scale));
    /* 同步到 Flash（阻塞 1~4s，请在低优先级任务执行） */
    app_param_save();
}
```

---

## 8. 资源占用

| 项目 | 占用 | 说明 |
|------|------|------|
| Flash 代码 | ~3 KB | bsp_flash + param + crc 之和 |
| Flash 数据区 | 256 KB | sector 10/11 双扇区 |
| RAM `.bss` | 2 KB | `s_payload_buf[MW_PARAM_MAX_PAYLOAD]` |
| RAM 注册表 | 16 × 16B = 256B | `s_groups[MW_PARAM_MAX_GROUPS]` |

可以通过 `-DMW_PARAM_MAX_PAYLOAD=1024 -DMW_PARAM_MAX_GROUPS=8` 进一步压缩。

---

## 9. 常见问题

### Q1: 多大算"少量配置"？为啥 PAYLOAD 上限 2KB？
A: 飞控的全部可调项加起来一般在 1KB 量级。2KB 给后续扩展。如果要存 LUT / 黑盒，请用单独的存储区。

### Q2: 写 Flash 期间会卡死任务吗？
A: 会。`HAL_FLASH_Program` 是阻塞的；擦一个 128KB 扇区在 168MHz 下约 1~4s。**强烈不要**在高优先级线程 / ISR / 主控循环里调 `mw_param_save_all`。建议：
1. UI / 命令处理线程（低优先级）触发；
2. 加 OS 互斥锁防并发；
3. 可选：写之前用 `MW_LOG_I` 提示，写完恢复正常。

### Q3: 改了结构会读到脏数据吗？
A: 不会。同一 `group_id` 下：
- `version` 不同 → 视为不兼容，回退默认值；
- `version` 相同但 `data_size` 不同 → 同上。

**改结构的纪律**：增删字段都要 `APP_XXX_PARAM_VERSION + 1`。

### Q4: Flash 寿命？
A: STM32F4 数据手册保证 ≥ 10000 次擦写。本模块每次 `save` 擦 1 个 128KB 扇区；按一天 10 次 save 算，可用 ~2.7 年。实际飞控配置每天写不到 10 次，寿命基本不是问题。如果担心，可：
- 加备份扇区轮换次数；
- 在 `mw_param_save_all` 里加"无变化则跳过"。

### Q5: 跨芯片移植要改什么？
A:
1. **链接脚本** — `LENGTH = 768K` 改成"芯片 Flash 总大小 - 预留参数区"；
2. **`bsp_board_conf.h`** — 重新算 `BSP_FLASH_PARAM_SLOT_*_SECTOR` 和地址；
3. **`bsp_flash.c`** — 扇区映射表 `s_sector_map`（H7 的扇区都是 128KB×16；F411 是 16K×4 + 64K + 128K×3 共 8 扇区）；
4. **HAL 头文件** — 替换 `stm32f4xx_hal_flash*.h` → 对应芯片版本。
其它代码（param.c / app_param.c / app_*_param.c）**完全无需改动**。

### Q6: 为什么不像 AP_Param 那样动态修改单参数？
A: 那要做：参数名查找表、TLV 解析、地面站 binding、变更日志。本框架定位是"竞速穿越机"+"低复杂度"，整组读写已经够用。需要细粒度调参时，可以在内存里修字段后 `save` 即可，不必引入字典层。

### Q7: 第一次烧录会怎样？
A: 两个 slot 都是 0xFF → 加载失败 → 所有 group 用默认值。地面站调完参数后调一次 `save`，从此正常。

---

## 10. 文件清单

```
Middleware/
├── storage/
│   ├── param.h          ← 顶层 API（mw_param_*）
│   └── param.c          ← 注册表 + 序列化 + 双扇区切换
└── utils/
    ├── crc.h            ← CRC32-IEEE 接口
    └── crc.c            ← 按位实现（无表）

BSP/
├── bsp_flash.h          ← Flash 读写擦除接口
├── bsp_flash.c          ← STM32F4 HAL 实现 + 扇区映射表
└── board/
    └── bsp_board_conf.h ← BSP_FLASH_PARAM_SLOT_* 宏

APP/
├── app_param.h          ← 集中注册入口
├── app_param.c          ← 所有 app_*_param_register() 集合
├── app_imu_param.h/c    ← IMU 校准 18 floats (核心需求)
└── app_pid_param.h/c    ← PID 增益 9 floats (添加示例)

Core/Src/main.c          ← 在 mw_init() 后调 app_param_init_and_load()
stm32f405rgtx_flash.ld   ← FLASH LENGTH 改为 768K (预留 2 个扇区)
```

---

## 11. 参考

- **ArduPilot**: `reference/ardupilot/libraries/AP_FlashStorage/AP_FlashStorage.{h,cpp}`
  双扇区 log-based、24-bit signature、blockstate 1→0 状态机。本框架未采用 log-based，而是用更简单的"整体读写 + CRC"，原因：飞控参数总量小，整体写一次的额外擦写代价可以接受，换来代码量减半。
- **STM32F4 Reference Manual** §3 Flash interface（写/擦/锁机制）
- 框架内：
  - `docs/frame_design.md` — 三层架构
  - `docs/bsp/requirements.md` — BSP 层规范
  - `docs/middleware/requirements.md` — Middleware 层规范

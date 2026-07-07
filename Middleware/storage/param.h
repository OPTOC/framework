/**
 * @file param.h
 * @brief Middleware - Flash 参数缓存存储（参考 APM 简单实现）
 *
 * @par 目标
 *  - 让上层（APP / Middleware）把"需要持久化的运行时参数"放到片内 Flash，
 *    掉电后下次启动还能加载。
 *  - 接口尽量简单：每个模块定义自己的"参数 group"，注册一次后 load/save 即可。
 *  - 支持扩展：新增 group 不影响已有 group；旧版本数据自动回退默认值。
 *  - 双扇区乒乓写入：写一半掉电不会破坏旧数据。
 *
 * @par 整体架构
 * @code
 *  ┌─────────────────────────────────────────────────────┐
 *  │ APP / Middleware:  imu_calib_t  pid_gains_t  ...    │
 *  │   ─ mw_param_register(&imu_calib_group)              │
 *  │   ─ mw_param_load_all() / mw_param_save_all()         │
 *  └──────────────────┬──────────────────────────────────┘
 *                     │
 *  ┌──────────────────▼──────────────────────────────────┐
 *  │ Middleware/storage/param.c                          │
 *  │   group 表 (静态数组, MAX_GROUPS=16)                 │
 *  │   序列化 / 反序列化 / CRC32 校验 / 双扇区切换         │
 *  └──────────────────┬──────────────────────────────────┘
 *                     │
 *  ┌──────────────────▼──────────────────────────────────┐
 *  │ BSP/bsp_flash.c                                     │
 *  │   片内 Flash unlock / erase / write / read           │
 *  └─────────────────────────────────────────────────────┘
 * @endcode
 *
 * @par Flash 布局（128KB 扇区 × 2，乒乓写入）
 * @code
 *  +---------------------------------------------------+ 0x080C0000
 *  | SLOT A                                            |
 *  |   slot_header_t  (16 字节)                          |
 *  |     magic       = 0xA00DBABE                       |
 *  |     seq         = 单调递增计数（决定主用 slot）       |
 *  |     group_count = N                                |
 *  |     payload_len = M 字节                            |
 *  |     payload_crc = CRC32(group#1 || ... || group#N) |
 *  |   group_header_t #1  (8 字节)                      |
 *  |     group_id, version, data_size                  |
 *  |   data[]  (data_size 字节, 4 字节填充对齐)            |
 *  |   group_header_t #2 ...                            |
 *  |   ...                                              |
 *  +---------------------------------------------------+ 0x080DFFFF
 *  | SLOT B   （同 SLOT A 结构）                          |
 *  +---------------------------------------------------+ 0x080FFFFF
 * @endcode
 *
 * @par 工作流程
 *  - **加载** mw_param_load_all():
 *      1. 读两个 slot 的 header
 *      2. 选 seq 较大且 magic / CRC 都正确者为"主用 slot"
 *      3. 顺序解析每个 group：
 *           ─ group_id 在注册表中找到 → 校验 version 匹配 → memcpy 到 RAM
 *           ─ 任何不匹配 → 调用该 group 的 on_load_default 回调
 *
 *  - **保存** mw_param_save_all():
 *      1. 选"备用 slot"（非当前主用）
 *      2. 擦除该扇区
 *      3. 顺序写入所有 group 数据（来自 RAM）
 *      4. 写 slot_header_t（seq = 主用 + 1）
 *      5. 若校验通过，"主用 slot"切换到刚写完的那个
 *      6. 旧 slot 保留作为回滚副本（下一次保存时才会被擦）
 *
 * @par 掉电安全
 *  - 写过程中掉电 → 新 slot CRC 校验失败 → 下次启动用旧 slot 数据。
 *  - 旧 slot 永不动直到下一次成功 save → 至少保留 1 份完整副本。
 *
 * @par 添加新参数 group
 *  1. 定义结构体：
 *  @code
 *      typedef struct {
 *          float kp;
 *          float ki;
 *          float kd;
 *      } pid_gains_t;
 *  @endcode
 *  2. 分配一个唯一 group_id（建议在 param_groups.h 集中分配）。
 *  3. 写默认值回调：
 *  @code
 *      static void pid_load_default(void *data) {
 *          pid_gains_t *g = (pid_gains_t *)data;
 *          g->kp = 1.0f; g->ki = 0.1f; g->kd = 0.05f;
 *      }
 *  @endcode
 *  4. 启动早期注册：
 *  @code
 *      static pid_gains_t s_pid;
 *      static const mw_param_group_t g_pid_group = {
 *          .group_id        = MW_PARAM_GROUP_PID,
 *          .version         = 1,
 *          .data            = &s_pid,
 *          .data_size       = sizeof(s_pid),
 *          .on_load_default = pid_load_default,
 *          .name            = "PID",
 *      };
 *      mw_param_register(&g_pid_group);
 *  @endcode
 *  5. 业务里直接读 s_pid.kp / s_pid.ki / ... 即可；改完调
 *     mw_param_save_all() 写回 Flash。
 *
 * @par 不在本模块的工作
 *  - 单参数动态修改 / 名字查找：APM AP_Param 那一套对编译期不友好，复杂度高，
 *    本框架按 group 整体读写，单参数修改请直接改 RAM 字段后再 save。
 *  - 日志循环写：用 AP_Logger 风格的日志器。本模块只负责"少量配置"。
 */
#ifndef MW_PARAM_H
#define MW_PARAM_H

#include "app.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 限制（编译期可覆盖）
 * ============================================================ */

#ifndef MW_PARAM_MAX_GROUPS
#define MW_PARAM_MAX_GROUPS     16            /**< 最多注册多少个 group */
#endif

#ifndef MW_PARAM_MAX_PAYLOAD
#define MW_PARAM_MAX_PAYLOAD    2048          /**< 全部 group 序列化后总字节上限 */
#endif

/* ============================================================
 * group_id 集中分配（防冲突）
 * ============================================================ */

/**
 * @brief 已分配的 group_id（添加新 group 时在此处登记，0xFFFF 保留）
 *
 * @note 不要复用旧 ID；删除 group 时也只是不再注册，但 ID 永远占住。
 *       理由：Flash 中旧数据可能还在，遇到未知 ID 会被跳过。
 */
typedef enum {
    MW_PARAM_GROUP_IMU       = 0x0001,   /**< IMU 校准（陀螺+加速度计） */
    MW_PARAM_GROUP_PID       = 0x0002,   /**< PID 增益（示例用） */
    MW_PARAM_GROUP_MAG       = 0x0003,   /**< 磁力计校准（hard-iron + scale） */
    /* 0x0004 ~ 0xFFFE 留给后续新增 */
    MW_PARAM_GROUP_RESERVED  = 0xFFFF,   /**< 保留（不要使用） */
} mw_param_group_id_t;

/* ============================================================
 * 注册结构
 * ============================================================ */

/**
 * @brief 默认值加载回调
 * @param data  指向该 group 的 RAM 数据（已经清零）
 * @note  当 Flash 中无该 group / version 不匹配 / CRC 错时被调用。
 */
typedef void (*mw_param_default_fn_t)(void *data);

/**
 * @brief 参数 group 描述符（注册到参数管理器）
 *
 * @par 约束
 *  - data 指针指向**全局静态**变量（不要传栈变量）。
 *  - data_size 必须能被 4 整除；不能时上层用 packed 结构 + 显式 padding。
 *  - 同一 group_id 不要重复注册（第二次注册会被忽略并报错）。
 */
typedef struct {
    uint16_t                 group_id;          /**< @see mw_param_group_id_t */
    uint16_t                 version;           /**< 结构版本，结构调整时 +1 */
    void                    *data;              /**< RAM 数据缓冲（业务可直接访问） */
    uint16_t                 data_size;         /**< 字节数（≤ 1024） */
    mw_param_default_fn_t    on_load_default;   /**< 默认值回调（可为 NULL） */
    const char              *name;              /**< 调试用名字 */
} mw_param_group_t;

/* ============================================================
 * 加载/保存结果
 * ============================================================ */

typedef enum {
    MW_PARAM_OK             = 0,    /**< 成功 */
    MW_PARAM_E_INVALID      = -1,   /**< 参数非法 */
    MW_PARAM_E_FULL         = -2,   /**< 注册表/payload 满 */
    MW_PARAM_E_FLASH        = -3,   /**< Flash 操作失败 */
    MW_PARAM_E_DUPLICATE    = -4,   /**< group_id 重复注册 */
    MW_PARAM_E_NOT_FOUND    = -5,   /**< 找不到该 group_id */
    MW_PARAM_E_NO_VALID     = -6,   /**< 两个 slot 都无效（已加载默认值） */
} mw_param_ret_t;

/* ============================================================
 * API
 * ============================================================ */

/**
 * @brief 初始化参数管理器
 * @details 由 mw_init() 调用，业务无需关心。仅清空注册表与状态。
 */
void mw_param_init(void);

/**
 * @brief 注册参数 group
 * @param g  描述符（指针指向静态生命周期对象）
 * @return MW_PARAM_OK 或负数错误码
 * @note
 *  - 必须在 mw_param_load_all() 之前调用。
 *  - 同一 group_id 不要重复注册（返回 MW_PARAM_E_DUPLICATE）。
 */
mw_param_ret_t mw_param_register(const mw_param_group_t *g);

/**
 * @brief 从 Flash 加载所有已注册 group
 * @return MW_PARAM_OK / MW_PARAM_E_NO_VALID（已加载默认值）
 * @note
 *  - 任意 group 加载失败时该 group 自动调用默认值回调。
 *  - 整个 Flash 区域都无效时所有 group 加载默认值，并返回 MW_PARAM_E_NO_VALID。
 *  - 调用此函数前业务**必须**先 mw_param_register() 完所有 group。
 */
mw_param_ret_t mw_param_load_all(void);

/**
 * @brief 保存所有 group 到 Flash
 * @return MW_PARAM_OK / 负数错误码
 * @warning 内部要 erase 一个 128KB 扇区，耗时 1~4s；不要在中断 / 高优先级
 *          线程调用，建议在低优先级 / defaultTask 中操作。
 */
mw_param_ret_t mw_param_save_all(void);

/**
 * @brief 让某个 group 加载默认值（仅改 RAM，不写 Flash）
 * @param group_id 见 mw_param_group_id_t
 * @return MW_PARAM_OK / MW_PARAM_E_NOT_FOUND
 */
mw_param_ret_t mw_param_reset_group(uint16_t group_id);

/**
 * @brief 擦除整个参数区（恢复出厂；下次 load 会全部加载默认值）
 * @return MW_PARAM_OK / MW_PARAM_E_FLASH
 */
mw_param_ret_t mw_param_erase_all(void);

/**
 * @brief 取当前主用 slot 索引（0=A, 1=B；-1=都无效）
 * @note 调试用。
 */
int mw_param_get_active_slot(void);

/**
 * @brief 取当前序列号（每次 save 自增）
 */
uint32_t mw_param_get_seq(void);

#ifdef __cplusplus
}
#endif

#endif /* MW_PARAM_H */

/**
 * @file debug.h
 * @brief 通用 Debug 日志管理（Middleware 层 utils）
 * @details
 *  - 平台无关：不直接调 BSP / OS；输出走回调，由 platform 层注入（默认 mw_printf）。
 *  - 4 级：ERR / WRN / INF / DBG（数值越小越严重）。
 *  - 等级过滤：编译期默认阈值 + 运行期全局阈值 + 每模块粒度阈值。
 *  - 输出格式：`[<time>][<LEVEL>][<module>] <message>  (file:line func)`，
 *    颜色 / 文件定位可通过开关关闭。
 *
 * @par 使用方法
 *  - 启动时由 mw_stm32.c::mw_init() 调 mw_log_init() 注册默认输出（→ mw_printf）。
 *  - 业务代码 include "debug.h"，用 MW_LOG_x(module, fmt, ...) 打印。
 *
 * @par 业务示例
 * @code
 *  MW_LOG_I("IMU", "init ok, type=%s", name);
 *  MW_LOG_W("ICM", "FIFO count=%u (expected ~%u)", got, expected);
 *  MW_LOG_E("KEY", "btn device not ready");
 *  MW_LOG_D("ICM", "dr=%d tmst=%u", dr, tmst);
 * @endcode
 *
 * @par 等级控制
 * @code
 *  mw_log_set_level(MW_LOG_DBG);              // 全开
 *  mw_log_set_module_level("ICM", MW_LOG_DBG); // 只开 ICM 模块的 DBG
 *  mw_log_set_color(false);                    // 关颜色（串口重定向到文件时）
 *  mw_log_set_file_info(true);                 // 末尾显示 (file:line func)
 * @endcode
 */
#ifndef DEBUG_H
#define DEBUG_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 编译期配置（-D 可覆盖）
 * ============================================================ */

#ifndef MW_LOG_DEFAULT_LEVEL
#define MW_LOG_DEFAULT_LEVEL     MW_LOG_INF   /* 启动时默认全局等级 */
#endif

#ifndef MW_LOG_DEFAULT_COLOR
#define MW_LOG_DEFAULT_COLOR     0            /* 启动时默认颜色开关 */
#endif

#ifndef MW_LOG_DEFAULT_FILE_INFO
#define MW_LOG_DEFAULT_FILE_INFO 0            /* 启动时默认文件定位开关 */
#endif

#ifndef MW_LOG_MAX_MODULES
#define MW_LOG_MAX_MODULES       50           /* 模块表容量 */
#endif

#ifndef MW_LOG_BUF_SIZE
#define MW_LOG_BUF_SIZE          256          /* 单条日志缓冲 */
#endif

/* ============================================================
 * 等级
 * ============================================================ */

typedef enum {
    MW_LOG_OFF = 0,    /* 完全关闭 */
    MW_LOG_ERR = 1,    /* 错误：系统异常、不可恢复 */
    MW_LOG_WRN = 2,    /* 警告：可恢复异常、值得注意的状态 */
    MW_LOG_INF = 3,    /* 信息：关键状态变更 */
    MW_LOG_DBG = 4,    /* 调试：高频详细数据 */
} mw_log_level_t;

/* ============================================================
 * 输出回调
 * ============================================================ */

/**
 * @brief 日志输出回调
 * @param buf 已格式化的整行日志（含颜色码 / \r\n）
 * @param len 字节数（不含隐式终止符）
 * @note  platform 层在 mw_log_init() 时注入一个 adapter，
 *        内部把这段字节喂给 UART/USB/flash 等实际通道。
 */
typedef void (*mw_log_output_fn_t)(const char *buf, size_t len);

/* ============================================================
 * API
 * ============================================================ */

/**
 * @brief 初始化日志模块
 * @param output 输出回调（NULL 表示不启用输出，emit 全部早退）
 */
void mw_log_init(mw_log_output_fn_t output);

/**
 * @brief 设置全局等级阈值
 */
void          mw_log_set_level(mw_log_level_t level);
mw_log_level_t mw_log_get_level(void);

/**
 * @brief 设置/获取指定模块的等级阈值
 * @param module 模块名（静态生命周期，调用方保证不被回收）
 * @param level  等级（MW_LOG_OFF = 关闭该模块的日志）
 * @return  0=成功；-1=模块表已满
 */
int           mw_log_set_module_level(const char *module, mw_log_level_t level);
mw_log_level_t mw_log_get_module_level(const char *module);  /* 未注册 → 返回全局等级 */

/**
 * @brief 开关：颜色 / 文件定位
 */
void mw_log_set_color(bool enable);
void mw_log_set_file_info(bool enable);
bool mw_log_get_color(void);
bool mw_log_get_file_info(void);

/**
 * @brief 实际打印入口（**不要直接调，用 MW_LOG_x 宏**）
 * @param level   等级
 * @param module  模块名（可为 NULL）
 * @param file    __FILE__
 * @param line    __LINE__
 * @param func    __func__
 * @param fmt     printf 风格格式
 * @param ...     变参
 */
void mw_log_emit(mw_log_level_t level, const char *module,
                 const char *file, int line, const char *func,
                 const char *fmt, ...) __attribute__((format(printf, 6, 7)));

/* ============================================================
 * 业务宏（核心 API）
 * ============================================================ */

#define MW_LOG_E(module, ...) \
    mw_log_emit(MW_LOG_ERR, (module), __FILE__, __LINE__, __func__, __VA_ARGS__)

#define MW_LOG_W(module, ...) \
    mw_log_emit(MW_LOG_WRN, (module), __FILE__, __LINE__, __func__, __VA_ARGS__)

#define MW_LOG_I(module, ...) \
    mw_log_emit(MW_LOG_INF, (module), __FILE__, __LINE__, __func__, __VA_ARGS__)

#define MW_LOG_D(module, ...) \
    mw_log_emit(MW_LOG_DBG, (module), __FILE__, __LINE__, __func__, __VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* DEBUG_H */

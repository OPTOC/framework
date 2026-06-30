/**
 * @file debug.c
 * @brief 通用 Debug 日志管理实现
 * @details
 *  - 平台无关：仅依赖 mw_time_get_ms()（mw.h 声明）拿时间戳。
 *  - 输出走 s_output 回调，由 mw_log_init() 注入，默认指向 mw_printf adapter。
 *  - 同步输出：在调用方上下文（一般 defaultTask）执行；不在中断里调。
 *  - 零动态内存：模块表固定数组。
 */
#include "debug.h"
#include "mw.h"        /* mw_time_get_ms() 声明 */
#include <stdarg.h>
#include <string.h>
#include <stdio.h>
/* ============================================================
 * ANSI 颜色码
 * ============================================================ */

#define ANSI_RESET   "\x1b[0m"
#define ANSI_RED     "\x1b[31m"   /* ERR  */
#define ANSI_YELLOW  "\x1b[33m"   /* WRN  */
#define ANSI_GREEN   "\x1b[32m"   /* INF  */
#define ANSI_GRAY    "\x1b[90m"   /* DBG  */

static const char *level_color(mw_log_level_t lvl)
{
    switch (lvl) {
    case MW_LOG_ERR: return ANSI_RED;
    case MW_LOG_WRN: return ANSI_YELLOW;
    case MW_LOG_INF: return ANSI_GREEN;
    case MW_LOG_DBG: return ANSI_GRAY;
    default:         return "";
    }
}

static const char *level_name(mw_log_level_t lvl)
{
    switch (lvl) {
    case MW_LOG_ERR: return "ERR";
    case MW_LOG_WRN: return "WRN";
    case MW_LOG_INF: return "INF";
    case MW_LOG_DBG: return "DBG";
    default:         return "???";
    }
}

/* ============================================================
 * 模块表
 * ============================================================ */

typedef struct {
    const char    *name;   /* 静态生命周期字符串指针 */
    mw_log_level_t level;
} mw_log_module_t;

static mw_log_module_t s_modules[MW_LOG_MAX_MODULES];
static uint8_t         s_module_count = 0;

/* ============================================================
 * 全局状态
 * ============================================================ */

static mw_log_output_fn_t s_output        = NULL;
static mw_log_level_t     s_global_level  = MW_LOG_DEFAULT_LEVEL;
static bool               s_color_enable  = (MW_LOG_DEFAULT_COLOR != 0);
static bool               s_file_info     = (MW_LOG_DEFAULT_FILE_INFO != 0);

/* ============================================================
 * 内部查找
 * ============================================================ */

/**
 * @brief 查找模块索引
 * @return 索引（>=0）或 -1（未注册）
 */
static int find_module(const char *module)
{
    if (module == NULL) {
        return -1;
    }
    for (uint8_t i = 0; i < s_module_count; i++) {
        if (s_modules[i].name != NULL && strcmp(s_modules[i].name, module) == 0) {
            return (int)i;
        }
    }
    return -1;
}

/**
 * @brief 取模块的等级阈值；未注册时回退到全局
 */
static mw_log_level_t resolve_threshold(const char *module)
{
    int idx = find_module(module);
    if (idx >= 0) {
        return s_modules[idx].level;
    }
    return s_global_level;
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

void mw_log_init(mw_log_output_fn_t output)
{
    s_output       = output;
    s_module_count = 0;
    s_global_level = MW_LOG_DEFAULT_LEVEL;
    s_color_enable = (MW_LOG_DEFAULT_COLOR != 0);
    s_file_info    = (MW_LOG_DEFAULT_FILE_INFO != 0);
}

void mw_log_set_level(mw_log_level_t level)
{
    s_global_level = level;
}

mw_log_level_t mw_log_get_level(void)
{
    return s_global_level;
}

int mw_log_set_module_level(const char *module, mw_log_level_t level)
{
    if (module == NULL) {
        return -1;
    }
    /* 覆盖已有 */
    int idx = find_module(module);
    if (idx >= 0) {
        s_modules[idx].level = level;
        return 0;
    }
    /* 表满 */
    if (s_module_count >= MW_LOG_MAX_MODULES) {
        return -1;
    }
    s_modules[s_module_count].name  = module;
    s_modules[s_module_count].level = level;
    s_module_count++;
    return 0;
}

mw_log_level_t mw_log_get_module_level(const char *module)
{
    int idx = find_module(module);
    if (idx >= 0) {
        return s_modules[idx].level;
    }
    return s_global_level;
}

void mw_log_set_color(bool enable)
{
    s_color_enable = enable;
}

void mw_log_set_file_info(bool enable)
{
    s_file_info = enable;
}

bool mw_log_get_color(void)
{
    return s_color_enable;
}

bool mw_log_get_file_info(void)
{
    return s_file_info;
}

/* ============================================================
 * 核心：emit
 * ============================================================ */

void mw_log_emit(mw_log_level_t level, const char *module,
                 const char *file, int line, const char *func,
                 const char *fmt, ...)
{
    /* 1. 早期过滤：输出未注册 / 等级不够 → 立即返回 */
    if (s_output == NULL) {
        return;
    }
    if (level == MW_LOG_OFF) {
        return;
    }
    mw_log_level_t threshold = resolve_threshold(module);
    if ((uint8_t)level > (uint8_t)threshold) {
        return;
    }

    /* 2. 取时间戳（秒.毫秒） */
    app_time_t now_ms = mw_time_get_ms();
    unsigned long sec   = (unsigned long)(now_ms / 1000U);
    unsigned int  msec  = (unsigned int)(now_ms % 1000U);

    /* 3. 格式化整行日志到栈缓冲 */
    char buf[MW_LOG_BUF_SIZE];
    int  n = 0;
    int  remain = (int)sizeof(buf);

    /* 3.1 可选颜色前缀 */
    if (s_color_enable) {
        n += snprintf(buf + n, (size_t)(remain - n), "%s", level_color(level));
        if (n < 0 || n >= remain) goto flush;
    }

    /* 3.2 时间戳 + 等级 + module
     *   [12345.678][ERR ][IMU]  message
     *   - 等级固定 4 字符右对齐（"ERR " / "WRN " / "INF " / "DBG "）
     *   - module 名左对齐，超 5 字符截断到 5（开发者控制长度） */
    n += snprintf(buf + n, (size_t)(remain - n),
                  "[%lu.%03u][%s][%.5s] ",
                  sec, msec,
                  level_name(level),
                  module ? module : "");
    if (n < 0 || n >= remain) goto flush;

    /* 3.3 用户消息 */
    {
        va_list args;
        va_start(args, fmt);
        n += vsnprintf(buf + n, (size_t)(remain - n), fmt, args);
        va_end(args);
    }
    if (n < 0) n = 0;
    if (n >= remain) n = remain - 1;  /* 截断到不溢出 */

    /* 3.4 可选文件定位 */
    if (s_file_info && file != NULL) {
        /* 留 24 字节放 "  (xxx:99999 funcname)\r\n\x1b[0m\0" */
        if (remain - n > 32) {
            n += snprintf(buf + n, (size_t)(remain - n),
                          "  (%s:%d %s)",
                          file, line, func ? func : "");
            if (n >= remain) n = remain - 1;
        }
    }

    /* 3.5 颜色复位 + 行结束 */
    if (s_color_enable) {
        n += snprintf(buf + n, (size_t)(remain - n), "%s\r\n", ANSI_RESET);
    } else {
        n += snprintf(buf + n, (size_t)(remain - n), "\r\n");
    }
    if (n < 0 || n >= remain) n = remain - 1;

flush:
    /* 4. 输出 */
    if (n > 0) {
        s_output(buf, (size_t)n);
    }
}

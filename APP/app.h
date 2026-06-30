/**
 * @file app.h
 * @brief APP 层全局头文件
 * @details 定义版本、宏、公共类型。APP 层完全平台无关。
 */
#ifndef APP_H
#define APP_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ============================================================
 * 版本信息
 * ============================================================ */

#define APP_VERSION_MAJOR  1
#define APP_VERSION_MINOR  0
#define APP_VERSION_PATCH  0

#define APP_VERSION_STRING  "v1.0.0"

/* ============================================================
 * 公共类型
 * ============================================================ */

/**
 * @brief APP 层通用返回码
 */
typedef enum {
    APP_OK      =  0,
    APP_NO_DATA =  1,   /* 暂无新数据（非错误，如 FIFO 本拍为空） */
    APP_ERR     = -1,
    APP_NULL    = -2,
} app_ret_t;

/**
 * @brief 时间戳类型（毫秒）
 */
typedef uint64_t app_time_t;

#endif /* APP_H */

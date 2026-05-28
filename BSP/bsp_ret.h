/**
 * @file bsp_ret.h
 * @brief BSP 层统一返回码定义
 */
#ifndef BSP_RET_H
#define BSP_RET_H

#include <stdint.h>

/**
 * @brief BSP 层统一返回码
 */
typedef enum {
    BSP_OK      =  0,   ///< 操作成功
    BSP_ERR     = -1,   ///< 一般错误
    BSP_TIMEOUT = -2,   ///< 操作超时
    BSP_BUSY    = -3,   ///< 设备忙
    BSP_NODEV   = -4,   ///< 设备不存在
} bsp_ret_t;

#endif /* BSP_RET_H */

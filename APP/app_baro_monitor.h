/**
 * @file app_baro_monitor.h
 * @brief 气压计数据打印应用
 */
#ifndef APP_BARO_MONITOR_H
#define APP_BARO_MONITOR_H

#include "baro_dev.h"
#include "mw.h"

typedef struct {
    mw_baro_dev_t baro;        /* Middleware 气压计句柄 */
    uint32_t last_read_ms;     /* 上次读取时间 */
    uint32_t last_print_ms;    /* 上次打印时间 */
    uint32_t read_ok;          /* 成功读取次数 */
    uint32_t read_nodata;      /* 暂无新数据次数 */
    uint32_t read_err;         /* 读取错误次数 */
    baro_data_t last_data;     /* 最近一次有效数据 */
    uint8_t has_data;          /* 是否已有有效数据 */
    uint8_t initialized;       /* 初始化完成标志 */
} app_baro_monitor_t;

/*
 * 气压计监控 APP 只做功能验证和日志输出：
 * - init 阶段获取 Middleware 气压计句柄；
 * - update 阶段按固定周期读取，1Hz 打印气压/温度/海拔；
 * - 不在 APP 内直接操作 I2C 或具体芯片寄存器。
 */
void app_baro_monitor_init(app_baro_monitor_t *mon);
void app_baro_monitor_update(app_baro_monitor_t *mon);

#endif /* APP_BARO_MONITOR_H */

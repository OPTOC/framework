/**
 * @file app_mag_monitor.h
 * @brief 磁力计数据打印应用
 */
#ifndef APP_MAG_MONITOR_H
#define APP_MAG_MONITOR_H

#include "mag_dev.h"
#include "mw.h"

typedef struct {
    mw_mag_dev_t mag;          /* Middleware 磁力计句柄 */
    uint32_t last_read_ms;     /* 上次读取并尝试发布融合快照的时间 */
    uint32_t last_print_ms;    /* 上次打印时间 */
    uint32_t read_ok;          /* 成功读取次数 */
    uint32_t read_nodata;      /* 暂无新数据次数 */
    uint32_t read_err;         /* 读取错误次数 */
    mag_data_t last_data;      /* 最近一次有效数据 */
    uint8_t has_data;          /* 是否已有有效数据 */
    uint8_t initialized;       /* 初始化完成标志 */
} app_mag_monitor_t;

/*
 * 磁力计监控 APP 只做功能验证和日志输出：
 * - init 阶段获取 Middleware 磁力计句柄；
 * - update 阶段按固定周期读取并打印 raw/uT/cal 数据；
 * - 不在 APP 内直接操作 I2C 或具体芯片寄存器。
 */
void app_mag_monitor_init(app_mag_monitor_t *mon);
void app_mag_monitor_update(app_mag_monitor_t *mon);

#endif /* APP_MAG_MONITOR_H */

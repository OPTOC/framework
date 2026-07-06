/**
 * @file app_mag_monitor.c
 * @brief 磁力计数据打印应用实现
 */
#include "app_mag_monitor.h"

#include "debug.h"

#define TAG "MAG"

#define APP_MAG_PRINT_PERIOD_MS  1000U

/*
 * 当前监控 APP 面向接线和驱动验证，打印频率固定为 1Hz。
 * 芯片自身仍按 board 配置的 ODR 采样，这里只是降低日志量和 defaultTask 负载。
 */

void app_mag_monitor_init(app_mag_monitor_t *mon)
{
    if (mon == NULL) {
        return;
    }

    mon->mag = mw_get_mag();
    mon->last_print_ms = (uint32_t)mw_time_get_ms();
    mon->read_ok = 0U;
    mon->read_nodata = 0U;
    mon->read_err = 0U;
    mon->has_data = 0U;
    mon->initialized = 1U;

    if (mon->mag == NULL) {
        MW_LOG_E(TAG, "mag device not found");
        return;
    }

    MW_LOG_I(TAG, "monitor start: %s", mw_mag_get_type_name(mon->mag));
}

static void app_mag_monitor_print(app_mag_monitor_t *mon)
{
    if (mon->has_data == 0U) {
        /* 上电早期或 DRDY 未到来时可能还没有有效样本，仍打印计数便于判断状态。 */
        MW_LOG_I(TAG,
                 "ok=%lu nd=%lu err=%lu data=-",
                 (unsigned long)mon->read_ok,
                 (unsigned long)mon->read_nodata,
                 (unsigned long)mon->read_err);
        return;
    }

    MW_LOG_I(TAG,
             "ok=%lu nd=%lu err=%lu raw=(%d,%d,%d) uT=(%.2f,%.2f,%.2f) T=%.1fC st=0x%02X",
             (unsigned long)mon->read_ok,
             (unsigned long)mon->read_nodata,
             (unsigned long)mon->read_err,
             mon->last_data.raw_x,
             mon->last_data.raw_y,
             mon->last_data.raw_z,
             (double)mon->last_data.x_ut,
             (double)mon->last_data.y_ut,
             (double)mon->last_data.z_ut,
             (double)mon->last_data.temp_c,
             mon->last_data.status);
}

void app_mag_monitor_update(app_mag_monitor_t *mon)
{
    uint32_t now_ms;
    mag_data_t data;
    app_ret_t ret;

    if (mon == NULL || mon->initialized == 0U || mon->mag == NULL) {
        return;
    }

    now_ms = (uint32_t)mw_time_get_ms();
    if ((now_ms - mon->last_print_ms) < APP_MAG_PRINT_PERIOD_MS) {
        return;
    }
    mon->last_print_ms = now_ms;

    /*
     * 采用“到打印周期再读一次”的轻量轮询方式：
     * 对 QMC5883 这类低速传感器足够验证功能，也不会影响 IMU/串口等更高频任务。
     */
    ret = mw_mag_read(mon->mag, &data);
    if (ret == APP_OK) {
        mon->last_data = data;
        mon->has_data = 1U;
        mon->read_ok++;
    } else if (ret == APP_NO_DATA) {
        mon->read_nodata++;
    } else {
        mon->read_err++;
    }

    app_mag_monitor_print(mon);
}

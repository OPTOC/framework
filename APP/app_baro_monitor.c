/**
 * @file app_baro_monitor.c
 * @brief 气压计数据打印应用实现
 */
#include "app_baro_monitor.h"

#include "debug.h"

#define TAG "BARO"

/*
 * 轮询节拍对齐传感器后台采样率（参考 ArduPilot AP_Baro_SPL06：读取节拍 = 后台采样率）。
 * SPL06/SPA06 后台约 32Hz 出数（~31ms/帧）。原来以 20ms(50Hz) 轮询快于出数，
 * 约 35% 的读会落在空档返回 NODATA；改为约 30ms 让读取贴近出数节拍，NODATA 大幅下降。
 * 说明：defaultTask 以 10ms tick 推进，实际读取周期按 10ms 量化；若要 NODATA≈0 可用 40ms。
 */
#define APP_BARO_READ_PERIOD_MS     30U
#define APP_BARO_PRINT_PERIOD_MS  1000U    /* 1Hz 打印 */

void app_baro_monitor_init(app_baro_monitor_t *mon)
{
    if (mon == NULL) {
        return;
    }

    mon->baro = mw_get_baro();
    mon->last_read_ms = (uint32_t)mw_time_get_ms();
    mon->last_print_ms = mon->last_read_ms;
    mon->read_ok = 0U;
    mon->read_nodata = 0U;
    mon->read_err = 0U;
    mon->has_data = 0U;
    mon->initialized = 1U;

    if (mon->baro == NULL) {
        MW_LOG_E(TAG, "baro device not found");
        return;
    }

    mw_log_set_module_level(TAG, MW_LOG_INF);
    MW_LOG_I(TAG, "monitor start: %s", mw_baro_get_type_name(mon->baro));
}

static void app_baro_monitor_read(app_baro_monitor_t *mon)
{
    baro_data_t data;
    app_ret_t ret = mw_baro_read(mon->baro, &data);

    /*
     * 三态处理与磁力计监控一致：NODATA 表示本轮无新样本（正常），
     * ERR 才计入错误；OK 时缓存最近一帧供 1Hz 打印。
     */
    switch (ret) {
    case APP_OK:
        mon->last_data = data;
        mon->has_data = 1U;
        mon->read_ok++;
        break;
    case APP_NO_DATA:
        mon->read_nodata++;
        break;
    default:
        mon->read_err++;
        break;
    }
}

static void app_baro_monitor_print(app_baro_monitor_t *mon)
{
    const baro_data_t *d = &mon->last_data;

    if (mon->has_data == 0U) {
        MW_LOG_I(TAG, "ok=%lu nd=%lu err=%lu (no valid sample yet)",
                 (unsigned long)mon->read_ok,
                 (unsigned long)mon->read_nodata,
                 (unsigned long)mon->read_err);
        return;
    }

    MW_LOG_I(TAG,
             "ok=%lu nd=%lu err=%lu pres=%.1fPa temp=%.2fC alt=%.2fm"
             " raw_p=%ld raw_t=%ld st=0x%02X",
             (unsigned long)mon->read_ok,
             (unsigned long)mon->read_nodata,
             (unsigned long)mon->read_err,
             d->pressure_pa,
             d->temperature_c,
             d->altitude_m,
             (long)d->raw_pressure,
             (long)d->raw_temp,
             d->status);
}

void app_baro_monitor_update(app_baro_monitor_t *mon)
{
    uint32_t now_ms;

    if (mon == NULL || mon->initialized == 0U || mon->baro == NULL) {
        return;
    }

    now_ms = (uint32_t)mw_time_get_ms();

    if ((now_ms - mon->last_read_ms) >= APP_BARO_READ_PERIOD_MS) {
        app_baro_monitor_read(mon);
        mon->last_read_ms = now_ms;
    }

    if ((now_ms - mon->last_print_ms) >= APP_BARO_PRINT_PERIOD_MS) {
        app_baro_monitor_print(mon);
        mon->last_print_ms = now_ms;
    }
}

/**
 * @file app_mag_cal.h
 * @brief APP 层磁力计校准管理
 * @details
 *  - 通过 app_key 的“单击后长按”事件启动。
 *  - 运行期间 APP 周期读取 mw_mag_read()，把 uT 样本送入 mag_calibrator。
 *  - 成功后写入 app_mag_param，并调用 mw_param_save_all() 持久化。
 */
#ifndef APP_MAG_CAL_H
#define APP_MAG_CAL_H

#include "app.h"
#include "mag_dev.h"
#include "mag_calibrator.h"
#include "app_mag_param.h"
#include "math/vector3.h"
#include "mw.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define APP_MAG_CAL_READ_PERIOD_MS     20U      /* 50Hz 读取，低于 QMC 默认 100Hz ODR */
#define APP_MAG_CAL_PRINT_PERIOD_MS  1000U      /* 1Hz 打印进度 */
#define APP_MAG_CAL_TIMEOUT_MS      60000U      /* 60s 未完成则失败 */

typedef enum {
    APP_MAG_CAL_STATE_IDLE = 0,
    APP_MAG_CAL_STATE_COLLECTING,
    APP_MAG_CAL_STATE_SAVING,
    APP_MAG_CAL_STATE_SUCCESS,
    APP_MAG_CAL_STATE_FAILED,
} app_mag_cal_state_t;

typedef struct {
    mw_mag_dev_t mag;             /* Middleware 磁力计句柄 */
    uint8_t initialized;          /* init 完成标志 */

    app_mag_cal_state_t state;
    uint32_t state_start_ms;
    uint32_t last_read_ms;
    uint32_t last_print_ms;

    uint32_t read_ok;
    uint32_t read_nodata;
    uint32_t read_err;

    mag_calibrator_t cal;         /* 纯算法校准器 */
    mag_cal_param_t result;       /* 成功后的结果暂存 */
} app_mag_cal_t;

void app_mag_cal_init(app_mag_cal_t *cal);
void app_mag_cal_update(app_mag_cal_t *cal);
void app_mag_cal_start(app_mag_cal_t *cal, uint32_t now_ms);
void app_mag_cal_cancel(app_mag_cal_t *cal);

bool app_mag_cal_is_running(const app_mag_cal_t *cal);
app_mag_cal_state_t app_mag_cal_get_state(const app_mag_cal_t *cal);

/**
 * @brief 获取 defaultTask 中的磁力计校准上下文，供 app_key 默认回调触发。
 */
app_mag_cal_t *app_mag_cal_get_context(void);

/**
 * @brief 应用磁力计校准参数
 * @param calib 参数缓存；valid=0 时仍按默认直通公式输出
 * @param raw 磁力计原始物理量，单位 uT
 * @param corrected_ut 输出已校准并按 BSP_MAG_ROTATION 旋转到机体系后的 uT
 * @note  校准参数在磁力计物理坐标系内应用，随后再做坐标旋转。
 */
void app_mag_apply_calibration(const app_mag_calib_t *calib,
                               const mag_data_t *raw,
                               vector3f_t *corrected_ut);

#ifdef __cplusplus
}
#endif

#endif /* APP_MAG_CAL_H */

/**
 * @file app_mag_cal.c
 * @brief APP 层磁力计校准管理实现
 */
#include "app_mag_cal.h"

#include "app_mag_fusion.h"
#include "debug.h"
#include <string.h>

#define TAG "MAG_CAL"

/*
 * app_key 默认回调运行在 defaultTask 的按键 tick 上下文里，需要能找到
 * 当前磁力计校准实例。这里和 app_imu_get_context() 的模式一致：init 时
 * 保存静态上下文指针，按键事件只发“启动校准”命令，不直接读磁力计。
 */
static app_mag_cal_t *s_mag_cal_ctx = NULL;

static void app_mag_cal_set_state(app_mag_cal_t *cal,
                                  app_mag_cal_state_t state,
                                  uint32_t now_ms)
{
    if (cal->state == state) {
        return;
    }

    MW_LOG_I(TAG, "state: %u -> %u", (unsigned)cal->state, (unsigned)state);
    cal->state = state;
    cal->state_start_ms = now_ms;
}

static void app_mag_cal_copy_result_to_param(const mag_cal_param_t *src,
                                             app_mag_calib_t *dst)
{
    /*
     * mag_calibrator 的输出是算法内部结构；app_mag_param 是 Flash 持久化布局。
     * 这里集中做字段拷贝，后续如果增加 offdiag 或版本升级，保存路径只改这里。
     */
    dst->offset_ut[0] = src->offset_ut.x;
    dst->offset_ut[1] = src->offset_ut.y;
    dst->offset_ut[2] = src->offset_ut.z;

    dst->scale[0] = src->scale.x;
    dst->scale[1] = src->scale.y;
    dst->scale[2] = src->scale.z;

    dst->offdiag[0] = src->offdiag.x;
    dst->offdiag[1] = src->offdiag.y;
    dst->offdiag[2] = src->offdiag.z;

    dst->radius_ut = src->radius_ut;
    dst->fitness_ut = src->fitness_ut;
    dst->valid = 1U;
}

static bool app_mag_cal_save_result(app_mag_cal_t *cal)
{
    app_mag_calib_t *param = app_mag_param_get_mut();
    if (param == NULL) {
        MW_LOG_E(TAG, "cannot get mag param");
        return false;
    }

    /*
     * 先更新 RAM 参数缓存，再调用 mw_param_save_all() 统一保存所有 group。
     * 这样仍沿用现有参数系统的双 slot + CRC 掉电保护，不单独开辟磁力计存储。
     */
    app_mag_cal_copy_result_to_param(&cal->result, param);

    MW_LOG_I(TAG, "saving to flash...");
    mw_param_ret_t ret = mw_param_save_all();
    if (ret != MW_PARAM_OK) {
        MW_LOG_E(TAG, "save failed: %d", (int)ret);
        return false;
    }

    MW_LOG_I(TAG, "save OK");
    return true;
}

static void app_mag_cal_print_progress(app_mag_cal_t *cal, uint32_t now_ms)
{
    if ((now_ms - cal->last_print_ms) < APP_MAG_CAL_PRINT_PERIOD_MS) {
        return;
    }
    cal->last_print_ms = now_ms;

    /*
     * mask 是六方向覆盖 bit：
     * bit0/1=+X/-X，bit2/3=+Y/-Y，bit4/5=+Z/-Z。
     * 如果进度长时间不上升，通常需要用户换一个方向继续翻转设备。
     */
    MW_LOG_I(TAG,
             "rotate all axes: progress=%.0f%% samples=%u mask=0x%02X"
             " ok=%lu nd=%lu err=%lu rej(close=%lu invalid=%lu)",
             (double)(mag_cal_get_progress(&cal->cal) * 100.0f),
             (unsigned)mag_cal_get_sample_count(&cal->cal),
             (unsigned)mag_cal_get_coverage_mask(&cal->cal),
             (unsigned long)cal->read_ok,
             (unsigned long)cal->read_nodata,
             (unsigned long)cal->read_err,
             (unsigned long)mag_cal_get_rejected_close(&cal->cal),
             (unsigned long)mag_cal_get_rejected_invalid(&cal->cal));
}

static void app_mag_cal_handle_result(app_mag_cal_t *cal, uint32_t now_ms)
{
    mag_cal_status_t st = mag_cal_get_status(&cal->cal);

    /*
     * 算法层只给 SUCCESS/FAILED，不直接保存参数。
     * APP 层拿到 SUCCESS 后负责打印结果、写参数缓存、触发 Flash 保存和状态切换。
     */
    if (st == MW_MAG_CAL_SUCCESS) {
        if (!mag_cal_get_param(&cal->cal, &cal->result)) {
            app_mag_cal_set_state(cal, APP_MAG_CAL_STATE_FAILED, now_ms);
            return;
        }

        MW_LOG_I(TAG,
                 "cal OK: offset=(%.2f,%.2f,%.2f)uT scale=(%.4f,%.4f,%.4f)"
                 " radius=%.2fuT fitness=%.2fuT samples=%u mask=0x%02X",
                 (double)cal->result.offset_ut.x,
                 (double)cal->result.offset_ut.y,
                 (double)cal->result.offset_ut.z,
                 (double)cal->result.scale.x,
                 (double)cal->result.scale.y,
                 (double)cal->result.scale.z,
                 (double)cal->result.radius_ut,
                 (double)cal->result.fitness_ut,
                 (unsigned)cal->result.sample_count,
                 (unsigned)cal->result.coverage_mask);

        app_mag_cal_set_state(cal, APP_MAG_CAL_STATE_SAVING, now_ms);
        if (app_mag_cal_save_result(cal)) {
            app_mag_cal_set_state(cal, APP_MAG_CAL_STATE_SUCCESS, now_ms);
        } else {
            app_mag_cal_set_state(cal, APP_MAG_CAL_STATE_FAILED, now_ms);
        }
    } else if (st == MW_MAG_CAL_FAILED) {
        MW_LOG_E(TAG,
                 "cal FAILED: samples=%u mask=0x%02X ok=%lu nd=%lu err=%lu",
                 (unsigned)mag_cal_get_sample_count(&cal->cal),
                 (unsigned)mag_cal_get_coverage_mask(&cal->cal),
                 (unsigned long)cal->read_ok,
                 (unsigned long)cal->read_nodata,
                 (unsigned long)cal->read_err);
        app_mag_cal_set_state(cal, APP_MAG_CAL_STATE_FAILED, now_ms);
    }
}

void app_mag_cal_init(app_mag_cal_t *cal)
{
    if (cal == NULL) {
        return;
    }

    memset(cal, 0, sizeof(*cal));
    cal->mag = mw_get_mag();
    cal->state = APP_MAG_CAL_STATE_IDLE;
    cal->initialized = 1U;
    /*
     * 初始化只获取设备句柄和准备算法实例，不主动开始采样。
     * 采样必须由按键事件显式触发，避免上电后误写校准参数。
     */
    mag_cal_init(&cal->cal);
    s_mag_cal_ctx = cal;

    if (cal->mag == NULL) {
        MW_LOG_E(TAG, "mag device not found");
        return;
    }

    const app_mag_calib_t *saved = app_mag_param_get();
    MW_LOG_I(TAG,
             "ready: %s saved_valid=%lu radius=%.2fuT fitness=%.2fuT",
             mw_mag_get_type_name(cal->mag),
             saved != NULL ? (unsigned long)saved->valid : 0UL,
             saved != NULL ? (double)saved->radius_ut : 0.0,
             saved != NULL ? (double)saved->fitness_ut : 0.0);
}

void app_mag_cal_update(app_mag_cal_t *cal)
{
    if (cal == NULL || cal->initialized == 0U || cal->state == APP_MAG_CAL_STATE_IDLE) {
        return;
    }

    const uint32_t now_ms = (uint32_t)mw_time_get_ms();

    switch (cal->state) {
    case APP_MAG_CAL_STATE_COLLECTING:
        /*
         * 校准需要用户持续翻转设备；如果超过超时时间仍不能覆盖足够方向，
         * 说明当前采样质量不足，直接失败并回到可重新触发的状态。
         */
        if ((now_ms - cal->state_start_ms) >= APP_MAG_CAL_TIMEOUT_MS) {
            MW_LOG_E(TAG, "timeout");
            app_mag_cal_set_state(cal, APP_MAG_CAL_STATE_FAILED, now_ms);
            break;
        }

        /*
         * QMC5883 当前默认 ODR 为 100Hz，APP 以 20ms 读取一次（约 50Hz）。
         * 这样既能拿到足够多的姿态变化，又不会在 defaultTask 里产生过多 I2C/日志负载。
         */
        if ((now_ms - cal->last_read_ms) >= APP_MAG_CAL_READ_PERIOD_MS) {
            mag_data_t data;
            cal->last_read_ms = now_ms;
            app_ret_t ret = mw_mag_read(cal->mag, &data);
            if (ret == APP_OK) {
                /*
                 * 校准必须使用磁力计物理坐标系下的 uT，而不是 raw LSB，也不要先旋转到机体系：
                 * - raw LSB 会随芯片量程配置变化；uT 才能使用统一的地磁半径阈值；
                 * - offset/scale 是针对磁力计芯片自身坐标系的误差参数，应先在芯片坐标系内求解；
                 * - 正常使用时再执行“校准 → 坐标旋转”，得到机体系磁场。
                 */
                vector3f_t sample = VEC3F(data.x_ut, data.y_ut, data.z_ut);
                cal->read_ok++;
                mag_cal_new_sample(&cal->cal, sample);
            } else if (ret == APP_NO_DATA) {
                cal->read_nodata++;
            } else {
                cal->read_err++;
            }
        }

        app_mag_cal_print_progress(cal, now_ms);
        app_mag_cal_handle_result(cal, now_ms);
        break;

    case APP_MAG_CAL_STATE_SAVING:
        /* 保存动作在状态切换处同步完成，这里保留状态位用于日志和防重入。 */
        break;

    case APP_MAG_CAL_STATE_SUCCESS:
    case APP_MAG_CAL_STATE_FAILED:
        /*
         * 成功/失败日志保留 5s，方便串口侧观察最终结果；
         * 之后自动回到 IDLE，允许用户再次用“单击后长按”重新校准。
         */
        if ((now_ms - cal->state_start_ms) > 5000U) {
            mag_cal_reset(&cal->cal);
            app_mag_cal_set_state(cal, APP_MAG_CAL_STATE_IDLE, now_ms);
        }
        break;

    case APP_MAG_CAL_STATE_IDLE:
    default:
        break;
    }
}

void app_mag_cal_start(app_mag_cal_t *cal, uint32_t now_ms)
{
    if (cal == NULL || cal->initialized == 0U) {
        return;
    }
    if (cal->mag == NULL) {
        MW_LOG_E(TAG, "start failed: mag device not ready");
        return;
    }
    if (cal->state != APP_MAG_CAL_STATE_IDLE) {
        MW_LOG_W(TAG, "start ignored: state=%u", (unsigned)cal->state);
        return;
    }

    /*
     * 每次启动都是一次全新的采样过程，历史统计和上一次结果都清掉；
     * 已保存的旧参数仍在 app_mag_param 中，只有本次 SUCCESS 后才会覆盖。
     */
    cal->read_ok = 0U;
    cal->read_nodata = 0U;
    cal->read_err = 0U;
    cal->last_read_ms = now_ms;
    cal->last_print_ms = now_ms;
    memset(&cal->result, 0, sizeof(cal->result));
    app_mag_fusion_invalidate(now_ms);

    mag_cal_start(&cal->cal);
    MW_LOG_I(TAG, "calibration started, rotate device through all directions");
    app_mag_cal_set_state(cal, APP_MAG_CAL_STATE_COLLECTING, now_ms);
}

void app_mag_cal_cancel(app_mag_cal_t *cal)
{
    uint32_t now_ms;

    if (cal == NULL) {
        return;
    }

    now_ms = (uint32_t)mw_time_get_ms();
    mag_cal_reset(&cal->cal);
    app_mag_fusion_invalidate(now_ms);
    app_mag_cal_set_state(cal, APP_MAG_CAL_STATE_IDLE, now_ms);
}

bool app_mag_cal_is_running(const app_mag_cal_t *cal)
{
    if (cal == NULL) {
        return false;
    }
    return cal->state == APP_MAG_CAL_STATE_COLLECTING ||
           cal->state == APP_MAG_CAL_STATE_SAVING;
}

app_mag_cal_state_t app_mag_cal_get_state(const app_mag_cal_t *cal)
{
    if (cal == NULL) {
        return APP_MAG_CAL_STATE_IDLE;
    }
    return cal->state;
}

app_mag_cal_t *app_mag_cal_get_context(void)
{
    return s_mag_cal_ctx;
}

void app_mag_apply_calibration(const app_mag_calib_t *calib,
                               const mag_data_t *raw,
                               vector3f_t *corrected_ut)
{
    if (raw == NULL || corrected_ut == NULL) {
        return;
    }

    if (calib == NULL) {
        corrected_ut->x = raw->x_ut;
        corrected_ut->y = raw->y_ut;
        corrected_ut->z = raw->z_ut;
        return;
    }

    /*
     * 应用模型：
     *   v = raw_uT - offset_ut
     *   corrected = M * v
     *
     * 当前校准器只输出 diagonal scale，offdiag 默认为 0；
     * 这里仍按完整对称矩阵写法实现，便于后续扩展软铁交叉耦合。
     *
     * 坐标系顺序很重要：
     *   1. 在磁力计物理坐标系内应用 offset/scale；
     *   2. 再按 BSP_MAG_ROTATION 旋转到机体系。
     * 如果先旋转再减 offset，则 offset 的坐标系会和保存参数不一致。
     */
    const float x = raw->x_ut - calib->offset_ut[0];
    const float y = raw->y_ut - calib->offset_ut[1];
    const float z = raw->z_ut - calib->offset_ut[2];

    const float sx = calib->scale[0];
    const float sy = calib->scale[1];
    const float sz = calib->scale[2];
    const float cx = calib->offdiag[0];
    const float cy = calib->offdiag[1];
    const float cz = calib->offdiag[2];

    corrected_ut->x = sx * x + cz * y + cy * z;
    corrected_ut->y = cz * x + sy * y + cx * z;
    corrected_ut->z = cy * x + cx * y + sz * z;

    vector3_rotate(corrected_ut, mw_mag_get_rotation());
}

/**
 * @file app_imu.c
 * @brief APP 层 IMU 应用 - 250Hz 独立线程 + Mahony 姿态解算
 * @details
 *  - 线程入口 app_imu_thread_entry 由 freertos.c 创建
 *  - 4ms 绝对节拍读 IMU + 解算姿态
 *  - 姿态融合在中间件 mw_attitude_update 完成
 *  - APP 完全平台无关：仅调用 mw_* 接口，不直接调 FreeRTOS
 */
#include "app_imu.h"
#include "mw.h"
#include "debug.h"
#include "os_task.h"   /* mw_os_delay_ms / mw_os_delay_until_ms 声明 */
#include "app_imu_param.h"
#include "app_mag_fusion.h"
#include "vector3.h"
#include <stdio.h>
#include <string.h>

#define TAG "IMU"

/* ============================================================
 * 内部辅助：获取 IMU 设备
 * ============================================================ */

static mw_imu_dev_t app_imu_get_device(void)
{
    return mw_get_imu();
}

static void app_imu_eskf_start_if_ready(app_imu_t *app)
{
    float q0;
    float q1;
    float q2;
    float q3;

    if (app == NULL || app->eskf_active || !mw_attitude_is_initialized()) {
        return;
    }

    /* ESKF 的初始姿态直接采用当前 Mahony 姿态，避免纯积分从单位四元数硬启动。 */
    mw_attitude_get_quat(&q0, &q1, &q2, &q3);
    eskf_set_quat(&app->eskf, q0, q1, q2, q3);
    app->eskf_active = true;
}

static void app_imu_eskf_predict(app_imu_t *app,
                                 const vector3f_t *gyro_dps,
                                 const vector3f_t *accel_g,
                                 float dt_s)
{
    if (app == NULL || gyro_dps == NULL || accel_g == NULL) {
        return;
    }

    app_imu_eskf_start_if_ready(app);
    if (!app->eskf_active) {
        return;
    }

    eskf_imu_sample_t sample;
    sample.gyro_rad_s.x = gyro_dps->x * MW_DEG2RAD;
    sample.gyro_rad_s.y = gyro_dps->y * MW_DEG2RAD;
    sample.gyro_rad_s.z = gyro_dps->z * MW_DEG2RAD;
    sample.accel_g = *accel_g;
    sample.dt_s = dt_s;
    eskf_predict(&app->eskf, &sample);
}

static void app_imu_eskf_print(const app_imu_t *app)
{
    eskf_nominal_state_t state;
    float roll_d = 0.0f;
    float pitch_d = 0.0f;
    float yaw_d = 0.0f;

    if (app == NULL || !app->eskf_active) {
        return;
    }

    eskf_get_state(&app->eskf, &state);
    eskf_get_euler_deg(&app->eskf, &roll_d, &pitch_d, &yaw_d);

    MW_LOG_D("ESKF",
             "nom p=(%.2f,%.2f,%.2f)m v=(%.2f,%.2f,%.2f)m/s"
             " rpy=(%.1f,%.1f,%.1f)deg ba=(%.3f,%.3f,%.3f)"
             " bg=(%.2f,%.2f,%.2f)dps",
             state.pos_ned_m.x, state.pos_ned_m.y, state.pos_ned_m.z,
             state.vel_ned_mps.x, state.vel_ned_mps.y, state.vel_ned_mps.z,
             roll_d, pitch_d, yaw_d,
             state.accel_bias_mps2.x, state.accel_bias_mps2.y, state.accel_bias_mps2.z,
             state.gyro_bias_rad_s.x * MW_RAD2DEG,
             state.gyro_bias_rad_s.y * MW_RAD2DEG,
             state.gyro_bias_rad_s.z * MW_RAD2DEG);
}

static void app_imu_eskf_pause(app_imu_t *app)
{
    if (app == NULL || !app->eskf_active) {
        return;
    }

    /* 校准会改变后续 IMU 数据的零偏/比例尺，退出校准后需要重新对齐名义状态。 */
    eskf_reset(&app->eskf);
    app->eskf_active = false;
}

static bool app_imu_get_mag_for_attitude(app_imu_t *app,
                                         uint32_t now_ms,
                                         vector3f_t *mag_body_ut)
{
#if APP_IMU_MAHONY_9AXIS_ENABLED
    app_mag_fusion_sample_t mag;
    uint32_t age_ms;
    float norm2;
    bool snapshot_ready;

    if (app == NULL || mag_body_ut == NULL) {
        return false;
    }

    snapshot_ready = app_mag_fusion_get_snapshot(&mag);
    age_ms = (mag.timestamp_ms == 0U) ? 0U : (now_ms - mag.timestamp_ms);
    app->last_mag_age_ms = age_ms;

    if (!snapshot_ready || !mag.valid) {
        app->mag_missing++;
        app->last_mag_used = false;
        return false;
    }

    if (age_ms > APP_IMU_MAG_MAX_AGE_MS) {
        app->mag_stale++;
        app->last_mag_used = false;
        return false;
    }

    norm2 = mag.body_ut.x * mag.body_ut.x +
            mag.body_ut.y * mag.body_ut.y +
            mag.body_ut.z * mag.body_ut.z;
    if (norm2 < 1.0e-6f) {
        app->mag_missing++;
        app->last_mag_used = false;
        return false;
    }

    /*
     * 到这里的磁场已经由 defaultTask 完成校准和安装旋转，且通过 seqlock
     * 保证三轴与时间戳一致。imuThread 可以直接作为 Mahony 9 轴观测使用。
     */
    *mag_body_ut = mag.body_ut;
    app->mag_used++;
    app->last_mag_used = true;
    return true;
#else
    (void)app;
    (void)now_ms;
    (void)mag_body_ut;
    return false;
#endif
}

/* ============================================================
 * 公共 API
 * ============================================================ */

void app_imu_init(app_imu_t *app)
{
    if (app == NULL) {
        return;
    }

    app->imu_dev = app_imu_get_device();
    app->ok = (app->imu_dev != NULL);
    app->tick_count = 0;
    app->last_print_ms = 0;
    app->read_ok = 0;
    app->read_nodata = 0;
    app->read_err = 0;
    app->mag_used = 0;
    app->mag_stale = 0;
    app->mag_missing = 0;
    app->last_mag_age_ms = 0;
    app->last_mag_used = false;
    eskf_init(&app->eskf, NULL);
    app->eskf_active = false;

#if APP_IMU_CAL_ENABLED
    /* 初始化校准管理器 */
    app_imu_cal_init(&app->cal, (imu_dev_t*)app->imu_dev);
#endif
    /* 设置IMU日志等级 */
    mw_log_set_module_level(TAG, MW_LOG_INF);
    mw_log_set_module_level("ESKF", MW_LOG_INF);
    if (app->ok) {
        const char *name = mw_imu_get_type_name(app->imu_dev);
        MW_LOG_I(TAG, "init OK, type=%s, period=%dms (%dHz)",
                 name ? name : "unknown",
                 APP_IMU_PERIOD_MS, 1000 / APP_IMU_PERIOD_MS);
    } else {
        MW_LOG_E(TAG, "init FAIL: device not ready");
    }
}

void app_imu_update(app_imu_t *app)
{
    /* 旧接口保留：线程接管后这里不再做事
     * 监控打印已由线程内 1Hz 节流完成
     */
    (void)app;
}

void app_imu_print_once(app_imu_t *app)
{
    if (app == NULL || !app->ok) {
        return;
    }

    imu_data_t raw;
    app_ret_t rc = mw_imu_read(app->imu_dev, &raw);
    if (rc == APP_NO_DATA) {
        /* FIFO 暂无新样本：正常，不打印 */
        return;
    }
    if (rc != APP_OK) {
        MW_LOG_W(TAG, "read err (SPI/header)");
        return;
    }

    float gx = (float)raw.gyro_x * APP_IMU_GYRO_FS_DPS / 32768.0f;
    float gy = (float)raw.gyro_y * APP_IMU_GYRO_FS_DPS / 32768.0f;
    float gz = (float)raw.gyro_z * APP_IMU_GYRO_FS_DPS / 32768.0f;
    float ax = (float)raw.accel_x * APP_IMU_ACCEL_FS_G / 32768.0f;
    float ay = (float)raw.accel_y * APP_IMU_ACCEL_FS_G / 32768.0f;
    float az = (float)raw.accel_z * APP_IMU_ACCEL_FS_G / 32768.0f;
    float t = imu_temp_raw_to_c_icm(raw.temp);

    /* 姿态（度）*/
    float roll_d = 0, pitch_d = 0, yaw_d = 0;
    mw_attitude_get_euler_deg(&roll_d, &pitch_d, &yaw_d);

    MW_LOG_D(TAG,
             "t=%lu G(%6.1f,%6.1f,%6.1f)dps"
             " A(%5.2f,%5.2f,%5.2f)g T=%5.1fC"
             " | R=%6.1f P=%6.1f Y=%6.1f deg",
             (unsigned long)raw.timestamp_ms,
             gx, gy, gz, ax, ay, az, t,
             roll_d, pitch_d, yaw_d);
}

void app_imu_on_button_down(app_imu_t *app, uint32_t now_ms)
{
    if (app == NULL) {
        return;
    }
#if APP_IMU_CAL_ENABLED
    app_imu_cal_on_button_down(&app->cal, now_ms);
#endif
}

void app_imu_on_button_up(app_imu_t *app, uint32_t now_ms)
{
    if (app == NULL) {
        return;
    }
#if APP_IMU_CAL_ENABLED
    app_imu_cal_on_button_up(&app->cal, now_ms);
#endif
}

void app_imu_start_calibration(app_imu_t *app, uint32_t now_ms)
{
    if (app == NULL) {
        return;
    }
#if APP_IMU_CAL_ENABLED
    app_imu_cal_start(&app->cal, now_ms);
#endif
}

app_imu_t *app_imu_get_context(void)
{
    /* s_app 是线程私有静态变量，外部访问需要线程间共享
     * 这里使用一个全局指针，在 thread entry 初始化时设置
     */
    extern app_imu_t *app_imu_get_instance(void);
    return app_imu_get_instance();
}

/* 内部函数：获取 IMU 线程中的 app_imu_t 实例指针
 * 由 app_imu_thread_entry 在初始化时设置。
 */
static app_imu_t *s_app_instance_ptr = NULL;

app_imu_t *app_imu_get_instance(void)
{
    return s_app_instance_ptr;
}

/* ============================================================
 * 250Hz 线程入口
 * ============================================================ */

void app_imu_thread_entry(void *arg)
{
    (void)arg;

    static app_imu_t s_app;  /* 线程私有上下文（仅本线程访问）*/

    s_app_instance_ptr = &s_app;
    app_imu_init(&s_app);

    if (!s_app.ok) {
        MW_LOG_E(TAG, "IMU not ready, task exiting...");
        for (;;) {
            mw_os_delay_ms(1000);
        }
    }

    /* 局部 "上次成功读" 时间戳用于打印与统计
     * dt 直接用固定 4ms：因为用绝对节拍，调度漂移 << 1ms
     */
    uint32_t last_wake_ms = 0;
    const float dt_s = (float)APP_IMU_PERIOD_MS / 1000.0f;

    imu_data_t last_raw;
    memset(&last_raw, 0, sizeof(last_raw));

    MW_LOG_I(TAG, "thread running (dt=%.3f s)", dt_s);

    for (;;) {
        uint32_t now_ms = mw_time_get_ms();

        imu_data_t raw;
        app_ret_t  read_rc = mw_imu_read(s_app.imu_dev, &raw);

        if (read_rc == APP_OK) {
            s_app.read_ok++;
            last_raw = raw;

#if APP_IMU_CAL_ENABLED
            /* 转换为物理单位用于校准 */
            vector3f_t gyro_raw, accel_raw;
            gyro_raw.x = imu_gyro_raw_to_dps(raw.gyro_x, APP_IMU_GYRO_FS_DPS);
            gyro_raw.y = imu_gyro_raw_to_dps(raw.gyro_y, APP_IMU_GYRO_FS_DPS);
            gyro_raw.z = imu_gyro_raw_to_dps(raw.gyro_z, APP_IMU_GYRO_FS_DPS);
            accel_raw.x = imu_accel_raw_to_g(raw.accel_x, APP_IMU_ACCEL_FS_G);
            accel_raw.y = imu_accel_raw_to_g(raw.accel_y, APP_IMU_ACCEL_FS_G);
            accel_raw.z = imu_accel_raw_to_g(raw.accel_z, APP_IMU_ACCEL_FS_G);

            /* 更新校准状态机 */
            app_imu_cal_update(&s_app.cal, &gyro_raw, &accel_raw, now_ms, dt_s);

            /* 检查是否在校准模式 */
            imu_cal_state_t cal_state = app_imu_cal_get_state(&s_app.cal);

            if (cal_state == IMU_CAL_STATE_IDLE) {
                /* 不在校准，正常姿态解算，先应用校准参数 */
                const app_imu_calib_t *calib = app_imu_param_get();
                vector3f_t gyro_cal, accel_cal;

                app_imu_apply_calibration(calib, &raw, &gyro_cal, &accel_cal);

                /* 校准在 IMU 物理坐标系中完成；姿态解算前再旋转到机体系。 */
                mw_rotation_t rotation = mw_attitude_get_rotation();
                vector3_rotate(&gyro_cal, rotation);
                vector3_rotate(&accel_cal, rotation);

                vector3f_t mag_body_ut;
                if (app_imu_get_mag_for_attitude(&s_app, now_ms, &mag_body_ut)) {
                    mw_attitude_update9(gyro_cal.x * MW_DEG2RAD,
                                        gyro_cal.y * MW_DEG2RAD,
                                        gyro_cal.z * MW_DEG2RAD,
                                        accel_cal.x, accel_cal.y, accel_cal.z,
                                        mag_body_ut.x, mag_body_ut.y, mag_body_ut.z,
                                        dt_s);
                } else {
                    mw_attitude_update(gyro_cal.x * MW_DEG2RAD,
                                       gyro_cal.y * MW_DEG2RAD,
                                       gyro_cal.z * MW_DEG2RAD,
                                       accel_cal.x, accel_cal.y, accel_cal.z,
                                       dt_s);
                }

                /* ESKF 复用同一份已校准、已旋转 IMU 数据，保持与姿态解算输入一致。 */
                app_imu_eskf_predict(&s_app, &gyro_cal, &accel_cal, dt_s);
            } else {
                app_imu_eskf_pause(&s_app);

                /* 在校准模式，不更新姿态解算，只打印校准信息 */
                if ((now_ms - s_app.last_print_ms) >= 200) { /* 5Hz */
                    const char *msg = app_imu_cal_get_message(&s_app.cal);
                    float prog = app_imu_cal_get_progress(&s_app.cal);
                    MW_LOG_I(TAG, "CAL: %s (%.0f%%)", msg, prog * 100.0f);
                    s_app.last_print_ms = now_ms;
                }
            }
#else
            /* 无校准，直接更新姿态 */
            mw_attitude_update_raw(raw.gyro_x, raw.gyro_y, raw.gyro_z,
                                   raw.accel_x, raw.accel_y, raw.accel_z,
                                   APP_IMU_GYRO_FS_DPS, APP_IMU_ACCEL_FS_G,
                                   dt_s);
#endif
        } else if (read_rc == APP_NO_DATA) {
            /* FIFO 本拍无新样本：正常现象（ODR 与循环节拍的相位抖动，
             * 或日志/调度造成的追赶式连读）。不推进姿态解算（避免重复积分
             * 同一帧），仅计数，复用 last_raw 用于打印。 */
            s_app.read_nodata++;
        } else {
            /* 真实错误：SPI 通信失败 / FIFO 包头损坏（已触发 flush）*/
            s_app.read_err++;
        }

        s_app.tick_count++;

        /* 1Hz 监控打印
         * 在校准模式时由上面处理打印
         */
#if APP_IMU_CAL_ENABLED
        imu_cal_state_t cur_cal_state = app_imu_cal_get_state(&s_app.cal);
        bool in_cal_mode = (cur_cal_state != IMU_CAL_STATE_IDLE);
#else
        bool in_cal_mode = false;
#endif

        if (!in_cal_mode && (now_ms - s_app.last_print_ms) >= APP_IMU_PRINT_PERIOD_MS) {
            float roll_d = 0, pitch_d = 0, yaw_d = 0;
            mw_attitude_get_euler_deg(&roll_d, &pitch_d, &yaw_d);
            
            // float gx = (float)last_raw.gyro_x * APP_IMU_GYRO_FS_DPS / 32768.0f;
            // float gy = (float)last_raw.gyro_y * APP_IMU_GYRO_FS_DPS / 32768.0f;
            // float gz = (float)last_raw.gyro_z * APP_IMU_GYRO_FS_DPS / 32768.0f;
            // float ax = (float)last_raw.accel_x * APP_IMU_ACCEL_FS_G / 32768.0f;
            // float ay = (float)last_raw.accel_y * APP_IMU_ACCEL_FS_G / 32768.0f;
            // float az = (float)last_raw.accel_z * APP_IMU_ACCEL_FS_G / 32768.0f;
            float t = imu_temp_raw_to_c_icm(last_raw.temp);

            /* 不在校准，正常姿态解算，先应用校准参数 */
            const app_imu_calib_t *calib = app_imu_param_get();
            vector3f_t gyro_cal, accel_cal;

            app_imu_apply_calibration(calib, &last_raw, &gyro_cal, &accel_cal);

            /* 校准在 IMU 物理坐标系中完成；姿态解算前再旋转到机体系。 */
            mw_rotation_t rotation = mw_attitude_get_rotation();
            vector3_rotate(&gyro_cal, rotation);
            vector3_rotate(&accel_cal, rotation);
                
            MW_LOG_D(TAG,
                     "t=%lu G(%6.1f,%6.1f,%6.1f)dps"
                     " A(%5.2f,%5.2f,%5.2f)g T=%5.1fC"
                     " | R=%6.1f P=%6.1f Y=%6.1f deg"
                     " | ok=%lu nd=%lu err=%lu"
                     " | mag9=%u age=%lums used=%lu stale=%lu miss=%lu",
                     (unsigned long)last_raw.timestamp_ms,
                     gyro_cal.x, gyro_cal.y, gyro_cal.z, accel_cal.x, accel_cal.y, accel_cal.z, t,
                     roll_d, pitch_d, yaw_d,
                     (unsigned long)s_app.read_ok,
                     (unsigned long)s_app.read_nodata,
                     (unsigned long)s_app.read_err,
                     (unsigned)(s_app.last_mag_used ? 1U : 0U),
                     (unsigned long)s_app.last_mag_age_ms,
                     (unsigned long)s_app.mag_used,
                     (unsigned long)s_app.mag_stale,
                     (unsigned long)s_app.mag_missing);

            app_imu_eskf_print(&s_app);
            s_app.last_print_ms = now_ms;
        }

        /* 4ms 绝对节拍 */
        mw_os_delay_until_ms(&last_wake_ms, APP_IMU_PERIOD_MS);
    }
}

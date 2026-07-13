/**
 * @file app_mag_monitor.c
 * @brief 磁力计数据打印应用实现
 */
#include "app_mag_monitor.h"

#include "app_mag_cal.h"
#include "app_mag_fusion.h"
#include "app_mag_param.h"
#include "debug.h"

#include <math.h>

#define TAG "MAG"

#define APP_MAG_READ_PERIOD_MS     20U
#define APP_MAG_PRINT_PERIOD_MS  1000U
#define APP_MAG_PI               3.14159265358979323846f

static float app_mag_monitor_heading_flat_deg(float x, float y)
{
    float heading_rad;
    float heading_deg;

    if (fabsf(x) < 1.0e-6f && fabsf(y) < 1.0e-6f) {
        return 0.0f;
    }

    /*
     * 当前只用于磁力计平放时的快速验证：
     * - X/Y 来自水平面磁场投影，未做 roll/pitch 倾斜补偿；
     * - 未扣当地磁偏角，输出为磁北航向；
     * - 采用机体系常用约定：X 指前、Y 指右，atan2(Y, X) 后归一到 0~360 deg。
     */
    heading_rad = atan2f(y, x);
    heading_deg = heading_rad * (180.0f / APP_MAG_PI);
    if (heading_deg < 0.0f) {
        heading_deg += 360.0f;
    }
    return heading_deg;
}

static float app_mag_monitor_heading_tilt_deg(const vector3f_t *mag_body,
                                              float roll_rad,
                                              float pitch_rad)
{
    float sr;
    float cr;
    float sp;
    float cp;
    float x_level;
    float y_level;

    if (mag_body == NULL) {
        return 0.0f;
    }

    sr = sinf(roll_rad);
    cr = cosf(roll_rad);
    sp = sinf(pitch_rad);
    cp = cosf(pitch_rad);

    /*
     * 倾斜补偿只使用 Mahony 的 roll/pitch，不使用 yaw：
     *   1. 磁力计已经通过 app_mag_apply_calibration() 转到机体系；
     *   2. 对机体系磁场先去掉横滚，再去掉俯仰，相当于只把磁场投影到水平面；
     *   3. 在水平面上继续使用 atan2(Y, X) 得到磁北航向。
     *
     * 按当前欧拉角约定，去倾斜可写成：
     *   m_level = Ry(pitch) * Rx(roll) * m_body
     * 展开后只需要水平 X/Y：
     *   x_level = mx*cos(pitch) + (my*sin(roll) + mz*cos(roll))*sin(pitch)
     *   y_level = my*cos(roll) - mz*sin(roll)
     */
    x_level = mag_body->x * cp + (mag_body->y * sr + mag_body->z * cr) * sp;
    y_level = mag_body->y * cr - mag_body->z * sr;

    return app_mag_monitor_heading_flat_deg(x_level, y_level);
}

/*
 * 当前监控 APP 有两个节拍：
 * - 20ms 读取磁力计并发布 app_mag_fusion 快照，用于 Mahony 9 轴融合；
 * - 1000ms 打印一次日志，避免调试输出影响 defaultTask 周期。
 */

void app_mag_monitor_init(app_mag_monitor_t *mon)
{
    if (mon == NULL) {
        return;
    }

    mon->mag = mw_get_mag();
    mon->last_read_ms = (uint32_t)mw_time_get_ms();
    mon->last_print_ms = mon->last_read_ms;
    mon->read_ok = 0U;
    mon->read_nodata = 0U;
    mon->read_err = 0U;
    mon->has_data = 0U;
    mon->initialized = 1U;
    app_mag_fusion_init();

    if (mon->mag == NULL) {
        app_mag_fusion_invalidate((uint32_t)mw_time_get_ms());
        MW_LOG_E(TAG, "mag device not found");
        return;
    }

    MW_LOG_I(TAG, "monitor start: %s", mw_mag_get_type_name(mon->mag));
}

static void app_mag_monitor_print(app_mag_monitor_t *mon)
{
    vector3f_t cal_ut;
    const app_mag_calib_t *calib;
    float raw_heading_deg;
    float body_heading_deg;
    float tilt_heading_deg;
    float roll_rad = 0.0f;
    float pitch_rad = 0.0f;
    mw_attitude_snapshot_t att;
    bool attitude_ready;

    if (mon->has_data == 0U) {
        /* 上电早期或 DRDY 未到来时可能还没有有效样本，仍打印计数便于判断状态。 */
        MW_LOG_I(TAG,
                 "ok=%lu nd=%lu err=%lu data=-",
                 (unsigned long)mon->read_ok,
                 (unsigned long)mon->read_nodata,
                 (unsigned long)mon->read_err);
        return;
    }

    calib = app_mag_param_get();
    app_mag_apply_calibration(calib, &mon->last_data, &cal_ut);
    raw_heading_deg = app_mag_monitor_heading_flat_deg(mon->last_data.x_ut,
                                                       mon->last_data.y_ut);
    body_heading_deg = app_mag_monitor_heading_flat_deg(cal_ut.x, cal_ut.y);
    /*
     * 磁力计监控运行在 defaultTask，Mahony 姿态由 imuThread 更新。
     * 这里不能分别调用 roll/pitch getter，否则可能刚读完 roll，IMU 线程又更新了
     * pitch，导致倾斜补偿使用“半新半旧”的姿态。一次性读取 snapshot 可以保证
     * roll/pitch 来自同一帧 Mahony 输出。
     */
    attitude_ready = mw_attitude_get_snapshot(&att);
    if (attitude_ready) {
        roll_rad = att.roll;
        pitch_rad = att.pitch;
        tilt_heading_deg = app_mag_monitor_heading_tilt_deg(&cal_ut, roll_rad, pitch_rad);
    } else {
        tilt_heading_deg = body_heading_deg;
    }

    MW_LOG_I(TAG,
             "ok=%lu nd=%lu err=%lu raw=(%d,%d,%d) uT=(%.2f,%.2f,%.2f)"
             " head_raw=%.1fdeg body=(%.2f,%.2f,%.2f)"
             " head_body=%.1fdeg head_tilt=%.1fdeg att=%u rp=(%.1f,%.1f)deg"
             " rot=%s valid=%lu T=%.1fC st=0x%02X",
             (unsigned long)mon->read_ok,
             (unsigned long)mon->read_nodata,
             (unsigned long)mon->read_err,
             mon->last_data.raw_x,
             mon->last_data.raw_y,
             mon->last_data.raw_z,
             (double)mon->last_data.x_ut,
             (double)mon->last_data.y_ut,
             (double)mon->last_data.z_ut,
             (double)raw_heading_deg,
             (double)cal_ut.x,
             (double)cal_ut.y,
             (double)cal_ut.z,
             (double)body_heading_deg,
             (double)tilt_heading_deg,
             (unsigned)(attitude_ready ? 1U : 0U),
             (double)(roll_rad * (180.0f / APP_MAG_PI)),
             (double)(pitch_rad * (180.0f / APP_MAG_PI)),
             mw_rotation_name(mw_mag_get_rotation()),
             calib != NULL ? (unsigned long)calib->valid : 0UL,
             (double)mon->last_data.temp_c,
             mon->last_data.status);
}

void app_mag_monitor_update(app_mag_monitor_t *mon)
{
    uint32_t now_ms;
    mag_data_t data;
    app_ret_t ret;
    const app_mag_calib_t *calib;
    vector3f_t body_ut;

    if (mon == NULL || mon->initialized == 0U || mon->mag == NULL) {
        return;
    }

    now_ms = (uint32_t)mw_time_get_ms();

    if ((now_ms - mon->last_read_ms) >= APP_MAG_READ_PERIOD_MS) {
        mon->last_read_ms = now_ms;

        /*
         * 读取频率和打印频率分离：
         * - 20ms 读取用于给 Mahony 9 轴融合提供较新的磁场；
         * - 1Hz 打印只用于观察，不限制融合输入频率。
         */
        ret = mw_mag_read(mon->mag, &data);
        if (ret == APP_OK) {
            mon->last_data = data;
            mon->has_data = 1U;
            mon->read_ok++;

            /*
             * 融合快照发布的是“已校准 + 已旋转到机体系”的磁场。
             * imuThread 只消费该快照，不接触 I2C 和 Flash 参数，避免跨线程读到
             * 参数半更新或在高优先级线程里阻塞总线。
             */
            calib = app_mag_param_get();
            app_mag_apply_calibration(calib, &data, &body_ut);
            app_mag_fusion_publish(&body_ut, data.timestamp_ms);
        } else if (ret == APP_NO_DATA) {
            mon->read_nodata++;
        } else {
            mon->read_err++;
        }
    }

    if ((now_ms - mon->last_print_ms) >= APP_MAG_PRINT_PERIOD_MS) {
        mon->last_print_ms = now_ms;
        app_mag_monitor_print(mon);
    }
}

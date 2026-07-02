/**
 * @file app_imu_cal.h
 * @brief APP层IMU校准管理
 * @details
 *  - 统一管理陀螺仪校准和加速度计六面校准
 *  - 通过按键长按触发
 *  - 自动保存校准结果到Flash
 *
 * @par 校准流程：
 *  1. 长按按键3秒进入校准模式
 *  2. 首先进行陀螺仪校准（保持静止）
 *  3. 然后进行加速度计六面校准（按提示放置6个面）
 *  4. 每个面再次短按按键确认
 *  5. 校准成功后自动保存到Flash
 */
#ifndef APP_IMU_CAL_H
#define APP_IMU_CAL_H

#include "app.h"
#include "imu_dev.h"
#include "accel_calibrator.h"
#include "gyro_calibrator.h"
#include "app_imu_param.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 配置常量
 * ============================================================ */

#define IMU_CAL_LONG_PRESS_MS       3000    /* 长按3秒触发校准 */
#define IMU_CAL_ACCEL_SAMPLES       6       /* 加速度计采样面数 */
#define IMU_CAL_ACCEL_TIME          0.5f    /* 每面采样时间（秒）*/

/* ============================================================
 * 校准状态枚举
 * ============================================================ */

typedef enum {
    IMU_CAL_STATE_IDLE = 0,            /* 空闲 */
    IMU_CAL_STATE_WAIT_TRIGGER,        /* 等待长按触发 */
    IMU_CAL_STATE_GYRO,                /* 陀螺仪校准中 */
    IMU_CAL_STATE_ACCEL_WAIT_ORIENT,   /* 等待放置到正确位置 */
    IMU_CAL_STATE_ACCEL_SAMPLING,      /* 加速度计采样中 */
    IMU_CAL_STATE_SAVING,              /* 保存中 */
    IMU_CAL_STATE_SUCCESS,             /* 成功 */
    IMU_CAL_STATE_FAILED               /* 失败 */
} imu_cal_state_t;

/* ============================================================
 * 校准管理器结构
 * ============================================================ */

typedef struct {
    /* 状态 */
    imu_cal_state_t state;
    uint32_t state_start_ms;

    /* 外部输入事件 */
    bool button_clicked;

    /* 校准器 */
    gyro_calibrator_t gyro_cal;
    accel_calibrator_t accel_cal;

    /* 当前面索引 */
    uint8_t current_face;

    /* 结果暂存 */
    vector3f_t gyro_offset;
    vector3f_t accel_offset;
    vector3f_t accel_scale;
    vector3f_t accel_cross;

    /* IMU设备 */
    imu_dev_t *imu_dev;
} app_imu_cal_t;

/* ============================================================
 * 公共API
 * ============================================================ */

/**
 * @brief 初始化校准管理器
 * @param cal 校准管理器实例
 * @param imu_dev IMU设备指针
 */
void app_imu_cal_init(app_imu_cal_t *cal, imu_dev_t *imu_dev);

/**
 * @brief 周期性更新（在IMU线程中调用）
 * @param cal 校准管理器实例
 * @param gyro_raw 原始陀螺仪数据（度/秒）
 * @param accel_raw 原始加速度数据（g）
 * @param now_ms 当前时间（毫秒）
 * @param dt 时间增量（秒）
 */
void app_imu_cal_update(app_imu_cal_t *cal,
                        const vector3f_t *gyro_raw,
                        const vector3f_t *accel_raw,
                        uint32_t now_ms,
                        float dt);

/**
 * @brief 通知按键按下
 * @deprecated 校准触发应由 app_key 根据按键事件调用 app_imu_start_calibration()；
 *             该接口保留用于兼容旧调用。
 * @param cal 校准管理器实例
 * @param now_ms 当前时间（毫秒）
 */
void app_imu_cal_on_button_down(app_imu_cal_t *cal, uint32_t now_ms);

/**
 * @brief 通知短按确认
 * @param cal 校准管理器实例
 * @param now_ms 当前时间（毫秒）
 */
void app_imu_cal_on_button_up(app_imu_cal_t *cal, uint32_t now_ms);

/**
 * @brief 获取当前校准状态
 * @param cal 校准管理器实例
 */
imu_cal_state_t app_imu_cal_get_state(const app_imu_cal_t *cal);

/**
 * @brief 获取当前需要显示的提示信息
 * @param cal 校准管理器实例
 * @return 静态字符串
 */
const char *app_imu_cal_get_message(const app_imu_cal_t *cal);

/**
 * @brief 获取进度（0-1）
 * @param cal 校准管理器实例
 */
float app_imu_cal_get_progress(const app_imu_cal_t *cal);

/**
 * @brief 手动开始校准（不通过按键）
 * @param cal 校准管理器实例
 * @param now_ms 当前时间（毫秒）
 */
void app_imu_cal_start(app_imu_cal_t *cal, uint32_t now_ms);

/**
 * @brief 取消校准
 * @param cal 校准管理器实例
 */
void app_imu_cal_cancel(app_imu_cal_t *cal);

/**
 * @brief 应用校准参数到原始数据
 * @param calib 校准参数
 * @param gyro_raw 原始陀螺仪（输入）
 * @param accel_raw 原始加速度（输入）
 * @param gyro_cal 校准后陀螺仪（输出）
 * @param accel_cal 校准后加速度（输出）
 */
void app_imu_apply_calibration(const app_imu_calib_t *calib,
                               const imu_data_t *raw,
                               vector3f_t *gyro_cal,
                               vector3f_t *accel_cal);

#ifdef __cplusplus
}
#endif

#endif /* APP_IMU_CAL_H */

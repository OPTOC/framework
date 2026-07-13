/**
 * @file app_imu.h
 * @brief APP 层 IMU 应用接口
 * @details
 *  - v2 改造：APP 启动一个独立 FreeRTOS 线程跑 IMU 读取 + Mahony 姿态解算
 *  - 线程周期 4ms（250Hz），高优先级
 *  - 平台无关：仅依赖中间件接口（mw_imu_* / mw_attitude_* / mw_os_task_* / mw_printf）
 *  - 兼容旧接口：保留 app_imu_init / app_imu_update（弱实现，方便 defaultTask
 *  - 不再调它）
 *
 * @par 启动方法：
 *  freertos.c 的 MX_FREERTOS_Init() 中：
 *  @code
 *      osThreadNew(app_imu_thread_entry, NULL, &imu_thread_attrs);
 *  @endcode
 *  属性（栈/优先级/名字）在 freertos.c 里定义
 *
 * @par 周期：
 *  IMU 250Hz = 4ms 一次，姿态解算用 dt = 4ms 喂 Mahony
 */
#ifndef APP_IMU_H
#define APP_IMU_H

#include "app.h"
#include "mw.h"
#include "imu_dev.h"      /* 显式依赖：APP 层直接使用 imu_data_t */
#include "eskf.h"         /* 中间层 ESKF 算法，当前仅接入 IMU 数据 */
#include "app_imu_cal.h"    /* IMU 校准 */
#include <stdbool.h>

/* ============================================================
 * 应用配置
 * ============================================================ */

#define APP_IMU_PERIOD_MS          4     /* 250Hz 姿态解算 */
#define APP_IMU_PRINT_PERIOD_MS    1000   /* 1Hz 监控打印（线程内自行节流）*/
#define APP_IMU_CAL_ENABLED       1      /* 启用 IMU 校准 */

#ifndef APP_IMU_MAHONY_9AXIS_ENABLED
#define APP_IMU_MAHONY_9AXIS_ENABLED  1   /* 有有效磁力计快照时启用 Mahony 9 轴修正 */
#endif

#ifndef APP_IMU_MAG_MAX_AGE_MS
#define APP_IMU_MAG_MAX_AGE_MS      120U /* 超过该时间未更新磁场则退回 6 轴，避免用陈旧 yaw 观测 */
#endif

/* ICM-42688-P 当前默认配置（与 icm42688.c 默认 cfg 对应）*/
#define APP_IMU_GYRO_FS_DPS        2000
#define APP_IMU_ACCEL_FS_G         16

/* ============================================================
 * 应用上下文
 * ============================================================ */

typedef struct {
    mw_imu_dev_t   imu_dev;         /* IMU 设备句柄 */
    bool           ok;              /* IMU 是否就绪 */
    /* 监控统计 */
    uint32_t       tick_count;      /* 循环计数 */
    uint32_t       last_print_ms;
    uint32_t       read_ok;         /* 成功读到新样本的次数 */
    uint32_t       read_nodata;     /* FIFO 本拍无新样本的次数（正常，非错误）*/
    uint32_t       read_err;        /* 真实错误次数（SPI 失败 / FIFO 包头损坏）*/
    uint32_t       mag_used;        /* 使用磁力计快照执行 9 轴更新的次数 */
    uint32_t       mag_stale;       /* 磁力计快照过期导致退回 6 轴的次数 */
    uint32_t       mag_missing;     /* 磁力计快照无效/未发布导致退回 6 轴的次数 */
    uint32_t       last_mag_age_ms; /* 最近一次融合检查时磁场快照年龄 */
    bool           last_mag_used;   /* 最近一次姿态更新是否走 9 轴 */

    /* 中间层 ESKF 算法实例，当前仅由校准/旋转后的 IMU 数据驱动。 */
    eskf_t         eskf;            /* 名义状态 + 15 维误差协方差 */
    bool           eskf_active;     /* 已用当前姿态完成初始对齐，可以开始预测 */

    /* IMU 校准 */
#if APP_IMU_CAL_ENABLED
    app_imu_cal_t  cal;
#endif
} app_imu_t;

/* ============================================================
 * 公共 API
 * ============================================================ */

/**
 * @brief 初始化 IMU 应用上下文
 * @details 准备设备句柄；不创建线程。线程由 freertos.c 创建
 */
void app_imu_init(app_imu_t *app);

/**
 * @brief 兼容旧版：周期打印（不再推荐使用，保留以减少回归）
 * @details 当前实现为空操作；监控打印已由线程内 1Hz 节流完成
 */
void app_imu_update(app_imu_t *app);

/**
 * @brief 立即打印一次 IMU 数据（可在 defaultTask 中调试用）
 */
void app_imu_print_once(app_imu_t *app);

/**
 * @brief IMU 线程入口（直接传给 osThreadNew）
 * @param arg 透传参数（未使用，传 NULL）
 *
 * @par 行为
 *  - 250Hz 绝对节拍（mw_os_delay_until_ms）
 *  - 每次循环：读最新 IMU 帧 -> 应用校准 -> 调 mw_attitude_update
 *  - 每 1 秒打印一次监控信息（1Hz 监控）
 *  - 永不返回
 */
void app_imu_thread_entry(void *arg);

/**
 * @brief 通知按键按下（用于触发 IMU 校准）
 * @param app IMU 应用实例
 * @param now_ms 当前时间（毫秒）
 */
void app_imu_on_button_down(app_imu_t *app, uint32_t now_ms);

/**
 * @brief 通知按键释放（用于触发 IMU 校准）
 * @param app IMU 应用实例
 * @param now_ms 当前时间（毫秒）
 */
void app_imu_on_button_up(app_imu_t *app, uint32_t now_ms);

/**
 * @brief 请求启动 IMU 校准
 * @param app IMU 应用实例
 * @param now_ms 当前时间（毫秒）
 */
void app_imu_start_calibration(app_imu_t *app, uint32_t now_ms);

/**
 * @brief 获取当前 IMU 上下文（用于按键回调等场景）
 * @return IMU 上下文指针（如果 IMU 线程尚未运行则返回 NULL）
 */
app_imu_t *app_imu_get_context(void);

#endif /* APP_IMU_H */

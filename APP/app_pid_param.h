/**
 * @file app_pid_param.h
 * @brief APP - PID 增益参数 (示例：演示如何添加新的 Flash 参数 group)
 *
 * @par 用途
 *  这是"添加新参数 group"的范例代码。实际工程里可以照搬 4 步：
 *
 *  1. **定义结构** —— 用一个 plain struct 描述要持久化的数据；
 *  2. **写默认值** —— 一个无依赖的回调函数填默认值；
 *  3. **声明 group** —— 静态 mw_param_group_t 描述符；
 *  4. **集中注册** —— 在 app_param_init_and_load() 中调用 app_xxx_param_register()。
 *
 *  注册之后，业务代码读写 s_gains 即可；mw_param_save_all() 时数据会一并写入 Flash。
 *
 * @par 与 IMU 校准 group 的对比
 *  - IMU 校准（app_imu_param）：18 个 float，由标定流程写入。
 *  - PID 增益（本模块）：9 个 float，由调参 / 地面站修改。
 *  二者都走相同的 mw_param_* API，互不影响。
 *
 * @par group_id 分配
 *  本示例使用 MW_PARAM_GROUP_PID = 0x0002。在 Middleware/storage/param.h 中
 *  的 mw_param_group_id_t 枚举里集中分配，避免冲突。
 */
#ifndef APP_PID_PARAM_H
#define APP_PID_PARAM_H

#include "app.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * PID 增益结构（持久化布局）
 * ============================================================ */

/**
 * @brief 三轴 PID 增益（roll / pitch / yaw）
 */
typedef struct {
    /* Roll 轴 */
    float roll_kp;
    float roll_ki;
    float roll_kd;
    /* Pitch 轴 */
    float pitch_kp;
    float pitch_ki;
    float pitch_kd;
    /* Yaw 轴 */
    float yaw_kp;
    float yaw_ki;
    float yaw_kd;
} app_pid_gains_t;

/**
 * @brief 结构版本（增减字段时 +1）
 */
#define APP_PID_GAINS_VERSION   1

/* ============================================================
 * API
 * ============================================================ */

/**
 * @brief 注册 PID 增益参数 group
 */
int app_pid_param_register(void);

/**
 * @brief 获取当前 PID 增益（只读）
 */
const app_pid_gains_t *app_pid_param_get(void);

/**
 * @brief 获取可写 PID 增益（修改后调 mw_param_save_all 持久化）
 */
app_pid_gains_t *app_pid_param_get_mut(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_PID_PARAM_H */

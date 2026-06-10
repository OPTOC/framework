/**
 * @file app_pid_param.c
 * @brief APP - PID 增益参数实现（添加新参数 group 的示例）
 * @details 见 app_pid_param.h 顶部说明。
 */
#include "app_pid_param.h"
#include "mw.h"
#include "debug.h"
#include <string.h>

#define TAG "PID.PARAM"

/* ============================================================
 * RAM 存储
 * ============================================================ */

static app_pid_gains_t s_gains;

/* ============================================================
 * 默认值（写一组保守、不会一上电就炸机的初值）
 * ============================================================ */

static void pid_load_default(void *data)
{
    app_pid_gains_t *g = (app_pid_gains_t *)data;
    memset(g, 0, sizeof(*g));
    g->roll_kp  = 1.0f;  g->roll_ki  = 0.05f; g->roll_kd  = 0.02f;
    g->pitch_kp = 1.0f;  g->pitch_ki = 0.05f; g->pitch_kd = 0.02f;
    g->yaw_kp   = 2.0f;  g->yaw_ki   = 0.10f; g->yaw_kd   = 0.00f;
}

/* ============================================================
 * Group 描述符
 * ============================================================ */

static const mw_param_group_t s_gains_group = {
    .group_id        = MW_PARAM_GROUP_PID,
    .version         = APP_PID_GAINS_VERSION,
    .data            = &s_gains,
    .data_size       = sizeof(s_gains),
    .on_load_default = pid_load_default,
    .name            = "PID_GAINS",
};

/* ============================================================
 * API
 * ============================================================ */

int app_pid_param_register(void)
{
    int r = mw_param_register(&s_gains_group);
    if (r != MW_PARAM_OK) {
        MW_LOG_E(TAG, "register fail (%d)", r);
    }
    pid_load_default(&s_gains);  /* 防御默认值 */
    return r;
}

const app_pid_gains_t *app_pid_param_get(void)
{
    return &s_gains;
}

app_pid_gains_t *app_pid_param_get_mut(void)
{
    return &s_gains;
}

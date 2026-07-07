/**
 * @file app_mag_param.h
 * @brief APP - 磁力计校准参数
 * @details
 *  - 参数由磁力计校准 APP 写入，由监控/融合等业务读取。
 *  - 当前校准模型为 hard-iron offset + diagonal scale。
 *  - offdiag 为软铁非对角项预留，默认 0，后续完整椭球拟合可直接扩展应用公式。
 */
#ifndef APP_MAG_PARAM_H
#define APP_MAG_PARAM_H

#include "app.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 磁力计校准参数持久化布局
 *
 * 参数本身属于磁力计物理坐标系。正常使用时先应用校准，再按 BSP_MAG_ROTATION
 * 旋转到机体系：
 * @verbatim
 *   v = raw_uT - offset_ut
 *   corrected_sensor = M * v
 *   corrected_body   = rotate(corrected_sensor, BSP_MAG_ROTATION)
 *
 *   M = | scale_x  offdiag_z offdiag_y |
 *       | offdiag_z scale_y  offdiag_x |
 *       | offdiag_y offdiag_x scale_z  |
 * @endverbatim
 *
 * 当前校准器只输出 offset_ut 和 scale，offdiag 保持 0。
 */
typedef struct {
    float offset_ut[3];      /* 硬铁偏置，单位 uT，应用时从 raw 中减去 */
    float scale[3];          /* 三轴比例尺，无量纲，默认 1 */
    float offdiag[3];        /* 软铁非对角项预留，无量纲，默认 0 */
    float radius_ut;         /* 拟合地磁半径，单位 uT */
    float fitness_ut;        /* RMS 残差，单位 uT */
    uint32_t valid;          /* 0=默认/未校准，1=校准结果有效 */
} app_mag_calib_t;

#define APP_MAG_CALIB_VERSION  1

int app_mag_param_register(void);
const app_mag_calib_t *app_mag_param_get(void);
app_mag_calib_t *app_mag_param_get_mut(void);
void app_mag_param_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MAG_PARAM_H */

/**
 * @file eskf_obs_mag.c
 * @brief ESKF 磁力计观测更新预留实现
 */
#include "eskf_obs_mag.h"

bool eskf_obs_mag_update_yaw(eskf_t *eskf,
                             const vector3f_t *mag_body_ut,
                             float noise_rad)
{
    /*
     * 当前磁力计仅完成驱动和数据打印验证，暂不参与 ESKF 融合。
     * 后续应先完成磁力计校准和磁场参考建模，再在这里实现 yaw 残差更新。
     */
    (void)eskf;
    (void)mag_body_ut;
    (void)noise_rad;
    return false;
}

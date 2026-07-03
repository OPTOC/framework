/**
 * @file eskf.c
 * @brief IMU-only ESKF 实现
 */
#include "eskf.h"
#include "attitude.h"

#include <math.h>
#include <string.h>

/* 默认噪声参数来自参考工程 eskf_config.h，保持量纲和数值口径一致。 */
#define ESKF_DEFAULT_ACCEL_NOISE_MPS2      (0.75e-3f * ESKF_GRAVITY_MSS)
#define ESKF_DEFAULT_GYRO_NOISE_RAD_S      (0.285f * MW_DEG2RAD)
#define ESKF_DEFAULT_ACCEL_BIAS_RW_MPS2    (0.75e-6f * ESKF_GRAVITY_MSS)
#define ESKF_DEFAULT_GYRO_BIAS_RW_RAD_S    (0.285e-3f * MW_DEG2RAD)
#define ESKF_DEFAULT_GRAVITY_NOISE_MPS2    1.0f
#define ESKF_DEFAULT_GRAVITY_GATE_MPS2     (0.1f * ESKF_GRAVITY_MSS)
#define ESKF_DEFAULT_GRAVITY_PERIOD_S      0.05f
#define ESKF_DEFAULT_GRAVITY_CHI_SQUARE    6.635f
#define ESKF_ACC_BIAS_LIMIT_MPS2           (0.02f * ESKF_GRAVITY_MSS)
#define ESKF_GYRO_BIAS_LIMIT_RAD_S         (5.0f * MW_DEG2RAD)
#define ESKF_ACC_BIAS_LEARN_GYR_LIM        3.0f
#define ESKF_ACC_BIAS_LEARN_ACC_LIM        25.0f

#define ESKF_P_POS_INIT                    0.1f
#define ESKF_P_VEL_INIT                    0.1f
#define ESKF_P_THETA_INIT                  0.1f
#define ESKF_P_ACC_BIAS_INIT               (100.0f * ESKF_DEFAULT_ACCEL_BIAS_RW_MPS2)
#define ESKF_P_GYRO_BIAS_INIT              (100.0f * ESKF_DEFAULT_GYRO_BIAS_RW_RAD_S)

static vector3f_t eskf_vec_add(vector3f_t a, vector3f_t b)
{
    return VEC3F(a.x + b.x, a.y + b.y, a.z + b.z);
}

static vector3f_t eskf_vec_sub(vector3f_t a, vector3f_t b)
{
    return VEC3F(a.x - b.x, a.y - b.y, a.z - b.z);
}

static vector3f_t eskf_vec_scale(vector3f_t v, float s)
{
    return VEC3F(v.x * s, v.y * s, v.z * s);
}

static float eskf_constrain_float(float v, float min_v, float max_v)
{
    if (v < min_v) {
        return min_v;
    }
    if (v > max_v) {
        return max_v;
    }
    return v;
}

static void eskf_quat_normalize(eskf_quat_t *q)
{
    float n2;
    float inv_n;

    if (q == NULL) {
        return;
    }

    n2 = q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z;
    if (n2 <= 0.0f || !isfinite(n2)) {
        q->w = 1.0f;
        q->x = 0.0f;
        q->y = 0.0f;
        q->z = 0.0f;
        return;
    }

    inv_n = 1.0f / sqrtf(n2);
    q->w *= inv_n;
    q->x *= inv_n;
    q->y *= inv_n;
    q->z *= inv_n;
}

static void eskf_quat_to_dcm(const eskf_quat_t *q, float dcm[3][3])
{
    const float q0 = q->w;
    const float q1 = q->x;
    const float q2 = q->y;
    const float q3 = q->z;

    /* 机体系 -> NED 导航系，公式与当前 Mahony 姿态服务保持一致。 */
    dcm[0][0] = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    dcm[0][1] = 2.0f * (q1 * q2 - q0 * q3);
    dcm[0][2] = 2.0f * (q1 * q3 + q0 * q2);

    dcm[1][0] = 2.0f * (q1 * q2 + q0 * q3);
    dcm[1][1] = 1.0f - 2.0f * (q1 * q1 + q3 * q3);
    dcm[1][2] = 2.0f * (q2 * q3 - q0 * q1);

    dcm[2][0] = 2.0f * (q1 * q3 - q0 * q2);
    dcm[2][1] = 2.0f * (q2 * q3 + q0 * q1);
    dcm[2][2] = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
}

static vector3f_t eskf_dcm_mul_vec(const float dcm[3][3], vector3f_t v)
{
    return VEC3F(dcm[0][0] * v.x + dcm[0][1] * v.y + dcm[0][2] * v.z,
                 dcm[1][0] * v.x + dcm[1][1] * v.y + dcm[1][2] * v.z,
                 dcm[2][0] * v.x + dcm[2][1] * v.y + dcm[2][2] * v.z);
}

static vector3f_t eskf_dcm_t_mul_vec(const float dcm[3][3], vector3f_t v)
{
    return VEC3F(dcm[0][0] * v.x + dcm[1][0] * v.y + dcm[2][0] * v.z,
                 dcm[0][1] * v.x + dcm[1][1] * v.y + dcm[2][1] * v.z,
                 dcm[0][2] * v.x + dcm[1][2] * v.y + dcm[2][2] * v.z);
}

static void eskf_quat_apply_delta(eskf_quat_t *q, vector3f_t delta_angle)
{
    eskf_quat_t dq;
    eskf_quat_t out;
    const float angle = vec3_norm(&delta_angle);
    float scale;

    if (angle > 1.0e-6f) {
        const float half_angle = 0.5f * angle;
        scale = sinf(half_angle) / angle;
        dq.w = cosf(half_angle);
        dq.x = delta_angle.x * scale;
        dq.y = delta_angle.y * scale;
        dq.z = delta_angle.z * scale;
    } else {
        dq.w = 1.0f;
        dq.x = 0.5f * delta_angle.x;
        dq.y = 0.5f * delta_angle.y;
        dq.z = 0.5f * delta_angle.z;
    }

    /* 右乘增量四元数：q(k+1) = q(k) * dq，和 Mahony 的积分方向一致。 */
    out.w = q->w * dq.w - q->x * dq.x - q->y * dq.y - q->z * dq.z;
    out.x = q->w * dq.x + q->x * dq.w + q->y * dq.z - q->z * dq.y;
    out.y = q->w * dq.y - q->x * dq.z + q->y * dq.w + q->z * dq.x;
    out.z = q->w * dq.z + q->x * dq.y - q->y * dq.x + q->z * dq.w;
    *q = out;
    eskf_quat_normalize(q);
}

static void eskf_reset_covariance(eskf_t *eskf)
{
    memset(eskf->p, 0, sizeof(eskf->p));

    for (uint8_t i = 0; i < 3U; i++) {
        eskf->p[ESKF_ERR_POS + i][ESKF_ERR_POS + i] = ESKF_P_POS_INIT;
        eskf->p[ESKF_ERR_VEL + i][ESKF_ERR_VEL + i] = ESKF_P_VEL_INIT;
        eskf->p[ESKF_ERR_THETA + i][ESKF_ERR_THETA + i] = ESKF_P_THETA_INIT;
        eskf->p[ESKF_ERR_ACC_BIAS + i][ESKF_ERR_ACC_BIAS + i] = ESKF_P_ACC_BIAS_INIT;
        eskf->p[ESKF_ERR_GYRO_BIAS + i][ESKF_ERR_GYRO_BIAS + i] = ESKF_P_GYRO_BIAS_INIT;
    }
}

static void eskf_set_default_config(eskf_config_t *cfg)
{
    cfg->accel_noise_mps2 = ESKF_DEFAULT_ACCEL_NOISE_MPS2;
    cfg->gyro_noise_rad_s = ESKF_DEFAULT_GYRO_NOISE_RAD_S;
    cfg->accel_bias_rw_mps2 = ESKF_DEFAULT_ACCEL_BIAS_RW_MPS2;
    cfg->gyro_bias_rw_rad_s = ESKF_DEFAULT_GYRO_BIAS_RW_RAD_S;
    cfg->gravity_noise_mps2 = ESKF_DEFAULT_GRAVITY_NOISE_MPS2;
    cfg->gravity_gate_mps2 = ESKF_DEFAULT_GRAVITY_GATE_MPS2;
    cfg->gravity_update_period_s = ESKF_DEFAULT_GRAVITY_PERIOD_S;
    cfg->gravity_chi_square = ESKF_DEFAULT_GRAVITY_CHI_SQUARE;
    cfg->accel_input_is_gravity = true;
}

void eskf_init(eskf_t *eskf, const eskf_config_t *cfg)
{
    if (eskf == NULL) {
        return;
    }

    memset(eskf, 0, sizeof(*eskf));
    eskf_set_default_config(&eskf->cfg);
    if (cfg != NULL) {
        eskf->cfg = *cfg;
    }

    eskf->state.quat_bn.w = 1.0f;
    eskf->state.quat_bn.x = 0.0f;
    eskf->state.quat_bn.y = 0.0f;
    eskf->state.quat_bn.z = 0.0f;
    eskf->state.initialized = true;
    eskf_reset_covariance(eskf);
}

void eskf_reset(eskf_t *eskf)
{
    eskf_config_t cfg;

    if (eskf == NULL) {
        return;
    }

    cfg = eskf->cfg;
    eskf_init(eskf, &cfg);
}

void eskf_set_quat(eskf_t *eskf, float w, float x, float y, float z)
{
    if (eskf == NULL) {
        return;
    }

    eskf->state.quat_bn.w = w;
    eskf->state.quat_bn.x = x;
    eskf->state.quat_bn.y = y;
    eskf->state.quat_bn.z = z;
    eskf_quat_normalize(&eskf->state.quat_bn);
}

static void eskf_build_transition(eskf_t *eskf,
                                  const float dcm[3][3],
                                  vector3f_t accel_body,
                                  vector3f_t gyro_body,
                                  float dt_s)
{
    float skew_acc[3][3];
    float skew_gyro[3][3];

    /* 15 维误差状态转移矩阵：
     * pos <- vel
     * vel <- attitude error + accel bias
     * attitude <- gyro bias + gyro cross coupling
     * bias 先按随机游走处理，状态转移保持单位阵。
     */
    memset(eskf->f, 0, sizeof(eskf->f));
    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        eskf->f[i][i] = 1.0f;
    }

    skew_acc[0][0] = 0.0f;           skew_acc[0][1] = -accel_body.z; skew_acc[0][2] = accel_body.y;
    skew_acc[1][0] = accel_body.z;   skew_acc[1][1] = 0.0f;          skew_acc[1][2] = -accel_body.x;
    skew_acc[2][0] = -accel_body.y;  skew_acc[2][1] = accel_body.x;  skew_acc[2][2] = 0.0f;

    skew_gyro[0][0] = 0.0f;          skew_gyro[0][1] = -gyro_body.z;  skew_gyro[0][2] = gyro_body.y;
    skew_gyro[1][0] = gyro_body.z;   skew_gyro[1][1] = 0.0f;          skew_gyro[1][2] = -gyro_body.x;
    skew_gyro[2][0] = -gyro_body.y;  skew_gyro[2][1] = gyro_body.x;   skew_gyro[2][2] = 0.0f;

    for (uint8_t i = 0; i < 3U; i++) {
        eskf->f[ESKF_ERR_POS + i][ESKF_ERR_VEL + i] = dt_s;
        eskf->f[ESKF_ERR_THETA + i][ESKF_ERR_GYRO_BIAS + i] = -dt_s;

        for (uint8_t j = 0; j < 3U; j++) {
            float r_skew_acc = 0.0f;
            for (uint8_t k = 0; k < 3U; k++) {
                r_skew_acc += dcm[i][k] * skew_acc[k][j];
            }

            eskf->f[ESKF_ERR_VEL + i][ESKF_ERR_THETA + j] = -r_skew_acc * dt_s;
            eskf->f[ESKF_ERR_VEL + i][ESKF_ERR_ACC_BIAS + j] = -dcm[i][j] * dt_s;
            eskf->f[ESKF_ERR_THETA + i][ESKF_ERR_THETA + j] -= skew_gyro[i][j] * dt_s;
        }
    }
}

static void eskf_predict_covariance(eskf_t *eskf, float dt_s)
{
    const float q_vel = eskf->cfg.accel_noise_mps2 * eskf->cfg.accel_noise_mps2 * dt_s;
    const float q_theta = eskf->cfg.gyro_noise_rad_s * eskf->cfg.gyro_noise_rad_s * dt_s;
    const float q_acc_bias = eskf->cfg.accel_bias_rw_mps2 * eskf->cfg.accel_bias_rw_mps2 * dt_s;
    const float q_gyro_bias = eskf->cfg.gyro_bias_rw_rad_s * eskf->cfg.gyro_bias_rw_rad_s * dt_s;

    /* P(k+1) = F * P(k) * F' + Q。这里矩阵固定 15x15，直接三重循环，
     * 避免引入参考工程的动态矩阵分配。
     */
    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            float sum = 0.0f;
            for (uint8_t k = 0; k < ESKF_ERR_STATE_SIZE; k++) {
                sum += eskf->f[i][k] * eskf->p[k][j];
            }
            eskf->fp[i][j] = sum;
        }
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            float sum = 0.0f;
            for (uint8_t k = 0; k < ESKF_ERR_STATE_SIZE; k++) {
                sum += eskf->fp[i][k] * eskf->f[j][k];
            }
            eskf->p_new[i][j] = sum;
        }
    }

    for (uint8_t i = 0; i < 3U; i++) {
        eskf->p_new[ESKF_ERR_VEL + i][ESKF_ERR_VEL + i] += q_vel;
        eskf->p_new[ESKF_ERR_THETA + i][ESKF_ERR_THETA + i] += q_theta;
        eskf->p_new[ESKF_ERR_ACC_BIAS + i][ESKF_ERR_ACC_BIAS + i] += q_acc_bias;
        eskf->p_new[ESKF_ERR_GYRO_BIAS + i][ESKF_ERR_GYRO_BIAS + i] += q_gyro_bias;
    }

    /* 数值上强制对称，避免长时间运行后 P 矩阵因为浮点误差偏离对称。 */
    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            eskf->p[i][j] = 0.5f * (eskf->p_new[i][j] + eskf->p_new[j][i]);
        }
    }
}

static void eskf_update_bias_inhibit(eskf_t *eskf,
                                     vector3f_t gyro_body,
                                     vector3f_t accel_body,
                                     const float dcm[3][3],
                                     float dt_s)
{
    float alpha = dt_s * 2.0f;
    float beta;
    bool manoeuvre_high;

    if (alpha > 1.0f) {
        alpha = 1.0f;
    } else if (alpha < 0.0f) {
        alpha = 0.0f;
    }
    beta = 1.0f - alpha;

    /* 参考工程在大机动时会抑制加计零偏学习，避免把真实运动误认为零偏。 */
    eskf->ang_rate_mag_filt = beta * eskf->ang_rate_mag_filt + alpha * vec3_norm(&gyro_body);
    eskf->accel_mag_filt = beta * eskf->accel_mag_filt + alpha * vec3_norm(&accel_body);
    manoeuvre_high = (eskf->ang_rate_mag_filt > ESKF_ACC_BIAS_LEARN_GYR_LIM) ||
                     (eskf->accel_mag_filt > ESKF_ACC_BIAS_LEARN_ACC_LIM);

    for (uint8_t i = 0; i < 3U; i++) {
        bool acc_bias_observable = fabsf(dcm[2][i]) > 0.966f; /* cos(15deg) */
        eskf->acc_bias_inhibit[i] = (!acc_bias_observable) || manoeuvre_high;
        eskf->gyro_bias_inhibit[i] = false;
    }
}

static void eskf_apply_inhibited_gain(eskf_t *eskf, float k_gain[ESKF_ERR_STATE_SIZE])
{
    for (uint8_t i = 0; i < 3U; i++) {
        if (eskf->acc_bias_inhibit[i]) {
            k_gain[ESKF_ERR_ACC_BIAS + i] = 0.0f;
        }
        if (eskf->gyro_bias_inhibit[i]) {
            k_gain[ESKF_ERR_GYRO_BIAS + i] = 0.0f;
        }
    }
}

static void eskf_feedback_state(eskf_t *eskf,
                                const float dx[ESKF_ERR_STATE_SIZE],
                                const float dcm[3][3])
{
    vector3f_t pos_err = VEC3F(dx[ESKF_ERR_POS + 0], dx[ESKF_ERR_POS + 1], dx[ESKF_ERR_POS + 2]);
    vector3f_t vel_err = VEC3F(dx[ESKF_ERR_VEL + 0], dx[ESKF_ERR_VEL + 1], dx[ESKF_ERR_VEL + 2]);
    vector3f_t theta_nav = VEC3F(dx[ESKF_ERR_THETA + 0], dx[ESKF_ERR_THETA + 1], dx[ESKF_ERR_THETA + 2]);
    /* Kalman 更新得到的姿态误差在导航系表达，反馈四元数前需转回机体系。 */
    vector3f_t theta_body = eskf_dcm_t_mul_vec(dcm, theta_nav);

    eskf->state.pos_ned_m = eskf_vec_add(eskf->state.pos_ned_m, pos_err);
    eskf->state.vel_ned_mps = eskf_vec_add(eskf->state.vel_ned_mps, vel_err);
    eskf_quat_apply_delta(&eskf->state.quat_bn, theta_body);

    for (uint8_t i = 0; i < 3U; i++) {
        float *acc_bias_axis = (&eskf->state.accel_bias_mps2.x) + i;
        float *gyro_bias_axis = (&eskf->state.gyro_bias_rad_s.x) + i;

        *acc_bias_axis += dx[ESKF_ERR_ACC_BIAS + i];
        *gyro_bias_axis += dx[ESKF_ERR_GYRO_BIAS + i];

        *acc_bias_axis = eskf_constrain_float(*acc_bias_axis,
                                              -ESKF_ACC_BIAS_LIMIT_MPS2,
                                              ESKF_ACC_BIAS_LIMIT_MPS2);
        *gyro_bias_axis = eskf_constrain_float(*gyro_bias_axis,
                                               -ESKF_GYRO_BIAS_LIMIT_RAD_S,
                                               ESKF_GYRO_BIAS_LIMIT_RAD_S);
    }
}

static void eskf_update_covariance_seq(eskf_t *eskf,
                                       const float h[ESKF_ERR_STATE_SIZE],
                                       const float k_gain[ESKF_ERR_STATE_SIZE],
                                       float r)
{
    /* Joseph 等价的序贯更新，移植自参考工程 ESKFUpdateP() 的固定数组版本。 */
    float pht[ESKF_ERR_STATE_SIZE];

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        float sum = 0.0f;
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            sum += eskf->p[i][j] * h[j];
        }
        pht[i] = sum;
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            eskf->p[i][j] = eskf->p[i][j] - k_gain[i] * pht[j];
        }
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        float sum = 0.0f;
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            sum += eskf->p[i][j] * h[j];
        }
        pht[i] = sum;
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        for (uint8_t j = 0; j <= i; j++) {
            eskf->p[i][j] = eskf->p[i][j] - pht[i] * k_gain[j] + k_gain[i] * r * k_gain[j];
            eskf->p[j][i] = eskf->p[i][j];
        }
    }
}

static void eskf_gravity_update_axis(eskf_t *eskf,
                                     const float dcm[3][3],
                                     vector3f_t gravity_sample,
                                     vector3f_t gravity_body,
                                     uint8_t axis)
{
    float h[ESKF_ERR_STATE_SIZE] = {0.0f};
    float k_gain[ESKF_ERR_STATE_SIZE];
    float dx[ESKF_ERR_STATE_SIZE];
    float pht[ESKF_ERR_STATE_SIZE];
    float s = eskf->cfg.gravity_noise_mps2;
    float s_inv;
    float innov;

    /* 重力观测只提供姿态倾斜信息，因此只约束 roll/pitch 对应的小角度误差；
     * yaw 没有绝对观测源，仍然会随陀螺零偏缓慢漂移。
     */
    if (axis == 0U) {
        h[ESKF_ERR_THETA + 0] = -dcm[1][0] * ESKF_GRAVITY_MSS;
        h[ESKF_ERR_THETA + 1] =  dcm[0][0] * ESKF_GRAVITY_MSS;
        innov = gravity_sample.x - gravity_body.x;
    } else if (axis == 1U) {
        h[ESKF_ERR_THETA + 0] = -dcm[1][1] * ESKF_GRAVITY_MSS;
        h[ESKF_ERR_THETA + 1] =  dcm[0][1] * ESKF_GRAVITY_MSS;
        innov = gravity_sample.y - gravity_body.y;
    } else {
        h[ESKF_ERR_THETA + 0] = -dcm[1][2] * ESKF_GRAVITY_MSS;
        h[ESKF_ERR_THETA + 1] =  dcm[0][2] * ESKF_GRAVITY_MSS;
        innov = gravity_sample.z - gravity_body.z;
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        float sum = 0.0f;
        for (uint8_t j = 0; j < ESKF_ERR_STATE_SIZE; j++) {
            sum += eskf->p[i][j] * h[j];
        }
        pht[i] = sum;
        s += h[i] * sum;
    }

    if (s <= 1.0e-9f || !isfinite(s)) {
        return;
    }

    s_inv = 1.0f / s;
    /* 单轴序贯卡方门限，对动态加速度或异常样本直接拒绝更新。 */
    if ((innov * innov * s_inv) >= eskf->cfg.gravity_chi_square) {
        return;
    }

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        k_gain[i] = pht[i] * s_inv;
    }
    eskf_apply_inhibited_gain(eskf, k_gain);

    eskf_update_covariance_seq(eskf, h, k_gain, eskf->cfg.gravity_noise_mps2);

    for (uint8_t i = 0; i < ESKF_ERR_STATE_SIZE; i++) {
        dx[i] = k_gain[i] * innov;
    }
    eskf_feedback_state(eskf, dx, dcm);
}

static void eskf_gravity_update(eskf_t *eskf,
                                vector3f_t accel_body,
                                const float dcm[3][3],
                                float dt_s)
{
    const float accel_norm = vec3_norm(&accel_body);
    float dcm_work[3][3];
    vector3f_t gravity_sample;
    vector3f_t gravity_nav = VEC3F(0.0f, 0.0f, -ESKF_GRAVITY_MSS);
    vector3f_t gravity_body;

    memcpy(dcm_work, dcm, sizeof(dcm_work));

    eskf->gravity_update_accum_s += dt_s;
    if (eskf->gravity_update_accum_s < eskf->cfg.gravity_update_period_s) {
        return;
    }
    eskf->gravity_update_accum_s = 0.0f;

    /* 只有加速度模长接近 1g 时才认为当前样本主要由重力构成。 */
    if (accel_norm <= 1.0e-6f ||
        fabsf(accel_norm - ESKF_GRAVITY_MSS) > eskf->cfg.gravity_gate_mps2) {
        return;
    }

    /* 参考工程会先把加速度归一化到 1g，再与理论重力投影比较。 */
    gravity_sample = eskf_vec_scale(accel_body, ESKF_GRAVITY_MSS / accel_norm);
    gravity_body = eskf_dcm_t_mul_vec(dcm_work, gravity_nav);

    for (uint8_t axis = 0; axis < 3U; axis++) {
        eskf_gravity_update_axis(eskf, dcm_work, gravity_sample, gravity_body, axis);
        eskf_quat_to_dcm(&eskf->state.quat_bn, dcm_work);
        gravity_body = eskf_dcm_t_mul_vec(dcm_work, gravity_nav);
    }
}

void eskf_predict(eskf_t *eskf, const eskf_imu_sample_t *sample)
{
    float dcm[3][3];
    float dcm_after[3][3];
    float dt_s;
    vector3f_t gyro_body;
    vector3f_t accel_body;
    vector3f_t delta_angle;
    vector3f_t delta_vel;
    vector3f_t coning_comp;
    vector3f_t scull_1;
    vector3f_t scull_2;
    vector3f_t scull_3;
    vector3f_t delta_vel_body;
    vector3f_t delta_vel_ned;
    vector3f_t old_vel;

    if (eskf == NULL || sample == NULL || !eskf->state.initialized) {
        return;
    }

    dt_s = (sample->dt_s > 0.0f) ? sample->dt_s : ESKF_DEFAULT_DT_S;

    gyro_body = eskf_vec_sub(sample->gyro_rad_s, eskf->state.gyro_bias_rad_s);

    /* 当前工程的 Mahony 输入在静止水平时约为 +Z 1g；
     * 参考 ESKF 内部使用惯导常见的比力约定，静止水平时约为 -Z g。
     */
    if (eskf->cfg.accel_input_is_gravity) {
        accel_body = eskf_vec_scale(sample->accel_g, -ESKF_GRAVITY_MSS);
    } else {
        accel_body = eskf_vec_scale(sample->accel_g, ESKF_GRAVITY_MSS);
    }
    accel_body = eskf_vec_sub(accel_body, eskf->state.accel_bias_mps2);

    eskf_quat_to_dcm(&eskf->state.quat_bn, dcm);
    eskf_update_bias_inhibit(eskf, gyro_body, accel_body, dcm, dt_s);

    /* 双子样机械编排：角增量用于圆锥补偿，速度增量用于划桨补偿。 */
    delta_angle = eskf_vec_scale(gyro_body, dt_s);
    delta_vel = eskf_vec_scale(accel_body, dt_s);

    if (eskf->has_prev_imu) {
        coning_comp = eskf_vec_scale(vec3_cross(&eskf->prev_delta_angle, &delta_angle), 1.0f / 12.0f);
        scull_2 = eskf_vec_scale(vec3_cross(&eskf->prev_delta_angle, &delta_vel), 1.0f / 12.0f);
        scull_3 = eskf_vec_scale(vec3_cross(&eskf->prev_delta_vel, &delta_angle), 1.0f / 12.0f);
    } else {
        coning_comp = VEC3F(0.0f, 0.0f, 0.0f);
        scull_2 = VEC3F(0.0f, 0.0f, 0.0f);
        scull_3 = VEC3F(0.0f, 0.0f, 0.0f);
        eskf->has_prev_imu = true;
    }

    eskf_quat_apply_delta(&eskf->state.quat_bn, eskf_vec_add(delta_angle, coning_comp));

    scull_1 = eskf_vec_scale(vec3_cross(&delta_angle, &delta_vel), 0.5f);
    delta_vel_body = eskf_vec_add(eskf_vec_add(delta_vel, scull_1), eskf_vec_add(scull_2, scull_3));
    delta_vel_ned = eskf_dcm_mul_vec(dcm, delta_vel_body);

    /* 参考工程使用 NED 导航系，D 轴向下为正，静止时比力积分后需要加上 +g*dt。 */
    delta_vel_ned.z += ESKF_GRAVITY_MSS * dt_s;

    old_vel = eskf->state.vel_ned_mps;
    eskf->state.vel_ned_mps = eskf_vec_add(eskf->state.vel_ned_mps, delta_vel_ned);
    eskf->state.pos_ned_m = eskf_vec_add(eskf->state.pos_ned_m,
                                         eskf_vec_add(eskf_vec_scale(old_vel, dt_s),
                                                      eskf_vec_scale(delta_vel_ned, 0.5f * dt_s)));

    eskf->state.accel_ned_mps2 = eskf_vec_scale(delta_vel_ned, 1.0f / dt_s);
    eskf->state.accel_body_mps2 = accel_body;
    eskf->state.gyro_body_rad_s = gyro_body;
    eskf->prev_delta_angle = delta_angle;
    eskf->prev_delta_vel = delta_vel;
    eskf->state.predict_count++;

    eskf_build_transition(eskf, dcm, accel_body, gyro_body, dt_s);
    eskf_predict_covariance(eskf, dt_s);

    /* 无外部观测源时，参考工程使用加速度模长接近 1g 的样本做重力观测，
     * 用于约束 roll/pitch 和可观测方向的 IMU 零偏。
     */
    eskf_quat_to_dcm(&eskf->state.quat_bn, dcm_after);
    eskf_gravity_update(eskf, accel_body, dcm_after, dt_s);
}

void eskf_get_state(const eskf_t *eskf, eskf_nominal_state_t *state)
{
    if (eskf == NULL || state == NULL) {
        return;
    }

    *state = eskf->state;
}

void eskf_get_euler_rad(const eskf_t *eskf, float *roll, float *pitch, float *yaw)
{
    const eskf_quat_t *q;
    float sinp;

    if (eskf == NULL) {
        return;
    }

    q = &eskf->state.quat_bn;
    if (roll != NULL) {
        *roll = atan2f(2.0f * (q->w * q->x + q->y * q->z),
                       1.0f - 2.0f * (q->x * q->x + q->y * q->y));
    }

    if (pitch != NULL) {
        sinp = 2.0f * (q->w * q->y - q->z * q->x);
        if (sinp > 1.0f) {
            sinp = 1.0f;
        } else if (sinp < -1.0f) {
            sinp = -1.0f;
        }
        *pitch = asinf(sinp);
    }

    if (yaw != NULL) {
        *yaw = atan2f(2.0f * (q->w * q->z + q->x * q->y),
                      1.0f - 2.0f * (q->y * q->y + q->z * q->z));
    }
}

void eskf_get_euler_deg(const eskf_t *eskf, float *roll, float *pitch, float *yaw)
{
    float r = 0.0f;
    float p = 0.0f;
    float y = 0.0f;

    eskf_get_euler_rad(eskf, &r, &p, &y);
    if (roll != NULL) {
        *roll = r * MW_RAD2DEG;
    }
    if (pitch != NULL) {
        *pitch = p * MW_RAD2DEG;
    }
    if (yaw != NULL) {
        *yaw = y * MW_RAD2DEG;
    }
}

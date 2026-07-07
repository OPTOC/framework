/**
 * @file attitude.c
 * @brief 姿态服务实现 - 包装 Mahony + 缓存最新解算结果
 * @details 平台无关。仅依赖 mahony.h。
 *  - 在 mw_attitude_update_raw 中，先对 (gx,gy,gz,ax,ay,az) 6 个 raw
 *    分量按 s_rotation 做 axis remap，再做 LSB→rad/s/g 转换。
 *  - 默认 rotation 由编译时宏 BSP_IMU_ROTATION 决定（来自 bsp_board_conf.h），
 *    运行时可通过 mw_attitude_set_rotation 覆盖。
 */
#include "attitude.h"
#include "mahony.h"
#include "math/vector3.h"
#include "math/rotation.h"
#include <math.h>

/* ============================================================
 * 编译时默认（来自 bsp_board_conf.h）
 * ============================================================ */
#ifndef BSP_IMU_ROTATION
#define BSP_IMU_ROTATION  ROTATION_ROLL_180_YAW_270
#endif

/* ============================================================
 * 内部状态（单实例）
 * ============================================================ */

static mahony_t s_mahony;
static struct {
    float roll;       /* rad */
    float pitch;      /* rad */
    float yaw;        /* rad */
    float q0, q1, q2, q3;
    bool  fresh;      /* 至少 update 过一次 */
} s_att;

/**
 * @brief IMU→机体坐标轴旋转
 * @note  32-bit 写对齐 → 原子，IMU 线程单写、其他线程只读无需关中断。
 */
static mw_rotation_t s_rotation = (mw_rotation_t)BSP_IMU_ROTATION;

/* ============================================================
 * API
 * ============================================================ */

int mw_attitude_init(void)
{
    mahony_init(&s_mahony, -1.0f, -1.0f);  /* -1 → 用默认 Kp/Ki */
    s_att.roll = 0.0f;
    s_att.pitch = 0.0f;
    s_att.yaw = 0.0f;
    s_att.q0 = 1.0f; s_att.q1 = 0.0f; s_att.q2 = 0.0f; s_att.q3 = 0.0f;
    s_att.fresh = false;
    s_rotation = (mw_rotation_t)BSP_IMU_ROTATION;
    return 0;
}

void mw_attitude_reset(void)
{
    mahony_reset(&s_mahony);
    s_att.roll = 0.0f;
    s_att.pitch = 0.0f;
    s_att.yaw = 0.0f;
    s_att.fresh = false;
}

void mw_attitude_update(float gx_rad, float gy_rad, float gz_rad,
                        float ax_g,   float ay_g,   float az_g,
                        float dt_s)
{
    mahony_update_6(&s_mahony, gx_rad, gy_rad, gz_rad, ax_g, ay_g, az_g, dt_s);
    mahony_get_euler(&s_mahony, &s_att.roll, &s_att.pitch, &s_att.yaw);
    mahony_get_quat (&s_mahony, &s_att.q0, &s_att.q1, &s_att.q2, &s_att.q3);
    s_att.fresh = true;
}

void mw_attitude_update_raw(int16_t gx_raw, int16_t gy_raw, int16_t gz_raw,
                            int16_t ax_raw, int16_t ay_raw, int16_t az_raw,
                            uint16_t fs_gyro, uint16_t fs_accel,
                            float dt_s)
{
    /* Step 1: IMU 物理坐标系 → 机体坐标系（axis remap）
     * 把陀螺和加速度分别看作 vector3，对 6 个分量应用相同的 rotation。
     * 机体坐标系是刚体变换，IMU 安装方向对陀螺和加速度一致。
     * 对 NONE 情形 vector3_rotate 提前 return，零开销。 */
    vector3f_t g_v = VEC3F((float)gx_raw, (float)gy_raw, (float)gz_raw);
    vector3f_t a_v = VEC3F((float)ax_raw, (float)ay_raw, (float)az_raw);
    vector3_rotate(&g_v, s_rotation);
    vector3_rotate(&a_v, s_rotation);

    /* Step 2: 旋转后的 raw LSB → 物理量 */
    float gx_dps = g_v.x * (float)fs_gyro  / 32768.0f;
    float gy_dps = g_v.y * (float)fs_gyro  / 32768.0f;
    float gz_dps = g_v.z * (float)fs_gyro  / 32768.0f;
    float gx_rad = gx_dps * MW_DEG2RAD;
    float gy_rad = gy_dps * MW_DEG2RAD;
    float gz_rad = gz_dps * MW_DEG2RAD;

    float ax_g = a_v.x * (float)fs_accel / 32768.0f;
    float ay_g = a_v.y * (float)fs_accel / 32768.0f;
    float az_g = a_v.z * (float)fs_accel / 32768.0f;

    mw_attitude_update(gx_rad, gy_rad, gz_rad, ax_g, ay_g, az_g, dt_s);
}

void mw_attitude_get_euler(float *roll, float *pitch, float *yaw)
{
    if (roll)  *roll  = s_att.roll;
    if (pitch) *pitch = s_att.pitch;
    if (yaw)   *yaw   = s_att.yaw;
}

void mw_attitude_get_euler_deg(float *roll_deg, float *pitch_deg, float *yaw_deg)
{
    if (roll_deg)  *roll_deg  = s_att.roll  * MW_RAD2DEG;
    if (pitch_deg) *pitch_deg = s_att.pitch * MW_RAD2DEG;
    if (yaw_deg)   *yaw_deg   = s_att.yaw   * MW_RAD2DEG;
}

void mw_attitude_get_quat(float *q0, float *q1, float *q2, float *q3)
{
    if (q0) *q0 = s_att.q0;
    if (q1) *q1 = s_att.q1;
    if (q2) *q2 = s_att.q2;
    if (q3) *q3 = s_att.q3;
}

bool mw_attitude_is_initialized(void)
{
    return s_att.fresh;
}

/* ============================================================
 * IMU 安装方向旋转 API
 * ============================================================ */

void mw_attitude_set_rotation(mw_rotation_t r)
{
    if (MW_ROTATION_IS_VALID(r)) {
        s_rotation = r;
    }
}

mw_rotation_t mw_attitude_get_rotation(void)
{
    return s_rotation;
}

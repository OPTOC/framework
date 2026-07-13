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

#if defined(__GNUC__)
/*
 * seqlock 只负责保证“读到的一组 float 属于同一次写入”。
 * volatile 可以避免 seq 被寄存器缓存，但不能约束普通成员的访问顺序；
 * 这里用编译器内存屏障防止优化器把 roll/pitch/yaw/quaternion 的读写移动到
 * seq 标记之外。当前 Cortex-M 单核场景不需要额外的硬件 DMB 指令。
 */
#define MW_ATTITUDE_BARRIER()  __asm volatile ("" ::: "memory")
#else
#define MW_ATTITUDE_BARRIER()  do { } while (0)
#endif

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
    volatile uint32_t seq;  /* 偶数表示稳定快照，奇数表示写入中 */
    float roll;       /* rad */
    float pitch;      /* rad */
    float yaw;        /* rad */
    float q0, q1, q2, q3;
    bool  fresh;      /* 至少 update 过一次 */
} s_att;

static void mw_attitude_cache_write_begin(void)
{
    /*
     * 单写多读 seqlock：
     * - IMU 线程写入前把 seq 置为奇数；
     * - 其它线程读取时若看到奇数或前后 seq 不一致，就重读；
     * - 不使用 mutex，避免 250Hz 姿态线程阻塞。
     */
    s_att.seq++;
    MW_ATTITUDE_BARRIER();
}

static void mw_attitude_cache_write_end(void)
{
    MW_ATTITUDE_BARRIER();
    s_att.seq++;
}

static void mw_attitude_cache_store_from_mahony(void)
{
    float roll;
    float pitch;
    float yaw;
    float q0;
    float q1;
    float q2;
    float q3;

    mahony_get_euler(&s_mahony, &roll, &pitch, &yaw);
    mahony_get_quat (&s_mahony, &q0, &q1, &q2, &q3);

    /*
     * Mahony 更新和缓存发布分开做：
     * - Mahony 本体只在 IMU 线程内被单线程调用，不需要锁；
     * - roll/pitch/yaw/quaternion 发布给其它线程时必须一次性写入 seqlock 快照。
     */
    mw_attitude_cache_write_begin();
    s_att.roll = roll;
    s_att.pitch = pitch;
    s_att.yaw = yaw;
    s_att.q0 = q0;
    s_att.q1 = q1;
    s_att.q2 = q2;
    s_att.q3 = q3;
    s_att.fresh = true;
    mw_attitude_cache_write_end();
}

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
    mw_attitude_cache_write_begin();
    s_att.roll = 0.0f;
    s_att.pitch = 0.0f;
    s_att.yaw = 0.0f;
    s_att.q0 = 1.0f; s_att.q1 = 0.0f; s_att.q2 = 0.0f; s_att.q3 = 0.0f;
    s_att.fresh = false;
    mw_attitude_cache_write_end();
    s_rotation = (mw_rotation_t)BSP_IMU_ROTATION;
    return 0;
}

void mw_attitude_reset(void)
{
    mahony_reset(&s_mahony);
    mw_attitude_cache_write_begin();
    s_att.roll = 0.0f;
    s_att.pitch = 0.0f;
    s_att.yaw = 0.0f;
    s_att.q0 = 1.0f; s_att.q1 = 0.0f; s_att.q2 = 0.0f; s_att.q3 = 0.0f;
    s_att.fresh = false;
    mw_attitude_cache_write_end();
}

void mw_attitude_update(float gx_rad, float gy_rad, float gz_rad,
                        float ax_g,   float ay_g,   float az_g,
                        float dt_s)
{
    mahony_update_6(&s_mahony, gx_rad, gy_rad, gz_rad, ax_g, ay_g, az_g, dt_s);
    mw_attitude_cache_store_from_mahony();
}

void mw_attitude_update9(float gx_rad, float gy_rad, float gz_rad,
                         float ax_g,   float ay_g,   float az_g,
                         float mx_ut,  float my_ut,  float mz_ut,
                         float dt_s)
{
    /*
     * 磁力计输入必须已经完成“磁力计物理坐标系校准 -> 安装旋转到机体系”。
     * Mahony 内部只使用磁场方向，单位用 uT 或其它线性单位都可以。
     */
    mahony_update_9(&s_mahony,
                    gx_rad, gy_rad, gz_rad,
                    ax_g, ay_g, az_g,
                    mx_ut, my_ut, mz_ut,
                    dt_s);
    mw_attitude_cache_store_from_mahony();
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
    mw_attitude_snapshot_t snap;

    (void)mw_attitude_get_snapshot(&snap);
    if (roll)  *roll  = snap.roll;
    if (pitch) *pitch = snap.pitch;
    if (yaw)   *yaw   = snap.yaw;
}

void mw_attitude_get_euler_deg(float *roll_deg, float *pitch_deg, float *yaw_deg)
{
    mw_attitude_snapshot_t snap;

    (void)mw_attitude_get_snapshot(&snap);
    if (roll_deg)  *roll_deg  = snap.roll  * MW_RAD2DEG;
    if (pitch_deg) *pitch_deg = snap.pitch * MW_RAD2DEG;
    if (yaw_deg)   *yaw_deg   = snap.yaw   * MW_RAD2DEG;
}

void mw_attitude_get_quat(float *q0, float *q1, float *q2, float *q3)
{
    mw_attitude_snapshot_t snap;

    (void)mw_attitude_get_snapshot(&snap);
    if (q0) *q0 = snap.q0;
    if (q1) *q1 = snap.q1;
    if (q2) *q2 = snap.q2;
    if (q3) *q3 = snap.q3;
}

bool mw_attitude_get_snapshot(mw_attitude_snapshot_t *out)
{
    uint32_t seq_begin;
    uint32_t seq_end;
    mw_attitude_snapshot_t snap;

    if (out == NULL) {
        return false;
    }

    for (;;) {
        /*
         * 读取流程：
         * 1. 先读 seq，奇数说明 writer 正在更新缓存，直接重试；
         * 2. 复制所有姿态字段到本地 snap；
         * 3. 再读一次 seq，若前后一致且仍为偶数，说明复制期间没有发生写入。
         *
         * 该接口面向任务上下文的单写多读场景。不要在高优先级中断里调用，
         * 否则若中断打断了 writer 的奇数窗口，可能在这里忙等到中断退出。
         */
        seq_begin = s_att.seq;
        MW_ATTITUDE_BARRIER();
        if ((seq_begin & 1U) != 0U) {
            continue;
        }

        snap.roll = s_att.roll;
        snap.pitch = s_att.pitch;
        snap.yaw = s_att.yaw;
        snap.q0 = s_att.q0;
        snap.q1 = s_att.q1;
        snap.q2 = s_att.q2;
        snap.q3 = s_att.q3;
        snap.initialized = s_att.fresh;

        MW_ATTITUDE_BARRIER();
        seq_end = s_att.seq;
        if (seq_begin == seq_end && ((seq_end & 1U) == 0U)) {
            break;
        }
    }

    *out = snap;
    return snap.initialized;
}

bool mw_attitude_is_initialized(void)
{
    mw_attitude_snapshot_t snap;

    return mw_attitude_get_snapshot(&snap);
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

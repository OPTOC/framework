/**
 * @file mag_calibrator.c
 * @brief 磁力计校准器实现
 * @details
 *  本文件只做算法计算，不关心 QMC5883/I2C/Flash/按键：
 *  1. APP 把每帧磁力计物理量 sample_ut 喂进 mag_cal_new_sample()；
 *  2. 校准器先剔除非法样本和空间距离过近的重复样本；
 *  3. 样本覆盖 +X/-X/+Y/-Y/+Z/-Z 后，使用球拟合估计 hard-iron 中心；
 *  4. 再根据中心化后的三轴跨度估计 diagonal scale；
 *  5. 输出 offset/scale/radius/fitness，由 APP 保存到参数区。
 *
 *  注意：当前是轻量版 hard-iron + 三轴 scale，并不是 ArduPilot 完整的
 *  9 参数椭球 LM 拟合。offdiag 已在参数结构中预留，后续可扩展软铁矩阵。
 */
#include "mag_calibrator.h"

#include <math.h>
#include <string.h>

#define MAG_CAL_PI                 3.14159265358979323846f
#define MAG_CAL_SAMPLE_ABS_MAX_UT  500.0f
#define MAG_CAL_AXIS_SPAN_MIN_UT    20.0f
#define MAG_CAL_SCALE_MIN            0.35f
#define MAG_CAL_SCALE_MAX            3.00f

/*
 * 参数合理性阈值说明：
 * - 地磁场通常是几十 uT，500uT 已远大于正常地磁量级，超过多半是传感器/总线异常。
 * - 三轴 span 至少要有一定范围，否则说明设备没有被充分翻转，球拟合会退化。
 * - scale 过小/过大通常表示样本覆盖不足、附近强磁干扰或拟合病态，禁止写入 Flash。
 */

/* ============================================================
 * 内部数学工具
 * ============================================================ */

static float mag_cal_vec_norm(vector3f_t v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

static float mag_cal_vec_dist(vector3f_t a, vector3f_t b)
{
    const float dx = a.x - b.x;
    const float dy = a.y - b.y;
    const float dz = a.z - b.z;
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

static bool mag_cal_float_valid(float v)
{
    return !isnan(v) && !isinf(v);
}

static bool mag_cal_sample_valid(vector3f_t sample)
{
    /* NaN/Inf 进入最小二乘会污染整组矩阵，必须第一时间剔除。 */
    if (!mag_cal_float_valid(sample.x) ||
        !mag_cal_float_valid(sample.y) ||
        !mag_cal_float_valid(sample.z)) {
        return false;
    }

    /*
     * 正常地磁场强度约几十 uT；即便考虑硬铁干扰，500uT 仍是很宽松的保护。
     * 如果超过这个范围，不继续拟合，避免把异常瞬态保存成永久校准参数。
     */
    if (fabsf(sample.x) > MAG_CAL_SAMPLE_ABS_MAX_UT ||
        fabsf(sample.y) > MAG_CAL_SAMPLE_ABS_MAX_UT ||
        fabsf(sample.z) > MAG_CAL_SAMPLE_ABS_MAX_UT) {
        return false;
    }

    /* 三轴全接近 0 通常表示总线/驱动异常，不应进入拟合。 */
    return mag_cal_vec_norm(sample) > 1.0f;
}

static uint8_t mag_cal_count_bits(uint8_t mask)
{
    uint8_t count = 0U;
    while (mask != 0U) {
        count += (uint8_t)(mask & 1U);
        mask >>= 1;
    }
    return count;
}

static vector3f_t mag_cal_center_from_minmax(const mag_calibrator_t *cal)
{
    return VEC3F((cal->min_ut.x + cal->max_ut.x) * 0.5f,
                 (cal->min_ut.y + cal->max_ut.y) * 0.5f,
                 (cal->min_ut.z + cal->max_ut.z) * 0.5f);
}

/*
 * 用当前 min/max 得到一个临时中心，再按去中心后的主导轴更新覆盖度。
 * 这不是 ArduPilot 的 geodesic grid，但保留了同一个核心目的：
 * 不只看样本数量，还要求设备在 +X/-X/+Y/-Y/+Z/-Z 方向都有运动覆盖。
 */
static uint8_t mag_cal_coverage_bit(vector3f_t centered)
{
    const float ax = fabsf(centered.x);
    const float ay = fabsf(centered.y);
    const float az = fabsf(centered.z);

    if (ax >= ay && ax >= az) {
        return centered.x >= 0.0f ? MAG_CAL_COVER_POS_X : MAG_CAL_COVER_NEG_X;
    }
    if (ay >= ax && ay >= az) {
        return centered.y >= 0.0f ? MAG_CAL_COVER_POS_Y : MAG_CAL_COVER_NEG_Y;
    }
    return centered.z >= 0.0f ? MAG_CAL_COVER_POS_Z : MAG_CAL_COVER_NEG_Z;
}

static void mag_cal_rebuild_coverage(mag_calibrator_t *cal)
{
    /*
     * min/max 会随着新样本不断变化，临时中心也会变化。
     * 因此每次接收新样本后重算所有样本的覆盖 mask，而不是只增量 OR 当前样本，
     * 这样避免早期中心估计很差时把样本误分到错误方向后无法修正。
     */
    const vector3f_t center = mag_cal_center_from_minmax(cal);
    uint8_t mask = 0U;

    for (uint16_t i = 0U; i < cal->sample_count; i++) {
        vector3f_t v = VEC3F(cal->samples[i].x - center.x,
                             cal->samples[i].y - center.y,
                             cal->samples[i].z - center.z);
        mask |= mag_cal_coverage_bit(v);
    }

    cal->coverage_mask = mask;
}

static void mag_cal_update_minmax(mag_calibrator_t *cal, vector3f_t sample)
{
    /*
     * min/max 有两个用途：
     * 1. 粗略估计当前点云中心，用于覆盖度判断；
     * 2. 球拟合完成后，根据中心化点云的三轴 span 估计 diagonal scale。
     */
    if (cal->sample_count == 0U) {
        cal->min_ut = sample;
        cal->max_ut = sample;
        return;
    }

    if (sample.x < cal->min_ut.x) { cal->min_ut.x = sample.x; }
    if (sample.y < cal->min_ut.y) { cal->min_ut.y = sample.y; }
    if (sample.z < cal->min_ut.z) { cal->min_ut.z = sample.z; }
    if (sample.x > cal->max_ut.x) { cal->max_ut.x = sample.x; }
    if (sample.y > cal->max_ut.y) { cal->max_ut.y = sample.y; }
    if (sample.z > cal->max_ut.z) { cal->max_ut.z = sample.z; }
}

static bool mag_cal_has_enough_span(const mag_calibrator_t *cal)
{
    const float span_x = cal->max_ut.x - cal->min_ut.x;
    const float span_y = cal->max_ut.y - cal->min_ut.y;
    const float span_z = cal->max_ut.z - cal->min_ut.z;

    /*
     * 如果某一轴几乎没有跨度，说明校准过程中没有绕对应方向充分翻转。
     * 这种情况下即使样本数量很多，拟合也会病态，offset/scale 没有可信度。
     */
    return span_x >= MAG_CAL_AXIS_SPAN_MIN_UT &&
           span_y >= MAG_CAL_AXIS_SPAN_MIN_UT &&
           span_z >= MAG_CAL_AXIS_SPAN_MIN_UT;
}

static bool mag_cal_accept_sample(const mag_calibrator_t *cal, vector3f_t sample)
{
    /*
     * 参考 ArduPilot CompassCalibrator::accept_sample()：
     * 新样本必须与已保存样本保持最小空间距离。这样用户在某个姿态停留太久时，
     * 不会把几十个几乎相同的点塞进样本集，导致拟合被局部区域主导。
     */
    for (uint16_t i = 0U; i < cal->sample_count; i++) {
        if (mag_cal_vec_dist(sample, cal->samples[i]) < cal->min_sample_dist_ut) {
            return false;
        }
    }
    return true;
}

/*
 * 4x4 线性方程组求解。矩阵很小，直接高斯消元即可。
 * 用于球拟合的 normal equation：A^T A p = A^T b。
 */
static bool mag_cal_solve4(float a[4][4], float b[4], float x[4])
{
    float aug[4][5];

    /* 构造增广矩阵 [A | b]。这里 A 是 4x4，b 是 4x1。 */
    for (uint8_t r = 0U; r < 4U; r++) {
        for (uint8_t c = 0U; c < 4U; c++) {
            aug[r][c] = a[r][c];
        }
        aug[r][4] = b[r];
    }

    for (uint8_t col = 0U; col < 4U; col++) {
        /*
         * 选主元：找当前列绝对值最大的行，降低除以很小数导致的数值误差。
         * 如果主元过小，说明矩阵接近奇异，常见原因是样本覆盖不足或共面。
         */
        uint8_t pivot = col;
        for (uint8_t r = (uint8_t)(col + 1U); r < 4U; r++) {
            if (fabsf(aug[r][col]) > fabsf(aug[pivot][col])) {
                pivot = r;
            }
        }

        if (fabsf(aug[pivot][col]) < 1.0e-9f) {
            return false;
        }

        if (pivot != col) {
            for (uint8_t c = col; c < 5U; c++) {
                const float tmp = aug[col][c];
                aug[col][c] = aug[pivot][c];
                aug[pivot][c] = tmp;
            }
        }

        const float div = aug[col][col];
        /* 主元行归一化，让当前列主元变成 1。 */
        for (uint8_t c = col; c < 5U; c++) {
            aug[col][c] /= div;
        }

        /* 消去其它行的当前列，最终左侧会变成单位阵，右侧就是解。 */
        for (uint8_t r = 0U; r < 4U; r++) {
            if (r == col) {
                continue;
            }
            const float factor = aug[r][col];
            if (fabsf(factor) < 1.0e-12f) {
                continue;
            }
            for (uint8_t c = col; c < 5U; c++) {
                aug[r][c] -= factor * aug[col][c];
            }
        }
    }

    for (uint8_t i = 0U; i < 4U; i++) {
        x[i] = aug[i][4];
    }
    return true;
}

static bool mag_cal_result_acceptable(const mag_cal_param_t *p)
{
    /*
     * 拟合成功不等于可写入 Flash。这里做结果“护栏”：
     * - 样本数足够；
     * - 六方向覆盖完整；
     * - 拟合半径在地磁合理范围；
     * - 硬铁偏置、scale、RMS 残差不过界。
     */
    if (p->sample_count < MAG_CAL_MIN_SAMPLES) {
        return false;
    }
    if ((p->coverage_mask & MAG_CAL_COVER_ALL) != MAG_CAL_COVER_ALL) {
        return false;
    }
    if (p->radius_ut < MAG_CAL_FIELD_RADIUS_MIN_UT ||
        p->radius_ut > MAG_CAL_FIELD_RADIUS_MAX_UT) {
        return false;
    }
    if (fabsf(p->offset_ut.x) > MAG_CAL_OFFSET_MAX_UT ||
        fabsf(p->offset_ut.y) > MAG_CAL_OFFSET_MAX_UT ||
        fabsf(p->offset_ut.z) > MAG_CAL_OFFSET_MAX_UT) {
        return false;
    }
    if (p->scale.x < MAG_CAL_SCALE_MIN || p->scale.x > MAG_CAL_SCALE_MAX ||
        p->scale.y < MAG_CAL_SCALE_MIN || p->scale.y > MAG_CAL_SCALE_MAX ||
        p->scale.z < MAG_CAL_SCALE_MIN || p->scale.z > MAG_CAL_SCALE_MAX) {
        return false;
    }
    return p->fitness_ut <= MAG_CAL_FITNESS_MAX_UT;
}

/*
 * 球拟合公式：
 *
 *   (x - cx)^2 + (y - cy)^2 + (z - cz)^2 = r^2
 *
 * 展开为线性最小二乘：
 *
 *   x^2 + y^2 + z^2 + A*x + B*y + C*z + D = 0
 *   [x y z 1] [A B C D]^T = -(x^2 + y^2 + z^2)
 *
 * 解出 A/B/C/D 后：
 *
 *   center = (-A/2, -B/2, -C/2)
 *   r^2    = center·center - D
 *
 * 这个步骤估计硬铁偏置；随后再用中心化后各轴 span 估计 diagonal scale。
 */
static bool mag_cal_run_fit(mag_calibrator_t *cal)
{
    float ata[4][4] = {{0.0f}};
    float atb[4] = {0.0f};
    float sol[4] = {0.0f};

    /*
     * 拟合前的硬条件检查：
     * 样本不够、六方向没覆盖、三轴跨度不足时，矩阵可能可解但结果没有意义。
     */
    if (cal->sample_count < MAG_CAL_MIN_SAMPLES ||
        (cal->coverage_mask & MAG_CAL_COVER_ALL) != MAG_CAL_COVER_ALL ||
        !mag_cal_has_enough_span(cal)) {
        return false;
    }

    /*
     * 累加正规方程：
     * 对每个样本构造 row=[x y z 1]，rhs=-(x^2+y^2+z^2)。
     * 最小二乘解满足 (A^T A) p = A^T b。
     */
    for (uint16_t i = 0U; i < cal->sample_count; i++) {
        const vector3f_t s = cal->samples[i];
        const float row[4] = {s.x, s.y, s.z, 1.0f};
        const float rhs = -(s.x * s.x + s.y * s.y + s.z * s.z);

        for (uint8_t r = 0U; r < 4U; r++) {
            atb[r] += row[r] * rhs;
            for (uint8_t c = 0U; c < 4U; c++) {
                ata[r][c] += row[r] * row[c];
            }
        }
    }

    if (!mag_cal_solve4(ata, atb, sol)) {
        return false;
    }

    /*
     * sol = [A B C D]：
     * center = (-A/2, -B/2, -C/2)
     * radius^2 = center·center - D
     */
    const vector3f_t center = VEC3F(-0.5f * sol[0],
                                   -0.5f * sol[1],
                                   -0.5f * sol[2]);
    const float radius_sq = center.x * center.x +
                            center.y * center.y +
                            center.z * center.z -
                            sol[3];
    if (radius_sq <= 0.0f || !mag_cal_float_valid(radius_sq)) {
        return false;
    }

    const float radius = sqrtf(radius_sq);

    /*
     * 球拟合已经给出 hard-iron 中心和半径。
     * 接下来估计 diagonal scale：先把点云减去中心，再统计每轴半径 rx/ry/rz。
     * 如果某轴被软铁/比例因子拉伸，rx 会偏离整体 radius，于是 scale=radius/rx。
     */
    float min_c[3] = { 1.0e30f,  1.0e30f,  1.0e30f};
    float max_c[3] = {-1.0e30f, -1.0e30f, -1.0e30f};

    for (uint16_t i = 0U; i < cal->sample_count; i++) {
        const float cx = cal->samples[i].x - center.x;
        const float cy = cal->samples[i].y - center.y;
        const float cz = cal->samples[i].z - center.z;

        if (cx < min_c[0]) { min_c[0] = cx; }
        if (cy < min_c[1]) { min_c[1] = cy; }
        if (cz < min_c[2]) { min_c[2] = cz; }
        if (cx > max_c[0]) { max_c[0] = cx; }
        if (cy > max_c[1]) { max_c[1] = cy; }
        if (cz > max_c[2]) { max_c[2] = cz; }
    }

    const float rx = (max_c[0] - min_c[0]) * 0.5f;
    const float ry = (max_c[1] - min_c[1]) * 0.5f;
    const float rz = (max_c[2] - min_c[2]) * 0.5f;
    if (rx < 1.0f || ry < 1.0f || rz < 1.0f) {
        return false;
    }

    mag_cal_param_t p;
    memset(&p, 0, sizeof(p));
    p.offset_ut = center;
    p.scale = VEC3F(radius / rx, radius / ry, radius / rz);
    /* 当前版本不拟合交叉耦合，保留 0；应用公式已经支持后续扩展。 */
    p.offdiag = VEC3F(0.0f, 0.0f, 0.0f);
    p.radius_ut = radius;
    p.sample_count = cal->sample_count;
    p.coverage_mask = cal->coverage_mask;

    /*
     * fitness 是校准后样本长度与拟合半径的 RMS 残差：
     * residual_i = radius - || scale * (sample_i - offset) ||
     * RMS 越小，说明点云越接近球面。
     */
    float sum_sq = 0.0f;
    for (uint16_t i = 0U; i < cal->sample_count; i++) {
        const vector3f_t corrected = VEC3F((cal->samples[i].x - p.offset_ut.x) * p.scale.x,
                                           (cal->samples[i].y - p.offset_ut.y) * p.scale.y,
                                           (cal->samples[i].z - p.offset_ut.z) * p.scale.z);
        const float resid = p.radius_ut - mag_cal_vec_norm(corrected);
        sum_sq += resid * resid;
    }
    p.fitness_ut = sqrtf(sum_sq / (float)cal->sample_count);

    if (!mag_cal_result_acceptable(&p)) {
        return false;
    }

    cal->param = p;
    return true;
}

static void mag_cal_update_progress(mag_calibrator_t *cal)
{
    if (cal->status == MW_MAG_CAL_SUCCESS) {
        cal->progress = 1.0f;
        return;
    }
    if (cal->status == MW_MAG_CAL_FAILED || cal->status == MW_MAG_CAL_NOT_STARTED) {
        cal->progress = 0.0f;
        return;
    }

    const float sample_part =
        (float)cal->sample_count / (float)MAG_CAL_AUTO_FIT_SAMPLES;
    const float cover_part =
        (float)mag_cal_count_bits(cal->coverage_mask) / 6.0f;
    /*
     * 进度不是严格数学量，只用于日志提示：
     * - 样本数量占 65%，鼓励用户持续旋转；
     * - 六方向覆盖占 35%，提示用户不要只在一个平面内转。
     */
    float progress = sample_part * 0.65f + cover_part * 0.35f;

    if (progress > 0.99f) {
        progress = 0.99f;
    }
    cal->progress = progress;
}

/* ============================================================
 * 公共 API
 * ============================================================ */

void mag_cal_init(mag_calibrator_t *cal)
{
    if (cal == NULL) {
        return;
    }
    memset(cal, 0, sizeof(*cal));
    mag_cal_reset(cal);
}

void mag_cal_reset(mag_calibrator_t *cal)
{
    if (cal == NULL) {
        return;
    }

    memset(cal, 0, sizeof(*cal));
    cal->status = MW_MAG_CAL_NOT_STARTED;
    cal->min_sample_dist_ut = MAG_CAL_DEFAULT_RADIUS_UT;
    cal->param.scale = VEC3F(1.0f, 1.0f, 1.0f);
    cal->param.radius_ut = MAG_CAL_DEFAULT_RADIUS_UT;
}

void mag_cal_start(mag_calibrator_t *cal)
{
    if (cal == NULL) {
        return;
    }

    mag_cal_reset(cal);

    /*
     * 参考 ArduPilot accept_sample() 里的球面打点间距推导：
     * faces = 2V - 4，theta 由等面积三角面近似得到，min_dist = 2r sin(theta/2)。
     * 这里 V 取静态样本容量，r 用常见地磁半径估计值。
     */
    const float faces = (2.0f * (float)MAG_CAL_MAX_SAMPLES) - 4.0f;
    const float a = (4.0f * MAG_CAL_PI / (3.0f * faces)) + MAG_CAL_PI / 3.0f;
    const float theta = 0.5f * acosf(cosf(a) / (1.0f - cosf(a)));
    cal->min_sample_dist_ut = MAG_CAL_DEFAULT_RADIUS_UT * 2.0f * sinf(theta * 0.5f);
    cal->status = MW_MAG_CAL_RUNNING;
}

bool mag_cal_is_running(const mag_calibrator_t *cal)
{
    return cal != NULL && cal->status == MW_MAG_CAL_RUNNING;
}

mag_cal_status_t mag_cal_get_status(const mag_calibrator_t *cal)
{
    if (cal == NULL) {
        return MW_MAG_CAL_NOT_STARTED;
    }
    return cal->status;
}

void mag_cal_new_sample(mag_calibrator_t *cal, vector3f_t sample_ut)
{
    if (cal == NULL || cal->status != MW_MAG_CAL_RUNNING) {
        return;
    }

    cal->seen_count++;

    /* 第 1 道门：物理量是否有效，避免异常值污染后续 min/max 和矩阵。 */
    if (!mag_cal_sample_valid(sample_ut)) {
        cal->rejected_invalid++;
        mag_cal_update_progress(cal);
        return;
    }

    /* 第 2 道门：空间距离去重，保留“不同姿态”的样本。 */
    if (!mag_cal_accept_sample(cal, sample_ut)) {
        cal->rejected_close++;
        mag_cal_update_progress(cal);
        return;
    }

    /* 缓冲已满时不再写数组，直接尝试用已有样本拟合。 */
    if (cal->sample_count >= MAG_CAL_MAX_SAMPLES) {
        cal->status = mag_cal_run_fit(cal) ? MW_MAG_CAL_SUCCESS : MW_MAG_CAL_FAILED;
        mag_cal_update_progress(cal);
        return;
    }

    /* 样本通过筛选后，才更新 min/max、样本数组和覆盖度。 */
    mag_cal_update_minmax(cal, sample_ut);
    cal->samples[cal->sample_count] = sample_ut;
    cal->sample_count++;
    mag_cal_rebuild_coverage(cal);

    /*
     * 自动结束策略：
     * - 样本达到 AUTO_FIT 且六方向覆盖完整：尝试拟合，成功就结束；
     * - 如果拟合不通过但缓冲还没满，继续收集更多姿态；
     * - 缓冲满仍失败，则宣告校准失败。
     */
    if (cal->sample_count >= MAG_CAL_AUTO_FIT_SAMPLES &&
        (cal->coverage_mask & MAG_CAL_COVER_ALL) == MAG_CAL_COVER_ALL) {
        if (mag_cal_run_fit(cal)) {
            cal->status = MW_MAG_CAL_SUCCESS;
        } else if (cal->sample_count >= MAG_CAL_MAX_SAMPLES) {
            cal->status = MW_MAG_CAL_FAILED;
        }
    } else if (cal->sample_count >= MAG_CAL_MAX_SAMPLES) {
        cal->status = mag_cal_run_fit(cal) ? MW_MAG_CAL_SUCCESS : MW_MAG_CAL_FAILED;
    }

    mag_cal_update_progress(cal);
}

float mag_cal_get_progress(const mag_calibrator_t *cal)
{
    if (cal == NULL) {
        return 0.0f;
    }
    return cal->progress;
}

uint16_t mag_cal_get_sample_count(const mag_calibrator_t *cal)
{
    if (cal == NULL) {
        return 0U;
    }
    return cal->sample_count;
}

uint8_t mag_cal_get_coverage_mask(const mag_calibrator_t *cal)
{
    if (cal == NULL) {
        return 0U;
    }
    return cal->coverage_mask;
}

uint32_t mag_cal_get_rejected_close(const mag_calibrator_t *cal)
{
    if (cal == NULL) {
        return 0U;
    }
    return cal->rejected_close;
}

uint32_t mag_cal_get_rejected_invalid(const mag_calibrator_t *cal)
{
    if (cal == NULL) {
        return 0U;
    }
    return cal->rejected_invalid;
}

bool mag_cal_get_param(const mag_calibrator_t *cal, mag_cal_param_t *out)
{
    if (cal == NULL || out == NULL || cal->status != MW_MAG_CAL_SUCCESS) {
        return false;
    }
    *out = cal->param;
    return true;
}

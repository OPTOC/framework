/**
 * @file app_mag_param.c
 * @brief APP - 磁力计校准参数实现
 */
#include "app_mag_param.h"

#include "mw.h"
#include "debug.h"
#include <string.h>

#define TAG "MAG.PARAM"

/*
 * s_mag_calib 是磁力计校准参数在 RAM 中的唯一缓存。
 * mw_param_load_all() 会把 Flash 中的 MAG_CALIB group 反序列化到这里；
 * 校准成功时 app_mag_cal 也会先改这里，再调用 mw_param_save_all() 持久化。
 */
static app_mag_calib_t s_mag_calib;

static void mag_calib_load_default(void *data)
{
    app_mag_calib_t *c = (app_mag_calib_t *)data;
    memset(c, 0, sizeof(*c));

    /*
     * 默认值必须退化成 raw_uT 直通：
     *   offset = 0, scale = 1, offdiag = 0
     * 这样即使 Flash 没有有效校准数据，监控/融合拿到的仍是驱动换算后的原始 uT。
     * valid=0 只用于日志/业务判断“这是不是一次真实校准结果”。
     */
    c->scale[0] = 1.0f;
    c->scale[1] = 1.0f;
    c->scale[2] = 1.0f;
    c->radius_ut = 45.0f;
    c->fitness_ut = 0.0f;
    c->valid = 0U;
}

static const mw_param_group_t s_mag_group = {
    /*
     * group 描述符必须是静态生命周期，参数管理器只保存指针。
     * version 与 app_mag_calib_t 布局绑定，后续新增/重排字段需要递增版本。
     */
    .group_id        = MW_PARAM_GROUP_MAG,
    .version         = APP_MAG_CALIB_VERSION,
    .data            = &s_mag_calib,
    .data_size       = sizeof(s_mag_calib),
    .on_load_default = mag_calib_load_default,
    .name            = "MAG_CALIB",
};

int app_mag_param_register(void)
{
    int r = mw_param_register(&s_mag_group);
    if (r != MW_PARAM_OK) {
        MW_LOG_E(TAG, "register fail (%d)", r);
    }

    /* 即使注册失败，也保证 RAM 中有可用默认值，避免业务读到未初始化数据。 */
    mag_calib_load_default(&s_mag_calib);
    return r;
}

const app_mag_calib_t *app_mag_param_get(void)
{
    return &s_mag_calib;
}

app_mag_calib_t *app_mag_param_get_mut(void)
{
    return &s_mag_calib;
}

void app_mag_param_reset(void)
{
    mag_calib_load_default(&s_mag_calib);
    MW_LOG_I(TAG, "calibration -> defaults");
}

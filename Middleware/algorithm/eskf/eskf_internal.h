/**
 * @file eskf_internal.h
 * @brief ESKF 内部公共声明
 */
#ifndef MW_ESKF_INTERNAL_H
#define MW_ESKF_INTERNAL_H

#include "eskf.h"

/* 内部配置入口只给 ESKF 模块内使用，外部用户通过 eskf_init() 传入覆盖配置。 */
void eskf_set_default_config(eskf_config_t *cfg);

#endif /* MW_ESKF_INTERNAL_H */

/**
 * @file app_param_test.h
 * @brief APP - Flash 参数缓存存储测试模块
 *
 * @par 功能
 *  1. 启动时把 Flash 中读到的所有参数（IMU 校准 + PID 增益）逐项打印；
 *  2. 单击 → 写入"参数组 1"并 save 到 Flash → 重新打印；
 *  3. 长按释放（LONG_PRESS_START 事件）→ 写入"参数组 2"并 save → 重新打印。
 *
 *  通过这三个动作可以直观验证：
 *    - 启动加载是否生效（参数与上次 save 的值一致）；
 *    - save 是否真的把数据写到 Flash（断电重启后还在）；
 *    - 双扇区乒乓切换（每次 save 后 active_slot 在 A/B 间翻转）。
 *
 * @par 集成方式（freertos.c 启动任务里）
 * @code
 *   app_key_init(&key_ctrl);
 *   app_param_test_print_all();             // 启动一次性打印
 *   app_param_test_install_key_cb(&key_ctrl); // 接管按键事件
 * @endcode
 */
#ifndef APP_PARAM_TEST_H
#define APP_PARAM_TEST_H

#include "app_key.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 打印当前 RAM 中所有参数（IMU 校准 + PID 增益）
 * @details 配合 mw_param_get_active_slot/get_seq 一并展示，方便看出
 *          "这些参数来自哪个 slot、第几次保存的"。
 */
void app_param_test_print_all(void);

/**
 * @brief 把"参数组 1"写入 RAM、保存到 Flash 并重新打印
 * @details 模拟"地面标定 + 写入"的完整流程，erase + 写入耗时 1~4s。
 */
void app_param_test_apply_set1(void);

/**
 * @brief 把"参数组 2"写入 RAM、保存到 Flash 并重新打印
 */
void app_param_test_apply_set2(void);

/**
 * @brief 安装按键回调到指定 app_key_t：单击→Set1, 长按→Set2
 * @param k 已经 app_key_init 过的按键上下文（不能为 NULL）
 */
void app_param_test_install_key_cb(app_key_t *k);

#ifdef __cplusplus
}
#endif

#endif /* APP_PARAM_TEST_H */

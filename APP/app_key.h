/**
 * @file app_key.h
 * @brief APP 层按键应用 - 单按键封装
 * @details
 *  - 内嵌 button_t core，对外屏蔽 button 状态机细节。
 *  - 默认注册一个调试打印回调（通过 mw_printf 输出事件名），
 *    业务可调用 app_key_register_callback() 覆盖。
 *  - 默认业务映射：
 *    * 单击：确认 IMU 加速度计六面校准当前面；
 *    * 普通长按：启动 IMU 校准；
 *    * 单击后长按：启动磁力计校准。
 *  - 完全平台无关：只调 mw_get_btn_user() / mw_printf() / button_*。
 *  - 调用方在 defaultTask 10ms 循环内周期性调 app_key_update() 即可。
 *
 * @par 使用方法（freertos.c）
 * @code
 *  static app_key_t key_ctrl;
 *  app_key_init(&key_ctrl);
 *  // 可选：app_key_register_callback(&key_ctrl, my_handler, NULL);
 *
 *  for (;;) {
 *      app_key_update(&key_ctrl);   // 10ms tick
 *      osDelay(10);
 *  }
 * @endcode
 */
#ifndef APP_KEY_H
#define APP_KEY_H

#include "app.h"
#include "button.h"     /* button_event_t, button_t, button_event_cb_t */

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 应用上下文
 * ============================================================ */

typedef struct {
    button_t  core;          /* 内嵌按键状态机（静态分配，无 malloc） */
} app_key_t;

/* ============================================================
 * 公共 API
 * ============================================================ */

/**
 * @brief 初始化按键应用
 * @param k 按键上下文（必须为静态/全局变量，函数不申请内存）
 * @details  - 通过 mw_get_btn_user() 获取 GPIO 设备
 *           - 初始化 button_t core，配置为低电平有效
 *           - 注册默认打印回调（事件 → mw_printf）
 *           - 若 mw_get_btn_user() 返回 NULL（设备未就绪），函数仍正常返回
 *             但 update 时不会有任何事件触发
 */
void app_key_init(app_key_t *k);

/**
 * @brief 周期推进状态机（建议 10ms 一次）
 * @param k 按键上下文
 * @details 内部调 button_tick()：读取电平、推进状态机、触发事件回调。
 *          默认回调会通过 mw_printf 打印事件名，便于调试。
 */
void app_key_update(app_key_t *k);

/**
 * @brief 注册/覆盖事件回调
 * @param k   按键上下文
 * @param cb  事件回调（NULL 恢复为默认打印回调）
 * @param arg 透传给回调的 user 参数（可为 NULL）
 */
void app_key_register_callback(app_key_t *k, button_event_cb_t cb, void *arg);

#ifdef __cplusplus
}
#endif

#endif /* APP_KEY_H */

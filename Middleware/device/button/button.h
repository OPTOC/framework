/**
 * @file button.h
 * @brief 通用多事件按键驱动（Middleware 层）
 * @details
 *  - 平台无关：只通过 mw_gpio_read() 读电平，不直接操作硬件。
 *  - 10ms tick 轮询驱动：调用方应周期性调用 button_tick()。
 *  - 事件通过回调通知（同步，在 button_tick 上下文触发）。
 *  - 多按键可扩展：每个 button_t 独立，调用方各自 tick 一次即可。
 *
 * @par 事件语义
 *  - PRESS_DOWN       按下瞬间（消抖后）
 *  - PRESS_UP         释放瞬间（仅当此次按下为短按时发）
 *  - SINGLE_CLICK     单击（短按一次，DBLCLICK_GAP 内无第二次按下）
 *  - DOUBLE_CLICK     双击（DBLCLICK_GAP 内两次短按）
 *  - LONG_PRESS_START 按下持续 ≥ LONG_PRESS_MS **且** 已释放 才触发
 *                     （"按够了 + 松开"才发，避免按到一半就误触发）
 *  - SINGLE_LONG_PRESS 单击后长按：短按释放后，在双击窗口内再次按下并保持到
 *                     LONG_PRESS_MS，释放时触发。用于区分普通长按业务。
 *
 * @par 长按 v2 语义（"按够+松手"才触发）
 *  与早期"按够时长就立刻触发"不同：现在按下后达到 LONG_PRESS_MS 不会
 *  立即发出任何事件，**必须等到用户松开按键**才一次性发出
 *  LONG_PRESS_START。这符合 OSD 菜单"长按确认"的人体直觉——
 *  用户的"确认"动作包含两个语义：意图 + 终止。
 *
 * @par "单击+长按"组合
 *  短按 + 短释放 + 第二次按下持续 ≥ LONG_PRESS_MS，会先发出 PRESS_UP，
 *  第二次按下后到 LONG_PRESS_MS 阈值（不发任何事件）→ 松开 → 发出
 *  SINGLE_LONG_PRESS。第一次单击的 SINGLE_CLICK 被吞掉（因为它本意
 *  是"双击/组合键链路中的第一次短按"，最终判定是单击后长按）。
 *
 * @par 回调约束
 *  回调在 button_tick 上下文（通常 defaultTask 10ms 循环）触发，
 *  不应阻塞（如不可调 osDelay）。只做 flag 置位或短打印即可。
 */
#ifndef BUTTON_H
#define BUTTON_H

#include "app.h"     /* app_time_t, bool, APP_OK, APP_ERR */
#include "mw.h"      /* mw_dev_t, mw_gpio_read, mw_time_get_ms */

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 时间参数（可通过 -D 或在 include 之前定义覆盖）
 * ============================================================ */

#ifndef BUTTON_DEBOUNCE_MS
#define BUTTON_DEBOUNCE_MS       20      /* 消抖：电平变化稳定时间 */
#endif

#ifndef BUTTON_LONG_PRESS_MS
#define BUTTON_LONG_PRESS_MS     3000     /* 长按阈值：按满此时间才算"长按" */
#endif

#ifndef BUTTON_DBLCLICK_GAP_MS
#define BUTTON_DBLCLICK_GAP_MS   250     /* 双击窗口（释放→再次按下的最大间隔） */
#endif

/* ============================================================
 * 事件枚举
 * ============================================================ */

typedef enum {
    BTN_EVT_PRESS_DOWN = 0,         /* 按下瞬间（消抖后） */
    BTN_EVT_PRESS_UP,               /* 释放瞬间（仅当此次按下为短按时发） */
    BTN_EVT_SINGLE_CLICK,           /* 单击 */
    BTN_EVT_DOUBLE_CLICK,           /* 双击 */
    BTN_EVT_LONG_PRESS_START,       /* 长按完成：按满 LONG_PRESS_MS 并已释放 */
    BTN_EVT_SINGLE_LONG_PRESS,      /* 单击后长按完成：短按一次后第二次按住并释放 */
} button_event_t;

/* ============================================================
 * 回调类型
 * ============================================================ */

/**
 * @brief 按键事件回调
 * @param evt      事件类型
 * @param user_arg 调用 button_register_callback 时传入的 user 参数
 */
typedef void (*button_event_cb_t)(button_event_t evt, void *user_arg);

/* ============================================================
 * 状态机结构体
 * ============================================================ */

/**
 * @brief 内部状态机状态
 */
typedef enum {
    BTN_STATE_IDLE = 0,             /* 空闲 */
    BTN_STATE_DEBOUNCING_PRESS,     /* 等待按下消抖 */
    BTN_STATE_PRESSED,              /* 稳定按下，等待释放或达到长按阈值 */
    BTN_STATE_LONG_READY,           /* 按下持续 ≥ LONG_PRESS_MS，等待释放触发长按事件 */
    BTN_STATE_WAIT_DBLCLICK,        /* 第一次短释放，等第二次按下或窗口超时 */
} button_state_t;

/**
 * @brief 按键实例
 * @note  必须静态实例化（无动态内存）。
 *        多按键场景下，每个按键一个 button_t，独立 tick 即可。
 */
typedef struct button_s {
    mw_dev_t            gpio;           /* GPIO 设备句柄（由 mw_get_btn_user 等获得） */
    bool                active_low;     /* true=按下为低电平，false=按下为高电平 */

    /* FSM 内部状态（用户无需关心） */
    uint8_t             state;
    app_time_t          press_ms;       /* 当前按下稳定时刻（去抖通过时） */
    app_time_t          release_ms;     /* 当前释放稳定时刻（用于双击窗口） */
    app_time_t          entered_ms;     /* 进入当前状态的时刻（用于窗口计算） */
    bool                candidate_click;/* WAIT_DBLCLICK 中是否有候选单击 */
    bool                long_after_click;/* 本次 LONG_READY 是否来自"单击后长按"链路 */

    /* 事件回调 */
    button_event_cb_t   cb;
    void               *user_arg;
} button_t;

/* ============================================================
 * API
 * ============================================================ */

/**
 * @brief 初始化按键实例
 * @param b          按键实例
 * @param gpio       GPIO 设备句柄（如 mw_get_btn_user()）
 * @param active_low true=低电平有效（按下=低），false=高电平有效
 * @return APP_OK / APP_ERR
 */
app_ret_t button_init(button_t *b, mw_dev_t gpio, bool active_low);

/**
 * @brief 周期性推进状态机（建议每 10ms 调用一次）
 * @param b 按键实例
 * @details  内部读取 GPIO 电平、推进状态机、检测超时、触发事件回调。
 *           回调在调用方上下文（通常 defaultTask）同步触发，禁止阻塞。
 */
void button_tick(button_t *b);

/**
 * @brief 注册/更换事件回调
 * @param b     按键实例
 * @param cb    回调函数（NULL 取消注册）
 * @param arg   透传给回调的 user 参数（可为 NULL）
 */
void button_register_callback(button_t *b, button_event_cb_t cb, void *arg);

#ifdef __cplusplus
}
#endif

#endif /* BUTTON_H */

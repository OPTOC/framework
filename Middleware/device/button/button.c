/**
 * @file button.c
 * @brief 通用多事件按键状态机实现
 * @details
 *  5 状态 FSM + 2 flags（candidate_click / long_after_click），10ms tick 轮询驱动。
 *  事件通过 callback 同步通知，禁止在 callback 中阻塞。
 *
 *  状态机详见 button.h 头文件注释。
 *
 *      IDLE
 *        └─ pressed ─> DEBOUNCING_PRESS
 *      DEBOUNCING_PRESS
 *        ├─ 抖动（DEBOUNCE_MS 内 released）─> IDLE
 *        └─ DEBOUNCE_MS 仍 pressed ─> PRESSED  [emit PRESS_DOWN]
 *      PRESSED
 *        ├─ released ─> WAIT_DBLCLICK         [emit PRESS_UP; candidate_click=true]
 *        └─ hold ≥ LONG_PRESS_MS ─> LONG_READY [不 emit，等释放]
 *      WAIT_DBLCLICK
 *        ├─ DBLCLICK_GAP_MS 内 pressed ─> DEBOUNCING_PRESS
 *        │                                    [candidate_click 保留]
 *        └─ 超时 ─> IDLE                       [emit SINGLE_CLICK]
 *      DEBOUNCING_PRESS  (此时 candidate_click=true)
 *        └─ DEBOUNCE_MS 仍 pressed ─> PRESSED [不再 emit PRESS_DOWN]
 *      PRESSED  (此时 candidate_click=true)
 *        ├─ released ─> IDLE                  [emit DOUBLE_CLICK]
 *        └─ hold ≥ LONG_PRESS_MS ─> LONG_READY [不 emit]
 *      LONG_READY
 *        └─ released ─> IDLE                  [emit LONG_PRESS_START 或 SINGLE_LONG_PRESS]
 *
 *  @par 长按 v2 语义
 *  按下达到 LONG_PRESS_MS 后进入 LONG_READY 状态，**不发**任何事件。
 *  只有在 LONG_READY 状态下检测到释放，才一次性发长按事件。若本次长按来自
 *  "短按释放后第二次按住"链路，则发 SINGLE_LONG_PRESS；否则发普通 LONG_PRESS_START。
 *  这避免了"按到一半动作就被误触发"的人体直觉问题，也让 APP 能区分不同业务。
 */
#include "button.h"
#include <stddef.h>

/* ============================================================
 * 内部辅助
 * ============================================================ */

/**
 * @brief 读取当前电平并判断"按下"语义
 */
static bool button_is_pressed(const button_t *b)
{
    mw_gpio_state_t level = mw_gpio_read(b->gpio);
    if (b->active_low) {
        return (level == MW_GPIO_LOW);
    }
    return (level == MW_GPIO_HIGH);
}

/**
 * @brief 触发事件回调（若已注册）
 */
static inline void button_emit(button_t *b, button_event_t evt)
{
    if (b->cb != NULL) {
        b->cb(evt, b->user_arg);
    }
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

app_ret_t button_init(button_t *b, mw_dev_t gpio, bool active_low)
{
    if (b == NULL || gpio == NULL) {
        return APP_ERR;
    }
    b->gpio            = gpio;
    b->active_low      = active_low;
    b->state           = BTN_STATE_IDLE;
    b->press_ms        = 0;
    b->release_ms      = 0;
    b->entered_ms      = 0;
    b->candidate_click = false;
    b->long_after_click = false;
    b->cb              = NULL;
    b->user_arg        = NULL;
    return APP_OK;
}

void button_register_callback(button_t *b, button_event_cb_t cb, void *arg)
{
    if (b == NULL) {
        return;
    }
    b->cb       = cb;
    b->user_arg = arg;
}

void button_tick(button_t *b)
{
    if (b == NULL || b->gpio == NULL) {
        return;
    }

    const app_time_t now     = mw_time_get_ms();
    const bool       pressed = button_is_pressed(b);

    switch (b->state) {

    /* ----------------------------------------------------------
     * IDLE - 等待首次按下
     * -------------------------------------------------------- */
    case BTN_STATE_IDLE:
        if (pressed) {
            b->state      = BTN_STATE_DEBOUNCING_PRESS;
            b->entered_ms = now;
        }
        break;

    /* ----------------------------------------------------------
     * DEBOUNCING_PRESS - 等待去抖
     * -------------------------------------------------------- */
    case BTN_STATE_DEBOUNCING_PRESS:
        if (!pressed) {
            /* 抖动丢弃：电平回弹，回到 IDLE */
            b->state = BTN_STATE_IDLE;
        } else if ((now - b->entered_ms) >= BUTTON_DEBOUNCE_MS) {
            /* 去抖通过：稳定按下 */
            b->state      = BTN_STATE_PRESSED;
            b->entered_ms = now;
            b->press_ms   = now;
            /* 双击链路中的第二次按下不重复发 PRESS_DOWN；
             * 第一次按下的 PRESS_DOWN 已经在前一次链路发出。 */
            if (!b->candidate_click) {
                button_emit(b, BTN_EVT_PRESS_DOWN);
            }
        }
        break;

    /* ----------------------------------------------------------
     * PRESSED - 稳定按下，等待释放或长按阈值
     * -------------------------------------------------------- */
    case BTN_STATE_PRESSED:
        if (!pressed) {
            /* 释放。区分"双击链路的第二次"与"普通单击" */
            if (b->candidate_click) {
                /* 双击链路的第二次释放，发 DOUBLE_CLICK */
                b->state = BTN_STATE_IDLE;
                b->candidate_click = false;
                button_emit(b, BTN_EVT_DOUBLE_CLICK);
            } else {
                /* 短按释放：进入 WAIT_DBLCLICK，等窗口判定 */
                b->state          = BTN_STATE_WAIT_DBLCLICK;
                b->entered_ms     = now;
                b->release_ms     = now;
                b->candidate_click = true;
                button_emit(b, BTN_EVT_PRESS_UP);
            }
        } else if ((now - b->entered_ms) >= BUTTON_LONG_PRESS_MS) {
            /* 持续按下达到长按阈值：进入 LONG_READY，等释放才发事件。
             * 如果是"第一次短按后，第二次按住"进入这里，需要把这个事实
             * 先保存到 long_after_click；随后 candidate_click 可以清掉，
             * 避免释放时再被误判为双击。
             * 不发任何事件，避免"按到一半就误触发"。 */
            b->state          = BTN_STATE_LONG_READY;
            b->entered_ms     = now;
            b->long_after_click = b->candidate_click;
            b->candidate_click = false;
        }
        break;

    /* ----------------------------------------------------------
     * WAIT_DBLCLICK - 第一次释放后等第二次按下
     * -------------------------------------------------------- */
    case BTN_STATE_WAIT_DBLCLICK:
        if (pressed) {
            /* 检测到第二次按下：进入去抖。
             * candidate_click 保留直到 DEBOUNCING_PRESS 通过，
             * 用来在 PRESSED 释放时区分发 DOUBLE_CLICK 还是 PRESS_UP。 */
            b->state      = BTN_STATE_DEBOUNCING_PRESS;
            b->entered_ms = now;
        } else if ((now - b->entered_ms) >= BUTTON_DBLCLICK_GAP_MS) {
            /* 窗口超时：单击确认 */
            b->state          = BTN_STATE_IDLE;
            b->entered_ms     = now;
            b->candidate_click = false;
            button_emit(b, BTN_EVT_SINGLE_CLICK);
        }
        break;

    /* ----------------------------------------------------------
     * LONG_READY - 按满 LONG_PRESS_MS 等释放触发长按事件
     * -------------------------------------------------------- */
    case BTN_STATE_LONG_READY:
        if (!pressed) {
            /* 松手了：现在才发长按事件 */
            button_event_t evt = b->long_after_click ?
                                 BTN_EVT_SINGLE_LONG_PRESS :
                                 BTN_EVT_LONG_PRESS_START;
            b->state            = BTN_STATE_IDLE;
            b->entered_ms       = now;
            b->long_after_click = false;
            button_emit(b, evt);
        }
        /* 仍按下：继续等释放，不发任何事件 */
        break;

    default:
        /* 异常状态：自恢复 */
        b->state = BTN_STATE_IDLE;
        b->candidate_click = false;
        b->long_after_click = false;
        break;
    }
}

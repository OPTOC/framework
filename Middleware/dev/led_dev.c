/**
 * @file led_dev.c
 * @brief LED 设备通用实现
 * @note  平台无关：组合 BSP 层，不引用任何 HAL
 *        移植时：此文件不动
 */

#include "led_dev.h"


/* Private types ------------------------------------------------------------*/

/**
 * @brief LED 私有数据（通用）
 */
typedef struct {
    BspLedNum led_num;   /* 对应 BSP 层 LED 编号 */
} LedPriv;

/* Private function prototypes -----------------------------------------------*/

static void led_hw_init(void *priv);
static void led_hw_toggle(void *priv);
static void led_hw_on(void *priv);
static void led_hw_off(void *priv);
static void led_hw_set_duty(void *priv, uint32_t duty);

/* Private variables --------------------------------------------------------*/

/**
 * @brief 硬件操作函数表（来自 BSP 层）
 */
static const LedOps s_led_ops = {
    .init     = led_hw_init,
    .toggle   = led_hw_toggle,
    .on       = led_hw_on,
    .off      = led_hw_off,
    .set_duty = led_hw_set_duty,
};

/**
 * @brief LED 设备实例
 */
static LedDevice s_led_dev[BSP_LED_MAX] = {0};

/**
 * @brief LED 私有数据实例（与 LED 编号一一对应）
 */
static LedPriv s_led_priv[BSP_LED_MAX] = {0};

/* Exported functions --------------------------------------------------------*/

LedDevice *led_create(BspLedNum led_num)
{
    if (led_num >= BSP_LED_MAX) {
        return NULL;
    }

    /* 初始化私有数据 */
    s_led_priv[led_num].led_num = led_num;

    /* 填充设备结构 */
    s_led_dev[led_num].ops  = &s_led_ops;
    s_led_dev[led_num].priv = &s_led_priv[led_num];

    return &s_led_dev[led_num];
}

void led_destroy(LedDevice *dev)
{
    (void)dev;
    /* 静态实例无需释放 */
}

/* Private functions --------------------------------------------------------*/

static void led_hw_init(void *priv)
{
    if (priv == NULL) return;
    LedPriv *p = (LedPriv *)priv;
    const BspLedHwOps *hw_ops = bsp_led_get_hw_ops();
    if (hw_ops != NULL && hw_ops->init != NULL) {
        hw_ops->init(p->led_num);
    }
}

static void led_hw_toggle(void *priv)
{
    if (priv == NULL) return;
    LedPriv *p = (LedPriv *)priv;
    const BspLedHwOps *hw_ops = bsp_led_get_hw_ops();
    if (hw_ops != NULL && hw_ops->toggle != NULL) {
        hw_ops->toggle(p->led_num);
    }
}

static void led_hw_on(void *priv)
{
    if (priv == NULL) return;
    LedPriv *p = (LedPriv *)priv;
    const BspLedHwOps *hw_ops = bsp_led_get_hw_ops();
    if (hw_ops != NULL && hw_ops->on != NULL) {
        hw_ops->on(p->led_num);
    }
}

static void led_hw_off(void *priv)
{
    if (priv == NULL) return;
    LedPriv *p = (LedPriv *)priv;
    const BspLedHwOps *hw_ops = bsp_led_get_hw_ops();
    if (hw_ops != NULL && hw_ops->off != NULL) {
        hw_ops->off(p->led_num);
    }
}

static void led_hw_set_duty(void *priv, uint32_t duty)
{
    if (priv == NULL) return;
    LedPriv *p = (LedPriv *)priv;
    const BspLedHwOps *hw_ops = bsp_led_get_hw_ops();
    if (hw_ops != NULL && hw_ops->set_duty != NULL) {
        hw_ops->set_duty(p->led_num, duty);
    }
}
